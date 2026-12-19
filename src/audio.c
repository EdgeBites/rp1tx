/* audio.c - WAV and ffmpeg-backed compressed audio input for voice SSB */
#include "audio.h"
#include "dsp.h"
#include "wav.h"

#include <errno.h>
#include <poll.h>
#include <signal.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>
#include <sys/types.h>
#include <sys/wait.h>
#include <unistd.h>

int audio_path_is_mp3(const char *path)
{
    if (!path)
        return 0;
    const char *dot = strrchr(path, '.');
    return dot && strcasecmp(dot, ".mp3") == 0;
}

static int has_wav_header(const char *path)
{
    FILE *f = fopen(path, "rb");
    if (!f)
        return 0;
    unsigned char h[12];
    size_t got = fread(h, 1, sizeof(h), f);
    fclose(f);
    return got == sizeof(h) && memcmp(h, "RIFF", 4) == 0 &&
           memcmp(h + 8, "WAVE", 4) == 0;
}

static void reap_child(pid_t pid)
{
    while (waitpid(pid, NULL, 0) < 0 && errno == EINTR)
        ;
}

static int decode_ffmpeg(const char *path, unsigned out_rate,
                         float **samples, size_t *frames,
                         audio_stop_fn should_stop, void *stop_ctx)
{
    int pfd[2];
    if (pipe(pfd) != 0) {
        perror("audio: pipe");
        return -1;
    }
    pid_t pid = fork();
    if (pid < 0) {
        perror("audio: fork");
        close(pfd[0]);
        close(pfd[1]);
        return -1;
    }
    if (pid == 0) {
        close(pfd[0]);
        if (dup2(pfd[1], STDOUT_FILENO) < 0) {
            perror("audio: dup2");
            _exit(127);
        }
        close(pfd[1]);
        char rate_arg[32];
        snprintf(rate_arg, sizeof(rate_arg), "%u", out_rate);
        execlp("ffmpeg", "ffmpeg", "-v", "error", "-nostdin", "-i", path,
               "-f", "f32le", "-ac", "1", "-ar", rate_arg, "-",
               (char *)NULL);
        perror("audio: exec ffmpeg");
        _exit(127);
    }
    close(pfd[1]);

    size_t cap = 1u << 20;
    size_t len = 0;
    unsigned char *buf = malloc(cap);
    if (!buf)
        goto read_fail;
    for (;;) {
        if (should_stop && should_stop(stop_ctx))
            goto cancelled;
        if (len == cap) {
            if (cap > SIZE_MAX / 2u) {
                fprintf(stderr, "audio: decoded output too large for %s\n",
                        path);
                goto read_fail;
            }
            size_t ncap = cap * 2u;
            unsigned char *nb = realloc(buf, ncap);
            if (!nb)
                goto read_fail;
            buf = nb;
            cap = ncap;
        }
        struct pollfd pfd_in = { .fd = pfd[0], .events = POLLIN };
        int pr = poll(&pfd_in, 1, 100);
        if (pr < 0) {
            if (errno == EINTR)
                continue;
            perror("audio: poll ffmpeg output");
            goto read_fail;
        }
        if (pr == 0)
            continue;
        ssize_t n = read(pfd[0], buf + len, cap - len);
        if (n > 0) {
            len += (size_t)n;
            continue;
        }
        if (n < 0 && errno == EINTR)
            continue;
        if (n < 0) {
            perror("audio: read ffmpeg output");
            goto read_fail;
        }
        break;
    }
    close(pfd[0]);
    pfd[0] = -1;

    int status = 0;
    for (;;) {
        pid_t w = waitpid(pid, &status, WNOHANG);
        if (w == pid)
            break;
        if (w < 0) {
            if (errno == EINTR)
                continue;
            perror("audio: waitpid");
            free(buf);
            return -1;
        }
        if (should_stop && should_stop(stop_ctx)) {
            kill(pid, SIGKILL);
            reap_child(pid);
            free(buf);
            return AUDIO_LOAD_CANCELLED;
        }
        poll(NULL, 0, 20);
    }
    if (!WIFEXITED(status) || WEXITSTATUS(status) != 0) {
        fprintf(stderr, "audio: ffmpeg failed to decode %s\n", path);
        free(buf);
        return -1;
    }
    if (len == 0 || (len % sizeof(float)) != 0) {
        fprintf(stderr, "audio: ffmpeg produced no whole float samples for %s\n",
                path);
        free(buf);
        return -1;
    }
    *samples = (float *)buf;
    *frames = len / sizeof(float);
    return 0;

cancelled:
    free(buf);
    if (pfd[0] >= 0)
        close(pfd[0]);
    kill(pid, SIGKILL);
    reap_child(pid);
    return AUDIO_LOAD_CANCELLED;

read_fail:
    free(buf);
    if (pfd[0] >= 0)
        close(pfd[0]);
    reap_child(pid);
    return -1;
}

static int audio_cancelled(audio_stop_fn should_stop, void *stop_ctx)
{
    return should_stop && should_stop(stop_ctx);
}

int audio_load_stoppable(const char *path, unsigned out_rate, audio_t *out,
                         audio_stop_fn should_stop, void *stop_ctx)
{
    memset(out, 0, sizeof(*out));
    if (!path || out_rate == 0) {
        fprintf(stderr, "audio: missing input path or output rate\n");
        return -1;
    }
    if (audio_cancelled(should_stop, stop_ctx))
        return AUDIO_LOAD_CANCELLED;
    FILE *probe = fopen(path, "rb");
    if (!probe) {
        perror(path);
        return -1;
    }
    fclose(probe);

    if (has_wav_header(path)) {
        wav_t w;
        if (wav_load(path, &w) != 0)
            return -1;
        if (audio_cancelled(should_stop, stop_ctx)) {
            wav_free(&w);
            return AUDIO_LOAD_CANCELLED;
        }
        out->source_rate = w.rate;
        snprintf(out->source, sizeof(out->source), "WAV");
        out->rate = out_rate;
        if (w.rate == out_rate) {
            out->mono = w.mono;
            out->frames = w.frames;
            memset(&w, 0, sizeof(w));
        } else {
            float *res = NULL;
            size_t n = 0;
            if (dsp_resample_hq(w.mono, w.frames, w.rate, out_rate,
                                &res, &n) != 0) {
                fprintf(stderr, "audio: resampling %s from %u to %u Hz "
                        "failed\n", path, w.rate, out_rate);
                wav_free(&w);
                return -1;
            }
            if (audio_cancelled(should_stop, stop_ctx)) {
                free(res);
                wav_free(&w);
                return AUDIO_LOAD_CANCELLED;
            }
            out->mono = res;
            out->frames = n;
        }
        wav_free(&w);
        return 0;
    }

    float *samples = NULL;
    size_t frames = 0;
    int ret = decode_ffmpeg(path, out_rate, &samples, &frames,
                            should_stop, stop_ctx);
    if (ret != 0)
        return ret;
    out->mono = samples;
    out->frames = frames;
    out->rate = out_rate;
    out->source_rate = out_rate;
    if (audio_path_is_mp3(path))
        snprintf(out->source, sizeof(out->source), "MP3");
    else
        snprintf(out->source, sizeof(out->source), "ffmpeg audio");
    return 0;
}

int audio_load(const char *path, unsigned out_rate, audio_t *out)
{
    return audio_load_stoppable(path, out_rate, out, NULL, NULL);
}

void audio_free(audio_t *a)
{
    free(a->mono);
    memset(a, 0, sizeof(*a));
}

int audio_stream_open(audio_stream_t *s, const char *path, unsigned out_rate)
{
    memset(s, 0, sizeof(*s));
    s->fd = -1;
    s->pid = -1;
    if (!path || !out_rate) {
        fprintf(stderr, "audio stream: missing input path or rate\n");
        return -1;
    }
    int pfd[2];
    if (pipe(pfd) != 0) {
        perror("audio stream: pipe");
        return -1;
    }
    pid_t pid = fork();
    if (pid < 0) {
        perror("audio stream: fork");
        close(pfd[0]);
        close(pfd[1]);
        return -1;
    }
    if (pid == 0) {
        close(pfd[0]);
        if (dup2(pfd[1], STDOUT_FILENO) < 0) {
            perror("audio stream: dup2");
            _exit(127);
        }
        close(pfd[1]);
        char rate_arg[32];
        snprintf(rate_arg, sizeof(rate_arg), "%u", out_rate);
        const char *input = (strcmp(path, "-") == 0) ? "pipe:0" : path;
        execlp("ffmpeg", "ffmpeg", "-v", "error", "-i", input,
               "-f", "f32le", "-ac", "1", "-ar", rate_arg, "-",
               (char *)NULL);
        perror("audio stream: exec ffmpeg");
        _exit(127);
    }
    close(pfd[1]);
    s->pid = pid;
    s->fd = pfd[0];
    return 0;
}

/* poll with a short timeout so callers can observe SIGINT/Ctrl-C even
 * when the decoder or stdin is stalled.  Returns -2 on timeout, -1 on
 * error, 0 on EOF, >0 bytes read. */
static ssize_t audio_poll_read(int fd, void *buf, size_t n)
{
    struct pollfd pfd;
    pfd.fd = fd;
    pfd.events = POLLIN;
    pfd.revents = 0;
    for (;;) {
        int pr = poll(&pfd, 1, 100);
        if (pr == 0)
            return -2;
        if (pr < 0) {
            if (errno == EINTR)
                continue;
            return -1;
        }
        ssize_t r = read(fd, buf, n);
        if (r < 0) {
            if (errno == EINTR)
                continue;
            return -1;
        }
        return r;
    }
}

ssize_t audio_stream_read(audio_stream_t *s, float *out, size_t max_samples)
{
    if (!s || !out || max_samples == 0)
        return 0;
    unsigned char *dst = (unsigned char *)out;
    size_t got = 0;
    size_t max_bytes = max_samples * sizeof(float);
    int timed_out = 0;

    while (s->carry_len > 0 && s->carry_len < sizeof(float)) {
        ssize_t n = audio_poll_read(s->fd, s->carry + s->carry_len,
                                    sizeof(float) - s->carry_len);
        if (n > 0) {
            s->carry_len += (size_t)n;
            continue;
        }
        if (n == -2) {
            timed_out = 1;
            break;
        }
        if (n == 0) {
            s->eof = 1;
            break;
        }
        perror("audio stream: read");
        return -1;
    }
    if (s->carry_len == sizeof(float) && got == 0) {
        memcpy(dst, s->carry, sizeof(float));
        dst += sizeof(float);
        got += sizeof(float);
        s->carry_len = 0;
    }

    while (got < max_bytes && !s->eof && !timed_out) {
        ssize_t n = audio_poll_read(s->fd, dst, max_bytes - got);
        if (n > 0) {
            got += (size_t)n;
            dst += n;
            continue;
        }
        if (n == -2) {
            timed_out = 1;
            break;
        }
        if (n == 0) {
            s->eof = 1;
            break;
        }
        perror("audio stream: read");
        return -1;
    }

    size_t whole = got - (got % sizeof(float));
    size_t rem = got % sizeof(float);
    if (rem > 0) {
        memcpy(s->carry, (unsigned char *)out + whole, rem);
        s->carry_len = rem;
    }
    return (ssize_t)(whole / sizeof(float));
}

int audio_stream_close(audio_stream_t *s)
{
    if (!s)
        return -1;
    int ok = 1;
    if (!s->eof && s->pid > 0)
        kill(s->pid, SIGKILL);
    if (s->fd >= 0) {
        close(s->fd);
        s->fd = -1;
    }
    if (s->pid > 0) {
        int status = 0;
        while (waitpid(s->pid, &status, 0) < 0) {
            if (errno != EINTR) {
                ok = 0;
                break;
            }
        }
        if (!WIFEXITED(status) || WEXITSTATUS(status) != 0)
            ok = 0;
        s->status_ok = ok;
        s->pid = -1;
    }
    return ok ? 0 : -1;
}
