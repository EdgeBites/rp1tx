#ifndef RP1TX_AUDIO_H
#define RP1TX_AUDIO_H

#include <stddef.h>
#include <sys/types.h>

typedef struct {
    unsigned rate;         /* decoded output rate (Hz) */
    unsigned source_rate;  /* first-stage source rate for WAV, else rate */
    size_t frames;
    float *mono;
    char source[32];       /* "WAV" or compressed decoder label */
} audio_t;

/* Load a PCM WAV or a compressed/MP3 file as mono float samples at
 * out_rate.  WAV is handled natively; other formats are decoded to raw
 * mono f32le through an ffmpeg child process.  The caller frees with
 * audio_free().  The stoppable variant returns AUDIO_LOAD_CANCELLED if
 * should_stop becomes true while decoding. */
typedef int (*audio_stop_fn)(void *ctx);
#define AUDIO_LOAD_CANCELLED (-2)
int audio_load(const char *path, unsigned out_rate, audio_t *out);
int audio_load_stoppable(const char *path, unsigned out_rate, audio_t *out,
                         audio_stop_fn should_stop, void *stop_ctx);
void audio_free(audio_t *a);

/* True for names ending in .mp3 (case-insensitive). */
int audio_path_is_mp3(const char *path);

/* Streaming ffmpeg decode to mono float at out_rate.  `path` may be "-"
 * (or "pipe:0") to read compressed audio from stdin. */
typedef struct {
    pid_t pid;
    int fd;
    unsigned char carry[4];
    size_t carry_len;
    int eof;
    int status_ok;
} audio_stream_t;

int audio_stream_open(audio_stream_t *s, const char *path, unsigned out_rate);
ssize_t audio_stream_read(audio_stream_t *s, float *out, size_t max_samples);
int audio_stream_close(audio_stream_t *s);

#endif
