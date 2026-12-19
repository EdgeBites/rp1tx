/* wav.c - tiny RIFF/WAVE PCM reader (16-bit, mono/stereo) */
#include "wav.h"

#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static uint32_t le32(const unsigned char *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) |
           ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static uint16_t le16(const unsigned char *p)
{
    return (uint16_t)(p[0] | (p[1] << 8));
}

int wav_load(const char *path, wav_t *w)
{
    FILE *f = fopen(path, "rb");
    unsigned char *buf = NULL;
    long sz;
    size_t pos;
    unsigned fmt = 0, channels = 0, rate = 0, bits = 0;
    const unsigned char *data = NULL;
    size_t data_len = 0;

    memset(w, 0, sizeof(*w));
    if (!f) {
        perror(path);
        return -1;
    }
    if (fseek(f, 0, SEEK_END) != 0) {
        fclose(f);
        return -1;
    }
    sz = ftell(f);
    if (sz < 44 || fseek(f, 0, SEEK_SET) != 0) {
        fclose(f);
        fprintf(stderr, "wav: %s: too short\n", path);
        return -1;
    }
    buf = malloc((size_t)sz);
    if (!buf) {
        fclose(f);
        return -1;
    }
    if (fread(buf, 1, (size_t)sz, f) != (size_t)sz) {
        fprintf(stderr, "wav: short read\n");
        free(buf);
        fclose(f);
        return -1;
    }
    fclose(f);

    if (memcmp(buf, "RIFF", 4) != 0 || memcmp(buf + 8, "WAVE", 4) != 0) {
        fprintf(stderr, "wav: %s: not RIFF/WAVE\n", path);
        free(buf);
        return -1;
    }

    pos = 12;
    while (pos + 8 <= (size_t)sz) {
        const unsigned char *ch = buf + pos;
        uint32_t len = le32(ch + 4);
        size_t body = pos + 8;
        if (body + len > (size_t)sz)
            len = (uint32_t)((size_t)sz - body);

        if (memcmp(ch, "fmt ", 4) == 0 && len >= 16) {
            fmt = le16(buf + body);
            channels = le16(buf + body + 2);
            rate = le32(buf + body + 4);
            bits = le16(buf + body + 14);
        } else if (memcmp(ch, "data", 4) == 0) {
            data = buf + body;
            data_len = len;
        }
        pos = body + len + (len & 1u);
    }

    if (fmt != 1 || channels == 0 || channels > 2 || rate == 0 || bits != 16 || !data) {
        fprintf(stderr, "wav: %s: need PCM 16-bit mono/stereo (fmt=%u ch=%u bits=%u)\n",
                path, fmt, channels, bits);
        free(buf);
        return -1;
    }

    size_t frame_bytes = (size_t)channels * 2;
    size_t frames = data_len / frame_bytes;
    float *mono = calloc(frames ? frames : 1, sizeof(float));
    if (!mono) {
        free(buf);
        return -1;
    }

    const unsigned char *p = data;
    for (size_t i = 0; i < frames; i++) {
        float acc = 0.0f;
        for (unsigned c = 0; c < channels; c++) {
            int16_t s = (int16_t)le16(p);
            p += 2;
            acc += (float)s / 32768.0f;
        }
        mono[i] = acc / (float)channels;
    }

    w->rate = rate;
    w->channels = channels;
    w->bits = bits;
    w->frames = frames;
    w->mono = mono;

    free(buf);
    return 0;
}

void wav_free(wav_t *w)
{
    free(w->mono);
    memset(w, 0, sizeof(*w));
}
