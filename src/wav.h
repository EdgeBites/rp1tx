#ifndef RP1TX_WAV_H
#define RP1TX_WAV_H

#include <stddef.h>

typedef struct {
    unsigned rate;
    unsigned channels;
    unsigned bits;
    size_t frames;
    float *mono;
} wav_t;

int wav_load(const char *path, wav_t *w);
void wav_free(wav_t *w);

#endif
