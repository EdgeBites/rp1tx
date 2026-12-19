/* hackrf_nbfm_stream - live NBFM modulator streaming int8 IQ to stdout.
 * Audio is decoded by ffmpeg to mono 24 kHz, 3 kHz low-passed with the
 * same 255-tap Hamming FIR as rp1tx's live NBFM path, and frequency
 * modulated at +IF with deviation --dev onto the HackRF sample rate. */
#define _GNU_SOURCE
#include "audio.h"
#include <errno.h>
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif
#define IN_RATE 24000.0
#define TAPS 255
#define HIST 256u
#define NTAB 65536u
#define LP_HZ 3000.0

static float stab[NTAB], ctab[NTAB];
static double h[TAPS];
static float hist[HIST];
static size_t hpos;
static double fbuf[4096];
static size_t fcnt;
static uint64_t fbase, ftotal;
static int audio_eof, total_known;
static uint64_t out_total, out_idx;
static audio_stream_t as;
static double fs_out = 2000000.0;

static void init_tabs(void)
{
    for (unsigned i = 0; i < NTAB; i++) {
        double a = 2.0 * M_PI * (double)i / (double)NTAB;
        stab[i] = (float)sin(a);
        ctab[i] = (float)cos(a);
    }
    double sum = 0.0;
    const int delay = TAPS / 2;
    for (int k = 0; k < TAPS; k++) {
        int m = k - delay;
        double sinc = (m == 0) ? (2.0 * LP_HZ / IN_RATE)
            : sin(2.0 * M_PI * LP_HZ * (double)m / IN_RATE) /
              (M_PI * (double)m);
        double win = 0.54 - 0.46 *
            cos(2.0 * M_PI * (double)k / (double)(TAPS - 1));
        h[k] = sinc * win;
        sum += h[k];
    }
    for (int k = 0; k < TAPS; k++)
        h[k] /= sum;
}

static double filt(float x)
{
    hist[hpos] = x;
    hpos = (hpos + 1u) & (HIST - 1u);
    double acc = 0.0;
    size_t idx = hpos;
    for (int k = 0; k < TAPS; k++) {
        idx = (idx - 1u) & (HIST - 1u);
        acc += h[k] * (double)hist[idx];
    }
    return acc;
}

static int ensure(uint64_t need, uint64_t keep)
{
    while (!audio_eof && fbase + fcnt <= need) {
        if (fcnt >= sizeof(fbuf) / sizeof(fbuf[0])) {
            size_t drop = 0;
            if (keep > fbase) {
                uint64_t d = keep - fbase;
                drop = d < fcnt ? (size_t)d : fcnt;
            }
            if (!drop)
                drop = fcnt / 2;
            memmove(fbuf, fbuf + drop, (fcnt - drop) * sizeof(double));
            fbase += drop;
            fcnt -= drop;
        }
        float pcm[512];
        ssize_t n = audio_stream_read(&as, pcm, 512);
        if (n < 0)
            return -1;
        if (n == 0) {
            if (as.eof)
                audio_eof = 1;
            continue;
        }
        for (ssize_t i = 0; i < n; i++) {
            if (fcnt >= sizeof(fbuf) / sizeof(fbuf[0])) {
                size_t drop = 0;
                if (keep > fbase) {
                    uint64_t d = keep - fbase;
                    drop = d < fcnt ? (size_t)d : fcnt;
                }
                if (!drop)
                    drop = fcnt / 2;
                memmove(fbuf, fbuf + drop, (fcnt - drop) * sizeof(double));
                fbase += drop;
                fcnt -= drop;
            }
            fbuf[fcnt++] = filt(pcm[i]);
            ftotal++;
        }
    }
    return 0;
}

static int next_audio(double *out)
{
    if (total_known && out_idx >= out_total)
        return 0;
    double pos = (double)out_idx * (IN_RATE / fs_out);
    uint64_t idx = (uint64_t)pos;
    double frac = pos - (double)idx;
    if (ensure(idx + 1, idx) < 0)
        return -1;
    if (audio_eof && !total_known) {
        out_total = (uint64_t)((double)ftotal * fs_out / IN_RATE + 0.5);
        total_known = 1;
        if (out_idx >= out_total)
            return 0;
    }
    if (!ftotal)
        return 0;
    if (idx < fbase) {
        idx = fbase;
        frac = 0;
    }
    if (idx >= fbase + fcnt) {
        if (audio_eof) {
            idx = fbase + fcnt - 1;
            frac = 0;
        } else {
            return 0;
        }
    }
    size_t off = (size_t)(idx - fbase);
    double a = fbuf[off], b = a;
    if (off + 1 < fcnt)
        b = fbuf[off + 1];
    *out = a + (b - a) * frac;
    out_idx++;
    return 1;
}

int main(int argc, char **argv)
{
    const char *input = NULL;
    double if_hz = 250000.0, dev_hz = 2500.0, amp = 64.0;
    for (int i = 1; i < argc; i++) {
        if (!strcmp(argv[i], "--if") && i + 1 < argc) if_hz = atof(argv[++i]);
        else if (!strcmp(argv[i], "--fs") && i + 1 < argc) fs_out = atof(argv[++i]);
        else if (!strcmp(argv[i], "--dev") && i + 1 < argc) dev_hz = atof(argv[++i]);
        else if (!strcmp(argv[i], "--amp") && i + 1 < argc) amp = atof(argv[++i]);
        else input = argv[i];
    }
    if (!input) {
        fprintf(stderr, "usage: %s <file|-> [--if HZ] [--fs HZ] [--dev HZ] [--amp A]\n",
                argv[0]);
        return 2;
    }
    if (fs_out < 2000000.0) {
        fprintf(stderr, "fs must be >= 2 MHz\n");
        return 2;
    }
    init_tabs();
    if (audio_stream_open(&as, input, (unsigned)IN_RATE) != 0)
        return 1;
    uint64_t phase = 0;
    uint64_t lead = (uint64_t)(0.010 * fs_out + 0.5);
    int8_t *buf = malloc(16384 * 2);
    if (!buf)
        return 1;
    size_t n = 0;
    int done = 0;
    while (!done) {
        double s = 0.0;
        if (lead > 0) {
            lead--;
        } else {
            int r = next_audio(&s);
            if (r < 0)
                break;
            if (r == 0) {
                done = 1;
                break;
            }
            if (s < -1.0) s = -1.0;
            if (s > 1.0) s = 1.0;
        }
        double inst = if_hz + dev_hz * s;
        uint64_t step = (uint64_t)((inst / fs_out) * 4294967296.0 + 0.5);
        phase += step;
        unsigned idx = (unsigned)((uint32_t)phase >> 16);
        double I = amp * ctab[idx];
        double Q = amp * stab[idx];
        int iv = (int)llround(I), qv = (int)llround(Q);
        if (iv > 127) iv = 127; else if (iv < -127) iv = -127;
        if (qv > 127) qv = 127; else if (qv < -127) qv = -127;
        buf[n * 2] = (int8_t)iv;
        buf[n * 2 + 1] = (int8_t)qv;
        n++;
        if (n == 16384) {
            size_t bytes = n * 2;
            if (fwrite(buf, 1, bytes, stdout) != bytes)
                break;
            n = 0;
        }
    }
    if (n) {
        size_t bytes = n * 2;
        (void)fwrite(buf, 1, bytes, stdout);
    }
    int8_t zero[512] = {0};
    (void)fwrite(zero, 1, sizeof(zero), stdout);
    fflush(stdout);
    audio_stream_close(&as);
    free(buf);
    return 0;
}
