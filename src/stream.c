/* stream.c - real-time SSB voice pipeline for rp1tx.
 *
 * Audio thread:  ffmpeg -> 24 kS/s PCM -> streaming Kaiser band-pass and
 *                Hilbert FIRs (same kernels as dsp_voice_iq) -> IQ ring.
 * Mod/quantizer: IQ ring -> fused float carrier modulation and BP
 *                sigma-delta 1-bit words (no large intermediate buffer,
 *                so the CPU/memory traffic does not add RF phase noise).
 * TX thread:     combines two RF blocks into one 625,000-byte (25 ms)
 *                period, feeds an 8-period cyclic DMA ring (5 MB in
 *                flight), stops when committed RF falls to a half-ring
 *                safety margin, and drains EOF with zeros.
 *
 * Every pipeline stage uses fixed-size, bounded rings.  Block sizes are
 * multiples of 300 IQ samples = 2,500,000 RF bits, so the rational
 * 24 kHz -> 200 Mbit/s interpolation stays exact across blocks.
 */
#define _GNU_SOURCE
#include "stream.h"
#include "audio.h"
#include "dsp.h"
#include "rf_limits.h"

#include <errno.h>
#include <math.h>
#include <pthread.h>
#include <sched.h>
#include <stdatomic.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

#define VOICE_FS 24000u
#define RF_RATE 200000000u
#define S_BLOCK_BITS 2500000u
#define S_BLOCK_WORDS (S_BLOCK_BITS / 32u)
#define RF_BLOCK_WORDS S_BLOCK_WORDS
#define RF_BLOCK_BYTES LIVE_RF_BLOCK_BYTES
#define IQ_PER_BLOCK 300u
#define IQ_LOOKAHEAD 301u

#define IQ_RING_SAMPLES 8192u
#define NRF_SLOTS 16u
#define AUDIO_BATCH 1200u
#define FILTER_RING 32768u

#define SIN16_BITS 16u
#define SIN16_SIZE (1u << SIN16_BITS)
#define SIN16_MASK (SIN16_SIZE - 1u)

static float sin16[SIN16_SIZE];
static float cos16[SIN16_SIZE];
static int sin16_ready;

static double now_ms(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (double)ts.tv_sec * 1e3 + (double)ts.tv_nsec * 1e-6;
}

static void make_ts_timeout(struct timespec *ts, long ms)
{
    clock_gettime(CLOCK_REALTIME, ts);
    ts->tv_sec += ms / 1000;
    ts->tv_nsec += (ms % 1000) * 1000000L;
    if (ts->tv_nsec >= 1000000000L) {
        ts->tv_sec++;
        ts->tv_nsec -= 1000000000L;
    }
}

static void init_sin16(void)
{
    if (sin16_ready)
        return;
    for (unsigned i = 0; i < SIN16_SIZE; i++) {
        double a = 2.0 * M_PI * (double)i / (double)SIN16_SIZE;
        sin16[i] = (float)sin(a);
        cos16[i] = (float)cos(a);
    }
    sin16_ready = 1;
}

static void pin_cpu(int cpu)
{
    long n = sysconf(_SC_NPROCESSORS_ONLN);
    if (n <= 1)
        return;
    cpu_set_t set;
    CPU_ZERO(&set);
    CPU_SET(cpu % (int)n, &set);
    (void)pthread_setaffinity_np(pthread_self(), sizeof(set), &set);
}

/* ------------------------------------------------------------------ */
/* Streaming voice filter (same kernels as dsp_voice_iq).             */

/* Lookahead limiter/AGC window: a peak-hold envelope with a slow
 * release sets a target gain; a sliding minimum followed by a sliding
 * average with +/- AGC_HALF-sample lookahead smooths it.  For every
 * output sample k the averaged gain is bounded by drive/|z[k]|, so the
 * analytic magnitude can never exceed drive (the BP loop's headroom). */
#define AGC_HALF 240u
#define AGC_RING_CAP 4096u
#define AGC_RING_MASK (AGC_RING_CAP - 1u)
#define AGC_MAX_GAIN 4.0

typedef struct {
    unsigned fs;
    int usb;
    double gain;
    size_t nt, nc, d;
    double *ki, *kq;
    float *ring;
    size_t ring_cap, ring_mask;
    uint64_t total_in;
    uint64_t computed;
    uint64_t raw_valid;
    uint64_t agc_n;
    double agc_pk;
    double agc_decay;
    int ending;
    double *agc_raw_re;
    double *agc_raw_im;
    double *agc_c;
    double *agc_f;
    double *raw_tmp;
    double *win;
    size_t win_cap;
    size_t fade;
} voice_filter_t;

static int voice_filter_init(voice_filter_t *v, unsigned fs, double hp,
                             double lp, int usb, double gain)
{
    memset(v, 0, sizeof(*v));
    v->fs = fs;
    v->usb = usb;
    v->gain = gain;
    if (dsp_voice_design_kernels((double)fs, hp, lp, &v->ki, &v->kq,
                                 &v->nt, &v->nc) != 0)
        return -1;
    v->d = (v->nt - 1u) / 2u;
    /* The Q kernel has 2*d delay on both sides: 4*d+1 taps. */
    if (v->nc != 4u * v->d + 1u) {
        free(v->ki);
        free(v->kq);
        return -1;
    }
    v->ring_cap = FILTER_RING;
    v->ring_mask = FILTER_RING - 1u;
    v->ring = calloc(v->ring_cap, sizeof(float));
    v->win_cap = 8192;
    v->win = calloc(v->win_cap, sizeof(double));
    v->fade = (size_t)(0.005 * (double)fs + 0.5);
    v->agc_decay = exp(-1.0 / (2.0 * (double)fs));
    v->agc_raw_re = calloc(AGC_RING_CAP, sizeof(double));
    v->agc_raw_im = calloc(AGC_RING_CAP, sizeof(double));
    v->agc_c = calloc(AGC_RING_CAP, sizeof(double));
    v->agc_f = calloc(AGC_RING_CAP, sizeof(double));
    v->raw_tmp = calloc(2u * 8192u, sizeof(double));
    if (!v->ring || !v->win || !v->agc_raw_re || !v->agc_raw_im ||
        !v->agc_c || !v->agc_f || !v->raw_tmp) {
        free(v->ki); free(v->kq); free(v->ring); free(v->win);
        free(v->agc_raw_re); free(v->agc_raw_im); free(v->agc_c);
        free(v->agc_f); free(v->raw_tmp);
        return -1;
    }
    return 0;
}

static void voice_filter_free(voice_filter_t *v)
{
    free(v->ki);
    free(v->kq);
    free(v->ring);
    free(v->win);
    free(v->agc_raw_re);
    free(v->agc_raw_im);
    free(v->agc_c);
    free(v->agc_f);
    free(v->raw_tmp);
    memset(v, 0, sizeof(*v));
}

/* Compute unscaled analytic IQ for samples k0..k0+m-1. */
static void voice_filter_compute_raw(voice_filter_t *v, uint64_t k0, size_t m,
                                     double *iq_out)
{
    if (m == 0)
        return;
    size_t need = m + 4u * v->d;
    if (need > v->win_cap) {
        /* The caller keeps batches well below this; avoid silent overflow. */
        fprintf(stderr, "stream: filter window too small (%zu > %zu)\n",
                need, v->win_cap);
        return;
    }
    int64_t base = (int64_t)k0 - (int64_t)(2u * v->d);
    uint64_t total = v->total_in;
    for (size_t j = 0; j < need; j++) {
        int64_t idx = base + (int64_t)j;
        double val = 0.0;
        if (idx >= 0 && (uint64_t)idx < total)
            val = (double)v->ring[(uint64_t)idx & v->ring_mask];
        v->win[j] = val;
    }
    const size_t nt = v->nt, nc = v->nc, d = v->d;
    const double *ki = v->ki, *kq = v->kq, *win = v->win;
    const double sign = v->usb ? 1.0 : -1.0;
    for (size_t i = 0; i < m; i++) {
        double iv = 0.0, qv = 0.0;
        const double *wi = win + i + d;
        const double *wq = win + i;
        for (size_t j = 0; j < nt; j++)
            iv += ki[j] * wi[j];
        for (size_t j = 0; j < nc; j++)
            qv += kq[j] * wq[j];
        iq_out[2u * i] = iv;
        iq_out[2u * i + 1u] = sign * qv;
    }
}

/* Push one raw sample through the lookahead AGC.  Returns 1 if an output
 * sample was emitted into out[0..1], 0 otherwise. */
static size_t voice_filter_agc_push(voice_filter_t *v, double re, double im,
                                    int dummy, float *out)
{
    const uint64_t W = AGC_HALF;
    const uint64_t n = v->agc_n++;
    const unsigned slot = (unsigned)(n & AGC_RING_MASK);
    double cval = AGC_MAX_GAIN;

    if (!dummy) {
        v->agc_raw_re[slot] = re;
        v->agc_raw_im[slot] = im;
        v->raw_valid++;
        double a = hypot(re, im);
        if (a > v->agc_pk)
            v->agc_pk = a;
        else
            v->agc_pk = a + (v->agc_pk - a) * v->agc_decay;
        if (v->agc_pk > 1e-12)
            cval = v->gain / v->agc_pk;
        if (cval > AGC_MAX_GAIN)
            cval = AGC_MAX_GAIN;
    }
    v->agc_c[slot] = cval;

    /* f[n - W] = min c[j] over j in [n - 2W, n].  Negative j are absent
     * past samples and carry the maximum gain bound. */
    double fmin = AGC_MAX_GAIN;
    uint64_t j0 = n > 2u * W ? n - 2u * W : 0u;
    for (uint64_t j = j0; j <= n; j++) {
        double cv = v->agc_c[(unsigned)(j & AGC_RING_MASK)];
        if (cv < fmin)
            fmin = cv;
    }
    v->agc_f[slot] = fmin;  /* slot = (center + W) mod cap */

    if (n < 2u * W)
        return 0;
    uint64_t k = n - 2u * W;
    if (k >= v->raw_valid)
        return 0;

    double sum = 0.0;
    for (uint64_t q = k; q <= n; q++)
        sum += v->agc_f[(unsigned)(q & AGC_RING_MASK)];
    double g = sum / (double)(2u * W + 1u);

    size_t fade = v->fade;
    double env = 1.0;
    if (fade > 0 && k < fade)
        env = 0.5 - 0.5 * cos(M_PI * (double)k / (double)fade);
    if (v->ending && fade > 0 && k + fade >= v->total_in) {
        uint64_t q = v->total_in - 1u - k;
        if (q < fade) {
            double r = 0.5 - 0.5 * cos(M_PI * (double)q / (double)fade);
            if (r < env)
                env = r;
        }
    }
    double gg = g * env;
    unsigned rslot = (unsigned)(k & AGC_RING_MASK);
    out[0] = (float)(v->agc_raw_re[rslot] * gg);
    out[1] = (float)(v->agc_raw_im[rslot] * gg);
    return 1;
}

/* Append n PCM samples and emit up to n IQ samples (filter + AGC delay). */
static size_t voice_filter_feed(voice_filter_t *v, const float *pcm, size_t n,
                                float *iq_out)
{
    if (n == 0)
        return 0;
    uint64_t mask = v->ring_mask;
    for (size_t i = 0; i < n; i++)
        v->ring[(v->total_in + i) & mask] = pcm[i];
    v->total_in += n;
    if (v->total_in <= 2u * v->d)
        return 0;
    uint64_t avail = v->total_in - 2u * v->d - v->computed;
    if (avail == 0)
        return 0;
    if (avail > 4096u) {
        fprintf(stderr, "stream: filter batch too large (%llu)\n",
                (unsigned long long)avail);
        return 0;
    }
    voice_filter_compute_raw(v, v->computed, (size_t)avail, v->raw_tmp);
    v->computed += avail;
    size_t outn = 0;
    for (size_t i = 0; i < (size_t)avail; i++) {
        if (voice_filter_agc_push(v, v->raw_tmp[2u * i],
                                  v->raw_tmp[2u * i + 1u], 0,
                                  iq_out + 2u * outn))
            outn++;
    }
    return outn;
}

/* Flush the remaining filter outputs using zero future samples, run the
 * AGC lookahead out, and apply the 5 ms tail fade. */
static size_t voice_filter_flush(voice_filter_t *v, float *iq_out)
{
    size_t outn = 0;
    v->ending = 1;
    if (v->total_in > v->computed) {
        size_t m = (size_t)(v->total_in - v->computed);
        if (m > 4096u)
            m = 4096u;
        voice_filter_compute_raw(v, v->computed, m, v->raw_tmp);
        v->computed += m;
        for (size_t i = 0; i < m; i++) {
            if (voice_filter_agc_push(v, v->raw_tmp[2u * i],
                                      v->raw_tmp[2u * i + 1u], 0,
                                      iq_out + 2u * outn))
                outn++;
        }
    }
    for (size_t i = 0; i < 2u * AGC_HALF; i++) {
        if (voice_filter_agc_push(v, 0.0, 0.0, 1, iq_out + 2u * outn))
            outn++;
    }
    return outn;
}

/* ------------------------------------------------------------------ */
/* Shared pipeline state.                                             */

typedef struct {
    const char *input_path;
    double f_c;
    int usb;
    double highpass, lowpass, damping, drive;
    unsigned rf_rate;
    live_submit_fn submit;
    void *submit_ctx;
    live_stop_fn should_stop;
    void *stop_ctx;
    live_finish_fn finish_tx;
    void *finish_ctx;
    live_stream_stats_t *stats;

    voice_filter_t filter;

    atomic_int stop;
    atomic_int failed;
    char err[256];
    pthread_mutex_t err_m;

    /* IQ ring (interleaved samples) */
    float *iq_ring;
    size_t iq_head, iq_tail;  /* absolute sample counters */
    size_t iq_count;
    int iq_eof;
    pthread_mutex_t iq_m;
    pthread_cond_t iq_ne, iq_nf;

    /* RF blocks (two are combined into each cyclic DMA period) */
    uint32_t *rf_slots[NRF_SLOTS];
    unsigned char *tx_period;
    size_t rf_head, rf_tail;
    int rf_eof;
    pthread_mutex_t rf_m;
    pthread_cond_t rf_r, rf_f;
    unsigned lock_mask;

    double start_ms;
    double first_submit_ms;
    double last_submit_ms;
} live_ctx_t;

enum {
    STREAM_LOCK_ERR_M = 1u << 0,
    STREAM_LOCK_IQ_M = 1u << 1,
    STREAM_LOCK_IQ_NE = 1u << 2,
    STREAM_LOCK_IQ_NF = 1u << 3,
    STREAM_LOCK_RF_M = 1u << 4,
    STREAM_LOCK_RF_R = 1u << 5,
    STREAM_LOCK_RF_F = 1u << 6
};

static int stop_requested(live_ctx_t *c)
{
    if (atomic_load_explicit(&c->stop, memory_order_acquire))
        return 1;
    if (c->should_stop && c->should_stop(c->stop_ctx)) {
        atomic_store_explicit(&c->stop, 1, memory_order_release);
        return 1;
    }
    return 0;
}

static void fail_ctx(live_ctx_t *c, const char *msg)
{
    pthread_mutex_lock(&c->err_m);
    if (!atomic_load_explicit(&c->failed, memory_order_relaxed)) {
        atomic_store_explicit(&c->failed, 1, memory_order_release);
        snprintf(c->err, sizeof(c->err), "%s", msg);
    }
    pthread_mutex_unlock(&c->err_m);
    atomic_store_explicit(&c->stop, 1, memory_order_release);
}

static uint32_t quant_step_for(double f_c)
{
    return (uint32_t)((f_c / (double)RF_RATE) * 4294967296.0 + 0.5);
}

/* ------------------------------------------------------------------ */
/* Audio decode + streaming filter thread.                            */

static void *audio_thread_fn(void *arg)
{
    live_ctx_t *c = arg;
    pin_cpu(2);
    audio_stream_t as;
    if (audio_stream_open(&as, c->input_path, VOICE_FS) != 0) {
        fail_ctx(c, "failed to start audio decode");
        pthread_mutex_lock(&c->iq_m);
        c->iq_eof = 1;
        pthread_cond_broadcast(&c->iq_ne);
        pthread_mutex_unlock(&c->iq_m);
        return NULL;
    }
    float *pcm = malloc(AUDIO_BATCH * sizeof(float));
    float *iq = malloc(2u * (AUDIO_BATCH + 2u * 1024u) * sizeof(float));
    if (!pcm || !iq) {
        fail_ctx(c, "out of memory in audio thread");
        free(pcm); free(iq);
        audio_stream_close(&as);
        pthread_mutex_lock(&c->iq_m);
        c->iq_eof = 1;
        pthread_cond_broadcast(&c->iq_ne);
        pthread_mutex_unlock(&c->iq_m);
        return NULL;
    }

    while (!stop_requested(c)) {
        ssize_t n = audio_stream_read(&as, pcm, AUDIO_BATCH);
        if (n < 0) {
            fail_ctx(c, "audio frame read error");
            break;
        }
        if (n > 0) {
            size_t niq = voice_filter_feed(&c->filter, pcm, (size_t)n, iq);
            if (niq > 0) {
                size_t left = niq;
                size_t pos = 0;
                pthread_mutex_lock(&c->iq_m);
                while (left > 0) {
                    while (!stop_requested(c) &&
                           IQ_RING_SAMPLES - c->iq_count < left) {
                        struct timespec ts;
                        make_ts_timeout(&ts, 50);
                        pthread_cond_timedwait(&c->iq_nf, &c->iq_m, &ts);
                    }
                    if (stop_requested(c))
                        break;
                    size_t space = IQ_RING_SAMPLES - c->iq_count;
                    size_t take = left < space ? left : space;
                    for (size_t i = 0; i < take; i++) {
                        size_t idx = (c->iq_tail + i) % IQ_RING_SAMPLES;
                        c->iq_ring[2u * idx] = iq[2u * (pos + i)];
                        c->iq_ring[2u * idx + 1u] = iq[2u * (pos + i) + 1u];
                    }
                    c->iq_tail += take;
                    c->iq_count += take;
                    pos += take;
                    left -= take;
                    pthread_cond_broadcast(&c->iq_ne);
                }
                pthread_mutex_unlock(&c->iq_m);
                if (atomic_load_explicit(&c->failed, memory_order_acquire))
                    break;
                c->stats->iq_samples += niq;
            }
            if (n > 0 && n < AUDIO_BATCH && as.eof)
                break;
            continue;
        }
        /* n == 0: EOF (or partial carry at EOF) */
        if (as.eof)
            break;
    }

    if (!atomic_load_explicit(&c->failed, memory_order_acquire) &&
        !atomic_load_explicit(&c->stop, memory_order_acquire)) {
        size_t m = voice_filter_flush(&c->filter, iq);
        if (m > 0) {
            pthread_mutex_lock(&c->iq_m);
            for (size_t i = 0; i < m; i++) {
                while (!stop_requested(c) &&
                       c->iq_count >= IQ_RING_SAMPLES) {
                    struct timespec ts;
                    make_ts_timeout(&ts, 50);
                    pthread_cond_timedwait(&c->iq_nf, &c->iq_m, &ts);
                }
                if (stop_requested(c))
                    break;
                size_t idx = c->iq_tail % IQ_RING_SAMPLES;
                c->iq_ring[2u * idx] = iq[2u * i];
                c->iq_ring[2u * idx + 1u] = iq[2u * i + 1u];
                c->iq_tail++;
                c->iq_count++;
            }
            pthread_cond_broadcast(&c->iq_ne);
            pthread_mutex_unlock(&c->iq_m);
            c->stats->iq_samples += m;
        }
    }
    free(pcm);
    free(iq);
    int close_ret = audio_stream_close(&as);
    if (close_ret != 0 &&
        !atomic_load_explicit(&c->stop, memory_order_acquire) &&
        !atomic_load_explicit(&c->failed, memory_order_acquire))
        fail_ctx(c, "audio decoder failed");
    pthread_mutex_lock(&c->iq_m);
    c->iq_eof = 1;
    pthread_cond_broadcast(&c->iq_ne);
    pthread_mutex_unlock(&c->iq_m);
    return NULL;
}

/* ------------------------------------------------------------------ */
/* Fused modulator + BP sigma-delta quantizer.                        */

/* Copy one block of 301 IQ samples from the ring and consume 300. */
static int iq_take_block(live_ctx_t *c, float *local301)
{
    pthread_mutex_lock(&c->iq_m);
    while (!stop_requested(c) &&
           !(c->iq_count >= IQ_LOOKAHEAD || c->iq_eof)) {
        struct timespec ts;
        make_ts_timeout(&ts, 50);
        pthread_cond_timedwait(&c->iq_ne, &c->iq_m, &ts);
    }
    if (atomic_load_explicit(&c->stop, memory_order_acquire) ||
        (c->iq_count == 0 && c->iq_eof)) {
        pthread_mutex_unlock(&c->iq_m);
        return 0;
    }
    size_t avail = c->iq_count;
    size_t have = avail >= IQ_LOOKAHEAD ? IQ_LOOKAHEAD : avail;
    for (size_t i = 0; i < IQ_LOOKAHEAD; i++) {
        if (i < have) {
            size_t idx = (c->iq_head + i) % IQ_RING_SAMPLES;
            local301[2u * i] = c->iq_ring[2u * idx];
            local301[2u * i + 1u] = c->iq_ring[2u * idx + 1u];
        } else {
            /* End of stream: hold the last sample for the fractional
             * endpoint (offline interpolator clamps k+1 to n-1 too). */
            local301[2u * i] = local301[2u * (have - 1u)];
            local301[2u * i + 1u] = local301[2u * (have - 1u) + 1u];
        }
    }
    size_t consume = have > IQ_PER_BLOCK ? IQ_PER_BLOCK : have;
    c->iq_head += consume;
    c->iq_count -= consume;
    pthread_cond_broadcast(&c->iq_nf);
    pthread_mutex_unlock(&c->iq_m);
    return 1;
}

/* Generate 2,500,000 modulated samples from 301 IQ samples (300 used)
 * and quantize them to 78,125 packed words in the same pass.  Tiling the
 * 10 MB intermediate s[] array through DRAM cost ~1.6 GB/s and measurably
 * raised the transmitted sideband noise on the Pi. */
static void modulate_iq_block(const float *iq301, uint32_t *w,
                              uint64_t *phase_p, uint32_t step,
                              float c, float r2,
                              float *v1, float *v2, float *yp)
{
    uint64_t phase = *phase_p;
    const float stepf = 3.0f / 25000.0f;
    float a1 = *v1, a2 = *v2, yp0 = *yp;
    uint32_t bits = 0;
    int nbits = 0;
    size_t widx = 0;

    for (unsigned q = 0; q < 100u; q++) {
        const float *p = iq301 + 2u * (3u * q);
        float i0 = p[0], q0 = p[1];
        float i1 = p[2], q1 = p[3];
        float i2 = p[4], q2 = p[5];
        float i3 = p[6], q3 = p[7];
        float di0 = i1 - i0, dq0 = q1 - q0;
        float di1 = i2 - i1, dq1 = q2 - q1;
        float di2 = i3 - i2, dq2 = q3 - q2;
        for (int seg = 0; seg < 3; seg++) {
            int len = seg == 0 ? 8334 : 8333;
            float I0 = seg == 0 ? i0 : (seg == 1 ? i1 : i2);
            float Q0 = seg == 0 ? q0 : (seg == 1 ? q1 : q2);
            float dI = seg == 0 ? di0 : (seg == 1 ? di1 : di2);
            float dQ = seg == 0 ? dq0 : (seg == 1 ? dq1 : dq2);
            float x = seg == 0 ? 0.0f :
                      (seg == 1 ? 2.0f / 25000.0f : 1.0f / 25000.0f);
            for (int j = 0; j < len; j++) {
                float I = I0 + dI * x;
                float Q = Q0 + dQ * x;
                x += stepf;
                phase += step;
                unsigned idx = (uint32_t)phase >> (32u - SIN16_BITS);
                float s = I * cos16[idx] - Q * sin16[idx];
                float v = c * a1 - r2 * a2 + s - yp0;
                int y = (v >= 0.0f);
                bits = (bits << 1) | (uint32_t)y;
                a2 = a1;
                a1 = v;
                yp0 = y ? 1.0f : -1.0f;
                if (++nbits == 32) {
                    w[widx++] = bits;
                    bits = 0;
                    nbits = 0;
                }
            }
        }
    }
    if (nbits > 0)
        w[widx++] = bits << (32 - nbits);
    *phase_p = phase;
    *v1 = a1; *v2 = a2; *yp = yp0;
}

static void *mod_thread_fn(void *arg)
{
    live_ctx_t *c = arg;
    pin_cpu(0);
    float r = (float)c->damping;
    float cf = 2.0f * r *
               (float)cos(2.0 * M_PI * c->f_c / (double)RF_RATE);
    float r2 = r * r;
    float v1 = 0.0f, v2 = 0.0f, yp = 0.0f;
    float *local = malloc(2u * IQ_LOOKAHEAD * sizeof(float));
    if (!local) {
        fail_ctx(c, "out of memory in modulator");
        goto done;
    }
    uint64_t phase = 0;
    uint32_t step = quant_step_for(c->f_c);

    while (!stop_requested(c)) {
        if (!iq_take_block(c, local))
            break;
        pthread_mutex_lock(&c->rf_m);
        while (!stop_requested(c) &&
               c->rf_tail - c->rf_head >= NRF_SLOTS) {
            struct timespec ts;
            make_ts_timeout(&ts, 50);
            pthread_cond_timedwait(&c->rf_f, &c->rf_m, &ts);
        }
        if (stop_requested(c)) {
            pthread_mutex_unlock(&c->rf_m);
            break;
        }
        size_t ridx = c->rf_tail % NRF_SLOTS;
        uint32_t *rbuf = c->rf_slots[ridx];
        pthread_mutex_unlock(&c->rf_m);

        modulate_iq_block(local, rbuf, &phase, step, cf, r2,
                          &v1, &v2, &yp);

        pthread_mutex_lock(&c->rf_m);
        c->rf_tail++;
        c->stats->s_blocks++;
        pthread_cond_broadcast(&c->rf_r);
        pthread_mutex_unlock(&c->rf_m);
    }
    free(local);
done:
    pthread_mutex_lock(&c->rf_m);
    c->rf_eof = 1;
    pthread_cond_broadcast(&c->rf_r);
    pthread_mutex_unlock(&c->rf_m);
    return NULL;
}

/* ------------------------------------------------------------------ */
/* TX thread.                                                         */

static void *tx_thread_fn(void *arg)
{
    live_ctx_t *c = arg;
    pin_cpu(1);
    int started = 0;
    int prefilled = 0;
    int waiting_empty = 0;
    double wait_start = 0.0;
    live_tx_budget_t budget = {0};

    for (;;) {
        size_t period_blocks = 0;
        int underrun = 0;
        int stopping = 0;

        /* Gather two 12.5 ms RF blocks into one 25 ms cyclic period. */
        while (period_blocks < LIVE_BLOCKS_PER_PERIOD) {
            int have_block = 0;
            int no_more = 0;

            pthread_mutex_lock(&c->rf_m);
            for (;;) {
                if (stop_requested(c))
                    break;
                size_t avail = c->rf_tail - c->rf_head;
                if (waiting_empty && (avail > 0 || c->rf_eof)) {
                    double dur = now_ms() - wait_start;
                    if (dur > 0.2) {
                        c->stats->tx_empty_waits++;
                        if (dur > c->stats->tx_max_empty_ms)
                            c->stats->tx_max_empty_ms = dur;
                    }
                    waiting_empty = 0;
                }
                if (!prefilled) {
                    if (!c->rf_eof && avail < NRF_SLOTS) {
                        /* Build a full producer lead before starting
                         * the DMA ring. */
                    } else {
                        prefilled = 1;
                    }
                }
                if (prefilled) {
                    if (avail > 0) {
                        have_block = 1;
                        break;
                    }
                    if (c->rf_eof) {
                        no_more = 1;
                        break;
                    }
                    /* Producer alive but no block: stop while at least
                     * half the ring airtime of committed RF remains.
                     * The budget is anchored to DMA progress, not to this
                     * wait, so a block arriving mid-period cannot reset
                     * it while the second block is still missing. */
                    if (!waiting_empty) {
                        waiting_empty = 1;
                        wait_start = now_ms();
                    }
                    if (live_tx_starved(&budget, now_ms())) {
                        underrun = 1;
                        break;
                    }
                }
                struct timespec ts;
                make_ts_timeout(&ts, 20);
                pthread_cond_timedwait(&c->rf_r, &c->rf_m, &ts);
            }
            if (waiting_empty) {
                double dur = now_ms() - wait_start;
                if (dur > 0.2) {
                    c->stats->tx_empty_waits++;
                    if (dur > c->stats->tx_max_empty_ms)
                        c->stats->tx_max_empty_ms = dur;
                }
                waiting_empty = 0;
            }
            stopping = stop_requested(c);
            if (have_block && !stopping && !underrun) {
                size_t idx = c->rf_head % NRF_SLOTS;
                memcpy(c->tx_period + period_blocks * LIVE_RF_BLOCK_BYTES,
                       c->rf_slots[idx], LIVE_RF_BLOCK_BYTES);
                c->rf_head++;
                period_blocks++;
                pthread_cond_broadcast(&c->rf_f);
            }
            pthread_mutex_unlock(&c->rf_m);

            if (underrun)
                break;
            if (stopping)
                break;
            if (no_more)
                break;
        }

        if (underrun) {
            fail_ctx(c, "DMA underrun: input stalled before cyclic ring wrap");
            break;
        }
        if (stopping)
            break;
        if (period_blocks == 0)
            break;
        if (period_blocks < LIVE_BLOCKS_PER_PERIOD) {
            /* Odd final block at EOF: complete the period with silence. */
            size_t off = period_blocks * LIVE_RF_BLOCK_BYTES;
            memset(c->tx_period + off, 0, LIVE_RF_PERIOD_BYTES - off);
        }

        double issue_ms = now_ms();
        if (!started) {
            started = 1;
            c->first_submit_ms = issue_ms;
            c->stats->start_latency_ms = issue_ms - c->start_ms;
        }
        int ret = c->submit(c->submit_ctx, c->tx_period,
                            LIVE_RF_PERIOD_BYTES);
        double t1 = now_ms();
        if (ret != 0) {
            if (!stop_requested(c))
                fail_ctx(c, "RF submit failed");
            break;
        }
        live_tx_note_submit(&budget, issue_ms);
        c->last_submit_ms = t1;
        c->stats->rf_blocks += period_blocks;
        c->stats->rf_chunks++;
        c->stats->rf_bytes += period_blocks * LIVE_RF_BLOCK_BYTES;
        if (period_blocks < LIVE_BLOCKS_PER_PERIOD)
            break;
    }

    if (started && !stop_requested(c) &&
        !atomic_load_explicit(&c->failed, memory_order_acquire)) {
        /* Fill the cyclic ring with zero periods.  The final submission
         * blocks until the oldest valid period has completed, so every
         * valid period has played when the flush returns; the SM can then
         * be disabled without wrapping onto old RF. */
        unsigned char *zero_period = calloc(1, LIVE_RF_PERIOD_BYTES);
        if (!zero_period) {
            fail_ctx(c, "out of memory allocating zero RF period");
        } else {
            for (unsigned i = 0; i < LIVE_DMA_PERIODS; i++) {
                if (stop_requested(c))
                    break;
                if (c->submit(c->submit_ctx, zero_period,
                              LIVE_RF_PERIOD_BYTES) != 0) {
                    if (!stop_requested(c))
                        fail_ctx(c, "RF drain submit failed");
                    break;
                }
            }
            free(zero_period);
        }
    }
    if (c->finish_tx)
        c->finish_tx(c->finish_ctx);
    return NULL;
}

/* ------------------------------------------------------------------ */
/* Lifecycle.                                                         */

static int alloc_pipeline(live_ctx_t *c)
{
    memset(c, 0, sizeof(*c));
    atomic_init(&c->stop, 0);
    atomic_init(&c->failed, 0);
    c->input_path = NULL;
    c->submit = NULL;
    c->stats = NULL;
    c->err[0] = 0;
    if (pthread_mutex_init(&c->err_m, NULL) != 0)
        return -1;
    c->lock_mask |= STREAM_LOCK_ERR_M;
    if (pthread_mutex_init(&c->iq_m, NULL) != 0)
        return -1;
    c->lock_mask |= STREAM_LOCK_IQ_M;
    if (pthread_cond_init(&c->iq_ne, NULL) != 0)
        return -1;
    c->lock_mask |= STREAM_LOCK_IQ_NE;
    if (pthread_cond_init(&c->iq_nf, NULL) != 0)
        return -1;
    c->lock_mask |= STREAM_LOCK_IQ_NF;
    if (pthread_mutex_init(&c->rf_m, NULL) != 0)
        return -1;
    c->lock_mask |= STREAM_LOCK_RF_M;
    if (pthread_cond_init(&c->rf_r, NULL) != 0)
        return -1;
    c->lock_mask |= STREAM_LOCK_RF_R;
    if (pthread_cond_init(&c->rf_f, NULL) != 0)
        return -1;
    c->lock_mask |= STREAM_LOCK_RF_F;

    c->iq_ring = calloc(2u * IQ_RING_SAMPLES, sizeof(float));
    if (!c->iq_ring)
        return -1;
    for (unsigned i = 0; i < NRF_SLOTS; i++) {
        c->rf_slots[i] = malloc(RF_BLOCK_BYTES);
        if (!c->rf_slots[i])
            return -1;
    }
    c->tx_period = malloc(LIVE_RF_PERIOD_BYTES);
    if (!c->tx_period)
        return -1;
    return 0;
}

static void free_pipeline(live_ctx_t *c, int filter_init)
{
    if (filter_init)
        voice_filter_free(&c->filter);
    free(c->iq_ring);
    for (unsigned i = 0; i < NRF_SLOTS; i++)
        free(c->rf_slots[i]);
    free(c->tx_period);
    if (c->lock_mask & STREAM_LOCK_ERR_M)
        pthread_mutex_destroy(&c->err_m);
    if (c->lock_mask & STREAM_LOCK_IQ_M)
        pthread_mutex_destroy(&c->iq_m);
    if (c->lock_mask & STREAM_LOCK_IQ_NE)
        pthread_cond_destroy(&c->iq_ne);
    if (c->lock_mask & STREAM_LOCK_IQ_NF)
        pthread_cond_destroy(&c->iq_nf);
    if (c->lock_mask & STREAM_LOCK_RF_M)
        pthread_mutex_destroy(&c->rf_m);
    if (c->lock_mask & STREAM_LOCK_RF_R)
        pthread_cond_destroy(&c->rf_r);
    if (c->lock_mask & STREAM_LOCK_RF_F)
        pthread_cond_destroy(&c->rf_f);
}

int live_stream_run(const char *input_path, double f_c, int usb,
                    double highpass, double lowpass, double damping,
                    double drive, unsigned rf_rate,
                    live_submit_fn submit, void *submit_ctx,
                    live_stop_fn should_stop, void *stop_ctx,
                    live_finish_fn finish_tx, void *finish_ctx,
                    live_stream_stats_t *stats)
{
    if (!stats)
        return -1;
    memset(stats, 0, sizeof(*stats));
    if (!input_path || !submit)
        return -1;
    if (rf_rate != RF_RATE) {
        fprintf(stderr, "stream: live mode requires --rf-rate 200000000\n");
        return -1;
    }
    double lo_off = 0.0, hi_off = 0.0;
    rf_ssb_offsets(usb, lowpass, &lo_off, &hi_off);
    if (!rf_direct_band_ok(f_c, (double)RF_RATE, lo_off, hi_off) ||
        !isfinite(highpass) || !isfinite(lowpass) || !isfinite(damping) ||
        highpass <= 0.0 || lowpass <= highpass ||
        lowpass >= 0.45 * (double)VOICE_FS ||
        !(damping > 0.0) || damping > 1.0) {
        fprintf(stderr, "stream: invalid frequency/sideband or filter parameters\n");
        return -1;
    }
    if (!(drive > 0.0) || drive > 1.0) {
        fprintf(stderr, "stream: live drive/gain must be in (0,1]\n");
        return -1;
    }
    init_sin16();

    live_ctx_t *c = calloc(1, sizeof(*c));
    if (!c)
        return -1;
    int filter_init = 0;
    if (alloc_pipeline(c) != 0) {
        fprintf(stderr, "stream: out of memory allocating rings\n");
        free_pipeline(c, 0);
        free(c);
        return -1;
    }
    c->input_path = input_path;
    c->f_c = f_c;
    c->usb = usb;
    c->highpass = highpass;
    c->lowpass = lowpass;
    c->damping = damping;
    c->drive = drive;
    c->rf_rate = rf_rate;
    c->submit = submit;
    c->submit_ctx = submit_ctx;
    c->should_stop = should_stop;
    c->stop_ctx = stop_ctx;
    c->finish_tx = finish_tx;
    c->finish_ctx = finish_ctx;
    c->stats = stats;
    if (voice_filter_init(&c->filter, VOICE_FS, highpass, lowpass, usb,
                          drive) != 0) {
        fprintf(stderr, "stream: filter init failed\n");
        free_pipeline(c, 0);
        free(c);
        return -1;
    }
    filter_init = 1;
    c->start_ms = now_ms();

    pthread_t t_audio, t_mod, t_tx;
    int have_audio = 0, have_mod = 0, have_tx = 0;
    int result = -1;
    if (pthread_create(&t_audio, NULL, audio_thread_fn, c) != 0)
        goto launch_fail;
    have_audio = 1;
    if (pthread_create(&t_mod, NULL, mod_thread_fn, c) != 0)
        goto launch_fail;
    have_mod = 1;
    if (pthread_create(&t_tx, NULL, tx_thread_fn, c) != 0)
        goto launch_fail;
    have_tx = 1;

    pthread_join(t_audio, NULL);
    pthread_join(t_mod, NULL);
    pthread_join(t_tx, NULL);

    double end_ms = now_ms();
    int failed = atomic_load_explicit(&c->failed, memory_order_acquire);
    if (failed) {
        pthread_mutex_lock(&c->err_m);
        if (c->err[0])
            fprintf(stderr, "stream: %s\n", c->err);
        pthread_mutex_unlock(&c->err_m);
    }
    stats->failed = failed;
    stats->wall_ms = end_ms - c->start_ms;
    stats->rf_air_ms = (double)stats->rf_blocks * 12.5;
    double span = c->last_submit_ms - c->first_submit_ms;
    if (stats->rf_chunks > LIVE_DMA_PERIODS) {
        double per_air = (double)LIVE_RF_PERIOD_BYTES * 8.0 /
                         (double)rf_rate * 1000.0;
        double ideal_span = (double)(stats->rf_chunks - LIVE_DMA_PERIODS) *
                            per_air;
        stats->tx_submit_span_ms = span;
        stats->overrun_ms = span - ideal_span;
    } else if (stats->rf_chunks > 0) {
        stats->tx_submit_span_ms = span;
        stats->overrun_ms = 0.0;
    }
    result = failed ? -1 : 0;
    goto cleanup;

launch_fail:
    atomic_store_explicit(&c->stop, 1, memory_order_release);
    if (have_tx) pthread_join(t_tx, NULL);
    if (have_mod) pthread_join(t_mod, NULL);
    if (have_audio) pthread_join(t_audio, NULL);
    fprintf(stderr, "stream: thread creation failed\n");
cleanup:
    free_pipeline(c, filter_init);
    free(c);
    return result;
}
