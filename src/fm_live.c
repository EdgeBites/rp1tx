/* fm_live.c - real-time NBFM voice streaming for rp1tx.
 *
 * Audio thread:  ffmpeg -> 24 kS/s mono -> 3 kHz Hamming FIR low-pass
 *                (a 1 ms beginning/end amplitude ramp) -> audio ring.
 * Mod thread:    takes fixed audio blocks, FM-modulates with deviation
 *                --dev and runs a Q15 fixed-point direct-RF band-pass
 *                sigma-delta.  By default the slowest valid integer
 *                divider (2..16) whose 200/N Mbit/s rate keeps 2.8x
 *                headroom over carrier + deviation is chosen; if none fits
 *                (50 MHz), the legacy fractional 191.76 Mbit/s
 *                (1 + 11/256) clock and 639,200-byte blocks are retained.
 * TX (main):     feeds one RF block per period directly into a 16-period
 *                kernel cyclic DMA ring (no per-block user copy).
 */
#define _GNU_SOURCE
#include "fm_live.h"
#include "audio.h"
#include "pio_programs.h"
#include "rp1_pio.h"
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

#include <misc/rp1_pio_if.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

#define FM_SM 0
#define FM_IN_RATE 24000u
/* The RP1 PIO SM runs from a fractional divider (1 + 11/256) so the
 * 191.76 Mbit/s RF bit clock keeps its fs/4 image (~47.94 MHz) well
 * away from a 50 MHz carrier.  The sigma-delta generator uses the exact
 * divided rate, and 7990 RF samples per 24 kHz audio sample (effective
 * audio clock 24000.0375 Hz, 1.6 ppm high) keeps blocks word-aligned. */
#define FM_RF_DIV_FRAC 11u
#define FM_RF_RATE (200000000.0 * 256.0 / (256.0 + (double)FM_RF_DIV_FRAC))
#define FM_RF_PER_SAMPLE 7990u
#define FM_BLOCK_SAMPLES 640u
#define FM_BLOCK_BITS (FM_BLOCK_SAMPLES * FM_RF_PER_SAMPLE)
#define FM_BLOCK_WORDS (FM_BLOCK_BITS / 32u)
#define FM_BLOCK_BYTES (FM_BLOCK_WORDS * 4u)
#define FM_RING_BLOCKS 16u
#define FM_CYCLIC_PERIOD FM_BLOCK_BYTES
#define FM_CYCLIC_PERIODS 16u
#define FM_AUDIO_RING 32768u
#define FM_FIR_TAPS 255
#define FM_FIR_HIST 256u
#define FM_LP 3000.0
#define FM_FADE 24u
#define FM_SIN_BITS 16u
#define FM_SIN_SIZE (1u << FM_SIN_BITS)
#define FM_FIX_BITS 15
#define FM_FIX_ONE (1 << FM_FIX_BITS)
/* Bound the error-feedback state so pathological/out-of-notch carriers
 * cannot overflow int32_t.  Normal validated operation stays well below. */
#define FM_Q_LIMIT (16 * FM_FIX_ONE)

#define FM_INT_DIV_MIN 2u
#define FM_INT_DIV_MAX 16u
#define FM_INT_BLOCK_MIN_SAMPLES 384u
/* The existing four-zero error-feedback NTF becomes clamp-unstable when the
 * carrier approaches Nyquist: an instrumented modulator bench measured zero
 * clamps at 14.1 MHz with divider 5 (carrier/bit-rate 0.3525) and hundreds of
 * thousands per 10 blocks with dividers 6/7 (0.423/0.4935).  Keep an explicit
 * integer-divider request below this conservative ratio; otherwise the RF is
 * visibly noisy even though the stream runs. */
#define FM_INT_MAX_CARRIER_RATIO 0.36
/* Automatic live-FM selection: pick the slowest integer divider whose bit
 * rate keeps 2.8x headroom above the highest occupied frequency
 * (carrier + deviation).  Exact 14/5 avoids a decimal boundary constant.
 * When no integer divider qualifies, retain the historical fractional
 * 191.76 Mbit/s clock (for example at 50 MHz). */
#define FM_AUTO_RATE_NUM 14u
#define FM_AUTO_RATE_DEN 5u

/* Runtime RF-clock plan.  The legacy plan keeps the original fixed 7990
 * RF bits per 24 kHz sample and its bit-exact test hash.  Integer PIO
 * dividers use a rational bit-per-audio-sample count; a block length is
 * chosen so the total is an exact multiple of 256 bits (32-byte aligned
 * cyclic-DMA period and whole packed 32-bit words). */
typedef struct {
    double rf_rate;
    unsigned block_samples;
    size_t block_bits;
    size_t block_bytes;
    uint32_t div_int;
    uint32_t div_frac;
    unsigned bits_fixed;      /* nonzero: constant bits per audio sample */
    uint64_t bits_num;        /* else exact rational bits/sample = num/den */
    uint64_t bits_den;
} fm_rate_plan_t;

static void fm_rate_plan_legacy(fm_rate_plan_t *p)
{
    memset(p, 0, sizeof(*p));
    p->rf_rate = FM_RF_RATE;
    p->block_samples = FM_BLOCK_SAMPLES;
    p->block_bits = FM_BLOCK_BITS;
    p->block_bytes = FM_BLOCK_BYTES;
    p->div_int = 1u;
    p->div_frac = FM_RF_DIV_FRAC;
    p->bits_fixed = FM_RF_PER_SAMPLE;
}

static uint64_t fm_gcd_u64(uint64_t a, uint64_t b)
{
    while (b) {
        uint64_t t = a % b;
        a = b;
        b = t;
    }
    return a;
}

static int fm_rate_plan_integer(unsigned div, fm_rate_plan_t *p,
                                char *err, size_t errlen)
{
    if (div < FM_INT_DIV_MIN || div > FM_INT_DIV_MAX) {
        if (err && errlen)
            snprintf(err, errlen, "--fm-div must be %u..%u (default is "
                     "the fractional 191.76 Mbit/s clock)",
                     FM_INT_DIV_MIN, FM_INT_DIV_MAX);
        return -1;
    }
    memset(p, 0, sizeof(*p));
    p->rf_rate = 200000000.0 / (double)div;
    p->div_int = div;
    p->div_frac = 0u;

    /* At a 200 MHz PIO clock, RF bits per 24 kHz audio sample are
     * 200000000 / (24000 * div) = 25000 / (3 * div). */
    uint64_t num = 25000u;
    uint64_t den = 3u * (uint64_t)div;
    uint64_t g = fm_gcd_u64(num, den);
    num /= g;
    den /= g;

    /* Total block bits are k*num when block_samples = k*den.  Require the
     * total to be a multiple of 256 bits: aligned DMA period and words. */
    uint64_t kstep = 256u / fm_gcd_u64(num, 256u);
    uint64_t kstart = (FM_INT_BLOCK_MIN_SAMPLES + den - 1u) / den;
    uint64_t k = ((kstart + kstep - 1u) / kstep) * kstep;
    uint64_t samples = k * den;
    uint64_t bits = k * num;
    if (samples > 32000u || bits % 256u != 0u ||
        bits / 8u > (1024u * 1024u)) {
        if (err && errlen)
            snprintf(err, errlen, "no practical aligned block geometry "
                     "for --fm-div %u", div);
        return -1;
    }
    p->block_samples = (unsigned)samples;
    p->block_bits = (size_t)bits;
    p->block_bytes = (size_t)(bits / 8u);
    p->bits_fixed = 0u;
    p->bits_num = num;
    p->bits_den = den;
    return 0;
}

static int fm_rate_plan_integer_checked(double f_c, double fm_dev, int fm_div,
                                        fm_rate_plan_t *p, char *err,
                                        size_t errlen)
{
    if (fm_rate_plan_integer((unsigned)fm_div, p, err, errlen) != 0)
        return -1;
    if (!rf_direct_band_ok(f_c, p->rf_rate, -fm_dev, fm_dev)) {
        if (err && errlen)
            snprintf(err, errlen, "--fm-div %d: carrier/modulation outside "
                     "direct-RF Nyquist (0-%.3f MHz)", fm_div,
                     p->rf_rate / 2e6);
        return -1;
    }
    if (f_c > FM_INT_MAX_CARRIER_RATIO * p->rf_rate) {
        if (err && errlen)
            snprintf(err, errlen, "--fm-div %d: carrier %.0f Hz is too close "
                     "to the %.0f Hz Nyquist edge for the band-pass "
                     "error-feedback modulator; use a smaller integer "
                     "divider", fm_div, f_c, p->rf_rate / 2.0);
        return -1;
    }
    return 0;
}

static int fm_rate_plan_legacy_checked(double f_c, double fm_dev,
                                       fm_rate_plan_t *p, char *err,
                                       size_t errlen)
{
    fm_rate_plan_legacy(p);
    if (!rf_direct_band_ok(f_c, p->rf_rate, -fm_dev, fm_dev)) {
        if (err && errlen)
            snprintf(err, errlen, "carrier/modulation outside direct-RF "
                     "Nyquist (0-%.3f MHz)", p->rf_rate / 2e6);
        return -1;
    }
    return 0;
}

static int fm_rate_plan_select(double f_c, double fm_dev, int fm_div,
                               fm_rate_plan_t *p, char *err, size_t errlen)
{
    if (fm_div == FM_LIVE_DIV_AUTO) {
        /* Slowest valid integer rate first, then fall back to the legacy
         * fractional clock when no integer divider gives 2.8x headroom. */
        for (int div = (int)FM_INT_DIV_MAX;
             div >= (int)FM_INT_DIV_MIN; div--) {
            fm_rate_plan_t cand;
            if (fm_rate_plan_integer_checked(f_c, fm_dev, div, &cand,
                                             NULL, 0) != 0)
                continue;
            if ((double)FM_AUTO_RATE_DEN * cand.rf_rate <
                (double)FM_AUTO_RATE_NUM * (f_c + fm_dev))
                continue;
            *p = cand;
            return 0;
        }
        return fm_rate_plan_legacy_checked(f_c, fm_dev, p, err, errlen);
    }
    if (fm_div == 0)
        return fm_rate_plan_legacy_checked(f_c, fm_dev, p, err, errlen);
    return fm_rate_plan_integer_checked(f_c, fm_dev, fm_div, p, err, errlen);
}

int fm_live_rate_select(double f_c, double fm_dev, int fm_div,
                        fm_live_rate_t *out, char *err, size_t errlen)
{
    fm_rate_plan_t plan;
    char local_err[160];
    local_err[0] = '\0';
    if (!out)
        return -1;
    if (fm_rate_plan_select(f_c, fm_dev, fm_div, &plan,
                            local_err, sizeof(local_err)) != 0) {
        if (err && errlen)
            snprintf(err, errlen, "%s", local_err[0] ? local_err :
                     "invalid frequency/deviation");
        return -1;
    }
    out->rf_rate = plan.rf_rate;
    out->div_int = plan.div_int;
    out->div_frac = plan.div_frac;
    return 0;
}

static int32_t fm_sin[FM_SIN_SIZE];
static int fm_sin_ready;
static double fm_sin_amp;

static double fm_now_ms(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (double)ts.tv_sec * 1e3 + (double)ts.tv_nsec * 1e-6;
}

static void fm_timeout(struct timespec *ts, long ms)
{
    clock_gettime(CLOCK_REALTIME, ts);
    ts->tv_sec += ms / 1000;
    ts->tv_nsec += (ms % 1000) * 1000000L;
    if (ts->tv_nsec >= 1000000000L) {
        ts->tv_sec++;
        ts->tv_nsec -= 1000000000L;
    }
}

/* Bound cyclic-DMA playout when the input producer stalls.  The deadline is
 * anchored to DMA start and committed periods, not to an individual wait,
 * so a briefly arriving block cannot reset it.  Stop while at least half the
 * 16-period cyclic ring's airtime remains, before the ring can wrap onto
 * old RF. */
static int fm_tx_starved(int started, double dma_start_ms,
                         uint64_t periods_fed, double block_air_ms,
                         double now_ms)
{
    if (!started)
        return 0;
    double committed_end_ms = dma_start_ms +
        (double)periods_fed * block_air_ms;
    double margin_ms = 0.5 * (double)FM_CYCLIC_PERIODS * block_air_ms;
    return now_ms >= committed_end_ms - margin_ms;
}

static void fm_pin_cpu(int cpu)
{
    long n = sysconf(_SC_NPROCESSORS_ONLN);
    if (n <= 1)
        return;
    cpu_set_t set;
    CPU_ZERO(&set);
    CPU_SET(cpu % (int)n, &set);
    (void)pthread_setaffinity_np(pthread_self(), sizeof(set), &set);
}

typedef struct {
    const char *input_path;
    double f_c;
    double fm_dev;
    int loop;
    fm_rate_plan_t plan;

    /* Audio ring */
    float audio[FM_AUDIO_RING];
    size_t ahead, atail, acount;
    int audio_eof;
    pthread_mutex_t am;
    pthread_cond_t ane, anf;

    /* RF block ring */
    uint32_t *rf[FM_RING_BLOCKS];
    size_t rhead, rtail;
    int rf_eof;
    pthread_mutex_t rm;
    pthread_cond_t rne, rnf;

    atomic_int stop;
    atomic_int failed;
    char err[256];
    pthread_mutex_t em;

    uint64_t audio_samples;
    uint64_t rf_blocks;
    unsigned lock_mask;
} fm_ctx_t;

enum {
    FM_LOCK_AM = 1u << 0,
    FM_LOCK_RM = 1u << 1,
    FM_LOCK_EM = 1u << 2,
    FM_LOCK_ANE = 1u << 3,
    FM_LOCK_ANF = 1u << 4,
    FM_LOCK_RNE = 1u << 5,
    FM_LOCK_RNF = 1u << 6
};

typedef struct {
    fm_ctx_t *c;
    live_stop_fn fn;
    void *sctx;
} fm_thread_arg_t;

static int fm_stopped(fm_ctx_t *c, live_stop_fn fn, void *ctx)
{
    if (atomic_load_explicit(&c->stop, memory_order_acquire))
        return 1;
    if (fn && fn(ctx)) {
        atomic_store_explicit(&c->stop, 1, memory_order_release);
        return 1;
    }
    return 0;
}

static void fm_wait_ms(fm_ctx_t *c, live_stop_fn fn, void *sctx, double ms)
{
    while (ms > 0.0 && !fm_stopped(c, fn, sctx)) {
        double slice = ms > 20.0 ? 20.0 : ms;
        struct timespec ts = {
            .tv_sec = 0,
            .tv_nsec = (long)(slice * 1e6)
        };
        if (ts.tv_nsec <= 0)
            ts.tv_nsec = 1000000;
        nanosleep(&ts, NULL);
        ms -= slice;
    }
}

static void fm_fail(fm_ctx_t *c, const char *msg)
{
    pthread_mutex_lock(&c->em);
    if (!atomic_load_explicit(&c->failed, memory_order_relaxed)) {
        atomic_store_explicit(&c->failed, 1, memory_order_release);
        snprintf(c->err, sizeof(c->err), "%s", msg);
    }
    pthread_mutex_unlock(&c->em);
    atomic_store_explicit(&c->stop, 1, memory_order_release);
    pthread_mutex_lock(&c->am);
    pthread_cond_broadcast(&c->ane);
    pthread_cond_broadcast(&c->anf);
    pthread_mutex_unlock(&c->am);
    pthread_mutex_lock(&c->rm);
    pthread_cond_broadcast(&c->rne);
    pthread_cond_broadcast(&c->rnf);
    pthread_mutex_unlock(&c->rm);
}

/* ------------------------- audio filtering ------------------------- */

typedef struct {
    double h[FM_FIR_TAPS];
    float hist[FM_FIR_HIST];
    size_t hpos;
    uint64_t proc_count;
    float pend[FM_FADE];
    size_t pend_cnt;
} fm_filt_t;

static void fm_filt_init(fm_filt_t *f)
{
    memset(f, 0, sizeof(*f));
    double sum = 0.0;
    const int taps = FM_FIR_TAPS;
    const int delay = taps / 2;
    for (int k = 0; k < taps; k++) {
        int m = k - delay;
        double sinc = (m == 0)
            ? (2.0 * FM_LP / (double)FM_IN_RATE)
            : sin(2.0 * M_PI * FM_LP * (double)m / (double)FM_IN_RATE) /
              (M_PI * (double)m);
        double win = 0.54 - 0.46 *
            cos(2.0 * M_PI * (double)k / (double)(taps - 1));
        f->h[k] = sinc * win;
        sum += f->h[k];
    }
    for (int k = 0; k < taps; k++)
        f->h[k] /= sum;
}

static float fm_filt_sample(fm_filt_t *f, float x)
{
    f->hist[f->hpos] = x;
    f->hpos = (f->hpos + 1u) & (FM_FIR_HIST - 1u);
    double acc = 0.0;
    size_t idx = f->hpos;
    for (int k = 0; k < FM_FIR_TAPS; k++) {
        idx = (idx - 1u) & (FM_FIR_HIST - 1u);
        acc += f->h[k] * (double)f->hist[idx];
    }
    return (float)acc;
}

static int fm_push_audio(fm_ctx_t *c, float s, live_stop_fn fn, void *sctx)
{
    pthread_mutex_lock(&c->am);
    while (!fm_stopped(c, fn, sctx) &&
           c->acount >= FM_AUDIO_RING) {
        struct timespec ts;
        fm_timeout(&ts, 50);
        pthread_cond_timedwait(&c->anf, &c->am, &ts);
    }
    if (fm_stopped(c, fn, sctx)) {
        pthread_mutex_unlock(&c->am);
        return -1;
    }
    c->audio[c->atail] = s;
    c->atail = (c->atail + 1u) % FM_AUDIO_RING;
    c->acount++;
    pthread_cond_broadcast(&c->ane);
    pthread_mutex_unlock(&c->am);
    return 0;
}

static int fm_audio_emit(fm_ctx_t *c, fm_filt_t *f, float y,
                         live_stop_fn fn, void *sctx)
{
    if (f->proc_count < FM_FADE)
        y *= (float)f->proc_count / (float)FM_FADE;
    f->proc_count++;
    if (f->pend_cnt < FM_FADE) {
        f->pend[f->pend_cnt++] = y;
        return 0;
    }
    float out = f->pend[0];
    memmove(f->pend, f->pend + 1, (FM_FADE - 1u) * sizeof(float));
    f->pend[FM_FADE - 1u] = y;
    return fm_push_audio(c, out, fn, sctx);
}

static int fm_audio_flush(fm_ctx_t *c, fm_filt_t *f,
                          live_stop_fn fn, void *sctx)
{
    for (size_t i = 0; i < f->pend_cnt; i++) {
        uint64_t q = f->proc_count - 1u - i;
        float fac = 1.0f;
        if (q < FM_FADE)
            fac = (float)q / (float)FM_FADE;
        if (fm_push_audio(c, f->pend[i] * fac, fn, sctx) != 0)
            return -1;
    }
    f->pend_cnt = 0;
    return 0;
}

static int fm_cancel_cb(void *ctx)
{
    fm_thread_arg_t *a = ctx;
    return fm_stopped(a->c, a->fn, a->sctx);
}

static void *fm_audio_thread(void *arg)
{
    fm_thread_arg_t *a = arg;
    fm_ctx_t *c = a->c;
    live_stop_fn fn = a->fn;
    void *sctx = a->sctx;
    fm_pin_cpu(2);
    if (c->loop) {
        /* Decode the file once and cycle its PCM samples in memory.  This
         * avoids ffmpeg's per-loop input restart latency (and any MP3
         * padding gaps) while preserving FIR/sigma-delta continuity. */
        audio_t a;
        fm_thread_arg_t stop_arg = { c, fn, sctx };
        int load_ret = audio_load_stoppable(c->input_path, FM_IN_RATE, &a,
                                            fm_cancel_cb, &stop_arg);
        if (load_ret != 0) {
            if (load_ret != AUDIO_LOAD_CANCELLED)
                fm_fail(c, "failed to load loop audio");
            pthread_mutex_lock(&c->am);
            c->audio_eof = 1;
            pthread_cond_broadcast(&c->ane);
            pthread_mutex_unlock(&c->am);
            return NULL;
        }
        if (a.frames == 0) {
            audio_free(&a);
            fm_fail(c, "loop audio file is empty");
            pthread_mutex_lock(&c->am);
            c->audio_eof = 1;
            pthread_cond_broadcast(&c->ane);
            pthread_mutex_unlock(&c->am);
            return NULL;
        }
        fm_filt_t f;
        fm_filt_init(&f);
        int push_fail = 0;
        size_t pos = 0;
        while (!fm_stopped(c, fn, sctx)) {
            size_t chunk = a.frames - pos;
            if (chunk > 512u)
                chunk = 512u;
            for (size_t i = 0; i < chunk; i++) {
                float y = fm_filt_sample(&f, a.mono[pos + i]);
                if (fm_audio_emit(c, &f, y, fn, sctx) != 0) {
                    push_fail = 1;
                    break;
                }
            }
            if (push_fail)
                break;
            pos += chunk;
            if (pos >= a.frames)
                pos = 0;
        }
        audio_free(&a);
        pthread_mutex_lock(&c->am);
        c->audio_eof = 1;
        pthread_cond_broadcast(&c->ane);
        pthread_mutex_unlock(&c->am);
        return NULL;
    }
    audio_stream_t as;
    if (audio_stream_open(&as, c->input_path, FM_IN_RATE) != 0) {
        fm_fail(c, "failed to start audio decode");
        pthread_mutex_lock(&c->am);
        c->audio_eof = 1;
        pthread_cond_broadcast(&c->ane);
        pthread_mutex_unlock(&c->am);
        return NULL;
    }
    fm_filt_t f;
    fm_filt_init(&f);
    float pcm[512];
    int push_fail = 0;
    while (!fm_stopped(c, fn, sctx)) {
        ssize_t n = audio_stream_read(&as, pcm, 512);
        if (n < 0) {
            fm_fail(c, "audio stream read error");
            push_fail = 1;
            break;
        }
        if (n == 0) {
            if (as.eof)
                break;
            continue;
        }
        for (ssize_t i = 0; i < n; i++) {
            float y = fm_filt_sample(&f, pcm[i]);
            if (fm_audio_emit(c, &f, y, fn, sctx) != 0) {
                push_fail = 1;
                break;
            }
        }
        if (push_fail)
            break;
        if (n < 512 && as.eof)
            break;
    }
    if (!push_fail && !fm_stopped(c, fn, sctx))
        (void)fm_audio_flush(c, &f, fn, sctx);
    int close_ret = audio_stream_close(&as);
    if (close_ret != 0 && !fm_stopped(c, fn, sctx) &&
        !atomic_load_explicit(&c->failed, memory_order_acquire))
        fm_fail(c, "audio decoder failed");
    pthread_mutex_lock(&c->am);
    c->audio_eof = 1;
    pthread_cond_broadcast(&c->ane);
    pthread_mutex_unlock(&c->am);
    return NULL;
}

/* ------------------------- RF modulation --------------------------- */

/* Band-pass sigma-delta using error feedback.
 *
 * NTF = (1 - z^-2)(1 - 2 cos(w0) z^-1 + z^-2) has zeros at DC,
 * Nyquist, and the carrier.  The DC/Nyquist zeros keep the 1-bit
 * stream's baseband and image noise out of the GPIO/PA path; the
 * carrier zeros give the narrow noise notch needed for NBFM.  Error
 * feedback (rather than a high-Q feedback resonator) keeps the state
 * bounded. */
/* One RF bit: phase/sine lookup, fourth-order band-pass error feedback,
 * quantizer and bit packing.  The macro is expanded in groups of four so the
 * five-tap feedback delay line lives in registers without per-bit moves. */
#define FM_MOD_STEP(d1, d2, d3, d4, outq) do { \
    phase += step; \
    unsigned fm_idx_ = (uint32_t)phase >> (32u - FM_SIN_BITS); \
    int32_t fm_sig_ = fm_sin[fm_idx_]; \
    /* Subtract the newest product last: both old-state terms are ready
     * before q1's multiply finishes, shortening the per-bit dependency
     * chain while producing the identical integer result. */ \
    int32_t fm_p1_ = (int32_t)(((int64_t)ccoef * (d1)) >> FM_FIX_BITS); \
    int32_t fm_p3_ = (int32_t)(((int64_t)ccoef * (d3)) >> FM_FIX_BITS); \
    int32_t fm_base_ = fm_sig_ + fm_p3_ - (d4); \
    int32_t fm_v_ = fm_base_ - fm_p1_; \
    int fm_y_ = (fm_v_ >= 0); \
    (outq) = (fm_y_ ? FM_FIX_ONE : -FM_FIX_ONE) - fm_v_; \
    word = (word << 1) | (uint32_t)fm_y_; \
} while (0)

#define FM_MOD_LIMIT(q) do { \
    if ((q) > FM_Q_LIMIT) (q) = FM_Q_LIMIT; \
    if ((q) < -FM_Q_LIMIT) (q) = -FM_Q_LIMIT; \
} while (0)

#define FM_MOD_STEP4_RAW() do { \
    int32_t fm_n1_, fm_n2_, fm_n3_, fm_n4_; \
    FM_MOD_STEP(q1, q2, q3, q4, fm_n1_); \
    FM_MOD_STEP(fm_n1_, q1, q2, q3, fm_n2_); \
    FM_MOD_STEP(fm_n2_, fm_n1_, q1, q2, fm_n3_); \
    FM_MOD_STEP(fm_n3_, fm_n2_, fm_n1_, q1, fm_n4_); \
    q4 = fm_n1_; q3 = fm_n2_; q2 = fm_n3_; q1 = fm_n4_; \
} while (0)

/* Starting with all four states clamped, conservative bounds with
 * |ccoef| <= 2*ONE and |sin| < ONE grow to at most |q| and |v| =
 * 1,285,160,960 after eight bits, with narrowed products <= 1,065,091,072;
 * all fit int32_t.  A ninth unclamped bit can exceed int32_t, so clamp the
 * four states once per eight-bit group instead of after every bit.  The
 * biased unsigned OR lets one comparison skip all four clamps in the
 * common in-range case. */
#define FM_MOD_STEP8() do { \
    FM_MOD_STEP4_RAW(); \
    FM_MOD_STEP4_RAW(); \
    uint32_t fm_r8_ = ((uint32_t)q1 + (uint32_t)FM_Q_LIMIT) | \
                      ((uint32_t)q2 + (uint32_t)FM_Q_LIMIT) | \
                      ((uint32_t)q3 + (uint32_t)FM_Q_LIMIT) | \
                      ((uint32_t)q4 + (uint32_t)FM_Q_LIMIT); \
    if (__builtin_expect(fm_r8_ > 2u * (uint32_t)FM_Q_LIMIT, 0)) { \
        FM_MOD_LIMIT(q1); FM_MOD_LIMIT(q2); \
        FM_MOD_LIMIT(q3); FM_MOD_LIMIT(q4); \
    } \
} while (0)

#define FM_MOD_STEP1() do { \
    int32_t fm_n_; \
    FM_MOD_STEP(q1, q2, q3, q4, fm_n_); \
    FM_MOD_LIMIT(fm_n_); \
    q4 = q3; q3 = q2; q2 = q1; q1 = fm_n_; \
} while (0)

#define FM_MOD_STEP32() do { \
    FM_MOD_STEP8(); FM_MOD_STEP8(); FM_MOD_STEP8(); FM_MOD_STEP8(); \
} while (0)

/* Keep the hot bit loop out of the larger thread function so GCC can hold
 * the rotated feedback state in registers instead of spilling it. */
__attribute__((noinline))
static void fm_mod_block(const float *samples, uint32_t *w,
                         uint64_t *phase_p, double f_c, double fm_dev,
                         int32_t ccoef,
                         int32_t *q1p, int32_t *q2p,
                         int32_t *q3p, int32_t *q4p,
                         const fm_rate_plan_t *rate)
{
    uint64_t phase = *phase_p;
    int32_t q1 = *q1p, q2 = *q2p, q3 = *q3p, q4 = *q4p;
    uint32_t word = 0;
    unsigned bitpos = 0;
    size_t widx = 0;
    const double scale = 4294967296.0 / rate->rf_rate;
    const unsigned fixed = rate->bits_fixed;
    const uint64_t base = fixed ? 0u : rate->bits_num / rate->bits_den;
    const uint64_t rem = fixed ? 0u : rate->bits_num % rate->bits_den;
    const uint64_t den = fixed ? 1u : rate->bits_den;
    uint64_t bit_acc = 0;

    for (unsigned k = 0; k < rate->block_samples; k++) {
        double s = (double)samples[k];
        if (s > 1.0) s = 1.0;
        if (s < -1.0) s = -1.0;
        double freq = f_c + fm_dev * s;
        uint64_t step = (uint64_t)(freq * scale + 0.5);
        unsigned nbits;
        if (fixed) {
            nbits = fixed;
        } else {
            bit_acc += rem;
            nbits = (unsigned)base;
            if (bit_acc >= den) {
                bit_acc -= den;
                nbits++;
            }
        }
        unsigned j = 0;

        /* Finish a word split across the previous audio sample. */
        while (j < nbits && bitpos != 0) {
            FM_MOD_STEP1();
            if (++bitpos == 32) {
                w[widx++] = word;
                word = 0;
                bitpos = 0;
            }
            j++;
        }
        /* Pack full 32-bit words in the hot path. */
        while (j + 32u <= nbits) {
            word = 0;
            FM_MOD_STEP32();
            w[widx++] = word;
            j += 32u;
        }
        /* Preserve the remaining bits for the next sample/block. */
        while (j < nbits) {
            FM_MOD_STEP1();
            if (++bitpos == 32) {
                w[widx++] = word;
                word = 0;
                bitpos = 0;
            }
            j++;
        }
    }
    if (bitpos > 0)
        w[widx++] = word << (32u - bitpos);
    *phase_p = phase;
    *q1p = q1;
    *q2p = q2;
    *q3p = q3;
    *q4p = q4;
}

#undef FM_MOD_STEP
#undef FM_MOD_STEP1
#undef FM_MOD_STEP4_RAW
#undef FM_MOD_STEP8
#undef FM_MOD_STEP32
#undef FM_MOD_LIMIT

static void *fm_mod_thread(void *arg)
{
    fm_thread_arg_t *a = arg;
    fm_ctx_t *c = a->c;
    live_stop_fn fn = a->fn;
    void *sctx = a->sctx;
    fm_pin_cpu(0);
    int32_t ccoef = (int32_t)llround(2.0 *
        cos(2.0 * M_PI * c->f_c / c->plan.rf_rate) * (double)FM_FIX_ONE);
    int32_t q1 = 0, q2 = 0, q3 = 0, q4 = 0;
    uint64_t phase = 0;
    const unsigned block_samples = c->plan.block_samples;
    float *block = malloc((size_t)block_samples * sizeof(*block));
    if (!block) {
        fm_fail(c, "out of memory allocating audio block");
        pthread_mutex_lock(&c->rm);
        c->rf_eof = 1;
        pthread_cond_broadcast(&c->rne);
        pthread_mutex_unlock(&c->rm);
        return NULL;
    }

    while (!fm_stopped(c, fn, sctx)) {
        size_t got = 0;
        pthread_mutex_lock(&c->am);
        while (!fm_stopped(c, fn, sctx) &&
               c->acount < block_samples && !c->audio_eof) {
            struct timespec ts;
            fm_timeout(&ts, 50);
            pthread_cond_timedwait(&c->ane, &c->am, &ts);
        }
        if (fm_stopped(c, fn, sctx)) {
            pthread_mutex_unlock(&c->am);
            break;
        }
        got = c->acount < block_samples ? c->acount : block_samples;
        for (size_t i = 0; i < got; i++) {
            block[i] = c->audio[c->ahead];
            c->ahead = (c->ahead + 1u) % FM_AUDIO_RING;
        }
        c->acount -= got;
        int eof = c->audio_eof && c->acount == 0;
        pthread_cond_broadcast(&c->anf);
        pthread_mutex_unlock(&c->am);
        if (got == 0) {
            if (eof)
                break;
            continue;
        }
        for (size_t i = got; i < block_samples; i++)
            block[i] = 0.0f;
        c->audio_samples += got;

        pthread_mutex_lock(&c->rm);
        while (!fm_stopped(c, fn, sctx) &&
               c->rtail - c->rhead >= FM_RING_BLOCKS) {
            struct timespec ts;
            fm_timeout(&ts, 50);
            pthread_cond_timedwait(&c->rnf, &c->rm, &ts);
        }
        if (fm_stopped(c, fn, sctx)) {
            pthread_mutex_unlock(&c->rm);
            break;
        }
        size_t ridx = c->rtail % FM_RING_BLOCKS;
        uint32_t *rbuf = c->rf[ridx];
        pthread_mutex_unlock(&c->rm);

        fm_mod_block(block, rbuf, &phase, c->f_c, c->fm_dev,
                     ccoef, &q1, &q2, &q3, &q4, &c->plan);

        pthread_mutex_lock(&c->rm);
        c->rtail++;
        c->rf_blocks++;
        pthread_cond_broadcast(&c->rne);
        pthread_mutex_unlock(&c->rm);
        if (got < block_samples && eof)
            break;
    }
    free(block);
    pthread_mutex_lock(&c->rm);
    c->rf_eof = 1;
    pthread_cond_broadcast(&c->rne);
    pthread_mutex_unlock(&c->rm);
    return NULL;
}

/* ------------------------- PIO setup ------------------------------- */

static int fm_setup_rf(rp1_pio_t *pio, int pin, const fm_rate_plan_t *plan)
{
    if (rp1_open(pio, pin) != 0)
        return -1;
    if (rp1_gpio_init(pio, pin) != 0 ||
        rp1_gpio_func(pio, pin, RP1_GPIO_FUNC_PIO) != 0 ||
        rp1_gpio_pulls(pio, pin, 0, 0) != 0 ||
        rp1_gpio_input_enable(pio, pin, 1) != 0 ||
        rp1_gpio_drive(pio, pin, 0) != 0)
        goto fail;
    if (rp1_claim(pio, 1u << FM_SM) < 0)
        goto fail;
    if (rp1_add_program(pio, PIO_RF_ORIGIN, pio_rf_prog,
                        PIO_RF_LEN) < 0)
        goto fail;
    uint32_t pinctrl = rp1_pinctrl((unsigned)pin, 1, (unsigned)pin, 0,
                                   (unsigned)pin);
    uint32_t shiftctrl = rp1_shiftctrl(1, 0, 0, 0, 0) | (1u << 30);
    if (rp1_sm_init(pio, FM_SM, PIO_RF_ORIGIN,
                    rp1_clkdiv(plan->div_int, plan->div_frac),
                    rp1_execctrl(PIO_RF_ORIGIN, PIO_RF_ORIGIN),
                    shiftctrl, pinctrl) != 0)
        goto fail;
    rp1_set_pindirs(pio, FM_SM, 1u << pin, 1u << pin);
    rp1_set_pins(pio, FM_SM, 0, 1u << pin);
    if (rp1_config_xfer_cyclic(pio, FM_SM, RP1_PIO_DIR_TO_SM,
                               (uint32_t)plan->block_bytes,
                               FM_CYCLIC_PERIODS) != 0)
        goto fail;
    if (rp1_set_dmactrl(pio, FM_SM, 1, 0x80000100u | 8u) != 0)
        goto fail;
    return 0;
fail:
    rp1_close(pio);
    return -1;
}

/* ------------------------- lifecycle ------------------------------- */

static int fm_ctx_init_locks(fm_ctx_t *c)
{
    if (pthread_mutex_init(&c->am, NULL) != 0)
        return -1;
    c->lock_mask |= FM_LOCK_AM;
    if (pthread_mutex_init(&c->rm, NULL) != 0)
        return -1;
    c->lock_mask |= FM_LOCK_RM;
    if (pthread_mutex_init(&c->em, NULL) != 0)
        return -1;
    c->lock_mask |= FM_LOCK_EM;
    if (pthread_cond_init(&c->ane, NULL) != 0)
        return -1;
    c->lock_mask |= FM_LOCK_ANE;
    if (pthread_cond_init(&c->anf, NULL) != 0)
        return -1;
    c->lock_mask |= FM_LOCK_ANF;
    if (pthread_cond_init(&c->rne, NULL) != 0)
        return -1;
    c->lock_mask |= FM_LOCK_RNE;
    if (pthread_cond_init(&c->rnf, NULL) != 0)
        return -1;
    c->lock_mask |= FM_LOCK_RNF;
    return 0;
}

static void fm_ctx_release(fm_ctx_t *c, unsigned char *zero_period)
{
    if (c->lock_mask & FM_LOCK_ANE)
        pthread_cond_destroy(&c->ane);
    if (c->lock_mask & FM_LOCK_ANF)
        pthread_cond_destroy(&c->anf);
    if (c->lock_mask & FM_LOCK_RNE)
        pthread_cond_destroy(&c->rne);
    if (c->lock_mask & FM_LOCK_RNF)
        pthread_cond_destroy(&c->rnf);
    if (c->lock_mask & FM_LOCK_AM)
        pthread_mutex_destroy(&c->am);
    if (c->lock_mask & FM_LOCK_RM)
        pthread_mutex_destroy(&c->rm);
    if (c->lock_mask & FM_LOCK_EM)
        pthread_mutex_destroy(&c->em);
    for (unsigned i = 0; i < FM_RING_BLOCKS; i++)
        free(c->rf[i]);
    free(zero_period);
    free(c);
}

int fm_live_run(const char *input_path, double f_c, int pin, double pio_clock,
                double fm_dev, int loop, live_stop_fn should_stop,
                void *stop_ctx, fm_live_stats_t *stats, int fm_div)
{
    if (!stats) {
        fprintf(stderr, "FM live: missing stats\n");
        return -1;
    }
    memset(stats, 0, sizeof(*stats));
    if (!input_path) {
        fprintf(stderr, "FM live: missing input\n");
        return -1;
    }
    if (pin < 0 || pin > 27) {
        fprintf(stderr, "FM live: invalid GPIO %d\n", pin);
        return -1;
    }
    if (!isfinite(pio_clock) || !isfinite(f_c) || !isfinite(fm_dev) ||
        pio_clock <= 0.0 || fm_dev < 0.0) {
        fprintf(stderr, "FM live: invalid frequency/deviation\n");
        return -1;
    }
    if (fabs(pio_clock - 200000000.0) > 0.5) {
        fprintf(stderr, "FM live: requires --pio-clock 200000000\n");
        return -1;
    }
    fm_rate_plan_t plan;
    char plan_err[160];
    plan_err[0] = '\0';
    if (fm_rate_plan_select(f_c, fm_dev, fm_div, &plan,
                            plan_err, sizeof(plan_err)) != 0) {
        fprintf(stderr, "FM live: %s\n", plan_err[0] ? plan_err :
                "invalid frequency/deviation");
        return -1;
    }
    if (loop && strcmp(input_path, "-") == 0) {
        fprintf(stderr, "FM live: --loop requires a file path, not -\n");
        return -1;
    }
    double amp_want = (fm_dev > 20000.0) ? 0.5 : 0.9;
    if (!fm_sin_ready || fm_sin_amp != amp_want) {
        for (unsigned i = 0; i < FM_SIN_SIZE; i++)
            fm_sin[i] = (int32_t)llround(amp_want * (double)FM_FIX_ONE *
                sin(2.0 * M_PI * (double)i / (double)FM_SIN_SIZE));
        fm_sin_amp = amp_want;
        fm_sin_ready = 1;
    }

    fm_ctx_t *c = calloc(1, sizeof(*c));
    if (!c)
        return -1;
    c->input_path = input_path;
    c->f_c = f_c;
    c->fm_dev = fm_dev;
    c->loop = loop;
    c->plan = plan;
    c->ahead = c->atail = c->acount = 0;
    c->rhead = c->rtail = 0;
    atomic_init(&c->stop, 0);
    atomic_init(&c->failed, 0);
    unsigned char *zero_period = NULL;
    if (fm_ctx_init_locks(c) != 0) {
        fprintf(stderr, "FM live: failed to initialize synchronization\n");
        goto early_fail;
    }
    for (unsigned i = 0; i < FM_RING_BLOCKS; i++) {
        c->rf[i] = malloc(c->plan.block_bytes);
        if (!c->rf[i]) {
            fprintf(stderr, "FM live: out of memory allocating blocks\n");
            goto early_fail;
        }
    }
    zero_period = calloc(1, c->plan.block_bytes);
    if (!zero_period) {
        fprintf(stderr, "FM live: out of memory allocating DMA buffer\n");
        goto early_fail;
    }
    rp1_pio_t pio;
    if (fm_setup_rf(&pio, pin, &c->plan) != 0)
        goto early_fail;
    double t0 = fm_now_ms();
    if (rp1_set_enabled(&pio, 1u << FM_SM, 1) != 0) {
        rp1_close(&pio);
        goto early_fail;
    }

    fm_thread_arg_t ta = { c, should_stop, stop_ctx };
    fm_thread_arg_t tm = { c, should_stop, stop_ctx };
    pthread_t th_audio, th_mod;
    if (pthread_create(&th_audio, NULL, fm_audio_thread, &ta) != 0) {
        fprintf(stderr, "FM live: audio thread creation failed\n");
        rp1_set_enabled(&pio, 1u << FM_SM, 0);
        rp1_close(&pio);
        goto early_fail;
    }
    if (pthread_create(&th_mod, NULL, fm_mod_thread, &tm) != 0) {
        fprintf(stderr, "FM live: modulator thread creation failed\n");
        fm_fail(c, "modulator thread creation failed");
        pthread_join(th_audio, NULL);
        rp1_set_enabled(&pio, 1u << FM_SM, 0);
        rp1_close(&pio);
        goto early_fail;
    }

    fm_pin_cpu(1);
    int started = 0;
    double dma_start_ms = 0.0, start_lat_ms = 0.0;
    const double block_air_ms = (double)c->plan.block_bits * 1000.0 /
                                c->plan.rf_rate;
    unsigned periods_fed = 0;
    uint64_t blocks_read = 0;
    uint64_t chunks_submitted = 0, bytes_submitted = 0;
    int failed = 0;

    /* Feed the kernel cyclic DMA ring one RF block per period.  Passing the
     * ring slot directly to the ioctl avoids extra full-rate user-space
     * copies, and a single cyclic descriptor wraps across periods without
     * the phase step of non-cyclic DMA descriptor boundaries. */
    for (;;) {
        int have = 0;
        int underrun = 0;
        pthread_mutex_lock(&c->rm);
        while (!fm_stopped(c, should_stop, stop_ctx)) {
            if (c->rtail != c->rhead) {
                have = 1;
                break;
            }
            if (c->rf_eof)
                break;
            if (fm_tx_starved(started, dma_start_ms, periods_fed,
                              block_air_ms, fm_now_ms())) {
                underrun = 1;
                break;
            }
            struct timespec ts;
            fm_timeout(&ts, 20);
            pthread_cond_timedwait(&c->rne, &c->rm, &ts);
        }
        int stopping = fm_stopped(c, should_stop, stop_ctx);
        int eof = c->rf_eof && c->rhead == c->rtail;
        uint32_t *block = NULL;
        if (have && !stopping && !underrun)
            block = c->rf[c->rhead % FM_RING_BLOCKS];
        pthread_mutex_unlock(&c->rm);
        if (underrun) {
            failed = 1;
            fm_fail(c, "DMA underrun: input stalled before cyclic ring wrap");
            break;
        }
        if (stopping)
            break;
        if (!have) {
            if (!eof)
                continue;
            break;
        }
        double ts0 = fm_now_ms();
        int ret = rp1_xfer_data_cyclic_stoppable(&pio, FM_SM,
                                                 RP1_PIO_DIR_TO_SM, block,
                                                 (uint32_t)c->plan.block_bytes,
                                                 (uint32_t)c->plan.block_bytes,
                                                 fm_cancel_cb, &ta);
        if (ret != 0) {
            if (fm_stopped(c, should_stop, stop_ctx))
                break;
            failed = 1;
            fm_fail(c, "RF submit failed");
            break;
        }
        pthread_mutex_lock(&c->rm);
        c->rhead++;
        pthread_cond_broadcast(&c->rnf);
        pthread_mutex_unlock(&c->rm);
        periods_fed++;
        if (!started && periods_fed >= FM_CYCLIC_PERIODS) {
            started = 1;
            dma_start_ms = ts0;
            start_lat_ms = ts0 - t0;
        }
        blocks_read++;
        bytes_submitted += c->plan.block_bytes;
    }

    if (!failed && !fm_stopped(c, should_stop, stop_ctx)) {
        /* Short streams may not have filled the cyclic ring yet. */
        while (!failed && !fm_stopped(c, should_stop, stop_ctx) &&
               periods_fed < FM_CYCLIC_PERIODS) {
            double ts0 = fm_now_ms();
            int ret = rp1_xfer_data_cyclic_stoppable(&pio, FM_SM,
                                                     RP1_PIO_DIR_TO_SM,
                                                     zero_period,
                                                     (uint32_t)c->plan.block_bytes,
                                                     (uint32_t)c->plan.block_bytes,
                                                     fm_cancel_cb, &ta);
            if (ret != 0) {
                if (!fm_stopped(c, should_stop, stop_ctx)) {
                    failed = 1;
                    fm_fail(c, "RF submit failed");
                }
                break;
            }
            periods_fed++;
            if (!started && periods_fed >= FM_CYCLIC_PERIODS) {
                started = 1;
                dma_start_ms = ts0;
                start_lat_ms = ts0 - t0;
            }
        }
        if (!failed && started && !fm_stopped(c, should_stop, stop_ctx)) {
            /* One zero period after the valid stream keeps the ring from
             * wrapping onto old data before we stop the SM. */
            if (rp1_xfer_data_cyclic_stoppable(&pio, FM_SM, RP1_PIO_DIR_TO_SM,
                                               zero_period,
                                               (uint32_t)c->plan.block_bytes,
                                               (uint32_t)c->plan.block_bytes,
                                               fm_cancel_cb, &ta) != 0) {
                if (!fm_stopped(c, should_stop, stop_ctx)) {
                    failed = 1;
                    fm_fail(c, "RF submit failed");
                }
            }
            double valid_ms = (double)blocks_read *
                (double)c->plan.block_bits * 1000.0 / c->plan.rf_rate;
            double remaining = dma_start_ms + valid_ms + 3.0 - fm_now_ms();
            if (remaining > 0.0)
                fm_wait_ms(c, should_stop, stop_ctx, remaining);
        }
    }
    chunks_submitted = periods_fed;
    if (!failed && !started && blocks_read > 0 &&
        !fm_stopped(c, should_stop, stop_ctx))
        failed = 1;

    rp1_set_enabled(&pio, 1u << FM_SM, 0);
    rp1_set_pindirs(&pio, FM_SM, 0, 1u << pin);
    rp1_set_pins(&pio, FM_SM, 0, 1u << pin);
    rp1_close(&pio);

    atomic_store_explicit(&c->stop, 1, memory_order_release);
    pthread_mutex_lock(&c->am);
    pthread_cond_broadcast(&c->ane);
    pthread_cond_broadcast(&c->anf);
    pthread_mutex_unlock(&c->am);
    pthread_mutex_lock(&c->rm);
    pthread_cond_broadcast(&c->rne);
    pthread_cond_broadcast(&c->rnf);
    pthread_mutex_unlock(&c->rm);
    pthread_join(th_audio, NULL);
    pthread_join(th_mod, NULL);

    double end_ms = fm_now_ms();
    if (atomic_load_explicit(&c->failed, memory_order_acquire))
        failed = 1;
    if (failed) {
        pthread_mutex_lock(&c->em);
        if (c->err[0])
            fprintf(stderr, "FM live: %s\n", c->err);
        pthread_mutex_unlock(&c->em);
    }
    stats->audio_samples = c->audio_samples;
    stats->rf_blocks = blocks_read;
    stats->rf_chunks = chunks_submitted;
    stats->rf_bytes = bytes_submitted;
    stats->air_ms = (double)blocks_read *
                    (double)c->plan.block_bits * 1000.0 / c->plan.rf_rate;
    stats->elapsed_ms = end_ms - t0;
    stats->start_latency_ms = start_lat_ms;
    stats->failed = failed;
    fm_ctx_release(c, zero_period);
    return failed ? -1 : 0;

early_fail:
    fm_ctx_release(c, zero_period);
    return -1;
}
