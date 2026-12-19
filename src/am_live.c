/* am_live.c - real-time AM-PIO voice streaming for rp1tx.
 *
 * Uses the same PIO carrier + PDM envelope gate state machines as the
 * file-based `am-pio -i file.wav` path.  Audio is decoded continuously by
 * ffmpeg at 24 kHz, low-passed at 5 kHz with the same 255-tap Hamming FIR
 * as dsp_wav_audio(), linearly resampled to the exact PDM clock rate, and
 * sigma-delta encoded to packed PDM gate bits.  A bounded block ring
 * feeds rp1_xfer_data() on the gate SM; the kernel's 4-buffer non-cyclic
 * ring provides the real-time pacing.
 */
#define _GNU_SOURCE
#include "am_live.h"
#include "am_packed.h"
#include "audio.h"
#include "pio_programs.h"
#include "rp1_pio.h"
#include "rf_limits.h"

#include <errno.h>
#include <math.h>
#include <pthread.h>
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

#define AM_SM_CARRIER 0
#define AM_SM_ENV 1
#define AM_IN_RATE 24000u
#define AM_FIR_TAPS 255
#define AM_FIR_HIST 256u
#define AM_BLOCK_BYTES 32768u
#define AM_PACKED_BLOCK_BYTES (512u * 1024u)
#define AM_RING_SLOTS 8u
#define AM_PREFILL 4u
#define AM_PDM_NOMINAL 8000000.0
#define AM_LEAD_S 0.010
#define AM_OVERHEAD 4u

static double now_ms(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (double)ts.tv_sec * 1e3 + (double)ts.tv_nsec * 1e-6;
}

static void make_timeout(struct timespec *ts, long ms)
{
    clock_gettime(CLOCK_REALTIME, ts);
    ts->tv_sec += ms / 1000;
    ts->tv_nsec += (ms % 1000) * 1000000L;
    if (ts->tv_nsec >= 1000000000L) {
        ts->tv_sec++;
        ts->tv_nsec -= 1000000000L;
    }
}

typedef struct {
    audio_stream_t as;
    double depth;
    double rate;             /* exact PDM bit rate (Hz) */
    double h[AM_FIR_TAPS];
    float hist[AM_FIR_HIST];
    size_t hist_pos;

    int gauss_on;
    size_t gauss_taps;
    double *gauss_h;
    float *gauss_hist;
    size_t gauss_pos;

    double *fbuf;
    size_t fcap;
    uint64_t fbase;
    size_t fcount;
    uint64_t filtered_total;
    int audio_eof;
    int audio_out_total_known;
    uint64_t audio_out_total;
    uint64_t audio_out_idx;

    double pdm_err;
    uint64_t lead_left;
    uint64_t pdm_bits;
    uint32_t delay_word;
    size_t block_bytes;
    int packed;
    am_packed_table_t packed_tbl;

    unsigned char *slots[AM_RING_SLOTS];
    size_t slot_len[AM_RING_SLOTS];
    size_t ring_head, ring_tail;
    int blocks_started;
    int in_block;
    int cur_first;
    unsigned cur_slot;
    uint32_t *cur_dst;
    size_t cur_pos;
    size_t cur_data_words;
    size_t cur_cap;

    int prod_eof;
    int failed;
    char err[256];
    pthread_mutex_t m;
    pthread_cond_t ready;
    pthread_cond_t freec;
    live_stop_fn should_stop;
    void *stop_ctx;
    atomic_int internal_stop;
    unsigned lock_mask;
} am_prod_t;

enum {
    AM_LOCK_M = 1u << 0,
    AM_LOCK_READY = 1u << 1,
    AM_LOCK_FREEC = 1u << 2
};

static int am_stop(am_prod_t *p)
{
    if (atomic_load_explicit(&p->internal_stop, memory_order_acquire))
        return 1;
    return p->should_stop && p->should_stop(p->stop_ctx);
}

static int am_cyclic_stop_cb(void *ctx)
{
    return am_stop((am_prod_t *)ctx);
}

static void am_wait_ms(am_prod_t *p, double ms)
{
    while (ms > 0.0 && !am_stop(p)) {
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

static void am_fail(am_prod_t *p, const char *msg)
{
    pthread_mutex_lock(&p->m);
    if (!p->failed) {
        p->failed = 1;
        snprintf(p->err, sizeof(p->err), "%s", msg);
    }
    p->prod_eof = 1;
    pthread_cond_broadcast(&p->ready);
    pthread_cond_broadcast(&p->freec);
    pthread_mutex_unlock(&p->m);
    atomic_store_explicit(&p->internal_stop, 1, memory_order_release);
}

static void am_init_fir(am_prod_t *p)
{
    double sum = 0.0;
    const int taps = AM_FIR_TAPS;
    const int delay = taps / 2;
    for (int k = 0; k < taps; k++) {
        int m = k - delay;
        double sinc = (m == 0)
            ? (2.0 * 5000.0 / (double)AM_IN_RATE)
            : sin(2.0 * M_PI * 5000.0 * (double)m / (double)AM_IN_RATE) /
              (M_PI * (double)m);
        double win = 0.54 - 0.46 *
            cos(2.0 * M_PI * (double)k / (double)(taps - 1));
        p->h[k] = sinc * win;
        sum += p->h[k];
    }
    for (int k = 0; k < taps; k++)
        p->h[k] /= sum;
}

static double am_filter_sample(am_prod_t *p, float x)
{
    p->hist[p->hist_pos] = x;
    p->hist_pos = (p->hist_pos + 1u) & (AM_FIR_HIST - 1u);
    double acc = 0.0;
    size_t idx = p->hist_pos;
    for (int k = 0; k < AM_FIR_TAPS; k++) {
        idx = (idx - 1u) & (AM_FIR_HIST - 1u);
        acc += p->h[k] * (double)p->hist[idx];
    }
    return acc;
}

static int am_init_gauss(am_prod_t *p, int gauss, double bt)
{
    p->gauss_on = 0;
    if (!gauss)
        return 0;
    if (!(bt > 0.0)) {
        fprintf(stderr, "AM live: --gauss requires --bt > 0\n");
        return -1;
    }
    double sigma = sqrt(log(2.0)) /
                   (sqrt(2.0) * M_PI * bt * 5000.0);
    double sig = sigma * (double)AM_IN_RATE;
    if (sig < 0.2)
        sig = 0.2;
    int half = (int)(3.0 * sig);
    if (half < 1)
        half = 1;
    if (half > 4096)
        half = 4096;
    size_t taps = (size_t)(2 * half + 1);
    p->gauss_h = calloc(taps, sizeof(double));
    p->gauss_hist = calloc(taps, sizeof(float));
    if (!p->gauss_h || !p->gauss_hist) {
        free(p->gauss_h);
        free(p->gauss_hist);
        p->gauss_h = NULL;
        p->gauss_hist = NULL;
        return -1;
    }
    double sum = 0.0;
    for (int j = -half; j <= half; j++) {
        double k = exp(-0.5 * ((double)j / sig) *
                       ((double)j / sig));
        p->gauss_h[j + half] = k;
        sum += k;
    }
    for (size_t i = 0; i < taps; i++)
        p->gauss_h[i] /= sum;
    p->gauss_taps = taps;
    p->gauss_pos = 0;
    p->gauss_on = 1;
    return 0;
}

static double am_gauss_sample(am_prod_t *p, double y)
{
    if (!p->gauss_on)
        return y;
    p->gauss_hist[p->gauss_pos] = (float)y;
    p->gauss_pos = (p->gauss_pos + 1u) % p->gauss_taps;
    double acc = 0.0;
    size_t idx = p->gauss_pos;
    for (size_t k = 0; k < p->gauss_taps; k++) {
        if (idx == 0)
            idx = p->gauss_taps - 1u;
        else
            idx--;
        acc += p->gauss_h[k] * (double)p->gauss_hist[idx];
    }
    return acc;
}

static int am_append_filtered(am_prod_t *p, double y)
{
    if (p->fcount >= p->fcap)
        return -1;
    p->fbuf[p->fcount++] = y;
    p->filtered_total++;
    return 0;
}

/* Ensure filtered samples through absolute index need exist (or EOF). */
static int am_ensure_filtered(am_prod_t *p, uint64_t need,
                              uint64_t keep_from)
{
    while (!p->audio_eof && p->fbase + p->fcount <= need) {
        if (am_stop(p))
            return 1;
        if (p->fcount >= p->fcap) {
            size_t drop = 0;
            if (keep_from > p->fbase) {
                uint64_t d = keep_from - p->fbase;
                drop = d < p->fcount ? (size_t)d : p->fcount;
            }
            if (drop == 0)
                drop = p->fcount / 2u;
            if (drop) {
                memmove(p->fbuf, p->fbuf + drop,
                        (p->fcount - drop) * sizeof(double));
                p->fbase += drop;
                p->fcount -= drop;
            }
        }
        float pcm[512];
        ssize_t n = audio_stream_read(&p->as, pcm, 512);
        if (n < 0) {
            am_fail(p, "audio stream read error");
            return -1;
        }
        if (n == 0) {
            if (p->as.eof)
                p->audio_eof = 1;
            continue;
        }
        for (ssize_t i = 0; i < n; i++) {
            double y = am_filter_sample(p, pcm[i]);
            y = am_gauss_sample(p, y);
            if (am_append_filtered(p, y) != 0) {
                /* Should not happen: keep at least a full 255-tap history. */
                size_t drop = p->fcount / 2u;
                if (keep_from > p->fbase) {
                    uint64_t d = keep_from - p->fbase;
                    if (d > drop)
                        drop = d < p->fcount ? (size_t)d : p->fcount;
                }
                memmove(p->fbuf, p->fbuf + drop,
                        (p->fcount - drop) * sizeof(double));
                p->fbase += drop;
                p->fcount -= drop;
                if (am_append_filtered(p, y) != 0) {
                    am_fail(p, "filter buffer overflow");
                    return -1;
                }
            }
        }
    }
    return 0;
}

static int am_next_audio_sample(am_prod_t *p, double *out)
{
    if (p->audio_out_total_known && p->audio_out_idx >= p->audio_out_total)
        return 0;
    double pos = (double)p->audio_out_idx *
                 ((double)AM_IN_RATE / p->rate);
    uint64_t idx = (uint64_t)pos;
    double frac = pos - (double)idx;
    int r = 0;
    if (!p->audio_eof && p->fbase + p->fcount <= idx + 1u) {
        r = am_ensure_filtered(p, idx + 1u, idx);
        if (r != 0)
            return r < 0 ? -1 : 0;
    }
    if (p->audio_eof && !p->audio_out_total_known) {
        p->audio_out_total =
            (uint64_t)((double)p->filtered_total * p->rate /
                       (double)AM_IN_RATE + 0.5);
        p->audio_out_total_known = 1;
        if (p->audio_out_idx >= p->audio_out_total)
            return 0;
    }
    if (p->fbuf == NULL || p->filtered_total == 0)
        return 0;
    if (idx < p->fbase) {
        idx = p->fbase;
        frac = 0.0;
    }
    if (idx >= p->fbase + p->fcount) {
        if (p->audio_eof)
            idx = p->fbase + p->fcount - 1u;
        else
            return 0;
        frac = 0.0;
    }
    size_t off = (size_t)(idx - p->fbase);
    double a = p->fbuf[off];
    double b = a;
    if (off + 1u < p->fcount)
        b = p->fbuf[off + 1u];
    *out = a + (b - a) * frac;
    p->audio_out_idx++;
    return 1;
}

static int am_start_block(am_prod_t *p)
{
    pthread_mutex_lock(&p->m);
    while (!am_stop(p) && p->ring_tail - p->ring_head >= AM_RING_SLOTS) {
        struct timespec ts;
        make_timeout(&ts, 50);
        pthread_cond_timedwait(&p->freec, &p->m, &ts);
    }
    if (am_stop(p)) {
        pthread_mutex_unlock(&p->m);
        return -1;
    }
    unsigned idx = (unsigned)(p->ring_tail % AM_RING_SLOTS);
    p->cur_slot = idx;
    p->cur_first = (p->blocks_started == 0);
    uint32_t *w = (uint32_t *)p->slots[idx];
    if (p->cur_first && !p->packed) {
        /* First FIFO word is the per-bit hold count consumed by pio_ook. */
        w[0] = p->delay_word;
        p->cur_pos = 1u;
    } else {
        p->cur_pos = 0u;
    }
    p->cur_data_words = 0;
    size_t block_words = p->block_bytes / 4u;
    p->cur_dst = w;
    p->cur_cap = (p->cur_first && !p->packed)
        ? (block_words - 1u) : block_words;
    p->in_block = 1;
    pthread_mutex_unlock(&p->m);
    return 0;
}

static void am_commit_block(am_prod_t *p, size_t words)
{
    pthread_mutex_lock(&p->m);
    p->slot_len[p->cur_slot] = words * 4u;
    p->ring_tail++;
    p->blocks_started++;
    p->in_block = 0;
    pthread_cond_broadcast(&p->ready);
    pthread_mutex_unlock(&p->m);
}

static inline __attribute__((always_inline))
int am_emit_word(am_prod_t *p, uint32_t word)
{
    if (__builtin_expect(!p->in_block, 0)) {
        if (am_start_block(p) != 0)
            return -1;
    }
    p->cur_dst[p->cur_pos++] = word;
    if (__builtin_expect(++p->cur_data_words >= p->cur_cap, 0)) {
        am_commit_block(p, p->cur_pos);
    }
    return 0;
}

static int am_packed_append(am_prod_t *p, int *phase, uint64_t *rf_acc,
                            int *rf_nbits, int q, int dur_idx)
{
    int dur = p->delay_word + (dur_idx ? AM_OVERHEAD + 2u : AM_OVERHEAD);
    unsigned period = p->packed_tbl.period;
    uint32_t ch = q
        ? p->packed_tbl.chunk[(size_t)dur_idx * period + (unsigned)*phase]
        : 0u;
    *rf_acc = (*rf_acc << dur) | (uint64_t)ch;
    *rf_nbits += dur;
    *phase = *phase + (int)p->packed_tbl.step[dur_idx];
    if ((unsigned)*phase >= period)
        *phase -= (int)period;
    if (*rf_nbits >= 32) {
        uint32_t word = (uint32_t)((*rf_acc >> (*rf_nbits - 32)) & 0xffffffffu);
        *rf_nbits -= 32;
        if (am_emit_word(p, word) != 0)
            return -1;
    }
    return 0;
}

static void *am_producer_thread(void *arg)
{
    am_prod_t *p = arg;
    uint32_t acc = 0;
    int nbits = 0;
    int eof = 0;
    int phase = 0;
    uint64_t rf_acc = 0;
    int rf_nbits = 0;
    uint32_t stop_count = 0;
    while (!eof) {
        if ((stop_count++ & 1023u) == 0u && am_stop(p))
            break;
        double s = 0.0;
        if (p->lead_left > 0) {
            p->lead_left--;
        } else {
            double a;
            int r = am_next_audio_sample(p, &a);
            if (r < 0)
                break;
            if (r == 0) {
                eof = 1;
                break;
            }
            if (a < -1.0) a = -1.0;
            if (a > 1.0) a = 1.0;
            s = a;
        }
        double v = 0.45 * (1.0 + p->depth * s);
        if (v < 0.0) v = 0.0;
        if (v > 0.9) v = 0.9;
        v += p->pdm_err;
        int q = v >= 0.5;
        p->pdm_err = v - (double)q;
        p->pdm_bits++;
        if (p->packed) {
            int dur_idx = (nbits == 31) ? 1 : 0;
            if (am_packed_append(p, &phase, &rf_acc, &rf_nbits, q,
                                 dur_idx) != 0)
                break;
            nbits++;
            if (nbits == 32)
                nbits = 0;
        } else {
            acc = (acc << 1) | (uint32_t)q;
            if (++nbits == 32) {
                if (am_emit_word(p, acc) != 0)
                    break;
                acc = 0;
                nbits = 0;
            }
        }
    }
    if (!am_stop(p) && !p->failed) {
        if (p->packed) {
            if (nbits > 0) {
                /* Same zero-padded final 32-bit PDM word as the gate path. */
                for (int j = nbits; j < 32; j++) {
                    int dur_idx = (j == 31) ? 1 : 0;
                    if (am_packed_append(p, &phase, &rf_acc, &rf_nbits, 0,
                                         dur_idx) != 0)
                        break;
                }
            }
            if (rf_nbits > 0 && !p->failed) {
                uint32_t word = (uint32_t)((rf_acc << (32 - rf_nbits)) &
                                           0xffffffffu);
                rf_nbits = 0;
                am_emit_word(p, word);
            }
        } else if (nbits > 0) {
            if (am_emit_word(p, acc << (32 - nbits)) != 0) {
                nbits = 0;
            } else {
                nbits = 0;
            }
        }
        if (p->in_block) {
            am_commit_block(p, p->cur_pos);
        }
    }
    int close_ret = audio_stream_close(&p->as);
    if (close_ret != 0 && !am_stop(p) && !p->failed)
        am_fail(p, "audio decoder failed");
    pthread_mutex_lock(&p->m);
    p->prod_eof = 1;
    pthread_cond_broadcast(&p->ready);
    pthread_cond_broadcast(&p->freec);
    pthread_mutex_unlock(&p->m);
    return NULL;
}

static void am_prod_cleanup(am_prod_t *p)
{
    audio_stream_close(&p->as);
    if (p->lock_mask & AM_LOCK_READY)
        pthread_cond_destroy(&p->ready);
    if (p->lock_mask & AM_LOCK_FREEC)
        pthread_cond_destroy(&p->freec);
    if (p->lock_mask & AM_LOCK_M)
        pthread_mutex_destroy(&p->m);
    for (unsigned i = 0; i < AM_RING_SLOTS; i++)
        free(p->slots[i]);
    free(p->fbuf);
    am_packed_table_free(&p->packed_tbl);
    free(p->gauss_h);
    free(p->gauss_hist);
}

int am_live_packed_supported(double f_c, double pio_clock)
{
    return am_packed_plan(f_c, pio_clock, NULL);
}

double am_live_carrier_hz(double f_c, double pio_clock)
{
    am_packed_plan_t plan;
    memset(&plan, 0, sizeof(plan));
    if (am_packed_plan(f_c, pio_clock, &plan) && plan.period > 0u)
        return pio_clock * (double)plan.cycles / (double)plan.period;
    uint32_t cdiv = pio_divider_from_freq(pio_clock, f_c);
    if (cdiv == 0u)
        return f_c;
    return pio_clock * 256.0 / (2.0 * (double)cdiv);
}

static int am_setup_packed_pio(rp1_pio_t *pio, int pin, size_t block_bytes,
                               int drive)
{
    if (rp1_open(pio, pin) != 0)
        return -1;
    if (rp1_gpio_init(pio, pin) != 0 ||
        rp1_gpio_func(pio, pin, RP1_GPIO_FUNC_PIO) != 0 ||
        rp1_gpio_pulls(pio, pin, 0, 0) != 0 ||
        rp1_gpio_input_enable(pio, pin, 1) != 0 ||
        rp1_gpio_drive(pio, pin, drive) != 0)
        goto fail;
    if (rp1_claim(pio, 1u << AM_SM_CARRIER) < 0 ||
        rp1_add_program(pio, PIO_RF_ORIGIN, pio_rf_prog,
                        PIO_RF_LEN) < 0)
        goto fail;
    uint32_t shift = rp1_shiftctrl(1, 0, 0, 0, 0) | (1u << 30);
    if (rp1_sm_init(pio, AM_SM_CARRIER, PIO_RF_ORIGIN,
                    rp1_clkdiv(1, 0),
                    rp1_execctrl(PIO_RF_ORIGIN, PIO_RF_ORIGIN),
                    shift, rp1_pinctrl((unsigned)pin, 1, (unsigned)pin, 0,
                                       (unsigned)pin)) != 0)
        goto fail;
    rp1_set_pindirs(pio, AM_SM_CARRIER, 1u << pin, 1u << pin);
    rp1_set_pins(pio, AM_SM_CARRIER, 0, 1u << pin);
    if (rp1_config_xfer_cyclic(pio, AM_SM_CARRIER, RP1_PIO_DIR_TO_SM,
                               (uint32_t)block_bytes, AM_RING_SLOTS) != 0 ||
        rp1_set_dmactrl(pio, AM_SM_CARRIER, 1, 0x80000100u | 8u) != 0)
        goto fail;
    return 0;
fail:
    rp1_close(pio);
    return -1;
}

static int am_setup_gate_pio(rp1_pio_t *pio, int pin, double f_c,
                             double pio_clock, size_t block_bytes)
{
    if (rp1_open(pio, pin) != 0)
        return -1;
    if (rp1_gpio_init(pio, pin) != 0 ||
        rp1_gpio_func(pio, pin, RP1_GPIO_FUNC_PIO) != 0 ||
        rp1_gpio_pulls(pio, pin, 0, 1) != 0 ||
        rp1_gpio_input_enable(pio, pin, 1) != 0 ||
        rp1_gpio_drive(pio, pin, 2) != 0)
        goto fail;
    if (rp1_claim(pio, (1u << AM_SM_CARRIER) | (1u << AM_SM_ENV)) < 0 ||
        rp1_add_program(pio, PIO_CARRIER_ORIGIN, pio_carrier_prog,
                        PIO_CARRIER_LEN) < 0 ||
        rp1_add_program(pio, PIO_OOK_ORIGIN, pio_ook_prog,
                        PIO_OOK_LEN) < 0)
        goto fail;
    uint32_t cdiv = pio_divider_from_freq(pio_clock, f_c);
    if (rp1_sm_init(pio, AM_SM_CARRIER, PIO_CARRIER_ORIGIN,
                    rp1_clkdiv(cdiv >> 8, cdiv & 0xff),
                    rp1_execctrl(PIO_CARRIER_ORIGIN + 1, PIO_CARRIER_ORIGIN),
                    0, rp1_pinctrl((unsigned)pin, 0, (unsigned)pin, 1,
                                   (unsigned)pin)) != 0)
        goto fail;
    rp1_set_pindirs(pio, AM_SM_CARRIER, 1u << pin, 1u << pin);
    rp1_set_pins(pio, AM_SM_CARRIER, 0, 1u << pin);

    uint32_t shift = rp1_shiftctrl(0, 0, 0, 0, 0) | (1u << 30);
    if (rp1_sm_init(pio, AM_SM_ENV, PIO_OOK_ORIGIN,
                    rp1_clkdiv(1, 0),
                    rp1_execctrl(PIO_OOK_ORIGIN + 7, PIO_OOK_ORIGIN + 2),
                    shift, rp1_pinctrl((unsigned)pin, 1, 0, 0,
                                       (unsigned)pin)) != 0)
        goto fail;
    rp1_set_pindirs(pio, AM_SM_ENV, 0, 1u << pin);
    if (rp1_config_xfer(pio, AM_SM_ENV, RP1_PIO_DIR_TO_SM,
                        (uint32_t)block_bytes, 4) != 0 ||
        rp1_set_dmactrl(pio, AM_SM_ENV, 1, 0x80000100u | 4u) != 0)
        goto fail;
    return 0;
fail:
    rp1_close(pio);
    return -1;
}

int am_live_run(const char *input_path, double f_c, int pin, double pio_clock,
                double depth, int gauss, double bt,
                live_stop_fn should_stop, void *stop_ctx,
                am_live_stats_t *stats)
{
    if (!stats) {
        fprintf(stderr, "AM live: missing stats\n");
        return -1;
    }
    memset(stats, 0, sizeof(*stats));
    if (!input_path) {
        fprintf(stderr, "AM live: missing input\n");
        return -1;
    }
    if (pin < 0 || pin > 27) {
        fprintf(stderr, "AM live: invalid GPIO %d\n", pin);
        return -1;
    }
    if (!isfinite(pio_clock) || !isfinite(f_c) || !isfinite(depth) ||
        !isfinite(bt) || !rf_pio_band_ok(f_c, pio_clock, -5000.0, 5000.0)) {
        fprintf(stderr, "AM live: invalid clock, frequency, or PIO band\n");
        return -1;
    }
    if (!(depth >= 0.0) || depth > 1.0) {
        fprintf(stderr, "AM live: --am-depth must be in [0,1]\n");
        return -1;
    }

    double delay_d = pio_clock / AM_PDM_NOMINAL;
    if (delay_d <= (double)AM_OVERHEAD + 1.0) {
        fprintf(stderr, "AM live: PDM rate 8 MHz too high for PIO clock %.0f\n",
                pio_clock);
        return -1;
    }
    uint32_t delay_word = (uint32_t)(delay_d + 0.5) - AM_OVERHEAD;
    double rate = pio_clock /
        ((double)delay_word + (double)AM_OVERHEAD + 2.0 / 32.0);

    /* Push-pull packed RF uses a periodic 200 MHz carrier bit pattern.
     * Integer-period dividers (50 MHz -> 4 cycles, 25 MHz -> 8 cycles)
     * and fractional dividers (48.03 MHz -> 533 cycles) use the same
     * producer, gate schedule, and cyclic DMA path. */
    am_packed_plan_t packed_plan;
    memset(&packed_plan, 0, sizeof(packed_plan));
    int packed = am_packed_plan(f_c, pio_clock, &packed_plan);

    am_prod_t p;
    memset(&p, 0, sizeof(p));
    atomic_init(&p.internal_stop, 0);
    p.as.fd = -1;
    p.as.pid = -1;
    p.depth = depth;
    p.rate = rate;
    p.delay_word = delay_word;
    p.packed = packed;
    p.block_bytes = packed ? AM_PACKED_BLOCK_BYTES : AM_BLOCK_BYTES;
    unsigned char *zero_block = NULL;
    p.should_stop = should_stop;
    p.stop_ctx = stop_ctx;
    p.fcap = 4096;
    p.fbuf = calloc(p.fcap, sizeof(double));
    if (!p.fbuf) {
        fprintf(stderr, "AM live: out of memory allocating filter buffer\n");
        return -1;
    }
    if (packed &&
        am_packed_table_build(&p.packed_tbl, &packed_plan,
                              delay_word + AM_OVERHEAD,
                              delay_word + AM_OVERHEAD + 2u) != 0) {
        fprintf(stderr, "AM live: out of memory building packed carrier\n");
        free(p.fbuf);
        am_packed_table_free(&p.packed_tbl);
        return -1;
    }
    p.lead_left = (uint64_t)(AM_LEAD_S * rate + 0.5);
    am_init_fir(&p);
    if (pthread_mutex_init(&p.m, NULL) != 0)
        goto cleanup;
    p.lock_mask |= AM_LOCK_M;
    if (pthread_cond_init(&p.ready, NULL) != 0)
        goto cleanup;
    p.lock_mask |= AM_LOCK_READY;
    if (pthread_cond_init(&p.freec, NULL) != 0)
        goto cleanup;
    p.lock_mask |= AM_LOCK_FREEC;
    if (am_init_gauss(&p, gauss, bt) != 0)
        goto cleanup;
    for (unsigned i = 0; i < AM_RING_SLOTS; i++) {
        p.slots[i] = malloc(p.block_bytes);
        if (!p.slots[i]) {
            fprintf(stderr, "AM live: out of memory allocating blocks\n");
            goto cleanup;
        }
    }
    if (packed) {
        zero_block = calloc(1, p.block_bytes);
        if (!zero_block) {
            fprintf(stderr, "AM live: out of memory allocating zero block\n");
            goto cleanup;
        }
    }
    if (audio_stream_open(&p.as, input_path, AM_IN_RATE) != 0) {
        fprintf(stderr, "AM live: failed to start audio decode\n");
        goto cleanup;
    }

    rp1_pio_t pio;
    int pio_ready = 0;
    if (packed) {
        /* Legacy cdiv=341 (75.0733 MHz) uses drive 3; matched live
         * validation measured lower THD/IMD with unchanged spurs.  The
         * rational 75.000 MHz pattern shares pcdiv 341 but stays on drive 2
         * because drive 3 raised its strongest -810 kHz spur.  Other
         * carriers retain the prior drive-0/drive-2 rules. */
        int drive = am_packed_drive_strength(&packed_plan);
        pio_ready = am_setup_packed_pio(&pio, pin, p.block_bytes, drive) == 0;
    }
    if (!pio_ready) {
        if (packed) {
            /* Kernels without cyclic-DMA support keep the original gate
             * path instead of failing the live stream. */
            packed = 0;
            p.packed = 0;
            p.block_bytes = AM_BLOCK_BYTES;
            free(zero_block);
            zero_block = NULL;
        }
        if (am_setup_gate_pio(&pio, pin, f_c, pio_clock,
                              p.block_bytes) != 0)
            goto cleanup;
    }

    double t_start = now_ms();
    pthread_t th;
    if (pthread_create(&th, NULL, am_producer_thread, &p) != 0) {
        rp1_close(&pio);
        goto cleanup;
    }

    uint64_t prefill_need = packed ? AM_RING_SLOTS : AM_PREFILL;
    pthread_mutex_lock(&p.m);
    while (!am_stop(&p) && !p.failed &&
           p.ring_tail < prefill_need && !p.prod_eof) {
        struct timespec ts;
        make_timeout(&ts, 50);
        pthread_cond_timedwait(&p.ready, &p.m, &ts);
    }
    int prefill_fail = p.failed;
    pthread_mutex_unlock(&p.m);

    double start_lat_ms = 0.0;
    uint64_t blocks_submitted = 0, bytes_submitted = 0;
    int failed = prefill_fail;
    if (!failed && !am_stop(&p)) {
        start_lat_ms = now_ms() - t_start;
        uint16_t enable_mask = packed
            ? (uint16_t)(1u << AM_SM_CARRIER)
            : (uint16_t)((1u << AM_SM_CARRIER) | (1u << AM_SM_ENV));
        if (rp1_set_enabled(&pio, enable_mask, 1) != 0) {
            failed = 1;
        }
    }

    double packed_starve_ms = packed
        ? 0.5 * (double)AM_RING_SLOTS *
          ((double)p.block_bytes * 8.0 / pio_clock * 1000.0)
        : 0.0;
    while (!failed && !am_stop(&p)) {
        pthread_mutex_lock(&p.m);
        int underrun = 0;
        double wait_start = now_ms();
        while (!am_stop(&p) && !p.failed &&
               p.ring_tail == p.ring_head && !p.prod_eof) {
            long slice = 50;
            if (packed) {
                double rem = packed_starve_ms - (now_ms() - wait_start);
                if (rem <= 0.0) {
                    underrun = 1;
                    break;
                }
                if (rem < (double)slice)
                    slice = (long)rem;
                if (slice < 1)
                    slice = 1;
            }
            struct timespec ts;
            make_timeout(&ts, slice);
            pthread_cond_timedwait(&p.ready, &p.m, &ts);
        }
        if (underrun && !am_stop(&p) && !p.failed &&
            p.ring_tail == p.ring_head && !p.prod_eof) {
            p.failed = 1;
            snprintf(p.err, sizeof(p.err),
                     "DMA underrun: input stalled before cyclic ring wrap");
            p.prod_eof = 1;
            pthread_cond_broadcast(&p.ready);
            pthread_cond_broadcast(&p.freec);
            atomic_store_explicit(&p.internal_stop, 1,
                                  memory_order_release);
            pthread_mutex_unlock(&p.m);
            failed = 1;
            break;
        }
        if (p.failed) {
            failed = 1;
            pthread_mutex_unlock(&p.m);
            break;
        }
        if (p.ring_tail == p.ring_head) {
            int done = p.prod_eof;
            pthread_mutex_unlock(&p.m);
            if (done)
                break;
            continue;
        }
        unsigned slot = (unsigned)(p.ring_head % AM_RING_SLOTS);
        unsigned char *data = p.slots[slot];
        size_t len = p.slot_len[slot];
        pthread_mutex_unlock(&p.m);

        int ret;
        if (packed) {
            ret = rp1_xfer_data_cyclic_stoppable(&pio, AM_SM_CARRIER,
                                                 RP1_PIO_DIR_TO_SM, data,
                                                 (uint32_t)len,
                                                 (uint32_t)p.block_bytes,
                                                 am_cyclic_stop_cb, &p);
        } else {
            ret = rp1_xfer_data(&pio, AM_SM_ENV, RP1_PIO_DIR_TO_SM,
                                data, (uint32_t)len);
        }
        pthread_mutex_lock(&p.m);
        if (ret == 0) {
            blocks_submitted++;
            bytes_submitted += len;
        }
        p.ring_head++;
        pthread_cond_broadcast(&p.freec);
        pthread_mutex_unlock(&p.m);
        if (ret != 0) {
            if (!am_stop(&p))
                failed = 1;
            break;
        }
    }

    if (!failed && packed && !am_stop(&p)) {
        /* Overwrite the cyclic ring with zero periods and wait for the
         * last valid periods to play out, so wrapping cannot replay old
         * audio and the transmitter stops at the EOF boundary. */
        for (unsigned i = 0; i < AM_RING_SLOTS && !am_stop(&p); i++) {
            int zret = rp1_xfer_data_cyclic_stoppable(
                &pio, AM_SM_CARRIER, RP1_PIO_DIR_TO_SM, zero_block,
                (uint32_t)p.block_bytes, (uint32_t)p.block_bytes,
                am_cyclic_stop_cb, &p);
            if (zret != 0) {
                if (!am_stop(&p))
                    failed = 1;
                break;
            }
        }
    }
    if (!failed && !packed && !am_stop(&p) && blocks_submitted > 0) {
        double block_air_ms =
            (double)(p.block_bytes * 8u) / rate * 1000.0;
        int q = blocks_submitted < 4 ? (int)blocks_submitted : 4;
        double drain = ((double)q * block_air_ms) / 1000.0 + 0.15;
        am_wait_ms(&p, drain * 1000.0);
    }

    if (packed) {
        rp1_set_enabled(&pio, 1u << AM_SM_CARRIER, 0);
        rp1_set_pindirs(&pio, AM_SM_CARRIER, 0, 1u << pin);
        rp1_set_pins(&pio, AM_SM_CARRIER, 0, 1u << pin);
    } else {
        rp1_set_enabled(&pio, 1u << AM_SM_ENV, 0);
        rp1_set_pindirs(&pio, AM_SM_ENV, 0, 1u << pin);
        rp1_set_enabled(&pio, 1u << AM_SM_CARRIER, 0);
        rp1_set_pindirs(&pio, AM_SM_CARRIER, 0, 1u << pin);
        rp1_set_pins(&pio, AM_SM_CARRIER, 0, 1u << pin);
    }
    rp1_close(&pio);

    atomic_store_explicit(&p.internal_stop, 1, memory_order_release);
    pthread_mutex_lock(&p.m);
    pthread_cond_broadcast(&p.freec);
    pthread_mutex_unlock(&p.m);
    pthread_join(th, NULL);

    double end_ms = now_ms();
    if (p.failed)
        failed = 1;
    if (failed) {
        pthread_mutex_lock(&p.m);
        if (p.err[0])
            fprintf(stderr, "AM live: %s\n", p.err);
        pthread_mutex_unlock(&p.m);
    }
    stats->audio_samples = p.filtered_total;
    stats->pdm_bits = p.pdm_bits;
    stats->pdm_blocks = blocks_submitted;
    stats->pdm_bytes = bytes_submitted;
    double sub_bits;
    if (packed)
        sub_bits = (double)bytes_submitted * 8.0;
    else
        sub_bits = bytes_submitted >= 4
            ? (double)(bytes_submitted - 4) * 8.0 : 0.0;
    stats->air_ms = sub_bits / (packed ? pio_clock : rate) * 1000.0;
    stats->elapsed_ms = end_ms - t_start;
    stats->start_latency_ms = start_lat_ms;
    stats->failed = failed;
    stats->packed_rf = packed;
    free(zero_block);
    am_prod_cleanup(&p);
    return failed ? -1 : 0;

cleanup:
    free(zero_block);
    am_prod_cleanup(&p);
    return -1;
}
