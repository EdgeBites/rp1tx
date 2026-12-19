/* am_packed.h - periodic carrier tables for packed live AM.
 *
 * The RP1 PIO fractional clock divider for a rounded carrier divider cdiv
 * (8.8 fixed point) advances the carrier state machine every cdiv/256 PIO
 * clocks.  Its output pattern repeats after the smallest even number of
 * carrier-state intervals whose total duration is an integer number of PIO
 * clocks.  This header computes that period, builds the carrier bit pattern
 * and the per-phase gated chunks used by the live AM producer, and is kept
 * separate so the table logic can be unit-tested without PIO/audio setup.
 *
 * Two pattern builders are supported:
 *   - Legacy hardware-style accumulator for the rounded divider (the
 *     original pattern).
 *   - A short rational pattern (N carrier cycles in an even L-clock period)
 *     that approximates the requested frequency much more accurately.  It is
 *     selected only when an offline spectral check shows the legacy rounded
 *     carrier has strong close-in pattern spurs (e.g. 75 MHz) and the
 *     rational pattern removes them without adding a stronger spur.
 */
#ifndef RPITX_AM_PACKED_H
#define RPITX_AM_PACKED_H

#include <math.h>
#include <stdint.h>
#include <stdlib.h>

#include "pio_programs.h"

#define AM_PACKED_MAX_PERIOD 65536u
#define AM_PACKED_MODE_LEGACY   0u
#define AM_PACKED_MODE_RATIONAL 1u
#define AM_PACKED_FS            200000000.0
#define AM_PACKED_SELECT_MAX_PERIOD 8192u
#define AM_PACKED_RATIONAL_MAX_PERIOD 4096u
#define AM_PACKED_RATIONAL_TOL 2000.0
#define AM_PACKED_SELECT_BW    1250000.0
#define AM_PACKED_SELECT_BROAD_BW 10000000.0
#define AM_PACKED_SELECT_MIN_DB (-25.0)

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

typedef struct {
    uint32_t pcdiv;
    unsigned period;
    unsigned cycles;
    unsigned mode;
} am_packed_plan_t;

/* GPIO pad drive strength for a packed carrier plan.  Legacy cdiv=341
 * (75.0733 MHz) uses drive 3 after matched live validation measured lower
 * THD/IMD with unchanged spurs.  The rational 75.000 MHz pattern shares
 * pcdiv 341 but stays on drive 2 because drive 3 raised its strongest
 * -810 kHz spur.  Other carriers keep the existing divider rule. */
static inline int am_packed_drive_strength(const am_packed_plan_t *plan)
{
    if (!plan)
        return 2;
    if (plan->pcdiv >= 465u)
        return 0;
    if (plan->pcdiv == 341u && plan->mode == AM_PACKED_MODE_LEGACY)
        return 3;
    return 2;
}

typedef struct {
    unsigned period;
    unsigned step[2];
    uint32_t *chunk;         /* 2 rows of period gated-carrier chunks */
} am_packed_table_t;

/* Fill carrier[0..period-1] with the legacy alternating carrier-state
 * pattern implied by rounded divider pcdiv.  Returns 0 on success, -1 if
 * the interval schedule does not exactly fill period. */
static inline int am_packed_carrier_fill(uint32_t pcdiv, unsigned period,
                                         unsigned char *carrier)
{
    if (!carrier || period < 2u || period > AM_PACKED_MAX_PERIOD)
        return -1;
    unsigned g = 1;
    while (g < 256u && (pcdiv % (g << 1)) == 0u)
        g <<= 1;
    unsigned n = 256u / g;
    if (n < 2u)
        n = 2u;
    unsigned intpart = pcdiv >> 8;
    unsigned frac = pcdiv & 0xffu;
    unsigned acc = 0, pos = 0, level = 1;
    for (unsigned i = 0; i < n; i++) {
        acc += frac;
        unsigned step = intpart;
        if (acc >= 256u) {
            acc -= 256u;
            step++;
        }
        if (step == 0)
            step = 1;
        for (unsigned j = 0; j < step; j++) {
            if (pos >= period)
                return -1;
            carrier[pos++] = (unsigned char)level;
        }
        level ^= 1u;
    }
    return pos == period ? 0 : -1;
}

/* Fill an even-length, equal-high/low rational pattern with `cycles` full
 * carrier cycles over `period` PIO clocks.  Edges start at rounded ideal
 * positions k*period/(2*cycles) and are nudged by the minimum squared timing
 * error necessary to make the high and low totals exactly period/2. */
static inline int am_packed_carrier_fill_rational(unsigned cycles,
                                                   unsigned period,
                                                   unsigned char *carrier)
{
    if (!carrier || period < 2u || period > AM_PACKED_MAX_PERIOD ||
        (period & 1u) || cycles == 0u || 2ULL * cycles > period)
        return -1;
    unsigned n = 2u * cycles;
    unsigned *edge = malloc((size_t)(n + 1u) * sizeof(unsigned));
    if (!edge)
        return -1;
    for (unsigned k = 0; k <= n; k++)
        edge[k] = (unsigned)(((uint64_t)k * (uint64_t)period +
                              (uint64_t)n / 2u) / (uint64_t)n);
    edge[0] = 0;
    edge[n] = period;
    for (unsigned k = 0; k < n; k++) {
        if (edge[k + 1] <= edge[k]) {
            free(edge);
            return -1;
        }
    }
    long high = 0;
    for (unsigned k = 0; k < n; k += 2)
        high += (long)(edge[k + 1] - edge[k]);
    long diff = 2L * high - (long)period; /* even; high-low */
    while (diff != 0) {
        long want = diff > 0 ? -1 : 1; /* desired change in D per edge step */
        unsigned best_k = 0;
        int best_delta = 0;
        double best_cost = 1e300;
        for (unsigned k = 1; k < n; k++) {
            int delta;
            /* Increasing edge k changes D by +/-2 depending on parity:
             * even k: high loses 1 / low gains 1 => D -2;
             * odd k:  high gains 1 / low loses 1 => D +2. */
            if ((k & 1u) == 0u)
                delta = want < 0 ? 1 : -1;
            else
                delta = want < 0 ? -1 : 1;
            long ne = (long)edge[k] + delta;
            if (ne <= (long)edge[k - 1] || ne >= (long)edge[k + 1])
                continue;
            double ideal = (double)k * (double)period / (double)n;
            double old_err = (double)edge[k] - ideal;
            double new_err = (double)ne - ideal;
            double cost = new_err * new_err - old_err * old_err;
            if (cost < best_cost) {
                best_cost = cost;
                best_k = k;
                best_delta = delta;
            }
        }
        if (!best_delta) {
            free(edge);
            return -1;
        }
        edge[best_k] = (unsigned)((long)edge[best_k] + best_delta);
        diff += (long)want * 2L;
    }
    unsigned pos = 0, level = 1;
    for (unsigned k = 0; k < n; k++) {
        unsigned dur = edge[k + 1] - edge[k];
        if (pos + dur > period) {
            free(edge);
            return -1;
        }
        for (unsigned j = 0; j < dur; j++)
            carrier[pos++] = (unsigned char)level;
        level ^= 1u;
    }
    free(edge);
    return pos == period && level == 1 ? 0 : -1;
}

static inline int am_packed_carrier_fill_mode(uint32_t pcdiv, unsigned period,
                                              unsigned cycles, unsigned mode,
                                              unsigned char *carrier)
{
    if (mode == AM_PACKED_MODE_LEGACY)
        return am_packed_carrier_fill(pcdiv, period, carrier);
    if (mode == AM_PACKED_MODE_RATIONAL)
        return am_packed_carrier_fill_rational(cycles, period, carrier);
    return -1;
}

/* Direct DFT bin (real, imag) of a 0/1 carrier bit pattern. */
static inline void am_packed_dft_bin(const unsigned char *carrier,
                                     unsigned period, unsigned k,
                                     double *out_re, double *out_im)
{
    double ang = -2.0 * M_PI * (double)k / (double)period;
    double wr = cos(ang), wi = sin(ang);
    double cr = 1.0, ci = 0.0, re = 0.0, im = 0.0;
    for (unsigned n = 0; n < period; n++) {
        if (carrier[n]) {
            re += cr;
            im += ci;
        }
        double nr = cr * wr - ci * wi;
        ci = cr * wi + ci * wr;
        cr = nr;
    }
    *out_re = re;
    *out_im = im;
}

/* Carrier fundamental level relative to an ideal 50%-duty square wave of
 * the same period (0 dB ideal). */
static inline double am_packed_amp_db(const unsigned char *carrier,
                                      unsigned period, unsigned cycles)
{
    double re = 0.0, im = 0.0;
    am_packed_dft_bin(carrier, period, cycles, &re, &im);
    double mag = hypot(re, im);
    return 20.0 * log10(mag * M_PI / (double)period + 1e-30);
}

/* Scan spectral bins within +/-band of the carrier bin.  Returns the
 * strongest line (dBc relative to carrier) and integrated power (dB
 * relative to carrier power) over all other bins, excluding DC and the
 * conjugate carrier bin. */
static inline int am_packed_spectrum_stats(const unsigned char *carrier,
                                           unsigned period, unsigned cycles,
                                           double band, double *max_db,
                                           double *sum_db)
{
    if (!carrier || period < 2u || cycles == 0u || cycles >= period / 2u ||
        !max_db || !sum_db || !(band > 0.0))
        return -1;
    double cre = 0.0, cim = 0.0;
    am_packed_dft_bin(carrier, period, cycles, &cre, &cim);
    double ref = cre * cre + cim * cim;
    if (!(ref > 0.0))
        return -1;
    double df = AM_PACKED_FS / (double)period;
    long mo = (long)(band / df);
    if (mo < 0)
        mo = 0;
    if (mo > (long)(period / 2u))
        mo = (long)(period / 2u);
    double mx = -300.0, sum = 0.0;
    unsigned conj = period - cycles;
    for (long o = -mo; o <= mo; o++) {
        if (o == 0)
            continue;
        long kk = (long)cycles + o;
        kk %= (long)period;
        if (kk < 0)
            kk += (long)period;
        if (kk == 0 || (unsigned)kk == conj)
            continue;
        double re = 0.0, im = 0.0;
        am_packed_dft_bin(carrier, period, (unsigned)kk, &re, &im);
        double ratio = (re * re + im * im) / ref;
        sum += ratio;
        double db = 10.0 * log10(ratio + 1e-30);
        if (db > mx)
            mx = db;
    }
    *max_db = mx;
    *sum_db = sum > 0.0 ? 10.0 * log10(sum) : -300.0;
    return 0;
}

/* Find the shortest even rational period whose frequency is within
 * AM_PACKED_RATIONAL_TOL of f_c.  Returns 0 if none fits the cap. */
static inline int am_packed_rational_find(double f_c, double pio_clock,
                                           unsigned *period_out,
                                           unsigned *cycles_out)
{
    for (unsigned period = 2u; period <= AM_PACKED_RATIONAL_MAX_PERIOD;
         period += 2u) {
        double cf = f_c * (double)period / pio_clock;
        unsigned cycles = (unsigned)floor(cf + 0.5);
        if (cycles == 0u || 2ULL * cycles > period)
            continue;
        double freq = pio_clock * (double)cycles / (double)period;
        if (fabs(freq - f_c) <= AM_PACKED_RATIONAL_TOL) {
            if (period_out)
                *period_out = period;
            if (cycles_out)
                *cycles_out = cycles;
            return 0;
        }
    }
    return -1;
}

/* Choose the carrier pattern and period for a rounded divider. */
static inline int am_packed_plan(double f_c, double pio_clock,
                                 am_packed_plan_t *out)
{
    if (out)
        out->mode = AM_PACKED_MODE_LEGACY;
    if (!(fabs(pio_clock - AM_PACKED_FS) <= 0.5))
        return 0;
    uint32_t pcdiv = pio_divider_from_freq(pio_clock, f_c);
    if (pcdiv == 0u)
        return 0;
    /* Keep the previous odd-period integer-divider rejection (asymmetric
     * fractional half-periods such as cdiv 384/640). */
    if ((pcdiv % 128u) == 0u && (((pcdiv / 128u) & 1u) != 0u))
        return 0;
    /* Drive sweep: packed beat gate at cdiv >= 465 (<=55 MHz) and
     * cdiv <= 350 (>=73.1 MHz, tested 75/95 MHz), while gate measured
     * cleaner at 60/66.7 MHz (cdiv 427/384).  Leave the untested divider
     * gap on the conservative gate fallback. */
    if (pcdiv > 350u && pcdiv < 465u)
        return 0;
    unsigned g = 1;
    while (g < 256u && (pcdiv % (g << 1)) == 0u)
        g <<= 1;
    unsigned n = 256u / g;
    if (n < 2u)
        n = 2u;
    uint64_t per64 = (uint64_t)n * (uint64_t)pcdiv / 256u;
    if (per64 < 2u || per64 > AM_PACKED_MAX_PERIOD)
        return 0;
    unsigned period = (unsigned)per64;
    unsigned cycles = n / 2u;
    unsigned mode = AM_PACKED_MODE_LEGACY;

    /* Only examine a rational replacement when the legacy pattern has a
     * strong close-in sideband.  Already-clean carriers keep the original
     * hardware-style pattern and its validated modulation behaviour. */
    if ((pcdiv & 0xffu) != 0u) {
        unsigned char *old = malloc(period);
        if (old && am_packed_carrier_fill(pcdiv, period, old) == 0) {
            double old_max = -300.0, old_sum = -300.0;
            if (am_packed_spectrum_stats(old, period, cycles,
                                         AM_PACKED_SELECT_BW,
                                         &old_max, &old_sum) == 0 &&
                old_max > AM_PACKED_SELECT_MIN_DB) {
                unsigned p2 = 0, c2 = 0;
                if (am_packed_rational_find(f_c, pio_clock, &p2, &c2) == 0 &&
                    p2 >= 2u && p2 <= AM_PACKED_SELECT_MAX_PERIOD) {
                    unsigned char *cand = malloc(p2);
                    if (cand &&
                        am_packed_carrier_fill_rational(c2, p2, cand) == 0) {
                        double new_max = -300.0, new_sum = -300.0;
                        double old_amp = am_packed_amp_db(old, period, cycles);
                        double new_amp = am_packed_amp_db(cand, p2, c2);
                        if (am_packed_spectrum_stats(cand, p2, c2,
                                                     AM_PACKED_SELECT_BW,
                                                     &new_max, &new_sum) == 0 &&
                            new_max <= old_max - 6.0 &&
                            new_sum <= old_sum - 3.0 &&
                            new_amp >= old_amp - 0.5) {
                            double f_new = pio_clock * (double)c2 / (double)p2;
                            double broad = 0.5 * pio_clock - f_new;
                            if (broad > AM_PACKED_SELECT_BROAD_BW)
                                broad = AM_PACKED_SELECT_BROAD_BW;
                            double old_bmax = -300.0, old_bsum = -300.0;
                            double new_bmax = -300.0, new_bsum = -300.0;
                            if (broad > 0.0 &&
                                am_packed_spectrum_stats(old, period, cycles,
                                                         broad, &old_bmax,
                                                         &old_bsum) == 0 &&
                                am_packed_spectrum_stats(cand, p2, c2,
                                                         broad, &new_bmax,
                                                         &new_bsum) == 0 &&
                                new_bmax <= old_bmax - 3.0 &&
                                new_bsum <= old_bsum) {
                                period = p2;
                                cycles = c2;
                                mode = AM_PACKED_MODE_RATIONAL;
                            }
                        }
                    }
                    free(cand);
                }
            }
        }
        free(old);
    }

    if (out) {
        out->pcdiv = pcdiv;
        out->period = period;
        out->cycles = cycles;
        out->mode = mode;
    }
    return 1;
}

static inline void am_packed_table_free(am_packed_table_t *t)
{
    if (!t)
        return;
    free(t->chunk);
    t->chunk = NULL;
    t->period = 0;
    t->step[0] = 0;
    t->step[1] = 0;
}

/* Build the per-phase chunks for gate durations dur0/dur1 (PIO cycles). */
static inline int am_packed_table_build(am_packed_table_t *t,
                                        const am_packed_plan_t *plan,
                                        unsigned dur0, unsigned dur1)
{
    if (!t || !plan)
        return -1;
    unsigned period = plan->period;
    if (period < 2u || period > AM_PACKED_MAX_PERIOD ||
        dur0 == 0u || dur0 > 32u || dur1 == 0u || dur1 > 32u)
        return -1;
    am_packed_table_free(t);
    t->chunk = calloc(2u * (size_t)period, sizeof(uint32_t));
    unsigned char *carrier = malloc(period);
    if (!t->chunk || !carrier) {
        free(carrier);
        am_packed_table_free(t);
        return -1;
    }
    if (am_packed_carrier_fill_mode(plan->pcdiv, period, plan->cycles,
                                    plan->mode, carrier) != 0) {
        free(carrier);
        am_packed_table_free(t);
        return -1;
    }
    t->period = period;
    unsigned durs[2] = { dur0, dur1 };
    for (unsigned d = 0; d < 2; d++) {
        t->step[d] = durs[d] % period;
        uint32_t *row = t->chunk + (size_t)d * period;
        for (unsigned ph = 0; ph < period; ph++) {
            uint32_t ch = 0;
            unsigned idx = ph;
            for (unsigned k = 0; k < durs[d]; k++) {
                ch = (ch << 1) | (uint32_t)carrier[idx];
                if (++idx == period)
                    idx = 0;
            }
            row[ph] = ch;
        }
    }
    free(carrier);
    return 0;
}

#endif
