/* rf_limits.h - transmit frequency limits shared by CLI modes and tests.
 *
 * Direct-RF modes synthesize a 1-bit sample stream and must keep the whole
 * occupied band strictly inside (0, sample_rate/2).  PIO-carrier modes use
 * the RP1 fractional divider: pio_clock/(2*divider), with a 1/256 divider
 * step.  Their rounded carrier must fit the divider range; modulated PIO
 * modes additionally need the occupied band below pio_clock/2.
 */
#ifndef RPITX_RF_LIMITS_H
#define RPITX_RF_LIMITS_H

#include <math.h>
#include <stdint.h>

#define RF_PIO_DIV_MAX (65535.0 + 255.0 / 256.0)

static inline int rf_rate_valid(double pio_clock, double rf_rate)
{
    return isfinite(pio_clock) && pio_clock > 0.0 &&
           isfinite(rf_rate) && rf_rate > 0.0;
}

/* Direct-RF band [f_c + lo_off, f_c + hi_off] strictly inside Nyquist. */
static inline int rf_direct_band_ok(double f_c, double rf_rate,
                                    double lo_off, double hi_off)
{
    if (!isfinite(f_c) || !isfinite(rf_rate) || rf_rate <= 0.0 ||
        !isfinite(lo_off) || !isfinite(hi_off) || lo_off > hi_off)
        return 0;
    double nyq = 0.5 * rf_rate;
    double lo = f_c + lo_off;
    double hi = f_c + hi_off;
    return isfinite(nyq) && nyq > 0.0 &&
           isfinite(lo) && isfinite(hi) && lo > 0.0 && hi < nyq;
}

static inline int rf_pio_plan(double f_c, double pio_clock, double *actual)
{
    if (!isfinite(f_c) || !isfinite(pio_clock) || f_c <= 0.0 || pio_clock <= 0.0)
        return 0;
    double d = pio_clock / (2.0 * f_c);
    if (!isfinite(d) || d < 1.0 || d > RF_PIO_DIV_MAX)
        return 0;
    uint32_t div = (uint32_t)(d * 256.0 + 0.5);
    if (div < 256u || div > 0xFFFFFFu)
        return 0;
    if (actual)
        *actual = pio_clock * 256.0 / (2.0 * (double)div);
    return 1;
}

/* Unmodulated PIO carrier: divider range 1.0 .. 65535+255/256 (inclusive). */
static inline int rf_pio_carrier_ok(double f_c, double pio_clock)
{
    return rf_pio_plan(f_c, pio_clock, NULL);
}

/* Modulated PIO carrier: use the rounded hardware frequency, and keep the
 * occupied band strictly inside (0, pio_clock/2). */
static inline int rf_pio_band_ok(double f_c, double pio_clock,
                                 double lo_off, double hi_off)
{
    if (!isfinite(lo_off) || !isfinite(hi_off) || lo_off > hi_off)
        return 0;
    double actual;
    if (!rf_pio_plan(f_c, pio_clock, &actual))
        return 0;
    double nyq = 0.5 * pio_clock;
    double lo = actual + lo_off;
    double hi = actual + hi_off;
    return isfinite(nyq) && nyq > 0.0 &&
           isfinite(lo) && isfinite(hi) && lo > 0.0 && hi < nyq;
}

static inline void rf_ssb_offsets(int usb, double bandwidth,
                                  double *lo_off, double *hi_off)
{
    if (usb) {
        *lo_off = 0.0;
        *hi_off = bandwidth;
    } else {
        *lo_off = -bandwidth;
        *hi_off = 0.0;
    }
}

#endif
