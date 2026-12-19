#ifndef RP1TX_FM_LIVE_H
#define RP1TX_FM_LIVE_H

#include <stddef.h>
#include <stdint.h>
#include "stream.h"

typedef struct {
    uint64_t audio_samples;
    uint64_t rf_blocks;
    uint64_t rf_chunks;
    uint64_t rf_bytes;
    double air_ms;
    double elapsed_ms;
    double start_latency_ms;
    int failed;
} fm_live_stats_t;

/* fm_div: FM_LIVE_DIV_AUTO selects automatically, 0 forces the legacy
 * fractional 191.76 Mbit/s clock, 2..16 forces that integer divider. */
#define FM_LIVE_DIV_AUTO (-1)

typedef struct {
    double rf_rate;
    unsigned div_int;
    unsigned div_frac;
} fm_live_rate_t;

/* Resolve the live-FM clock plan without touching hardware (used for
 * startup reporting and tests).  Returns 0 on success, -1 with an error
 * message otherwise. */
int fm_live_rate_select(double f_c, double fm_dev, int fm_div,
                        fm_live_rate_t *out, char *err, size_t errlen);

/* Real-time NBFM direct-RF voice stream for `fm-pio --live`.
 * Audio is decoded by ffmpeg to mono 24 kHz, 3 kHz low-passed, and
 * frequency-modulated onto a direct-RF band-pass sigma-delta carrier.
 * With the default FM_LIVE_DIV_AUTO, the slowest integer PIO divider
 * whose bit rate keeps 2.8x headroom above carrier + deviation is used
 * (14/5 rational block scheduling); if none qualifies, the legacy
 * fractional 1 + 11/256 (191.76 Mbit/s, 639,200-byte blocks) clock is
 * retained.  Pass 0 to force that legacy clock or 2..16 for an explicit
 * 200 MHz / divider integer rate.  Each RF block is fed as one period
 * into a 16-period kernel cyclic DMA ring.  With `loop`, a regular file is
 * decoded once and streamed repeatedly until stop. */
int fm_live_run(const char *input_path, double f_c, int pin, double pio_clock,
                double fm_dev, int loop, live_stop_fn should_stop,
                void *stop_ctx, fm_live_stats_t *stats, int fm_div);

#endif
