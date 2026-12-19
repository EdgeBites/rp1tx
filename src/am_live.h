#ifndef RP1TX_AM_LIVE_H
#define RP1TX_AM_LIVE_H

#include <stddef.h>
#include <stdint.h>
#include "stream.h"

typedef struct {
    uint64_t audio_samples;
    uint64_t pdm_bits;
    uint64_t pdm_blocks;
    uint64_t pdm_bytes;
    double air_ms;
    double elapsed_ms;
    double start_latency_ms;
    int failed;
    int packed_rf;
} am_live_stats_t;

/* Real-time AM-PIO voice stream (carrier SM + 1 MS/s PDM gate SM).
 * Audio is decoded by ffmpeg to mono 24 kHz, 5 kHz low-passed, linearly
 * resampled to the exact PIO PDM rate, and sigma-delta PDM encoded with
 * envelope v = 0.45 * (1 + depth * s).  Blocks are handed to the PDM SM
 * through a 4-buffer non-cyclic DMA ring. */
int am_live_run(const char *input_path, double f_c, int pin, double pio_clock,
                double depth, int gauss, double bt,
                live_stop_fn should_stop, void *stop_ctx,
                am_live_stats_t *stats);

/* True when the carrier's PIO-divider period is an even integer number of
 * PIO clock cycles, so the live path can emit a push-pull packed-RF stream. */
int am_live_packed_supported(double f_c, double pio_clock);

/* Actual carrier frequency emitted by the selected packed/gate plan. */
double am_live_carrier_hz(double f_c, double pio_clock);

#endif
