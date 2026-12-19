#ifndef RP1TX_STREAM_H
#define RP1TX_STREAM_H

#include <stddef.h>
#include <stdint.h>

typedef int (*live_submit_fn)(void *ctx, const void *data, size_t bytes);
typedef int (*live_stop_fn)(void *ctx);
typedef void (*live_finish_fn)(void *ctx);

typedef struct {
    uint64_t iq_samples;
    uint64_t s_blocks;
    uint64_t rf_blocks;
    uint64_t rf_chunks;
    uint64_t rf_bytes;
    uint64_t tx_empty_waits;
    double tx_max_empty_ms;
    double tx_submit_span_ms;
    double rf_air_ms;
    double wall_ms;
    double start_latency_ms;
    double overrun_ms;
    int failed;
} live_stream_stats_t;

/* Real-time SSB voice streaming: ffmpeg-decoded mono 24 kHz PCM is
 * filtered to analytic IQ, leveled by a lookahead peak AGC targeting
 * drive, then fused with the 200 Mbit/s carrier modulator and BP
 * sigma-delta in one core to produce 2.5 Mbit packed RF blocks (300 IQ
 * samples each).  Two RF blocks are aggregated into one 625,000-byte
 * (25 ms) cyclic DMA period (single 312,500-byte periods showed
 * period-boundary carrier phase steps on this driver/DMA combination)
 * and handed to submit().  The caller owns DMA/PIO, must have the
 * carrier SM enabled, and must configure a LIVE_DMA_PERIODS-period cyclic
 * xfer whose period size is LIVE_RF_PERIOD_BYTES.  submit() must block
 * until the period has been copied into a free cyclic ring slot.  When
 * the TX thread exits (EOF drain, stop, or underrun) it calls
 * finish_tx() to quiesce the PIO before the other threads are joined.  At EOF
 * the stream submits LIVE_DMA_PERIODS zero periods so the ring drains all
 * valid RF before the caller disables the SM; if the producer stalls
 * after transmitting starts, the stream stops itself while at least
 * LIVE_STARVE_MARGIN_MS of committed RF remains.  submit() must return an
 * underrun error promptly instead of replaying a period. */
int live_stream_run(const char *input_path, double f_c, int usb,
                    double highpass, double lowpass, double damping,
                    double drive, unsigned rf_rate,
                    live_submit_fn submit, void *submit_ctx,
                    live_stop_fn should_stop, void *stop_ctx,
                    live_finish_fn finish_tx, void *finish_ctx,
                    live_stream_stats_t *stats);

#define LIVE_RF_BLOCK_BYTES 312500u
#define LIVE_RF_BLOCK_BITS  2500000u
#define LIVE_RF_BLOCK_AIRTIME_MS 12.5
/* Two blocks (625,000 bytes, 25 ms) per cyclic period avoid the
 * period-boundary phase steps seen with 312,500-byte periods.  Eight
 * periods keep 5,000,000 bytes (200 ms airtime) in flight. */
#define LIVE_BLOCKS_PER_PERIOD 2u
#define LIVE_RF_PERIOD_BYTES \
    (LIVE_RF_BLOCK_BYTES * LIVE_BLOCKS_PER_PERIOD)
#define LIVE_RF_PERIOD_AIRTIME_MS \
    (LIVE_RF_BLOCK_AIRTIME_MS * (double)LIVE_BLOCKS_PER_PERIOD)
#define LIVE_DMA_PERIODS    8u

/* Stop if committed RF would fall below half the ring airtime (100 ms)
 * before the next period can be submitted.  Once hardware starts on the
 * LIVE_DMA_PERIODS-th accepted period, committed RF ends at
 * dma_start_ms + committed_periods * period airtime.  The deadline
 * belongs to the DMA budget, not to an individual block wait, so a block
 * arriving halfway through a period does not extend it. */
#define LIVE_STARVE_MARGIN_MS \
    (0.5 * (double)LIVE_DMA_PERIODS * LIVE_RF_PERIOD_AIRTIME_MS)

typedef struct {
    int dma_started;
    double dma_start_ms;
    uint64_t committed_periods;
} live_tx_budget_t;

static inline int live_tx_starved(const live_tx_budget_t *b, double now_ms)
{
    if (!b->dma_started)
        return 0;
    double committed_end_ms = b->dma_start_ms +
        (double)b->committed_periods * LIVE_RF_PERIOD_AIRTIME_MS;
    return now_ms >= committed_end_ms - LIVE_STARVE_MARGIN_MS;
}

static inline void live_tx_note_submit(live_tx_budget_t *b, double issue_ms)
{
    b->committed_periods++;
    if (!b->dma_started && b->committed_periods == LIVE_DMA_PERIODS) {
        b->dma_started = 1;
        b->dma_start_ms = issue_ms;
    }
}

#endif
