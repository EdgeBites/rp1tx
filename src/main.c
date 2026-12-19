/* rp1tx - RP1 PIO HF transmitter bring-up and SSB polar engine */
#define _GNU_SOURCE
#include "rp1_pio.h"
#include "pio_programs.h"
#include "rf_limits.h"
#include "dsp.h"
#include "audio.h"
#include "stream.h"
#include "am_live.h"
#include "fm_live.h"

#include <errno.h>
#include <fcntl.h>
#include <getopt.h>
#include <math.h>
#include <pthread.h>
#include <signal.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <time.h>
#include <unistd.h>

#include <misc/rp1_pio_if.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

#define SM_CARRIER 0
#define SM_ENV 1
#define SM_COUNTER 2

static volatile sig_atomic_t g_stop;

static void on_signal(int sig)
{
    (void)sig;
    g_stop = 1;
}

static int rf_should_stop(void *ctx)
{
    (void)ctx;
    return g_stop ? 1 : 0;
}

static double now_sec(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (double)ts.tv_sec + (double)ts.tv_nsec * 1e-9;
}

/* Wait for queued RF to drain, but stop promptly on SIGINT/SIGTERM.
 * Short relative slices close the signal-between-check-and-sleep race. */
static void stop_wait(double seconds)
{
    while (seconds > 0.0 && !g_stop) {
        double slice = seconds > 0.02 ? 0.02 : seconds;
        struct timespec ts = {
            .tv_sec = 0,
            .tv_nsec = (long)(slice * 1e9)
        };
        if (ts.tv_nsec <= 0)
            ts.tv_nsec = 1000000;
        nanosleep(&ts, NULL);
        seconds -= slice;
    }
}

static void sleep_until(double t)
{
    struct timespec ts;
    if (t <= 0)
        return;
    ts.tv_sec = (time_t)t;
    ts.tv_nsec = (long)((t - (double)ts.tv_sec) * 1e9);
    if (ts.tv_nsec < 0)
        ts.tv_nsec = 0;
    while (clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &ts, NULL) == EINTR) {
        if (g_stop)
            break;
    }
}

static void usage(void)
{
    fprintf(stderr,
        "rp1tx - RP1 PIO HF transmitter\n"
        "\n"
        "  rp1tx vfo   -f <hz> [--pin N] [--pio-clock HZ]\n"
        "  rp1tx ssb   -f <hz> [--tone HZ] [-i file.wav|file.mp3] [--duration SEC]\n"
        "              [--usb|--lsb] [--gate --baud HZ --k K --mode N]\n"
        "              [--wideband-ook --baud HZ --k K --mode N]\n"
        "              [--ook-nomc] [--ook-hp HZ] [--ook-notch HZ]\n"
        "              [--ook-ef 0|1] [--save-rf F]\n"
        "              [--lead-ms MS] [--bt B] [--pin N] [--pio-clock HZ]\n"
        "              [--engine rf|polar] [--ssb-mod lp|bp|bp-polar]\n"
        "              [--ssb-damp R] [--ssb-drive D] [--dma-kib N] [--no-cyclic]\n"
        "              [--clk-offset HZ]\n"
        "              [--phase-rate HZ] [--rf-rate HZ] [--pdm-rate HZ]\n"
        "              [--legacy-ssb] [--voice] [--live] [--voice-hp HZ]\n"
        "              [--voice-lp HZ] [--no-tx]\n"
        "  rp1tx txrf  -i <packed-rf-file> [--rf-rate HZ] [--dma-kib N]\n"
        "              [--pin N] [--pio-clock HZ]\n"
        "  rp1tx sendiq -i <file|-> -s <hz> -f <hz> [-t i16|u8|float|double] [-l]\n"
        "  rp1tx test-ook   -f <hz> [--bit-rate HZ] [--payload-bits N]\n"
        "                   [--frames N] [--pin N] [--rf-rate HZ]\n"
        "  rp1tx ook-pio   -f <hz> [--baud HZ] [--k K] [--mode N] [--seq N]\n"
        "                  [--ook-thresh N] [--ook-overhead N] [--pdm-mult N]\n"
        "                  [--pin N] [--pio-clock HZ]\n"
        "  rp1tx am-pio    -f <hz> [--frame --baud HZ --k K --mode N]\n"
        "                  [-i wav|mp3|-] [--tone HZ] [--am-depth M] "
        "[--gauss --bt B]\n"
        "                  [--live] [--duration SEC] [--phase-rate HZ]\n"
        "  rp1tx fm-pio    -f <hz> [--frame --baud HZ --k K --mode N]\n"
        "                  [-i wav|mp3|-] [--tone HZ] [--dev HZ] "
        "[--duration SEC]\n"
        "                  [--live] [--loop] [--fm-div N]\n"
        "  rp1tx test-loopback [--pin N] [--rx-pin N] [--duration SEC]\n"
        "                      [--rf-rate HZ]\n"
        "  rp1tx test-latency [--pin N] [--pio-clock HZ]\n"
        "\n"
        "Defaults: pin 4 (header pin 7), pio clock 200 MHz, engine rf,\n"
        "          clk offset 176 Hz (RX-measured at 70 MHz; fm-pio --live\n"
        "          defaults to -86.6 ppm at 50 MHz (-4330 Hz, scaled to\n"
        "          carrier frequency) for a fixed-tuned RTL-SDR),\n"
        "          ssb modulator bp (band-pass), ssb damp 0.98 (legacy;\n"
        "          0.9999 default voice path), phase rate 16000,\n"
        "          RF rate 200 MHz, USB, 1 kHz tone, 2 s,\n"
        "          Gaussian BT 0.59, PDM multiplier 6.\n"
        "          WAV/MP3 voice SSB is the default for -i: 100 Hz-5 kHz,\n"
        "          24 kHz internal rate, 1023-tap Kaiser FIRs, band-pass RF\n"
        "          sigma-delta with ssb damp 0.9999, file-backed packed RF.\n"
        "          --legacy-ssb, or explicit --phase-rate/--rf-rate/--gate/\n"
        "          --gauss/--bt/--ssb-mod lp|bp-polar/--engine polar selects\n"
        "          the legacy WAV path.  --voice forces the voice path;\n"
        "          --save-rf F writes the voice RF file; --no-tx stops before TX.\n"
        "          --loop with fm-pio --live repeats a file until SIGINT.\n"
        "          --live streams -i WAV/MP3 (or - for stdin) in real time:\n"
        "          ssb: 200 Mbit/s RF, 200 MHz PIO clock, cyclic DMA;\n"
        "          am-pio: 8 MS/s PDM AM gate, 32 KiB PDM blocks;\n"
        "          fm-pio: NBFM direct-RF, 3 kHz audio, cyclic DMA; live\n"
        "          default picks the slowest valid integer divider 2..16\n"
        "          with >=2.8x bit-rate headroom over carrier+deviation,\n"
        "          else retains the fractional 191.76 Mbit/s clock.\n"
        "          fm-pio --live --fm-div N: force integer PIO divider\n"
        "          2..16 (200/N Mbit/s, aligned blocks; carriers above 36%%\n"
        "          of bit rate rejected) or 0 for the fractional clock.\n");
}

static int setup_carrier_only(rp1_pio_t *pio, int pin, double pio_clock, double f_c)
{
    if (rp1_open(pio, pin) != 0)
        return -1;
    if (rp1_gpio_init(pio, pin) != 0 ||
        rp1_gpio_func(pio, pin, RP1_GPIO_FUNC_PIO) != 0 ||
        rp1_gpio_pulls(pio, pin, 0, 0) != 0 ||
        rp1_gpio_input_enable(pio, pin, 1) != 0 ||
        rp1_gpio_drive(pio, pin, 2) != 0)
        goto fail;
    if (rp1_claim(pio, 1u << SM_CARRIER) < 0)
        goto fail;
    if (rp1_add_program(pio, PIO_CARRIER_ORIGIN, pio_carrier_prog,
                        PIO_CARRIER_LEN) < 0)
        goto fail;

    uint32_t div = pio_divider_from_freq(pio_clock, f_c);
    uint32_t pinctrl = rp1_pinctrl((unsigned)pin, 0, (unsigned)pin, 1, (unsigned)pin);

    if (rp1_sm_init(pio, SM_CARRIER, PIO_CARRIER_ORIGIN,
                    rp1_clkdiv(div >> 8, div & 0xff),
                    rp1_execctrl(PIO_CARRIER_ORIGIN + 1, PIO_CARRIER_ORIGIN),
                    0, pinctrl) != 0)
        goto fail;
    rp1_set_pindirs(pio, SM_CARRIER, 1u << pin, 1u << pin);
    rp1_set_pins(pio, SM_CARRIER, 0, 1u << pin);
    return 0;
fail:
    rp1_close(pio);
    return -1;
}

static int check_pin(int pin)
{
    if (pin < 0 || pin > 27) {
        fprintf(stderr, "pin must be RP1 GPIO 0..27 (header pin mapping differs)\n");
        return -1;
    }
    return 0;
}

static int setup_tx(rp1_pio_t *pio, int pin, double pio_clock, double f_c)
{
    if (rp1_open(pio, pin) != 0)
        return -1;
    if (rp1_gpio_init(pio, pin) != 0 ||
        rp1_gpio_func(pio, pin, RP1_GPIO_FUNC_PIO) != 0 ||
        rp1_gpio_pulls(pio, pin, 0, 0) != 0 ||
        rp1_gpio_input_enable(pio, pin, 1) != 0 ||
        rp1_gpio_drive(pio, pin, 2) != 0)
        goto fail;

    uint16_t mask = (1u << SM_CARRIER) | (1u << SM_ENV);
    if (rp1_claim(pio, mask) < 0)
        goto fail;
    if (rp1_add_program(pio, PIO_CARRIER_ORIGIN, pio_carrier_prog,
                        PIO_CARRIER_LEN) < 0)
        goto fail;
    if (rp1_add_program(pio, PIO_PDM_ORIGIN, pio_pdm_prog, PIO_PDM_LEN) < 0)
        goto fail;

    uint32_t div = pio_divider_from_freq(pio_clock, f_c);

    /* SM0: carrier, level only. It must never assert pin direction. */
    uint32_t pinctrl0 = rp1_pinctrl((unsigned)pin, 0, (unsigned)pin, 1, (unsigned)pin);
    if (rp1_sm_init(pio, SM_CARRIER, PIO_CARRIER_ORIGIN,
                    rp1_clkdiv(div >> 8, div & 0xff),
                    rp1_execctrl(PIO_CARRIER_ORIGIN + 1, PIO_CARRIER_ORIGIN),
                    0, pinctrl0) != 0)
        goto fail;
    rp1_set_pindirs(pio, SM_CARRIER, 0, 1u << pin);
    rp1_set_pins(pio, SM_CARRIER, 0, 1u << pin);

    /* SM1: envelope direction only, 1 bit per cycle, autopull. */
    uint32_t pinctrl1 = rp1_pinctrl((unsigned)pin, 1, (unsigned)pin, 0, (unsigned)pin);
    if (rp1_sm_init(pio, SM_ENV, PIO_PDM_ORIGIN,
                    rp1_clkdiv(1, 0),
                    rp1_execctrl(PIO_PDM_ORIGIN, PIO_PDM_ORIGIN),
                    rp1_shiftctrl(1, 0, 0, 0, 1),
                    pinctrl1) != 0)
        goto fail;
    rp1_set_pindirs(pio, SM_ENV, 0, 1u << pin);

    if (rp1_config_xfer(pio, SM_ENV, RP1_PIO_DIR_TO_SM, 65536, 4) != 0)
        goto fail;

    return 0;
fail:
    rp1_close(pio);
    return -1;
}

static void stop_tx(rp1_pio_t *pio, int pin)
{
    rp1_set_enabled(pio, (1u << SM_CARRIER) | (1u << SM_ENV), 0);
    rp1_set_pindirs(pio, SM_ENV, 0, 1u << pin);
    rp1_set_pindirs(pio, SM_CARRIER, 0, 1u << pin);
    rp1_set_pins(pio, SM_CARRIER, 0, 1u << pin);
}

typedef struct {
    rp1_pio_t *pio;
    uint32_t *words;
    size_t n_words;
    volatile int done;
    int ret;
} env_job_t;

static void *env_thread(void *arg)
{
    env_job_t *j = arg;
    j->ret = rp1_xfer_data(j->pio, SM_ENV, RP1_PIO_DIR_TO_SM,
                           j->words, (uint32_t)(j->n_words * 4));
    j->done = 1;
    return NULL;
}

static int cmd_vfo(double f_c, int pin, double pio_clock)
{
    rp1_pio_t pio;
    if (check_pin(pin) != 0)
        return 1;
    if (!isfinite(pio_clock) || pio_clock <= 0.0 ||
        !isfinite(f_c) || f_c <= 0.0) {
        fprintf(stderr, "VFO: invalid carrier or PIO clock\n");
        return 1;
    }
    if (!rf_pio_carrier_ok(f_c, pio_clock)) {
        fprintf(stderr, "VFO: carrier %.0f Hz outside PIO divider range "
                "(%.2f-%.0f Hz at %.0f MHz clock, rounded carrier must fit)\n",
                f_c, pio_clock / (2.0 * RF_PIO_DIV_MAX), pio_clock / 2.0,
                pio_clock / 1e6);
        return 1;
    }
    if (setup_carrier_only(&pio, pin, pio_clock, f_c) != 0)
        return 1;

    printf("VFO: %.0f Hz on GPIO%d (divider %.3f), Ctrl-C to stop\n",
           f_c, pin, pio_clock / (2.0 * f_c));
    if (rp1_set_enabled(&pio, 1u << SM_CARRIER, 1) != 0) {
        rp1_set_enabled(&pio, 1u << SM_CARRIER, 0);
        rp1_set_pindirs(&pio, SM_CARRIER, 0, 1u << pin);
        rp1_set_pins(&pio, SM_CARRIER, 0, 1u << pin);
        rp1_close(&pio);
        return 1;
    }

    while (!g_stop)
        usleep(100000);

    rp1_set_enabled(&pio, 1u << SM_CARRIER, 0);
    rp1_set_pindirs(&pio, SM_CARRIER, 0, 1u << pin);
    rp1_set_pins(&pio, SM_CARRIER, 0, 1u << pin);
    rp1_close(&pio);
    printf("stopped\n");
    return 0;
}

static uint32_t rf_divider(double pio_clock, double rf_rate)
{
    uint32_t div = (uint32_t)(pio_clock / rf_rate + 0.5);
    return div < 1 ? 1 : div;
}

static double rf_actual_rate(double pio_clock, double rf_rate)
{
    return pio_clock / (double)rf_divider(pio_clock, rf_rate);
}

static int setup_rf(rp1_pio_t *pio, int pin, double pio_clock, double rf_rate,
                    size_t bytes, size_t dma_bytes, int cyclic)
{
    if (rp1_open(pio, pin) != 0)
        return -1;
    if (rp1_gpio_init(pio, pin) != 0 ||
        rp1_gpio_func(pio, pin, RP1_GPIO_FUNC_PIO) != 0 ||
        rp1_gpio_pulls(pio, pin, 0, 0) != 0 ||
        rp1_gpio_input_enable(pio, pin, 1) != 0 ||
        rp1_gpio_drive(pio, pin, 2) != 0)
        goto fail;

    if (rp1_claim(pio, 1u << SM_CARRIER) < 0)
        goto fail;
    if (rp1_add_program(pio, PIO_RF_ORIGIN, pio_rf_prog, PIO_RF_LEN) < 0)
        goto fail;

    uint32_t pinctrl = rp1_pinctrl((unsigned)pin, 1, (unsigned)pin, 0,
                                   (unsigned)pin);
    /* autopull, 32-bit threshold, shift left, join TX FIFO for depth 16 */
    uint32_t shiftctrl = rp1_shiftctrl(1, 0, 0, 0, 0) | (1u << 30);

    uint32_t div = rf_divider(pio_clock, rf_rate);
    if (rp1_sm_init(pio, SM_CARRIER, PIO_RF_ORIGIN,
                    rp1_clkdiv((uint16_t)div, 0),
                    rp1_execctrl(PIO_RF_ORIGIN, PIO_RF_ORIGIN),
                    shiftctrl, pinctrl) != 0)
        goto fail;
    rp1_set_pindirs(pio, SM_CARRIER, 1u << pin, 1u << pin);
    rp1_set_pins(pio, SM_CARRIER, 0, 1u << pin);

    /* A single buffer avoids the per-chunk DMA boundary pause.  The
     * default path keeps the rate-scaled chunked queue; a caller can ask
     * for one buffer with --dma-kib.  `sendiq` passes its own chunk size
     * explicitly so IQ playback can avoid the gap comb. */
    if (cyclic) {
        /* Cyclic mode needs a ring of at least 3 periods.  dma_bytes is
         * the period size here, four periods in flight. */
        uint32_t period = dma_bytes ? (uint32_t)dma_bytes : (4u << 20);
        if (rp1_config_xfer_cyclic(pio, SM_CARRIER, RP1_PIO_DIR_TO_SM,
                                   period, 8) == 0)
            return 1;
        if (errno != ENOTTY && errno != EINVAL && errno != ENOMEM)
            goto fail;
        fprintf(stderr, "rp1tx: cyclic DMA unavailable; using chunked DMA\n");
    }
    {
        uint32_t buf_size = dma_bytes ? (uint32_t)dma_bytes :
            ((bytes && bytes <= (1u << 20)) ? (1u << 20) : 65536);
        /* A single buffer spanning the whole stream avoids the per-chunk DMA
         * boundary pause, which shows up as a one-cycle carrier phase step
         * (a broadband click) every buf_size bytes.  Use one buffer when the
         * caller asks for at least the whole stream. */
        uint32_t buf_count = dma_bytes ? (dma_bytes >= bytes ? 1u : 4u) :
            ((bytes && bytes <= (1u << 20)) ? 2 : 4);
        if (rp1_config_xfer(pio, SM_CARRIER, RP1_PIO_DIR_TO_SM, buf_size,
                            buf_count) != 0)
            goto fail;
    }

    /* The joined RP1 PIO TX FIFO is 16 words.  The driver's default
     * threshold of 4 lets the DMA insert one idle cycle per 4-word
     * burst, stretching the bitstream by 128/127 (about 7812 ppm).
     * Threshold 8 restores the correct rate in the generic setup; live
     * SSB uses 9 for full FIFO headroom, and 10+ overruns. */
    if (rp1_set_dmactrl(pio, SM_CARRIER, 1, 0x80000100u | 8u) != 0)
        goto fail;
    return 0;

fail:
    rp1_close(pio);
    return -1;
}

static double goertzel_bits(const uint32_t *w, size_t n_bits,
                            double freq, double fs)
{
    double coeff = 2.0 * cos(2.0 * M_PI * freq / fs);
    double s1 = 0.0, s2 = 0.0, wsum = 0.0;
    double denom = (n_bits > 1) ? (double)(n_bits - 1) : 1.0;
    for (size_t n = 0; n < n_bits; n++) {
        int bit = (int)((w[n >> 5] >> (31u - (n & 31u))) & 1u);
        double win = 0.5 - 0.5 * cos(2.0 * M_PI * (double)n / denom);
        double x = (bit ? 1.0 : -1.0) * win;
        double s0 = x + coeff * s1 - s2;
        s2 = s1;
        s1 = s0;
        wsum += win;
    }
    double p = s1 * s1 + s2 * s2 - coeff * s1 * s2;
    return sqrt(p > 0.0 ? p : 0.0) / (wsum > 0.0 ? wsum : 1.0);
}

static void teardown_rf(rp1_pio_t *pio, int pin)
{
    rp1_set_enabled(pio, 1u << SM_CARRIER, 0);
    rp1_set_pindirs(pio, SM_CARRIER, 0, 1u << pin);
    rp1_set_pins(pio, SM_CARRIER, 0, 1u << pin);
    rp1_close(pio);
}

static int cmd_rf_tx(uint32_t *words, size_t n_words, int pin, double rf_rate,
                     double pio_clock, double f_c, int diag, size_t dma_bytes,
                     int cyclic, size_t repeats)
{
    if (repeats == 0)
        repeats = 1;
    rp1_pio_t pio;
    if (check_pin(pin) != 0)
        return 1;
    if (diag) {
        size_t probe_words = n_words < 1000000 ? n_words : 1000000;
        size_t probe_ones = 0;
        for (size_t i = 0; i < probe_words; i++)
            probe_ones += (size_t)__builtin_popcount(words[i]);
        printf("bitstream ones %.2f%% over %zu words, first=%08x %08x\n",
               100.0 * (double)probe_ones / (double)(probe_words * 32),
               probe_words, words[0], n_words > 1 ? words[1] : 0);
    }

    double actual_rate = rf_actual_rate(pio_clock, rf_rate);
    if (!cyclic && dma_bytes == 0 && (double)n_words * 4.0 > 1048576.0) {
        /* Same rate-scaled queue as sendiq: ~0.5 s of RF per buffer,
         * capped at 12 MiB, four buffers in flight.  A caller can request
         * one buffer with --dma-kib if the stream fits; a whole-burst
         * 24 MiB buffer was tested and is not a reliable RTL fix. */
        double chunk = rf_rate / 8.0 * 0.5;
        if (chunk > 12.0 * 1024.0 * 1024.0)
            chunk = 12.0 * 1024.0 * 1024.0;
        if (chunk < 65536.0)
            chunk = 65536.0;
        dma_bytes = (size_t)((uint32_t)(chunk / 4096.0) * 4096u);
        if (dma_bytes > (size_t)n_words * 4u)
            dma_bytes = (size_t)n_words * 4u;
    }
    if (diag) {
        /* Skip the 1 ms raised-cosine envelope ramp; it splatters into the
         * carrier/opposite bins and hides the real modulator performance. */
        size_t start_bit = (size_t)(0.005 * actual_rate);
        start_bit = (start_bit + 31) & ~(size_t)31;
        if (n_words * 32 < start_bit + 1000000)
            start_bit = 0;
        size_t an_bits = n_words * 32 - start_bit;
        if (an_bits > 1000000)
            an_bits = 1000000;
        const uint32_t *an_words = words + start_bit / 32;
        double m0 = goertzel_bits(an_words, an_bits, f_c, actual_rate);
        double mp = goertzel_bits(an_words, an_bits, f_c + 1000.0, actual_rate);
        double mm = goertzel_bits(an_words, an_bits, f_c - 1000.0, actual_rate);
        double m3p = goertzel_bits(an_words, an_bits, f_c + 3000.0, actual_rate);
        double m3m = goertzel_bits(an_words, an_bits, f_c - 3000.0, actual_rate);
        double m5p = goertzel_bits(an_words, an_bits, f_c + 5000.0, actual_rate);
        double m5m = goertzel_bits(an_words, an_bits, f_c - 5000.0, actual_rate);
        double ref = fmax(m0, fmax(mp, mm)) + 1e-12;
        printf("RF spectrum: fc %.1f dB, fc+1k %.1f dB, fc-1k %.1f dB (rel)\n",
               20.0 * log10((m0 + 1e-12) / ref),
               20.0 * log10((mp + 1e-12) / ref),
               20.0 * log10((mm + 1e-12) / ref));
        printf("RF 1k harmonics: +3k %.1f, -3k %.1f, +5k %.1f, -5k %.1f (rel)\n",
               20.0 * log10((m3p + 1e-12) / ref),
               20.0 * log10((m3m + 1e-12) / ref),
               20.0 * log10((m5p + 1e-12) / ref),
               20.0 * log10((m5m + 1e-12) / ref));
        printf("RF absolute: fc %.5f, fc+1k %.5f, fc-1k %.5f\n", m0, mp, mm);
    }

    if (cyclic) {
        size_t total = n_words * 4u;
        uint32_t p = dma_bytes ? (uint32_t)dma_bytes : (4u << 20);
        if ((size_t)p * 8u > total) {
            p = (uint32_t)((total / 8u) & ~4095u);
            if (p < 4096u)
                p = 0;
        }
        if (!p)
            cyclic = 0;
        else
            dma_bytes = p;
    }
    int rf_mode = setup_rf(&pio, pin, pio_clock, rf_rate, n_words * 4,
                           dma_bytes, cyclic);
    if (rf_mode < 0)
        return 1;
    int use_cyclic = (rf_mode == 1);
    if (rp1_set_enabled(&pio, 1u << SM_CARRIER, 1) != 0) {
        teardown_rf(&pio, pin);
        return 1;
    }

    double t0 = now_sec();
    int ret = 0;
    size_t repeats_sent = 0;
    int stopped_early = 0;
    if (use_cyclic) {
        uint32_t period = (uint32_t)dma_bytes;
        /* Feeding the same buffer more than once produces a continuous
         * stream without materialising the whole transmission in RAM. */
        for (size_t r = 0; r < repeats && ret == 0 && !g_stop; r++) {
            ret = rp1_xfer_data_cyclic_stoppable(&pio, SM_CARRIER,
                                                 RP1_PIO_DIR_TO_SM, words,
                                                 (uint32_t)(n_words * 4),
                                                 period, rf_should_stop, NULL);
            if (ret == 0)
                repeats_sent++;
        }
        if (ret != 0 && g_stop) {
            stopped_early = 1;
            ret = 0;
        }
        if (ret == 0 && !g_stop) {
            /* The last write only queues the period; let the ring drain
             * before the state machine is stopped. */
            double drain = 8.0 * (double)period * 8.0 / actual_rate;
            stop_wait(drain + 0.05);
        }
    } else {
        if (repeats != 1) {
            fprintf(stderr, "direct-RF repeats need cyclic DMA\n");
            ret = -1;
        } else {
            ret = rp1_xfer_data(&pio, SM_CARRIER, RP1_PIO_DIR_TO_SM,
                                words, (uint32_t)(n_words * 4));
            if (ret == 0)
                repeats_sent = 1;
            /* The ioctl queues the buffer; it does not wait for the pin.
             * Let the buffered stream play before stopping the SM. */
            double air = (double)n_words * 32.0 / actual_rate;
            double elapsed = now_sec() - t0;
            if (air > elapsed)
                usleep((useconds_t)((air - elapsed + 0.02) * 1e6));
        }
    }
    /* The DMA completion means the last word reached the PIO FIFO, not
     * that the pin has shifted it out.  Let the 8-word FIFO drain before
     * disabling the SM so the last frame/CRC bits are not truncated. */
    usleep(1000);
    double t1 = now_sec();

    teardown_rf(&pio, pin);

    if (ret != 0) {
        fprintf(stderr, "direct-RF DMA transfer failed\n");
        return 1;
    }
    if (stopped_early) {
        printf("direct RF stopped by signal in %.3f s during repeat %zu of %zu "
               "(requested %.1f Mbit/s)\n",
               t1 - t0, repeats_sent + 1, repeats, actual_rate / 1e6);
        return 0;
    }
    printf("direct RF sent %zu bytes in %.3f s (%.1f Mbit/s, requested %.1f Mbit/s)",
           n_words * 4 * repeats_sent, t1 - t0,
           (double)(n_words * 32 * repeats_sent) / (t1 - t0) / 1e6,
           actual_rate / 1e6);
    if (repeats_sent != repeats)
        printf(", stopped after %zu of %zu repeats", repeats_sent, repeats);
    else if (repeats > 1)
        printf(", %zu repeats", repeats_sent);
    printf("\n");
    return 0;
}

/* Play a packed-RF file with a read-only mapping and non-cyclic DMA
 * chunks.  This is the path used for long voice recordings and the
 * `txrf` command: the RF words are never copied into an anonymous
 * buffer, so a recording may exceed RAM while staying below the 32-bit
 * DMA transfer length. */
static int tx_packed_file(const char *path, int pin, double rf_rate,
                          double pio_clock, size_t dma_bytes)
{
    if (!path || rf_rate <= 0.0 || pio_clock <= 0.0) {
        fprintf(stderr, "txrf: invalid path or rate\n");
        return 1;
    }
    if (dma_bytes == 0)
        dma_bytes = 4u * 1024u * 1024u;
    if (dma_bytes < 4096u || (dma_bytes & 3u)) {
        fprintf(stderr, "txrf: invalid DMA size\n");
        return 1;
    }
    if (check_pin(pin) != 0)
        return 1;
    int fd = open(path, O_RDONLY);
    if (fd < 0) {
        perror(path);
        return 1;
    }
    struct stat st;
    if (fstat(fd, &st) != 0) {
        perror(path);
        close(fd);
        return 1;
    }
    if (st.st_size <= 0 || (st.st_size & 3) ||
        (uint64_t)st.st_size > 0xffffffffu) {
        fprintf(stderr, "txrf: %s: size must be 1..4GiB multiple of 4 bytes\n",
                path);
        close(fd);
        return 1;
    }
    size_t bytes = (size_t)st.st_size;
    void *map = mmap(NULL, bytes, PROT_READ, MAP_SHARED | MAP_POPULATE, fd, 0);
    if (map == MAP_FAILED) {
        perror("mmap");
        close(fd);
        return 1;
    }
    (void)madvise(map, bytes, MADV_SEQUENTIAL);
    printf("txrf: %zu RF words (%.2f MB) from %s, DMA %zu KiB x 4, "
           "RF %.3f MHz\n", bytes / 4u, (double)bytes / 1e6, path,
           dma_bytes / 1024u, rf_rate / 1e6);
    int ret = cmd_rf_tx((uint32_t *)map, bytes / 4u, pin, rf_rate, pio_clock,
                        0.0, 0, dma_bytes, 0, 1);
    munmap(map, bytes);
    close(fd);
    return ret;
}

static void txrf_usage(void)
{
    fprintf(stderr,
        "txrf - stream packed 1-bit RF words from a file\n"
        "  rp1tx txrf -i <file> [--rf-rate HZ] [--dma-kib N]\n"
        "              [--pin N] [--pio-clock HZ]\n"
        "  -i  raw little-endian uint32 RF words (not IQ)\n"
        "  --rf-rate HZ   direct-RF bit rate (default 200 MHz)\n"
        "  --dma-kib N    non-cyclic DMA chunk size in KiB (default 4096)\n");
}

static int cmd_txrf(int argc, char **argv)
{
    const char *path = NULL;
    double pio_clock = 200e6;
    double rf_rate = 200e6;
    size_t dma_bytes = 0;
    int pin = 4;
    static const struct option opts[] = {
        { "input",    required_argument, NULL, 'i' },
        { "rf-rate",  required_argument, NULL, 1001 },
        { "pio-clock", required_argument, NULL, 1002 },
        { "dma-kib",  required_argument, NULL, 1003 },
        { "pin",      required_argument, NULL, 'p' },
        { "help",     no_argument,       NULL, 'h' },
        { NULL, 0, NULL, 0 }
    };
    optind = 1;
    int c;
    while ((c = getopt_long(argc, argv, "i:p:h", opts, NULL)) != -1) {
        switch (c) {
        case 'i': path = optarg; break;
        case 'p': pin = atoi(optarg); break;
        case 1001: rf_rate = atof(optarg); break;
        case 1002: pio_clock = atof(optarg); break;
        case 1003: dma_bytes = (size_t)strtoul(optarg, NULL, 0) * 1024u; break;
        case 'h':
        default:
            txrf_usage();
            return c == 'h' ? 0 : 1;
        }
    }
    if (!path) {
        fprintf(stderr, "txrf: need -i <file>\n");
        return 1;
    }
    return tx_packed_file(path, pin, rf_rate, pio_clock, dma_bytes);
}

static int setup_rx(rp1_pio_t *pio, int pin)
{
    if (rp1_gpio_init(pio, pin) != 0 ||
        rp1_gpio_func(pio, pin, RP1_GPIO_FUNC_PIO) != 0 ||
        rp1_gpio_pulls(pio, pin, 0, 0) != 0 ||
        rp1_gpio_input_enable(pio, pin, 1) != 0)
        return -1;
    if (rp1_claim(pio, 1u << SM_ENV) < 0)
        return -1;
    if (rp1_add_program(pio, PIO_RX_ORIGIN, pio_rx_prog, PIO_RX_LEN) < 0)
        return -1;

    uint32_t pinctrl = rp1_pinctrl(0, 0, 0, 0, (unsigned)pin);
    uint32_t shiftctrl = rp1_shiftctrl(0, 0, 1, 0, 0);
    if (rp1_sm_init(pio, SM_ENV, PIO_RX_ORIGIN,
                    rp1_clkdiv(1, 0),
                    rp1_execctrl(PIO_RX_ORIGIN, PIO_RX_ORIGIN),
                    shiftctrl, pinctrl) != 0)
        return -1;
    if (rp1_config_xfer(pio, SM_ENV, RP1_PIO_DIR_FROM_SM, 65536, 4) != 0)
        return -1;
    return 0;
}

typedef struct {
    rp1_pio_t *pio;
    uint32_t *buf;
    size_t nbytes;
    volatile int done;
    int ret;
} loop_rx_t;

static void *loop_rx_thread(void *arg)
{
    loop_rx_t *j = arg;
    j->ret = rp1_xfer_data(j->pio, SM_ENV, RP1_PIO_DIR_FROM_SM,
                           j->buf, (uint32_t)j->nbytes);
    j->done = 1;
    return NULL;
}

static int cmd_test_loopback(double seconds, int tx_pin, int rx_pin,
                             unsigned rf_rate, double pio_clock)
{
    if (check_pin(tx_pin) != 0 || check_pin(rx_pin) != 0)
        return 1;
    size_t nbits = (size_t)(seconds * (double)rf_rate);
    if (nbits < 4096)
        nbits = 4096;
    size_t nw = (nbits + 31u) / 32u;
    size_t nbytes = nw * 4u;
    uint32_t *tx = calloc(nw, 4);
    uint32_t *rx = calloc(nw, 4);
    if (!tx || !rx) {
        free(tx);
        free(rx);
        return 1;
    }

    uint32_t lfsr = 0xACE1u;
    for (size_t i = 0; i < nbits; i++) {
        uint32_t b = lfsr & 1u;
        lfsr = (lfsr >> 1) ^ ((lfsr & 1u) ? 0xB400u : 0u);
        tx[i >> 5] |= b << (31u - (i & 31u));
    }

    rp1_pio_t pio;
    if (setup_rf(&pio, tx_pin, pio_clock, rf_rate, 0, 0, 0) != 0) {
        free(tx);
        free(rx);
        return 1;
    }
    if (setup_rx(&pio, rx_pin) != 0) {
        rp1_close(&pio);
        free(tx);
        free(rx);
        return 1;
    }

    loop_rx_t job = { .pio = &pio, .buf = rx, .nbytes = nbytes };
    pthread_t th;
    if (pthread_create(&th, NULL, loop_rx_thread, &job) != 0) {
        rp1_close(&pio);
        free(tx);
        free(rx);
        return 1;
    }

    unsigned div = rf_divider(pio_clock, rf_rate);
    rp1_set_clkdiv(&pio, SM_CARRIER, (uint16_t)div, 0);
    rp1_set_clkdiv(&pio, SM_ENV, (uint16_t)div, 0);

    rp1_enable_sync(&pio, (1u << SM_CARRIER) | (1u << SM_ENV));
    int ret = rp1_xfer_data(&pio, SM_CARRIER, RP1_PIO_DIR_TO_SM,
                            tx, (uint32_t)nbytes);
    pthread_join(th, NULL);

    rp1_set_enabled(&pio, (1u << SM_CARRIER) | (1u << SM_ENV), 0);
    rp1_set_pindirs(&pio, SM_CARRIER, 0, 1u << tx_pin);
    rp1_set_pins(&pio, SM_CARRIER, 0, 1u << tx_pin);
    rp1_close(&pio);

    if (ret != 0 || job.ret != 0) {
        fprintf(stderr, "loopback transfer failed tx=%d rx=%d\n", ret, job.ret);
        free(tx);
        free(rx);
        return 1;
    }

    size_t first_nz = nw;
    for (size_t i = 0; i < nw; i++) {
        if (rx[i]) { first_nz = i; break; }
    }
    printf("first rx nonzero word %zu:", first_nz);
    for (size_t i = first_nz; i < first_nz + 6 && i < nw; i++)
        printf(" %08x", rx[i]);
    printf("\n");

    size_t best_err = (size_t)-1;
    int best_off = 0;
    size_t win = nbits > 8192 ? 8192 : nbits / 2;
    size_t max_off = nbits > win + 65536 ? 65536 : nbits - win;
    for (size_t off = 0; off < max_off; off++) {
        size_t err = 0;
        for (size_t i = 0; i < win; i++) {
            uint32_t a = (tx[i >> 5] >> (31u - (i & 31u))) & 1u;
            size_t j = i + off;
            uint32_t b = (rx[j >> 5] >> (31u - (j & 31u))) & 1u;
            err += a != b;
        }
        if (err < best_err) {
            best_err = err;
            best_off = (int)off;
        }
    }

    printf("loopback GPIO%d -> GPIO%d: %zu bits (%zu bytes), best offset %d, "
           "errors %zu/%zu (%.3f%%)\n",
           tx_pin, rx_pin, nbits, nbytes, best_off, best_err, win,
           100.0 * (double)best_err / (double)win);

    {
        size_t n = nbits - (size_t)best_off;
        size_t full_err = 0;
        for (size_t i = 0; i < n; i++) {
            uint32_t a = (tx[i >> 5] >> (31u - (i & 31u))) & 1u;
            size_t j = i + (size_t)best_off;
            uint32_t c = (rx[j >> 5] >> (31u - (j & 31u))) & 1u;
            full_err += a != c;
        }
        printf("  full stream: %zu/%zu errors (%.4f%%)\n", full_err, n,
               100.0 * (double)full_err / (double)n);
        size_t e0 = n;
        for (size_t i = 0; i < n; i++) {
            uint32_t a = (tx[i >> 5] >> (31u - (i & 31u))) & 1u;
            size_t j = i + (size_t)best_off;
            uint32_t c = (rx[j >> 5] >> (31u - (j & 31u))) & 1u;
            if (a != c) { e0 = i; break; }
        }
        if (e0 < n) {
            size_t win2 = 100000;
            if (e0 + win2 > n) win2 = n - e0;
            int best_d = 0;
            size_t best_e = (size_t)-1;
            for (int d = -8; d <= 8; d++) {
                size_t err = 0;
                for (size_t i = e0; i < e0 + win2; i++) {
                    long j = (long)i + best_off + d;
                    if (j < 0 || (size_t)j >= nbits) { err++; continue; }
                    uint32_t a = (tx[i >> 5] >> (31u - (i & 31u))) & 1u;
                    uint32_t c = (rx[(size_t)j >> 5] >> (31u - ((size_t)j & 31u))) & 1u;
                    err += a != c;
                }
                if (err < best_e) { best_e = err; best_d = d; }
            }
            printf("  first error at bit %zu; local best shift %+d (%zu err in %zu)\n",
                   e0, best_d, best_e, win2);
        }
        size_t blocks = n / 1000000;
        for (size_t b = 0; b < blocks; b++) {
            size_t err = 0;
            for (size_t i = b * 1000000; i < (b + 1) * 1000000; i++) {
                uint32_t a = (tx[i >> 5] >> (31u - (i & 31u))) & 1u;
                size_t j = i + (size_t)best_off;
                uint32_t c = (rx[j >> 5] >> (31u - (j & 31u))) & 1u;
                err += a != c;
            }
            if (err)
                printf("  1M block %zu: %zu errors\n", b, err);
        }
    }

    {
        size_t blocks = win / 1024;
        size_t shown = 0;
        for (size_t b = 0; b < blocks; b++) {
            size_t err = 0;
            for (size_t i = b * 1024; i < (b + 1) * 1024; i++) {
                uint32_t a = (tx[i >> 5] >> (31u - (i & 31u))) & 1u;
                size_t j = i + (size_t)best_off;
                uint32_t c = (rx[j >> 5] >> (31u - (j & 31u))) & 1u;
                err += a != c;
            }
            printf("  block %zu: %zu/1024 errors\n", b, err);
        }
        printf("  first errors at bits:");
        for (size_t i = 0; i < win && shown < 24; i++) {
            uint32_t a = (tx[i >> 5] >> (31u - (i & 31u))) & 1u;
            size_t j = i + (size_t)best_off;
            uint32_t c = (rx[j >> 5] >> (31u - (j & 31u))) & 1u;
            if (a != c) { printf(" %zu", i); shown++; }
        }
        printf("\n");
    }

    free(tx);
    free(rx);
    return best_err == 0 ? 0 : 2;
}

static uint16_t crc16_ccitt(const uint8_t *data, size_t n)
{
    uint16_t crc = 0xFFFF;
    for (size_t i = 0; i < n; i++) {
        crc ^= (uint16_t)data[i] << 8;
        for (int b = 0; b < 8; b++)
            crc = (crc & 0x8000) ? (uint16_t)((crc << 1) ^ 0x1021)
                                 : (uint16_t)(crc << 1);
    }
    return crc;
}

static int cmd_test_ook(double f_c, int pin, double pio_clock,
                        unsigned rf_rate, unsigned bit_rate,
                        unsigned payload_bits, unsigned frames,
                        int gauss, double bt)
{
    const unsigned preamble = 64, sync_bits = 16, crc_bits = 16, gap = 128;
    const uint16_t sync_word = 0xD391;
    if (check_pin(pin) != 0 || bit_rate == 0 || payload_bits == 0 || frames == 0)
        return 1;
    if (!rf_rate_valid(pio_clock, rf_rate)) {
        fprintf(stderr, "OOK test: invalid RF rate or PIO clock\n");
        return 1;
    }
    unsigned actual_rate = (unsigned)(rf_actual_rate(pio_clock, rf_rate) + 0.5);
    if (!rf_direct_band_ok(f_c, (double)actual_rate,
                           -(double)bit_rate, (double)bit_rate)) {
        fprintf(stderr, "OOK test: occupied band outside direct-RF Nyquist "
                "(0-%.0f MHz)\n", actual_rate / 2e6);
        return 1;
    }
    if (actual_rate % bit_rate != 0) {
        fprintf(stderr, "actual rf_rate %u must be an integer multiple of bit_rate\n",
                actual_rate);
        return 1;
    }

    size_t payload_bytes = ((size_t)payload_bits + 7u) / 8u;
    size_t frame_bits = preamble + sync_bits + (size_t)payload_bits + crc_bits;
    if (frame_bits > SIZE_MAX - gap) {
        fprintf(stderr, "OOK test: frame size overflow\n");
        return 1;
    }
    size_t slot = frame_bits + gap;
    if (frames > SIZE_MAX / slot) {
        fprintf(stderr, "OOK test: total size overflow\n");
        return 1;
    }
    size_t total_bits = slot * (size_t)frames;
    uint8_t *bits = calloc(total_bits, 1);
    uint8_t *payload = calloc(payload_bytes, 1);
    if (!bits || !payload) {
        free(bits);
        free(payload);
        return 1;
    }

    /* PRBS15 payload. */
    uint16_t lfsr = 0x7FFF;
    for (unsigned i = 0; i < payload_bits; i++) {
        uint8_t b = (uint8_t)(lfsr & 1u);
        lfsr = (uint16_t)((lfsr >> 1) ^ ((lfsr & 1u) ? 0xB400u : 0u));
        payload[i >> 3] |= (uint8_t)(b << (7 - (i & 7)));
    }
    uint16_t crc = crc16_ccitt(payload, payload_bytes);

    for (unsigned f = 0; f < frames; f++) {
        size_t o = (size_t)f * slot;
        for (unsigned i = 0; i < preamble; i++)
            bits[o + i] = (i & 1u) ? 0 : 1; /* 1010... */
        for (unsigned i = 0; i < sync_bits; i++)
            bits[o + preamble + i] = (uint8_t)((sync_word >> (15 - i)) & 1u);
        for (unsigned i = 0; i < payload_bits; i++)
            bits[o + preamble + sync_bits + i] =
                (uint8_t)((payload[i >> 3] >> (7 - (i & 7))) & 1u);
        for (unsigned i = 0; i < crc_bits; i++)
            bits[o + preamble + sync_bits + payload_bits + i] =
                (uint8_t)((crc >> (15 - i)) & 1u);
    }

    float *env = calloc(total_bits, sizeof(float));
    if (!env) {
        free(bits);
        free(payload);
        return 1;
    }
    for (size_t i = 0; i < total_bits; i++)
        env[i] = bits[i] ? 1.0f : 0.0f;
    if (gauss)
        dsp_gauss_filter(env, total_bits, bt, (double)bit_rate,
                         (double)bit_rate);

    printf("OOK test: %u bit/s, %u frames, %u payload bits, sync 0x%04x, "
           "CRC16 0x%04x, %zu RF bytes%s\n",
           bit_rate, frames, payload_bits, sync_word, crc,
           (size_t)(total_bits * (actual_rate / bit_rate) / 8),
           gauss ? " (Gaussian)" : "");

    uint32_t *words = NULL;
    size_t nw = 0, nb = 0;
    if (dsp_ook(env, total_bits, bit_rate, f_c, actual_rate, 0.90,
                &words, &nw, &nb) != 0) {
        free(env);
        free(bits);
        free(payload);
        return 1;
    }

    printf("OOK RF ready: %zu bits (%.2f MB)\n", nb,
           (double)nw * 4.0 / 1e6);
    int ret = cmd_rf_tx(words, nw, pin, rf_rate, pio_clock, f_c, 1, 0, 1, 1);
    free(words);
    free(env);
    free(bits);
    free(payload);
    return ret;
}

typedef struct {
    rp1_pio_t *pio;
    uint32_t *buf;
    uint32_t bytes;
    int ret;
} ook_dma_job_t;

static void *ook_dma_thread(void *arg)
{
    ook_dma_job_t *j = arg;
    j->ret = rp1_xfer_data(j->pio, SM_ENV, RP1_PIO_DIR_TO_SM,
                           j->buf, j->bytes);
    return NULL;
}

static const unsigned rpptx2_bpf[3] = {4, 7, 8};

/* Proven rpptx2 wire frame: AA55AA55 "VX" (K<<4|mode) seq payload CRC16. */
static size_t rpptx2_build_wire(unsigned k, unsigned mode, unsigned seq,
                                uint8_t *wire, size_t max)
{
    if (k == 0 || k > 15 || mode >= 3)
        return 0;
    unsigned plen = k * rpptx2_bpf[mode];
    uint8_t payload[128] = {0};
    if (plen > sizeof(payload))
        return 0;

    uint16_t lfsr = 0x7FFF;
    for (unsigned i = 0; i < plen * 8; i++) {
        uint8_t b = (uint8_t)(lfsr & 1u);
        lfsr = (uint16_t)((lfsr >> 1) ^ ((lfsr & 1u) ? 0xB400u : 0u));
        payload[i >> 3] |= (uint8_t)(b << (7 - (i & 7)));
    }

    size_t o = 0;
    wire[o++] = 0xAA; wire[o++] = 0x55;
    wire[o++] = 0xAA; wire[o++] = 0x55;
    wire[o++] = 'V';  wire[o++] = 'X';
    wire[o++] = (uint8_t)((k << 4) | mode);
    wire[o++] = (uint8_t)seq;
    if (o + plen + 2 > max)
        return 0;
    memcpy(&wire[o], payload, plen);
    o += plen;
    uint16_t crc = crc16_ccitt(wire, o);
    wire[o++] = (uint8_t)(crc >> 8);
    wire[o++] = (uint8_t)(crc & 0xFF);
    return o;
}

static size_t rpptx2_pack_bits(const uint8_t *wire, size_t nbytes,
                               uint32_t *words, size_t max_words)
{
    size_t nbits = nbytes * 8;
    size_t nw = (nbits + 31u) / 32u;
    if (nw > max_words)
        return 0;
    memset(words, 0, nw * sizeof(uint32_t));
    for (size_t i = 0; i < nbits; i++) {
        if ((wire[i >> 3] >> (7 - (i & 7))) & 1u)
            words[i >> 5] |= 1u << (31u - (i & 31u));
    }
    return nw;
}

static int cmd_ook_pio(double f_c, int pin, double pio_clock, unsigned baud,
                       unsigned k, unsigned mode_idx, unsigned seq,
                       unsigned thresh, unsigned overhead,
                       int gauss, double bt, double am_depth,
                       unsigned pdm_mult)
{
    if (check_pin(pin) != 0 || baud == 0)
        return 1;
    if (!rf_pio_band_ok(f_c, pio_clock, -(double)baud, (double)baud)) {
        fprintf(stderr, "OOK-PIO: carrier/modulation outside PIO divider "
                "or Nyquist range\n");
        return 1;
    }

    uint8_t wire[160];
    size_t o = rpptx2_build_wire(k, mode_idx, seq, wire, sizeof(wire));
    if (o == 0)
        return 1;

    size_t frame_bits = o * 8;
    size_t nbits;
    size_t nw;
    uint32_t *buf;
    double rate = (double)baud;
    uint16_t crc = (uint16_t)((wire[o - 2] << 8) | wire[o - 1]);

    if (gauss) {
        double grate = 1000000.0;
        if (pdm_mult < 1)
            pdm_mult = 1;
        if (grate < (double)pdm_mult * (double)baud)
            grate = (double)pdm_mult * (double)baud;
        size_t lead = (size_t)(0.01 * grate);
        size_t nsamp = lead +
            (size_t)((double)frame_bits / (double)baud * grate) + 2;
        float *env = calloc(nsamp, sizeof(float));
        uint8_t *gb = calloc(nsamp, 1);
        if (!env || !gb) {
            free(env);
            free(gb);
            return 1;
        }
        for (size_t i = 0; i < nsamp; i++) {
            unsigned bit = 0;
            if (i >= lead) {
                double t = (double)(i - lead) / grate;
                size_t ib = (size_t)(t * (double)baud);
                if (ib < frame_bits)
                    bit = (wire[ib >> 3] >> (7 - (ib & 7))) & 1u;
            }
            env[i] = bit ? 1.0f : (float)(1.0 - am_depth);
        }
        dsp_gauss_filter(env, nsamp, bt, (double)baud, grate);
        double err = 0.0;
        for (size_t i = 0; i < nsamp; i++) {
            double v = (double)env[i] + err;
            int q = v >= 0.5 ? 1 : 0;
            err = v - (double)q;
            gb[i] = (uint8_t)q;
        }
        nbits = nsamp;
        nw = (nbits + 31u) / 32u;
        buf = calloc(1 + nw, sizeof(uint32_t));
        if (!buf) {
            free(env);
            free(gb);
            return 1;
        }
        uint32_t delay = (uint32_t)(pio_clock / grate + 0.5);
        if (delay <= overhead + 1) {
            fprintf(stderr, "PDM rate %.0f Hz too high for PIO clock %.0f "
                    "(delay %u, overhead %u)\n", grate, pio_clock,
                    delay, overhead);
            free(buf);
            free(env);
            free(gb);
            return 1;
        }
        buf[0] = delay - overhead;
        for (size_t i = 0; i < nbits; i++)
            if (gb[i])
                buf[1 + (i >> 5)] |= 1u << (31u - (i & 31u));
        rate = pio_clock /
            ((double)buf[0] + (double)overhead + 2.0 / 32.0);
        printf("PDM %.3f MHz (mult %u), actual %.1f bit/s\n",
               rate / 1e6, pdm_mult, baud * rate / grate);
        free(env);
        free(gb);
    } else {
        nbits = frame_bits;
        nw = (nbits + 31u) / 32u;
        buf = calloc(1 + nw, sizeof(uint32_t));
        if (!buf)
            return 1;
        uint32_t delay = (uint32_t)(pio_clock / (double)baud + 0.5);
        buf[0] = delay > overhead ? delay - overhead : 1;
        rate = pio_clock /
            ((double)buf[0] + (double)overhead + 2.0 / 32.0);
        if (rpptx2_pack_bits(wire, o, buf + 1, nw) != nw) {
            free(buf);
            return 1;
        }
    }

    printf("OOK-PIO %u bit/s%s%s, K=%u mode=%u seq=%u: %zu frame bits, "
           "%zu data words, delay %u cycles, CRC16 0x%04x\n",
           baud, gauss ? " Gaussian" : "",
           am_depth < 0.999 ? " AM" : "", k, mode_idx, seq, frame_bits, nw,
           buf[0], crc);
    if (!gauss)
        printf("OOK-PIO actual %.0f bit/s (delay %u + overhead %u + 2/32"
               " cycles)\n", rate, buf[0], overhead);

    rp1_pio_t pio;
    if (rp1_open(&pio, pin) != 0) {
        free(buf);
        return 1;
    }
    if (rp1_gpio_init(&pio, pin) != 0 ||
        rp1_gpio_func(&pio, pin, RP1_GPIO_FUNC_PIO) != 0 ||
        rp1_gpio_pulls(&pio, pin, 0, 1) != 0 ||
        rp1_gpio_input_enable(&pio, pin, 1) != 0 ||
        rp1_gpio_drive(&pio, pin, 2) != 0) {
        rp1_close(&pio);
        free(buf);
        return 1;
    }
    if (rp1_claim(&pio, (1u << SM_CARRIER) | (1u << SM_ENV)) < 0 ||
        rp1_add_program(&pio, PIO_CARRIER_ORIGIN, pio_carrier_prog,
                        PIO_CARRIER_LEN) < 0 ||
        rp1_add_program(&pio, PIO_OOK_ORIGIN, pio_ook_prog,
                        PIO_OOK_LEN) < 0) {
        rp1_close(&pio);
        free(buf);
        return 1;
    }

    uint32_t cdiv = pio_divider_from_freq(pio_clock, f_c);
    if (rp1_sm_init(&pio, SM_CARRIER, PIO_CARRIER_ORIGIN,
                    rp1_clkdiv(cdiv >> 8, cdiv & 0xFF),
                    rp1_execctrl(PIO_CARRIER_ORIGIN + 1, PIO_CARRIER_ORIGIN),
                    0, rp1_pinctrl((unsigned)pin, 0, (unsigned)pin, 1,
                                   (unsigned)pin)) != 0) {
        rp1_close(&pio);
        free(buf);
        return 1;
    }
    rp1_set_pindirs(&pio, SM_CARRIER, 1u << pin, 1u << pin);
    rp1_set_pins(&pio, SM_CARRIER, 0, 1u << pin);

    /* MSB-first, no autopull, join TX FIFOs for depth 8. */
    uint32_t shift = rp1_shiftctrl(0, 0, 0, 0, 0) | (1u << 30);
    if (rp1_sm_init(&pio, SM_ENV, PIO_OOK_ORIGIN,
                    rp1_clkdiv(1, 0),
                    rp1_execctrl(PIO_OOK_ORIGIN + 7, PIO_OOK_ORIGIN + 2),
                    shift, rp1_pinctrl((unsigned)pin, 1, 0, 0,
                                       (unsigned)pin)) != 0) {
        rp1_close(&pio);
        free(buf);
        return 1;
    }
    rp1_set_pindirs(&pio, SM_ENV, 0, 1u << pin);
    if (rp1_config_xfer(&pio, SM_ENV, RP1_PIO_DIR_TO_SM, 65536, 4) != 0 ||
        rp1_set_dmactrl(&pio, SM_ENV, 1, 0x80000100u | (thresh & 0x1Fu)) != 0) {
        rp1_close(&pio);
        free(buf);
        return 1;
    }

    ook_dma_job_t job = { &pio, buf, (uint32_t)((1 + nw) * 4), 0 };
    pthread_t th;
    if (pthread_create(&th, NULL, ook_dma_thread, &job) != 0) {
        rp1_close(&pio);
        free(buf);
        return 1;
    }
    /* Let the DMA fill the 8-word FIFO before the first pull. */
    usleep(5000);

    double t0 = now_sec();
    rp1_set_enabled(&pio, (1u << SM_CARRIER) | (1u << SM_ENV), 1);
    pthread_join(th, NULL);
    int ret = job.ret;

    /* rp1_xfer_data completes when the DMA has written the buffer, not
     * when the last bit has aired.  Hold the gate open for the whole
     * frame (plus one word) before disabling the OOK SM. */
    double need = ((double)nbits + 32.0) / rate + 0.002;
    double elapsed = now_sec() - t0;
    if (elapsed < need)
        usleep((useconds_t)((need - elapsed) * 1e6));
    else
        usleep(2000);

    rp1_set_enabled(&pio, 1u << SM_ENV, 0);
    rp1_set_pindirs(&pio, SM_ENV, 0, 1u << pin);
    rp1_set_enabled(&pio, 1u << SM_CARRIER, 0);
    rp1_set_pindirs(&pio, SM_CARRIER, 0, 1u << pin);
    rp1_set_pins(&pio, SM_CARRIER, 0, 1u << pin);
    rp1_close(&pio);
    free(buf);

    if (ret != 0) {
        fprintf(stderr, "OOK-PIO DMA transfer failed\n");
        return 1;
    }
    printf("OOK-PIO sent %zu bits (%.1f ms at %.0f bit/s)\n",
           nbits, 1000.0 * (double)nbits / rate, rate);
    return 0;
}

/* Send a pre-built PDM gate buffer through the PIO carrier + OOK SM.
 * The carrier is a clean PIO square wave; the PDM density is the AM
 * envelope.  This avoids the direct-RF sigma-delta's modulation spurs. */
static int pio_gate_send(double f_c, int pin, double pio_clock,
                         uint32_t *buf, size_t nbits, double rate,
                         unsigned thresh)
{
    size_t nw = (nbits + 31u) / 32u;
    rp1_pio_t pio;
    if (rp1_open(&pio, pin) != 0)
        return 1;
    if (rp1_gpio_init(&pio, pin) != 0 ||
        rp1_gpio_func(&pio, pin, RP1_GPIO_FUNC_PIO) != 0 ||
        rp1_gpio_pulls(&pio, pin, 0, 1) != 0 ||
        rp1_gpio_input_enable(&pio, pin, 1) != 0 ||
        rp1_gpio_drive(&pio, pin, 2) != 0) {
        rp1_close(&pio);
        return 1;
    }
    if (rp1_claim(&pio, (1u << SM_CARRIER) | (1u << SM_ENV)) < 0 ||
        rp1_add_program(&pio, PIO_CARRIER_ORIGIN, pio_carrier_prog,
                        PIO_CARRIER_LEN) < 0 ||
        rp1_add_program(&pio, PIO_OOK_ORIGIN, pio_ook_prog,
                        PIO_OOK_LEN) < 0) {
        rp1_close(&pio);
        return 1;
    }

    uint32_t cdiv = pio_divider_from_freq(pio_clock, f_c);
    if (rp1_sm_init(&pio, SM_CARRIER, PIO_CARRIER_ORIGIN,
                    rp1_clkdiv(cdiv >> 8, cdiv & 0xFF),
                    rp1_execctrl(PIO_CARRIER_ORIGIN + 1, PIO_CARRIER_ORIGIN),
                    0, rp1_pinctrl((unsigned)pin, 0, (unsigned)pin, 1,
                                   (unsigned)pin)) != 0) {
        rp1_close(&pio);
        return 1;
    }
    rp1_set_pindirs(&pio, SM_CARRIER, 1u << pin, 1u << pin);
    rp1_set_pins(&pio, SM_CARRIER, 0, 1u << pin);

    /* MSB-first, no autopull, join TX FIFOs for depth 8. */
    uint32_t shift = rp1_shiftctrl(0, 0, 0, 0, 0) | (1u << 30);
    if (rp1_sm_init(&pio, SM_ENV, PIO_OOK_ORIGIN,
                    rp1_clkdiv(1, 0),
                    rp1_execctrl(PIO_OOK_ORIGIN + 7, PIO_OOK_ORIGIN + 2),
                    shift, rp1_pinctrl((unsigned)pin, 1, 0, 0,
                                       (unsigned)pin)) != 0) {
        rp1_close(&pio);
        return 1;
    }
    rp1_set_pindirs(&pio, SM_ENV, 0, 1u << pin);
    if (rp1_config_xfer(&pio, SM_ENV, RP1_PIO_DIR_TO_SM, 65536, 4) != 0 ||
        rp1_set_dmactrl(&pio, SM_ENV, 1, 0x80000100u | (thresh & 0x1Fu)) != 0) {
        rp1_close(&pio);
        return 1;
    }

    ook_dma_job_t job = { &pio, buf, (uint32_t)((1 + nw) * 4), 0 };
    pthread_t th;
    if (pthread_create(&th, NULL, ook_dma_thread, &job) != 0) {
        rp1_close(&pio);
        return 1;
    }
    usleep(5000);

    double actual_fc = pio_clock * 256.0 / (2.0 * (double)cdiv);
    printf("PIO gate carrier %.3f MHz, PDM %.3f MHz, %zu bits (%.1f ms)\n",
           actual_fc / 1e6, rate / 1e6, nbits,
           1000.0 * (double)nbits / rate);

    double t0 = now_sec();
    rp1_set_enabled(&pio, (1u << SM_CARRIER) | (1u << SM_ENV), 1);
    pthread_join(th, NULL);
    int ret = job.ret;

    double need = ((double)nbits + 32.0) / rate + 0.002;
    double elapsed = now_sec() - t0;
    if (elapsed < need)
        usleep((useconds_t)((need - elapsed) * 1e6));
    else
        usleep(2000);

    rp1_set_enabled(&pio, 1u << SM_ENV, 0);
    rp1_set_pindirs(&pio, SM_ENV, 0, 1u << pin);
    rp1_set_enabled(&pio, 1u << SM_CARRIER, 0);
    rp1_set_pindirs(&pio, SM_CARRIER, 0, 1u << pin);
    rp1_set_pins(&pio, SM_CARRIER, 0, 1u << pin);
    rp1_close(&pio);

    if (ret != 0) {
        fprintf(stderr, "PIO gate DMA transfer failed\n");
        return 1;
    }
    return 0;
}

/* AM voice/tone through the PIO carrier + 1 MS/s PDM envelope. */
static int cmd_am_pio_voice(double f_c, int pin, double pio_clock,
                            double f_audio, const char *wav_path,
                            double duration, unsigned phase_rate,
                            double am_depth, int gauss, double bt)
{
    if (check_pin(pin) != 0)
        return 1;
    double side = wav_path ? 0.5 * (double)phase_rate : fabs(f_audio);
    if (!rf_pio_band_ok(f_c, pio_clock, -side, side)) {
        fprintf(stderr, "AM-PIO voice: carrier/modulation outside PIO "
                "divider or Nyquist range\n");
        return 1;
    }

    float *audio = NULL;
    size_t an = 0;
    if (wav_path) {
        if (dsp_wav_audio(wav_path, phase_rate, &audio, &an) != 0)
            return 1;
    } else {
        an = (size_t)(duration * (double)phase_rate);
        audio = calloc(an ? an : 1, sizeof(float));
        if (!audio)
            return 1;
        for (size_t i = 0; i < an; i++)
            audio[i] = (float)(0.8 * sin(2.0 * M_PI * f_audio *
                                         (double)i / (double)phase_rate));
    }
    if (gauss && an && bt > 0.0)
        dsp_gauss_filter(audio, an, bt, 5000.0, (double)phase_rate);

    const double grate = 1000000.0;
    float *env_audio = NULL;
    size_t en = 0;
    if (dsp_resample(audio, an, phase_rate, (unsigned)grate,
                     &env_audio, &en) != 0) {
        free(audio);
        return 1;
    }
    free(audio);

    size_t lead = (size_t)(0.010 * grate);
    size_t nsamp = lead + en + 2;
    size_t nw = (nsamp + 31u) / 32u;
    uint32_t *buf = calloc(1 + nw, sizeof(uint32_t));
    if (!buf) {
        free(env_audio);
        return 1;
    }

    unsigned overhead = 4;
    double delay_d = pio_clock / grate;
    if (delay_d <= (double)overhead + 1.0) {
        fprintf(stderr, "AM-PIO: PDM rate %.0f Hz too high for PIO clock %.0f\n",
                grate, pio_clock);
        free(buf);
        free(env_audio);
        return 1;
    }
    uint32_t delay = (uint32_t)(delay_d + 0.5);
    buf[0] = delay - overhead;
    double rate = pio_clock /
        ((double)buf[0] + (double)overhead + 2.0 / 32.0);

    double err = 0.0;
    for (size_t i = 0; i < nsamp; i++) {
        double s = 0.0;
        if (i >= lead && i < lead + en)
            s = (double)env_audio[i - lead];
        if (s > 1.0) s = 1.0;
        if (s < -1.0) s = -1.0;
        double v = 0.45 * (1.0 + am_depth * s);
        if (v < 0.0) v = 0.0;
        if (v > 0.9) v = 0.9;
        v += err;
        int q = v >= 0.5 ? 1 : 0;
        err = v - (double)q;
        if (q)
            buf[1 + (i >> 5)] |= 1u << (31u - (i & 31u));
    }
    free(env_audio);

    printf("AM-PIO voice: %s, %zu audio samples at %.0f Hz, "
           "%zu PDM bits, depth %.2f\n",
           wav_path ? "WAV" : "tone", an, (double)phase_rate, nsamp, am_depth);
    int ret = pio_gate_send(f_c, pin, pio_clock, buf, nsamp, rate, 4);
    free(buf);
    return ret;
}

static void apply_ook_gate(uint32_t *words, size_t nbits, const uint8_t *wire,
                           size_t gate_bits, double rf_per_gate, size_t lead)
{
    if (rf_per_gate < 1.0)
        rf_per_gate = 1.0;
    for (size_t i = 0; i < nbits; i++) {
        size_t j = gate_bits;
        if (i >= lead)
            j = (size_t)((double)(i - lead) / rf_per_gate);
        if (j >= gate_bits ||
            ((wire[j >> 3] >> (7 - (j & 7))) & 1u) == 0)
            words[i >> 5] &= ~(1u << (31u - (i & 31u)));
    }
}

static int cmd_amfm(int is_fm, double f_c, int pin, double pio_clock,
                    double f_audio, const char *wav_path, double duration,
                    unsigned phase_rate, unsigned rf_rate,
                    int frame, unsigned baud, unsigned k, unsigned mode_idx,
                    unsigned seq, double am_depth, double fm_dev,
                    int gauss, double bt)
{
    if (check_pin(pin) != 0)
        return 1;
    if (!rf_rate_valid(pio_clock, rf_rate)) {
        fprintf(stderr, "%s: invalid RF rate or PIO clock\n",
                is_fm ? "FM-PIO" : "AM-PIO");
        return 1;
    }
    double actual_rate = rf_actual_rate(pio_clock, rf_rate);
    double lo_off = 0.0, hi_off = 0.0;
    if (is_fm) {
        lo_off = -fm_dev;
        hi_off = fm_dev;
    } else if (frame) {
        lo_off = -(double)baud;
        hi_off = (double)baud;
    } else {
        double side = wav_path ? 0.5 * (double)phase_rate : fabs(f_audio);
        lo_off = -side;
        hi_off = side;
    }
    if (!rf_direct_band_ok(f_c, actual_rate, lo_off, hi_off)) {
        fprintf(stderr, "%s: carrier/modulation outside direct-RF Nyquist "
                "(0-%.0f MHz)\n", is_fm ? "FM-PIO" : "AM-PIO",
                actual_rate / 2e6);
        return 1;
    }

    polar_t pol;
    memset(&pol, 0, sizeof(pol));
    unsigned pr = phase_rate;
    if (frame && pr < 48000)
        pr = 48000;
    /* Large FM deviations need drive headroom; NBFM keeps the higher SNR. */
    float fm_amp = (fm_dev > 20000.0) ? 0.5f : 0.9f;

    if (frame) {
        if (baud == 0)
            return 1;
        uint8_t wire[160];
        size_t o = rpptx2_build_wire(k, mode_idx, seq, wire, sizeof(wire));
        if (o == 0)
            return 1;
        size_t nbits = o * 8;
        double lead = 0.010, tail = 0.005;
        size_t n = (size_t)((lead + (double)nbits / (double)baud + tail) * pr);
        pol.n = n;
        pol.amp = calloc(n, sizeof(float));
        pol.freq = calloc(n, sizeof(float));
        if (!pol.amp || !pol.freq) {
            polar_free(&pol);
            return 1;
        }
        for (size_t i = 0; i < n; i++) {
            double t = (double)i / (double)pr;
            unsigned bit = 0;
            if (t >= lead) {
                double bi = (t - lead) * (double)baud;
                size_t ib = (size_t)bi;
                if (ib < nbits)
                    bit = (wire[ib >> 3] >> (7 - (ib & 7))) & 1u;
            }
            if (is_fm) {
                pol.freq[i] = (float)(f_c + (bit ? fm_dev : -fm_dev));
                pol.amp[i] = fm_amp;
            } else {
                pol.amp[i] = (float)(bit ? 0.9 : 0.9 * (1.0 - am_depth));
                pol.freq[i] = (float)f_c;
            }
        }
        if (gauss && baud && bt > 0.0) {
            if (is_fm)
                dsp_gauss_filter(pol.freq, n, bt, (double)baud, (double)pr);
            else
                dsp_gauss_filter(pol.amp, n, bt, (double)baud, (double)pr);
        }
        printf("%s frame: %u bit/s K=%u mode=%u seq=%u, %zu bits, "
               "CRC16 0x%04x%s\n", is_fm ? "FM" : "AM", baud, k, mode_idx,
               seq, nbits, (unsigned)((wire[o - 2] << 8) | wire[o - 1]),
               gauss ? " (Gaussian)" : "");
    } else {
        float *audio = NULL;
        size_t an = 0;
        if (wav_path) {
            if (dsp_wav_audio(wav_path, pr, &audio, &an) != 0)
                return 1;
        } else {
            an = (size_t)(duration * (double)pr);
            audio = calloc(an ? an : 1, sizeof(float));
            if (!audio)
                return 1;
            for (size_t i = 0; i < an; i++)
                audio[i] = (float)(0.8 * sin(2.0 * M_PI * f_audio *
                                             (double)i / (double)pr));
        }
        if (gauss && an && bt > 0.0)
            dsp_gauss_filter(audio, an, bt, 5000.0, (double)pr);
        pol.n = an;
        pol.amp = calloc(an ? an : 1, sizeof(float));
        pol.freq = calloc(an ? an : 1, sizeof(float));
        if (!pol.amp || !pol.freq) {
            free(audio);
            polar_free(&pol);
            return 1;
        }
        for (size_t i = 0; i < an; i++) {
            double s = audio[i];
            if (s > 1.0) s = 1.0;
            if (s < -1.0) s = -1.0;
            if (is_fm) {
                pol.freq[i] = (float)(f_c + fm_dev * s);
                pol.amp[i] = fm_amp;
            } else {
                pol.amp[i] = (float)(0.45 * (1.0 + am_depth * s));
                pol.freq[i] = (float)f_c;
            }
        }
        free(audio);
        printf("%s voice: %.0f Hz tone/WAV, %zu samples at %.0f Hz\n",
               is_fm ? "FM" : "AM", f_audio, an, (double)pr);
    }

    size_t ramp = pr / 1000;
    if (ramp > pol.n / 2)
        ramp = pol.n / 2;
    for (size_t i = 0; i < ramp; i++) {
        float g = (float)i / (float)ramp;
        pol.amp[i] *= g;
        pol.amp[pol.n - 1 - i] *= g;
    }

    double actual = actual_rate;
    uint32_t *words = NULL;
    size_t nw = 0, nb = 0;
    int rfret;
    if (is_fm) {
        /* The undamped NBFM band-pass resonator (r = 1) integrates
         * transients from unshaped FSK steps at the carrier until the
         * free-running component dominates and erases the modulation.
         * A very light damping keeps the noise notch at f_c while letting
         * those transients decay; WBFM already needs the larger damping. */
        double damping = fm_dev > 20000.0 ? 0.9999 :
                         (frame ? 0.99999 : 1.0);
        rfret = dsp_rf1bit_bp(&pol, pr, (unsigned)(actual + 0.5), f_c,
                              damping, &words, &nw, &nb);
    } else
        rfret = dsp_rf1bit(&pol, pr, (unsigned)(actual + 0.5),
                           &words, &nw, &nb);
    if (rfret != 0) {
        polar_free(&pol);
        return 1;
    }
    printf("%s %s direct-RF: carrier %.0f Hz, %zu bits (%.2f MB) at %.3f MHz\n",
           is_fm ? "FM" : "AM", frame ? "data" : "voice", f_c, nb,
           (double)nw * 4.0 / 1e6, actual / 1e6);
    /* A finite frame needs the nominal bit clock: the cyclic ring's DMA
     * threshold stretches it by 128/127 (7812 ppm), shifting both the
     * carrier and the baud.  The non-cyclic path keeps the frame timebase. */
    int ret = cmd_rf_tx(words, nw, pin, rf_rate, pio_clock, f_c, 1, 0,
                        frame ? 0 : 1, 1);
    free(words);
    polar_free(&pol);
    return ret;
}

/* True-SSB wideband Gaussian OOK (Manchester by default).
 *
 * The rpptx2 frame is Manchester-coded, Gaussian filtered, high-passed,
 * Hilbert-transformed, and 1-bit upconverted at f_c.  The result is a
 * single sideband around the carrier; there is no shifted-carrier OOK path.
 * --lead-ms (default 4 ms) places the frame between the 64 KiB DMA
 * boundaries.
 */
static int cmd_ssb_ook(double f_c, int pin, double pio_clock, int usb,
                       unsigned baud, unsigned k,
                       unsigned mode_idx, unsigned seq, double bt,
                       unsigned pdm_mult, double lead_ms, double duration,
                       unsigned rf_rate,
                       double ssb_damp, double ssb_drive,
                       int manchester, double ook_hp_hz, double ook_notch,
                       int ook_notch_set, int use_ef, int cyclic,
                       size_t dma_bytes,
                       const char *save_rf_path, const char *save_env_path)
{
    if (check_pin(pin) != 0 || baud == 0)
        return 1;
    if (!rf_rate_valid(pio_clock, rf_rate)) {
        fprintf(stderr, "SSB wideband OOK: invalid RF rate or PIO clock\n");
        return 1;
    }
    double actual_rate = rf_actual_rate(pio_clock, rf_rate);
    double side = (double)baud * (manchester ? 2.0 : 1.0);
    double lo_off, hi_off;
    rf_ssb_offsets(usb, side, &lo_off, &hi_off);
    if (!rf_direct_band_ok(f_c, actual_rate, lo_off, hi_off)) {
        fprintf(stderr, "SSB wideband OOK: selected sideband outside "
                "direct-RF Nyquist (0-%.0f MHz)\n", actual_rate / 2e6);
        return 1;
    }
    if (pdm_mult < 1)
        pdm_mult = 1;

    uint8_t wire[160];
    size_t o = rpptx2_build_wire(k, mode_idx, seq, wire, sizeof(wire));
    if (o == 0)
        return 1;
    size_t frame_bits = o * 8;

    if (lead_ms < 0.0)
        lead_ms = 0.0;
    /* Build the same unipolar Gaussian PDM gate as the proven OOK path.
     * A 48 kS/s floor keeps the gate filter short at low baud; the PIO
     * path's 1 MS/s floor would make a 1 kbit/s Gaussian kernel enormous. */
    double grate = 48000.0;
    if (grate < (double)pdm_mult * (double)baud)
        grate = (double)pdm_mult * (double)baud;
    size_t lead = (size_t)(lead_ms * 0.001 * grate);
    size_t nsamp = lead +
        (size_t)((double)frame_bits / (double)baud * grate) + 2;
    float *env = calloc(nsamp, sizeof(float));
    uint8_t *gb = calloc(nsamp, 1);
    uint8_t *gate = calloc((nsamp + 7) / 8, 1);
    if (!env || !gb || !gate) {
        free(env);
        free(gb);
        free(gate);
        return 1;
    }
    for (size_t i = 0; i < nsamp; i++) {
        unsigned bit = 0;
        if (i >= lead) {
            double t = (double)(i - lead) / grate;
            size_t ib = (size_t)(t * (double)baud);
            if (ib < frame_bits)
                bit = (wire[ib >> 3] >> (7 - (ib & 7))) & 1u;
        }
        env[i] = bit ? 1.0f : 0.0f;
    }
    dsp_gauss_filter(env, nsamp, bt, (double)baud, grate);

        /* --duration is the total airtime for true SSB.  Build at most one
         * second of framed data per DMA cycle and feed that cycle as many
         * times as needed, so a long run needs bounded memory.  A duration
         * shorter than one frame keeps the original single-frame path. */
        double frame_air = (double)frame_bits / (double)baud;
        double lead_sec = lead_ms * 0.001;
        size_t nframes = 1;
        int stream = duration > lead_sec + frame_air + 0.001;
        if (stream) {
            double target = duration < 1.0 ? duration : 1.0;
            nframes = (size_t)((target - 2.0 * lead_sec) *
                               (double)baud / (double)frame_bits);
            if (nframes < 1)
                nframes = 1;
        }
        size_t chip_bits = frame_bits;
        double chip_rate = (double)baud;
        if (manchester) {
            chip_bits = frame_bits * 2;
            chip_rate = 2.0 * (double)baud;
            double g2 = 48000.0;
            if (g2 < (double)pdm_mult * chip_rate)
                g2 = (double)pdm_mult * chip_rate;
            size_t lead2 = (size_t)(lead_sec * g2);
            size_t total_chips = nframes * chip_bits;
            size_t ns2 = lead2 +
                (size_t)((double)total_chips / chip_rate * g2) + lead2 + 2;
            float *e2 = calloc(ns2, sizeof(float));
            if (!e2) {
                free(env); free(gb); free(gate);
                return 1;
            }
            for (size_t i = 0; i < ns2; i++) {
                e2[i] = 0.0f;
                if (i >= lead2) {
                    double t = (double)(i - lead2) / g2;
                    size_t ci = (size_t)(t * chip_rate);
                    if (ci < total_chips) {
                        size_t bi = (ci >> 1) % frame_bits;
                        unsigned b = (wire[bi >> 3] >> (7 - (bi & 7))) & 1u;
                        unsigned chip = (ci & 1u) ? (b ^ 1u) : b;
                        e2[i] = chip ? 1.0f : -1.0f;
                    }
                }
            }
            dsp_gauss_filter(e2, ns2, bt, chip_rate, g2);
            free(env);
            env = e2;
            nsamp = ns2;
            grate = g2;
        } else if (nframes > 1) {
            double g2 = 48000.0;
            if (g2 < (double)pdm_mult * (double)baud)
                g2 = (double)pdm_mult * (double)baud;
            size_t lead2 = (size_t)(lead_sec * g2);
            size_t total_bits = nframes * frame_bits;
            size_t ns2 = lead2 +
                (size_t)((double)total_bits / (double)baud * g2) + lead2 + 2;
            float *e2 = calloc(ns2, sizeof(float));
            if (!e2) {
                free(env); free(gb); free(gate);
                return 1;
            }
            for (size_t i = 0; i < ns2; i++) {
                e2[i] = 0.0f;
                if (i >= lead2) {
                    double t = (double)(i - lead2) / g2;
                    size_t ib_total = (size_t)(t * (double)baud);
                    if (ib_total < total_bits) {
                        size_t ib = ib_total % frame_bits;
                        unsigned b = (wire[ib >> 3] >> (7 - (ib & 7))) & 1u;
                        e2[i] = b ? 1.0f : 0.0f;
                    }
                }
            }
            dsp_gauss_filter(e2, ns2, bt, (double)baud, g2);
            free(env);
            env = e2;
            nsamp = ns2;
            grate = g2;
        }
        /* The plain NRZ envelope is unipolar; remove the frame's mean so
         * the Hilbert path does not leave a carrier at f_c. */
        if (!manchester) {
            size_t ds = (size_t)(lead_ms * 0.001 * grate);
            size_t de = ds + (size_t)((double)nframes * (double)frame_bits /
                                      (double)baud * grate);
            if (de > nsamp)
                de = nsamp;
            if (de > ds) {
                double m = 0.0;
                for (size_t i = ds; i < de; i++)
                    m += (double)env[i];
                m /= (double)(de - ds);
                for (size_t i = ds; i < de; i++)
                    env[i] = (float)((double)env[i] - m);
            }
        }
        double period_air = (double)nsamp / grate;
        size_t tx_repeats = 1;
        if (stream) {
            tx_repeats = (size_t)(duration / period_air + 0.5);
            if (tx_repeats < 1)
                tx_repeats = 1;
        }
        if (save_env_path) {
            FILE *ef = fopen(save_env_path, "wb");
            if (ef) {
                fwrite(env, sizeof(float), nsamp, ef);
                fclose(ef);
                printf("saved %zu envelope samples to %s\n", nsamp, save_env_path);
            }
        }
        /* Put the error-feedback noise null on the opposite sideband:
         * negative for USB, positive for LSB.  Scale it with the occupied
         * bandwidth (Manchester doubles the chip rate). */
        double notch_hz = ook_notch_set ? ook_notch :
            (usb ? -1.0 : 1.0) * 0.75 * (double)baud *
            (manchester ? 1.0 : 0.5);
        uint32_t *words = NULL;
        size_t nw = 0, nb = 0;
        double actual = rf_actual_rate(pio_clock, rf_rate);
        if (dsp_env_iq_bp(env, nsamp, grate, f_c, usb,
                          (unsigned)(actual + 0.5), ssb_damp, ssb_drive,
                          ook_hp_hz, use_ef, notch_hz, &words, &nw, &nb) != 0) {
            free(env);
            free(gb);
            free(gate);
            return 1;
        }
        char shaper[48];
        if (use_ef)
            snprintf(shaper, sizeof(shaper), "EF notch %+.0f Hz", notch_hz);
        else
            snprintf(shaper, sizeof(shaper), "resonator");
        printf("SSB %s true-SSB%s Gaussian OOK: carrier %.0f Hz, %u bit/s, "
               "K=%u mode=%u seq=%u, %zu frame bits, lead %.1f ms, "
               "BT %.2f, drive %.2f, %s, %zu RF bits (%.2f MB)\n",
               usb ? "USB" : "LSB", manchester ? " Manchester" : "",
               f_c, baud, k, mode_idx, seq,
               frame_bits, lead_ms, bt, ssb_drive, shaper, nb,
               (double)nw * 4.0 / 1e6);
        if (stream)
            printf("true-SSB stream: %zu frames/period, %.3f s period, "
                   "%zu repeats, %.2f s airtime\n",
                   nframes, period_air, tx_repeats,
                   period_air * (double)tx_repeats);
        if (save_rf_path) {
            FILE *rf = fopen(save_rf_path, "wb");
            if (rf) {
                fwrite(words, 4, nw, rf);
                fclose(rf);
                printf("saved %zu RF words to %s\n", nw, save_rf_path);
            }
        }
        /* Replicating the period in RAM lets the cyclic ring run without a
         * per-call drain boundary.  Sixty seconds is 1.5 GB, which matches
         * the proven test-ook path on a 4 GB Pi. */
        uint32_t *tx_words = words;
        size_t tx_nw = nw;
        size_t tx_reps = tx_repeats;
        int expanded = 0;
        if (tx_reps > 1) {
            const size_t cap = (size_t)2500 * 1024 * 1024;
            if (nw > 0 && tx_reps <= cap / 4 / nw) {
                size_t total = nw * tx_reps;
                free(env); env = NULL;
                free(gb); gb = NULL;
                free(gate); gate = NULL;
                uint32_t *big = malloc(total * 4);
                if (big) {
                    for (size_t r = 0; r < tx_reps; r++)
                        memcpy(big + r * nw, words, nw * 4);
                    tx_words = big;
                    tx_nw = total;
                    tx_reps = 1;
                    expanded = 1;
                    printf("true-SSB TX: %zu repeats in one %.1f MB buffer\n",
                           tx_repeats, (double)total * 4.0 / 1e6);
                }
            }
        }
        /* A one-period true-SSB burst (22.9 MB at 1 kbit/s) fits in one
         * 24 MiB DMA buffer.  One buffer removes the per-chunk boundary
         * pause that produced a frame fade; explicit --dma-kib/--cyclic
         * still take precedence. */
        if (!cyclic && dma_bytes == 0) {
            size_t bytes = (size_t)tx_nw * 4u;
            size_t single = (bytes + 4095u) & ~(size_t)4095u;
            if (single <= (size_t)24 * 1024 * 1024)
                dma_bytes = single;
        }
        int ret = cmd_rf_tx(tx_words, tx_nw, pin, rf_rate, pio_clock, f_c, 0,
                           dma_bytes, cyclic, tx_reps);
        if (expanded)
            free(tx_words);
        free(words);
        free(env);
        free(gb);
        free(gate);
        return ret;
    }

static int cmd_ssb(double f_c, int pin, double pio_clock, double f_audio,
                   const char *wav_path, double duration, int usb,
                   unsigned phase_rate, unsigned pdm_rate,
                   const char *engine, const char *ssb_mod, double ssb_damp,
                   double ssb_drive,
                   unsigned rf_rate, size_t dma_bytes, int cyclic,
                   int gate, unsigned baud, unsigned k, unsigned mode_idx,
                   unsigned seq, int gauss, double bt)
{
    polar_t pol;
    memset(&pol, 0, sizeof(pol));
    if (gate && strcmp(engine, "rf") != 0) {
        fprintf(stderr, "SSB gate requires --engine rf\n");
        return 1;
    }
    int use_iq_bp = strcmp(ssb_mod, "bp") == 0;
    int use_bp = use_iq_bp || strcmp(ssb_mod, "bp-polar") == 0;
    if (!use_bp && strcmp(ssb_mod, "lp") != 0) {
        fprintf(stderr, "SSB modulator must be lp, bp, or bp-polar\n");
        return 1;
    }
    if (ssb_damp <= 0.0 || ssb_damp > 1.0) {
        fprintf(stderr, "SSB damping must be in (0,1]\n");
        return 1;
    }
    if (!rf_rate_valid(pio_clock, rf_rate)) {
        fprintf(stderr, "SSB: invalid RF rate or PIO clock\n");
        return 1;
    }
    double actual_rf = rf_actual_rate(pio_clock, rf_rate);
    double side = wav_path ? 0.5 * (double)phase_rate : fabs(f_audio);
    double lo_off, hi_off;
    rf_ssb_offsets(usb, side, &lo_off, &hi_off);
    if (!rf_direct_band_ok(f_c, actual_rf, lo_off, hi_off)) {
        fprintf(stderr, "SSB: selected sideband outside direct-RF Nyquist "
                "(0-%.0f MHz)\n", actual_rf / 2e6);
        return 1;
    }
    char src_desc[64];
    if (wav_path)
        snprintf(src_desc, sizeof(src_desc), "WAV input");
    else
        snprintf(src_desc, sizeof(src_desc), "audio %.0f Hz", f_audio);

    /* WAV voice uses the direct-IQ band-pass path: it avoids the polar
     * phase/amplitude extraction and measures ~23 dB lower two-tone IMD.
     * The gate and Gaussian paths stay on the polar engine. */
    if (wav_path && !gate && !gauss && use_iq_bp &&
        strcmp(engine, "rf") == 0) {
        uint32_t *rf_words = NULL;
        size_t rf_nw = 0, rf_nb = 0;
        double actual_rate = rf_actual_rate(pio_clock, rf_rate);
        if (dsp_wav_iq_bp(wav_path, f_c, usb, phase_rate,
                          (unsigned)(actual_rate + 0.5), ssb_damp, ssb_drive,
                          &rf_words, &rf_nw, &rf_nb) != 0)
            return 1;
        printf("SSB %s direct-RF band-pass IQ: carrier %.0f Hz, WAV input, "
               "%zu bits (%.2f MB) at %.3f MHz\n",
               usb ? "USB" : "LSB", f_c, rf_nb,
               (double)rf_nw * 4.0 / 1e6, actual_rate / 1e6);
        int ret = cmd_rf_tx(rf_words, rf_nw, pin, rf_rate, pio_clock, f_c,
                            0, dma_bytes, cyclic, 1);
        free(rf_words);
        return ret;
    }

    if (wav_path) {
        if (dsp_wav_polar(wav_path, f_c, usb, phase_rate, &pol) != 0)
            return 1;
    } else {
        if (dsp_test_polar(f_c, f_audio, usb, phase_rate, duration, &pol) != 0)
            return 1;
    }
    if (gauss && pol.n && bt > 0.0) {
        float *dev = calloc(pol.n, sizeof(float));
        if (dev) {
            for (size_t i = 0; i < pol.n; i++)
                dev[i] = pol.freq[i] - (float)f_c;
            dsp_gauss_filter(dev, pol.n, bt, 5000.0, (double)phase_rate);
            for (size_t i = 0; i < pol.n; i++)
                pol.freq[i] = (float)f_c + dev[i];
            free(dev);
        }
    }

    if (strcmp(engine, "rf") == 0) {
        uint32_t *rf_words = NULL;
        size_t rf_nw = 0, rf_nb = 0;
        double actual_rate = rf_actual_rate(pio_clock, rf_rate);
        int ret;
        if (use_bp)
            ret = dsp_rf1bit_bp(&pol, phase_rate,
                                (unsigned)(actual_rate + 0.5), f_c, ssb_damp,
                                &rf_words, &rf_nw, &rf_nb);
        else
            ret = dsp_rf1bit(&pol, phase_rate, (unsigned)(actual_rate + 0.5),
                             &rf_words, &rf_nw, &rf_nb);
        if (ret != 0) {
            polar_free(&pol);
            return 1;
        }
        printf("SSB %s direct-RF %s: carrier %.0f Hz, %s, "
               "%zu bits (%.2f MB) at %.3f MHz\n",
               usb ? "USB" : "LSB", use_bp ? "band-pass" : "low-pass",
               f_c, src_desc, rf_nb,
               (double)rf_nw * 4.0 / 1e6, actual_rate / 1e6);
        if (gate) {
            if (baud == 0) {
                free(rf_words);
                polar_free(&pol);
                return 1;
            }
            uint8_t wire[160];
            size_t o = rpptx2_build_wire(k, mode_idx, seq, wire,
                                         sizeof(wire));
            if (o == 0) {
                free(rf_words);
                polar_free(&pol);
                return 1;
            }
            size_t gate_bits = o * 8;
            double rf_per_gate = actual_rate / (double)baud;
            size_t lead = (size_t)(0.001 * actual_rate);
            size_t total_bits = rf_nw * 32;
            size_t need = lead +
                (size_t)((double)gate_bits * rf_per_gate) + 1;
            if (total_bits < need) {
                fprintf(stderr,
                        "SSB gate: waveform too short: %zu RF bits, need %zu "
                        "(%.3f s); increase --duration\n",
                        total_bits, need, (double)need / actual_rate);
                free(rf_words);
                polar_free(&pol);
                return 1;
            }
            apply_ook_gate(rf_words, total_bits, wire, gate_bits,
                           rf_per_gate, lead);
            printf("SSB gate: %u bit/s K=%u mode=%u seq=%u, %zu frame bits, "
                   "lead %.1f ms, CRC16 0x%04x\n",
                   baud, k, mode_idx, seq, gate_bits,
                   1000.0 * (double)lead / actual_rate,
                   (unsigned)((wire[o - 2] << 8) | wire[o - 1]));
        }
        /* The Goertzel diagnostic assumes the 1 kHz test tone; skip it for
         * WAV input, where the audio frequency is not known here. */
        ret = cmd_rf_tx(rf_words, rf_nw, pin, rf_rate, pio_clock, f_c,
                        wav_path ? 0 : 1, dma_bytes, cyclic, 1);
        free(rf_words);
        polar_free(&pol);
        return ret;
    }

    uint32_t *words = NULL;
    size_t n_words = 0, n_bits = 0;
    if (dsp_pdm(&pol, phase_rate, pdm_rate, &words, &n_words, &n_bits) != 0) {
        polar_free(&pol);
        return 1;
    }

    printf("SSB %s: carrier %.0f Hz, %s, %zu phase samples, "
           "%zu PDM bits (%.2f MB), phase %.0f Hz, PDM %.0f Hz\n",
           usb ? "USB" : "LSB", f_c, src_desc, pol.n, n_bits,
           (double)n_words * 4.0 / 1e6, (double)phase_rate, (double)pdm_rate);

    rp1_pio_t pio;
    if (check_pin(pin) != 0) {
        polar_free(&pol);
        free(words);
        return 1;
    }
    if (setup_tx(&pio, pin, pio_clock, f_c) != 0) {
        polar_free(&pol);
        free(words);
        return 1;
    }

    env_job_t job = {
        .pio = &pio, .words = words, .n_words = n_words, .done = 0, .ret = 0
    };
    pthread_t th;
    if (pthread_create(&th, NULL, env_thread, &job) != 0) {
        fprintf(stderr, "pthread_create failed\n");
        stop_tx(&pio, pin);
        rp1_close(&pio);
        polar_free(&pol);
        free(words);
        return 1;
    }

    /* Enable carrier and envelope together. */
    rp1_enable_sync(&pio, (1u << SM_CARRIER) | (1u << SM_ENV));

    double t0 = now_sec();
    double err = 0.0;
    double period = 1.0 / (double)phase_rate;
    size_t late = 0;
    double max_late = 0.0;

    for (size_t k = 0; k < pol.n && !g_stop; k++) {
        double target = t0 + (double)k * period;
        sleep_until(target);

        double d = pio_clock / (2.0 * (double)pol.freq[k]) * 256.0;
        int32_t q = (int32_t)floor(d);
        err += d - (double)q;
        if (err >= 1.0) {
            q++;
            err -= 1.0;
        }
        if (q < 256)
            q = 256;
        if (q > 0xffff * 256 + 255)
            q = 0xffff * 256 + 255;

        rp1_set_clkdiv(&pio, SM_CARRIER, (uint16_t)(q >> 8), (uint8_t)(q & 0xff));

        double late_s = now_sec() - target;
        if (late_s > period) {
            late++;
            if (late_s > max_late)
                max_late = late_s;
        }
    }

    if (!job.done) {
        printf("waiting for envelope DMA to finish...\n");
        while (!job.done && !g_stop)
            usleep(10000);
    }

    stop_tx(&pio, pin);

    /* Give the DMA thread a chance to return if we were interrupted. */
    if (job.done)
        pthread_join(th, NULL);
    else
        pthread_cancel(th);

    rp1_close(&pio);
    polar_free(&pol);
    free(words);

    printf("done: %zu late phase updates (max %.1f us)\n", late, max_late * 1e6);
    return 0;
}

static int cmd_test_latency(int pin, double pio_clock)
{
    rp1_pio_t pio;
    if (check_pin(pin) != 0)
        return 1;
    if (setup_carrier_only(&pio, pin, pio_clock, 7.1e6) != 0)
        return 1;
    rp1_set_enabled(&pio, 1u << SM_CARRIER, 1);

    const int n = 2000;
    double t0 = now_sec();
    for (int i = 0; i < n; i++)
        rp1_set_clkdiv(&pio, SM_CARRIER, (uint16_t)(14 + (i & 1)), 0);
    double t1 = now_sec();
    double avg = (t1 - t0) / (double)n;

    printf("SET_CLKDIV: %d calls in %.3f ms, %.3f us/call, max sustainable %.0f Hz\n",
           n, (t1 - t0) * 1e3, avg * 1e6, 1.0 / avg);
    printf("16 kHz SSB phase updates need 62.5 us/call: %s\n",
           avg < 62.5e-6 ? "OK" : "NOT FEASIBLE");
    printf("Use --engine rf; the polar engine cannot keep up with this firmware RPC.\n");

    rp1_set_enabled(&pio, 1u << SM_CARRIER, 0);
    rp1_set_pindirs(&pio, SM_CARRIER, 0, 1u << pin);
    rp1_set_pins(&pio, SM_CARRIER, 0, 1u << pin);
    rp1_close(&pio);
    return 0;
}

typedef enum {
    IQ_I16 = 0,
    IQ_U8,
    IQ_FLOAT,
    IQ_DOUBLE
} iq_type_t;

static int read_iq_file(const char *path, iq_type_t type, float **out,
                        size_t *n_iq)
{
    FILE *f = strcmp(path, "-") == 0 ? stdin : fopen(path, "rb");
    if (!f) {
        fprintf(stderr, "sendiq: %s: %s\n", path, strerror(errno));
        return -1;
    }
    size_t cap = 1u << 20, len = 0;
    uint8_t *buf = malloc(cap);
    if (!buf) {
        if (f != stdin)
            fclose(f);
        return -1;
    }
    for (;;) {
        if (len == cap) {
            if (cap > (1u << 28)) {
                fprintf(stderr, "sendiq: input too large\n");
                free(buf);
                if (f != stdin)
                    fclose(f);
                return -1;
            }
            cap *= 2;
            uint8_t *nb = realloc(buf, cap);
            if (!nb) {
                free(buf);
                if (f != stdin)
                    fclose(f);
                return -1;
            }
            buf = nb;
        }
        size_t got = fread(buf + len, 1, cap - len, f);
        len += got;
        if (got == 0) {
            if (ferror(f)) {
                fprintf(stderr, "sendiq: read error: %s\n", strerror(errno));
                free(buf);
                if (f != stdin)
                    fclose(f);
                return -1;
            }
            break;
        }
    }
    if (f != stdin)
        fclose(f);

    size_t elem = type == IQ_I16 ? 2 : type == IQ_U8 ? 1 :
                  type == IQ_FLOAT ? 4 : 8;
    size_t frame = 2 * elem;
    if (len == 0 || len % frame != 0) {
        fprintf(stderr, "sendiq: %zu bytes is not a whole number of I/Q "
                "pairs (%zu bytes each)\n", len, frame);
        free(buf);
        return -1;
    }
    size_t n = len / frame;
    float *iq = malloc(n * 2 * sizeof(float));
    if (!iq) {
        free(buf);
        return -1;
    }
    for (size_t i = 0; i < n; i++) {
        const uint8_t *p = buf + i * frame;
        if (type == IQ_I16) {
            int16_t vi, vq;
            memcpy(&vi, p, 2);
            memcpy(&vq, p + 2, 2);
            iq[2 * i] = (float)vi / 32768.0f;
            iq[2 * i + 1] = (float)vq / 32768.0f;
        } else if (type == IQ_U8) {
            iq[2 * i] = ((float)p[0] - 127.5f) / 128.0f;
            iq[2 * i + 1] = ((float)p[1] - 127.5f) / 128.0f;
        } else if (type == IQ_FLOAT) {
            float vi, vq;
            memcpy(&vi, p, 4);
            memcpy(&vq, p + 4, 4);
            iq[2 * i] = vi;
            iq[2 * i + 1] = vq;
        } else {
            double vi, vq;
            memcpy(&vi, p, 8);
            memcpy(&vq, p + 8, 8);
            iq[2 * i] = (float)vi;
            iq[2 * i + 1] = (float)vq;
        }
    }
    free(buf);
    *out = iq;
    *n_iq = n;
    return 0;
}

static void sendiq_usage(void)
{
    fprintf(stderr,
        "sendiq - play interleaved complex baseband I/Q\n"
        "  rp1tx sendiq -i <file|-> -s <hz> -f <hz> "
        "[-t i16|u8|float|double] [-l]\n"
        "  -i  input file, or - for stdin\n"
        "  -s  complex sample rate, 10000-250000 Hz (default 48000)\n"
        "  -f  RF center frequency, below rf-rate/2 (default 75 MHz)\n"
        "  -t  sample type: i16 (default), u8, float, double\n"
        "  -l  loop the file\n"
        "  --dma-kib N  TX DMA chunk size in KiB (default auto)\n"
        "  --rf-rate HZ direct-RF bit rate (default 200 MHz)\n"
        "  --save-rf F  also save the packed 1-bit RF stream\n"
        "  --clk-offset HZ  subtract RX-measured clock offset (default 176)\n");
}

static int cmd_sendiq(int argc, char **argv)
{
    const char *path = NULL;
    const char *save_path = NULL;
    size_t dma_bytes = 0;
    double rf_rate = 200e6;
    double fs_iq = 48000.0;
    double f_c = 75e6;
    double clk_offset = 176.0;
    iq_type_t type = IQ_I16;
    int loop = 0;

    static const struct option opts[] = {
        { "input",      required_argument, NULL, 'i' },
        { "samplerate", required_argument, NULL, 's' },
        { "freq",       required_argument, NULL, 'f' },
        { "type",       required_argument, NULL, 't' },
        { "loop",       no_argument,       NULL, 'l' },
        { "save-rf",    required_argument, NULL, 1001 },
        { "dma-kib",    required_argument, NULL, 1002 },
        { "rf-rate",    required_argument, NULL, 1003 },
        { "clk-offset", required_argument, NULL, 1004 },
        { "help",       no_argument,       NULL, '?' },
        { NULL, 0, NULL, 0 },
    };
    optind = 1;
    int c;
    while ((c = getopt_long(argc, argv, "i:s:f:t:l?", opts, NULL)) != -1) {
        switch (c) {
        case 'i': path = optarg; break;
        case 's': fs_iq = atof(optarg); break;
        case 'f': f_c = atof(optarg); break;
        case 't':
            if (strcmp(optarg, "i16") == 0)
                type = IQ_I16;
            else if (strcmp(optarg, "u8") == 0)
                type = IQ_U8;
            else if (strcmp(optarg, "float") == 0)
                type = IQ_FLOAT;
            else if (strcmp(optarg, "double") == 0)
                type = IQ_DOUBLE;
            else {
                fprintf(stderr, "sendiq: unknown type '%s'\n", optarg);
                return 1;
            }
            break;
        case 'l': loop = 1; break;
        case 1001: save_path = optarg; break;
        case 1002: dma_bytes = (size_t)atoi(optarg) * 1024u; break;
        case 1003: rf_rate = atof(optarg); break;
        case 1004: clk_offset = atof(optarg); break;
        case '?':
        default:
            sendiq_usage();
            return 1;
        }
    }
    if (!path) {
        fprintf(stderr, "sendiq: need -i <file|->\n");
        return 1;
    }
    if (fs_iq < 10000.0 || fs_iq > 250000.0) {
        fprintf(stderr, "sendiq: sample rate %.0f outside 10000-250000 Hz\n",
                fs_iq);
        return 1;
    }
    /* The RP1 200 MHz clock runs high relative to the HackRF reference,
     * so subtract the RX-measured offset before building the RF words. */
    if (!isfinite(clk_offset)) {
        fprintf(stderr, "sendiq: --clk-offset must be finite\n");
        return 1;
    }
    f_c -= clk_offset;
    if (!rf_rate_valid(200e6, rf_rate) ||
        !rf_direct_band_ok(f_c, rf_rate, -0.5 * fs_iq, 0.5 * fs_iq)) {
        fprintf(stderr, "sendiq: RF center %.0f with %.0f Hz IQ bandwidth "
                "outside 0-%.0f MHz (direct-RF Nyquist)\n",
                f_c, fs_iq, rf_rate / 2e6);
        return 1;
    }

    float *iq = NULL;
    size_t n_iq = 0;
    if (read_iq_file(path, type, &iq, &n_iq) != 0)
        return 1;

    double pio_clock = 200e6;
    unsigned rf_int = (unsigned)(rf_actual_rate(pio_clock, rf_rate) + 0.5);
    uint32_t *words = NULL;
    size_t nw = 0, nb = 0;
    /* 0.5 drive leaves headroom for the band-pass loop on fast GFSK. */
    if (dsp_rf1bit_iq_bp(iq, n_iq, fs_iq, f_c, rf_int, 0.5, 0.9999,
                         &words, &nw, &nb) != 0) {
        fprintf(stderr, "sendiq: IQ modulation failed\n");
        free(iq);
        return 1;
    }
    printf("sendiq: %zu IQ samples at %.0f Hz (%.3f s), RF %.0f Hz, "
           "%zu bits (%.2f MB)%s\n", n_iq, fs_iq,
           (double)n_iq / fs_iq, f_c, nb, (double)nw * 4.0 / 1e6,
           loop ? ", loop" : "");
    if (save_path) {
        FILE *rf = fopen(save_path, "wb");
        if (!rf) {
            fprintf(stderr, "sendiq: %s: %s\n", save_path, strerror(errno));
            free(words); free(iq); return 1;
        }
        size_t wr = fwrite(words, 4, nw, rf);
        fclose(rf);
        printf("sendiq: saved %zu RF words to %s\n", wr, save_path);
    }
    size_t tx_dma = dma_bytes;
    if (!tx_dma && (double)nw * 4.0 > 1048576.0) {
        double chunk = (double)rf_rate / 8.0 * 0.5;
        if (chunk > 12.0 * 1024.0 * 1024.0)
            chunk = 12.0 * 1024.0 * 1024.0;
        if (chunk < 65536.0)
            chunk = 65536.0;
        tx_dma = (size_t)((uint32_t)(chunk / 4096.0) * 4096u);
        if (tx_dma > (size_t)nw * 4u)
            tx_dma = (size_t)nw * 4u;
    }
    if (dma_bytes) {
        if (tx_dma > (size_t)nw * 4u)
            tx_dma = (size_t)nw * 4u;
        printf("sendiq: DMA %zu KiB x %u\n", tx_dma / 1024u,
               tx_dma >= (size_t)nw * 4u ? 1u : 4u);
        if (dma_bytes <= 65536u && (double)nw * 4.0 > 1048576.0)
            fprintf(stderr, "sendiq: warning: 64 KiB DMA gaps may appear\n");
    } else if (tx_dma) {
        if (tx_dma > (size_t)nw * 4u)
            tx_dma = (size_t)nw * 4u;
        printf("sendiq: DMA %zu KiB x %u\n", tx_dma / 1024u,
               tx_dma >= (size_t)nw * 4u ? 1u : 4u);
    }

    struct sigaction sa;
    memset(&sa, 0, sizeof(sa));
    sa.sa_handler = on_signal;
    sigaction(SIGINT, &sa, NULL);
    sigaction(SIGTERM, &sa, NULL);

    int ret = 0;
    do {
        ret = cmd_rf_tx(words, nw, 4, rf_rate, pio_clock, f_c, 0, tx_dma, 0, 1);
    } while (loop && !g_stop && ret == 0);

    free(words);
    free(iq);
    return ret;
}

#define VOICE_RATE 24000u

static void voice_usage_hint(void)
{
    fprintf(stderr,
        "voice SSB uses -i <file.wav|file.mp3> with --usb/--lsb and optional\n"
        "--voice-hp HZ (default 100), --voice-lp HZ (default 5000),\n"
        "--save-rf F, --no-tx, --ssb-damp R (default 0.9999),\n"
        "--ssb-drive D, --pin N, --pio-clock HZ, --rf-rate HZ, --dma-kib N,\n"
        "--live (real-time streaming, 24 kHz/200 Mbit/s).\n");
}

static int cmd_ssb_voice(double f_c, int pin, double pio_clock,
                         const char *path, int usb, double highpass,
                         double lowpass, double damping, double drive,
                         unsigned rf_rate, size_t dma_bytes,
                         const char *save_path, int no_tx)
{
    if (!path) {
        fprintf(stderr, "voice: need -i <file.wav|file.mp3>\n");
        return 1;
    }
    if (highpass < 20.0 || lowpass <= highpass ||
        lowpass >= 0.45 * (double)VOICE_RATE) {
        fprintf(stderr, "voice: need 20 <= --voice-hp < --voice-lp < %.0f Hz\n",
                0.45 * (double)VOICE_RATE);
        return 1;
    }
    if (!(damping > 0.0) || damping > 1.0) {
        fprintf(stderr, "voice: --ssb-damp must be in (0,1]\n");
        return 1;
    }
    if (!(drive > 0.0) || drive > 1.0) {
        fprintf(stderr, "voice: --ssb-drive must be in (0,1]\n");
        return 1;
    }
    if (rf_rate == 0 || !rf_rate_valid(pio_clock, (double)rf_rate)) {
        fprintf(stderr, "voice: invalid RF rate or PIO clock\n");
        return 1;
    }
    double actual_rate = rf_actual_rate(pio_clock, (double)rf_rate);
    double lo_off, hi_off;
    rf_ssb_offsets(usb, lowpass, &lo_off, &hi_off);
    if (!rf_direct_band_ok(f_c, actual_rate, lo_off, hi_off)) {
        fprintf(stderr, "voice: selected sideband outside direct-RF Nyquist "
                "(0-%.0f MHz)\n", actual_rate / 2e6);
        return 1;
    }
    if (no_tx && !save_path) {
        fprintf(stderr, "voice: --no-tx requires --save-rf FILE\n");
        return 1;
    }
    if (check_pin(pin) != 0)
        return 1;

    audio_t a;
    if (audio_load(path, VOICE_RATE, &a) != 0) {
        voice_usage_hint();
        return 1;
    }
    if (a.source_rate != a.rate)
        printf("voice: %s input (%u Hz) -> %u Hz internal, %.2f s, "
               "%.1f-%.1f Hz band, %s\n", a.source, a.source_rate, a.rate,
               (double)a.frames / (double)a.rate, highpass, lowpass,
               usb ? "USB" : "LSB");
    else
        printf("voice: %s input -> %u Hz internal, %.2f s, "
               "%.1f-%.1f Hz band, %s\n", a.source, a.rate,
               (double)a.frames / (double)a.rate, highpass, lowpass,
               usb ? "USB" : "LSB");
    fflush(stdout);

    float *iq = NULL;
    size_t n_iq = 0;
    int vret = dsp_voice_iq(a.mono, a.frames, a.rate, highpass, lowpass,
                            usb, drive, 0, &iq, &n_iq);
    audio_free(&a);
    if (vret != 0) {
        fprintf(stderr, "voice: analytic IQ filter failed\n");
        return 1;
    }

    uint64_t total_bits = (uint64_t)((double)n_iq / (double)VOICE_RATE *
                                     actual_rate + 0.5);
    uint64_t expect_words = (total_bits + 31u) / 32u;
    uint64_t expect_bytes = expect_words * 4u;
    if (total_bits == 0 || expect_bytes > 0xffffffffu) {
        fprintf(stderr, "voice: packed RF is %llu bytes; playback is limited "
                "to 4 GiB (about %.1f s at %.0f Mbit/s). Split the input.\n",
                (unsigned long long)expect_bytes,
                4.0 * 1024.0 * 1024.0 * 1024.0 * 8.0 /
                    (actual_rate * 1e6),
                actual_rate / 1e6);
        free(iq);
        return 1;
    }

    char temp_path[4096];
    const char *out_path = save_path;
    int is_temp = 0;
    FILE *out = NULL;
    if (out_path) {
        out = fopen(out_path, "wb");
        if (!out) {
            perror(out_path);
            free(iq);
            return 1;
        }
    } else {
        const char *dir = getenv("TMPDIR");
        if (!dir || !*dir)
            dir = "/tmp";
        if (snprintf(temp_path, sizeof(temp_path), "%s/rp1tx_voice_XXXXXX",
                     dir) >= (int)sizeof(temp_path)) {
            fprintf(stderr, "voice: temporary directory path is too long\n");
            free(iq);
            return 1;
        }
        int fd = mkstemp(temp_path);
        if (fd < 0) {
            perror("mkstemp");
            free(iq);
            return 1;
        }
        out = fdopen(fd, "wb");
        if (!out) {
            perror("fdopen");
            close(fd);
            unlink(temp_path);
            free(iq);
            return 1;
        }
        out_path = temp_path;
        is_temp = 1;
    }

    unsigned actual_rf = (unsigned)(actual_rate + 0.5);
    printf("voice: %zu IQ samples -> %.2f MB packed RF (%.2f s), generating "
           "non-cyclic (band-pass resonator)\n", n_iq,
           (double)expect_bytes / 1e6,
           (double)total_bits / actual_rate);
    fflush(stdout);
    double t0 = now_sec();
    uint64_t nw = 0, nb = 0;
    int sret = dsp_rf1bit_iq_bp_stream(iq, n_iq, (double)VOICE_RATE, f_c,
                                       actual_rf, damping, out, &nw, &nb);
    free(iq);
    int close_ret = fclose(out);
    if (sret != 0 || close_ret != 0) {
        fprintf(stderr, "voice: generating packed RF failed%s\n",
                sret != 0 ? " (write error)" : " (flush error)");
        if (is_temp)
            unlink(temp_path);
        return 1;
    }
    double gen = now_sec() - t0;
    printf("voice: wrote %llu words (%.2f MB, %.3f s airtime) to %s in "
           "%.2f s\n", (unsigned long long)nw,
           (double)nw * 4.0 / 1e6, (double)nb / actual_rate,
           out_path, gen);
    fflush(stdout);

    int ret = 0;
    if (!no_tx) {
        size_t chunk = dma_bytes ? dma_bytes : 4u * 1024u * 1024u;
        ret = tx_packed_file(out_path, pin, rf_rate, pio_clock, chunk);
    }
    if (is_temp)
        unlink(temp_path);
    return ret;
}

static int live_stop_cb(void *ctx)
{
    (void)ctx;
    return g_stop ? 1 : 0;
}

static int ssb_live_setup_rf(rp1_pio_t *pio, int pin)
{
    if (rp1_open(pio, pin) != 0)
        return -1;
    if (rp1_gpio_init(pio, pin) != 0 ||
        rp1_gpio_func(pio, pin, RP1_GPIO_FUNC_PIO) != 0 ||
        rp1_gpio_pulls(pio, pin, 0, 0) != 0 ||
        rp1_gpio_input_enable(pio, pin, 1) != 0 ||
        rp1_gpio_drive(pio, pin, 2) != 0)
        goto fail;
    if (rp1_claim(pio, 1u << SM_CARRIER) < 0)
        goto fail;
    if (rp1_add_program(pio, PIO_RF_ORIGIN, pio_rf_prog, PIO_RF_LEN) < 0)
        goto fail;
    uint32_t pinctrl = rp1_pinctrl((unsigned)pin, 1, (unsigned)pin, 0,
                                   (unsigned)pin);
    uint32_t shiftctrl = rp1_shiftctrl(1, 0, 0, 0, 0) | (1u << 30);
    if (rp1_sm_init(pio, SM_CARRIER, PIO_RF_ORIGIN,
                    rp1_clkdiv(1, 0),
                    rp1_execctrl(PIO_RF_ORIGIN, PIO_RF_ORIGIN),
                    shiftctrl, pinctrl) != 0)
        goto fail;
    rp1_set_pindirs(pio, SM_CARRIER, 1u << pin, 1u << pin);
    rp1_set_pins(pio, SM_CARRIER, 0, 1u << pin);
    if (rp1_config_xfer_cyclic(pio, SM_CARRIER, RP1_PIO_DIR_TO_SM,
                               LIVE_RF_PERIOD_BYTES, LIVE_DMA_PERIODS) != 0 ||
        /* The joined TX FIFO is 16 words and DMA bursts are 8 words.  The
         * low-water threshold 9 requests a burst at <=8 words, filling to
         * 16 exactly; higher values let an 8-word burst overflow (TXOVER),
         * while 8 leaves one word of FIFO unused. */
        rp1_set_dmactrl(pio, SM_CARRIER, 1, 0x80000100u | 9u) != 0)
        goto fail;
    return 0;
fail:
    rp1_close(pio);
    return -1;
}

typedef struct {
    rp1_pio_t pio;
    int pin;
} ssb_live_io_t;

static int live_submit_cb(void *ctx, const void *data, size_t bytes)
{
    ssb_live_io_t *io = ctx;
    return rp1_xfer_data_cyclic_strict(&io->pio, SM_CARRIER,
                                       RP1_PIO_DIR_TO_SM, (void *)data,
                                       (uint32_t)bytes,
                                       LIVE_RF_PERIOD_BYTES,
                                       live_stop_cb, NULL);
}

static void live_finish_cb(void *ctx)
{
    ssb_live_io_t *io = ctx;
    rp1_set_enabled(&io->pio, 1u << SM_CARRIER, 0);
    rp1_set_pindirs(&io->pio, SM_CARRIER, 0, 1u << io->pin);
}

static int cmd_ssb_live(double f_c, int pin, const char *path, int usb,
                        double highpass, double lowpass, double damping,
                        double drive)
{
    if (!path) {
        fprintf(stderr, "voice live: need -i <file.wav|file.mp3|->\n");
        return 1;
    }
    if (highpass < 20.0 || lowpass <= highpass ||
        lowpass >= 0.45 * (double)VOICE_RATE) {
        fprintf(stderr, "voice live: need 20 <= --voice-hp < --voice-lp < %.0f Hz\n",
                0.45 * (double)VOICE_RATE);
        return 1;
    }
    if (!(damping > 0.0) || damping > 1.0) {
        fprintf(stderr, "voice live: --ssb-damp must be in (0,1]\n");
        return 1;
    }
    if (!(drive > 0.0) || drive > 1.0) {
        fprintf(stderr, "voice live: --ssb-drive must be in (0,1]\n");
        return 1;
    }
    double lo_off, hi_off;
    rf_ssb_offsets(usb, lowpass, &lo_off, &hi_off);
    if (!rf_direct_band_ok(f_c, 200000000.0, lo_off, hi_off)) {
        fprintf(stderr, "voice live: selected sideband outside direct-RF "
                "Nyquist (0-100 MHz)\n");
        return 1;
    }
    if (check_pin(pin) != 0)
        return 1;
    ssb_live_io_t io;
    memset(&io, 0, sizeof(io));
    io.pin = pin;
    if (ssb_live_setup_rf(&io.pio, pin) != 0)
        return 1;
    if (rp1_set_enabled(&io.pio, 1u << SM_CARRIER, 1) != 0) {
        teardown_rf(&io.pio, pin);
        return 1;
    }
    printf("voice live: %s input, 24 kHz internal, %.1f-%.1f Hz band, %s, "
           "AGC peak %.2f, damp %.4f, RF 200.000 MHz, streaming 12.5 ms "
           "blocks as 25 ms periods through a %u-period cyclic DMA ring\n",
           path, highpass, lowpass, usb ? "USB" : "LSB", drive, damping,
           LIVE_DMA_PERIODS);
    fflush(stdout);
    live_stream_stats_t st = {0};
    double t0 = now_sec();
    int ret = live_stream_run(path, f_c, usb, highpass, lowpass, damping,
                              drive, 200000000u, live_submit_cb, &io,
                              live_stop_cb, NULL, live_finish_cb, &io, &st);
    double elapsed = now_sec() - t0;
    teardown_rf(&io.pio, pin);
    printf("voice live: iq=%llu s_blocks=%llu rf_blocks=%llu chunks=%llu "
           "bytes=%llu air=%.2f s elapsed=%.2f s start_lat=%.1f ms "
           "tx_span=%.1f ms overrun=%.1f ms empty_waits=%llu "
           "max_empty=%.1f ms%s\n",
           (unsigned long long)st.iq_samples,
           (unsigned long long)st.s_blocks,
           (unsigned long long)st.rf_blocks,
           (unsigned long long)st.rf_chunks,
           (unsigned long long)st.rf_bytes,
           st.rf_air_ms / 1000.0, elapsed, st.start_latency_ms,
           st.tx_submit_span_ms, st.overrun_ms,
           (unsigned long long)st.tx_empty_waits, st.tx_max_empty_ms,
           ret != 0 ? " FAILED" : "");
    fflush(stdout);
    return ret == 0 ? 0 : 1;
}

static int cmd_am_pio_live(double f_c, int pin, double pio_clock,
                           const char *path, double depth, int gauss, double bt)
{
    if (!path) {
        fprintf(stderr, "AM-PIO live: need -i <file.wav|file.mp3|->\n");
        return 1;
    }
    if (pin < 0 || pin > 27) {
        fprintf(stderr, "AM-PIO live: invalid GPIO %d\n", pin);
        return 1;
    }
    if (!rf_pio_band_ok(f_c, pio_clock, -5000.0, 5000.0)) {
        fprintf(stderr, "AM-PIO live: carrier/modulation outside PIO divider "
                "or Nyquist range\n");
        return 1;
    }
    double actual_fc = am_live_carrier_hz(f_c, pio_clock);
    if (gauss)
        printf("AM-PIO live: %s input, 24 kHz internal, 5 kHz low-pass, "
               "depth %.2f, gauss on BT %.2f, carrier %.3f MHz, PDM 8 MS/s\n",
               path, depth, bt, actual_fc / 1e6);
    else
        printf("AM-PIO live: %s input, 24 kHz internal, 5 kHz low-pass, "
               "depth %.2f, gauss off, carrier %.3f MHz, PDM 8 MS/s\n",
               path, depth, actual_fc / 1e6);
    fflush(stdout);
    am_live_stats_t st = {0};
    double t0 = now_sec();
    int ret = am_live_run(path, f_c, pin, pio_clock, depth, gauss, bt,
                          live_stop_cb, NULL, &st);
    double elapsed = now_sec() - t0;
    printf("AM-PIO live: audio=%llu pdm_bits=%llu blocks=%llu bytes=%llu "
           "air=%.2f s elapsed=%.2f s start_lat=%.1f ms %s%s\n",
           (unsigned long long)st.audio_samples,
           (unsigned long long)st.pdm_bits,
           (unsigned long long)st.pdm_blocks,
           (unsigned long long)st.pdm_bytes,
           st.air_ms / 1000.0, elapsed, st.start_latency_ms,
           st.packed_rf ? "packed" : "gate",
           ret != 0 ? " FAILED" : "");
    fflush(stdout);
    return ret == 0 ? 0 : 1;
}

static int cmd_fm_pio_live(double f_c, int pin, double pio_clock,
                           const char *path, double fm_dev, int loop,
                           int fm_div)
{
    if (!path) {
        fprintf(stderr, "FM-PIO live: need -i <file.wav|file.mp3|->\n");
        return 1;
    }
    if (pin < 0 || pin > 27) {
        fprintf(stderr, "FM-PIO live: invalid GPIO %d\n", pin);
        return 1;
    }
    if (fabs(pio_clock - 200000000.0) > 0.5) {
        fprintf(stderr, "FM-PIO live requires --pio-clock 200000000\n");
        return 1;
    }
    if (loop && strcmp(path, "-") == 0) {
        fprintf(stderr, "FM-PIO live: --loop requires a file path, not -\n");
        return 1;
    }
    fm_live_rate_t rate;
    char rate_err[160] = {0};
    if (fm_live_rate_select(f_c, fm_dev, fm_div, &rate,
                            rate_err, sizeof(rate_err)) != 0) {
        fprintf(stderr, "FM live: %s\n", rate_err[0] ? rate_err :
                "invalid frequency/deviation");
        return 1;
    }
    const char *mode_info = fm_div == FM_LIVE_DIV_AUTO ? ", automatic" : "";
    char rfinfo[112];
    if (rate.div_int == 1u) {
        snprintf(rfinfo, sizeof(rfinfo),
                 "%.2f Mbit/s (fractional PIO clock%s)",
                 rate.rf_rate / 1e6, mode_info);
    } else {
        snprintf(rfinfo, sizeof(rfinfo),
                 "%.3f Mbit/s (PIO divider %u%s)",
                 rate.rf_rate / 1e6, rate.div_int, mode_info);
    }
    printf("FM-PIO live: %s input, 24 kHz internal, 3 kHz audio low-pass, "
           "NBFM dev +/-%.0f Hz, carrier %.0f Hz, direct-RF %s, "
           "cyclic DMA%s\n", path, fm_dev, f_c, rfinfo,
           loop ? ", loop" : "");
    fflush(stdout);
    fm_live_stats_t st = {0};
    double t0 = now_sec();
    int ret = fm_live_run(path, f_c, pin, pio_clock, fm_dev, loop,
                          live_stop_cb, NULL, &st, fm_div);
    double elapsed = now_sec() - t0;
    printf("FM-PIO live: audio=%llu rf_blocks=%llu chunks=%llu bytes=%llu "
           "air=%.2f s elapsed=%.2f s start_lat=%.1f ms%s\n",
           (unsigned long long)st.audio_samples,
           (unsigned long long)st.rf_blocks,
           (unsigned long long)st.rf_chunks,
           (unsigned long long)st.rf_bytes,
           st.air_ms / 1000.0, elapsed, st.start_latency_ms,
           ret != 0 ? " FAILED" : "");
    fflush(stdout);
    return ret == 0 ? 0 : 1;
}

int main(int argc, char **argv)
{
    double f_c = 7.1e6;
    double pio_clock = 200e6;
    double f_audio = 1000.0;
    double duration = 2.0;
    int duration_set = 0;
    const char *wav_path = NULL;
    int pin = 4;
    int rx_pin = 14;
    int usb = 1;
    int gate = 0;
    int wideband_ook = 0;
    int frame = 0;
    double am_depth = 0.5;
    double fm_dev = 2500.0;
    int gauss = 0;
    double bt = 0.59;
    double lead_ms = 4.0;
    double ssb_damp = 0.98;
    int ssb_damp_set = 0;
    double ook_notch = 0.0;
    int ook_notch_set = 0;
    int ook_hp_set = 0;
    int ook_ef = -1;
    double ssb_drive = 0.92;
    unsigned phase_rate = 16000;
    unsigned pdm_rate = 20000000;
    unsigned pdm_mult = 6;
    unsigned rf_rate = 200000000;
    size_t ssb_dma_bytes = 0;
    int ssb_cyclic = 1;
    int ssb_cyclic_set = 0;
    int ssb_ook_mc = 1;
    double ook_hp_hz = 300.0;
    const char *save_rf_path = NULL;
    const char *save_env_path = NULL;
    double clk_offset = 176.0;
    int clk_offset_set = 0;
    unsigned bit_rate = 5000000;
    unsigned baud = 3000;
    unsigned k = 8;
    unsigned mode_idx = 2;
    unsigned seq = 0;
    unsigned ook_thresh = 4;
    unsigned ook_overhead = 4;
    unsigned payload_bits = 4096;
    unsigned frames = 10;
    const char *engine = "rf";
    int engine_set = 0;
    const char *ssb_mod = "bp";
    const char *mode = NULL;
    int voice_flag = 0;
    double voice_hp = 100.0;
    double voice_lp = 5000.0;
    int no_tx = 0;
    int legacy_ssb = 0;
    int phase_rate_set = 0;
    int bt_set = 0;
    int rf_rate_set = 0;
    int live_flag = 0;
    int loop_flag = 0;
    int fm_div = FM_LIVE_DIV_AUTO;

    if (argc < 2) {
        usage();
        return 1;
    }
    mode = argv[1];
    if (strcmp(mode, "sendiq") == 0)
        return cmd_sendiq(argc - 1, argv + 1);
    if (strcmp(mode, "txrf") == 0)
        return cmd_txrf(argc - 1, argv + 1);

    static const struct option opts[] = {
        { "freq",        required_argument, NULL, 'f' },
        { "pin",         required_argument, NULL, 'p' },
        { "rx-pin",      required_argument, NULL, 'x' },
        { "pio-clock",   required_argument, NULL, 'c' },
        { "tone",        required_argument, NULL, 't' },
        { "duration",    required_argument, NULL, 'd' },
        { "usb",         no_argument,       NULL, 'u' },
        { "lsb",         no_argument,       NULL, 'l' },
        { "gate",        no_argument,       NULL, 'G' },
        { "wideband-ook", no_argument,      NULL, 'Q' },
        { "lead-ms",     required_argument, NULL, 1000 },
        { "frame",       no_argument,       NULL, 'F' },
        { "am-depth",    required_argument, NULL, 'A' },
        { "dev",         required_argument, NULL, 'V' },
        { "gauss",       no_argument,       NULL, 'U' },
        { "bt",          required_argument, NULL, 'W' },
        { "phase-rate",  required_argument, NULL, 'P' },
        { "pdm-rate",    required_argument, NULL, 'D' },
        { "pdm-mult",    required_argument, NULL, 'q' },
        { "rf-rate",     required_argument, NULL, 'R' },
        { "bit-rate",    required_argument, NULL, 'B' },
        { "baud",        required_argument, NULL, 'b' },
        { "k",           required_argument, NULL, 'K' },
        { "mode",        required_argument, NULL, 'M' },
        { "seq",         required_argument, NULL, 'S' },
        { "ook-thresh",  required_argument, NULL, 'T' },
        { "ook-overhead", required_argument, NULL, 'O' },
        { "payload-bits", required_argument, NULL, 'L' },
        { "frames",      required_argument, NULL, 'N' },
        { "engine",      required_argument, NULL, 'e' },
        { "ssb-mod",     required_argument, NULL, 1002 },
        { "ssb-damp",    required_argument, NULL, 1003 },
        { "ssb-drive",   required_argument, NULL, 1008 },
        { "dma-kib",     required_argument, NULL, 1004 },
        { "cyclic",      no_argument,       NULL, 1005 },
        { "no-cyclic",   no_argument,       NULL, 1006 },
        { "clk-offset",  required_argument, NULL, 1007 },
        { "ssb-ook-iq",  no_argument,       NULL, 1009 },
        { "save-rf",     required_argument, NULL, 1010 },
        { "save-env",    required_argument, NULL, 1011 },
        { "ook-mc",      no_argument,       NULL, 1012 },
        { "ook-hp",      required_argument, NULL, 1013 },
        { "ook-nomc",    no_argument,       NULL, 1015 },
        { "ook-notch",   required_argument, NULL, 1016 },
        { "ook-ef",      required_argument, NULL, 1017 },
        { "voice",       no_argument,       NULL, 1018 },
        { "voice-hp",    required_argument, NULL, 1019 },
        { "voice-lp",    required_argument, NULL, 1020 },
        { "no-tx",       no_argument,       NULL, 1021 },
        { "legacy-ssb",  no_argument,       NULL, 1022 },
        { "live",        no_argument,       NULL, 1023 },
        { "loop",        no_argument,       NULL, 1024 },
        { "fm-div",      required_argument, NULL, 1025 },
        { "help",        no_argument,       NULL, 'h' },
        { NULL, 0, NULL, 0 },
    };

    optind = 2;
    int c;
    while ((c = getopt_long(argc, argv, "f:p:x:c:t:d:i:ulhGFQR:e:B:b:K:M:S:T:O:A:V:UW:L:N:q:", opts, NULL)) != -1) {
        switch (c) {
        case 'f': f_c = atof(optarg); break;
        case 'p': pin = atoi(optarg); break;
        case 'x': rx_pin = atoi(optarg); break;
        case 'c': pio_clock = atof(optarg); break;
        case 't': f_audio = atof(optarg); break;
        case 'd': duration = atof(optarg); duration_set = 1; break;
        case 'i': wav_path = optarg; break;
        case 'u': usb = 1; break;
        case 'l': usb = 0; break;
        case 'G': gate = 1; break;
        case 'Q': wideband_ook = 1; break;
        case 1000: lead_ms = atof(optarg); break;
        case 'F': frame = 1; break;
        case 'A': am_depth = atof(optarg); break;
        case 'V': fm_dev = atof(optarg); break;
        case 'U': gauss = 1; break;
        case 'W': bt = atof(optarg); bt_set = 1; break;
        case 'P': phase_rate = (unsigned)atoi(optarg); phase_rate_set = 1; break;
        case 'D': pdm_rate = (unsigned)atoi(optarg); break;
        case 'q': pdm_mult = (unsigned)atoi(optarg); break;
        case 'R': rf_rate = (unsigned)atoi(optarg); rf_rate_set = 1; break;
        case 'B': bit_rate = (unsigned)atoi(optarg); break;
        case 'b': baud = (unsigned)atoi(optarg); break;
        case 'K': k = (unsigned)atoi(optarg); break;
        case 'M': mode_idx = (unsigned)atoi(optarg); break;
        case 'S': seq = (unsigned)atoi(optarg); break;
        case 'T': ook_thresh = (unsigned)atoi(optarg); break;
        case 'O': ook_overhead = (unsigned)atoi(optarg); break;
        case 'L': payload_bits = (unsigned)atoi(optarg); break;
        case 'N': frames = (unsigned)atoi(optarg); break;
        case 'e': engine = optarg; engine_set = 1; break;
        case 1002: ssb_mod = optarg; break;
        case 1003: ssb_damp = atof(optarg); ssb_damp_set = 1; break;
        case 1004: ssb_dma_bytes = (size_t)strtoul(optarg, NULL, 10) * 1024u; break;
        case 1005: ssb_cyclic = 1; ssb_cyclic_set = 1; break;
        case 1006: ssb_cyclic = 0; ssb_cyclic_set = 1; break;
        case 1007: clk_offset = atof(optarg); clk_offset_set = 1; break;
        case 1008: ssb_drive = atof(optarg); break;
        case 1009: break;  /* old --ssb-ook-iq; true SSB is the default */
        case 1010: save_rf_path = optarg; break;
        case 1011: save_env_path = optarg; break;
        case 1012: ssb_ook_mc = 1; break;
        case 1013: ook_hp_hz = atof(optarg); ook_hp_set = 1; break;
        case 1015: ssb_ook_mc = 0; break;
        case 1016: ook_notch = atof(optarg); ook_notch_set = 1; break;
        case 1017: ook_ef = atoi(optarg); break;
        case 1018: voice_flag = 1; break;
        case 1019: voice_hp = atof(optarg); break;
        case 1020: voice_lp = atof(optarg); break;
        case 1021: no_tx = 1; break;
        case 1022: legacy_ssb = 1; break;
        case 1023: live_flag = 1; break;
        case 1024: loop_flag = 1; break;
        case 1025: {
            char *endp = NULL;
            errno = 0;
            long v = strtol(optarg, &endp, 10);
            if (errno || endp == optarg || *endp != '\0' ||
                v < 0 || v > (long)16 ||
                (v != 0 && v < (long)2)) {
                fprintf(stderr, "--fm-div must be 0 (fractional 191.76 "
                        "Mbit/s), 2..16, or omitted for automatic\n");
                return 1;
            }
            fm_div = (int)v;
            break;
        }
        case 'h': usage(); return 0;
        default: usage(); return 1;
        }
    }

    /* The RP1 clock calibration measured at 50 MHz is -4330 Hz
     * (-86.6 ppm); scale it with carrier frequency so the same relative
     * clock error is removed at 14.1 MHz and other live-FM carriers.
     * Preserve the exact -4330 Hz at 50 MHz.  Explicit --clk-offset still
     * overrides this, and --clk-offset 0 disables it. */
    if (!clk_offset_set && strcmp(mode, "fm-pio") == 0 && live_flag)
        clk_offset = -4330.0 * (f_c / 50000000.0);
    f_c -= clk_offset;

    if (legacy_ssb && strcmp(mode, "ssb") != 0) {
        fprintf(stderr, "--legacy-ssb is only valid with the ssb command\n");
        return 1;
    }
    if (loop_flag &&
        !(strcmp(mode, "fm-pio") == 0 && live_flag)) {
        fprintf(stderr, "--loop is only supported with fm-pio --live\n");
        return 1;
    }

    struct sigaction sa;
    memset(&sa, 0, sizeof(sa));
    sa.sa_handler = on_signal;
    sigaction(SIGINT, &sa, NULL);
    sigaction(SIGTERM, &sa, NULL);

    if (strcmp(mode, "vfo") == 0)
        return cmd_vfo(f_c, pin, pio_clock);
    if (strcmp(mode, "ssb") == 0) {
        int mp3_input = wav_path && audio_path_is_mp3(wav_path);
        if (legacy_ssb && (voice_flag || live_flag)) {
            fprintf(stderr, "SSB --legacy-ssb cannot be combined with "
                    "--voice or --live\n");
            return 1;
        }
        if (legacy_ssb && !wav_path) {
            fprintf(stderr, "SSB --legacy-ssb requires -i <file.wav>\n");
            return 1;
        }
        if (legacy_ssb && mp3_input) {
            fprintf(stderr, "SSB --legacy-ssb accepts WAV input; use the "
                    "default voice path for MP3\n");
            return 1;
        }
        int force_voice = voice_flag || mp3_input || live_flag;
        int auto_voice = wav_path && !legacy_ssb && !force_voice &&
                         !wideband_ook && !gate && !gauss && !bt_set &&
                         !phase_rate_set && !rf_rate_set &&
                         strcmp(engine, "rf") == 0 &&
                         strcmp(ssb_mod, "bp") == 0;
        int voice_mode = force_voice || auto_voice;
        if (live_flag && !voice_mode) {
            fprintf(stderr, "SSB --live requires the default voice path "
                    "(-i WAV/MP3, no legacy selectors)\n");
            return 1;
        }
        if (voice_mode) {
            if (wideband_ook || gate || gauss) {
                fprintf(stderr, "SSB --voice cannot be combined with "
                        "--wideband-ook, --gate, or --gauss\n");
                return 1;
            }
            if (!wav_path) {
                fprintf(stderr, "SSB --voice requires -i <file.wav|file.mp3>\n");
                return 1;
            }
            if (strcmp(engine, "rf") != 0) {
                fprintf(stderr, "SSB --voice requires --engine rf\n");
                return 1;
            }
            if (strcmp(ssb_mod, "bp") != 0) {
                fprintf(stderr, "SSB --voice uses the direct-IQ band-pass "
                        "path (--ssb-mod bp)\n");
                return 1;
            }
            double voice_damp = ssb_damp_set ? ssb_damp : 0.9999;
            if (live_flag) {
                if (phase_rate_set || bt_set || gauss) {
                    fprintf(stderr, "SSB --live does not accept legacy "
                            "modulator selectors\n");
                    return 1;
                }
                if (no_tx || save_rf_path) {
                    fprintf(stderr, "SSB --live cannot be combined with "
                            "--no-tx or --save-rf\n");
                    return 1;
                }
                if (rf_rate != 200000000u ||
                    fabs(pio_clock - 200000000.0) > 0.5) {
                    fprintf(stderr, "SSB --live requires --rf-rate 200000000 "
                            "and --pio-clock 200000000\n");
                    return 1;
                }
                return cmd_ssb_live(f_c, pin, wav_path, usb, voice_hp,
                                    voice_lp, voice_damp, ssb_drive);
            }
            return cmd_ssb_voice(f_c, pin, pio_clock, wav_path, usb,
                                 voice_hp, voice_lp, voice_damp, ssb_drive,
                                 rf_rate, ssb_dma_bytes, save_rf_path,
                                 no_tx);
        }
        if (no_tx) {
            fprintf(stderr, "SSB --no-tx requires the default voice path "
                    "(WAV/MP3 input)\n");
            return 1;
        }
        if (wideband_ook) {
            if (!duration_set)
                duration = 0.020;
            if (gate || wav_path) {
                fprintf(stderr, "SSB --wideband-ook is true-SSB RF only "
                        "and does not take -i/--gate\n");
                return 1;
            }
            if (!engine_set || strcmp(engine, "auto") == 0)
                engine = "rf";
            if (strcmp(engine, "rf") != 0) {
                fprintf(stderr, "SSB --wideband-ook is true-SSB RF only; "
                        "the shifted-carrier %s engine was removed\n", engine);
                return 1;
            }
            int use_ef = (ook_ef >= 0) ? ook_ef : (baud >= 250000);
            double ook_damp = ssb_damp_set ? ssb_damp :
                              (use_ef ? 0.999 : 0.98);
            /* Unipolar NRZ needs a carrier-blocking high-pass that scales
             * with the bit rate; the 300 Hz default is for the voice path. */
            if (!ssb_ook_mc && !ook_hp_set &&
                ook_hp_hz < 0.3 * (double)baud)
                ook_hp_hz = 0.3 * (double)baud;
            return cmd_ssb_ook(f_c, pin, pio_clock, usb, baud, k,
                               mode_idx, seq, bt, pdm_mult, lead_ms,
                               duration, rf_rate, ook_damp,
                               ssb_drive, ssb_ook_mc,
                               ook_hp_hz, ook_notch, ook_notch_set, use_ef,
                               ssb_cyclic_set ? ssb_cyclic : 0,
                               ssb_dma_bytes, save_rf_path, save_env_path);
        }
        if (strcmp(engine, "auto") == 0) {
            fprintf(stderr, "SSB --engine auto is not supported\n");
            return 1;
        }
        return cmd_ssb(f_c, pin, pio_clock, f_audio, wav_path, duration, usb,
                       phase_rate, pdm_rate, engine, ssb_mod, ssb_damp,
                       ssb_drive, rf_rate, ssb_dma_bytes, ssb_cyclic, gate, baud, k,
                       mode_idx, seq,
                       gauss, bt);
    }
    if (strcmp(mode, "test-ook") == 0)
        return cmd_test_ook(f_c, pin, pio_clock, rf_rate, bit_rate,
                            payload_bits, frames, gauss, bt);
    if (strcmp(mode, "am-pio") == 0) {
        if (live_flag) {
            if (frame) {
                fprintf(stderr, "AM-PIO --live does not support --frame\n");
                return 1;
            }
            return cmd_am_pio_live(f_c, pin, pio_clock, wav_path, am_depth,
                                   gauss, bt);
        }
        if (frame && gauss)
            return cmd_ook_pio(f_c, pin, pio_clock, baud, k, mode_idx, seq,
                               ook_thresh, ook_overhead, gauss, bt, am_depth,
                               pdm_mult);
        if (!frame)
            return cmd_am_pio_voice(f_c, pin, pio_clock, f_audio, wav_path,
                                    duration, phase_rate, am_depth, gauss, bt);
        return cmd_amfm(0, f_c, pin, pio_clock, f_audio, wav_path,
                        duration, phase_rate, rf_rate, frame, baud,
                        k, mode_idx, seq, am_depth, fm_dev, gauss, bt);
    }
    if (strcmp(mode, "fm-pio") == 0) {
        if (live_flag) {
            if (frame) {
                fprintf(stderr, "FM-PIO --live does not support --frame\n");
                return 1;
            }
            if (gauss) {
                fprintf(stderr, "FM-PIO --live does not support --gauss\n");
                return 1;
            }
            return cmd_fm_pio_live(f_c, pin, pio_clock, wav_path, fm_dev,
                                   loop_flag, fm_div);
        }
        return cmd_amfm(1, f_c, pin, pio_clock, f_audio, wav_path,
                        duration, phase_rate, rf_rate, frame, baud,
                        k, mode_idx, seq, am_depth, fm_dev, gauss, bt);
    }
    if (strcmp(mode, "ook-pio") == 0)
        return cmd_ook_pio(f_c, pin, pio_clock, baud, k, mode_idx, seq,
                           ook_thresh, ook_overhead, gauss, bt, 1.0,
                           pdm_mult);
    if (strcmp(mode, "test-loopback") == 0)
        return cmd_test_loopback(duration, pin, rx_pin, rf_rate, pio_clock);
    if (strcmp(mode, "test-latency") == 0)
        return cmd_test_latency(pin, pio_clock);

    usage();
    return 1;
}
