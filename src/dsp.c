/* dsp.c - SSB polar decomposition and 1-bit PDM generation */
#include "dsp.h"
#include "wav.h"

#include <math.h>
#include <pthread.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

#define HILBERT_TAPS 127
#define HILBERT_DELAY (HILBERT_TAPS / 2)
#define ENV_HILBERT_TAPS 2047
#define ENV_HILBERT_DELAY (ENV_HILBERT_TAPS / 2)
#define AUDIO_BW 5000.0
#define LOWPASS_TAPS 255

static void hilbert_coeffs_n(double *h, int n, int delay)
{
    for (int k = 0; k < n; k++) {
        int m = k - delay;
        double w = 0.54 - 0.46 * cos(2.0 * M_PI * (double)k / (double)(n - 1));
        if ((m & 1) == 0)
            h[k] = 0.0;
        else
            h[k] = (2.0 / (M_PI * (double)m)) * w;
    }
}

static void hilbert_coeffs(double *h)
{
    hilbert_coeffs_n(h, HILBERT_TAPS, HILBERT_DELAY);
}

/* 127-tap windowed-sinc low-pass, used before decimation. */
static int lowpass_fir(const float *x, size_t n, unsigned fs,
                       double cutoff, float **out)
{
    const int taps = LOWPASS_TAPS;
    const int delay = taps / 2;
    double h[LOWPASS_TAPS];
    double sum = 0.0;
    for (int k = 0; k < taps; k++) {
        int m = k - delay;
        double sinc = (m == 0) ? (2.0 * cutoff / (double)fs)
                               : sin(2.0 * M_PI * cutoff * (double)m / (double)fs) /
                                     (M_PI * (double)m);
        double win = 0.54 - 0.46 * cos(2.0 * M_PI * (double)k / (double)(taps - 1));
        h[k] = sinc * win;
        sum += h[k];
    }
    for (int k = 0; k < taps; k++)
        h[k] /= sum;

    float *y = calloc(n ? n : 1, sizeof(float));
    if (!y)
        return -1;
    /* Output conv[i + delay] instead of conv[i]: remove the FIR group
     * delay so a short WAV still contains the wanted signal. */
    for (size_t i = 0; i < n; i++) {
        double acc = 0.0;
        for (int k = 0; k < taps; k++) {
            long idx = (long)i + delay - k;
            if (idx >= 0 && idx < (long)n)
                acc += h[k] * (double)x[idx];
        }
        y[i] = (float)acc;
    }
    *out = y;
    return 0;
}

static int polar_from_iq(const float *i, const float *q, size_t n, unsigned fs,
                         double f_c, double ref_amp, polar_t *p)
{
    p->n = n;
    p->amp = calloc(n, sizeof(float));
    p->freq = calloc(n, sizeof(float));
    if (!p->amp || !p->freq) {
        fprintf(stderr, "dsp: out of memory\n");
        free(p->amp);
        free(p->freq);
        p->amp = NULL;
        p->freq = NULL;
        p->n = 0;
        return -1;
    }

    double prev_phi = atan2((double)q[0], (double)i[0]);
    double max_amp = 1e-9;
    double steady_amp = 1e-9;
    const size_t guard = LOWPASS_TAPS;
    for (size_t k = 0; k < n; k++) {
        double ii = i[k], qq = q[k];
        double a = sqrt(ii * ii + qq * qq);
        p->amp[k] = (float)a;
        if (a > max_amp)
            max_amp = a;
        if (k >= guard && k + guard < n && a > steady_amp)
            steady_amp = a;
    }
    /* Normalize against the steady-state filtered peak.  A 5 kHz tone sits
     * at the 5 kHz filter edge and is 6 dB down; normalizing to the input
     * peak would leave the low-pass 1-bit loop below its 75 MHz threshold.
     * The gain cap keeps a residual out-of-band tone from being amplified
     * back into the passband (the soft rolloff below attenuates it again). */
    double ref = (steady_amp > 1e-6) ? steady_amp :
                 ((ref_amp > 1e-6) ? ref_amp : max_amp);
    double gain = 0.92 / ref;
    if (gain > 4.0)
        gain = 4.0;

    for (size_t k = 0; k < n; k++) {
        double ii = i[k], qq = q[k];
        double phi = atan2(qq, ii);
        double d = phi - prev_phi;
        while (d > M_PI) {
            phi -= 2.0 * M_PI;
            d -= 2.0 * M_PI;
        }
        while (d < -M_PI) {
            phi += 2.0 * M_PI;
            d += 2.0 * M_PI;
        }
        prev_phi = phi;
        double f = f_c + d * (double)fs / (2.0 * M_PI);
        /* Roll off, rather than clamp, above 5 kHz.  A hard clamp folds
         * rejected out-of-band energy onto the 5 kHz edge; the soft rolloff
         * keeps it out of band and attenuates it.  The 7.5 kHz limit is
         * only a guard against phase aliasing at the 16 kHz phase rate. */
        double over = fabs(f - f_c);
        double g = 1.0;
        if (over > AUDIO_BW)
            g = exp(-(over - AUDIO_BW) / 250.0);
        p->amp[k] = (float)(p->amp[k] * gain * g);
        if (p->amp[k] > 0.92f)
            p->amp[k] = 0.92f;
        if (p->amp[k] < 0.01f)
            p->amp[k] = 0.0f;
        if (f > f_c + 7500.0)
            f = f_c + 7500.0;
        if (f < f_c - 7500.0)
            f = f_c - 7500.0;
        p->freq[k] = (float)f;
    }

    /* Smooth the first/last few ms to avoid clicks. */
    size_t ramp = fs / 1000;
    if (ramp > n / 2)
        ramp = n / 2;
    for (size_t k = 0; k < ramp; k++) {
        float g = (float)k / (float)ramp;
        p->amp[k] *= g;
        p->amp[n - 1 - k] *= g;
    }
    return 0;
}

int dsp_test_polar(double f_c, double f_audio, int usb,
                   unsigned fs, double seconds, polar_t *p)
{
    size_t n = (size_t)(seconds * fs + 0.5);
    if (n < 2)
        n = 2;
    p->n = n;
    p->amp = calloc(n, sizeof(float));
    p->freq = calloc(n, sizeof(float));
    if (!p->amp || !p->freq) {
        fprintf(stderr, "dsp: out of memory\n");
        free(p->amp);
        free(p->freq);
        p->amp = NULL;
        p->freq = NULL;
        p->n = 0;
        return -1;
    }
    double f = f_c + (usb ? f_audio : -f_audio);
    for (size_t k = 0; k < n; k++) {
        p->amp[k] = 0.90f;
        p->freq[k] = (float)f;
    }
    size_t ramp = fs / 1000;
    if (ramp > n / 2)
        ramp = n / 2;
    for (size_t k = 0; k < ramp; k++) {
        float g = (float)k / (float)ramp;
        p->amp[k] *= g;
        p->amp[n - 1 - k] *= g;
    }
    return 0;
}

int dsp_test_tone(double f_audio, unsigned fs, double seconds, float **out, size_t *n)
{
    size_t ns = (size_t)(seconds * fs + 0.5);
    float *x = calloc(ns ? ns : 1, sizeof(float));
    if (!x)
        return -1;
    for (size_t k = 0; k < ns; k++)
        x[k] = (float)(0.9 * cos(2.0 * M_PI * f_audio * (double)k / (double)fs));
    *out = x;
    *n = ns;
    return 0;
}

void dsp_gauss_filter(float *x, size_t n, double bt, double rate, double fs)
{
    if (!x || n == 0 || bt <= 0.0 || rate <= 0.0 || fs <= 0.0)
        return;
    double sigma = sqrt(log(2.0)) / (sqrt(2.0) * M_PI * bt * rate);
    double sig = sigma * fs;
    if (sig < 0.2)
        sig = 0.2;
    int half = (int)(3.0 * sig);
    if (half < 1)
        half = 1;
    size_t kt = (size_t)(2 * half + 1);
    float *ker = calloc(kt, sizeof(float));
    float *tmp = calloc(n, sizeof(float));
    if (!ker || !tmp) {
        free(ker);
        free(tmp);
        return;
    }
    double sum = 0.0;
    for (int j = -half; j <= half; j++) {
        double v = exp(-0.5 * pow((double)j / sig, 2.0));
        ker[j + half] = (float)v;
        sum += v;
    }
    for (size_t j = 0; j < kt; j++)
        ker[j] = (float)(ker[j] / sum);
    for (size_t i = 0; i < n; i++) {
        double acc = 0.0;
        for (int j = -half; j <= half; j++) {
            long k = (long)i + j;
            if (k >= 0 && (size_t)k < n)
                acc += x[k] * ker[j + half];
        }
        tmp[i] = (float)acc;
    }
    memcpy(x, tmp, n * sizeof(float));
    free(ker);
    free(tmp);
}

int dsp_resample(const float *in, size_t n_in, unsigned fs_in,
                 unsigned fs_out, float **out, size_t *n_out)
{
    if (n_in == 0 || fs_in == 0 || fs_out == 0)
        return -1;
    size_t n = (size_t)((double)n_in * (double)fs_out / (double)fs_in + 0.5);
    float *y = calloc(n ? n : 1, sizeof(float));
    if (!y)
        return -1;
    for (size_t k = 0; k < n; k++) {
        double x = (double)k * (double)fs_in / (double)fs_out;
        size_t i = (size_t)x;
        double frac = x - (double)i;
        float a = in[i < n_in ? i : n_in - 1];
        float b = in[(i + 1) < n_in ? (i + 1) : (n_in - 1)];
        y[k] = (float)(a + (b - a) * frac);
    }
    *out = y;
    *n_out = n;
    return 0;
}

int dsp_wav_audio(const char *path, unsigned fs, float **out, size_t *n)
{
    wav_t w;
    if (wav_load(path, &w) != 0)
        return -1;
    float *lp = NULL;
    if (lowpass_fir(w.mono, w.frames, w.rate, AUDIO_BW, &lp) != 0) {
        wav_free(&w);
        return -1;
    }
    int ret = dsp_resample(lp, w.frames, w.rate, fs, out, n);
    free(lp);
    wav_free(&w);
    return ret;
}

static int wav_analytic(const char *path, int usb, unsigned fs,
                        float **i_out, float **q_out, size_t *n_out,
                        double *peak_out)
{
    wav_t w;
    if (wav_load(path, &w) != 0)
        return -1;

    double peak_in = 0.0;
    for (size_t k = 0; k < w.frames; k++) {
        double a = fabs((double)w.mono[k]);
        if (a > peak_in)
            peak_in = a;
    }

    float *lp = NULL;
    if (lowpass_fir(w.mono, w.frames, w.rate, AUDIO_BW, &lp) != 0) {
        wav_free(&w);
        return -1;
    }

    float *x = NULL;
    size_t n = 0;
    if (w.rate == fs) {
        /* The validated narrow-SSB WAVs already match --phase-rate.
         * Skip the identity resample and its whole-buffer copy. */
        x = lp;
        n = w.frames;
    } else if (dsp_resample(lp, w.frames, w.rate, fs, &x, &n) != 0) {
        free(lp);
        wav_free(&w);
        return -1;
    }
    if (x != lp)
        free(lp);
    wav_free(&w);

    double *h = calloc(HILBERT_TAPS, sizeof(double));
    if (!h) {
        free(x);
        return -1;
    }
    hilbert_coeffs(h);

    float *i = calloc(n, sizeof(float));
    float *q = calloc(n, sizeof(float));
    if (!i || !q) {
        free(h);
        free(x);
        free(i);
        free(q);
        return -1;
    }

    for (size_t k = 0; k < n; k++) {
        if (k >= HILBERT_DELAY)
            i[k] = x[k - HILBERT_DELAY];
        double acc = 0.0;
        for (int t = 0; t < HILBERT_TAPS; t++) {
            if (k >= (size_t)t)
                acc += h[t] * (double)x[k - (size_t)t];
        }
        q[k] = (float)acc;
    }

    /* CONJ for LSB. */
    if (!usb) {
        for (size_t k = 0; k < n; k++)
            q[k] = -q[k];
    }

    free(h);
    free(x);
    *i_out = i;
    *q_out = q;
    *n_out = n;
    *peak_out = peak_in;
    return 0;
}

int dsp_wav_polar(const char *path, double f_c, int usb,
                  unsigned fs, polar_t *p)
{
    float *i = NULL;
    float *q = NULL;
    size_t n = 0;
    double peak_in = 0.0;
    if (wav_analytic(path, usb, fs, &i, &q, &n, &peak_in) != 0)
        return -1;

    if (polar_from_iq(i, q, n, fs, f_c, peak_in, p) != 0) {
        free(i);
        free(q);
        return -1;
    }

    /* Match the test-tone path: soft 1 ms ramp at both ends so the
     * transmission does not start/stop with a hard amplitude step. */
    size_t ramp = fs / 1000;
    if (ramp > p->n / 2)
        ramp = p->n / 2;
    for (size_t k = 0; k < ramp; k++) {
        float g = (float)k / (float)ramp;
        p->amp[k] *= g;
        p->amp[p->n - 1 - k] *= g;
    }

    free(i);
    free(q);
    return (p->n == n) ? 0 : -1;
}

int dsp_wav_iq(const char *path, int usb, unsigned fs, float **i_out,
               float **q_out, size_t *n_out, double *peak_out)
{
    return wav_analytic(path, usb, fs, i_out, q_out, n_out, peak_out);
}

int dsp_env_iq_bp(const float *env, size_t n, double fs_env, double f_c,
                  int usb, unsigned rf_rate, double damping, double drive,
                  double hp_hz, int ef, double notch_hz,
                  uint32_t **words, size_t *n_words, size_t *n_bits)
{
    if (!env || n == 0 || fs_env <= 0.0 || rf_rate == 0)
        return -1;
    /* The Hilbert branch delays I by ENV_HILBERT_DELAY samples.  Pad the
     * envelope through that delay so the last data bits (and CRC) survive. */
    size_t m = n + 2 * ENV_HILBERT_DELAY;
    float *pad = calloc(m, sizeof(float));
    if (!pad)
        return -1;
    memcpy(pad + ENV_HILBERT_DELAY, env, n * sizeof(float));

    /* NRZ OOK has most of its energy near DC.  A 300 Hz high-pass keeps the
     * data away from the Hilbert transition and suppresses carrier leakage. */
    float *hp = calloc(m, sizeof(float));
    const float *src = pad;
    if (hp_hz > 0.0 && hp) {
        double a = exp(-2.0 * M_PI * hp_hz / fs_env);
        double yp = 0.0, xp = (double)pad[0];
        for (size_t k = 0; k < m; k++) {
            double x = (double)pad[k];
            double y = a * (yp + x - xp);
            hp[k] = (float)y;
            yp = y;
            xp = x;
        }
        src = hp;
    }
    double mean = 0.0;
    for (size_t k = ENV_HILBERT_DELAY; k < ENV_HILBERT_DELAY + n; k++)
        mean += (double)src[k];
    mean /= (double)n;

    double *h = calloc(ENV_HILBERT_TAPS, sizeof(double));
    float *iq = calloc(2 * m, sizeof(float));
    if (!h || !iq) {
        free(h);
        free(iq);
        free(hp);
        free(pad);
        return -1;
    }
    hilbert_coeffs_n(h, ENV_HILBERT_TAPS, ENV_HILBERT_DELAY);

    double peak = 0.0;
    for (size_t k = 0; k < m; k++) {
        double iv = 0.0;
        if (k >= ENV_HILBERT_DELAY)
            iv = (double)src[k - ENV_HILBERT_DELAY] - mean;
        double qv = 0.0;
        for (int t = 0; t < ENV_HILBERT_TAPS; t++) {
            if (k >= (size_t)t)
                qv += h[t] * ((double)src[k - (size_t)t] - mean);
        }
        if (!usb)
            qv = -qv;
        iq[2 * k] = (float)iv;
        iq[2 * k + 1] = (float)qv;
        double a = hypot(iv, qv);
        if (a > peak)
            peak = a;
    }
    free(h);
    free(hp);
    free(pad);
    if (peak < 1e-9) {
        free(iq);
        return -1;
    }
    if (drive <= 0.0 || drive > 1.0)
        drive = 0.92;
    double gain = drive / peak;
    for (size_t k = 0; k < 2 * m; k++)
        iq[k] = (float)((double)iq[k] * gain);

    int ret;
    if (ef)
        ret = dsp_rf1bit_iq_ef(iq, m, fs_env, f_c, rf_rate, 1.0, damping,
                               notch_hz, words, n_words, n_bits);
    else
        ret = dsp_rf1bit_iq_bp(iq, m, fs_env, f_c, rf_rate, 1.0, damping,
                               words, n_words, n_bits);
    free(iq);
    return ret;
}

int dsp_wav_iq_bp(const char *path, double f_c, int usb, unsigned fs_audio,
                  unsigned rf_rate, double damping, double drive,
                  uint32_t **words, size_t *n_words, size_t *n_bits)
{
    float *i = NULL, *q = NULL;
    size_t n = 0;
    double peak = 0.0;
    if (wav_analytic(path, usb, fs_audio, &i, &q, &n, &peak) != 0)
        return -1;
    if (n == 0) {
        free(i);
        free(q);
        return -1;
    }

    /* Normalize to the steady-state analytic peak so a 5 kHz tone at the
     * filter edge gets the same drive as 1 kHz, then apply the polar path's
     * soft rolloff above 5 kHz so an out-of-band-only WAV is not boosted. */
    const size_t guard = LOWPASS_TAPS;
    double steady = 0.0;
    for (size_t k = guard; k + guard < n; k++) {
        double a = hypot((double)i[k], (double)q[k]);
        if (a > steady)
            steady = a;
    }
    if (steady < 1e-6)
        steady = peak;  /* short WAV: no steady-state window */
    if (drive <= 0.0 || drive > 1.0)
        drive = 0.92;
    double gain = (steady > 1e-6) ? drive / steady : 0.0;
    /* Cap the gain so an out-of-band-only WAV is not normalized back to
     * full scale; the 5 kHz low-pass already rejected it. */
    if (gain > 2.0)
        gain = 2.0;

    float *iq = calloc(2 * n, sizeof(float));
    if (!iq) {
        free(i);
        free(q);
        return -1;
    }
    for (size_t k = 0; k < n; k++) {
        iq[2 * k] = (float)((double)i[k] * gain);
        iq[2 * k + 1] = (float)((double)q[k] * gain);
    }
    free(i);
    free(q);

    /* Match the polar path's 1 ms ramp at both ends. */
    size_t ramp = fs_audio / 1000;
    if (ramp > n / 2)
        ramp = n / 2;
    for (size_t k = 0; k < ramp; k++) {
        float s = (float)k / (float)ramp;
        iq[2 * k] *= s;
        iq[2 * k + 1] *= s;
        iq[2 * (n - 1 - k)] *= s;
        iq[2 * (n - 1 - k) + 1] *= s;
    }

    int ret = dsp_rf1bit_iq_bp(iq, n, fs_audio, f_c, rf_rate, 1.0, damping,
                               words, n_words, n_bits);
    free(iq);
    return ret;
}

int dsp_pdm(const polar_t *p, unsigned fs_audio, unsigned pdm_rate,
            uint32_t **words, size_t *n_words, size_t *n_bits)
{
    double ratio = (double)pdm_rate / (double)fs_audio;
    if (ratio < 1.0 || p->n == 0)
        return -1;

    size_t total_bits = (size_t)(ratio * (double)p->n + 0.5);
    size_t nw = (total_bits + 31u) / 32u;
    uint32_t *w = calloc(nw ? nw : 1, sizeof(uint32_t));
    if (!w)
        return -1;

    double sigma = 0.0;
    int y = 1;
    double frac = 0.0;
    size_t bit = 0;

    for (size_t k = 0; k < p->n && bit < total_bits; k++) {
        frac += ratio;
        size_t count = (size_t)frac;
        frac -= (double)count;

        double in = 2.0 * (double)p->amp[k] - 1.0;
        if (in > 1.0)
            in = 1.0;
        if (in < -1.0)
            in = -1.0;

        for (size_t j = 0; j < count && bit < total_bits; j++) {
            sigma += in - (double)y;
            y = (sigma >= 0.0) ? 1 : -1;
            if (y > 0)
                w[bit >> 5] |= (1u << (bit & 31u));
            bit++;
        }
    }

    *words = w;
    *n_words = nw;
    *n_bits = bit;
    return 0;
}

#define SIN_BITS 14
#define SIN_SIZE (1u << SIN_BITS)
static float sin_tab[SIN_SIZE];
static int sin_ready;

static void sin_init(void)
{
    for (unsigned i = 0; i < SIN_SIZE; i++)
        sin_tab[i] = (float)sin(2.0 * M_PI * (double)i / (double)SIN_SIZE);
    sin_ready = 1;
}

int dsp_rf1bit(const polar_t *p, unsigned fs_audio, unsigned rf_rate,
               uint32_t **words, size_t *n_words, size_t *n_bits)
{
    double ratio = (double)rf_rate / (double)fs_audio;
    if (ratio < 1.0 || p->n == 0)
        return -1;
    if (!sin_ready)
        sin_init();

    size_t total_bits = (size_t)(ratio * (double)p->n + 0.5);
    size_t nw = (total_bits + 31u) / 32u;
    uint32_t *w = calloc(nw ? nw : 1, sizeof(uint32_t));
    if (!w)
        return -1;

    uint64_t phase = 0;
    double sigma = 0.0;
    int y = 1;
    double frac = 0.0;
    size_t bit = 0;

    for (size_t k = 0; k < p->n && bit < total_bits; k++) {
        double inc = ((double)p->freq[k] / (double)rf_rate) * 4294967296.0;
        uint64_t step = (uint64_t)(inc + 0.5);
        float amp = p->amp[k];

        frac += ratio;
        size_t count = (size_t)frac;
        frac -= (double)count;

        for (size_t j = 0; j < count && bit < total_bits; j++) {
            phase += step;
            uint32_t p32 = (uint32_t)phase;
            unsigned idx = p32 >> (32u - SIN_BITS);
            uint32_t mask = (1u << (32u - SIN_BITS)) - 1u;
            double frac = (double)(p32 & mask) / (double)(mask + 1u);
            double sv = (double)sin_tab[idx] * (1.0 - frac) +
                        (double)sin_tab[(idx + 1u) & (SIN_SIZE - 1u)] * frac;
            double s = (double)amp * sv;

            sigma += s - (double)y;
            y = (sigma >= 0.0) ? 1 : -1;
            if (y > 0)
                w[bit >> 5] |= (1u << (31u - (bit & 31u)));
            bit++;
        }
    }

    *words = w;
    *n_words = nw;
    *n_bits = bit;
    return 0;
}

/* Band-pass sigma-delta centred on the FM carrier.  The resonator
 * (1 - 2cos(wc) z^-1 + z^-2) puts the quantization-noise null at f_c
 * instead of DC, which is what the narrow FM channel needs. */
int dsp_rf1bit_bp(const polar_t *p, unsigned fs_audio, unsigned rf_rate,
                  double f_c, double damping, uint32_t **words,
                  size_t *n_words, size_t *n_bits)
{
    double ratio = (double)rf_rate / (double)fs_audio;
    if (ratio < 1.0 || p->n == 0 || rf_rate == 0)
        return -1;
    if (!sin_ready)
        sin_init();

    size_t total_bits = (size_t)(ratio * (double)p->n + 0.5);
    if (total_bits == 0)
        return -1;
    size_t nw = (total_bits + 31u) / 32u;
    uint32_t *w = calloc(nw ? nw : 1, sizeof(uint32_t));
    if (!w)
        return -1;

    uint64_t phase = 0;
    /* Pole leakage damps the resonator so wideband FM does not ring between
     * modulation peaks; NBFM uses 1.0 for the deepest noise null. */
    const double r = damping;
    double c = 2.0 * r * cos(2.0 * M_PI * f_c / (double)rf_rate);
    double r2 = r * r;
    double v1 = 0.0, v2 = 0.0, yp = 0.0;
    double frac = 0.0;
    size_t bit = 0;

    for (size_t k = 0; k < p->n && bit < total_bits; k++) {
        double inc = ((double)p->freq[k] / (double)rf_rate) * 4294967296.0;
        uint64_t step = (uint64_t)(inc + 0.5);
        float amp = p->amp[k];

        frac += ratio;
        size_t count = (size_t)frac;
        frac -= (double)count;

        for (size_t j = 0; j < count && bit < total_bits; j++) {
            phase += step;
            uint32_t p32 = (uint32_t)phase;
            unsigned idx = p32 >> (32u - SIN_BITS);
            uint32_t mask = (1u << (32u - SIN_BITS)) - 1u;
            double fr = (double)(p32 & mask) / (double)(mask + 1u);
            double sv = (double)sin_tab[idx] * (1.0 - fr) +
                        (double)sin_tab[(idx + 1u) & (SIN_SIZE - 1u)] * fr;
            double s = (double)amp * sv;

            double v = c * v1 - r2 * v2 + s - yp;
            int y = (v >= 0.0) ? 1 : -1;
            v2 = v1;
            v1 = v;
            yp = (double)y;
            if (y > 0)
                w[bit >> 5] |= (1u << (31u - (bit & 31u)));
            bit++;
        }
    }

    *words = w;
    *n_words = nw;
    *n_bits = bit;
    return 0;
}

int dsp_rf1bit_iq(const float *iq, size_t n_iq, double fs_iq, double f_c,
                  unsigned rf_rate, double amp, uint32_t **words,
                  size_t *n_words, size_t *n_bits)
{
    if (!iq || n_iq == 0 || fs_iq <= 0.0 || rf_rate == 0)
        return -1;
    if (!sin_ready)
        sin_init();

    size_t total_bits = (size_t)((double)n_iq / fs_iq *
                                 (double)rf_rate + 0.5);
    if (total_bits == 0)
        return -1;
    size_t nw = (total_bits + 31u) / 32u;
    uint32_t *w = calloc(nw ? nw : 1, sizeof(uint32_t));
    if (!w)
        return -1;

    uint64_t phase = 0;
    uint64_t step = (uint64_t)((f_c / (double)rf_rate) *
                               4294967296.0 + 0.5);
    uint32_t mask = (1u << (32u - SIN_BITS)) - 1u;
    double sigma = 0.0;
    int y = 1;

    for (size_t bit = 0; bit < total_bits; bit++) {
        size_t k = (size_t)((double)bit * fs_iq / (double)rf_rate);
        if (k >= n_iq)
            k = n_iq - 1;
        double I = (double)iq[2u * k];
        double Q = (double)iq[2u * k + 1u];

        phase += step;
        uint32_t p32 = (uint32_t)phase;
        unsigned idx = p32 >> (32u - SIN_BITS);
        double frac = (double)(p32 & mask) / (double)(mask + 1u);
        double sv = (double)sin_tab[idx] * (1.0 - frac) +
                    (double)sin_tab[(idx + 1u) & (SIN_SIZE - 1u)] * frac;
        unsigned cidx = (idx + SIN_SIZE / 4u) & (SIN_SIZE - 1u);
        double cv = (double)sin_tab[cidx] * (1.0 - frac) +
                    (double)sin_tab[(cidx + 1u) & (SIN_SIZE - 1u)] * frac;
        double s = amp * (I * cv - Q * sv);

        sigma += s - (double)y;
        y = (sigma >= 0.0) ? 1 : -1;
        if (y > 0)
            w[bit >> 5] |= (1u << (31u - (bit & 31u)));
    }

    *words = w;
    *n_words = nw;
    *n_bits = total_bits;
    return 0;
}

int dsp_rf1bit_iq_bp(const float *iq, size_t n_iq, double fs_iq, double f_c,
                     unsigned rf_rate, double amp, double damping,
                     uint32_t **words, size_t *n_words, size_t *n_bits)
{
    if (!iq || n_iq == 0 || fs_iq <= 0.0 || rf_rate == 0)
        return -1;
    if (!sin_ready)
        sin_init();

    size_t total_bits = (size_t)((double)n_iq / fs_iq *
                                 (double)rf_rate + 0.5);
    if (total_bits == 0)
        return -1;
    size_t nw = (total_bits + 31u) / 32u;
    uint32_t *w = calloc(nw ? nw : 1, sizeof(uint32_t));
    if (!w)
        return -1;

    uint64_t phase = 0;
    uint64_t step = (uint64_t)((f_c / (double)rf_rate) *
                               4294967296.0 + 0.5);
    uint32_t mask = (1u << (32u - SIN_BITS)) - 1u;
    /* Pole leakage damps the resonator.  The SSB path uses a lower r so
     * the 1-bit skirt stays near the audio bandwidth; FM passes 0.9999/1.0. */
    const double r = damping;
    double c = 2.0 * r * cos(2.0 * M_PI * f_c / (double)rf_rate);
    double r2 = r * r;
    double v1 = 0.0, v2 = 0.0, yp = 0.0;

    for (size_t bit = 0; bit < total_bits; bit++) {
        double x = (double)bit * fs_iq / (double)rf_rate;
        size_t k = (size_t)x;
        double kf = x - (double)k;
        double I, Q;
        if (kf > 0.0 && k + 1u < n_iq) {
            I = (double)iq[2u * k] * (1.0 - kf) +
                (double)iq[2u * (k + 1u)] * kf;
            Q = (double)iq[2u * k + 1u] * (1.0 - kf) +
                (double)iq[2u * (k + 1u) + 1u] * kf;
        } else {
            if (k >= n_iq)
                k = n_iq - 1u;
            I = (double)iq[2u * k];
            Q = (double)iq[2u * k + 1u];
        }

        phase += step;
        uint32_t p32 = (uint32_t)phase;
        unsigned idx = p32 >> (32u - SIN_BITS);
        double frac = (double)(p32 & mask) / (double)(mask + 1u);
        double sv = (double)sin_tab[idx] * (1.0 - frac) +
                    (double)sin_tab[(idx + 1u) & (SIN_SIZE - 1u)] * frac;
        unsigned cidx = (idx + SIN_SIZE / 4u) & (SIN_SIZE - 1u);
        double cv = (double)sin_tab[cidx] * (1.0 - frac) +
                    (double)sin_tab[(cidx + 1u) & (SIN_SIZE - 1u)] * frac;
        double s = amp * (I * cv - Q * sv);

        double v = c * v1 - r2 * v2 + s - yp;
        int y = (v >= 0.0) ? 1 : -1;
        v2 = v1;
        v1 = v;
        yp = (double)y;
        if (y > 0)
            w[bit >> 5] |= (1u << (31u - (bit & 31u)));
    }

    *words = w;
    *n_words = nw;
    *n_bits = total_bits;
    return 0;
}

int dsp_rf1bit_iq_ef(const float *iq, size_t n_iq, double fs_iq, double f_c,
                     unsigned rf_rate, double amp, double damping,
                     double notch_hz, uint32_t **words, size_t *n_words,
                     size_t *n_bits)
{
    if (!iq || n_iq == 0 || fs_iq <= 0.0 || rf_rate == 0)
        return -1;
    if (!sin_ready)
        sin_init();

    size_t total_bits = (size_t)((double)n_iq / fs_iq *
                                 (double)rf_rate + 0.5);
    if (total_bits == 0)
        return -1;
    size_t nw = (total_bits + 31u) / 32u;
    uint32_t *w = calloc(nw ? nw : 1, sizeof(uint32_t));
    if (!w)
        return -1;

    uint64_t phase = 0;
    uint64_t step = (uint64_t)((f_c / (double)rf_rate) *
                               4294967296.0 + 0.5);
    uint32_t mask = (1u << (32u - SIN_BITS)) - 1u;
    double wc = 2.0 * M_PI * (f_c + notch_hz) / (double)rf_rate;
    double r = damping;
    double a1 = -2.0 * r * cos(wc);
    double a2 = r * r;
    double e1 = 0.0, e2 = 0.0;

    for (size_t bit = 0; bit < total_bits; bit++) {
        double x = (double)bit * fs_iq / (double)rf_rate;
        size_t k = (size_t)x;
        double kf = x - (double)k;
        double I, Q;
        if (kf > 0.0 && k + 1u < n_iq) {
            I = (double)iq[2u * k] * (1.0 - kf) +
                (double)iq[2u * (k + 1u)] * kf;
            Q = (double)iq[2u * k + 1u] * (1.0 - kf) +
                (double)iq[2u * (k + 1u) + 1u] * kf;
        } else {
            if (k >= n_iq)
                k = n_iq - 1u;
            I = (double)iq[2u * k];
            Q = (double)iq[2u * k + 1u];
        }

        phase += step;
        uint32_t p32 = (uint32_t)phase;
        unsigned idx = p32 >> (32u - SIN_BITS);
        double frac = (double)(p32 & mask) / (double)(mask + 1u);
        double sv = (double)sin_tab[idx] * (1.0 - frac) +
                    (double)sin_tab[(idx + 1u) & (SIN_SIZE - 1u)] * frac;
        unsigned cidx = (idx + SIN_SIZE / 4u) & (SIN_SIZE - 1u);
        double cv = (double)sin_tab[cidx] * (1.0 - frac) +
                    (double)sin_tab[(cidx + 1u) & (SIN_SIZE - 1u)] * frac;
        double s = amp * (I * cv - Q * sv);

        /* NTF = 1 + a1 z^-1 + a2 z^-2.  The signal path is unity; the
         * feedback carries only the previous quantization errors. */
        double v = s + a1 * e1 + a2 * e2;
        int y = (v >= 0.0) ? 1 : -1;
        double e = (double)y - v;
        e2 = e1;
        e1 = e;
        if (y > 0)
            w[bit >> 5] |= (1u << (31u - (bit & 31u)));
    }

    *words = w;
    *n_words = nw;
    *n_bits = total_bits;
    return 0;
}

int dsp_ook(const float *env, size_t n_input_bits, unsigned bit_rate,
            double f_c, unsigned rf_rate, double amp,
            uint32_t **words, size_t *n_words, size_t *n_out_bits)
{
    unsigned spb = rf_rate / bit_rate;
    if (spb == 0 || n_input_bits == 0)
        return -1;
    if (!sin_ready)
        sin_init();

    size_t total_bits = n_input_bits * (size_t)spb;
    size_t nw = (total_bits + 31u) / 32u;
    uint32_t *w = calloc(nw ? nw : 1, sizeof(uint32_t));
    if (!w)
        return -1;

    uint64_t phase = 0;
    uint64_t step = (uint64_t)(((double)f_c / (double)rf_rate) * 4294967296.0 + 0.5);
    double sigma = 0.0;
    int y = 1;
    size_t out = 0;
    uint32_t mask = (1u << (32u - SIN_BITS)) - 1u;

    for (size_t i = 0; i < n_input_bits; i++) {
        double e = (double)env[i];
        if (e < 0.0)
            e = 0.0;
        if (e > 1.0)
            e = 1.0;
        double ea = amp * e;
        for (unsigned j = 0; j < spb; j++) {
            phase += step;
            uint32_t p32 = (uint32_t)phase;
            unsigned idx = p32 >> (32u - SIN_BITS);
            double frac = (double)(p32 & mask) / (double)(mask + 1u);
            double sv = (double)sin_tab[idx] * (1.0 - frac) +
                        (double)sin_tab[(idx + 1u) & (SIN_SIZE - 1u)] * frac;
            double s = ea * sv;

            sigma += s - (double)y;
            y = (sigma >= 0.0) ? 1 : -1;
            if (y > 0)
                w[out >> 5] |= (1u << (31u - (out & 31u)));
            out++;
        }
    }

    *words = w;
    *n_words = nw;
    *n_out_bits = out;
    return 0;
}

void polar_free(polar_t *p)
{
    free(p->amp);
    free(p->freq);
    memset(p, 0, sizeof(*p));
}

/* -------------------------------------------------------------------------
 * High-quality voice SSB path.
 *
 * The validated WAV path above keeps its original 127-tap Hilbert at the
 * phase rate.  At a 200 kHz phase rate that transformer lets most of the
 * bass image through.  The voice path instead band-limits the speech to
 * [highpass, lowpass] at a 24 kHz internal rate, then forms the analytic
 * signal with a 1023-tap Kaiser Hilbert.  Both FIRs run across multiple
 * cores, but their output is independent of the thread count.
 * ------------------------------------------------------------------------- */

typedef void (*range_fn_t)(size_t begin, size_t end, void *arg);

typedef struct {
    range_fn_t fn;
    void *arg;
    size_t begin;
    size_t end;
} range_work_t;

static void *range_worker(void *vp)
{
    range_work_t *w = vp;
    w->fn(w->begin, w->end, w->arg);
    return NULL;
}

static size_t auto_thread_count(void)
{
    long n = sysconf(_SC_NPROCESSORS_ONLN);
    if (n < 1)
        n = 1;
    if (n > 8)
        n = 8;
    return (size_t)n;
}

/* Run fn over [0, n) in contiguous chunks.  Only whole samples are split;
 * every output sample depends on an independent range of the input. */
static void run_parallel_ranges(size_t n, int threads, range_fn_t fn,
                                void *arg)
{
    if (n == 0)
        return;
    size_t want = threads > 0 ? (size_t)threads : auto_thread_count();
    size_t max_by_work = n / 2048u;
    if (max_by_work < 1)
        max_by_work = 1;
    if (want < 1)
        want = 1;
    if (want > max_by_work)
        want = max_by_work;
    if (want > 32)
        want = 32;
    if (want == 1) {
        fn(0, n, arg);
        return;
    }

    range_work_t *work = calloc(want, sizeof(*work));
    pthread_t *tid = calloc(want, sizeof(*tid));
    int *started = calloc(want, sizeof(*started));
    if (!work || !tid || !started) {
        free(work);
        free(tid);
        free(started);
        fn(0, n, arg);
        return;
    }
    for (size_t i = 0; i < want; i++) {
        work[i].fn = fn;
        work[i].arg = arg;
        work[i].begin = n * i / want;
        work[i].end = n * (i + 1) / want;
    }
    for (size_t i = 1; i < want; i++) {
        if (pthread_create(&tid[i], NULL, range_worker, &work[i]) == 0)
            started[i] = 1;
        else
            fn(work[i].begin, work[i].end, arg);
    }
    fn(work[0].begin, work[0].end, arg);
    for (size_t i = 1; i < want; i++) {
        if (started[i])
            pthread_join(tid[i], NULL);
    }
    free(work);
    free(tid);
    free(started);
}

static double kaiser_i0(double x)
{
    double y = 0.25 * x * x;
    double term = 1.0;
    double sum = 1.0;
    for (int k = 1; k < 40; k++) {
        term *= y / ((double)k * (double)k);
        sum += term;
        if (term < sum * 1e-17)
            break;
    }
    return sum;
}

static double voice_kaiser(size_t k, size_t n, double beta)
{
    double r = 2.0 * (double)k / (double)(n - 1u) - 1.0;
    double a = 1.0 - r * r;
    if (a < 0.0)
        a = 0.0;
    return kaiser_i0(beta * sqrt(a)) / kaiser_i0(beta);
}

static double lowpass_impulse(double cutoff, double fs, long m)
{
    if (m == 0)
        return 2.0 * cutoff / fs;
    double x = 2.0 * M_PI * cutoff * (double)m / fs;
    return sin(x) / (M_PI * (double)m);
}

#define VOICE_KAISER_BETA 8.6
#define VOICE_FIR_TAPS 1023u

typedef struct {
    const float *x;
    size_t n;
    float *iq;
    const double *ki;
    const double *kq;
    size_t ntaps;
    size_t ncomb;
    size_t delay;
    int usb;
} voice_fir_job_t;

static void voice_fir_range(size_t begin, size_t end, void *arg)
{
    voice_fir_job_t *j = arg;
    const float *x = j->x;
    const size_t n = j->n;
    const size_t nt = j->ntaps;
    const size_t nc = j->ncomb;
    const size_t d = j->delay;
    const double *ki = j->ki;
    const double *kq = j->kq;
    const double sign = j->usb ? 1.0 : -1.0;

    for (size_t k = begin; k < end; k++) {
        double iv = 0.0;
        if (k >= d && k + d < n) {
            const float *xp = x + (k - d);
            for (size_t t = 0; t < nt; t++)
                iv += ki[t] * (double)xp[t];
        } else {
            for (size_t t = 0; t < nt; t++) {
                long idx = (long)k - (long)d + (long)t;
                if (idx >= 0 && (size_t)idx < n)
                    iv += ki[t] * (double)x[idx];
            }
        }
        double qv = 0.0;
        if (k >= 2u * d && k + 2u * d < n) {
            const float *xp = x + (k - 2u * d);
            for (size_t t = 0; t < nc; t++)
                qv += kq[t] * (double)xp[t];
        } else {
            for (size_t t = 0; t < nc; t++) {
                long idx = (long)k - 2L * (long)d + (long)t;
                if (idx >= 0 && (size_t)idx < n)
                    qv += kq[t] * (double)x[idx];
            }
        }
        j->iq[2u * k] = (float)iv;
        j->iq[2u * k + 1u] = (float)(sign * qv);
    }
}

/* Build the compensated band-pass kernel (I) and the combined band-pass
 * + Hilbert kernel (Q) for the analytic signal. */
int dsp_voice_design_kernels(double fs, double highpass, double lowpass,
                             double **ki_out, double **kq_out,
                             size_t *nt_out, size_t *nc_out)
{
    const size_t n = VOICE_FIR_TAPS;
    const size_t d = (n - 1u) / 2u;
    const size_t nc = 2u * n - 1u;
    double *bp = calloc(n, sizeof(double));
    double *h = calloc(n, sizeof(double));
    double *comb = calloc(nc, sizeof(double));
    double *ki = calloc(n, sizeof(double));
    double *kq = calloc(nc, sizeof(double));
    if (!bp || !h || !comb || !ki || !kq) {
        free(bp); free(h); free(comb); free(ki); free(kq);
        return -1;
    }
    for (size_t k = 0; k < n; k++) {
        long m = (long)k - (long)d;
        double w = voice_kaiser(k, n, VOICE_KAISER_BETA);
        double bpv = lowpass_impulse(lowpass, fs, m) -
                     lowpass_impulse(highpass, fs, m);
        bp[k] = bpv * w;
        if (m & 1L)
            h[k] = (2.0 / (M_PI * (double)m)) * w;
    }
    /* comb[v] = sum_t h[t] * bp[v - t] */
    for (size_t t = 0; t < n; t++) {
        if (h[t] == 0.0)
            continue;
        for (size_t u = 0; u < n; u++)
            comb[t + u] += h[t] * bp[u];
    }
    /* Reversed kernels for contiguous inner loops:
     * I(n) = sum_t ki[t] x[n - d + t]
     * Q(n) = sum_t kq[t] x[n - 2d + t] */
    for (size_t t = 0; t < n; t++)
        ki[t] = bp[n - 1u - t];
    for (size_t t = 0; t < nc; t++)
        kq[t] = comb[nc - 1u - t];

    free(bp);
    free(h);
    free(comb);
    *ki_out = ki;
    *kq_out = kq;
    *nt_out = n;
    *nc_out = nc;
    return 0;
}

int dsp_voice_iq(const float *pcm, size_t n, unsigned fs,
                 double highpass, double lowpass, int usb, double drive,
                 int threads, float **iq_out, size_t *n_iq)
{
    if (!pcm || n == 0 || fs == 0 || !iq_out || !n_iq)
        return -1;
    if (highpass <= 0.0 || lowpass <= highpass ||
        lowpass >= 0.45 * (double)fs)
        return -1;
    if (!(drive > 0.0) || drive > 1.0)
        return -1;
    double *ki = NULL, *kq = NULL;
    size_t nt = 0, nc = 0;
    if (dsp_voice_design_kernels((double)fs, highpass, lowpass,
                                 &ki, &kq, &nt, &nc) != 0)
        return -1;

    float *iq = malloc(2u * n * sizeof(float));
    if (!iq) {
        free(ki);
        free(kq);
        return -1;
    }
    voice_fir_job_t job = {
        .x = pcm, .n = n, .iq = iq, .ki = ki, .kq = kq,
        .ntaps = nt, .ncomb = nc, .delay = (nt - 1u) / 2u, .usb = usb
    };
    run_parallel_ranges(n, threads, voice_fir_range, &job);
    free(ki);
    free(kq);

    double peak = 0.0;
    for (size_t k = 0; k < n; k++) {
        double a = hypot((double)iq[2u * k], (double)iq[2u * k + 1u]);
        if (a > peak)
            peak = a;
    }
    if (peak < 1e-12) {
        free(iq);
        return -1;
    }
    double gain = drive / peak;
    size_t fade = (size_t)(0.005 * (double)fs + 0.5);
    if (fade > n / 4u)
        fade = n / 4u;
    for (size_t k = 0; k < n; k++) {
        double env = 1.0;
        if (k < fade)
            env = 0.5 - 0.5 * cos(M_PI * (double)k / (double)fade);
        if (fade > 0 && k + fade >= n) {
            size_t q = n - 1u - k;
            if (q < fade) {
                double r = 0.5 - 0.5 * cos(M_PI * (double)q / (double)fade);
                if (r < env)
                    env = r;
            }
        }
        double g = gain * env;
        iq[2u * k] = (float)((double)iq[2u * k] * g);
        iq[2u * k + 1u] = (float)((double)iq[2u * k + 1u] * g);
    }
    *iq_out = iq;
    *n_iq = n;
    return 0;
}

/* Band-limited windowed-sinc resampler.  A 64-tap kernel with 2048
 * precomputed fractional-phase tables is enough for the 100 Hz-5 kHz
 * voice band; tables are interpolated linearly between phases. */
#define RESAMPLE_HALF 32
#define RESAMPLE_TAPS (2 * RESAMPLE_HALF)
#define RESAMPLE_PHASES 2048u

typedef struct {
    const float *in;
    size_t n_in;
    float *out;
    size_t n_out;
    unsigned fs_in;
    unsigned fs_out;
    const float *table;
} resample_job_t;

static void resample_range(size_t begin, size_t end, void *arg)
{
    resample_job_t *j = arg;
    for (size_t m = begin; m < end; m++) {
        double x = (double)m * (double)j->fs_in / (double)j->fs_out;
        long base = (long)floor(x);
        double frac = x - (double)base;
        double pf = frac * (double)RESAMPLE_PHASES;
        unsigned p = (unsigned)pf;
        if (p >= RESAMPLE_PHASES)
            p = RESAMPLE_PHASES - 1u;
        double a = pf - (double)p;
        const float *r0 = j->table + (size_t)p * RESAMPLE_TAPS;
        const float *r1 = r0 + RESAMPLE_TAPS;
        double acc = 0.0;
        for (int t = 0; t < RESAMPLE_TAPS; t++) {
            long idx = base + (long)t - RESAMPLE_HALF + 1L;
            if (idx < 0 || (size_t)idx >= j->n_in)
                continue;
            double w = (1.0 - a) * (double)r0[t] + a * (double)r1[t];
            acc += w * (double)j->in[idx];
        }
        j->out[m] = (float)acc;
    }
}

int dsp_resample_hq(const float *in, size_t n_in, unsigned fs_in,
                    unsigned fs_out, float **out, size_t *n_out)
{
    if (!in || n_in == 0 || fs_in == 0 || fs_out == 0 || !out || !n_out)
        return -1;
    size_t n = (size_t)((double)n_in * (double)fs_out / (double)fs_in + 0.5);
    if (n == 0)
        return -1;
    if (fs_in == fs_out) {
        float *y = malloc(n * sizeof(float));
        if (!y)
            return -1;
        memcpy(y, in, n * sizeof(float));
        *out = y;
        *n_out = n;
        return 0;
    }
    double ratio = (double)fs_out / (double)fs_in;
    double cut = 0.46 * (ratio < 1.0 ? ratio : 1.0);
    size_t rows = (size_t)RESAMPLE_PHASES + 1u;
    float *table = malloc(rows * RESAMPLE_TAPS * sizeof(float));
    if (!table)
        return -1;
    for (size_t p = 0; p < rows; p++) {
        double frac = (double)p / (double)RESAMPLE_PHASES;
        for (int t = 0; t < RESAMPLE_TAPS; t++) {
            double u = (double)(t - RESAMPLE_HALF + 1) - frac;
            double v = 2.0 * cut * u;
            double sinc = (v == 0.0) ? 1.0 : sin(M_PI * v) / (M_PI * v);
            double r = u / (double)RESAMPLE_HALF;
            double a = 1.0 - r * r;
            double win = 0.0;
            if (a > 0.0)
                win = kaiser_i0(VOICE_KAISER_BETA * sqrt(a)) /
                      kaiser_i0(VOICE_KAISER_BETA);
            table[p * RESAMPLE_TAPS + (size_t)t] =
                (float)(2.0 * cut * sinc * win);
        }
    }
    float *y = malloc(n * sizeof(float));
    if (!y) {
        free(table);
        return -1;
    }
    resample_job_t job = {
        .in = in, .n_in = n_in, .out = y, .n_out = n,
        .fs_in = fs_in, .fs_out = fs_out, .table = table
    };
    run_parallel_ranges(n, 0, resample_range, &job);
    free(table);
    *out = y;
    *n_out = n;
    return 0;
}

int dsp_rf1bit_iq_bp_stream(const float *iq, size_t n_iq, double fs_iq,
                            double f_c, unsigned rf_rate, double damping,
                            FILE *out, uint64_t *n_words, uint64_t *n_bits)
{
    if (!iq || n_iq == 0 || fs_iq <= 0.0 || rf_rate == 0 || !out)
        return -1;
    if (!sin_ready)
        sin_init();

    uint64_t total_bits = (uint64_t)((double)n_iq / fs_iq *
                                     (double)rf_rate + 0.5);
    if (total_bits == 0)
        return -1;
    const size_t chunk_words = 1u << 20;  /* 4 MiB of packed RF */
    uint32_t *w = calloc(chunk_words, sizeof(uint32_t));
    if (!w)
        return -1;

    uint64_t phase = 0;
    uint64_t step = (uint64_t)((f_c / (double)rf_rate) *
                               4294967296.0 + 0.5);
    uint32_t mask = (1u << (32u - SIN_BITS)) - 1u;
    const double r = damping;
    double c = 2.0 * r * cos(2.0 * M_PI * f_c / (double)rf_rate);
    double r2 = r * r;
    double v1 = 0.0, v2 = 0.0, yp = 0.0;
    size_t wpos = 0;
    size_t bits_in_buf = 0;
    const size_t buf_bits = chunk_words * 32u;
    uint64_t words_written = 0;

    for (uint64_t bit = 0; bit < total_bits; bit++) {
        double x = (double)bit * fs_iq / (double)rf_rate;
        size_t k = (size_t)x;
        double kf = x - (double)k;
        double I, Q;
        if (kf > 0.0 && k + 1u < n_iq) {
            I = (double)iq[2u * k] * (1.0 - kf) +
                (double)iq[2u * (k + 1u)] * kf;
            Q = (double)iq[2u * k + 1u] * (1.0 - kf) +
                (double)iq[2u * (k + 1u) + 1u] * kf;
        } else {
            if (k >= n_iq)
                k = n_iq - 1u;
            I = (double)iq[2u * k];
            Q = (double)iq[2u * k + 1u];
        }

        phase += step;
        uint32_t p32 = (uint32_t)phase;
        unsigned idx = p32 >> (32u - SIN_BITS);
        double frac = (double)(p32 & mask) / (double)(mask + 1u);
        double sv = (double)sin_tab[idx] * (1.0 - frac) +
                    (double)sin_tab[(idx + 1u) & (SIN_SIZE - 1u)] * frac;
        unsigned cidx = (idx + SIN_SIZE / 4u) & (SIN_SIZE - 1u);
        double cv = (double)sin_tab[cidx] * (1.0 - frac) +
                    (double)sin_tab[(cidx + 1u) & (SIN_SIZE - 1u)] * frac;
        double s = I * cv - Q * sv;

        double v = c * v1 - r2 * v2 + s - yp;
        int y = (v >= 0.0) ? 1 : -1;
        v2 = v1;
        v1 = v;
        yp = (double)y;
        if (y > 0)
            w[wpos] |= (1u << (31u - (bits_in_buf & 31u)));
        bits_in_buf++;
        if ((bits_in_buf & 31u) == 0)
            wpos++;
        if (bits_in_buf == buf_bits || bit + 1u == total_bits) {
            size_t count = (bits_in_buf + 31u) / 32u;
            if (fwrite(w, sizeof(uint32_t), count, out) != count) {
                free(w);
                return -1;
            }
            words_written += (uint64_t)count;
            memset(w, 0, chunk_words * sizeof(uint32_t));
            wpos = 0;
            bits_in_buf = 0;
        }
    }
    free(w);
    if (n_words)
        *n_words = words_written;
    if (n_bits)
        *n_bits = total_bits;
    return 0;
}
