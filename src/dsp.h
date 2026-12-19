#ifndef RP1TX_DSP_H
#define RP1TX_DSP_H

#include <stddef.h>
#include <stdint.h>
#include <stdio.h>

typedef struct {
    float *amp;      /* 0..1 envelope */
    float *freq;     /* instantaneous RF frequency, Hz */
    size_t n;
} polar_t;

/* Generate a constant-amplitude single tone (for bring-up). */
int dsp_test_polar(double f_c, double f_audio, int usb,
                   unsigned fs, double seconds, polar_t *p);

/* Generate a constant-amplitude audio tone. */
int dsp_test_tone(double f_audio, unsigned fs, double seconds, float **out, size_t *n);

/* Load a WAV, resample to fs, and compute polar envelope/frequency. */
int dsp_wav_polar(const char *path, double f_c, int usb,
                  unsigned fs, polar_t *p);

/* Load a WAV and return the analytic I/Q at fs (direct-IQ path). */
int dsp_wav_iq(const char *path, int usb, unsigned fs, float **i_out,
               float **q_out, size_t *n_out, double *peak_out);

/* Direct-IQ band-pass SSB from a WAV.  Normalizes to the steady-state
 * analytic peak, applies the same 5 kHz soft rolloff as the polar path,
 * and runs the IQ band-pass sigma-delta. */
int dsp_wav_iq_bp(const char *path, double f_c, int usb, unsigned fs_audio,
                  unsigned rf_rate, double damping, double drive,
                  uint32_t **words, size_t *n_words, size_t *n_bits);

/* Direct-IQ SSB from a real envelope: Hilbert analytic signal, DC removed,
 * normalized to drive, then the IQ band-pass sigma-delta.  `ef` selects the
 * FIR error-feedback shaper (with the noise notch at f_c + notch_hz)
 * instead of the resonator loop. */
int dsp_env_iq_bp(const float *env, size_t n, double fs_env, double f_c,
                  int usb, unsigned rf_rate, double damping, double drive,
                  double hp_hz, int ef, double notch_hz,
                  uint32_t **words, size_t *n_words, size_t *n_bits);

/* Load a WAV, 5 kHz low-pass, resample to fs; mono audio in [-1,1]. */
int dsp_wav_audio(const char *path, unsigned fs, float **out, size_t *n);

/* Gaussian low-pass with 3 dB bandwidth bt*rate (Hz), applied in place. */
void dsp_gauss_filter(float *x, size_t n, double bt, double rate, double fs);

/* Linear resampler. */
int dsp_resample(const float *in, size_t n_in, unsigned fs_in,
                 unsigned fs_out, float **out, size_t *n_out);

/* 1st-order sigma-delta PDM, LSB-first packed into 32-bit words. */
int dsp_pdm(const polar_t *p, unsigned fs_audio, unsigned pdm_rate,
            uint32_t **words, size_t *n_words, size_t *n_bits);

/* Direct 1-bit RF: polar A/phi -> RF samples at rf_rate -> sigma-delta.
 * Bits are packed MSB-first for PIO out-shift-left. */
int dsp_rf1bit(const polar_t *p, unsigned fs_audio, unsigned rf_rate,
               uint32_t **words, size_t *n_words, size_t *n_bits);

/* Band-pass sigma-delta centred on the FM carrier f_c.  `damping` is the
 * resonator pole radius: 1.0 for NBFM, slightly less (0.9999) for WBFM. */
int dsp_rf1bit_bp(const polar_t *p, unsigned fs_audio, unsigned rf_rate,
                  double f_c, double damping, uint32_t **words,
                  size_t *n_words, size_t *n_bits);

/* Direct 1-bit RF from interleaved complex baseband I/Q.  The carrier is
 * f_c; I*cos - Q*sin gives the positive-frequency sideband. */
int dsp_rf1bit_iq(const float *iq, size_t n_iq, double fs_iq, double f_c,
                  unsigned rf_rate, double amp, uint32_t **words,
                  size_t *n_words, size_t *n_bits);

/* Band-pass IQ sigma-delta: same carrier convention as dsp_rf1bit_iq, but
 * the quantizer noise is nulled at f_c instead of DC.  Needed when f_c is a
 * significant fraction of rf_rate, where the low-pass loop locks to a
 * sub-harmonic limit cycle and loses the IQ modulation. */
int dsp_rf1bit_iq_bp(const float *iq, size_t n_iq, double fs_iq, double f_c,
                     unsigned rf_rate, double amp, double damping,
                     uint32_t **words, size_t *n_words, size_t *n_bits);

/* FIR error-feedback IQ shaper.  The NTF is
 * (1 - 2r cos(w) z^-1 + r^2 z^-2), so the quantization noise is nulled at
 * f_c + notch_hz; a negative notch moves the null to the opposite sideband
 * for USB.  The signal transfer function stays flat. */
int dsp_rf1bit_iq_ef(const float *iq, size_t n_iq, double fs_iq, double f_c,
                     unsigned rf_rate, double amp, double damping,
                     double notch_hz, uint32_t **words, size_t *n_words,
                     size_t *n_bits);

/* High-quality voice SSB path (separate from the validated WAV/FSK/OOK
 * path).  dsp_resample_hq is a windowed-sinc band-limited resampler.
 * dsp_voice_iq takes mono PCM at fs, band-passes it to [highpass, lowpass]
 * with a Kaiser-windowed FIR, forms the analytic USB/LSB signal with a
 * Kaiser-windowed Hilbert FIR, normalizes to `drive`, applies a short
 * raised-cosine edge fade, and returns interleaved float I/Q.  The two
 * FIRs are distributed across multiple CPU cores; the result does not
 * depend on the thread count. */
int dsp_resample_hq(const float *in, size_t n_in, unsigned fs_in,
                    unsigned fs_out, float **out, size_t *n_out);
int dsp_voice_iq(const float *pcm, size_t n, unsigned fs,
                 double highpass, double lowpass, int usb, double drive,
                 int threads, float **iq_out, size_t *n_iq);
/* Return the compensated voice FIR kernels used by dsp_voice_iq(): I uses
 * ki[0..nt-1] with x[k - d + j], Q uses kq[0..nc-1] with x[k - 2d + j]
 * where d=(nt-1)/2.  The caller frees both arrays. */
int dsp_voice_design_kernels(double fs, double highpass, double lowpass,
                             double **ki_out, double **kq_out,
                             size_t *nt_out, size_t *nc_out);

/* Streaming form of dsp_rf1bit_iq_bp: emits the same packed words, in
 * order, to a seekable stream, so long recordings do not need the whole
 * packed-RF buffer in RAM.  A partial final word is zero-padded. */
int dsp_rf1bit_iq_bp_stream(const float *iq, size_t n_iq, double fs_iq,
                            double f_c, unsigned rf_rate, double damping,
                            FILE *out, uint64_t *n_words, uint64_t *n_bits);

/* OOK a soft envelope (0..1 per bit) onto an RF carrier and 1-bit
 * sigma-delta it.  The envelope may be Gaussian-filtered at the bit rate. */
int dsp_ook(const float *env, size_t n_input_bits, unsigned bit_rate,
            double f_c, unsigned rf_rate, double amp,
            uint32_t **words, size_t *n_words, size_t *n_out_bits);

void polar_free(polar_t *p);

#endif
