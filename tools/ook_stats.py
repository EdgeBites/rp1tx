#!/usr/bin/env python3
"""ADC / noise-floor / SNR stats from an OOK IQ capture.

Occupied-bandwidth definitions:
  noise_p = mean(|iq|^2 for |iq| <= median)
  sig_p   = mean(|iq|^2 for |iq| >= p95)
  snr_db  = 10*log10(sig_p / noise_p)
  nf_dBFS = 10*log10(noise_p / 127^2)   <-- noise floor, ADC-relative
  clip%   = samples with |iq| >= 0.9*127
  peak    = p99 magnitude

`nf` here is the noise floor in dBFS, not the receiver noise figure in dB.
Absolute NF needs a calibrated noise source / known input power.

Usage: ook_stats.py capture.iq [fs]
"""
import sys

import numpy as np


def main():
    path = sys.argv[1]
    fs = float(sys.argv[2]) if len(sys.argv) > 2 else 4e6
    del fs

    raw = np.fromfile(path, dtype=np.int8)
    raw = raw[:len(raw) // 2 * 2].reshape(-1, 2)
    ai = np.abs(raw.astype(np.int16))
    adc_max = int(ai.max()) if len(ai) else 0
    full = 100.0 * float(np.mean((ai[:, 0] >= 127) | (ai[:, 1] >= 127)))

    i = raw[:, 0].astype(np.float32)
    q = raw[:, 1].astype(np.float32)
    mag = np.hypot(i, q)
    del raw, ai, i, q
    if len(mag) < 100:
        print("adc %d clip %.3f%% full %.3f%% nf -inf snr -inf peak 0" %
              (adc_max, 0.0, full))
        return 0

    p50, p95, p99 = np.percentile(mag, [50.0, 95.0, 99.0])
    noise_p = float(np.mean(np.square(mag[mag <= p50])))
    sig_p = float(np.mean(np.square(mag[mag >= p95])))
    if noise_p <= 1e-12:
        noise_p = 1e-12
    snr = 10.0 * np.log10(sig_p / noise_p)
    nf = 10.0 * np.log10(noise_p / (127.0 * 127.0))
    sig = 10.0 * np.log10(sig_p / (127.0 * 127.0))
    clip = 100.0 * float(np.mean(mag >= 0.9 * 127.0))
    print("adc %d clip %.3f%% full %.3f%% nf %.1f dBFS sig %.1f dBFS "
          "snr %.1f dB peak %.0f" %
          (adc_max, clip, full, nf, sig, snr, p99))
    return 0


if __name__ == "__main__":
    sys.exit(main())
