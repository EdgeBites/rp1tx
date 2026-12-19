#!/usr/bin/env python3
"""FM-discriminate a HackRF IQ capture and print the audio spectrum peaks.

Usage: analyze_fm.py capture.iq [fs] [fmin] [fmax] [rx_offset]

fs defaults to 4 MS/s; rx_offset defaults to 250 kHz, the rp1tx direct-RF
FM carrier offset.  The signal is mixed to baseband, filtered to a 1 MS/s
discriminator channel, then decimated to 48 kHz for the audio FFT.
"""
import sys

import numpy as np
from scipy.signal import butter, resample_poly, sosfiltfilt


def main():
    path = sys.argv[1]
    fs = float(sys.argv[2]) if len(sys.argv) > 2 else 4e6
    fmin = float(sys.argv[3]) if len(sys.argv) > 3 else 100.0
    fmax = float(sys.argv[4]) if len(sys.argv) > 4 else 20000.0
    rx_offset = float(sys.argv[5]) if len(sys.argv) > 5 else 250000.0

    x = np.fromfile(path, dtype=np.int8).astype(np.float32)
    x = x[:len(x) // 2 * 2].reshape(-1, 2)
    iq = x[:, 0] + 1j * x[:, 1]
    n = np.arange(len(iq))
    iq *= np.exp(2j * np.pi * rx_offset * n / fs).astype(np.complex64)

    # 1 MS/s discriminator channel, then 48 kHz audio.
    dec = max(1, int(round(fs / 1e6)))
    iq = resample_poly(iq, 1, dec).astype(np.complex64)
    fsd = fs / dec
    iq = sosfiltfilt(butter(6, 200000, fs=fsd, output="sos"), iq)
    freq = np.angle(iq[1:] * np.conj(iq[:-1])) * fsd / (2 * np.pi)
    freq -= np.median(freq)

    target = 48000.0
    dec2 = max(1, int(round(fsd / target)))
    nblk = len(freq) // dec2
    f = np.add.reduceat(freq[:nblk * dec2],
                        np.arange(0, nblk * dec2, dec2)) / dec2
    fsa = fsd / dec2

    w = np.hanning(len(f))
    X = np.fft.rfft(f * w)
    ff = np.fft.rfftfreq(len(f), 1.0 / fsa)
    P = 20.0 * np.log10(np.abs(X) + 1e-12)
    m = (ff >= fmin) & (ff <= fmax)
    idx = np.argsort(np.where(m, P, -999))[-12:][::-1]
    print("fs %.0f dec %d fsd %.0f samples %d" % (fs, dec, fsa, len(f)))
    print("peaks:")
    for k in idx:
        print("  %8.1f Hz  %6.1f dB" % (ff[k], P[k]))
    for target_hz in (1000.0, 1500.0):
        mm = (ff > target_hz - 20) & (ff < target_hz + 20)
        print("  %8.1f Hz  %6.1f dB (target bin)" % (
            target_hz, P[mm].max() if mm.any() else -999))


if __name__ == "__main__":
    main()
