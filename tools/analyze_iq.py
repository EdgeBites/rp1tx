#!/usr/bin/env python3
"""Raw IQ peak check for HackRF captures.

Usage: analyze_iq.py capture.iq [fs] [center_hz] [carrier_hz]
"""
import sys

import numpy as np


def main():
    path = sys.argv[1]
    fs = float(sys.argv[2]) if len(sys.argv) > 2 else 4e6
    center = float(sys.argv[3]) if len(sys.argv) > 3 else 13560000.0
    carrier = float(sys.argv[4]) if len(sys.argv) > 4 else 13560000.0

    x = np.fromfile(path, dtype=np.int8).astype(np.float32)
    x = x[:len(x) // 2 * 2].reshape(-1, 2)
    iq = x[:, 0] + 1j * x[:, 1]
    w = np.hanning(len(iq))
    X = np.fft.fftshift(np.fft.fft(iq * w))
    f = np.fft.fftshift(np.fft.fftfreq(len(iq), 1 / fs))
    P = 20 * np.log10(np.abs(X) + 1e-12)
    off = carrier - center

    def at(o):
        m = (f > o - 100) & (f < o + 100)
        return P[m].max() if m.any() else -999.0

    print("%s center=%.0f carrier_offset=%+.0f" % (path, center, off))
    for label, o in [
        ("DC/LO", 0.0),
        ("carrier", off),
        ("carrier-2k", off - 2000),
        ("carrier-1k", off - 1000),
        ("carrier+1k", off + 1000),
        ("carrier+2k", off + 2000),
    ]:
        print("  %-10s %+9.0f Hz  %6.1f dB" % (label, o, at(o)))

    m = (f > off - 20000) & (f < off + 20000)
    idx = np.argsort(np.where(m, P, -999))[-8:][::-1]
    print("  top near carrier:")
    for k in idx:
        print("    %+10.1f Hz  %6.1f dB" % (f[k] - off, P[k]))


if __name__ == "__main__":
    main()
