#!/usr/bin/env python3
"""Measure SSB carrier / opposite-sideband / spur suppression from IQ.

Usage: analyze_ssb_purity.py capture.iq [fs] [center_hz] [carrier_hz]
Assumes the capture centre is 250 kHz above the carrier and a +1 kHz USB
tone.  Prints levels relative to the USB tone.
"""
import sys

import numpy as np


def main():
    path = sys.argv[1]
    fs = float(sys.argv[2]) if len(sys.argv) > 2 else 4e6
    center = float(sys.argv[3]) if len(sys.argv) > 3 else 13560000.0
    fc = float(sys.argv[4]) if len(sys.argv) > 4 else 13560000.0

    x = np.fromfile(path, dtype=np.int8).astype(np.float32)
    x = x[:len(x) // 2 * 2].reshape(-1, 2)
    iq = x[:, 0] + 1j * x[:, 1]
    del x

    # Find a 0.25 s window with the strongest signal.
    blk = int(0.01 * fs)
    nblk = len(iq) // blk
    pw = np.array([np.mean(np.abs(iq[i * blk:(i + 1) * blk]) ** 2)
                   for i in range(nblk)])
    k = int(np.argmax(pw))
    start = max(0, (k * blk) - int(0.125 * fs))
    n = 1 << 20
    if start + n > len(iq):
        start = max(0, len(iq) - n)
    seg = iq[start:start + n]
    seg = seg - np.mean(seg)

    X = np.fft.fftshift(np.fft.fft(seg * np.hanning(n)))
    f = np.fft.fftshift(np.fft.fftfreq(n, 1.0 / fs))
    P = 20.0 * np.log10(np.abs(X) + 1e-12)

    off = fc - center
    m = (f > off - 5000) & (f < off + 5000)
    if not m.any():
        print("no bins near carrier")
        return 1
    idx = np.where(m)[0]
    usb = idx[np.argmax(P[idx])]
    f_usb = f[usb]

    def at(freq, bw=150.0):
        mm = (f > freq - bw) & (f < freq + bw)
        return float(P[mm].max()) if mm.any() else -999.0

    carrier = at(f_usb - 1000.0)
    opposite = at(f_usb - 2000.0)
    spur_p1 = at(f_usb + 1000.0)
    spur_p2 = at(f_usb + 2000.0)
    usb_p = float(P[usb])
    print("fc %.0fM usb %.0fHz %.1f dB  carrier %+.1f dB  opposite %+.1f dB  "
          "spur+1k %+.1f  spur+2k %+.1f" % (
              fc / 1e6, f_usb, usb_p, carrier - usb_p,
              opposite - usb_p, spur_p1 - usb_p, spur_p2 - usb_p))
    return 0


if __name__ == "__main__":
    sys.exit(main())
