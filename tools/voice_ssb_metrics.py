#!/usr/bin/env python3
"""Measure a short window of a packed 200 MS/s 1-bit voice-SSB RF file.

The RF words are MSB-first direct-RF bits at 200 Mbit/s, centered at
--fc (default 84,999,824 Hz, the 85 MHz request after the default 176 Hz
clock correction).  The script reads only the requested word slice so a
multi-GB RF file can be checked without expanding it all in memory.
The printed opposite-sideband value is positive for a USB file (desired
100..5000 Hz vs -5000..-100 Hz); for an LSB file it is negative because
the wanted sideband is the lower one.

Example:
  python3 tools/voice_ssb_metrics.py voice.rf --start 15.0 --duration 0.35
"""
import argparse

import numpy as np
from scipy import signal

FS_RF = 200e6
SOS = signal.ellip(8, 0.1, 80, 40e3, fs=FS_RF, output="sos")


def load_bb(fn, fc, start_s, dur_s):
    word_s = int(start_s * FS_RF) // 32
    nbits = int(dur_s * FS_RF)
    nw = (nbits + 31) // 32
    w = np.fromfile(fn, dtype="<u4", offset=word_s * 4, count=nw)
    if len(w) == 0:
        raise SystemExit("no words at the requested offset")
    bits = np.unpackbits(w.astype(">u4").view(np.uint8)).astype(np.float32)
    bits = bits * 2.0 - 1.0
    s = word_s * 32
    x = bits[:nbits]
    t = np.arange(s, s + len(x), dtype=np.float64) / FS_RF
    z = x * np.exp(-2j * np.pi * fc * t).astype(np.complex64)
    del bits, x
    y = signal.sosfilt(SOS, z)[::100]  # 200 MS/s -> 2 MS/s
    return signal.resample_poly(y, 1, 40, window=("kaiser", 8.6)).astype(np.complex128)


def metrics(y, fs=50000.0):
    f, p = signal.welch(y, fs=fs, nperseg=8192, noverlap=4096,
                        window="blackmanharris", return_onesided=False,
                        detrend=False)
    df = f[1] - f[0]
    bp = lambda a, b: float(p[(f >= a) & (f < b)].sum() * df)
    usb = bp(100, 5000)
    lsb = bp(-5000, -100)
    car = bp(-30, 30)
    oob = bp(5500, 20000) + bp(-20000, -5500)
    return {
        "side_db": 10 * np.log10(usb / lsb),
        "carrier_db": 10 * np.log10(car / usb),
        "oob_db": 10 * np.log10(oob / usb),
        "usb_db": 10 * np.log10(usb),
        "rms": float(np.sqrt(np.mean(abs(y) ** 2))),
    }


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("rf_file")
    ap.add_argument("--start", type=float, default=0.15, help="window start (s)")
    ap.add_argument("--duration", type=float, default=0.35,
                    help="window duration (s)")
    ap.add_argument("--fc", type=float, default=84999824.0,
                    help="digital RF carrier (Hz)")
    args = ap.parse_args()
    m = metrics(load_bb(args.rf_file, args.fc, args.start, args.duration))
    print(f"window {args.start:.3f}-{args.start + args.duration:.3f} s: "
          f"opposite sideband {m['side_db']:.1f} dB below desired, "
          f"carrier {m['carrier_db']:.1f} dBc, "
          f"5.5-20 kHz {m['oob_db']:.1f} dB relative, "
          f"desired {m['usb_db']:.1f} dB, RMS {m['rms']:.4f}")


if __name__ == "__main__":
    main()
