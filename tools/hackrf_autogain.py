#!/usr/bin/env python3
"""HackRF autogain with a hard ADC ceiling.

Seed LNA/VGA, probe a short capture, climb LNA then VGA until any I or Q
sample reaches ADC_CEIL, then back off one step.  The default ceiling is
120 (of 127) and the default clip stop is 0%, so the selected gain has no
sample at or above the ceiling.  Rail counts (|I| or |Q| >= 127) are printed
for verification.

Usage: hackrf_autogain.py <rx_hz> [sample_rate] [rx_offset_hz]
The transmitter must already be on; this only measures the receiver.
"""
import os
import subprocess
import sys
import tempfile

import numpy as np

CLIP_STOP = float(os.environ.get("CLIP_STOP", "0"))
ADC_CEIL = int(os.environ.get("ADC_CEIL", "120"))
ADC_RAIL = 127
PROBE_DUR = float(os.environ.get("PROBE_DUR", "0.2"))
SEED_LNA = int(os.environ.get("SEED_LNA", "24"))
SEED_VGA = int(os.environ.get("SEED_VGA", "24"))
LNA_LO, LNA_HI, LNA_STEP = 0, 40, 8
VGA_LO, VGA_HI, VGA_STEP = 0, 62, 2
AMP = int(os.environ.get("AMP", "0"))
BBW = int(os.environ.get("BBW", "0"))
BAUD = float(os.environ.get("BAUD", "3000"))
BBW_TABLE = [1750000, 2500000, 3500000, 5000000, 5500000, 6000000,
             7000000, 8000000, 9000000, 10000000, 12000000, 14000000,
             15000000, 20000000, 24000000, 28000000]
if BBW <= 0:
    _target = max(1750000.0, 2.0 * BAUD)
    BBW = next((b for b in BBW_TABLE if b >= _target), BBW_TABLE[-1])


def clamp_gain(lna, vga):
    lna = max(LNA_LO, min(LNA_HI, (int(lna) // LNA_STEP) * LNA_STEP))
    vga = max(VGA_LO, min(VGA_HI, (int(vga) // VGA_STEP) * VGA_STEP))
    return lna, vga


def probe(lna, vga, rx_hz, sr, dur=None):
    if dur is None:
        dur = PROBE_DUR
    n = max(64000, int(sr * dur))
    fd, path = tempfile.mkstemp(prefix="ag_", suffix=".iq", dir="/tmp")
    os.close(fd)
    try:
        cmd = ["hackrf_transfer", "-r", path, "-f", str(rx_hz),
               "-s", str(int(sr)), "-n", str(n), "-l", str(lna),
               "-g", str(vga), "-b", str(BBW), "-a", str(AMP)]
        subprocess.run(cmd, stdout=subprocess.DEVNULL,
                       stderr=subprocess.DEVNULL, timeout=5.0)
        raw = np.fromfile(path, dtype=np.int8)
        if len(raw) < 4:
            return 100.0, 127, 100.0
        i = raw[0::2].astype(np.int16)
        q = raw[1::2].astype(np.int16)
        ai = np.abs(i)
        aq = np.abs(q)
        peak = int(max(ai.max(), aq.max()))
        clip = float(np.mean((ai >= ADC_CEIL) | (aq >= ADC_CEIL)) * 100.0)
        rail = float(np.mean((ai >= ADC_RAIL) | (aq >= ADC_RAIL)) * 100.0)
        return clip, peak, rail
    finally:
        try:
            os.remove(path)
        except OSError:
            pass


def main():
    rx_hz = int(float(sys.argv[1]))
    sr = float(sys.argv[2]) if len(sys.argv) > 2 else 4e6
    offset = int(float(sys.argv[3])) if len(sys.argv) > 3 else 250000
    rx_hz += offset  # capture centre sits offset above the carrier

    # LNA first: start at 0, climb LNA to max with VGA still 0.  Only
    # once LNA is maxed do we spend VGA gain.  This keeps the noise
    # figure as low as possible for the selected input level.
    lna, vga = 0, 0
    clip, peak, rail = probe(lna, vga, rx_hz, sr)
    print("autogain seed lna=%d vga=%d clip=%.2f%% peak=%d rail=%.2f%%" %
          (lna, vga, clip, peak, rail), flush=True)

    while clip <= CLIP_STOP and lna < LNA_HI:
        lna = clamp_gain(lna + LNA_STEP, 0)[0]
        clip, peak, rail = probe(lna, vga, rx_hz, sr)
        print("  climb LNA lna=%d vga=%d clip=%.2f%% peak=%d rail=%.2f%%" %
              (lna, vga, clip, peak, rail), flush=True)
        if clip > CLIP_STOP:
            lna = clamp_gain(lna - LNA_STEP, 0)[0]
            clip, peak, rail = probe(lna, vga, rx_hz, sr)
            print("  back LNA lna=%d vga=%d clip=%.2f%% peak=%d rail=%.2f%%" %
                  (lna, vga, clip, peak, rail), flush=True)
            break

    if clip <= CLIP_STOP and lna >= LNA_HI:
        while clip <= CLIP_STOP and vga < VGA_HI:
            vga = clamp_gain(lna, vga + VGA_STEP)[1]
            clip, peak, rail = probe(lna, vga, rx_hz, sr)
            print("  climb VGA lna=%d vga=%d clip=%.2f%% peak=%d rail=%.2f%%" %
                  (lna, vga, clip, peak, rail), flush=True)
            if clip > CLIP_STOP:
                vga = clamp_gain(lna, vga - VGA_STEP)[1]
                clip, peak, rail = probe(lna, vga, rx_hz, sr)
                print("  back VGA lna=%d vga=%d clip=%.2f%% peak=%d rail=%.2f%%" %
                      (lna, vga, clip, peak, rail), flush=True)
                break

    print("autogain -> lna=%d vga=%d clip=%.2f%% peak=%d rail=%.2f%%" %
          (lna, vga, clip, peak, rail))
    return 0


if __name__ == "__main__":
    sys.exit(main())
