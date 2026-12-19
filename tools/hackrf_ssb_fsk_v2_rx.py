#!/usr/bin/env python3
"""Capture and/or decode an rpptx2-format FSK/SSB signal.

The transmitter sends the rpptx2 frame as SSB FSK (1000/1500 Hz audio).
The receiver tunes 250 kHz above the carrier (away from the HackRF DC
spike), estimates the two FSK tones from the burst, applies AFC, then
scans bit timing and baud scale until the rpptx2 preamble/magic/header
and CRC16 all check out.

Capture mode (4 MS/s, autogain: LNA 0->40 first, then VGA):
  hackrf_ssb_fsk_v2_rx.py --freq 13560000 --capture 8 --bit-rate 50

File mode:
  hackrf_ssb_fsk_v2_rx.py capture.iq [fs] [bit_rate] [rx_offset_hz]

Defaults: 4 MS/s in capture mode and file mode, rx offset 250 kHz
in capture mode (pass 250000 explicitly in file mode for offset captures).
"""
import argparse
import os
import subprocess
import sys
import tempfile
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "rpptx2"))
from voxdsp import (PREAMBLE, MAGIC, MODE_BPF, crc16, PRE_BITS,
                    find_packets, order_packets, MODE_NAME)  # noqa: E402

TARGET_FS = 16000.0
BBW_TABLE = [1750000, 2500000, 3500000, 5000000, 5500000, 6000000,
             7000000, 8000000, 9000000, 10000000, 12000000, 14000000,
             15000000, 20000000, 24000000, 28000000]
DEFAULT_BBW = 0


def pick_bbw(rate):
    target = max(1750000.0, 2.0 * float(rate))
    for bw in BBW_TABLE:
        if bw >= target:
            return bw
    return BBW_TABLE[-1]
CLIP_STOP = 1.0
LNA_LO, LNA_HI, LNA_STEP = 0, 40, 8
VGA_LO, VGA_HI, VGA_STEP = 0, 62, 2


def burst_bounds(power, frac=0.5):
    lo = np.percentile(power, 20)
    hi = np.percentile(power, 98)
    thr = lo + frac * (hi - lo)
    on = np.where(power > thr)[0]
    if len(on) == 0:
        return 0, len(power)
    return int(on[0]), int(on[-1]) + 1


def estimate_tones(b, fsd, lsb=False, tone0=1000.0, tone1=2500.0):
    """Acquire the bit-0 tone from the 0.5 s lead, derive bit-1 by spacing."""
    spacing = float(tone1) - float(tone0)
    z = np.asarray(b)
    lead = z[:min(len(z), max(64, int(0.5 * fsd)))]
    if len(lead) > 32:
        d = np.angle(lead[1:] * np.conj(lead[:-1])) * (fsd / (2.0 * np.pi))
        d = d[(d > -8000.0) & (d < 8000.0)]
        if len(d) > 200:
            bins = np.arange(-8000.0, 8001.0, 10.0)
            h, edges = np.histogram(d, bins=bins)
            f0 = float(edges[int(np.argmax(h))] + 5.0)
            flo, fhi = (f0 - spacing, f0) if lsb else (f0, f0 + spacing)
            for _ in range(4):
                m = np.abs(d - flo) < 60.0
                if m.sum() > 10:
                    flo = float(d[m].mean())
                m = np.abs(d - fhi) < 60.0
                if m.sum() > 10:
                    fhi = float(d[m].mean())
            return flo, fhi

    # Fallback: averaged spectrum peaks over the whole burst.
    win = min(len(b), int(fsd))
    if win < 64:
        return (tone0 - spacing, tone0) if lsb else (tone0, tone0 + spacing)
    acc = None
    for start in range(0, len(b) - win + 1, win):
        seg = b[start:start + win]
        seg = seg - seg.mean()
        p = np.abs(np.fft.fft(seg * np.hanning(len(seg))))
        acc = p if acc is None else acc + p
    if acc is None:
        return (tone0 - spacing, tone0) if lsb else (tone0, tone0 + spacing)
    f = np.fft.fftfreq(win, 1.0 / fsd)
    band = (f > 150) & (f < max(2500.0, float(tone1) + 500.0))
    idx = np.where(band)[0]
    if len(idx) == 0:
        return (tone0 - spacing, tone0) if lsb else (tone0, tone0 + spacing)
    order = idx[np.argsort(acc[idx])][::-1]
    f1 = float(f[order[0]])
    f2 = None
    for k in order[1:]:
        if abs(f[k] - f1) > 200:
            f2 = float(f[k])
            break
    if f2 is None:
        f2 = f1 + spacing
    return float(min(f1, f2)), float(max(f1, f2))


def tone_energy(b, n, fsd, freq, win):
    z = b * np.exp(-2j * np.pi * freq * n / fsd)
    cs = np.concatenate(([0j], np.cumsum(z)))
    lp = np.empty_like(z)
    lp[win - 1:] = (cs[win:] - cs[:len(cs) - win]) / win
    lp[:win - 1] = lp[win - 1]
    return np.abs(lp) ** 2


def decode_frame(env, sps0, bit_rate, search_bits=48.0, scale_span=0.02):
    """Scan start/sps around the burst for a valid rpptx2 frame."""
    n = len(env)
    scales = np.arange(1.0 - scale_span, 1.0 + scale_span + 1e-9, 0.0005)
    for scale in scales:
        sps = sps0 * scale
        step = max(0.5, 0.1 * sps)
        for off in np.arange(0.0, search_bits * sps, step):
            idx = (off + (np.arange(32) + 0.5) * sps).astype(np.int64)
            if idx[-1] >= n:
                continue
            bits = (env[idx] > 0.0).astype(np.uint8)
            if int(np.sum(bits == PRE_BITS)) < 30:
                continue
            idx = (off + (np.arange(64) + 0.5) * sps).astype(np.int64)
            if idx[-1] >= n:
                continue
            hdr = np.packbits((env[idx] > 0.0).astype(np.uint8)).tobytes()
            if hdr[0:4] != PREAMBLE or hdr[4:6] != MAGIC:
                continue
            h = hdr[6]
            mode_idx, K = h & 0x0F, (h >> 4) & 0x0F
            if mode_idx not in MODE_BPF or K == 0:
                continue
            plen = K * MODE_BPF[mode_idx]
            total = 8 + plen + 2
            idx = (off + (np.arange(total * 8) + 0.5) * sps).astype(np.int64)
            if idx[-1] >= n:
                continue
            raw = np.packbits((env[idx] > 0.0).astype(np.uint8)).tobytes()
            frame = raw[:total]
            want = int.from_bytes(frame[8 + plen:], "big")
            got = crc16(frame[:8 + plen])
            if got == want:
                return (mode_idx, K, raw[7], frame[8:8 + plen],
                        float(scale), float(off), float(sps))
    return None


def mix_and_decimate(iq, fs, target_fs, rx_offset):
    """Mix the 250 kHz offset out, then boxcar-decimate to target_fs."""
    dec = max(1, int(round(fs / target_fs)))
    n_out = len(iq) // dec
    out = np.empty(n_out, dtype=np.complex64)
    chunk = 4096
    for start in range(0, n_out, chunk):
        stop = min(n_out, start + chunk)
        i0 = start * dec
        i1 = stop * dec
        seg = iq[i0:i1].astype(np.complex64)
        if abs(rx_offset) > 1e-9:
            n = np.arange(i0, i1, dtype=np.float64)
            ph = np.exp(2j * np.pi * rx_offset * n / fs).astype(np.complex64)
            seg *= ph
        out[start:stop] = seg.reshape(-1, dec).mean(axis=1)
    return out, dec


def decode_file(path, fs, bit_rate, rx_offset, lsb=False, tone0=1000.0,
                tone1=2500.0):
    raw = np.fromfile(path, dtype=np.int8)
    raw = raw[:len(raw) // 2 * 2].reshape(-1, 2)
    ai = np.abs(raw.astype(np.int16))
    adc_max = int(ai.max()) if len(ai) else 0
    full = 100.0 * float(np.mean((ai[:, 0] >= 127) | (ai[:, 1] >= 127)))
    mag = np.hypot(raw[:, 0].astype(np.float32),
                   raw[:, 1].astype(np.float32))
    clip = 100.0 * float(np.mean(mag >= 0.9 * 127.0))
    print("rx adc max %d  clip %.3f%% (mag>=114)  full-scale %.3f%%" % (
        adc_max, clip, full))
    iq = np.empty(len(raw), dtype=np.complex64)
    iq.real = raw[:, 0]
    iq.imag = raw[:, 1]
    del raw, ai, mag

    b, dec = mix_and_decimate(iq, fs, TARGET_FS, rx_offset)
    del iq
    fsd = fs / dec
    sps0 = fsd / bit_rate
    b = b - np.mean(b)

    power = np.abs(b) ** 2
    blk = max(1, int(0.01 * fsd))
    pw = np.array([power[i:i + blk].mean()
                   for i in range(0, len(power) - blk, blk)])
    i0, i1 = burst_bounds(pw, 0.3)
    bstart = i0 * blk
    bend = min(len(b), i1 * blk)
    print("fs %.0f dec %d fsd %.0f sps %.1f rx_offset %+.0f burst %.2f..%.2f s" % (
        fs, dec, fsd, sps0, rx_offset, bstart / fsd, bend / fsd))

    burst = b[bstart:bend].astype(np.complex128)
    burst -= np.mean(burst)
    flo, fhi = estimate_tones(burst, fsd, lsb, tone0, tone1)
    fshift = 0.5 * (flo + fhi) - 0.5 * (float(tone0) + float(tone1))
    if abs(fshift) > 1.0:
        nall = np.arange(len(b))
        b = b * np.exp(-2j * np.pi * fshift * nall / fsd)
        flo -= fshift
        fhi -= fshift
    print("tones %.1f / %.1f Hz (AFC %+.1f Hz)" % (flo, fhi, fshift))

    n = np.arange(len(b))
    win = max(8, int(sps0 * 0.65))
    env = (tone_energy(b, n, fsd, fhi, win) -
           tone_energy(b, n, fsd, flo, win))
    norm = tone_energy(b, n, fsd, fhi, win) + tone_energy(b, n, fsd, flo, win)
    env = (env / (norm + 1e-9)).astype(np.float32)
    if lsb:
        env = -env
    env = env[bstart:]

    res = decode_frame(env, sps0, bit_rate,
                       search_bits=max(48.0, 0.7 * bit_rate))
    if res is None:
        print("no packet locked; trying voxdsp.find_packets fallback")
        p, st = find_packets(env, sps0, 0.0, True)
        print("stats", st)
        order = order_packets(p)
        for seq in order:
            mode_idx, payload = p[seq]
            print("seq %d mode %s len %d payload %s" % (
                seq, MODE_NAME.get(mode_idx, mode_idx), len(payload),
                payload.hex()))
        return 1 if not order else 0

    mode_idx, K, seq, payload, scale, off, sps = res
    print("packet seq %d mode %s K %d len %d scale %.4f sps %.2f" % (
        seq, MODE_NAME.get(mode_idx, mode_idx), K, len(payload), scale, sps))
    print("payload", payload.hex())
    return 0


def probe_gain(lna, vga, rx_hz, fs, dur=0.2, bbw=DEFAULT_BBW):
    if bbw <= 0:
        bbw = 1750000
    n = max(64000, int(fs * dur))
    fd, path = tempfile.mkstemp(prefix="ag_", suffix=".iq", dir="/tmp")
    os.close(fd)
    try:
        cmd = ["hackrf_transfer", "-r", path, "-f", str(int(rx_hz)),
               "-s", str(int(fs)), "-n", str(n), "-l", str(lna),
               "-g", str(vga), "-b", str(int(bbw)), "-a", "0"]
        subprocess.run(cmd, stdout=subprocess.DEVNULL,
                       stderr=subprocess.DEVNULL, timeout=5.0)
        raw = np.fromfile(path, dtype=np.int8)
        if len(raw) < 4:
            return 100.0, 127.0
        i = raw[0::2].astype(np.float32)
        q = raw[1::2].astype(np.float32)
        mag = np.hypot(i, q)
        clip = float(np.mean(mag >= 0.9 * 127.0) * 100.0)
        p99 = float(np.percentile(mag, 99))
        return clip, p99
    finally:
        try:
            os.remove(path)
        except OSError:
            pass


def autogain(rx_hz, fs, bbw=DEFAULT_BBW):
    """LNA 0->40 first; only then spend VGA."""
    if bbw <= 0:
        bbw = 1750000
    lna, vga = LNA_LO, VGA_LO
    clip, p99 = probe_gain(lna, vga, rx_hz, fs, bbw=bbw)
    print("autogain seed lna=%d vga=%d clip=%.2f%% peak=%.0f" %
          (lna, vga, clip, p99), flush=True)

    while clip <= CLIP_STOP and lna < LNA_HI:
        lna = min(LNA_HI, lna + LNA_STEP)
        clip, p99 = probe_gain(lna, vga, rx_hz, fs, bbw=bbw)
        print("  climb LNA lna=%d vga=%d clip=%.2f%% peak=%.0f" %
              (lna, vga, clip, p99), flush=True)
        if clip > CLIP_STOP:
            lna = max(LNA_LO, lna - LNA_STEP)
            clip, p99 = probe_gain(lna, vga, rx_hz, fs, bbw=bbw)
            print("  back LNA lna=%d vga=%d clip=%.2f%% peak=%.0f" %
                  (lna, vga, clip, p99), flush=True)
            break

    if clip <= CLIP_STOP and lna >= LNA_HI:
        while clip <= CLIP_STOP and vga < VGA_HI:
            vga = min(VGA_HI, vga + VGA_STEP)
            clip, p99 = probe_gain(lna, vga, rx_hz, fs, bbw=bbw)
            print("  climb VGA lna=%d vga=%d clip=%.2f%% peak=%.0f" %
                  (lna, vga, clip, p99), flush=True)
            if clip > CLIP_STOP:
                vga = max(VGA_LO, vga - VGA_STEP)
                clip, p99 = probe_gain(lna, vga, rx_hz, fs, bbw=bbw)
                print("  back VGA lna=%d vga=%d clip=%.2f%% peak=%.0f" %
                      (lna, vga, clip, p99), flush=True)
                break

    print("autogain -> lna=%d vga=%d clip=%.2f%% peak=%.0f" %
          (lna, vga, clip, p99))
    return lna, vga


def capture_iq(freq, seconds, fs, lna, vga, out, bbw=DEFAULT_BBW):
    if bbw <= 0:
        bbw = 1750000
    n = int(seconds * fs)
    cmd = ["hackrf_transfer", "-r", out, "-f", str(int(freq)),
           "-s", str(int(fs)), "-n", str(n), "-l", str(lna),
           "-g", str(vga), "-b", str(int(bbw)), "-a", "0"]
    print("capture %s  %.1f s  %.0f MS/s  lna=%d vga=%d bbw=%.2f MHz" %
          (out, seconds, fs / 1e6, lna, vga, bbw / 1e6), flush=True)
    subprocess.run(cmd, check=True)


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("path", nargs="?", help="IQ file to decode")
    ap.add_argument("fs_pos", nargs="?", type=float, help="sample rate")
    ap.add_argument("bit_rate_pos", nargs="?", type=float, help="bit rate")
    ap.add_argument("rx_offset_pos", nargs="?", type=float, help="RX offset")
    ap.add_argument("--freq", type=float, help="carrier Hz (capture mode)")
    ap.add_argument("--capture", type=float, metavar="SEC",
                    help="capture this many seconds after autogain")
    ap.add_argument("--rate", type=float, help="sample rate (default 4 MS/s)")
    ap.add_argument("--bit-rate", type=float, dest="bit_rate",
                    help="bit rate (default 50)")
    ap.add_argument("--rx-offset", type=float, dest="rx_offset",
                    help="capture centre above carrier (default 250000)")
    ap.add_argument("--bbw", type=int, default=DEFAULT_BBW,
                    help="MAX2837 filter Hz (0 = auto from bit rate)")
    ap.add_argument("--gain", help="skip autogain, e.g. 40,20")
    ap.add_argument("--wait", type=float, default=0.0,
                    help="seconds to wait after autogain before capture")
    ap.add_argument("--out", default="/tmp/ssb_fsk_capture.iq",
                    help="capture output path")
    ap.add_argument("--lsb", action="store_true",
                    help="invert the FSK tone order for lower sideband")
    ap.add_argument("--tone0", type=float, default=1000.0,
                    help="FSK tone for bit 0 (default 1000 Hz)")
    ap.add_argument("--tone1", type=float, default=2500.0,
                    help="FSK tone for bit 1 (default 2500 Hz)")
    args = ap.parse_args()

    if args.freq is not None and args.capture is not None:
        bit_rate = args.bit_rate if args.bit_rate is not None else 50.0
        fs = args.rate if args.rate is not None else 4e6
        offset = args.rx_offset if args.rx_offset is not None else 250000.0
        bbw = args.bbw if args.bbw > 0 else pick_bbw(bit_rate)
        if args.gain:
            lna, vga = (int(v) for v in args.gain.split(","))
            print("gain override lna=%d vga=%d" % (lna, vga))
        else:
            lna, vga = autogain(args.freq + offset, fs, bbw)
        if args.wait > 0:
            time.sleep(args.wait)
        capture_iq(args.freq + offset, args.capture, fs, lna, vga, args.out,
                   bbw)
        return decode_file(args.out, fs, bit_rate, offset, args.lsb,
                           args.tone0, args.tone1)

    path = args.path
    if not path:
        ap.print_help()
        return 1
    fs = args.fs_pos if args.fs_pos is not None else (
        args.rate if args.rate is not None else 4e6)
    bit_rate = args.bit_rate_pos if args.bit_rate_pos is not None else (
        args.bit_rate if args.bit_rate is not None else 50.0)
    offset = args.rx_offset_pos if args.rx_offset_pos is not None else (
        args.rx_offset if args.rx_offset is not None else 0.0)
    return decode_file(path, fs, bit_rate, offset, args.lsb,
                       args.tone0, args.tone1)


if __name__ == "__main__":
    sys.exit(main())
