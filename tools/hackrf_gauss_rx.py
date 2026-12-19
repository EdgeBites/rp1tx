#!/usr/bin/env python3
"""Gaussian OOK/AM data receiver for the RP1 PIO transmitter.

The transmitter gates a clean PIO carrier with a unipolar PDM stream whose
density is the Gaussian-shaped envelope.  The receiver:

  1. mixes the actual PIO carrier (not the nominal 250 kHz offset) to DC,
  2. low-pass filters and decimates the complex baseband,
  3. takes the envelope (the PDM density),
  4. applies the same Gaussian matched filter as the transmitter,
  5. scans symbol timing and the rpptx2 preamble/CRC frame.

The PIO carrier is f = pio_clock / (2 * div) with div quantised to 1/256,
so at 75 MHz it is about 75.073 MHz, not 75.000 MHz.  Using the nominal
250 kHz offset leaves a ~70 kHz error and closes the Gaussian eye; this
tool computes the real carrier from the divider.

The low-pass cutoff, decimation rate and burst block scale with baud/BT so
the same tool can scan from a few kbit/s to the capture-rate limit.

Usage:
  hackrf_gauss_rx.py cap.iq 4000000 --baud 4000 --bt 0.5
  hackrf_gauss_rx.py --freq 75000000 --capture 0.5 --baud 4000 --bt 0.5
  hackrf_gauss_rx.py cap.iq 4000000 --freq 75000000 --baud 100000 --bt 1.0 --bw99
"""
import argparse
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "rpptx2"))
sys.path.insert(0, HERE)
from hackrf_ssb_fsk_v2_rx import (autogain, capture_iq, pick_bbw,
                                  DEFAULT_BBW, decode_frame, find_packets,
                                  order_packets, MODE_BPF, PRE_BITS,
                                  PREAMBLE, MAGIC, crc16)  # noqa: E402

try:
    from scipy.signal import fftconvolve as _fftconv
except Exception:  # pragma: no cover
    _fftconv = None

FS_DEFAULT = 4e6
TARGET_FS = 40000.0
RX_OFFSET = 250000.0


def pio_carrier(f_c, pio_clock=200e6):
    """Actual carrier of the two-instruction PIO square-wave program."""
    div = int(round(pio_clock / (2.0 * f_c) * 256.0))
    if div < 1:
        div = 1
    return pio_clock / (2.0 * div / 256.0)


def auto_frontend(baud, bt, fs):
    """Choose low-pass cutoff and decimated rate for this baud/BT."""
    lp = max(12000.0, 3.0 * bt * baud)
    lp = min(lp, 0.45 * fs)
    target = min(fs, max(TARGET_FS, 4.0 * lp))
    return lp, target


def load_iq(path):
    raw = np.fromfile(path, dtype=np.int8)
    raw = raw[:len(raw) // 2 * 2].reshape(-1, 2)
    iq = np.empty(len(raw), dtype=np.complex64)
    iq.real = raw[:, 0]
    iq.imag = raw[:, 1]
    return iq, raw


def fir_lowpass(x, fs, cutoff):
    taps = 513 if fs <= 4e6 else 257
    n = np.arange(taps) - (taps - 1) / 2.0
    h = np.sinc(2.0 * cutoff / fs * n) * np.kaiser(taps, 10.0)
    h /= h.sum()
    if _fftconv is not None and len(x) > 200000:
        return _fftconv(x, h, mode="same")
    return np.convolve(x, h, mode="same")


def gauss_kernel(fsd, baud, bt):
    sigma = (np.sqrt(np.log(2.0)) /
             (np.sqrt(2.0) * np.pi * bt * baud)) * fsd
    half = max(1, int(4.0 * sigma))
    j = np.arange(-half, half + 1)
    ker = np.exp(-0.5 * (j / sigma) ** 2)
    return ker / ker.sum()


def burst_bounds(iq, fs, baud):
    """Coarse burst location from the raw IQ power; block scales with baud."""
    blk_s = min(0.01, max(0.00002, 100.0 / max(1.0, baud)))
    p = np.abs(iq) ** 2
    blk = max(1, int(blk_s * fs))
    prof = np.array([p[i:i + blk].mean()
                     for i in range(0, len(p) - blk, blk)])
    med = float(np.median(prof))
    hi = float(prof.max())
    on = np.where(prof > max(med + 0.5 * (hi - med), 0.5 * hi))[0]
    if len(on) == 0:
        return 0, len(iq), blk
    return int(on[0] * blk), int((on[-1] + 1) * blk), blk


def gauss_env(path, fs, baud, bt, carrier, target_fs=None, lp_cutoff=None):
    """Return (envelope, fsd, burst_start, burst_stop, block) for a capture."""
    iq, raw = load_iq(path)
    adc_max = int(np.abs(raw.astype(np.int16)).max()) if len(raw) else 0
    mag = np.hypot(raw[:, 0].astype(np.float32),
                   raw[:, 1].astype(np.float32))
    clip = 100.0 * float(np.mean(mag >= 0.9 * 127.0))
    del raw, mag
    print("rx adc max %d  clip %.3f%%" % (adc_max, clip))

    if lp_cutoff is None or target_fs is None:
        lp_auto, tgt_auto = auto_frontend(baud, bt, fs)
        lp_cutoff = lp_auto if lp_cutoff is None else lp_cutoff
        target_fs = tgt_auto if target_fs is None else target_fs
    print("lp %.0f Hz  target fs %.0f Hz" % (lp_cutoff, target_fs))

    b0, b1, blk = burst_bounds(iq, fs, baud)
    print("burst %.2f..%.2f s" % (b0 / fs, b1 / fs))
    margin = int(0.002 * fs) + 1
    start = max(0, b0 - margin)
    stop = min(len(iq), b1 + margin)
    seg = iq[start:stop]
    n = np.arange(start, stop)
    seg *= np.exp(-2j * np.pi * carrier * n / fs).astype(np.complex64)
    seg = fir_lowpass(seg, fs, lp_cutoff)
    del iq, n
    dec = max(1, int(round(fs / target_fs)))
    fsd = fs / dec
    env = np.abs(seg[::dec]).astype(np.float32)
    env = np.convolve(env, gauss_kernel(fsd, baud, bt), mode="same")
    b0r = max(0, (b0 - start) // dec)
    b1r = min(len(env), (b1 - start) // dec)
    return env, fsd, b0r, b1r, max(1, blk // dec)


def two_means(x, iters=20):
    """Midpoint of the 0/1 cluster means, robust to leading silence."""
    lo, hi = np.percentile(x, [10.0, 90.0])
    for _ in range(iters):
        thr = 0.5 * (lo + hi)
        a = x[x <= thr]
        b = x[x > thr]
        if len(a) == 0 or len(b) == 0:
            break
        lo, hi = float(a.mean()), float(b.mean())
    return 0.5 * (lo + hi)


def occupied_bw(env, fsd, frac=0.99):
    """BW99 and -40 dB modulation bandwidth from the burst envelope."""
    x = env - env.mean()
    if len(x) < 64:
        return 0.0, 0.0
    sp = np.abs(np.fft.rfft(x * np.hanning(len(x)))) ** 2
    f = np.fft.rfftfreq(len(x), 1.0 / fsd)
    c = np.cumsum(sp)
    if c[-1] <= 0.0:
        return 0.0, 0.0
    i99 = int(np.searchsorted(c, frac * c[-1]))
    bw99 = 2.0 * f[min(i99, len(f) - 1)]
    idx = np.where(sp >= sp.max() * 1e-4)[0]
    bw40 = 2.0 * f[idx[-1]] if len(idx) else 0.0
    return float(bw99), float(bw40)


_PRE_PAT = (2.0 * PRE_BITS.astype(np.float32) - 1.0)
_PRE_K = np.arange(32) + 0.5


def preamble_timing(seg, sps0, span, top=3):
    """Locate the AA55 preamble by energy-gated cosine correlation.

    The gate keeps silence from winning: a 32-symbol window must carry a
    useful fraction of the burst peak before its correlation is considered.
    """
    last = len(seg) - int(32.0 * sps0 * (1.0 + span)) - 1
    if last < 1:
        return []
    offs = np.arange(0.0, float(last), 1.0)
    peak = float(seg.max()) if len(seg) else 0.0
    hits = []
    for scale in np.arange(1.0 - span, 1.0 + span + 1e-9, 0.001):
        sps = sps0 * scale
        idx = (offs[:, None] + _PRE_K[None, :] * sps).astype(np.int64)
        s = seg[idx]
        energy = s.mean(axis=1)
        s = s - energy[:, None]
        num = s @ _PRE_PAT
        den = np.sqrt(np.einsum("ij,ij->i", s, s)) + 1e-9
        corr = num / (den * np.sqrt(32.0))
        corr[energy < 0.15 * peak] = -1.0
        j = int(np.argmax(corr))
        hits.append((float(corr[j]), float(offs[j]), float(scale)))
    hits.sort(reverse=True)
    out = []
    for h in hits:
        if h[0] <= 0.0:
            continue
        if all(abs(h[1] - o[1]) > 8.0 for o in out):
            out.append(h)
        if len(out) >= top:
            break
    return out


def eye_snr(sub, res):
    """Eye SNR at the slicer: level separation over RMS level spread."""
    mode_idx, K, seq, payload, scale, off, sps = res
    wire = bytearray(PREAMBLE + MAGIC +
                     bytes([(mode_idx & 0x0F) | ((K & 0x0F) << 4), seq]) +
                     payload)
    wire += crc16(bytes(wire)).to_bytes(2, "big")
    bits = np.unpackbits(np.frombuffer(bytes(wire), dtype=np.uint8))
    idx = (off + (np.arange(len(bits)) + 0.5) * sps).astype(np.int64)
    if idx[0] < 0 or idx[-1] >= len(sub):
        return None
    s = sub[idx].astype(np.float64)
    z = s[bits == 0]
    o = s[bits == 1]
    if len(z) < 8 or len(o) < 8:
        return None
    m0, m1 = float(z.mean()), float(o.mean())
    sd = float(np.sqrt(0.5 * (z.var() + o.var())))
    if m1 <= m0 or sd <= 0.0:
        return None
    return (20.0 * np.log10((m1 - m0) / sd), m0, m1,
            float(z.std()), float(o.std()))


def decode(env, fsd, baud, b0, b1, blk, thr=None, scale_span=None,
           force_lowrate=False):
    """Centre on the burst and scan a wide timing window."""
    b1 = min(b1, len(env))
    lo, hi = np.percentile(env[b0:b1], [5.0, 95.0])
    base = two_means(env[b0:b1])
    print("burst %.2f..%.2f s  levels %.2f/%.2f thr %.2f" % (
        b0 / fsd, b1 / fsd, lo, hi, base))
    start = max(0, b0 - blk)
    stop = min(len(env), b1 + blk)
    sps0 = fsd / baud
    if scale_span is None:
        scale_span = 0.02 if baud <= 200000 else 0.05

    if baud > 200000 and not force_lowrate:
        # Find the preamble once, then spend the threshold scan only there.
        seg = env[start:stop]
        span = min(0.05, max(0.006, scale_span))
        hits = preamble_timing(seg, sps0, span)
        if hits:
            print("preamble %.3f at %.1f  scale %.3f" % hits[0])
        for _, off, scale in hits[:2]:
            a = max(0, int(off) - 8)
            sub = seg[a:]
            nmax = int((len(seg) - off) / sps0) - 1
            if nmax < 64:
                continue
            vals = seg[(off + (np.arange(nmax) + 0.5) * sps0).astype(np.int64)]
            smooth = np.convolve(vals, np.ones(16) / 16.0, mode="same")
            floor = 0.25 * float(np.percentile(vals, 95.0))
            active = np.where(smooth > floor)[0]
            if len(active):
                vals = vals[:int(active[-1]) + 1]
            vlo, vhi = np.percentile(vals, [5.0, 95.0])
            if thr is not None:
                cands = [thr]
            elif vhi > vlo:
                cands = [vlo + f * (vhi - vlo)
                         for f in np.arange(0.30, 0.701, 0.01)]
            else:
                cands = [base]
            for t in cands:
                res = decode_frame(sub - t, sps0 * scale, baud,
                                   search_bits=4.0, scale_span=0.005)
                if res is not None:
                    if thr is None:
                        print("threshold %.2f" % t)
                    snr = eye_snr(sub, res)
                    if snr:
                        print("eye snr %.1f dB  levels %.1f/%.1f  "
                              "sd %.1f/%.1f" % snr)
                    return res, start + a
        # Fallback only when no credible preamble was located; a strong
        # preamble with no CRC-valid read is a corrupt or faded packet.
        if hits and hits[0][0] >= 0.5:
            return None, start
        search_bits = min(8192.0,
                          max(64.0, (stop - start) * baud / fsd + 32.0))
        span0 = hi - lo
        cands = [base, base + 0.05 * span0, base + 0.10 * span0]
        sseg = env[start:]
        for t in cands:
            res = decode_frame(sseg - t, sps0, baud, search_bits=search_bits,
                               scale_span=scale_span)
            if res is not None:
                if t != base:
                    print("threshold %.2f" % t)
                return res, start
        p, st = find_packets(sseg - base, sps0, 0.0, True)
        order = order_packets(p)
        if order:
            seq = sorted(order)[0]
            mode_idx, payload = p[seq]
            bpf = MODE_BPF.get(mode_idx, 1)
            print("fallback stats", st)
            return (mode_idx, len(payload) // bpf, seq, payload,
                    1.0, 0.0, sps0), start
        return None, start

    search_bits = min(8192.0,
                      max(64.0, (stop - start) * baud / fsd + 32.0))
    if thr is not None:
        cands = [thr]
    else:
        cands = [base + d for d in (0.0, -1.0, 1.0, -2.0, 2.0,
                                    -3.0, 3.0, -5.0, 5.0, -8.0)]
    sseg = env[start:]
    for t in cands:
        res = decode_frame(sseg - t, sps0, baud, search_bits=search_bits,
                           scale_span=scale_span)
        if res is not None:
            if t != base:
                print("threshold %.2f" % t)
            snr = eye_snr(sseg, res)
            if snr:
                print("eye snr %.1f dB  levels %.1f/%.1f  sd %.1f/%.1f"
                      % snr)
            return res, start
    p, st = find_packets(sseg - base, sps0, 0.0, True)
    order = order_packets(p)
    if order:
        seq = sorted(order)[0]
        mode_idx, payload = p[seq]
        bpf = MODE_BPF.get(mode_idx, 1)
        print("fallback stats", st)
        return (mode_idx, len(payload) // bpf, seq, payload,
                1.0, 0.0, sps0), start
    return None, start


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("path", nargs="?")
    ap.add_argument("fs", nargs="?", type=float, default=FS_DEFAULT)
    ap.add_argument("--baud", type=float, default=4000.0)
    ap.add_argument("--bt", type=float, default=0.5)
    ap.add_argument("--rx-offset", type=float, default=RX_OFFSET)
    ap.add_argument("--carrier", type=float,
                    help="baseband carrier offset in Hz (overrides divider)")
    ap.add_argument("--thr", type=float,
                    help="slicer threshold (default: two-means + small scan)")
    ap.add_argument("--pio-clock", type=float, default=200e6)
    ap.add_argument("--target-fs", type=float, default=None)
    ap.add_argument("--lp-cutoff", type=float, default=None)
    ap.add_argument("--scale-span", type=float, default=None)
    ap.add_argument("--lowrate", action="store_true",
                    help="force the low-rate threshold search above 200k")
    ap.add_argument("--bw99", action="store_true")
    ap.add_argument("--freq", type=float)
    ap.add_argument("--capture", type=float)
    ap.add_argument("--rate", type=float)
    ap.add_argument("--gain")
    ap.add_argument("--bbw", type=int, default=DEFAULT_BBW)
    ap.add_argument("--out", default="/tmp/gauss_capture.iq")
    args = ap.parse_args()

    if args.freq is not None and args.capture is not None:
        fs = args.rate if args.rate is not None else FS_DEFAULT
        bbw = args.bbw if args.bbw > 0 else pick_bbw(args.baud)
        if args.gain:
            lna, vga = (int(v) for v in args.gain.split(","))
        else:
            lna, vga = autogain(args.freq + args.rx_offset, fs, bbw)
        capture_iq(args.freq + args.rx_offset, args.capture, fs,
                   lna, vga, args.out, bbw)
        path = args.out
    else:
        path = args.path
        if not path:
            ap.print_help()
            return 1
        fs = args.fs

    if args.carrier is not None:
        carrier = args.carrier
    else:
        if args.freq is None:
            print("need --freq or --carrier", file=sys.stderr)
            return 1
        carrier = pio_carrier(args.freq, args.pio_clock) - \
            (args.freq + args.rx_offset)
    print("fs %.0f carrier %+0.1f Hz (nominal offset %+.0f)" % (
        fs, carrier, -args.rx_offset))

    env, fsd, b0, b1, blk = gauss_env(path, fs, args.baud, args.bt, carrier,
                                      args.target_fs, args.lp_cutoff)
    print("fsd %.0f sps %.2f" % (fsd, fsd / args.baud))
    if args.bw99:
        bw99, bw40 = occupied_bw(env[b0:b1], fsd)
        print("bw99 %.0f Hz  bw40 %.0f Hz" % (bw99, bw40))
    res, start = decode(env, fsd, args.baud, b0, b1, blk, args.thr,
                        args.scale_span, args.lowrate)
    if res is None:
        print("no packet locked")
        return 1
    mode_idx, K, seq, payload, scale, off, sps_used = res
    print("packet seq %d K %d mode %d len %d scale %.4f off %.1f sps %.2f" % (
        seq, K, mode_idx, len(payload), scale, off, sps_used))
    print("payload", payload.hex())
    return 0


if __name__ == "__main__":
    sys.exit(main())
