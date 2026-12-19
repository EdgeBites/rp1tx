#!/usr/bin/env python3
"""High-rate narrow-SSB GFSK decoder with a selectable front end.

Same rpptx2 frame and CRC check as tools/hackrf_ssb_fsk_v2_rx.py, but
the tone-energy detector can run at 48/96 kHz and use a window shorter
than the stock 0.65 symbol (which is floored at 8 samples at 16 kHz).
For the 5 kbit/s class link use:

  --target-fs 48000 --tone0 2000 --tone1 4000

Use --win-frac 0.6 with the 0.3 s lead and --win-frac 0.65 with the
0.1 s short lead.  Timing is scanned in 0.025-symbol steps;
the stock 0.1-symbol step can miss the header/CRC eye on short bursts.

The long tone-0 lead is used to acquire the common audio-frequency
offset automatically.  LSB captures therefore use the same positive
nominal tones as USB plus --lsb; no manual --shift is needed.  The old
signed-tone form (0/-2000 plus --shift) is still accepted, and --shift
is retained as a manual override.
"""
import argparse
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import hackrf_ssb_fsk_v2_rx as rx  # noqa: E402


def expected_tones(tone0, tone1, lsb):
    """Return the signed audio frequencies for bit 0 and bit 1.

    The preferred LSB form passes positive nominal tones (2000/4000)
    and maps them to the inverted channel (-2000/-4000).  The legacy
    form passes already-signed tones (0/-2000), which are kept as-is.
    """
    t0 = float(tone0)
    t1 = float(tone1)
    if lsb and t1 > t0:
        return -abs(t0), -abs(t1)
    return t0, t1


def acquire_shift(burst, fsd, tone0, search_hz=10000.0):
    """Estimate the common audio-frequency offset from the lead-in.

    The lead is a long unmodulated bit-0 tone, so its strongest spectral
    peak is the tone.  Parabolic interpolation gives sub-bin accuracy
    on the zero-padded FFT.  Returns the offset in Hz to subtract.
    """
    n = min(len(burst), max(512, int(0.5 * fsd)))
    seg = np.asarray(burst[:n], dtype=np.complex128)
    seg = seg - seg.mean()
    nfft = 1 << max(12, int(np.ceil(np.log2(len(seg) * 4.0))))
    spec = np.abs(np.fft.fft(seg * np.hanning(len(seg)), nfft)) ** 2
    freqs = np.fft.fftfreq(nfft, 1.0 / fsd)
    band = (freqs >= tone0 - search_hz) & (freqs <= tone0 + search_hz)
    idx = np.where(band)[0]
    if len(idx) == 0:
        return 0.0

    k = int(idx[np.argmax(spec[idx])])
    df = fsd / nfft
    frac = 0.0
    if 0 < k < nfft - 1:
        y0, y1, y2 = spec[k - 1], spec[k], spec[k + 1]
        den = y0 - 2.0 * y1 + y2
        if abs(den) > 1e-20:
            frac = 0.5 * (y0 - y2) / den
    return float(freqs[k] + frac * df) - tone0


def decode_frame_fine(env, sps0, bit_rate, search_bits=48.0,
                      scale_span=0.02):
    """Same rpptx2 search as rx.decode_frame, with a finer timing step.

    The stock 0.1-symbol offset step can land between the best sampling
    instant and produce a one-bit header/CRC error.  A 0.025-symbol step
    costs about 4x the scan time and recovers short-lead bursts.
    """
    n = len(env)
    scales = np.arange(1.0 - scale_span, 1.0 + scale_span + 1e-9, 0.0005)
    for scale in scales:
        sps = sps0 * scale
        step = max(0.25, 0.025 * sps)
        for off in np.arange(0.0, search_bits * sps, step):
            idx = (off + (np.arange(32) + 0.5) * sps).astype(np.int64)
            if idx[-1] >= n:
                continue
            bits = (env[idx] > 0.0).astype(np.uint8)
            if int(np.sum(bits == rx.PRE_BITS)) < 30:
                continue
            idx = (off + (np.arange(64) + 0.5) * sps).astype(np.int64)
            if idx[-1] >= n:
                continue
            hdr = np.packbits((env[idx] > 0.0).astype(np.uint8)).tobytes()
            if hdr[0:4] != rx.PREAMBLE or hdr[4:6] != rx.MAGIC:
                continue
            h = hdr[6]
            mode_idx, K = h & 0x0F, (h >> 4) & 0x0F
            if mode_idx not in rx.MODE_BPF or K == 0:
                continue
            plen = K * rx.MODE_BPF[mode_idx]
            total = 8 + plen + 2
            idx = (off + (np.arange(total * 8) + 0.5) * sps).astype(np.int64)
            if idx[-1] >= n:
                continue
            raw = np.packbits((env[idx] > 0.0).astype(np.uint8)).tobytes()
            frame = raw[:total]
            want = int.from_bytes(frame[8 + plen:], "big")
            got = rx.crc16(frame[:8 + plen])
            if got == want:
                return (mode_idx, K, raw[7], frame[8:8 + plen],
                        float(scale), float(off), float(sps))
    return None


def decode(path, fs, bit_rate, rx_offset, target_fs, win_frac, tone0,
           tone1, lsb=False, search_frac=0.45, scale_span=0.02,
           fmt="int8", shift=0.0, freq_search=10000.0):
    if fmt == "cf32":
        iq = np.fromfile(path, dtype=np.complex64)
        print("cf32 samples %d" % len(iq))
    else:
        raw = np.fromfile(path, dtype=np.int8)
        raw = raw[:len(raw) // 2 * 2].reshape(-1, 2)
        ai = np.abs(raw.astype(np.int16))
        adc_max = int(ai.max()) if len(ai) else 0
        full = 100.0 * float(np.mean((ai[:, 0] >= 127) | (ai[:, 1] >= 127)))
        mag = np.hypot(raw[:, 0].astype(np.float32),
                       raw[:, 1].astype(np.float32))
        clip = 100.0 * float(np.mean(mag >= 0.9 * 127.0))
        print("rx adc max %d  clip %.3f%%  full-scale %.3f%%" %
              (adc_max, clip, full))
        iq = np.empty(len(raw), dtype=np.complex64)
        iq.real = raw[:, 0]
        iq.imag = raw[:, 1]
        del raw, ai, mag

    total_offset = rx_offset + shift
    b, dec = rx.mix_and_decimate(iq, fs, target_fs, total_offset)
    del iq
    fsd = fs / dec
    sps0 = fsd / bit_rate
    b = b - np.mean(b)
    if abs(shift) > 1e-9:
        print("frequency shift %+.1f Hz (in mixer, total %+.1f Hz)" % (
            shift, total_offset))

    power = np.abs(b) ** 2
    blk = max(1, int(0.01 * fsd))
    pw = np.array([power[i:i + blk].mean()
                   for i in range(0, len(power) - blk, blk)])
    i0, i1 = rx.burst_bounds(pw, 0.3)
    # Guard the end: the last frame can land in a block that is just
    # below the threshold.  Do not extend the start, because the lead
    # is long and moving bstart changes the bit-timing scan.
    bstart = i0 * blk
    bend = min(len(b), (i1 + 5) * blk)
    print("fs %.0f dec %d fsd %.2f sps %.2f burst %.3f..%.3f s" % (
        fs, dec, fsd, sps0, bstart / fsd, bend / fsd))

    burst = b[bstart:bend].astype(np.complex128)
    burst -= np.mean(burst)
    et0, et1 = expected_tones(tone0, tone1, lsb)
    fshift = acquire_shift(burst, fsd, et0, freq_search)
    if abs(fshift) > 0.5:
        nb = np.arange(len(burst))
        burst *= np.exp(-2j * np.pi * fshift * nb / fsd)
    print("tones %.1f / %.1f Hz (AFC %+.1f Hz)" % (
        et0 + fshift, et1 + fshift, fshift))

    n = np.arange(len(burst))
    win = max(2, int(sps0 * win_frac))
    e1 = rx.tone_energy(burst, n, fsd, et1, win)
    e0 = rx.tone_energy(burst, n, fsd, et0, win)
    env = ((e1 - e0) / (e1 + e0 + 1e-9)).astype(np.float32)

    search_bits = max(48.0, search_frac * bit_rate)
    res = decode_frame_fine(env, sps0, bit_rate, search_bits=search_bits,
                            scale_span=scale_span)
    if res is None:
        print("no packet locked")
        return 1
    mode_idx, K, seq, payload, scale, off, sps = res
    from voxdsp import MODE_NAME
    print("packet seq %d mode %s K %d len %d scale %.4f off %.1f sps %.2f" % (
        seq, MODE_NAME.get(mode_idx, mode_idx), K, len(payload), scale,
        off, sps))
    print("payload", payload.hex())
    return 0


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("path")
    ap.add_argument("fs", type=float)
    ap.add_argument("bit_rate", type=float)
    ap.add_argument("rx_offset", type=float, nargs="?", default=0.0)
    ap.add_argument("--target-fs", type=float, default=48000.0)
    ap.add_argument("--win-frac", type=float, default=0.6,
                    help="tone window as a symbol fraction; 0.65 for 0.1 s lead")
    ap.add_argument("--tone0", type=float, default=1000.0,
                    help="nominal bit-0 tone; for LSB pass positive values")
    ap.add_argument("--tone1", type=float, default=2500.0,
                    help="nominal bit-1 tone; for LSB pass positive values")
    ap.add_argument("--lsb", action="store_true")
    ap.add_argument("--search-frac", type=float, default=0.45)
    ap.add_argument("--scale-span", type=float, default=0.02)
    ap.add_argument("--format", choices=("int8", "cf32"), default="int8")
    ap.add_argument("--shift", type=float, default=0.0,
                    help="optional manual frequency shift, in Hz")
    ap.add_argument("--freq-search", type=float, default=10000.0,
                    help="automatic LO search range around tone0, in Hz")
    args = ap.parse_args()
    sys.path.insert(0, os.path.join(HERE, "rpptx2"))
    return decode(args.path, args.fs, args.bit_rate, args.rx_offset,
                  args.target_fs, args.win_frac, args.tone0, args.tone1,
                  args.lsb, args.search_frac, args.scale_span, args.format,
                  args.shift, args.freq_search)


if __name__ == "__main__":
    sys.exit(main())
