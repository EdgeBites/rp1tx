#!/usr/bin/env python3
"""AM/FM receiver for rp1tx am-pio/fm-pio.

Data:  --mod am|fm --baud 1000 [--thr HZ]
Voice: --mod am|fm --voice out.wav
Capture mode: --freq HZ --capture SEC --mod am|fm [--rate HZ]

HackRF capture defaults to 4 MS/s.  FM voice keeps a 1 MS/s discriminator
channel so +/-75 kHz WBFM deviation does not fold; the audio is then
resampled to 48 kHz.  FM data keeps the narrow 100 kS/s channel.
"""
import argparse
import os
import sys
import wave

import numpy as np
from scipy.signal import butter, medfilt, resample_poly, sosfiltfilt

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "rpptx2"))
sys.path.insert(0, HERE)
from voxdsp import make_env, find_packets, order_packets, MAX_BITS  # noqa: E402
from hackrf_ssb_fsk_v2_rx import (autogain, capture_iq, pick_bbw,
                                  DEFAULT_BBW)  # noqa: E402

TARGET_FS = 100000.0
FM_TARGET_FS = 1000000.0
AUDIO_FS = 48000.0


def demod(path, fs, mod, rx_offset, wide=False):
    raw = np.fromfile(path, dtype=np.int8)
    raw = raw[:len(raw) // 2 * 2].reshape(-1, 2)
    iq = np.empty(len(raw), dtype=np.complex64)
    iq.real = raw[:, 0]
    iq.imag = raw[:, 1]
    del raw
    n = np.arange(len(iq))
    iq *= np.exp(2j * np.pi * rx_offset * n / fs).astype(np.complex64)

    if mod == "am":
        # 50 us boxcar suppresses the LO at +rx_offset, then decimate.
        w = max(2, int(50e-6 * fs))
        step = max(1, int(round(fs / TARGET_FS)))
        nout = (len(iq) - w) // step
        cs = np.concatenate(([0j], np.cumsum(iq)))
        idx = np.arange(nout) * step
        b = (cs[idx + w] - cs[idx]) / w
        fsd = fs / step
        sig = np.abs(b)
        sig = sig - np.mean(sig)
        env = np.abs(b)
        on = np.flatnonzero(env > 0.5 * env.max())
        burst = (int(on[0]), int(on[-1] + 1)) if len(on) else (0, len(sig))
        return sig, fsd, burst

    if not wide:
        # NBFM data: 20 kHz low-pass, then decimate to 100 kS/s.  The
        # low-pass rejects the LO at +rx_offset; the old 50 us boxcar
        # left it only ~32 dB down and the discriminator wrapped.
        iq = sosfiltfilt(butter(6, 20000, fs=fs, output="sos"), iq)
        step = max(1, int(round(fs / TARGET_FS)))
        b = iq[::step]
        fsd = fs / step
        f_inst = np.angle(b[1:] * np.conj(b[:-1])) * (fsd / (2 * np.pi))
        env = np.abs(b)
        on = np.flatnonzero(env > 0.5 * env.max())
        burst = ((int(on[0]), int(min(on[-1] + 1, len(f_inst))))
                 if len(on) else (0, len(f_inst)))
        if len(on):
            f_inst -= np.median(f_inst[burst[0]:burst[1]])
        # Discriminator wraps at +/-50 kHz would dominate the envelope
        # threshold; a 21-sample median (0.21 ms) removes them and keeps
        # the 1 ms FSK bits.
        f_inst = medfilt(f_inst, 21)
        return f_inst, fsd, burst

    # FM voice: keep a 1 MS/s channel through the discriminator so +/-75 kHz
    # WBFM deviation does not fold.  resample_poly supplies the anti-alias
    # filter; the 200 kHz low-pass rejects the LO at +rx_offset before the
    # discriminator.  The old 50 us boxcar / 100 kS/s path was NBFM-only.
    decim = max(1, int(round(fs / FM_TARGET_FS)))
    b = resample_poly(iq, 1, decim).astype(np.complex64)
    fsd = fs / decim
    b = sosfiltfilt(butter(6, 200000, fs=fsd, output='sos'), b)
    f_inst = np.angle(b[1:] * np.conj(b[:-1])) * (fsd / (2 * np.pi))
    # Centre the burst on the residual carrier, not on the whole capture's
    # noise/LO median.
    env = np.abs(b)
    on = np.flatnonzero(env > 0.5 * env.max())
    if len(on) > 100:
        off = np.median(f_inst[on[0]:on[-1] + 1])
        burst = (int(on[0]), int(on[-1] + 1))
    else:
        off = np.median(f_inst)
        burst = (0, len(f_inst))
    f_inst -= off
    return f_inst, fsd, burst


def write_wav(path, x, fsd):
    n = len(x)
    y = np.asarray(x, dtype=np.float32)
    peak = float(np.max(np.abs(y))) if n else 1.0
    if peak > 0:
        y = y / peak * 0.9
    out = (y * 32767.0).astype("<i2")
    with wave.open(path, "wb") as w:
        w.setnchannels(1)
        w.setsampwidth(2)
        w.setframerate(int(round(fsd)))
        w.writeframes(out.tobytes())
    print("wrote %s  %d samples at %.0f Hz" % (path, n, fsd))


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("path", nargs="?")
    ap.add_argument("fs", nargs="?", type=float, default=4e6)
    ap.add_argument("--mod", choices=("am", "fm"), required=True)
    ap.add_argument("--baud", type=float, default=1000.0)
    ap.add_argument("--rx-offset", type=float, default=250000.0)
    ap.add_argument("--thr", type=float)
    ap.add_argument("--gauss", action="store_true")
    ap.add_argument("--bt", type=float, default=0.3)
    ap.add_argument("--voice")
    ap.add_argument("--freq", type=float)
    ap.add_argument("--capture", type=float)
    ap.add_argument("--rate", type=float)
    ap.add_argument("--gain")
    ap.add_argument("--bbw", type=int, default=DEFAULT_BBW)
    ap.add_argument("--out", default="/tmp/amfm_capture.iq")
    args = ap.parse_args()

    if args.freq is not None and args.capture is not None:
        fs = args.rate if args.rate is not None else 4e6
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

    sig, fsd, burst = demod(path, fs, args.mod, args.rx_offset,
                            wide=bool(args.voice))
    if args.gauss:
        sigma = (np.sqrt(np.log(2.0)) /
                 (2.0 * np.pi * args.bt * args.baud)) * fsd
        half = max(1, int(3.0 * sigma))
        j = np.arange(-half, half + 1)
        ker = np.exp(-0.5 * (j / sigma) ** 2)
        ker /= ker.sum()
        sig = np.convolve(sig, ker, mode="same")
    if args.voice:
        a, b = burst
        margin = int(0.005 * fsd)
        a = max(0, a - margin)
        b = min(len(sig), b + margin)
        seg = sig[a:b]
        g = int(np.gcd(int(round(AUDIO_FS)), int(round(fsd))))
        audio = resample_poly(seg, int(round(AUDIO_FS)) // g,
                              int(round(fsd)) // g)
        write_wav(args.voice, audio, AUDIO_FS)
        return 0

    sps = fsd / args.baud
    env = make_env(sig, sps)
    # Pad so the 592-bit max-frame window can be read even when the frame
    # ends near the capture boundary.
    pad = int(MAX_BITS * sps) + 2
    env = np.concatenate([env, np.full(pad, env[-1], dtype=env.dtype)])
    thr = args.thr
    if thr is None:
        a, b = burst
        seg = sig[a:b] if b > a else sig
        lo, hi = np.percentile(seg, [15.0, 85.0])
        thr = 0.5 * (lo + hi)
    print("mod %s fsd %.0f sps %.2f thr %.1f" % (args.mod, fsd, sps, thr))
    packets, stats = find_packets(env, sps, thr, True)
    print("stats", stats)
    order = order_packets(packets)
    for seq in order:
        mode_idx, payload = packets[seq]
        print("seq %d len %d payload %s" % (seq, len(payload), payload.hex()))
    return 0 if order else 1


if __name__ == "__main__":
    sys.exit(main())
