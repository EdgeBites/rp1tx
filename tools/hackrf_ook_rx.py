#!/usr/bin/env python3
"""Capture/decode an rpptx2 OOK transmission.

TX: rp1tx ook-pio -f <hz> --baud 3000 --k 8 --mode 2
RX: hackrf_ook_rx.py --freq <hz> --capture 4 --baud 3000

The rpptx2 frame is OOK: carrier on/off.  The receiver tunes 250 kHz above
the carrier, takes |IQ|, decimates to 100 kS/s and runs voxdsp.find_packets.
"""
import argparse
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "rpptx2"))
sys.path.insert(0, HERE)
from voxdsp import (make_env, env_threshold, find_packets, order_packets,
                    MODE_NAME)  # noqa: E402
from hackrf_ssb_fsk_v2_rx import (autogain, capture_iq,
                                 DEFAULT_BBW, pick_bbw)  # noqa: E402

TARGET_FS = 100000.0


def decode_file(path, fs, baud, target_fs=TARGET_FS):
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
    del raw, ai

    dec = max(1, int(round(fs / target_fs)))
    n = len(mag) // dec
    m = np.add.reduceat(mag[:n * dec], np.arange(0, n * dec, dec)) / dec
    fsd = fs / dec
    sps = fsd / baud
    print("fs %.0f dec %d fsd %.0f sps %.2f" % (fs, dec, fsd, sps))

    env = make_env(m, sps)
    thr, lo, hi = env_threshold(env)
    print("env lo %.2f hi %.2f thr %.2f" % (lo, hi, thr))
    packets, stats = find_packets(env, sps, thr, True)
    print("stats", stats)
    order = order_packets(packets)
    if not order:
        print("no packet locked")
        return 1
    for seq in order:
        mode_idx, payload = packets[seq]
        print("seq %d mode %s len %d payload %s" % (
            seq, MODE_NAME.get(mode_idx, mode_idx), len(payload),
            payload.hex()))
    return 0


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("path", nargs="?")
    ap.add_argument("fs_pos", nargs="?", type=float)
    ap.add_argument("baud_pos", nargs="?", type=float)
    ap.add_argument("--freq", type=float)
    ap.add_argument("--capture", type=float, metavar="SEC")
    ap.add_argument("--rate", type=float)
    ap.add_argument("--baud", type=float, default=3000.0)
    ap.add_argument("--target-fs", type=float, default=TARGET_FS,
                    help="envelope sample rate (default 100k)")
    ap.add_argument("--rx-offset", type=float, default=250000.0)
    ap.add_argument("--gain")
    ap.add_argument("--bbw", type=int, default=DEFAULT_BBW,
                    help="MAX2837 filter Hz (0 = auto from baud)")
    ap.add_argument("--out", default="/tmp/ook_capture.iq")
    args = ap.parse_args()

    if args.freq is not None and args.capture is not None:
        fs = args.rate if args.rate is not None else 4e6
        offset = args.rx_offset
        bbw = args.bbw if args.bbw > 0 else pick_bbw(args.baud)
        if args.gain:
            lna, vga = (int(v) for v in args.gain.split(","))
        else:
            lna, vga = autogain(args.freq + offset, fs, bbw)
        capture_iq(args.freq + offset, args.capture, fs, lna, vga, args.out,
                   bbw)
        return decode_file(args.out, fs, args.baud, args.target_fs)

    if not args.path:
        ap.print_help()
        return 1
    fs = args.fs_pos if args.fs_pos is not None else (
        args.rate if args.rate is not None else 4e6)
    baud = args.baud_pos if args.baud_pos is not None else args.baud
    return decode_file(args.path, fs, baud, args.target_fs)


if __name__ == "__main__":
    sys.exit(main())
