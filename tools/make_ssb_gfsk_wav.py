#!/usr/bin/env python3
"""Generate a Gaussian-shaped SSB FSK WAV for rp1tx.

The rpptx2 frame is the same as tools/make_ssb_fsk_v2_wav.py.  The audio
is continuous-phase GFSK: the NRZ symbol waveform is filtered with a
Gaussian impulse (BT product), then integrated into phase.  This keeps
the tones narrow instead of hard-switching between them.

The BT argument is the Gaussian filter parameter used here,
alpha = sqrt(ln2)/(BT*spb); it is not the standard 3-dB BT.  For BT=0.30
the sampled filter measures about -3 dB B*T = 0.368.  Do not compare it
directly with a GMSK BT of 0.30.

usage: make_ssb_gfsk_wav.py OUT RATE [K] [MODE] [SEQ] [BT] [H]
                            [CENTER_HZ] [FS] [LEAD_S] [AMP]

OUT is the WAV path.  RATE is the bit rate in bit/s.  K is the payload
block count, MODE selects 700C/1300/1600, SEQ is the frame sequence byte.
BT and H set the Gaussian shaping and FSK deviation.  CENTER_HZ is the
audio centre, FS the WAV/phase rate, LEAD_S the tone-0 lead, and AMP the
peak amplitude (0..1).
"""
import argparse
import math
import os
import struct
import sys
import wave

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "rpptx2"))
from voxdsp import PREAMBLE, MAGIC, MODE_BPF, crc16  # noqa: E402


def payload_bytes(K, mode_idx):
    plen = K * MODE_BPF[mode_idx]
    lfsr = 0x7FFF
    payload = bytearray(plen)
    for i in range(plen * 8):
        b = lfsr & 1
        lfsr = (lfsr >> 1) ^ (0xB400 if (lfsr & 1) else 0)
        payload[i >> 3] |= b << (7 - (i & 7))
    return bytes(payload)


def frame_bits(K, mode_idx, seq):
    payload = payload_bytes(K, mode_idx)
    frame = PREAMBLE + MAGIC + bytes([(K << 4) | mode_idx, seq]) + payload
    wire = frame + struct.pack(">H", crc16(frame))
    bits = [(wire[i // 8] >> (7 - (i % 8))) & 1 for i in range(len(wire) * 8)]
    return bits, payload, struct.unpack(">H", wire[-2:])[0]


def gaussian_taps(bt, spb, span=3.0):
    """Unit-sum Gaussian FIR, BT product, spb samples per symbol."""
    alpha = math.sqrt(math.log(2.0)) / (bt * spb)  # in samples
    half = int(round(span * spb))
    t = [k for k in range(-half, half + 1)]
    h = [math.exp(-0.5 * (alpha * k) ** 2) for k in t]
    s = sum(h)
    return [v / s for v in h]


def main():
    ap = argparse.ArgumentParser(
        description="Generate a Gaussian-shaped SSB FSK WAV for rp1tx.")
    ap.add_argument("out", nargs="?", default="/tmp/gfsk.wav",
                    help="output WAV path")
    ap.add_argument("rate", nargs="?", type=float, default=1000.0,
                    help="bit rate, bit/s")
    ap.add_argument("K", nargs="?", type=int, default=1,
                    help="payload blocks (1..15)")
    ap.add_argument("mode", nargs="?", type=int, default=2,
                    help="mode index: 0=700C, 1=1300, 2=1600")
    ap.add_argument("seq", nargs="?", type=int, default=0,
                    help="sequence byte (0..255)")
    ap.add_argument("bt", nargs="?", type=float, default=0.5,
                    help="generator Gaussian BT")
    ap.add_argument("h", nargs="?", type=float, default=1.0,
                    help="FSK modulation index")
    ap.add_argument("center", nargs="?", type=float, default=2500.0,
                    help="audio centre, Hz")
    ap.add_argument("fs", nargs="?", type=int, default=192000,
                    help="WAV/phase rate, Hz")
    ap.add_argument("lead", nargs="?", type=float, default=0.3,
                    help="tone-0 lead, s")
    ap.add_argument("amp", nargs="?", type=float, default=0.8,
                    help="peak amplitude (0..1)")
    args = ap.parse_args()

    if not math.isfinite(args.rate) or args.rate <= 0:
        ap.error("RATE must be positive")
    if not 1 <= args.K <= 15:
        ap.error("K must be in 1..15")
    if args.mode not in MODE_BPF:
        ap.error("MODE must be 0, 1, or 2")
    if not 0 <= args.seq <= 255:
        ap.error("SEQ must be in 0..255")
    if not math.isfinite(args.bt) or args.bt <= 0:
        ap.error("BT must be positive")
    if not math.isfinite(args.h) or args.h <= 0:
        ap.error("H must be positive")
    if not math.isfinite(args.center):
        ap.error("CENTER_HZ must be finite")
    if args.fs <= 0:
        ap.error("FS must be positive")
    if not math.isfinite(args.lead) or args.lead < 0:
        ap.error("LEAD_S must be finite and non-negative")
    if not math.isfinite(args.amp) or not 0.0 < args.amp <= 1.0:
        ap.error("AMP must be in (0, 1]")

    rate = args.rate
    K = args.K
    mode_idx = args.mode
    seq = args.seq
    bt = args.bt
    hmod = args.h
    center = args.center
    fs = args.fs
    lead_s = args.lead
    amp = args.amp
    out = args.out

    spb = fs / rate
    if spb < 1.0 or abs(spb - round(spb)) > 1e-9:
        ap.error("FS must be an integer multiple of RATE and at least RATE")
    spb = int(round(spb))
    dev = 0.5 * hmod * rate
    f0, f1 = center - dev, center + dev
    if f0 <= 0.0 or f1 >= 0.5 * fs:
        ap.error("tones must stay between DC and Nyquist: "
                 "%.1f..%.1f Hz with FS %d" % (f0, f1, fs))

    bits, payload, crc = frame_bits(K, mode_idx, seq)

    # Constant tone0 before the frame, then a few symbol periods of
    # bit-0 tail so the Gaussian filter has settled at both ends.
    lead_bits = int(round(lead_s * rate))
    tail_bits = 4
    sym = [0] * lead_bits + bits + [0] * tail_bits
    nrz = []
    for b in sym:
        nrz.extend([1.0 if b else -1.0] * spb)
    taps = gaussian_taps(bt, spb)
    # Convolve; 'same' keeps the symbol centers aligned to the original grid.
    shaped = [0.0] * len(nrz)
    nt = len(taps)
    half = nt // 2
    for i in range(len(nrz)):
        acc = 0.0
        lo = i - half
        for j, h in enumerate(taps):
            k = lo + j
            if 0 <= k < len(nrz):
                acc += h * nrz[k]
        shaped[i] = acc

    phase = 0.0
    pcm = bytearray()
    for v in shaped:
        f = center + dev * v
        phase += 2.0 * math.pi * f / fs
        x = int(amp * 32767.0 * math.sin(phase))
        pcm.extend(struct.pack("<h", max(-32768, min(32767, x))))

    with wave.open(out, "wb") as w:
        w.setnchannels(1)
        w.setsampwidth(2)
        w.setframerate(fs)
        w.writeframes(pcm)

    print("wav %s: %.1f bit/s mode=%d K=%d seq=%d BT=%.2f h=%.2f "
          "tones %.1f/%.1f fs=%d lead=%.3f dur=%.3f s CRC16=0x%04x" % (
              out, rate, mode_idx, K, seq, bt, hmod, f0, f1, fs, lead_s,
              len(pcm) / 2.0 / fs, crc))
    print("payload", payload.hex())


if __name__ == "__main__":
    main()
