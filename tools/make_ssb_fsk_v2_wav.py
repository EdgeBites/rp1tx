#!/usr/bin/env python3
"""Generate an rpptx2-format FSK WAV for the rp1tx SSB engine.

Frame: AA55AA55 "VX" (K<<4|mode) seq payload CRC16
Usage: make_ssb_fsk_v2_wav.py out.wav [bit_rate] [K] [mode_idx] [repeat]
       mode_idx: 0=700C(bpf4) 1=1300(bpf7) 2=1600(bpf8)
"""
import math
import os
import struct
import sys
import wave

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "rpptx2"))
from voxdsp import PREAMBLE, MAGIC, MODE_BPF, crc16  # noqa: E402


def main():
    out = sys.argv[1] if len(sys.argv) > 1 else "/tmp/ssb_fsk_v2.wav"
    bit_rate = float(sys.argv[2]) if len(sys.argv) > 2 else 50.0
    K = int(sys.argv[3]) if len(sys.argv) > 3 else 8
    mode_idx = int(sys.argv[4]) if len(sys.argv) > 4 else 2
    repeat = int(sys.argv[5]) if len(sys.argv) > 5 else 1
    tone0 = float(sys.argv[6]) if len(sys.argv) > 6 else 1000.0
    tone1 = float(sys.argv[7]) if len(sys.argv) > 7 else 2500.0
    fs = 48000
    amp = 0.8
    bpf = MODE_BPF[mode_idx]
    plen = K * bpf

    lfsr = 0x7FFF
    payload = bytearray(plen)
    for i in range(plen * 8):
        b = lfsr & 1
        lfsr = (lfsr >> 1) ^ (0xB400 if (lfsr & 1) else 0)
        payload[i >> 3] |= b << (7 - (i & 7))

    header = bytes([(K << 4) | mode_idx, 0])  # header, seq
    frame = PREAMBLE + MAGIC + header + bytes(payload)
    crc = crc16(frame)
    wire = frame + struct.pack(">H", crc)
    bits = [(wire[i // 8] >> (7 - (i % 8))) & 1 for i in range(len(wire) * 8)]

    spb = fs / bit_rate
    nspb = int(round(spb))
    phase = 0.0
    pcm = bytearray()

    def emit(freq, count):
        nonlocal phase
        for _ in range(count):
            phase += 2.0 * math.pi * freq / fs
            v = int(amp * 32767.0 * math.sin(phase))
            pcm.extend(struct.pack("<h", max(-32768, min(32767, v))))

    # Lead-in of tone0 (bit 0) so the receiver sees a clean 0->1 rise at
    # the first preamble bit instead of starting mid-pattern.
    lead_bits = int(round(0.5 * bit_rate))
    for _ in range(repeat):
        emit(tone0, lead_bits * nspb)
        for b in bits:
            emit(tone1 if b else tone0, nspb)

    with wave.open(out, "wb") as w:
        w.setnchannels(1)
        w.setsampwidth(2)
        w.setframerate(fs)
        w.writeframes(pcm)

    print("wav %s: %.1f bit/s mode=%d K=%d repeat=%d payload=%d bytes "
          "wire=%d bytes bits=%d dur=%.2f s CRC16=0x%04x" % (
              out, bit_rate, mode_idx, K, repeat, plen, len(wire), len(bits),
              len(pcm) / 2.0 / fs, crc))
    print("payload", payload.hex())


if __name__ == "__main__":
    main()
