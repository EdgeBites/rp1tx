#!/usr/bin/env python3
"""Generate a low-rate FSK WAV for the rp1tx SSB engine.

Usage: make_ssb_fsk_wav.py out.wav [bit_rate] [payload_bits] [tone0] [tone1]
"""
import math
import struct
import sys
import wave

SYNC = 0xD391
PREAMBLE = 64
SYNC_BITS = 16
CRC_BITS = 16


def crc16_ccitt(data):
    crc = 0xFFFF
    for byte in data:
        crc ^= byte << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc


def main():
    out = sys.argv[1] if len(sys.argv) > 1 else "/tmp/ssb_fsk.wav"
    bit_rate = float(sys.argv[2]) if len(sys.argv) > 2 else 50.0
    payload_bits = int(sys.argv[3]) if len(sys.argv) > 3 else 64
    tone0 = float(sys.argv[4]) if len(sys.argv) > 4 else 1000.0
    tone1 = float(sys.argv[5]) if len(sys.argv) > 5 else 1500.0
    fs = 48000
    amp = 0.8

    lfsr = 0x7FFF
    payload = bytearray((payload_bits + 7) // 8)
    pbits = []
    for i in range(payload_bits):
        b = lfsr & 1
        lfsr = (lfsr >> 1) ^ (0xB400 if (lfsr & 1) else 0)
        pbits.append(b)
        payload[i >> 3] |= b << (7 - (i & 7))
    crc = crc16_ccitt(payload)

    bits = []
    for i in range(PREAMBLE):
        bits.append((i & 1) == 0)
    for i in range(SYNC_BITS):
        bits.append(bool((SYNC >> (15 - i)) & 1))
    bits.extend(bool(b) for b in pbits)
    for i in range(CRC_BITS):
        bits.append(bool((crc >> (15 - i)) & 1))

    spb = fs / bit_rate
    n = int(round(len(bits) * spb))
    frames = bytearray()
    phase = 0.0
    for b in bits:
        f = tone1 if b else tone0
        for _ in range(int(round(spb))):
            phase += 2.0 * math.pi * f / fs
            v = int(amp * 32767.0 * math.sin(phase))
            frames += struct.pack("<h", max(-32768, min(32767, v)))

    with wave.open(out, "wb") as w:
        w.setnchannels(1)
        w.setsampwidth(2)
        w.setframerate(fs)
        w.writeframes(frames)

    print("wav %s: %.1f bit/s, %d bits, %.2f s, payload %d bits, sync 0x%04x, CRC16 0x%04x" % (
        out, bit_rate, len(bits), n / fs, payload_bits, SYNC, crc))


if __name__ == "__main__":
    main()
