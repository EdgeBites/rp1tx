#!/usr/bin/env python3
"""Decode a low-rate FSK/SSB frame from a HackRF IQ capture.

Usage: hackrf_ssb_fsk_rx.py capture.iq [fs] [bit_rate] [payload_bits] [tx_crc]
"""
import sys
import numpy as np

SYNC = 0xD391
SYNC_BITS = 16
CRC_BITS = 16
PREAMBLE = 64


def crc16_ccitt(data):
    crc = 0xFFFF
    for byte in data:
        crc ^= byte << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc


def bits_to_bytes(bits):
    out = bytearray((len(bits) + 7) // 8)
    for i, b in enumerate(bits):
        out[i >> 3] |= (b & 1) << (7 - (i & 7))
    return bytes(out)


def goertzel(seg, fs, freq):
    n = np.arange(len(seg))
    return abs(np.sum(seg * np.exp(-2j * np.pi * freq * n / fs)))


def main():
    path = sys.argv[1] if len(sys.argv) > 1 else "/tmp/ssb_fsk.iq"
    fs = float(sys.argv[2]) if len(sys.argv) > 2 else 20e6
    bit_rate = float(sys.argv[3]) if len(sys.argv) > 3 else 50.0
    payload_bits = int(sys.argv[4]) if len(sys.argv) > 4 else 64
    tx_crc = int(sys.argv[5], 16) if len(sys.argv) > 5 else None

    x = np.fromfile(path, dtype=np.int8).astype(np.float32)
    x = x[:len(x) // 2 * 2].reshape(-1, 2)
    iq = x[:, 0] + 1j * x[:, 1]
    freq = np.angle(iq[1:] * np.conj(iq[:-1])) * fs / (2 * np.pi)
    freq -= np.median(freq)

    # boxcar low-pass + decimate to ~48 kHz (O(N), no huge convolution)
    dec = max(1, int(round(fs / 48000.0)))
    nblk = len(freq) // dec
    f = np.add.reduceat(freq[:nblk * dec], np.arange(0, nblk * dec, dec)) / dec
    fsd = fs / dec
    spb = int(round(fsd / bit_rate))
    nbits = len(f) // spb
    print("fs %.0f, dec %d, fs_d %.0f, spb %d, bits %d" % (fs, dec, fsd, spb, nbits))

    bits = []
    for k in range(nbits):
        seg = f[k * spb:(k + 1) * spb]
        m0 = goertzel(seg, fsd, 1000.0)
        m1 = goertzel(seg, fsd, 1500.0)
        bits.append(1 if m1 > m0 else 0)

    # search sync
    val = 0
    found = 0
    for k, b in enumerate(bits):
        val = ((val << 1) | b) & 0xFFFF
        if val != SYNC:
            continue
        sync_start = k - SYNC_BITS + 1
        pstart = sync_start + SYNC_BITS
        cstart = pstart + payload_bits
        if cstart + CRC_BITS > len(bits):
            continue
        payload = bits[pstart:cstart]
        data = bits_to_bytes(payload)
        crc = crc16_ccitt(data)
        rx = 0
        for b2 in bits[cstart:cstart + CRC_BITS]:
            rx = (rx << 1) | b2
        ok = (crc == rx) and (tx_crc is None or crc == tx_crc)
        print("sync@%d crc 0x%04x rx 0x%04x %s head %s" % (
            sync_start, crc, rx, "OK" if ok else "BAD", data[:8].hex()))
        if ok:
            found += 1
    if not found:
        print("no valid frame")
        return 1
    print("valid frames:", found)
    return 0


if __name__ == "__main__":
    sys.exit(main())
