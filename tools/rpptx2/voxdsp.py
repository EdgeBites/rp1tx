"""voxdsp.py - shared rpptx2 OOK receive DSP helpers."""
import struct
import numpy as np


# ---------------------------------------------------------------------------
# protocol constants (must match src/vox.c)
# ---------------------------------------------------------------------------
PREAMBLE = b"\xAA\x55\xAA\x55"
MAGIC = b"\x56\x58"                     # "VX"
HDR = 8                                  # preamble(4) + magic(2) + mode|K(1) + seq(1)
CRCB = 2
MAX_PAYLOAD = 64                         # K(8) * bpf(8) for 1600
MAX_BYTES = HDR + MAX_PAYLOAD + CRCB     # 74
MAX_BITS = MAX_BYTES * 8                 # 592
MODE_BPF = {0: 4, 1: 7, 2: 8}            # 700C / 1300 / 1600
MODE_NAME = {0: "700C", 1: "1300", 2: "1600"}
PRE_BITS = np.unpackbits(np.frombuffer(PREAMBLE, dtype=np.uint8))

# sample-clock vs baud mismatch values from the rpptx2 reference receiver
BAUD_SCALES = (1.0, 1.0014, 1.0025, 1.0046, 0.9986, 0.9975, 0.9954)
ENV_WIN = 0.25                           # envelope boxcar width, fraction of sps

# ---------------------------------------------------------------------------
# CRC-16/CCITT - identical to ook.c:179
# ---------------------------------------------------------------------------
CRC_TAB = []
for i in range(256):
    c = i << 8
    for _ in range(8):
        c = ((c << 1) ^ 0x1021) & 0xFFFF if c & 0x8000 else (c << 1) & 0xFFFF
    CRC_TAB.append(c)


def crc16(data: bytes) -> int:
    c = 0xFFFF
    for b in data:
        c = ((c << 8) ^ CRC_TAB[((c >> 8) ^ b) & 0xFF]) & 0xFFFF
    return c


# ---------------------------------------------------------------------------
# detector
# ---------------------------------------------------------------------------
def bits_to_bytes(bits):
    data = bytearray()
    n = len(bits) // 8 * 8
    for bi in range(0, n, 8):
        byte = 0
        for j in range(8):
            byte = (byte << 1) | int(bits[bi + j])
        data.append(byte)
    return bytes(data)


def make_env(mag, sps):
    n = len(mag)
    w = max(1, int(sps * ENV_WIN))
    if w > 1 and n > w:
        cs = np.concatenate(([0.0], np.cumsum(mag, dtype=np.float64)))
        env = np.empty(n, dtype=np.float32)
        env[w - 1:] = ((cs[w:] - cs[: n - w + 1]) / w).astype(np.float32)
        env[: w - 1] = env[w - 1]
        del cs
    else:
        env = np.asarray(mag, dtype=np.float32)
    return env


def env_threshold(env):
    # VOX runs ~50% duty, so the low percentile must stay inside the
    # carrier-off population.
    lo = float(np.percentile(env, 15))
    hi = max(float(np.percentile(env, 99)), float(np.percentile(env, 99.9)))
    if hi <= lo * 1.1:
        hi = float(env.max())
    thr = lo + 0.5 * (hi - lo)
    return thr, lo, hi


def decode_bits(env, start, sps, thr, nbits, scale=1.0):
    off = (np.arange(nbits) + 0.5) * sps * scale
    idx = (float(start) + off).astype(np.int64)
    if idx[0] < 0 or idx[-1] >= len(env):
        return None
    return (env[idx] >= thr).astype(np.int8)


def find_rises(env, thr):
    high = (env >= thr).astype(np.int8)
    pad = np.concatenate(([0], high, [0]))
    d = np.diff(pad)
    rises = np.where(d == 1)[0].astype(np.int64)
    del pad, d, high
    return rises


def find_packets(env, sps, thr, dump=False):
    rises = find_rises(env, thr)
    n_rise = len(rises)
    if dump:
        print(f"  [dump] rises={n_rise} thr={thr:.3f}", flush=True)
    if n_rise == 0:
        return {}, {"rises": 0, "pre": 0, "hdr": 0, "crc_ok": 0, "crc_bad": 0}

    # stage A - cheap 32-bit preamble prefilter on a coarse offset grid
    pre_grid = np.linspace(-0.45, 0.45, 7) * sps
    cands = []
    for r in rises:
        for off in pre_grid:
            b = decode_bits(env, float(r + off), sps, thr, 32)
            if b is None:
                continue
            if int(np.sum(b == PRE_BITS)) >= 30:
                cands.append(float(r + off))
                break
    stats = {"rises": int(n_rise), "pre": len(cands), "hdr": 0,
             "crc_ok": 0, "crc_bad": 0}
    if dump:
        print(f"  [dump] preamble candidates={len(cands)}", flush=True)

    # stage B - full packet decode: offset x baud-scale, accept on CRC
    fine = np.linspace(-0.15, 0.15, 7) * sps
    packets = {}
    covered = -1e30
    for c in sorted(cands):
        if c < covered:
            continue
        best_hdr = None
        accepted = False
        saw_hdr = False
        for scale in BAUD_SCALES:
            for off in fine:
                b = decode_bits(env, c + off, sps, thr, MAX_BITS, scale)
                if b is None:
                    continue
                raw = bits_to_bytes(b)
                if raw[0:4] != PREAMBLE or raw[4:6] != MAGIC:
                    continue
                h = raw[6]
                mode_idx, K = h & 0x0F, (h >> 4) & 0x0F
                if mode_idx not in MODE_BPF or K == 0:
                    continue
                bpf = MODE_BPF[mode_idx]
                plen = K * bpf
                total = HDR + plen + CRCB
                if total > len(raw):
                    continue
                stats["hdr"] += 1
                saw_hdr = True
                frame = raw[:total]
                want = int.from_bytes(frame[HDR + plen:], "big")
                got = crc16(frame[:HDR + plen])
                if best_hdr is None:
                    best_hdr = (mode_idx, K, raw[7], plen)
                if got == want:
                    stats["crc_ok"] += 1
                    seq = raw[7]
                    prev = packets.get(seq)
                    if prev is None or len(prev[1]) < plen:
                        packets[seq] = (mode_idx, frame[HDR:HDR + plen])
                    covered = c + total * 8 * sps * scale
                    accepted = True
                    break
            if accepted:
                break
        if not accepted:
            if saw_hdr:
                stats["crc_bad"] += 1
            if best_hdr is not None:
                covered = c + (HDR + 6) * 8 * sps
    return packets, stats


def order_packets(packets):
    """seq -> ordered list, resolving 8-bit wrap."""
    if not packets:
        return []
    sq = sorted(packets)
    if sq[-1] - sq[0] < 128:
        return sq
    best_gap, best_at = -1, 0
    for i in range(len(sq)):
        gap = (sq[(i + 1) % len(sq)] - sq[i]) % 256
        if gap > best_gap:
            best_gap, best_at = gap, i
    return [sq[(best_at + 1 + i) % len(sq)] for i in range(len(sq))]


def write_wav(path, pcm, rate=8000, ch=1, bits=16):
    block = ch * bits // 8
    hdr = struct.pack("<4sI4s4sIHHIIHH4sI",
                      b"RIFF", 36 + len(pcm), b"WAVE",
                      b"fmt ", 16, 1, ch, rate, rate * block, block, bits,
                      b"data", len(pcm))
    with open(path, "wb") as f:
        f.write(hdr)
        f.write(pcm)
