#!/usr/bin/env python3
"""Pick the smallest MAX2837 baseband filter >= max(1.75 MHz, 2*baud)."""
import sys

TABLE = [1750000, 2500000, 3500000, 5000000, 5500000, 6000000, 7000000,
         8000000, 9000000, 10000000, 12000000, 14000000, 15000000,
         20000000, 24000000, 28000000]


def pick(rate):
    target = max(1750000.0, 2.0 * float(rate))
    for bw in TABLE:
        if bw >= target:
            return bw
    return TABLE[-1]


if __name__ == "__main__":
    rate = float(sys.argv[1]) if len(sys.argv) > 1 else 3000.0
    print(pick(rate))
