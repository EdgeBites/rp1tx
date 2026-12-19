# Vendored rpptx2 helpers

`voxdsp.py` is derived from the RP2350 **rpptx2** project. It provides the
shared rpptx2 frame helpers used by the receiver scripts in `tools/`:

- `PREAMBLE = AA55AA55`, `MAGIC = "VX"`, header/seq/CRC-16 frame format
- `BAUD_SCALES` for HackRF/Pico sample-clock mismatch
- `find_packets()`: envelope threshold, preamble search, bit-centre sampling,
  offset/scale search, header + CRC validation
- `crc16()`, `bits_to_bytes()`, `make_env()`, `env_threshold()`

The receiver scripts in `tools/` import this module for rpptx2 framing and
CRC validation.
