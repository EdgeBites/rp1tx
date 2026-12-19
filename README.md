# rp1tx

`rp1tx` is a Raspberry Pi 5 / RP1 PIO HF transmitter in the spirit of
[rpitx2](https://github.com/KubaPro010/rpitx2). It uses the RP1 PIO block
through the kernel `rp1-pio` driver (`/dev/pio0`), not the BCM283x
clock/PWM/DMA path, so it targets the Pi 5 specifically.

> **Warning:** Experimental, not designed for antenna use! Before any OTA
> attempt, use a tight BPF on the output pin!

It provides:

- Continuous PIO-carrier VFO output.
- Direct-RF 1-bit SSB voice from WAV/MP3, real-time live voice streaming,
  test tones, legacy WAV SSB, Gaussian OOK, and FSK data frames.
- Packed-RF file generation and playback (`--save-rf`, `txrf`).
- Complex-baseband IQ playback (`sendiq`).
- PIO-carrier AM/FM data, AM/FM voice, and live AM/FM audio streaming.
- RPPtx2-compatible OOK and FSK data links.

The polar two-state-machine engine is experimental and not usable at audio
rates; see [polar](#polar-experimental-not-usable-at-audio-rate).

## Build

```sh
make
```

The build needs the RP1 PIO UAPI header at `/usr/include/misc/rp1_pio_if.h`.
On Raspberry Pi OS it is provided by `linux-libc-dev`; the tested system ran
kernel 6.18. The program talks to `/dev/pio0` directly and does not need
`piolib`. WAV input needs no extra packages; compressed input and MP3 use
`ffmpeg` from `PATH` at runtime. On aarch64 the default build uses
`-O3 -mcpu=cortex-a76`.

## Usage

```sh
# Carrier / VFO on GPIO4 (physical pin 7)
./rp1tx vfo -f 7100000
./scripts/tune.sh 7100000

# SSB test tone, direct 1-bit RF
./rp1tx ssb -f 7100000 --tone 1000 --duration 1

# Default SSB voice from WAV or MP3 (100 Hz-5 kHz; MP3 uses ffmpeg)
./rp1tx ssb -f 85000000 -i voice.wav
./rp1tx ssb -f 85000000 -i voice.mp3

# Real-time SSB voice streaming (24 kS/s -> 200 Mbit/s, cyclic DMA)
./rp1tx ssb -f 85000000 -i voice.mp3 --live
cat voice.mp3 | ./rp1tx ssb -f 85000000 -i - --live

# Generate packed RF without transmitting, then play it file-backed
./rp1tx ssb -f 85000000 -i voice.mp3 --save-rf voice.rf --no-tx
./rp1tx txrf -i voice.rf --dma-kib 4096

# Legacy WAV SSB path (PCM 16-bit mono/stereo; FSK/OOK path)
./rp1tx ssb --legacy-ssb -f 7100000 -i voice.wav

# True-SSB Gaussian wideband OOK data, upper or lower sideband
./rp1tx ssb -f 13560000 --wideband-ook --usb --baud 2000000 \
        --pdm-mult 4 --rf-rate 200000000
./rp1tx ssb -f 13560000 --wideband-ook --lsb --baud 2000000 \
        --pdm-mult 4 --rf-rate 200000000

# Experimental two-SM polar engine (CPU CLKDIV updates)
./rp1tx ssb -f 7100000 --engine polar --tone 1000 --duration 1

# IQ playback from a file or stdin (interleaved complex baseband)
./rp1tx sendiq -i test.iq -s 48000 -f 75000000 -t i16
cat test.iq | ./rp1tx sendiq -i - -s 48000 -f 75000000 -t i16

# OOK PIO rpptx2 data link
./rp1tx ook-pio -f 13560000 --baud 3000 --k 8 --mode 2

# AM/FM data and voice
./rp1tx am-pio -f 20000000 --frame --baud 1000 --k 8 --mode 2 --am-depth 1.0
./rp1tx fm-pio -f 20000000 --frame --baud 1000 --k 8 --mode 2 --dev 2500 \
        --gauss --bt 0.5
./rp1tx am-pio -f 20000000 --tone 1000 --duration 2 --am-depth 0.8
./rp1tx fm-pio -f 20000000 --tone 1000 --duration 2 --dev 2500

# Live AM and FM voice
./rp1tx am-pio --live -f 50000000 --am-depth 0.5 -i voice.mp3
./rp1tx fm-pio --live -f 14100000 --dev 2500 -i voice.wav
./rp1tx fm-pio --live -f 14100000 --dev 2500 --loop -i voice.mp3
```

### Options

```text
--pin N          RP1 GPIO number (default 4, header pin 7)
--pio-clock HZ   default 200000000
--tone HZ        test-tone audio frequency (default 1000)
--duration SEC   test-tone duration (default 2; wideband OOK 0.020)
--usb / --lsb    sideband (default USB)
--wideband-ook   true-SSB Gaussian OOK data (Manchester by default)
--lead-ms MS     TX lead-in before the wideband SSB frame (default 4)
--bt B           Gaussian BT (default 0.59)
--pdm-mult N     Gaussian OOK/AM PDM updates per bit (default 6)
--phase-rate HZ  audio/phase sample rate (default 16000)
--pdm-rate HZ    envelope PDM rate for the polar engine
--rf-rate HZ     direct-RF bit rate (default 200000000)
--engine rf|polar   (wideband OOK is direct-RF only)
--ssb-mod lp|bp|bp-polar  SSB RF modulator: direct-IQ band-pass for WAV
                          (default), polar band-pass (A/B), or low-pass
--ssb-damp R     SSB resonator damping (default 0.98 legacy, 0.9999 voice)
--ssb-drive D    voice analytic peak normalization (default 0.92)
--ook-nomc       keep true-IQ SSB but disable Manchester coding
--ook-hp HZ      true-SSB high-pass (default 300; --ook-nomc uses
                 0.3*baud automatically because its NRZ envelope is unipolar)
--ook-notch HZ   error-feedback noise-null offset from the carrier;
                 auto = 0.75*baud on the opposite sideband
--ook-ef 0|1     force the FIR error-feedback shaper off or on
                 (auto: on at 250 kbit/s and above)
--save-rf F      also write the packed 1-bit RF words
--save-env F     also write the true-SSB envelope
--legacy-ssb     force the legacy WAV path for -i file.wav
--voice          explicit alias for the default high-quality voice path
--voice-hp HZ    voice band high-pass edge (default 100)
--voice-lp HZ    voice band low-pass edge (default 5000)
--live           stream WAV/MP3 input, or stdin with `-`, in real time
--loop           with fm-pio --live, repeat a regular file until stopped
--fm-div N       with fm-pio --live: 0 forces the fractional clock,
                 2..16 forces an integer divider, omitted selects
--clk-offset HZ  clock correction subtracted before TX (default 176 Hz;
                 live FM defaults to -4330 Hz scaled by carrier/50 MHz)
--no-tx          with the voice path, stop after writing --save-rf FILE
--dma-kib N      override DMA chunk size in KiB
--no-cyclic      disable cyclic DMA for the SSB path
--cyclic         enable cyclic DMA for wideband OOK
```

Transmit frequency limits are checked before any PIO/DMA setup. Direct-RF
modes require the whole occupied band to stay strictly inside
`(0, rf_rate/2)`: FM includes its deviation, SSB includes the selected
sideband (voice low-pass edge, wideband OOK chip bandwidth, or legacy audio
band), OOK/`test-ook` includes the keying bandwidth, and `sendiq` reserves
`±fs_iq/2`. Thus 100 MHz is rejected for default USB SSB, AM/FM, OOK,
`test-ook`, and `sendiq` at 200 Mbit/s. A lower-sideband signal whose
occupied band stays below Nyquist and an unmodulated `vfo` square wave when
the PIO divider reaches 1.0 can remain valid. PIO-carrier modes check the
divider range `1.0 .. 65535+255/256` and the rounded hardware carrier
(`pio_clock/(2*div)`); AM/OOK/AM-live additionally require the modulation
band to fit below `pio_clock/2`. The rounded carrier is the actual transmitted
carrier for PIO modes (for example, 75 MHz rounds to about 75.073 MHz).

Clock handling is consistent between generation and playback: `sendiq`
applies `--clk-offset` before validating and building RF words, and offline
SSB voice generation uses the actual divided RF rate (`pio_clock /
rf_divider`) for both modulation and packed RF airtime. When playing a saved
RF file with `txrf`, use the same clock/rate settings that generated it.

`txrf` plays raw little-endian packed uint32 RF words in non-cyclic DMA
chunks (`--rf-rate`, `--dma-kib`, `--pin`, `--pio-clock` are optional; see
`rp1tx txrf -h`). It is the same file-backed playback path used after
default `ssb` voice generation.

### IQ playback (`sendiq`)

```text
./rp1tx sendiq -i <file|-> -s <hz> -f <hz> [-t i16|u8|float|double] [-l]
```

`-s` is the complex sample rate (10-250 kS/s), `-f` the RF center
(0 < f < 100 MHz), `-t` the sample type, and `-l` loops the file. i16 is
scaled by 1/32768 and u8 by (x-127.5)/128; float and double are used as-is.
Incomplete I/Q pairs are rejected. The positive baseband sideband is
`I*cos - Q*sin`, so a +10 kHz complex tone appears above `f_c` and a -10 kHz
tone below it.

Long files select DMA chunks automatically: about 0.5 s of RF per buffer,
capped at 12 MiB, with four buffers queued. `--dma-kib` overrides the chunk
size. `-l` reconfigures the PIO between files, so repeated playback has a
short gap. `sendiq` uses a band-pass sigma-delta centred on `f_c`, with a
lightly damped resonator and linear I/Q interpolation at the 200 MS/s rate.

## Engines

### `rf` (default)

One PIO state machine runs:

```pio
.wrap_target
    out pins, 1
.wrap
```

at the 200 MHz PIO clock. The host generates the 1-bit RF waveform at
200 Mbit/s and sends it as DMA playback. Use a band-pass filter: the 1-bit
stream has substantial out-of-band quantization noise.

The generic cyclic path sets `SM_DMACTRL` threshold 8, which restores full
rate without idle insertion between DMA bursts. Live SSB uses threshold 9
for maximum 16-word FIFO headroom; thresholds above 9 can overflow the TX
FIFO. Live AM/FM and voice SSB use cyclic DMA for continuous streams; finite
data frames use non-cyclic transfers so the frame timebase is not stretched.
Finite NBFM frames use a lightly damped band-pass resonator (`r=0.99999`),
while non-frame NBFM voice/tone uses `r=1.0`; WBFM uses `r=0.9999`.

This 1-bit RF DAC has a hard carrier ceiling of 100 MHz at 200 MS/s. Requests
above 100 MHz produce images with an inverted sideband.

### SSB modulator

`--ssb-mod bp` (default) uses a band-pass sigma-delta centred on the carrier;
`--ssb-mod lp` uses a low-pass sigma-delta. WAV voice uses the direct-IQ
band-pass path; test-tone, gate, and Gaussian paths use the polar band-pass
unless `--ssb-mod bp-polar` is requested. The band-pass path suppresses
carrier harmonics and close-in IMD at the cost of a higher close-in noise
floor than the low-pass path of a single tone. Use the band-pass default for
5 kHz voice.

### High-quality SSB voice: WAV/MP3

The default `ssb -i file.wav|file.mp3` path uses:

- Input WAV/MP3 at 100-5000 Hz (`--voice-hp`, `--voice-lp`), decoded to mono
  24 kS/s float. WAV is read natively; compressed input uses `ffmpeg`.
  Other WAV rates are resampled with a 64-tap Kaiser windowed-sinc filter.
- A 1023-tap Kaiser (beta 8.6) band-pass FIR, plus a matching 1023-tap
  Hilbert FIR combined into a 2045-tap Q kernel. I/Q convolutions run in
  parallel across CPU cores; the analytic signal is normalized to
  `--ssb-drive` (default 0.92) with a 5 ms raised-cosine fade at each end.
- Direct-IQ band-pass sigma-delta modulation with `--ssb-damp 0.9999` by
  default and its noise null at the carrier.
- Packed RF generation in a streaming pass: `--save-rf FILE` keeps it,
  otherwise a temporary file in `$TMPDIR` or `/tmp` is used. `--no-tx` stops
  after generation and requires `--save-rf`. Playback uses `txrf` with
  read-only `mmap` and non-cyclic 4 MiB DMA chunks (`--dma-kib` to override).
  Fixed internal audio rate is 24 kS/s. Budget about 25 MB of disk per second
  of airtime at 200 Mbit/s; playback is limited to 4 GiB per file.

`--legacy-ssb`, or an explicit `--phase-rate`, `--rf-rate`, `--gate`,
`--gauss`, `--bt`, a non-`bp` `--ssb-mod`, or `--engine polar` selects the
legacy WAV path. `--voice` forces the default voice path and allows a custom
`--rf-rate`. The voice path cannot be combined with `--wideband-ook`,
`--gate`, `--gauss`, `--engine polar`, or a non-`bp` `--ssb-mod`.

#### Live SSB voice (`--live`)

`--live` streams WAV/MP3 from a file or `-` (compressed audio on stdin)
without materialising a packed RF file. It uses the default voice path
(24 kS/s internal audio, 200 Mbit/s RF, 200 MHz PIO clock) and rejects
`--save-rf`, `--no-tx`, `--legacy-ssb`, and explicit legacy selectors.

- An ffmpeg child decodes continuously to mono 24 kS/s float. The audio thread
  applies the same band-pass + Hilbert kernels as offline generation, plus a
  lookahead peak AGC targeting `--ssb-drive`.
- One 12.5 ms RF block is 300 IQ samples = 2,500,000 bits (312,500 bytes).
  Two blocks form a 625,000-byte (25 ms) cyclic DMA period, and the ring has
  eight periods (5 MB, 200 ms airtime). Startup prefill is 16 produced blocks.
- At EOF the stream submits eight zero periods so valid RF drains before the
  state machine is disabled. A stalled producer is bounded by the committed
  DMA playout: if the next period is not ready while at least half the ring
  airtime remains, TX stops with `DMA underrun: input stalled before cyclic
  ring wrap`, disables the SM before joining threads, and exits nonzero
  without replaying old periods. A driver `EPIPE` cyclic underrun is treated
  as immediate failure on this path.
- SIGINT/SIGTERM stop promptly, terminate the decoder child, and leave no
  transmitter running. Threads are pinned to Pi cores.

### Low-rate and high-rate SSB FSK data

Generate and decode rpptx2 frames as SSB FSK audio:

```sh
python3 tools/make_ssb_fsk_v2_wav.py ...
./rp1tx ssb -f <carrier> -i frame.wav --rf-rate 50000000
hackrf_transfer -r cap.iq -f <carrier+250000> -s 4000000 -n <N> -l 40 -g <vga> -a 0
python3 tools/hackrf_ssb_fsk_v2_rx.py cap.iq 4000000 <bit_rate> 250000
```

The receiver tunes 250 kHz above the carrier so the HackRF DC spike lands
away from the signal. It applies autogain, estimates FSK tones, applies AFC,
and scans timing and baud scale against the rpptx2 preamble/magic/header/CRC.
It can also capture and decode in one step:

```sh
python3 tools/hackrf_ssb_fsk_v2_rx.py --freq 13560000 --capture 8 --bit-rate 50
```

For a wider 5 kHz SSB channel with Gaussian-shaped FSK, use
`tools/make_ssb_gfsk_wav.py` and raise `--phase-rate` (for example, 200 kHz
USB or 196 kHz LSB) with `--rf-rate 200000000 --no-cyclic`. Decode with
`tools/hackrf_ssb_gfsk_rx.py`, using `--target-fs 48000 --tone0 2000
--tone1 4000` for high-rate signals and `--win-frac 0.65` for short leads.

`tools/hackrf_autogain.py` is a standalone gain probe with a 120-count ADC
ceiling and backoff.

### True-SSB Manchester (wideband OOK)

`ssb --wideband-ook` uses a direct-IQ true SSB signal. The rpptx2 frame is
Manchester-coded into +/-1 chips, Gaussian filtered at BT 0.59, high-passed
at 300 Hz, Hilbert-transformed, and 1-bit upconverted at `f_c`.
`--ook-nomc` keeps the true-IQ path without Manchester coding; `--ook-hp HZ`
overrides the high-pass. For `--ook-nomc`, the default high-pass scales with
the bit rate (`0.3*baud`) because its NRZ envelope is unipolar.

Wideband true SSB defaults to non-cyclic DMA. Bursts up to 24 MiB use a single
DMA buffer; longer bursts use a rate-scaled chunked queue. `--cyclic` restores
the cyclic ring and `--dma-kib` sets a chunk or period explicitly. `--duration`
is total airtime: frames repeat back-to-back to fill it, generating at most
one second per DMA cycle.

Below 250 kbit/s the SSB modulator uses its resonator loop. At 250 kbit/s and
above, the RF quantizer uses a 2-tap FIR error-feedback shaper whose noise
null is moved to the opposite sideband; `--ook-ef 0` restores the resonator
and `--ook-notch HZ` overrides the null offset.

### `ook-pio` OOK PIO data link

`rp1tx ook-pio` ports the rpptx2 Pico PIO TX to RP1: SM0 runs `carrier.pio`
at the carrier divider, SM1 runs `ook_mod.pio` and gates the pad with
`out pindirs,1`. The first FIFO word is `pio_clk/baud - 3`; the frame is
packed 32 bits per word, MSB first. A DMA thread pre-fills the FIFO before
enabling the SM, and the gate is held open for the frame air time.

```sh
./rp1tx ook-pio -f 13560000 --baud 3000 --k 8 --mode 2
python3 tools/hackrf_ook_rx.py --freq 13560000 --capture 2 --baud 3000
```

The receiver defaults to a 250 kHz RX LO offset and uses the same LNA-first
autogain and 4 MS/s capture as the FSK receiver. The MAX2837 baseband filter
is selected as the smallest table entry at least `max(1.75 MHz, 2 * baud)`;
override with `--bbw` (Hz). `tools/bbw.py` exposes the same selection rule.
The receiver accepts `--rx-offset` for captures made with a different LO
offset.

For high-rate OOK/AM use higher capture rates (for example 16 or 20 MS/s) and
choose a `--target-fs` appropriate to the baud rate. Integer PIO period
quantisation limits which baud rates are exact; 3 Mbit/s, for example, is not
an integer PIO period at a 200 MHz clock.

### AM/FM (`am-pio`, `fm-pio`)

`am-pio` / `fm-pio` support framed data (`--frame --baud --k --mode`),
tone/WAV/MP3 voice, and live streaming.

```sh
rp1tx am-pio -f 20000000 --frame --baud 1000 --k 8 --mode 2 --am-depth 1.0
rp1tx am-pio -f 75000000 --frame --baud 4000 --k 8 --mode 2 \
             --am-depth 0.5 --gauss --bt 0.5
rp1tx fm-pio -f 20000000 --frame --baud 1000 --k 8 --mode 2 --dev 2500 \
             --gauss --bt 0.5
rp1tx am-pio -f 20000000 --tone 1000 --duration 2 --am-depth 0.8
rp1tx fm-pio -f 20000000 --tone 1000 --duration 2 --dev 2500
```

`am-pio` voice/tone uses the PIO carrier plus a PDM envelope. A 5 kHz tone at
depth 0.5 produces ±5 kHz sidebands; WAV input is 5 kHz low-passed. At 75 MHz
the rounded PIO carrier is 75.073 MHz, so use `--rx-offset 176700` for AM
voice at 75 MHz (`--freq 75073000` in capture mode). FM-PIO and direct-RF AM
use the nominal 250 kHz receiver offset.

`am-pio --live -i file.wav|file.mp3|-` streams AM voice at 24 kS/s decode with
a 5 kHz 255-tap Hamming FIR. The live path defaults to an 8 MS/s PDM rate and
uses a push-pull packed-RF output when the periodic carrier bit pattern fits
in 65,536 PIO cycles. The producer packs 512 KiB RF blocks into an 8-period
cyclic DMA ring with startup prefill; EOF submits eight zero periods to flush
the ring. Rounded legacy carriers in the 55-73 MHz gap, odd-period dividers,
unsupported PIO clocks, and kernels without cyclic DMA fall back to the PIO
gate path. If a packed stream stalls longer than half the ring airtime, TX
stops with a DMA underrun before the ring can wrap and replay old audio.
For 75 MHz, the planner can select a short rational carrier pattern near the
requested frequency (75.000 MHz for a 75 MHz request) when it reduces
close-in carrier-pattern spurs; an explicit 75.073 MHz request retains the
rounded legacy pattern. GPIO drive strength is selected from the carrier
pattern: 0 for rounded dividers with `cdiv >= 465`, 3 for the legacy
`cdiv = 341` carrier, and 2 for other faster carriers.

`fm-pio --live -i file.wav|file.mp3|-` streams NBFM voice at 24 kHz internal
audio with a 3 kHz 255-tap Hamming filter. The modulator is a Q15 fixed-point
error-feedback band-pass sigma-delta whose NTF
`(1 - z^-2)(1 - 2 cos(w0) z^-1 + z^-2)` has zeros at DC, Nyquist, and the
carrier. Each RF block is one period of a 16-period cyclic DMA ring fed
directly from the RF ring; GPIO drive strength is 0.

The default live-FM bit rate is automatic: select the slowest integer PIO
divider `N` in 2..16 for which `200/N Mbit/s` keeps at least 2.8x headroom
above `carrier + deviation`, using an exact rational per-sample schedule and
a block total that is a multiple of 256 bits. If no integer divider
qualifies, retain the fractional `1 + 11/256` clock (191.76 Mbit/s,
639,200-byte periods); at 50 MHz and near fractional-quarter channels this
is the normal automatic choice. At 14.1 MHz, ±2.5 kHz through ±45 kHz
deviations select `/5` (40 Mbit/s, 80,000-byte periods). `--fm-div 0` forces
the fractional clock; `--fm-div 2..16` forces an integer divider. Explicit
integer dividers above 36% carrier/bit-rate are rejected as clamp-unstable.
For deviations above 20 kHz, WBFM uses drive 0.5 and damping 0.9999; NBFM
uses drive 0.9 and damping 1.0.

`--loop` with `fm-pio --live` decodes a regular file (or symlink to one)
once and repeats its PCM in memory through the same filter, modulator, audio
ring, and cyclic DMA ring until stopped; stdin, FIFOs, devices, and other
non-regular inputs are rejected before opening the decoder or PIO. Normal
EOF fades the last 1 ms, drains zero periods, and stops without replay. If
live input stalls, TX stops with
`DMA underrun: input stalled before cyclic ring wrap` before the ring can
replay old RF. SIGINT/SIGTERM stop promptly and disable the SM.

When `--clk-offset` is omitted for `fm-pio --live`, the measured 50 MHz
calibration is scaled with carrier frequency (`-4330 Hz * f_c / 50 MHz`,
-86.6 ppm). An explicit `--clk-offset`, including `0`, overrides it.

### Receiver and measurement helpers

The `tools/` directory includes Python/C helpers for HackRF capture and
analysis (Python 3 with `numpy` and `scipy`; HackRF tools use
`hackrf_transfer`):

- `hackrf_autogain.py`: standalone LNA-first gain probe.
- `hackrf_amfm_rx.py`: AM/FM data and voice receiver (default 4 MS/s).
- `hackrf_ook_rx.py`: envelope OOK receiver.
- `hackrf_ssb_fsk_v2_rx.py`, `hackrf_ssb_gfsk_rx.py`: rpptx2 FSK receivers.
- `hackrf_gauss_rx.py`: Gaussian OOK/AM/FM receiver, including slicer eye SNR.
- `analyze_fm.py`, `analyze_iq.py`, `analyze_ssb_purity.py`,
  `voice_ssb_metrics.py`: spectral/metrics helpers.
- `hackrf_am_stream.c`, `hackrf_nbfm_stream.c`: standalone live streamers.
- `make_ssb_fsk_v2_wav.py`, `make_ssb_fsk_wav.py`, `make_ssb_gfsk_wav.py`:
  rpptx2 FSK waveform generators.

For example:

```sh
python3 tools/hackrf_amfm_rx.py cap.iq 4000000 --mod fm --baud 1000
python3 tools/hackrf_amfm_rx.py cap.iq 4000000 --mod fm --voice out.wav
python3 tools/hackrf_gauss_rx.py cap.iq 4000000 --freq 75000000 --baud 4000 --bt 0.5
```

FM voice reception uses a 1 MS/s discriminator channel with a 200 kHz
low-pass and writes a 48 kHz WAV; FM data uses a 100 kS/s / 20 kHz channel.
For PIO-carrier Gaussian AM/FM, the receiver must use the actual rounded
carrier (for example 75.073 MHz at a 75 MHz request); `hackrf_gauss_rx.py`
computes this from `--freq`. For polar AM/FM use `--carrier -250000`.

### `polar` (experimental, not usable at audio rate)

The polar design toggles the carrier on SM0 and gates the pin direction with
a 1-bit PDM envelope on SM1 while the CPU updates SM0's CLKDIV at the audio
sample rate. The pin sharing is valid, but `PIO_IOC_SM_SET_CLKDIV` goes
through the RP1 firmware mailbox rather than a PCIe register write: measured
unpaced latency is about 1.5-2.1 ms per call (about 480 updates/s), whereas
16 kHz audio requires 62.5 us per update. A kernel/firmware change or a
different clocking scheme would be needed. Until then, use the `rf` engine.

## Why not `piolib`?

`piolib` is the official userspace clone of the Pico SDK PIO API. It is a
good reference and works on RP1, but it is not installed on the tested board.
`rp1tx` implements the small ioctl subset it needs directly. If you prefer
`piolib`, the PIO program and DMA pattern are identical.

## Hardware and legal

GPIO4 is a 3.3 V logic output. Do not connect it directly to an antenna
without a low-pass/band-pass filter and a proper 50 ohm output network. Start
with a dummy load and an attenuator. Transmitting on HF bands may require a
licence; you are responsible for compliance.

The 1-bit RF stream is not a clean analog SSB exciter. Use a band-pass filter
at the carrier and measure harmonics/IMD before connecting an antenna.

## License

`rp1tx` is licensed under the GNU General Public License, version 3 or later
(`GPL-3.0-or-later`). See `LICENSE` for the full text and `NOTICE` for
third-party attribution. `tools/rpptx2/voxdsp.py` retains its upstream
provenance; see `tools/rpptx2/README.md`.

## References

- Raspberry Pi RP1 peripherals datasheet
- `raspberrypi/utils/piolib`
- `RASPIAUDIO/CamillaDSP` Pi 5 RP1 PIO S/PDIF prototype (`out pins,1` + DMA)
- `KubaPro010/rpitx2` (SSB DSP/CLI inspiration)
