/* pio_programs.h - hand-assembled PIO programs (RP2040-compatible encoding) */
#ifndef PIO_PROGRAMS_H
#define PIO_PROGRAMS_H

#include <stdint.h>

/* Instruction encodings */
#define PIO_SET_PINS_1      0xE001u  /* set pins, 1 */
#define PIO_SET_PINS_0      0xE000u  /* set pins, 0 */
#define PIO_SET_PINDIRS_1   0xE081u  /* set pindirs, 1 */
#define PIO_SET_PINDIRS_0   0xE080u  /* set pindirs, 0 */
#define PIO_OUT_PINDIRS_1   0x6081u  /* out pindirs, 1 */
#define PIO_OUT_PINS_1      0x6001u  /* out pins, 1 */
#define PIO_PULL_BLOCK      0x80A0u  /* pull block */
#define PIO_PUSH_BLOCK      0x8020u  /* push block */
#define PIO_MOV_X_OSR       0xA027u  /* mov x, osr */
#define PIO_WAIT_1_PIN_0    0x20A0u  /* wait 1 pin 0 */
#define PIO_WAIT_0_PIN_0    0x2020u  /* wait 0 pin 0 */
#define PIO_WAIT_1_GPIO(g)  (0x2080u | ((g) & 0x1Fu)) /* wait 1 gpio g */
#define PIO_WAIT_0_GPIO(g)  (0x2000u | ((g) & 0x1Fu)) /* wait 0 gpio g */
#define PIO_JMP_X_DEC(a)    (0x0040u | ((a) & 0x1Fu))

/* Instruction memory layout (single PIO instance, 32 words). */
#define PIO_CARRIER_ORIGIN  0u
#define PIO_CARRIER_LEN     2u
#define PIO_PDM_ORIGIN      2u
#define PIO_PDM_LEN         1u
#define PIO_COUNTER_ORIGIN  8u
#define PIO_COUNTER_LEN     6u
#define PIO_RF_ORIGIN       16u
#define PIO_RF_LEN          1u
#define PIO_RX_ORIGIN       20u
#define PIO_RX_LEN          1u
#define PIO_OOK_ORIGIN      21u
#define PIO_OOK_LEN         8u

static const uint16_t pio_carrier_prog[PIO_CARRIER_LEN] = {
    PIO_SET_PINS_1,
    PIO_SET_PINS_0,
};

/* out pindirs, 1 ; wrap */
static const uint16_t pio_pdm_prog[PIO_PDM_LEN] = {
    PIO_OUT_PINDIRS_1,
};

/* out pins, 1 ; wrap.  MSB-first, 32 bits per FIFO word. */
static const uint16_t pio_rf_prog[PIO_RF_LEN] = {
    PIO_OUT_PINS_1,
};

/* in pins, 1 ; wrap.  autopush packs 32 bits per FIFO word. */
static const uint16_t pio_rx_prog[PIO_RX_LEN] = {
    0x4001u,
};

/* rpptx2 ook_mod.pio, unchanged RP2040 encoding.
 * First FIFO word: delay count (pio_clk/baud - 3).
 * Then 32 data bits per word, MSB first, gating the carrier via pindirs.
 * Wrap target is origin+2, wrap is origin+7. */
static const uint16_t pio_ook_prog[PIO_OOK_LEN] = {
    0x80A0u, /* pull block */
    0xA0C7u, /* mov isr, osr */
    0x80A0u, /* pull block   <- wrap target */
    0xE05Fu, /* set y, 31 */
    0x6081u, /* out pindirs, 1 */
    0xA026u, /* mov x, isr */
    0x0046u, /* jmp x--, 6 */
    0x0084u, /* jmp y--, 4 */
};

/*
 * Counter / edge detector:
 *   pull block
 *   mov x, osr
 * loop:
 *   wait 1 pin 0
 *   wait 0 pin 0
 *   jmp x-- loop
 *   push block
 */
static inline void pio_counter_prog(uint16_t origin, uint16_t out[PIO_COUNTER_LEN])
{
    out[0] = PIO_PULL_BLOCK;
    out[1] = PIO_MOV_X_OSR;
    out[2] = PIO_WAIT_1_PIN_0;
    out[3] = PIO_WAIT_0_PIN_0;
    out[4] = PIO_JMP_X_DEC(origin + 2u);
    out[5] = PIO_PUSH_BLOCK;
}

/* Same counter, but WAIT uses the absolute GPIO number instead of IN_BASE. */
static inline void pio_counter_gpio_prog(uint16_t origin, unsigned gpio,
                                         uint16_t out[PIO_COUNTER_LEN])
{
    out[0] = PIO_PULL_BLOCK;
    out[1] = PIO_MOV_X_OSR;
    out[2] = PIO_WAIT_1_GPIO(gpio);
    out[3] = PIO_WAIT_0_GPIO(gpio);
    out[4] = PIO_JMP_X_DEC(origin + 2u);
    out[5] = PIO_PUSH_BLOCK;
}

/* Carrier frequency = pio_clock / (2 * divider). */
static inline uint32_t pio_divider_from_freq(double pio_clock, double freq)
{
    double d = pio_clock / (2.0 * freq);
    if (d < 1.0)
        d = 1.0;
    if (d > 65535.0 + 255.0 / 256.0)
        d = 65535.0 + 255.0 / 256.0;
    return (uint32_t)(d * 256.0 + 0.5);
}

#endif
