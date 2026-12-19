/* rp1_pio.h - minimal userspace wrapper for the RP1 PIO driver (/dev/pio0) */
#ifndef RP1_PIO_H
#define RP1_PIO_H

#include <stdint.h>
#include <stddef.h>

#define RP1_PIO_MAX_SM 4
#define RP1_PIO_MAX_INSTR 32

typedef struct {
    int fd;
    int pin;
} rp1_pio_t;

/* Open /dev/pio0 and claim no state machines yet. */
int rp1_open(rp1_pio_t *p, int pin);
void rp1_close(rp1_pio_t *p);

/* State machine claim / release (mask of SM bits). */
int rp1_claim(rp1_pio_t *p, uint16_t mask);
int rp1_unclaim(rp1_pio_t *p, uint16_t mask);

/* Instruction memory. Returns the origin used, or -1 on error. */
int rp1_add_program(rp1_pio_t *p, uint16_t origin,
                    const uint16_t *instrs, unsigned num_instrs);
int rp1_remove_program(rp1_pio_t *p, uint16_t origin, unsigned num_instrs);

/* SM configuration. */
int rp1_sm_init(rp1_pio_t *p, unsigned sm, uint16_t initial_pc,
                uint32_t clkdiv, uint32_t execctrl,
                uint32_t shiftctrl, uint32_t pinctrl);
int rp1_sm_set_config(rp1_pio_t *p, unsigned sm,
                      uint32_t clkdiv, uint32_t execctrl,
                      uint32_t shiftctrl, uint32_t pinctrl);
int rp1_set_clkdiv(rp1_pio_t *p, unsigned sm, uint16_t div_int, uint8_t div_frac);
int rp1_set_pins(rp1_pio_t *p, unsigned sm, uint32_t values, uint32_t mask);
int rp1_set_pindirs(rp1_pio_t *p, unsigned sm, uint32_t dirs, uint32_t mask);
int rp1_set_enabled(rp1_pio_t *p, uint16_t mask, int enable);
int rp1_enable_sync(rp1_pio_t *p, uint16_t mask);
int rp1_sm_restart(rp1_pio_t *p, uint16_t mask);

/* FIFO access. */
int rp1_sm_put(rp1_pio_t *p, unsigned sm, uint32_t data, int blocking);
int rp1_sm_get(rp1_pio_t *p, unsigned sm, uint32_t *data, int blocking);
int rp1_fifo_state(rp1_pio_t *p, unsigned sm, int tx,
                   uint16_t *level, uint8_t *empty, uint8_t *full);

/* DMA-backed FIFO transfers (userspace API is synchronous). */
int rp1_config_xfer(rp1_pio_t *p, unsigned sm, unsigned dir,
                    uint32_t buf_size, uint32_t buf_count);
int rp1_config_xfer_cyclic(rp1_pio_t *p, unsigned sm, unsigned dir,
                           uint32_t period_bytes, uint32_t periods);
int rp1_set_dmactrl(rp1_pio_t *p, unsigned sm, int is_tx, uint32_t ctrl);
int rp1_xfer_data(rp1_pio_t *p, unsigned sm, unsigned dir,
                  void *data, uint32_t bytes);
typedef int (*rp1_stop_fn)(void *ctx);
int rp1_xfer_data_cyclic(rp1_pio_t *p, unsigned sm, unsigned dir,
                         void *data, uint32_t bytes, uint32_t period_bytes);
/* Like the above, but returns -1 with errno ECANCELED if should_stop()
 * becomes true while waiting for an interrupted ioctl to be retried. */
int rp1_xfer_data_cyclic_stoppable(rp1_pio_t *p, unsigned sm, unsigned dir,
                                   void *data, uint32_t bytes,
                                   uint32_t period_bytes,
                                   rp1_stop_fn should_stop, void *stop_ctx);
/* As stoppable, but returns -1 with errno EPIPE immediately when the
 * driver reports a cyclic underrun instead of backing off and resending.
 * Used where replaying an old period would cross a phase boundary. */
int rp1_xfer_data_cyclic_strict(rp1_pio_t *p, unsigned sm, unsigned dir,
                                void *data, uint32_t bytes,
                                uint32_t period_bytes,
                                rp1_stop_fn should_stop, void *stop_ctx);

/* GPIO / PIO register helpers. */
int rp1_gpio_init(rp1_pio_t *p, int gpio);
int rp1_gpio_func(rp1_pio_t *p, int gpio, int fn);
int rp1_gpio_pulls(rp1_pio_t *p, int gpio, int up, int down);
int rp1_gpio_input_enable(rp1_pio_t *p, int gpio, int enabled);
int rp1_gpio_drive(rp1_pio_t *p, int gpio, int strength);
int rp1_read_hw(rp1_pio_t *p, uint32_t addr, void *data, uint32_t len);

/* Configuration encoders (RP2040-compatible layouts). */
uint32_t rp1_clkdiv(uint32_t div_int, uint32_t div_frac);
uint32_t rp1_pinctrl(unsigned out_base, unsigned out_count,
                     unsigned set_base, unsigned set_count,
                     unsigned in_base);
uint32_t rp1_execctrl(unsigned wrap_top, unsigned wrap_bottom);
uint32_t rp1_shiftctrl(int autopull, int pull_thresh,
                       int autopush, int push_thresh,
                       int out_shiftdir);

#endif
