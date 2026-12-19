/* rp1_pio.c - userspace wrapper for /dev/pio0 (RP1 PIO) */
#include "rp1_pio.h"

#include <errno.h>
#include <fcntl.h>
#include <stdio.h>
#include <string.h>
#include <sys/ioctl.h>
#include <unistd.h>

#include <misc/rp1_pio_if.h>

/* Cyclic TX support lives in kernel 6.18+; keep the userspace wrapper
 * buildable against the stock 6.12 header and fail cleanly at runtime. */
#ifndef PIO_IOC_SM_CONFIG_XFER_V2
#define RP1_PIO_SM_CONFIG_XFER_FL_DMA_CYCLE (1 << 2)
struct rp1_pio_sm_config_xfer_v2_args {
    uint16_t sm;
    uint16_t dir;
    uint32_t flags;
    uint32_t buf_size;
    uint32_t buf_count;
};
#define PIO_IOC_SM_CONFIG_XFER_V2 \
    _IOW(PIO_IOC_MAGIC, 4, struct rp1_pio_sm_config_xfer_v2_args)
#endif

static int do_ioctl(int fd, unsigned long req, void *arg, const char *what)
{
    int ret = ioctl(fd, req, arg);
    if (ret < 0) {
        if (errno != EINTR)
            fprintf(stderr, "rp1_pio: %s failed: %s\n", what, strerror(errno));
        return -1;
    }
    return ret;
}

int rp1_open(rp1_pio_t *p, int pin)
{
    memset(p, 0, sizeof(*p));
    p->fd = open("/dev/pio0", O_RDWR | O_CLOEXEC);
    if (p->fd < 0) {
        fprintf(stderr, "rp1_pio: open /dev/pio0: %s\n", strerror(errno));
        return -1;
    }
    p->pin = pin;
    return 0;
}

void rp1_close(rp1_pio_t *p)
{
    if (p->fd >= 0)
        close(p->fd);
    p->fd = -1;
}

int rp1_claim(rp1_pio_t *p, uint16_t mask)
{
    struct rp1_pio_sm_claim_args a = { .mask = mask };
    return do_ioctl(p->fd, PIO_IOC_SM_CLAIM, &a, "SM_CLAIM");
}

int rp1_unclaim(rp1_pio_t *p, uint16_t mask)
{
    struct rp1_pio_sm_claim_args a = { .mask = mask };
    return do_ioctl(p->fd, PIO_IOC_SM_UNCLAIM, &a, "SM_UNCLAIM");
}

int rp1_add_program(rp1_pio_t *p, uint16_t origin,
                    const uint16_t *instrs, unsigned num_instrs)
{
    struct rp1_pio_add_program_args a;
    if (num_instrs == 0 || num_instrs > RP1_PIO_MAX_INSTR)
        return -1;
    memset(&a, 0, sizeof(a));
    a.num_instrs = (uint16_t)num_instrs;
    a.origin = origin;
    memcpy(a.instrs, instrs, num_instrs * sizeof(uint16_t));
    return do_ioctl(p->fd, PIO_IOC_ADD_PROGRAM, &a, "ADD_PROGRAM");
}

int rp1_remove_program(rp1_pio_t *p, uint16_t origin, unsigned num_instrs)
{
    struct rp1_pio_remove_program_args a = {
        .origin = origin, .num_instrs = (uint16_t)num_instrs
    };
    return do_ioctl(p->fd, PIO_IOC_REMOVE_PROGRAM, &a, "REMOVE_PROGRAM");
}

int rp1_sm_init(rp1_pio_t *p, unsigned sm, uint16_t initial_pc,
                uint32_t clkdiv, uint32_t execctrl,
                uint32_t shiftctrl, uint32_t pinctrl)
{
    struct rp1_pio_sm_init_args a = {
        .sm = (uint16_t)sm,
        .initial_pc = initial_pc,
        .config = {
            .clkdiv = clkdiv,
            .execctrl = execctrl,
            .shiftctrl = shiftctrl,
            .pinctrl = pinctrl,
        },
    };
    return do_ioctl(p->fd, PIO_IOC_SM_INIT, &a, "SM_INIT");
}

int rp1_sm_set_config(rp1_pio_t *p, unsigned sm,
                      uint32_t clkdiv, uint32_t execctrl,
                      uint32_t shiftctrl, uint32_t pinctrl)
{
    struct rp1_pio_sm_set_config_args a = {
        .sm = (uint16_t)sm,
        .rsvd = 0,
        .config = {
            .clkdiv = clkdiv,
            .execctrl = execctrl,
            .shiftctrl = shiftctrl,
            .pinctrl = pinctrl,
        },
    };
    return do_ioctl(p->fd, PIO_IOC_SM_SET_CONFIG, &a, "SM_SET_CONFIG");
}

int rp1_set_clkdiv(rp1_pio_t *p, unsigned sm, uint16_t div_int, uint8_t div_frac)
{
    struct rp1_pio_sm_set_clkdiv_args a = {
        .sm = (uint16_t)sm, .div_int = div_int, .div_frac = div_frac, .rsvd = 0
    };
    return do_ioctl(p->fd, PIO_IOC_SM_SET_CLKDIV, &a, "SM_SET_CLKDIV");
}

int rp1_set_pins(rp1_pio_t *p, unsigned sm, uint32_t values, uint32_t mask)
{
    struct rp1_pio_sm_set_pins_args a = {
        .sm = (uint16_t)sm, .rsvd = 0, .values = values, .mask = mask
    };
    return do_ioctl(p->fd, PIO_IOC_SM_SET_PINS, &a, "SM_SET_PINS");
}

int rp1_set_pindirs(rp1_pio_t *p, unsigned sm, uint32_t dirs, uint32_t mask)
{
    struct rp1_pio_sm_set_pindirs_args a = {
        .sm = (uint16_t)sm, .rsvd = 0, .dirs = dirs, .mask = mask
    };
    return do_ioctl(p->fd, PIO_IOC_SM_SET_PINDIRS, &a, "SM_SET_PINDIRS");
}

int rp1_set_enabled(rp1_pio_t *p, uint16_t mask, int enable)
{
    struct rp1_pio_sm_set_enabled_args a = {
        .mask = mask, .enable = (uint8_t)!!enable, .rsvd = 0
    };
    return do_ioctl(p->fd, PIO_IOC_SM_SET_ENABLED, &a, "SM_SET_ENABLED");
}

int rp1_enable_sync(rp1_pio_t *p, uint16_t mask)
{
    struct rp1_pio_sm_enable_sync_args a = { .mask = mask };
    return do_ioctl(p->fd, PIO_IOC_SM_ENABLE_SYNC, &a, "SM_ENABLE_SYNC");
}

int rp1_sm_restart(rp1_pio_t *p, uint16_t mask)
{
    struct rp1_pio_sm_restart_args a = { .mask = mask };
    return do_ioctl(p->fd, PIO_IOC_SM_RESTART, &a, "SM_RESTART");
}

int rp1_sm_put(rp1_pio_t *p, unsigned sm, uint32_t data, int blocking)
{
    struct rp1_pio_sm_put_args a = {
        .sm = (uint16_t)sm, .blocking = (uint8_t)!!blocking, .rsvd = 0, .data = data
    };
    return do_ioctl(p->fd, PIO_IOC_SM_PUT, &a, "SM_PUT");
}

int rp1_sm_get(rp1_pio_t *p, unsigned sm, uint32_t *data, int blocking)
{
    struct rp1_pio_sm_get_args a = {
        .sm = (uint16_t)sm, .blocking = (uint8_t)!!blocking, .rsvd = 0
    };
    int ret = ioctl(p->fd, PIO_IOC_SM_GET, &a);
    if (ret < 0) {
        fprintf(stderr, "rp1_pio: SM_GET failed: %s\n", strerror(errno));
        return -1;
    }
    *data = a.data;
    return 0;
}

int rp1_fifo_state(rp1_pio_t *p, unsigned sm, int tx,
                   uint16_t *level, uint8_t *empty, uint8_t *full)
{
    struct rp1_pio_sm_fifo_state_args a = {
        .sm = (uint16_t)sm, .tx = (uint8_t)!!tx, .rsvd = 0
    };
    int ret = ioctl(p->fd, PIO_IOC_SM_FIFO_STATE, &a);
    if (ret < 0) {
        fprintf(stderr, "rp1_pio: SM_FIFO_STATE failed: %s\n", strerror(errno));
        return -1;
    }
    if (level)
        *level = a.level;
    if (empty)
        *empty = a.empty;
    if (full)
        *full = a.full;
    return 0;
}

int rp1_config_xfer(rp1_pio_t *p, unsigned sm, unsigned dir,
                    uint32_t buf_size, uint32_t buf_count)
{
    struct rp1_pio_sm_config_xfer32_args a = {
        .sm = (uint16_t)sm, .dir = (uint16_t)dir,
        .buf_size = buf_size, .buf_count = buf_count
    };
    return do_ioctl(p->fd, PIO_IOC_SM_CONFIG_XFER32, &a, "SM_CONFIG_XFER32");
}

int rp1_config_xfer_cyclic(rp1_pio_t *p, unsigned sm, unsigned dir,
                           uint32_t period_bytes, uint32_t periods)
{
    struct rp1_pio_sm_config_xfer_v2_args a = {
        .sm = (uint16_t)sm, .dir = (uint16_t)dir,
        .flags = RP1_PIO_SM_CONFIG_XFER_FL_DMA_CYCLE,
        .buf_size = period_bytes, .buf_count = periods
    };
    int ret = ioctl(p->fd, PIO_IOC_SM_CONFIG_XFER_V2, &a);
    if (ret < 0) {
        if (errno != ENOTTY && errno != EINVAL)
            fprintf(stderr, "rp1_pio: SM_CONFIG_XFER_V2 failed: %s\n",
                    strerror(errno));
        return -1;
    }
    /* 6.18.67 returns the positive DMA cookie here, not 0. */
    return 0;
}

int rp1_set_dmactrl(rp1_pio_t *p, unsigned sm, int is_tx, uint32_t ctrl)
{
    struct rp1_pio_sm_set_dmactrl_args a = {
        .sm = (uint16_t)sm, .is_tx = (uint8_t)!!is_tx, .rsvd = 0, .ctrl = ctrl
    };
    return do_ioctl(p->fd, PIO_IOC_SM_SET_DMACTRL, &a, "SM_SET_DMACTRL");
}

int rp1_xfer_data(rp1_pio_t *p, unsigned sm, unsigned dir,
                  void *data, uint32_t bytes)
{
    struct rp1_pio_sm_xfer_data32_args a = {
        .sm = (uint16_t)sm, .dir = (uint16_t)dir,
        .data_bytes = bytes, .data = data
    };
    return do_ioctl(p->fd, PIO_IOC_SM_XFER_DATA32, &a, "SM_XFER_DATA32");
}

static int cyclic_stopped(rp1_stop_fn should_stop, void *stop_ctx)
{
    return should_stop && should_stop(stop_ctx);
}

static int cyclic_xfer_stoppable(rp1_pio_t *p, unsigned sm, unsigned dir,
                                 void *data, uint32_t bytes,
                                 uint32_t period_bytes,
                                 rp1_stop_fn should_stop, void *stop_ctx,
                                 int retry_epipe)
{
    if (!p || !data || period_bytes == 0) {
        errno = EINVAL;
        return -1;
    }
    uint8_t *ptr = data;
    unsigned retries = 0;
    while (bytes) {
        if (cyclic_stopped(should_stop, stop_ctx)) {
            errno = ECANCELED;
            return -1;
        }
        uint32_t chunk = bytes < period_bytes ? bytes : period_bytes;
        struct rp1_pio_sm_xfer_data32_args a = {
            .sm = (uint16_t)sm, .dir = (uint16_t)dir,
            .data_bytes = chunk, .data = ptr
        };
        if (ioctl(p->fd, PIO_IOC_SM_XFER_DATA32, &a) < 0) {
            int err = errno;
            if (err == EINTR) {
                /* Signals stop the caller; let it observe its stop flag. */
                if (cyclic_stopped(should_stop, stop_ctx)) {
                    errno = ECANCELED;
                    return -1;
                }
                continue;
            }
            if (err == EPIPE && retry_epipe && retries++ < 8) {
                /* Ring underran; the driver resynchronised.  Resend this
                 * period after giving the DMA a moment to catch up. */
                usleep(2000);
                if (cyclic_stopped(should_stop, stop_ctx)) {
                    errno = ECANCELED;
                    return -1;
                }
                continue;
            }
            errno = err;
            fprintf(stderr, "rp1_pio: cyclic SM_XFER_DATA32 failed: %s\n",
                    strerror(err));
            return -1;
        }
        retries = 0;
        ptr += chunk;
        bytes -= chunk;
    }
    return 0;
}

int rp1_xfer_data_cyclic_stoppable(rp1_pio_t *p, unsigned sm, unsigned dir,
                                   void *data, uint32_t bytes,
                                   uint32_t period_bytes,
                                   rp1_stop_fn should_stop, void *stop_ctx)
{
    return cyclic_xfer_stoppable(p, sm, dir, data, bytes, period_bytes,
                                 should_stop, stop_ctx, 1);
}

int rp1_xfer_data_cyclic_strict(rp1_pio_t *p, unsigned sm, unsigned dir,
                                void *data, uint32_t bytes,
                                uint32_t period_bytes,
                                rp1_stop_fn should_stop, void *stop_ctx)
{
    return cyclic_xfer_stoppable(p, sm, dir, data, bytes, period_bytes,
                                 should_stop, stop_ctx, 0);
}

int rp1_xfer_data_cyclic(rp1_pio_t *p, unsigned sm, unsigned dir,
                         void *data, uint32_t bytes, uint32_t period_bytes)
{
    return rp1_xfer_data_cyclic_stoppable(p, sm, dir, data, bytes,
                                          period_bytes, NULL, NULL);
}

int rp1_gpio_init(rp1_pio_t *p, int gpio)
{
    struct rp1_gpio_init_args a = { .gpio = (uint16_t)gpio };
    return do_ioctl(p->fd, PIO_IOC_GPIO_INIT, &a, "GPIO_INIT");
}

int rp1_gpio_func(rp1_pio_t *p, int gpio, int fn)
{
    struct rp1_gpio_set_function_args a = {
        .gpio = (uint16_t)gpio, .fn = (uint16_t)fn
    };
    return do_ioctl(p->fd, PIO_IOC_GPIO_SET_FUNCTION, &a, "GPIO_SET_FUNCTION");
}

int rp1_gpio_pulls(rp1_pio_t *p, int gpio, int up, int down)
{
    struct rp1_gpio_set_pulls_args a = {
        .gpio = (uint16_t)gpio, .up = (uint8_t)!!up, .down = (uint8_t)!!down
    };
    return do_ioctl(p->fd, PIO_IOC_GPIO_SET_PULLS, &a, "GPIO_SET_PULLS");
}

int rp1_gpio_input_enable(rp1_pio_t *p, int gpio, int enabled)
{
    struct rp1_gpio_set_args a = {
        .gpio = (uint16_t)gpio, .value = (uint16_t)!!enabled
    };
    return do_ioctl(p->fd, PIO_IOC_GPIO_SET_INPUT_ENABLED, &a, "GPIO_SET_INPUT_ENABLED");
}

int rp1_gpio_drive(rp1_pio_t *p, int gpio, int strength)
{
    struct rp1_gpio_set_args a = {
        .gpio = (uint16_t)gpio, .value = (uint16_t)strength
    };
    return do_ioctl(p->fd, PIO_IOC_GPIO_SET_DRIVE_STRENGTH, &a, "GPIO_SET_DRIVE_STRENGTH");
}

int rp1_read_hw(rp1_pio_t *p, uint32_t addr, void *data, uint32_t len)
{
    struct rp1_access_hw_args a = { .addr = addr, .len = len, .data = data };
    return do_ioctl(p->fd, PIO_IOC_READ_HW, &a, "READ_HW");
}

uint32_t rp1_clkdiv(uint32_t div_int, uint32_t div_frac)
{
    return ((div_int & 0xffffu) << 16) | ((div_frac & 0xffu) << 8);
}

uint32_t rp1_pinctrl(unsigned out_base, unsigned out_count,
                     unsigned set_base, unsigned set_count,
                     unsigned in_base)
{
    return ((out_base & 0x1fu) << 0) |
           ((set_base & 0x1fu) << 5) |
           ((in_base & 0x1fu) << 15) |
           ((out_count & 0x3fu) << 20) |
           ((set_count & 0x7u) << 26);
}

uint32_t rp1_execctrl(unsigned wrap_top, unsigned wrap_bottom)
{
    return ((wrap_top & 0x1fu) << 12) | ((wrap_bottom & 0x1fu) << 7);
}

uint32_t rp1_shiftctrl(int autopull, int pull_thresh,
                       int autopush, int push_thresh,
                       int out_shiftdir)
{
    return ((autopull ? 1u : 0u) << 17) |
           ((uint32_t)(pull_thresh & 0x1fu) << 25) |
           ((autopush ? 1u : 0u) << 16) |
           ((uint32_t)(push_thresh & 0x1fu) << 20) |
           ((out_shiftdir ? 1u : 0u) << 19);
}
