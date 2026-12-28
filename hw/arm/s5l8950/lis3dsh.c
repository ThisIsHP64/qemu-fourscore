/*
 * fourscore st lis3dsh accelerometer
 *
 * the ios 7.0.6 AppleEmbeddedNewAccelerometer kext (kernelcache 0x80c0e000, class AppleAP3DSH) reads the chip in
 * one of two ways. for slow updates, such as the interface turning, it polls one sample at a time. for updates
 * every 10 ms or faster it lets the chip collect samples in its fifo, waits for int1, and reads as many samples as
 * the fifo reports in one transfer. it takes a count at or below the watermark for a false alarm, so int1 rises
 * only above it. the shake detector (registers 0x40 to 0x5f) is only stored.
 *
 * the output is a resting device: 1 g of gravity along the axis the host side rotation selects. the device tree
 * maps the chip's axes to the phone's (out = x, y, -z), so upright portrait (phone y = -1 g) is chip y = -1 g.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/bitops.h"
#include "qemu/module.h"
#include "qemu/timer.h"
#include "hw/arm/s5l8950/lis3dsh.h"
#include "hw/core/irq.h"
#include "hw/core/qdev-properties.h"
#include "migration/vmstate.h"

#define REG_OUT_T           0x0c
#define REG_INFO1           0x0d
#define REG_WHO_AM_I        0x0f
#define REG_CTRL4           0x20
#define REG_CTRL3           0x23
#define REG_CTRL5           0x24
#define REG_CTRL6           0x25
#define REG_STATUS          0x27
#define REG_OUT_X_L         0x28
#define REG_OUT_Z_H         0x2d
#define REG_FIFO_CTRL       0x2e
#define REG_FIFO_SRC        0x2f

#define INFO1_VALUE         0x21
#define WHO_AM_I_VALUE      0x3f
/* degrees below 36: the driver works out 25 */
#define OUT_T_VALUE         11
#define CTRL4_RESET         0x07
#define CTRL3_INT1_EN       (1u << 3)
#define CTRL6_BOOT          (1u << 7)
#define CTRL6_FIFO_EN       (1u << 6)
#define CTRL6_ADD_INC       (1u << 4)
#define CTRL6_P1_EMPTY      (1u << 3)
#define CTRL6_P1_WTM        (1u << 2)
#define CTRL6_P1_OVERRUN    (1u << 1)
#define STATUS_ZYXDA        0x0f
#define FIFO_SRC_WTM        (1u << 7)
#define FIFO_SRC_OVERRUN    (1u << 6)
#define FIFO_SRC_EMPTY      (1u << 5)
#define FIFO_DEPTH          32

/* what one count is worth at each full scale (2, 4, 6, 8, and 16 g), in 0.01 mg, as the driver converts it */
static const uint8_t count_weight[] = { 6, 12, 18, 24, 49 };
#define GRAVITY             100000

/* time between two samples for each output rate the driver selects, 3.125 to 1600 hz */
static const int64_t sample_period_ns[16] = {
    [1] = 320000000, [2] = 160000000, [3] = 80000000, [4] = 40000000, [5] = 20000000,
    [6] = 10000000, [7] = 2500000, [8] = 1250000, [9] = 625000,
};

static uint8_t *lis3dsh_regs(LIS3DSHState *s)
{
    return FOURSCORE_I2C_REGFILE(s)->regs;
}

static unsigned lis3dsh_fifo_level(const LIS3DSHState *s)
{
    if (!s->fifo_period_ns) {
        return 0;
    }
    return MIN((qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) - s->fifo_base_ns) / s->fifo_period_ns, FIFO_DEPTH);
}

static uint8_t lis3dsh_fifo_status(LIS3DSHState *s)
{
    unsigned level = lis3dsh_fifo_level(s);

    return (level > extract32(lis3dsh_regs(s)[REG_FIFO_CTRL], 0, 5) ? FIFO_SRC_WTM : 0) |
           (level == FIFO_DEPTH ? FIFO_SRC_OVERRUN : 0) |
           (level ? 0 : FIFO_SRC_EMPTY) |
           MIN(level, FIFO_DEPTH - 1);
}

static void lis3dsh_update_int1(LIS3DSHState *s)
{
    const uint8_t *regs = lis3dsh_regs(s);
    uint8_t status = lis3dsh_fifo_status(s);
    uint8_t enabled = regs[REG_CTRL6];
    bool level = (regs[REG_CTRL3] & CTRL3_INT1_EN) && s->fifo_period_ns &&
                 (((enabled & CTRL6_P1_WTM) && (status & FIFO_SRC_WTM)) ||
                  ((enabled & CTRL6_P1_OVERRUN) && (status & FIFO_SRC_OVERRUN)) ||
                  ((enabled & CTRL6_P1_EMPTY) && (status & FIFO_SRC_EMPTY)));

    qemu_set_irq(s->int1, level);
    if (s->fifo_period_ns && (regs[REG_CTRL3] & CTRL3_INT1_EN) && !(status & FIFO_SRC_OVERRUN)) {
        /* the state next changes when the watermark is passed, and after that when the fifo is full */
        unsigned next = status & FIFO_SRC_WTM ? FIFO_DEPTH : extract32(regs[REG_FIFO_CTRL], 0, 5) + 1;

        timer_mod(s->fifo_timer, s->fifo_base_ns + next * s->fifo_period_ns);
    } else {
        timer_del(s->fifo_timer);
    }
}

static void lis3dsh_fifo_timer(void *opaque)
{
    lis3dsh_update_int1(opaque);
}

static void lis3dsh_configure_fifo(LIS3DSHState *s)
{
    const uint8_t *regs = lis3dsh_regs(s);
    bool on = (regs[REG_CTRL6] & CTRL6_FIFO_EN) && extract32(regs[REG_FIFO_CTRL], 5, 3);
    int64_t period = on ? sample_period_ns[regs[REG_CTRL4] >> 4] : 0;

    if (period != s->fifo_period_ns) {
        s->fifo_period_ns = period;
        s->fifo_base_ns = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    }
    lis3dsh_update_int1(s);
}

static void lis3dsh_fifo_pop(LIS3DSHState *s)
{
    unsigned level = lis3dsh_fifo_level(s);

    if (level == FIFO_DEPTH) {
        /* a full fifo has dropped its oldest samples, so it holds the last 32 */
        s->fifo_base_ns = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) - (FIFO_DEPTH - 1) * s->fifo_period_ns;
    } else if (level) {
        s->fifo_base_ns += s->fifo_period_ns;
    }
    lis3dsh_update_int1(s);
}

static uint8_t lis3dsh_output(LIS3DSHState *s, unsigned n)
{
    static const int8_t axes[4][3] = { { 0, -1, 0 }, { 1, 0, 0 }, { 0, 1, 0 }, { -1, 0, 0 } };
    unsigned scale = MIN(extract32(lis3dsh_regs(s)[REG_CTRL5], 3, 3), ARRAY_SIZE(count_weight) - 1);
    int value = axes[s->rotation / 90 % 4][n / 2] * (GRAVITY / count_weight[scale]);

    return (uint16_t)value >> (n & 1 ? 8 : 0);
}

static void lis3dsh_pre_read(FourscoreI2CRegfileState *r, uint8_t reg)
{
    LIS3DSHState *s = LIS3DSH(r);

    if (reg >= REG_OUT_X_L && reg <= REG_OUT_Z_H) {
        r->regs[reg] = lis3dsh_output(s, reg - REG_OUT_X_L);
    } else if (reg == REG_FIFO_SRC) {
        r->regs[reg] = lis3dsh_fifo_status(s);
    }
}

static void lis3dsh_post_read(FourscoreI2CRegfileState *r, uint8_t reg)
{
    LIS3DSHState *s = LIS3DSH(r);

    if (reg == REG_OUT_Z_H && s->fifo_period_ns) {
        lis3dsh_fifo_pop(s);
        /* one long read goes through all samples: the register file steps on to the next one's first byte */
        r->ptr = REG_OUT_X_L - 1;
    }
}

static void lis3dsh_post_write(FourscoreI2CRegfileState *r, uint8_t reg, uint8_t value)
{
    switch (reg) {
    case REG_OUT_T:
        r->regs[reg] = OUT_T_VALUE;
        break;
    case REG_INFO1:
        r->regs[reg] = INFO1_VALUE;
        break;
    case REG_WHO_AM_I:
        r->regs[reg] = WHO_AM_I_VALUE;
        break;
    case REG_STATUS:
        r->regs[reg] = STATUS_ZYXDA;
        break;
    case REG_CTRL6:
        r->regs[reg] &= ~CTRL6_BOOT;
        /* fall through */
    case REG_CTRL3:
    case REG_CTRL4:
    case REG_FIFO_CTRL:
        lis3dsh_configure_fifo(LIS3DSH(r));
        break;
    default:
        break;
    }
}

static void lis3dsh_reset_regs(FourscoreI2CRegfileState *r)
{
    /* rotation is how the user holds the phone, so a reset keeps it */
    r->regs[REG_OUT_T] = OUT_T_VALUE;
    r->regs[REG_INFO1] = INFO1_VALUE;
    r->regs[REG_WHO_AM_I] = WHO_AM_I_VALUE;
    r->regs[REG_CTRL4] = CTRL4_RESET;
    r->regs[REG_CTRL6] = CTRL6_ADD_INC;
    r->regs[REG_STATUS] = STATUS_ZYXDA;
    lis3dsh_configure_fifo(LIS3DSH(r));
}

static void lis3dsh_init(Object *obj)
{
    LIS3DSHState *s = LIS3DSH(obj);

    s->fifo_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, lis3dsh_fifo_timer, s);
    object_property_add_uint32_ptr(obj, "rotation", &s->rotation, OBJ_PROP_FLAG_READWRITE);
    qdev_init_gpio_out_named(DEVICE(obj), &s->int1, "int1", 1);
}

static void lis3dsh_finalize(Object *obj)
{
    timer_free(LIS3DSH(obj)->fifo_timer);
}

static const VMStateDescription lis3dsh_vmstate = {
    .name = TYPE_LIS3DSH,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_STRUCT(parent_obj, LIS3DSHState, 1, fourscore_i2c_regfile_vmstate, FourscoreI2CRegfileState),
        VMSTATE_UINT32(rotation, LIS3DSHState),
        VMSTATE_TIMER_PTR(fifo_timer, LIS3DSHState),
        VMSTATE_INT64(fifo_period_ns, LIS3DSHState),
        VMSTATE_INT64(fifo_base_ns, LIS3DSHState),
        VMSTATE_END_OF_LIST()
    },
};

static void lis3dsh_class_init(ObjectClass *klass, const void *data)
{
    FourscoreI2CRegfileClass *k = FOURSCORE_I2C_REGFILE_CLASS(klass);

    k->log_name = "lis3dsh";
    /* the driver sets the top bit for transfers of several registers, as older chips of this family want it */
    k->addr_mask = 0x7f;
    k->reset_regs = lis3dsh_reset_regs;
    k->pre_read = lis3dsh_pre_read;
    k->post_read = lis3dsh_post_read;
    k->post_write = lis3dsh_post_write;
    DEVICE_CLASS(klass)->vmsd = &lis3dsh_vmstate;
}

static const TypeInfo lis3dsh_info = {
    .name = TYPE_LIS3DSH,
    .parent = TYPE_FOURSCORE_I2C_REGFILE,
    .instance_size = sizeof(LIS3DSHState),
    .instance_init = lis3dsh_init,
    .instance_finalize = lis3dsh_finalize,
    .class_init = lis3dsh_class_init,
};

static void lis3dsh_register_types(void)
{
    type_register_static(&lis3dsh_info);
}

type_init(lis3dsh_register_types)
