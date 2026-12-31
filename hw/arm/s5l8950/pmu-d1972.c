/*
 * fourscore dialog d1972 power management unit (iphone 5, i2c0 address 0x74)
 *
 * a register file with an auto incrementing pointer, like the d1815 of the iphone 4 but with its registers
 * moved and a second page. register 0x1e selects the page of the registers from 0x5e up; those below are
 * the same in both. the behaviour comes from AppleD1972PMU in ios 7.0.6 (kext at 0x80bdb000):
 *   0x01 to 0x09  events, cleared by a read; register 2 bit 5 is the end of an adc conversion
 *   0x0a to 0x11  status; bits 3 and 6 of the first one are usb power: the driver takes a cable as attached only
 *                 when bit 6 is up, and as detached once bit 3 is down
 *   0x12 to 0x1a  event masks, 1 masks
 *   0x1b          bit 0 enters standby, which is how the phone turns itself off
 *   0x48          adc control: bits 4:0 channel, bit 5 starts a conversion
 *   0x49 0x4a     adc result, low nibble and high byte; bit 7 of the first one marks it invalid
 *   0x5a 0x5b     junction temperature reading at 26 degrees, high byte and low nibble
 *   0x64 to 0x67  seconds counter
 *   0x68 to 0x73  the twelve gpios, bit 1 is the level of an output
 *   0x99          watchdog: bit 0 arms it, bit 2 lets the keepact line feed it
 *   0xa5 to 0xa8  clock offset the kernel keeps, added to the counter
 * registers without behaviour store what is written. every access is logged under -d unimp.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/bswap.h"
#include "qemu/cutils.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "qemu/timer.h"
#include "hw/arm/s5l8950/pmu-d1972.h"
#include "hw/core/irq.h"
#include "hw/core/qdev-properties.h"
#include "hw/i2c/i2c.h"
#include "migration/vmstate.h"
#include "system/rtc.h"
#include "system/runstate.h"
#include "system/system.h"

OBJECT_DECLARE_SIMPLE_TYPE(D1972PMUState, D1972_PMU)

#define D1972_PAGE_SIZE      256
#define D1972_REGS           (2 * D1972_PAGE_SIZE)
#define D1972_PAGE_SELECT    0x1e
#define D1972_PAGED_FIRST    0x5e

#define D1972_EVENT_FIRST    0x01
#define D1972_EVENT_COUNT    9
#define D1972_EVENT_ADC      0x02
#define D1972_EVENT_ADC_DONE (1u << 5)
#define D1972_STATUS         0x0a
#define D1972_STATUS_USB     (1u << 3 | 1u << 6)
#define D1972_MASK_FIRST     0x12
#define D1972_STANDBY        0x1b
#define D1972_STANDBY_ENTER  (1u << 0)
#define D1972_ADC_CONTROL    0x48
#define D1972_ADC_CHANNEL    0x1f
#define D1972_ADC_START      (1u << 5)
#define D1972_ADC_RESULT     0x49
#define D1972_TJUNC_TRIM     0x5a
#define D1972_RTC_COUNT      0x64
#define D1972_RTC_COUNT_LEN  4
#define D1972_GPIO_FIRST     0x68
#define D1972_GPIO_HIGH      (1u << 1)
#define D1972_WATCHDOG       0x99
#define D1972_WATCHDOG_ARM   (1u << 0)
#define D1972_WATCHDOG_FEED  (1u << 2)

/*
 * the kernel feeds the watchdog every 500 ms. how long the pmu waits is not in any source; this is long
 * enough that a slow host does not trip it.
 */
#define D1972_WATCHDOG_MS    8000

/*
 * thermistor channels: the driver turns a reading into raw * 800000 / 65536 ohms, and its table has 10000
 * ohms at 25 degrees. the junction sensor reads its trim value at 26 degrees.
 */
#define D1972_ADC_NTC_25C    819
#define D1972_ADC_TJUNC_26C  1048
#define D1972_CHAN_TBAT      0x02
#define D1972_CHAN_TJUNC     0x08
#define D1972_CHAN_TCAL      0x0a
#define D1972_CHAN_TDEV4     0x0e

struct D1972PMUState {
    I2CSlave parent_obj;

    uint8_t regs[D1972_REGS];
    uint8_t ptr;
    /* the first byte of every write selects the register */
    bool ptr_pending;
    /* whether a usb cable supplies power. without it, ios 7 puts a locked phone to sleep, and nothing here can wake it */
    bool vbus;
    qemu_irq irq;
    qemu_irq gpio[D1972_NUM_GPIOS];
    QEMUTimer *watchdog;
    /* unix seconds minus rtc_clock seconds, fixed at realize like pl031 */
    int64_t tick_offset;
};

/* a register number as the driver writes it: the page above bit 8, but one copy of the shared part */
static unsigned d1972_reg(D1972PMUState *s)
{
    bool paged = s->ptr >= D1972_PAGED_FIRST && (s->regs[D1972_PAGE_SELECT] & 1);

    return s->ptr + (paged ? D1972_PAGE_SIZE : 0);
}

static bool d1972_is_event(unsigned reg)
{
    return reg >= D1972_EVENT_FIRST && reg < D1972_EVENT_FIRST + D1972_EVENT_COUNT;
}

/* set by the hardware only */
static bool d1972_is_read_only(unsigned reg)
{
    return d1972_is_event(reg) || (reg >= D1972_STATUS && reg < D1972_MASK_FIRST) ||
           (reg >= D1972_RTC_COUNT && reg < D1972_RTC_COUNT + D1972_RTC_COUNT_LEN);
}

static void d1972_update_irq(D1972PMUState *s)
{
    bool pending = false;

    for (unsigned n = 0; n < D1972_EVENT_COUNT; n++) {
        pending |= (s->regs[D1972_EVENT_FIRST + n] & ~s->regs[D1972_MASK_FIRST + n]) != 0;
    }
    qemu_set_irq(s->irq, pending);
}

/* once per read transaction, so a four byte burst sees one value and not a torn rollover */
static void d1972_latch_rtc(D1972PMUState *s)
{
    uint32_t count = s->tick_offset + qemu_clock_get_ns(rtc_clock) / NANOSECONDS_PER_SECOND;

    stl_le_p(&s->regs[D1972_RTC_COUNT], count);
}

/* channels without a source read zero: no usb data line voltage, and no charger resistor */
static uint16_t d1972_adc_value(unsigned channel)
{
    if (channel == D1972_CHAN_TJUNC) {
        return D1972_ADC_TJUNC_26C;
    }
    if (channel == D1972_CHAN_TBAT || (channel >= D1972_CHAN_TCAL && channel <= D1972_CHAN_TDEV4)) {
        return D1972_ADC_NTC_25C;
    }
    return 0;
}

/* conversions finish at once */
static void d1972_convert(D1972PMUState *s, uint8_t control)
{
    uint16_t value = d1972_adc_value(control & D1972_ADC_CHANNEL);

    s->regs[D1972_ADC_RESULT] = value & 0xf;
    s->regs[D1972_ADC_RESULT + 1] = value >> 4;
    s->regs[D1972_EVENT_ADC] |= D1972_EVENT_ADC_DONE;
}

static void d1972_watchdog_expired(void *opaque)
{
    qemu_log("d1972: the watchdog was not fed, resetting\n");
    qemu_system_reset_request(SHUTDOWN_CAUSE_GUEST_RESET);
}

static void d1972_watchdog_restart(D1972PMUState *s)
{
    timer_mod(s->watchdog, qemu_clock_get_ms(QEMU_CLOCK_VIRTUAL) + D1972_WATCHDOG_MS);
}

/* a restart arms the watchdog without the keepact line, so nothing can feed it and the wait has no use */
static void d1972_set_watchdog(D1972PMUState *s, uint8_t value)
{
    if (!(value & D1972_WATCHDOG_ARM)) {
        timer_del(s->watchdog);
    } else if (value & D1972_WATCHDOG_FEED) {
        d1972_watchdog_restart(s);
    } else {
        qemu_system_reset_request(SHUTDOWN_CAUSE_GUEST_RESET);
    }
}

/* the kernel toggles the line, so either edge feeds the watchdog */
static void d1972_keepact(void *opaque, int n, int level)
{
    D1972PMUState *s = opaque;

    if (timer_pending(s->watchdog)) {
        d1972_watchdog_restart(s);
    }
}

static int d1972_event(I2CSlave *i2c, enum i2c_event event)
{
    D1972PMUState *s = D1972_PMU(i2c);

    if (event == I2C_START_SEND) {
        s->ptr_pending = true;
    } else if (event == I2C_START_RECV) {
        d1972_latch_rtc(s);
    }
    return 0;
}

static uint8_t d1972_recv(I2CSlave *i2c)
{
    D1972PMUState *s = D1972_PMU(i2c);
    unsigned reg = d1972_reg(s);
    uint8_t value = s->regs[reg];

    qemu_log_mask(LOG_UNIMP, "d1972: read 0x%03x = 0x%02x\n", reg, value);
    if (d1972_is_event(reg)) {
        s->regs[reg] = 0;
        d1972_update_irq(s);
    }
    s->ptr++;
    return value;
}

static int d1972_send(I2CSlave *i2c, uint8_t data)
{
    D1972PMUState *s = D1972_PMU(i2c);
    unsigned reg;

    if (s->ptr_pending) {
        s->ptr = data;
        s->ptr_pending = false;
        return 0;
    }
    reg = d1972_reg(s);
    qemu_log_mask(LOG_UNIMP, "d1972: write 0x%03x = 0x%02x\n", reg, data);
    if (!d1972_is_read_only(reg)) {
        s->regs[reg] = data;
    }
    switch (reg) {
    case D1972_ADC_CONTROL:
        if (data & D1972_ADC_START) {
            d1972_convert(s, data);
        }
        break;
    case D1972_STANDBY:
        if (data & D1972_STANDBY_ENTER) {
            qemu_system_shutdown_request(SHUTDOWN_CAUSE_GUEST_SHUTDOWN);
        }
        break;
    case D1972_WATCHDOG:
        d1972_set_watchdog(s, data);
        break;
    case D1972_GPIO_FIRST ... D1972_GPIO_FIRST + D1972_NUM_GPIOS - 1:
        qemu_set_irq(s->gpio[reg - D1972_GPIO_FIRST], !!(data & D1972_GPIO_HIGH));
        break;
    default:
        break;
    }
    d1972_update_irq(s);
    s->ptr++;
    return 0;
}

static void d1972_reset_hold(Object *obj, ResetType type)
{
    D1972PMUState *s = D1972_PMU(obj);

    timer_del(s->watchdog);
    memset(s->regs, 0, sizeof(s->regs));
    /* every event starts masked */
    memset(&s->regs[D1972_MASK_FIRST], 0xff, D1972_EVENT_COUNT);
    s->regs[D1972_STATUS] = s->vbus ? D1972_STATUS_USB : 0;
    s->regs[D1972_TJUNC_TRIM] = D1972_ADC_TJUNC_26C >> 4;
    s->regs[D1972_TJUNC_TRIM + 1] = D1972_ADC_TJUNC_26C & 0xf;
    s->ptr = 0;
    s->ptr_pending = false;
    d1972_latch_rtc(s);
    d1972_update_irq(s);
}

static void d1972_realize(DeviceState *dev, Error **errp)
{
    D1972PMUState *s = D1972_PMU(dev);
    struct tm tm;

    /* honours -rtc base= and clock= */
    qemu_get_timedate(&tm, 0);
    s->tick_offset = mktimegm(&tm) - qemu_clock_get_ns(rtc_clock) / NANOSECONDS_PER_SECOND;
}

static void d1972_init(Object *obj)
{
    D1972PMUState *s = D1972_PMU(obj);

    qdev_init_gpio_out_named(DEVICE(obj), &s->irq, "irq", 1);
    qdev_init_gpio_in_named(DEVICE(obj), d1972_keepact, "keepact", 1);
    qdev_init_gpio_out_named(DEVICE(obj), s->gpio, "gpio", D1972_NUM_GPIOS);
    s->watchdog = timer_new_ms(QEMU_CLOCK_VIRTUAL, d1972_watchdog_expired, s);
}

static void d1972_finalize(Object *obj)
{
    timer_free(D1972_PMU(obj)->watchdog);
}

static const VMStateDescription d1972_vmstate = {
    .name = TYPE_D1972_PMU,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_I2C_SLAVE(parent_obj, D1972PMUState),
        VMSTATE_UINT8_ARRAY(regs, D1972PMUState, D1972_REGS),
        VMSTATE_UINT8(ptr, D1972PMUState),
        VMSTATE_BOOL(ptr_pending, D1972PMUState),
        VMSTATE_TIMER_PTR(watchdog, D1972PMUState),
        VMSTATE_INT64(tick_offset, D1972PMUState),
        VMSTATE_END_OF_LIST()
    },
};

static const Property d1972_properties[] = {
    DEFINE_PROP_BOOL("vbus", D1972PMUState, vbus, true),
};

static void d1972_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    I2CSlaveClass *k = I2C_SLAVE_CLASS(klass);
    ResettableClass *rc = RESETTABLE_CLASS(klass);

    k->event = d1972_event;
    k->recv = d1972_recv;
    k->send = d1972_send;
    rc->phases.hold = d1972_reset_hold;
    dc->realize = d1972_realize;
    dc->vmsd = &d1972_vmstate;
    device_class_set_props(dc, d1972_properties);
}

static const TypeInfo d1972_info = {
    .name = TYPE_D1972_PMU,
    .parent = TYPE_I2C_SLAVE,
    .instance_size = sizeof(D1972PMUState),
    .instance_init = d1972_init,
    .instance_finalize = d1972_finalize,
    .class_init = d1972_class_init,
};

static void d1972_register_types(void)
{
    type_register_static(&d1972_info);
}

type_init(d1972_register_types)
