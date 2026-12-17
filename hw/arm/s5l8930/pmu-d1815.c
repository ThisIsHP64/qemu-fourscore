/*
 * fourscore dialog d1815 power management unit (i2c0 address 0x74)
 *
 * the pmu owns power rails, battery charging, the rtc, button events and the
 * persistent scratch registers iboot uses for boot flags. it is modelled as a
 * 256 byte register file with the usual auto incrementing register pointer;
 * registers with behaviour are special cased as firmware is found to need them.
 * every access is logged under -d unimp so unknown registers are easy to spot.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "qemu/timer.h"
#include "qemu/cutils.h"
#include "qemu/bswap.h"
#include "system/system.h"
#include "system/rtc.h"
#include "system/runstate.h"
#include "migration/vmstate.h"
#include "hw/i2c/i2c.h"
#include "hw/core/qdev-properties.h"
#include "hw/core/irq.h"
#include "qom/object.h"

#define TYPE_D1815_PMU "d1815-pmu"
OBJECT_DECLARE_SIMPLE_TYPE(D1815PMUState, D1815_PMU)

#define D1815_REGS 256

/*
 * interrupt events: status registers 1 to 6 latch events and clear when read (the
 * ios handler reads all six and never writes them back); the matching mask
 * register is 0x0b higher (1 masks the event). the ios driver
 * programs the masks ff 5f ff ff ff ff, which leaves only the adc done bit
 * (status 2 bit 5, see below) enabled. the pmu line is high while an unmasked
 * event is latched.
 */
#define D1815_EVENT_FIRST    0x01
#define D1815_EVENT_LAST     0x06
#define D1815_MASK_OFFSET    0x0b
/*
 * board parts raise events through these inputs, numbered as in the device
 * tree interrupts of pmu,d1815: event n is status register 1 + n / 8, bit n % 8
 */
#define D1815_NUM_EVENTS     ((D1815_EVENT_LAST - D1815_EVENT_FIRST + 1) * 8)

/* register meanings from openiboot plat-a4/hardware/pmu.h and pmu.c */
#define D1815_ADC_STATUS     0x02
#define D1815_ADC_DONE       (1u << 5)
#define D1815_POWER_SUPPLY   0x07
#define D1815_SUPPLY_USB     (1u << 3)
#define D1815_ADC_MUX        0x30
#define D1815_ADC_START      (1u << 4)
#define D1815_ADC_RESULT     0x31
#define D1815_VBAT_LOW       0x8d
#define D1815_VBAT_HIGH      0x8e

/*
 * rtc, from AppleD1815PMURTC (kext AppleDialogPMU): a free running 32 bit little
 * endian seconds counter that the driver only reads (4 byte burst, repeated
 * until two reads agree), plus a 32 bit offset it keeps in the battery backed
 * scratch registers 0x84 to 0x87. guest time is counter + offset and
 * setGMTTimeOfDay rewrites only the offset. with the offset zero at power on, a
 * counter in unix time makes the guest clock follow the host clock. the alarm
 * compare (0x46 to 0x49) and its control (0x4a) are stored but never fire,
 * since the board has no sleep state to wake from.
 */
#define D1815_RTC_COUNT      0x4c
#define D1815_RTC_COUNT_LEN  4

/*
 * power off and restart, from the AppleDialogPMU restart routine (0x80734f98): it
 * writes 0xe0 to scratch 0x81 for a restart or 0 for a power off, then 0x7b with
 * bits 0 and 3 set (bit 2 too when a restart has an extra target), and spins until
 * power drops. the write to 0x7b is where the board loses power, so it ends the
 * machine; by then the kernel has synced the filesystems and the flash context.
 */
#define D1815_SHUTDOWN_CTRL     0x7b
#define D1815_SHUTDOWN_ENTER    (1u << 0)
#define D1815_RESTART_FLAGS     0x81
#define D1815_RESTART_REQUEST   0xe0

/* a healthy, nearly full battery: 4100 mv */
#define D1815_DEFAULT_VBAT_MV 4100

/* adc mux 6 senses the usb data lines for charger identification */
#define D1815_ADC_MUX_MASK      0xf
#define D1815_ADC_MUX_USB_SENSE 6
/*
 * 12 bit reading returned on the other channels (battery, temperature). the
 * scale is not documented in the sources; a value near the top of the range
 * reads as a well charged battery instead of an empty one.
 */
#define D1815_ADC_DEFAULT       0xd00

struct D1815PMUState {
    I2CSlave parent_obj;

    uint8_t regs[D1815_REGS];
    uint8_t ptr;
    /* the first byte of every write transaction selects the register */
    bool ptr_pending;
    /* whether a usb cable supplies vbus */
    bool vbus;
    qemu_irq irq;
    /* current level of each event input, so only rising edges latch */
    uint64_t event_level;
    /* unix seconds minus rtc_clock seconds, fixed at realize like pl031 */
    int64_t tick_offset;
};

static bool d1815_is_rtc_count(uint8_t reg)
{
    return reg >= D1815_RTC_COUNT && reg < D1815_RTC_COUNT + D1815_RTC_COUNT_LEN;
}

/*
 * snapshots the counter into its registers. done once per read transaction so
 * a multi byte burst sees one consistent value instead of a torn rollover.
 */
static void d1815_latch_rtc(D1815PMUState *s)
{
    uint32_t count = s->tick_offset +
                     qemu_clock_get_ns(rtc_clock) / NANOSECONDS_PER_SECOND;

    stl_le_p(&s->regs[D1815_RTC_COUNT], count);
}

static void d1815_update_irq(D1815PMUState *s)
{
    bool pending = false;

    for (unsigned n = D1815_EVENT_FIRST; n <= D1815_EVENT_LAST; n++) {
        pending |= (s->regs[n] & ~s->regs[n + D1815_MASK_OFFSET]) != 0;
    }
    qemu_set_irq(s->irq, pending);
}

/* a rising input latches its event, like the pmu's edge triggered gpio events */
static void d1815_event_in(void *opaque, int n, int level)
{
    D1815PMUState *s = opaque;
    uint32_t bit = 1u << n;

    if (level && !(s->event_level & bit)) {
        s->regs[D1815_EVENT_FIRST + n / 8] |= 1u << (n % 8);
    }
    s->event_level = level ? s->event_level | bit : s->event_level & ~bit;
    d1815_update_irq(s);
}

static int d1815_event(I2CSlave *i2c, enum i2c_event event)
{
    D1815PMUState *s = D1815_PMU(i2c);

    if (event == I2C_START_SEND) {
        s->ptr_pending = true;
    } else if (event == I2C_START_RECV) {
        d1815_latch_rtc(s);
    }
    return 0;
}

static uint8_t d1815_recv(I2CSlave *i2c)
{
    D1815PMUState *s = D1815_PMU(i2c);
    uint8_t v = s->regs[s->ptr];

    qemu_log_mask(LOG_UNIMP, "d1815: read reg 0x%02x = 0x%02x\n", s->ptr, v);
    if (s->ptr >= D1815_EVENT_FIRST && s->ptr <= D1815_EVENT_LAST) {
        s->regs[s->ptr] = 0;
        d1815_update_irq(s);
    }
    s->ptr++;
    return v;
}

static int d1815_send(I2CSlave *i2c, uint8_t data)
{
    D1815PMUState *s = D1815_PMU(i2c);

    if (s->ptr_pending) {
        s->ptr = data;
        s->ptr_pending = false;
        return 0;
    }
    qemu_log_mask(LOG_UNIMP, "d1815: write reg 0x%02x = 0x%02x\n", s->ptr, data);
    /*
     * events are set by hardware, never by the host; the rtc counter is read
     * only (the guest moves its clock through the offset registers instead)
     */
    if ((s->ptr < D1815_EVENT_FIRST || s->ptr > D1815_EVENT_LAST) &&
        !d1815_is_rtc_count(s->ptr)) {
        s->regs[s->ptr] = data;
    }
    if (s->ptr == D1815_ADC_MUX && (data & D1815_ADC_START)) {
        /*
         * conversions finish at once. a zero reading on the usb charger
         * sense mux identifies a usb host rather than a wall charger.
         */
        uint16_t val = (data & D1815_ADC_MUX_MASK) == D1815_ADC_MUX_USB_SENSE ?
                       0 : D1815_ADC_DEFAULT;

        s->regs[D1815_ADC_MUX] &= ~D1815_ADC_START;
        s->regs[D1815_ADC_STATUS] |= D1815_ADC_DONE;
        /* the result is split: low nibble in the first register, high byte in the second */
        s->regs[D1815_ADC_RESULT] = val & 0xf;
        s->regs[D1815_ADC_RESULT + 1] = val >> 4;
    }
    if (s->ptr == D1815_SHUTDOWN_CTRL && (data & D1815_SHUTDOWN_ENTER)) {
        if ((s->regs[D1815_RESTART_FLAGS] & D1815_RESTART_REQUEST) == D1815_RESTART_REQUEST) {
            qemu_system_reset_request(SHUTDOWN_CAUSE_GUEST_RESET);
        } else {
            qemu_system_shutdown_request(SHUTDOWN_CAUSE_GUEST_SHUTDOWN);
        }
    }
    d1815_update_irq(s);
    s->ptr++;
    return 0;
}

static void d1815_reset_hold(Object *obj, ResetType type)
{
    D1815PMUState *s = D1815_PMU(obj);

    memset(s->regs, 0, sizeof(s->regs));
    /* every event starts masked */
    memset(&s->regs[D1815_EVENT_FIRST + D1815_MASK_OFFSET], 0xff,
           D1815_EVENT_LAST - D1815_EVENT_FIRST + 1);
    /* a plugged cable reports usb power; charger type comes from the adc */
    s->regs[D1815_POWER_SUPPLY] = s->vbus ? D1815_SUPPLY_USB : 0;
    s->regs[D1815_VBAT_LOW] = D1815_DEFAULT_VBAT_MV & 0xff;
    s->regs[D1815_VBAT_HIGH] = D1815_DEFAULT_VBAT_MV >> 8;
    s->ptr = 0;
    s->ptr_pending = false;
    d1815_latch_rtc(s);
    d1815_update_irq(s);
}

static void d1815_realize(DeviceState *dev, Error **errp)
{
    D1815PMUState *s = D1815_PMU(dev);
    struct tm tm;

    /* honours -rtc base= (utc by default, localtime or a fixed date) and clock= */
    qemu_get_timedate(&tm, 0);
    s->tick_offset = mktimegm(&tm) -
                     qemu_clock_get_ns(rtc_clock) / NANOSECONDS_PER_SECOND;
}

static void d1815_init(Object *obj)
{
    D1815PMUState *s = D1815_PMU(obj);

    qdev_init_gpio_out_named(DEVICE(obj), &s->irq, "irq", 1);
    qdev_init_gpio_in_named(DEVICE(obj), d1815_event_in, "event", D1815_NUM_EVENTS);
}

static const VMStateDescription d1815_vmstate = {
    .name = TYPE_D1815_PMU,
    .version_id = 3,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_I2C_SLAVE(parent_obj, D1815PMUState),
        VMSTATE_UINT8_ARRAY(regs, D1815PMUState, D1815_REGS),
        VMSTATE_UINT8(ptr, D1815PMUState),
        VMSTATE_BOOL(ptr_pending, D1815PMUState),
        VMSTATE_INT64_V(tick_offset, D1815PMUState, 2),
        VMSTATE_UINT64_V(event_level, D1815PMUState, 3),
        VMSTATE_END_OF_LIST()
    },
};

static const Property d1815_properties[] = {
    DEFINE_PROP_BOOL("vbus", D1815PMUState, vbus, true),
};

static void d1815_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    I2CSlaveClass *k = I2C_SLAVE_CLASS(klass);
    ResettableClass *rc = RESETTABLE_CLASS(klass);

    k->event = d1815_event;
    k->recv = d1815_recv;
    k->send = d1815_send;
    rc->phases.hold = d1815_reset_hold;
    dc->realize = d1815_realize;
    dc->vmsd = &d1815_vmstate;
    device_class_set_props(dc, d1815_properties);
}

static const TypeInfo d1815_info = {
    .name = TYPE_D1815_PMU,
    .parent = TYPE_I2C_SLAVE,
    .instance_size = sizeof(D1815PMUState),
    .instance_init = d1815_init,
    .class_init = d1815_class_init,
};

static void d1815_register_types(void)
{
    type_register_static(&d1815_info);
}

type_init(d1815_register_types)
