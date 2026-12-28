/*
 * fourscore s5l8930 gpio block with the iphone 4 buttons
 *
 * every pin has a 32 bit word at (8 * port + pin) * 4 (openiboot plat-a4/gpio.c
 * gpio_pin_state). firmware writes configuration into it; bit 0 reads back the
 * pin level, which is the driven value for an output (bits 3:1 == 1) and the
 * board level for an input. the buttons on port 0 are active low, so they idle
 * high; every other input, including the board id straps, reads low as it does
 * on an n90 board. the ringer switch is the exception among the buttons: ios
 * reads its pin high as silent and low as ringing, so its "button" input means
 * "switch at silent" and the pin rests low, which boots the phone ringing. on an
 * n42 board ios reads this pin the other way around, see "ringer-active-low".
 *
 * the interrupt controller (register map taken from the ios gpioic driver) works
 * on 32 pin groups at 4 byte steps: 0x800 + 4g masks pins (write 1 to mask),
 * 0x840 + 4g unmasks them, 0x880 + 4g is the status (read: pending and not masked,
 * write 1 to clear a latched edge) and 0xc00 has one bit per group with status. the
 * block raises its sysbus irq while any group has status. pins whose config word
 * has bits 3:2 equal to 1 are level sensitive and re-assert until the source drops.
 *
 * a button press lasts exactly as long as the host holds it, with one exception
 * that needs no time constant: the driver tells a press from a release by
 * reading the pin after the edge interrupt, so a release that comes before the
 * driver has read the pressed level would make the press invisible. while the
 * guest listens on a both edge button pin, such a release waits for that read
 * and takes effect right after it, which is the shortest press the guest can see.
 *
 * a powered off phone only boots when the power (hold) button is pressed, so
 * the model holds it for boot-hold-ms after every reset, as a user would.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "qapi/error.h"
#include "migration/vmstate.h"
#include "hw/core/irq.h"
#include "hw/core/sysbus.h"
#include "qom/object.h"
#include "hw/core/cpu.h"
#include "target/arm/cpu.h"
#include "qemu/timer.h"
#include "hw/core/qdev-properties.h"

#define TYPE_S5L8930_GPIO "s5l8930-gpio"
OBJECT_DECLARE_SIMPLE_TYPE(S5L8930GPIOState, S5L8930_GPIO)

#define GPIO_SIZE        0x1000
#define GPIO_WORDS       (GPIO_SIZE / 4)
#define GPIO_PIN_WORDS   0x200
#define GPIO_IC_BASE     0x800
#define GPIO_IC_MASK_SET 0x800
#define GPIO_IC_UNMASK   0x840
#define GPIO_IC_STATUS   0x880
#define GPIO_IC_SUMMARY  0xc00
/* the a4 has 6 groups and the a6 has 8 */
#define GPIO_IC_GROUPS   8
#define GPIO_IC_GROUPS_A4 6
#define GPIO_IC_PINS     (GPIO_IC_GROUPS * 32)
#define PIN_TYPE_MASK    0xc
#define PIN_TYPE_LEVEL   0x4
#define PIN_TYPE_BOTH    0xc
#define PIN_LEVEL        (1u << 0)
#define PIN_MODE_MASK    0xe
#define PIN_MODE_OUTPUT  0x2

/* output pins that boards wire to a peripheral: ports 0 to 28, all the a6 has */
#define GPIO_OUT_PINS    232

/* home, hold (power), volume up, volume down, ringer switch on port 0 */
#define GPIO_NUM_BUTTONS 5
#define GPIO_BUTTON_HOLD 1
#define GPIO_BUTTON_RINGER 4

struct S5L8930GPIOState {
    SysBusDevice parent_obj;

    MemoryRegion iomem;
    qemu_irq irq;
    /* level a pin drives while its config word selects output mode */
    qemu_irq pin_out[GPIO_OUT_PINS];
    uint32_t regs[GPIO_WORDS];
    /* board level of every input pin */
    uint8_t level[GPIO_PIN_WORDS];
    /* interrupt controller: masked pins, latched edges and input line levels per group */
    uint32_t ic_mask[GPIO_IC_GROUPS];
    uint32_t ic_latched[GPIO_IC_GROUPS];
    uint32_t ic_line[GPIO_IC_GROUPS];
    /* groups this chip has; the registers of the others are plain storage */
    uint32_t ic_groups;
    /* input pins that rest high because the board pulls them up */
    uint32_t num_pull_ups;
    uint8_t *pull_ups;
    /* the ringer switch pulls its pin low at silent, not high */
    bool ringer_active_low;
    uint32_t boot_hold_ms;
    /* buttons held at power on, bit n for button n; the default is the power button */
    uint32_t boot_buttons;
    QEMUTimer *release_timer;
    /* buttons pressed but not yet read by the guest, and those whose release waits for that read */
    uint32_t btn_unseen;
    uint32_t btn_release_pending;
};

/* guest pc and lr for the access log, zero outside a cpu thread */
static uint32_t gpio_pc(void)
{
    return current_cpu ? ARM_CPU(current_cpu)->env.regs[15] : 0;
}

/* pins configured as level sensitive in group g, from their config words */
static uint32_t gpio_ic_level_pins(S5L8930GPIOState *s, unsigned g)
{
    uint32_t pins = 0;

    for (unsigned bit = 0; bit < 32; bit++) {
        if ((s->regs[g * 32 + bit] & PIN_TYPE_MASK) == PIN_TYPE_LEVEL) {
            pins |= 1u << bit;
        }
    }
    return pins;
}

/* pins of group g that interrupt now: asserted lines and latched edges, minus masked */
static uint32_t gpio_ic_status(S5L8930GPIOState *s, unsigned g)
{
    uint32_t pending = s->ic_latched[g] | (s->ic_line[g] & gpio_ic_level_pins(s, g));

    return pending & ~s->ic_mask[g];
}

static void gpio_ic_update(S5L8930GPIOState *s)
{
    bool any = false;

    for (unsigned g = 0; g < s->ic_groups; g++) {
        any |= gpio_ic_status(s, g) != 0;
    }
    qemu_set_irq(s->irq, any);
}

static uint32_t gpio_ic_read(S5L8930GPIOState *s, hwaddr offset)
{
    unsigned g = (offset & 0x3f) / 4;
    uint32_t v = s->regs[offset / 4];

    if (offset == GPIO_IC_SUMMARY) {
        v = 0;
        for (unsigned i = 0; i < s->ic_groups; i++) {
            v |= (gpio_ic_status(s, i) != 0) << i;
        }
    } else if (g < s->ic_groups) {
        switch (offset & ~0x3f) {
        case GPIO_IC_MASK_SET:
        case GPIO_IC_UNMASK:
            v = s->ic_mask[g];
            break;
        case GPIO_IC_STATUS:
            v = gpio_ic_status(s, g);
            break;
        default:
            break;
        }
    }
    qemu_log_mask(LOG_UNIMP, "gpio: ic read 0x%03x = 0x%08x pc 0x%08x\n",
                  (unsigned)offset, v, gpio_pc());
    return v;
}

static void gpio_ic_write(S5L8930GPIOState *s, hwaddr offset, uint32_t value)
{
    unsigned g = (offset & 0x3f) / 4;

    qemu_log_mask(LOG_UNIMP, "gpio: ic write 0x%03x = 0x%08x pc 0x%08x\n",
                  (unsigned)offset, value, gpio_pc());
    s->regs[offset / 4] = value;
    if (g >= s->ic_groups) {
        return;
    }
    switch (offset & ~0x3f) {
    case GPIO_IC_MASK_SET:
        s->ic_mask[g] |= value;
        break;
    case GPIO_IC_UNMASK:
        s->ic_mask[g] &= ~value;
        break;
    case GPIO_IC_STATUS:
        s->ic_latched[g] &= ~value;
        break;
    default:
        return;
    }
    gpio_ic_update(s);
}

static void gpio_set_button(void *opaque, int n, int pressed);
static bool gpio_button_watched(S5L8930GPIOState *s, int n);

/* a waiting release whose pin the guest stopped watching (masked, reconfigured) goes ahead now */
static void gpio_release_unwatched(S5L8930GPIOState *s)
{
    for (int n = 0; n < GPIO_NUM_BUTTONS; n++) {
        if ((s->btn_release_pending & (1u << n)) && !gpio_button_watched(s, n)) {
            s->btn_release_pending &= ~(1u << n);
            s->btn_unseen &= ~(1u << n);
            gpio_set_button(s, n, 0);
        }
    }
}

static uint64_t gpio_read(void *opaque, hwaddr offset, unsigned size)
{
    S5L8930GPIOState *s = opaque;
    uint32_t idx = offset / 4;
    uint32_t v = s->regs[idx];

    if (idx >= GPIO_PIN_WORDS) {
        return offset >= GPIO_IC_BASE ? gpio_ic_read(s, offset) : v;
    }
    if ((v & PIN_MODE_MASK) == PIN_MODE_OUTPUT) {
        return v;
    }
    v = (v & ~PIN_LEVEL) | s->level[idx];
    if (idx < GPIO_NUM_BUTTONS && (s->btn_unseen & (1u << idx))) {
        /* the guest now has the pressed level; a release that waited for it goes ahead */
        s->btn_unseen &= ~(1u << idx);
        if (s->btn_release_pending & (1u << idx)) {
            s->btn_release_pending &= ~(1u << idx);
            gpio_set_button(s, idx, 0);
        }
    }
    return v;
}

static void gpio_write(void *opaque, hwaddr offset, uint64_t value, unsigned size)
{
    S5L8930GPIOState *s = opaque;

    if (offset >= GPIO_IC_BASE) {
        gpio_ic_write(s, offset, value);
        gpio_release_unwatched(s);
        return;
    }
    s->regs[offset / 4] = value;
    if (offset / 4 < GPIO_OUT_PINS && (value & PIN_MODE_MASK) == PIN_MODE_OUTPUT) {
        qemu_set_irq(s->pin_out[offset / 4], value & PIN_LEVEL);
    }
    /* a pin changing its interrupt type can change what is pending */
    if (offset / 4 < GPIO_IC_PINS) {
        gpio_ic_update(s);
    }
    gpio_release_unwatched(s);
}

static const MemoryRegionOps gpio_ops = {
    .read = gpio_read,
    .write = gpio_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};

/*
 * a button changed state. the driver configures every button pin for both edges
 * (config bits 3:2 == 3), so a press and a release each latch an edge and the
 * driver reads the pin to tell them apart; a level sensitive pin instead asserts
 * for as long as the button is held. a pin the driver has not configured yet
 * (the boot hold released early on) latches nothing.
 */
static void gpio_button_ic(S5L8930GPIOState *s, int n, bool pressed)
{
    unsigned g = n / 32;
    uint32_t bit = 1u << (n % 32);

    if ((s->regs[n] & PIN_TYPE_MASK) == PIN_TYPE_BOTH) {
        s->ic_latched[g] |= bit;
    }
    s->ic_line[g] = pressed ? (s->ic_line[g] | bit) : (s->ic_line[g] & ~bit);
    gpio_ic_update(s);
}

/* true while the guest takes both edge interrupts from button n and so will read its pin */
static bool gpio_button_watched(S5L8930GPIOState *s, int n)
{
    return (s->regs[n] & PIN_TYPE_MASK) == PIN_TYPE_BOTH && !(s->ic_mask[0] & (1u << n));
}

/* pin level of button n while its input is asserted (pressed) or not */
static uint8_t gpio_button_level(S5L8930GPIOState *s, int n, bool pressed)
{
    bool active_high = n == GPIO_BUTTON_RINGER && !s->ringer_active_low;

    return pressed == active_high;
}

/* button n pressed (level 1) or released (level 0); most pins are active low */
static void gpio_set_button(void *opaque, int n, int pressed)
{
    S5L8930GPIOState *s = opaque;
    uint8_t level = gpio_button_level(s, n, pressed);
    uint32_t bit = 1u << n;

    if (pressed) {
        /* pressed again before the guest saw the last press: keep the one press going */
        s->btn_release_pending &= ~bit;
    } else if ((s->btn_unseen & bit) && gpio_button_watched(s, n)) {
        s->btn_release_pending |= bit;
        return;
    }
    if (s->level[n] == level) {
        return;
    }
    s->level[n] = level;
    if (pressed) {
        s->btn_unseen |= bit;
    } else {
        s->btn_unseen &= ~bit;
    }
    gpio_button_ic(s, n, pressed);
}

/* external interrupt source on pin n: a rising edge latches, the level feeds level pins */
static void gpio_set_ic_pin(void *opaque, int n, int level)
{
    S5L8930GPIOState *s = opaque;
    uint32_t bit = 1u << (n % 32);
    unsigned g = n / 32;

    if (level && !(s->ic_line[g] & bit)) {
        s->ic_latched[g] |= bit;
    }
    s->ic_line[g] = level ? (s->ic_line[g] | bit) : (s->ic_line[g] & ~bit);
    gpio_ic_update(s);
}

/*
 * the same for a chip whose line the guest also reads: the pin follows it, and a pin set to both edges latches the
 * falling one too
 */
static void gpio_set_line(void *opaque, int n, int level)
{
    S5L8930GPIOState *s = opaque;

    if (!level && s->level[n] && (s->regs[n] & PIN_TYPE_MASK) == PIN_TYPE_BOTH) {
        s->ic_latched[n / 32] |= 1u << (n % 32);
    }
    s->level[n] = !!level;
    gpio_set_ic_pin(s, n, level);
}

static void gpio_release_boot_buttons(void *opaque)
{
    S5L8930GPIOState *s = opaque;

    for (int n = 0; n < GPIO_NUM_BUTTONS; n++) {
        if (s->boot_buttons & (1u << n)) {
            gpio_set_button(s, n, 0);
        }
    }
}

static void gpio_reset_hold(Object *obj, ResetType type)
{
    S5L8930GPIOState *s = S5L8930_GPIO(obj);

    memset(s->regs, 0, sizeof(s->regs));
    memset(s->level, 0, sizeof(s->level));
    /* every pin starts masked; the ios driver masks them again anyway */
    memset(s->ic_latched, 0, sizeof(s->ic_latched));
    memset(s->ic_line, 0, sizeof(s->ic_line));
    memset(s->ic_mask, 0xff, sizeof(s->ic_mask));
    s->btn_unseen = 0;
    s->btn_release_pending = 0;
    for (int n = 0; n < GPIO_NUM_BUTTONS; n++) {
        s->level[n] = gpio_button_level(s, n, false);
    }
    for (uint32_t i = 0; i < s->num_pull_ups; i++) {
        s->level[s->pull_ups[i]] = 1;
    }
    gpio_ic_update(s);
    if (s->boot_hold_ms) {
        for (int n = 0; n < GPIO_NUM_BUTTONS; n++) {
            if (s->boot_buttons & (1u << n)) {
                gpio_set_button(s, n, 1);
            }
        }
        timer_mod(s->release_timer,
                  qemu_clock_get_ms(QEMU_CLOCK_VIRTUAL) + s->boot_hold_ms);
    }
}

static void gpio_init(Object *obj)
{
    S5L8930GPIOState *s = S5L8930_GPIO(obj);

    memory_region_init_io(&s->iomem, obj, &gpio_ops, s, "s5l8930-gpio", GPIO_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->iomem);
    sysbus_init_irq(SYS_BUS_DEVICE(obj), &s->irq);
    qdev_init_gpio_in_named(DEVICE(obj), gpio_set_button, "button", GPIO_NUM_BUTTONS);
    qdev_init_gpio_in_named(DEVICE(obj), gpio_set_ic_pin, "pin", GPIO_IC_PINS);
    qdev_init_gpio_in_named(DEVICE(obj), gpio_set_line, "line", GPIO_IC_PINS);
    qdev_init_gpio_out_named(DEVICE(obj), s->pin_out, "pin-out", GPIO_OUT_PINS);
    s->release_timer = timer_new_ms(QEMU_CLOCK_VIRTUAL, gpio_release_boot_buttons, s);
}

static void gpio_finalize(Object *obj)
{
    timer_free(S5L8930_GPIO(obj)->release_timer);
}

static void gpio_realize(DeviceState *dev, Error **errp)
{
    S5L8930GPIOState *s = S5L8930_GPIO(dev);

    if (!s->ic_groups || s->ic_groups > GPIO_IC_GROUPS) {
        error_setg(errp, "ic-groups must be 1 to %d", GPIO_IC_GROUPS);
    }
}

static const Property gpio_properties[] = {
    DEFINE_PROP_UINT32("ic-groups", S5L8930GPIOState, ic_groups, GPIO_IC_GROUPS_A4),
    DEFINE_PROP_ARRAY("pull-ups", S5L8930GPIOState, num_pull_ups, pull_ups, qdev_prop_uint8, uint8_t),
    DEFINE_PROP_BOOL("ringer-active-low", S5L8930GPIOState, ringer_active_low, false),
    DEFINE_PROP_UINT32("boot-hold-ms", S5L8930GPIOState, boot_hold_ms, 3000),
    DEFINE_PROP_UINT32("boot-buttons", S5L8930GPIOState, boot_buttons, 1u << GPIO_BUTTON_HOLD),
};

static bool gpio_more_groups_needed(void *opaque)
{
    return S5L8930_GPIO(opaque)->ic_groups > GPIO_IC_GROUPS_A4;
}

#define GPIO_IC_GROUPS_MORE (GPIO_IC_GROUPS - GPIO_IC_GROUPS_A4)

static const VMStateDescription gpio_more_groups_vmstate = {
    .name = TYPE_S5L8930_GPIO "/more-groups",
    .version_id = 1,
    .minimum_version_id = 1,
    .needed = gpio_more_groups_needed,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32_SUB_ARRAY(ic_mask, S5L8930GPIOState, GPIO_IC_GROUPS_A4, GPIO_IC_GROUPS_MORE),
        VMSTATE_UINT32_SUB_ARRAY(ic_latched, S5L8930GPIOState, GPIO_IC_GROUPS_A4, GPIO_IC_GROUPS_MORE),
        VMSTATE_UINT32_SUB_ARRAY(ic_line, S5L8930GPIOState, GPIO_IC_GROUPS_A4, GPIO_IC_GROUPS_MORE),
        VMSTATE_END_OF_LIST()
    },
};

static const VMStateDescription gpio_vmstate = {
    .name = TYPE_S5L8930_GPIO,
    .version_id = 3,
    .minimum_version_id = 2,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32_ARRAY(regs, S5L8930GPIOState, GPIO_WORDS),
        VMSTATE_UINT8_ARRAY(level, S5L8930GPIOState, GPIO_PIN_WORDS),
        VMSTATE_UINT32_SUB_ARRAY(ic_mask, S5L8930GPIOState, 0, GPIO_IC_GROUPS_A4),
        VMSTATE_UINT32_SUB_ARRAY(ic_latched, S5L8930GPIOState, 0, GPIO_IC_GROUPS_A4),
        VMSTATE_UINT32_SUB_ARRAY(ic_line, S5L8930GPIOState, 0, GPIO_IC_GROUPS_A4),
        VMSTATE_UINT32_V(btn_unseen, S5L8930GPIOState, 3),
        VMSTATE_UINT32_V(btn_release_pending, S5L8930GPIOState, 3),
        VMSTATE_END_OF_LIST()
    },
    .subsections = (const VMStateDescription * const []) {
        &gpio_more_groups_vmstate,
        NULL
    },
};

static void gpio_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    ResettableClass *rc = RESETTABLE_CLASS(klass);

    rc->phases.hold = gpio_reset_hold;
    dc->realize = gpio_realize;
    dc->vmsd = &gpio_vmstate;
    device_class_set_props(dc, gpio_properties);
    dc->user_creatable = false;
}

static const TypeInfo gpio_info = {
    .name = TYPE_S5L8930_GPIO,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(S5L8930GPIOState),
    .instance_init = gpio_init,
    .instance_finalize = gpio_finalize,
    .class_init = gpio_class_init,
};

static void gpio_register_types(void)
{
    type_register_static(&gpio_info);
}

type_init(gpio_register_types)
