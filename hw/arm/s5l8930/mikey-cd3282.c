/*
 * fourscore ti cd3282 "mikey" headset controller (i2c0 address 0x39)
 *
 * mikey detects headsets and their remote buttons. register meanings come from
 * the ios 5.1.1 AppleCD3282Mikey kext (kernelcache 0x80a86000):
 *   0x00 mode      the driver's mode table (0x80a87470) writes 0x01 when idle,
 *                  0x25 once a jack is seen and 0xbf to identify what is in it
 *   0x01 control   reset writes 0x80, mode changes write 0x34, 0x36 or 0x3c
 *   0x04 config    written 0x21 right after the reset
 *   0x07           read once after the reset
 *   0x08, 0x09     interrupt masks for 0x0d and 0x0e (the driver writes the
 *                  inverted enables, so a set bit masks)
 *   0x0a buttons   bit 0 and bits 3:1 report remote button state, bits 6:4
 *                  the remote's tone type
 *   0x0c status    bit 3 jack occupied (the audio driver's headset present
 *                  query, 0x80a77ae8, asks mikey for it since the n90 has no
 *                  jack switch gpio), bit 0 headphones without a mic, bit 1 a
 *                  single button remote
 *   0x0d events    remote button events
 *   0x0e events    bits 1:0 plug changes, bits 4:3 headset identified, 2 and
 *                  7:6 others; the identify mode unmasks bits 4:3
 * the interrupt handler (0x80a872e0) reads 0x0d, 0x0e and then 0x0a to 0x0c in
 * one burst addressed as 0x8a: bit 7 of the address byte is the auto increment
 * flag, so only bits 6:0 select a register. a plug change calls the audio
 * driver's plug handler (vtable slot 0x3e4); an identify result hands status
 * bits 0 and 1 and the tone type to AppleEmbeddedAudio (0x80a7e8bc), which picks
 * HeadphonesOnly when bit 0 is set and otherwise SingleButton, WaitingForMic or
 * a MikeyTone state.
 *
 * a register file that powers up as zero reads as "no headset plugged, no
 * button held". until mikey acknowledges its reset it never publishes, and the
 * codec driver, whose device tree node references it, never starts probing.
 *
 * with the headphones property on, the jack is occupied by headphones without a
 * mic from power on: the driver sees the jack at start, switches to the identify
 * mode and unmasks the identify events, and the part answers with one identify
 * result as the real one does after measuring the plug. ios then routes playback to
 * the headphone path (flat, full range stereo) instead of the built in speaker
 * tuning, while recording stays on the internal microphone. the interrupt line
 * goes to the pmu (device tree interrupt 0x17 of pmu,d1815) and is high while
 * an enabled event is latched.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/module.h"
#include "hw/core/irq.h"
#include "hw/core/qdev-properties.h"
#include "hw/arm/s5l8930/i2c-regfile.h"

#define TYPE_CD3282_MIKEY "cd3282-mikey"
OBJECT_DECLARE_SIMPLE_TYPE(CD3282MikeyState, CD3282_MIKEY)

#define MIKEY_CONTROL          0x01
#define MIKEY_CONTROL_RESET    0x80
#define MIKEY_MASK_BUTTONS     0x08
#define MIKEY_MASK_HEADSET     0x09
#define MIKEY_STATUS           0x0c
#define MIKEY_STATUS_HP_ONLY   (1u << 0)
#define MIKEY_STATUS_JACK      (1u << 3)
#define MIKEY_EVENT_BUTTONS    0x0d
#define MIKEY_EVENT_HEADSET    0x0e
#define MIKEY_EVENT_IDENTIFIED (1u << 3)
#define MIKEY_EVENTS_IDENTIFY  (3u << 3)

struct CD3282MikeyState {
    FourscoreI2CRegfileState parent_obj;

    bool headphones;
    /* the identify result is given once per power on or reset command */
    bool identified;
    qemu_irq irq;
};

static void cd3282_update_irq(CD3282MikeyState *s)
{
    const uint8_t *regs = s->parent_obj.regs;
    bool pending = (regs[MIKEY_EVENT_BUTTONS] & ~regs[MIKEY_MASK_BUTTONS]) ||
                   (regs[MIKEY_EVENT_HEADSET] & ~regs[MIKEY_MASK_HEADSET]);

    qemu_set_irq(s->irq, pending);
}

/*
 * what the part reports after power on or a reset command: the plugged state
 * and, if something is plugged, the change event the driver acts on. every
 * event starts masked, as the driver unmasks only what it handles.
 */
static void cd3282_power_on_state(CD3282MikeyState *s)
{
    uint8_t *regs = s->parent_obj.regs;

    regs[MIKEY_MASK_BUTTONS] = 0xff;
    regs[MIKEY_MASK_HEADSET] = 0xff;
    regs[MIKEY_STATUS] = s->headphones ? MIKEY_STATUS_JACK | MIKEY_STATUS_HP_ONLY : 0;
    regs[MIKEY_EVENT_BUTTONS] = 0;
    regs[MIKEY_EVENT_HEADSET] = 0;
    s->identified = false;
}

/* the plug is measured once the driver asks for it by unmasking the result */
static void cd3282_maybe_identify(CD3282MikeyState *s)
{
    uint8_t *regs = s->parent_obj.regs;

    if (s->headphones && !s->identified &&
        (~regs[MIKEY_MASK_HEADSET] & MIKEY_EVENTS_IDENTIFY)) {
        regs[MIKEY_EVENT_HEADSET] |= MIKEY_EVENT_IDENTIFIED;
        s->identified = true;
    }
}

static void cd3282_reset_regs(FourscoreI2CRegfileState *rf)
{
    CD3282MikeyState *s = CD3282_MIKEY(rf);

    cd3282_power_on_state(s);
    cd3282_update_irq(s);
}

static void cd3282_post_write(FourscoreI2CRegfileState *rf, uint8_t reg, uint8_t value)
{
    CD3282MikeyState *s = CD3282_MIKEY(rf);

    if (reg == MIKEY_CONTROL && (value & MIKEY_CONTROL_RESET)) {
        cd3282_power_on_state(s);
    } else if (reg == MIKEY_MASK_HEADSET) {
        cd3282_maybe_identify(s);
    } else if (reg == MIKEY_STATUS) {
        /* the plugged state is driven by the part, so host writes do not stick */
        rf->regs[MIKEY_STATUS] = s->headphones ? MIKEY_STATUS_JACK | MIKEY_STATUS_HP_ONLY : 0;
    } else if (reg == MIKEY_EVENT_BUTTONS || reg == MIKEY_EVENT_HEADSET) {
        /* events only clear, by a read or a write */
        rf->regs[reg] = 0;
    }
    cd3282_update_irq(s);
}

static void cd3282_post_read(FourscoreI2CRegfileState *rf, uint8_t reg)
{
    CD3282MikeyState *s = CD3282_MIKEY(rf);

    if (reg == MIKEY_EVENT_BUTTONS || reg == MIKEY_EVENT_HEADSET) {
        rf->regs[reg] = 0;
        cd3282_update_irq(s);
    }
}

static void cd3282_init(Object *obj)
{
    CD3282MikeyState *s = CD3282_MIKEY(obj);

    qdev_init_gpio_out_named(DEVICE(obj), &s->irq, "irq", 1);
}

static const Property cd3282_properties[] = {
    DEFINE_PROP_BOOL("headphones", CD3282MikeyState, headphones, false),
};

static void cd3282_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    FourscoreI2CRegfileClass *k = FOURSCORE_I2C_REGFILE_CLASS(klass);

    k->log_name = "cd3282";
    k->addr_mask = 0x7f;
    k->reset_regs = cd3282_reset_regs;
    k->post_write = cd3282_post_write;
    k->post_read = cd3282_post_read;
    device_class_set_props(dc, cd3282_properties);
}

static const TypeInfo cd3282_info = {
    .name = TYPE_CD3282_MIKEY,
    .parent = TYPE_FOURSCORE_I2C_REGFILE,
    .instance_size = sizeof(CD3282MikeyState),
    .instance_init = cd3282_init,
    .class_init = cd3282_class_init,
};

static void cd3282_register_types(void)
{
    type_register_static(&cd3282_info);
}

type_init(cd3282_register_types)
