/*
 * fourscore cirrus cs42l65 audio codec control port, on an spi bus
 *
 * a message, as AppleCSSPIAudio (in the kext at 0x809ea000 of ios 7.0.6) sends it, is a chip select low period of:
 *   byte 0   0x6c to write, 0x6d to read
 *   byte 1   bits 15:8 of the register
 *   byte 2   bits 6:0 of the register; bit 7 moves to the next register after each data byte
 *   byte 3   the number of data bytes less one
 *   byte 4   data
 * AppleCS42L65Audio (kext at 0x80b78000) takes the part only if registers 1 to 3 hold its id. the one other answer it
 * waits for is register 0x4b bit 7, which says that the codec has powered down after register 0x06 bit 0 asked for
 * it. samples travel over the audio port i2s0, which plays them at the volume in registers 0x252 and 0x253, left and
 * right (see cirrus-volume.h). ios always sets both alike (0x80b7b42e), so the model follows the left one. the top of
 * the volume bar writes 0xee, for -9 db. the rest is a register file.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "hw/arm/s5l8950/cirrus-volume.h"
#include "hw/arm/s5l8950/s5l8950.h"
#include "hw/core/qdev-properties.h"
#include "hw/ssi/ssi.h"
#include "migration/vmstate.h"

OBJECT_DECLARE_SIMPLE_TYPE(CS42L65State, CS42L65)

#define CS42L65_REGS        0x10000
#define CS42L65_HEADER      4
#define COMMAND_WRITE       0x6c
#define COMMAND_READ        0x6d
#define REG_LOW_MASK        0x7f
#define REG_INCREMENT       0x80

#define REG_ID              0x01
#define REG_POWER           0x06
#define POWER_DOWN          0x01
#define REG_STATUS          0x4b
#define STATUS_POWERED_DOWN 0x80
#define REG_VOLUME_LEFT     0x252
#define VOLUME_TOP          0xee

struct CS42L65State {
    SSIPeripheral parent_obj;

    uint8_t regs[CS42L65_REGS];
    uint8_t header[CS42L65_HEADER];
    /* bytes seen since the chip select went low, up to the end of the header */
    uint32_t position;
    uint32_t reg;
    /* the audio port the codec plays; without one the volume has no effect */
    S5L8930I2SState *port;
};

static void cs42l65_apply_volume(CS42L65State *s)
{
    if (s->port) {
        s5l8930_audio_stream_set_gain(&s->port->stream, s5l8950_cirrus_gain(s->regs[REG_VOLUME_LEFT], VOLUME_TOP));
    }
}

static uint8_t cs42l65_read(CS42L65State *s, uint32_t reg)
{
    uint8_t value = s->regs[reg];

    if (reg == REG_STATUS && (s->regs[REG_POWER] & POWER_DOWN)) {
        value |= STATUS_POWERED_DOWN;
    }
    qemu_log_mask(LOG_UNIMP, "cs42l65: read reg 0x%04x = 0x%02x\n", reg, value);
    return value;
}

static void cs42l65_write(CS42L65State *s, uint32_t reg, uint8_t value)
{
    qemu_log_mask(LOG_UNIMP, "cs42l65: write reg 0x%04x = 0x%02x\n", reg, value);
    s->regs[reg] = value;
    if (reg == REG_VOLUME_LEFT) {
        cs42l65_apply_volume(s);
    }
}

static uint32_t cs42l65_transfer(SSIPeripheral *dev, uint32_t value)
{
    CS42L65State *s = CS42L65(dev);
    uint8_t reply = 0;

    if (s->position < CS42L65_HEADER) {
        s->header[s->position++] = value;
        s->reg = s->header[1] << 8 | (s->header[2] & REG_LOW_MASK);
        return 0;
    }
    switch (s->header[0]) {
    case COMMAND_WRITE:
        cs42l65_write(s, s->reg, value);
        break;
    case COMMAND_READ:
        reply = cs42l65_read(s, s->reg);
        break;
    default:
        qemu_log_mask(LOG_GUEST_ERROR, "cs42l65: unknown command 0x%02x\n", s->header[0]);
        return 0;
    }
    if (s->header[2] & REG_INCREMENT) {
        s->reg = (s->reg + 1) % CS42L65_REGS;
    }
    return reply;
}

static int cs42l65_set_cs(SSIPeripheral *dev, bool level)
{
    CS42L65State *s = CS42L65(dev);

    if (level) {
        s->position = 0;
        memset(s->header, 0, sizeof(s->header));
    }
    return 0;
}

static void cs42l65_reset_hold(Object *obj, ResetType type)
{
    static const uint8_t id[] = { 0x42, 0xa6, 0x50 };
    CS42L65State *s = CS42L65(obj);

    memset(s->regs, 0, sizeof(s->regs));
    memcpy(&s->regs[REG_ID], id, sizeof(id));
    memset(s->header, 0, sizeof(s->header));
    s->position = 0;
    s->reg = 0;
    cs42l65_apply_volume(s);
}

static void cs42l65_realize(SSIPeripheral *dev, Error **errp)
{
}

static int cs42l65_post_load(void *opaque, int version_id)
{
    CS42L65State *s = opaque;

    if (s->position > CS42L65_HEADER || s->reg >= CS42L65_REGS) {
        return -EINVAL;
    }
    cs42l65_apply_volume(s);
    return 0;
}

static const VMStateDescription cs42l65_vmstate = {
    .name = TYPE_CS42L65,
    .version_id = 1,
    .minimum_version_id = 1,
    .post_load = cs42l65_post_load,
    .fields = (const VMStateField[]) {
        VMSTATE_SSI_PERIPHERAL(parent_obj, CS42L65State),
        VMSTATE_UINT8_ARRAY(regs, CS42L65State, CS42L65_REGS),
        VMSTATE_UINT8_ARRAY(header, CS42L65State, CS42L65_HEADER),
        VMSTATE_UINT32(position, CS42L65State),
        VMSTATE_UINT32(reg, CS42L65State),
        VMSTATE_END_OF_LIST()
    },
};

static const Property cs42l65_properties[] = {
    DEFINE_PROP_LINK("port", CS42L65State, port, TYPE_S5L8930_I2S, S5L8930I2SState *),
};

static void cs42l65_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    SSIPeripheralClass *k = SSI_PERIPHERAL_CLASS(klass);

    k->realize = cs42l65_realize;
    k->transfer = cs42l65_transfer;
    k->set_cs = cs42l65_set_cs;
    k->cs_polarity = SSI_CS_LOW;
    RESETTABLE_CLASS(klass)->phases.hold = cs42l65_reset_hold;
    dc->vmsd = &cs42l65_vmstate;
    device_class_set_props(dc, cs42l65_properties);
}

static const TypeInfo cs42l65_info = {
    .name = TYPE_CS42L65,
    .parent = TYPE_SSI_PERIPHERAL,
    .instance_size = sizeof(CS42L65State),
    .class_init = cs42l65_class_init,
};

static void cs42l65_register_types(void)
{
    type_register_static(&cs42l65_info);
}

type_init(cs42l65_register_types)
