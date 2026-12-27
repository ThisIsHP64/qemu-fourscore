/*
 * fourscore cirrus cs35l19 speaker amplifier control port, on an i2c bus
 *
 * AppleCS35L19Amp (kext at 0x80a22000 of ios 7.0.6) takes the part only if registers 1 to 3 hold its id, and applies
 * settings by the revision in register 5. the rest is a register file: the interrupt flags in 0x15 and 0x16 stay
 * clear, so no fault is ever reported. samples arrive over the audio port mca0, which plays them at the volume in
 * register 0x10 (see cirrus-volume.h). the top of the volume bar writes 0x08, for 4 db.
 * while bit 6 of register 0x0d is set the amplifier makes the clocks of that port, at the rate in register 0x08.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/module.h"
#include "hw/arm/s5l8930/i2c-regfile.h"
#include "hw/arm/s5l8950/cirrus-volume.h"
#include "hw/arm/s5l8950/s5l8950.h"
#include "hw/core/qdev-properties.h"

#define CS35L19_REG_ID          0x01
#define CS35L19_REG_REVISION    0x05
#define CS35L19_REVISION_B0     0xb0
#define CS35L19_REG_RATE        0x08
#define CS35L19_RATE(v)         (((v) >> 1) & 0xf)
#define CS35L19_REG_CLOCK       0x0d
#define CS35L19_CLOCK_MASTER    (1u << 6)
#define CS35L19_REG_VOLUME      0x10
#define CS35L19_VOLUME_TOP      0x08
/* the top bit of the address asks for the next register after each byte, which the register file always does */
#define CS35L19_ADDR_MASK       0x7f

OBJECT_DECLARE_SIMPLE_TYPE(CS35L19State, CS35L19)

struct CS35L19State {
    FourscoreI2CRegfileState parent_obj;

    /* the audio port the amplifier plays; without one the volume has no effect */
    S5L8950MCAState *port;
};

/* frames per second by the code in the rate register: 0x49 is 48 khz, 0x4b 44.1 khz, and so on */
static const uint32_t cs35l19_rates[16] = {
    [0x4] = 48000, [0x5] = 44100, [0x6] = 32000, [0x8] = 24000, [0x9] = 22050,
    [0xa] = 16000, [0xc] = 12000, [0xd] = 11025, [0xe] = 8000,
};

static void cs35l19_post_write(FourscoreI2CRegfileState *s, uint8_t reg, uint8_t value)
{
    S5L8950MCAState *port = CS35L19(s)->port;

    if (!port) {
        return;
    }
    if (reg == CS35L19_REG_RATE && s->regs[CS35L19_REG_CLOCK] & CS35L19_CLOCK_MASTER &&
        cs35l19_rates[CS35L19_RATE(value)]) {
        s5l8950_mca_set_line_rate(port, cs35l19_rates[CS35L19_RATE(value)]);
        return;
    }
    if (reg == CS35L19_REG_VOLUME) {
        s5l8950_mca_set_gain(port, s5l8950_cirrus_gain(value, CS35L19_VOLUME_TOP));
    }
}

static const Property cs35l19_properties[] = {
    DEFINE_PROP_LINK("port", CS35L19State, port, TYPE_S5L8950_MCA, S5L8950MCAState *),
};

static void cs35l19_reset_regs(FourscoreI2CRegfileState *s)
{
    static const uint8_t id[] = { 0x35, 0xa1, 0x90 };

    memcpy(&s->regs[CS35L19_REG_ID], id, sizeof(id));
    s->regs[CS35L19_REG_REVISION] = CS35L19_REVISION_B0;
}

static void cs35l19_class_init(ObjectClass *klass, const void *data)
{
    FourscoreI2CRegfileClass *k = FOURSCORE_I2C_REGFILE_CLASS(klass);

    k->log_name = "cs35l19";
    k->addr_mask = CS35L19_ADDR_MASK;
    k->reset_regs = cs35l19_reset_regs;
    k->post_write = cs35l19_post_write;
    device_class_set_props(DEVICE_CLASS(klass), cs35l19_properties);
}

static const TypeInfo cs35l19_info = {
    .name = TYPE_CS35L19,
    .parent = TYPE_FOURSCORE_I2C_REGFILE,
    .instance_size = sizeof(CS35L19State),
    .class_init = cs35l19_class_init,
};

static void cs35l19_register_types(void)
{
    type_register_static(&cs35l19_info);
}

type_init(cs35l19_register_types)
