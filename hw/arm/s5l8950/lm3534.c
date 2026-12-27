/*
 * fourscore ti lm3534 backlight driver, see the header
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "hw/arm/s5l8930/i2c-regfile.h"
#include "hw/arm/s5l8950/lm3534.h"

#define LM3534_CONTROL      0x10
#define LM3534_CONTROL_ON   (1u << 0)

static void lm3534_reset_regs(FourscoreI2CRegfileState *s)
{
    /* iboot leaves the light on behind its logo */
    s->regs[LM3534_CONTROL] = LM3534_CONTROL_ON;
}

static void lm3534_class_init(ObjectClass *klass, const void *data)
{
    FourscoreI2CRegfileClass *k = FOURSCORE_I2C_REGFILE_CLASS(klass);

    k->log_name = "lm3534";
    k->reset_regs = lm3534_reset_regs;
}

static const TypeInfo lm3534_info = {
    .name = TYPE_LM3534,
    .parent = TYPE_FOURSCORE_I2C_REGFILE,
    .class_init = lm3534_class_init,
};

static void lm3534_register_types(void)
{
    type_register_static(&lm3534_info);
}

type_init(lm3534_register_types)
