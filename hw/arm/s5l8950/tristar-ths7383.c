/*
 * fourscore ths7383 ("tristar"), the chip behind the lightning port, on an i2c bus
 *
 * AppleTriStarBuiltIn (kext at 0x806fb000 of ios 7.0.6) gives up if it cannot read the revision in register 0x0f, and
 * then the function that ties the codec to the port is never published and the codec's driver waits for it without
 * end. it panics unless register 0x20 holds the marker of a system id, which 0x21 and 0x22 then carry; 0 is the id
 * the driver itself takes on boards without one. nothing is ever plugged in here: register 0x0c bit 2, the detect
 * line, stays high.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/module.h"
#include "hw/arm/s5l8930/i2c-regfile.h"
#include "hw/arm/s5l8950/s5l8950.h"

#define THS7383_REG_STATUS      0x0c
#define THS7383_STATUS_EMPTY    0x04
#define THS7383_REG_SYSTEM_ID   0x20
#define THS7383_SYSTEM_ID_VALID 0x74

static void ths7383_reset_regs(FourscoreI2CRegfileState *s)
{
    s->regs[THS7383_REG_STATUS] = THS7383_STATUS_EMPTY;
    s->regs[THS7383_REG_SYSTEM_ID] = THS7383_SYSTEM_ID_VALID;
}

static void ths7383_class_init(ObjectClass *klass, const void *data)
{
    FourscoreI2CRegfileClass *k = FOURSCORE_I2C_REGFILE_CLASS(klass);

    k->log_name = "ths7383";
    k->reset_regs = ths7383_reset_regs;
}

static const TypeInfo ths7383_info = {
    .name = TYPE_THS7383,
    .parent = TYPE_FOURSCORE_I2C_REGFILE,
    .class_init = ths7383_class_init,
};

static void ths7383_register_types(void)
{
    type_register_static(&ths7383_info);
}

type_init(ths7383_register_types)
