/*
 * fourscore ti cd3282 "mikey" headset controller (i2c0 address 0x39)
 *
 * mikey detects headsets and their remote buttons. register meanings come from
 * the ios 5.1.1 AppleCD3282Mikey kext (kernelcache 0x80a86000):
 *   0x01 control   reset writes 0x80, mode changes write 0x34, 0x36 or 0x3c
 *   0x04 config    written 0x21 right after the reset
 *   0x07           read once after the reset
 *   0x08, 0x09     interrupt masks (the driver writes the inverted enables)
 *   0x0a buttons   bit 0 and bits 3:1 report remote button state
 *   0x0c status    bits 0, 1 and 3 report headset presence and type
 * the driver only fails when a transfer is not acknowledged, so a register file
 * that powers up as zero reads as "no headset plugged, no button held". until
 * mikey acknowledges its reset it never publishes, and the codec driver, whose
 * device tree node references it, never starts probing. the interrupt line goes
 * to a pmu gpio the d1815 model does not route yet; with no headset there is
 * never an event to signal, so the line is not modelled.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/module.h"
#include "hw/arm/s5l8930/i2c-regfile.h"

#define TYPE_CD3282_MIKEY "cd3282-mikey"

static void cd3282_class_init(ObjectClass *klass, const void *data)
{
    FourscoreI2CRegfileClass *k = FOURSCORE_I2C_REGFILE_CLASS(klass);

    k->log_name = "cd3282";
}

static const TypeInfo cd3282_info = {
    .name = TYPE_CD3282_MIKEY,
    .parent = TYPE_FOURSCORE_I2C_REGFILE,
    .class_init = cd3282_class_init,
};

static void cd3282_register_types(void)
{
    type_register_static(&cd3282_info);
}

type_init(cd3282_register_types)
