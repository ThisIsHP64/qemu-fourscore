/*
 * fourscore cirrus cs42l61 audio codec control port (i2c0 address 0x4a)
 *
 * the ios 5.1.1 AppleCS42L61Audio kext (kernelcache 0x80ac3000) and its
 * AppleEmbeddedAudio base class program the codec with read-modify-write cycles
 * only: the first access reads register 0x05 and caches it, later accesses write
 * power, routing and volume registers (0x06, 0x0a, 0x1b ...). no chip id is
 * compared, so a register file that acknowledges every transfer lets the driver
 * finish probing and publish its audio device. audio samples travel over i2s,
 * not this port.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/module.h"
#include "hw/arm/s5l8930/i2c-regfile.h"

#define TYPE_CS42L61_CODEC "cs42l61-codec"

static void cs42l61_class_init(ObjectClass *klass, const void *data)
{
    FourscoreI2CRegfileClass *k = FOURSCORE_I2C_REGFILE_CLASS(klass);

    k->log_name = "cs42l61";
}

static const TypeInfo cs42l61_info = {
    .name = TYPE_CS42L61_CODEC,
    .parent = TYPE_FOURSCORE_I2C_REGFILE,
    .class_init = cs42l61_class_init,
};

static void cs42l61_register_types(void)
{
    type_register_static(&cs42l61_info);
}

type_init(cs42l61_register_types)
