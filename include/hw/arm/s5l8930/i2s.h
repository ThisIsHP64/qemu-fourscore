/*
 * fourscore s5l8930 i2s controller
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_ARM_S5L8930_I2S_H
#define HW_ARM_S5L8930_I2S_H

#include "hw/core/sysbus.h"
#include "qom/object.h"

#define TYPE_S5L8930_I2S "s5l8930-i2s"
OBJECT_DECLARE_SIMPLE_TYPE(S5L8930I2SState, S5L8930_I2S)

/* the device tree window of each controller: reg 0x45n0400, size 0xc00 */
#define S5L8930_I2S_SIZE 0xc00

struct S5L8930I2SState {
    SysBusDevice parent_obj;

    MemoryRegion iomem;
    uint32_t regs[S5L8930_I2S_SIZE / 4];
};

#endif
