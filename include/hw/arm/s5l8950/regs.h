/*
 * fourscore s5l8950 register storage
 *
 * blocks whose driver only stores settings, or starts a transfer that nobody has to see, get a page that keeps
 * what was written. "go-registers" is a mask of words whose bit 0 starts a transfer and reads back 0 once it has
 * finished, which here is at once.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_ARM_S5L8950_REGS_H
#define HW_ARM_S5L8950_REGS_H

#include "hw/core/sysbus.h"
#include "qom/object.h"

#define TYPE_S5L8950_REGS "s5l8950-regs"
OBJECT_DECLARE_SIMPLE_TYPE(S5L8950RegsState, S5L8950_REGS)

#define S5L8950_REGS_SIZE 0x1000

struct S5L8950RegsState {
    SysBusDevice parent_obj;

    MemoryRegion iomem;
    char *name;
    uint32_t go_registers;
    uint32_t regs[S5L8950_REGS_SIZE / 4];
};

#endif
