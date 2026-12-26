/*
 * fourscore s5l8950x iop: the helper core that runs the embedded io firmware
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_ARM_S5L8950_IOP_H
#define HW_ARM_S5L8950_IOP_H

#include "hw/core/sysbus.h"
#include "qom/object.h"
#include "target/arm/cpu.h"

#define TYPE_S5L8950_IOP "s5l8950-iop"
OBJECT_DECLARE_SIMPLE_TYPE(S5L8950IOPState, S5L8950_IOP)

#define S5L8950_IOP_SIZE    0x1000
#define S5L8950_IOP_REGS    (S5L8950_IOP_SIZE / 4)
/* the core's number in the interrupt controller, after the two application cores */
#define S5L8950_IOP_CORE    2

struct S5L8950IOPState {
    SysBusDevice parent_obj;

    MemoryRegion iomem;
    ARMCPU cpu;
    /* what the core sees: the physical map of the application cores, with its firmware at address 0 */
    MemoryRegion space;
    MemoryRegion sysmem_alias;
    MemoryRegion firmware;
    MemoryRegion *dram;
    uint32_t regs[S5L8950_IOP_REGS];
};

#endif
