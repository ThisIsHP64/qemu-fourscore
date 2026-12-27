/*
 * fourscore s5l8950x helper core: a small cpu that runs firmware the kernel loads
 *
 * the chip has two, the iop and the one in the audio engine. both are armv7 cores with an mmu that set the smp
 * bit of the auxiliary control register, and nothing in their firmware tells which core it is. they are modelled
 * as a cortex-a9. the block around a core holds it in reset, or lets it run from an address in dram, which the
 * core sees at address 0. the rest of what it sees is the physical map of the application cores.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_ARM_S5L8950_HELPER_CORE_H
#define HW_ARM_S5L8950_HELPER_CORE_H

#include "system/memory.h"
#include "target/arm/cpu.h"

typedef struct S5L8950HelperCore {
    ARMCPU cpu;
    MemoryRegion space;
    MemoryRegion sysmem_alias;
    MemoryRegion firmware;
    MemoryRegion *dram;
} S5L8950HelperCore;

void s5l8950_helper_core_init(S5L8950HelperCore *core, Object *owner);

/* index is the core's number in the interrupt controller, after the two application cores */
bool s5l8950_helper_core_realize(S5L8950HelperCore *core, DeviceState *owner, int index, Error **errp);

/* shows the firmware at address 0 of the core; false when the address is not in dram */
bool s5l8950_helper_core_map(S5L8950HelperCore *core, uint32_t base);

/* starts the core from its reset vector, or puts it back in reset */
void s5l8950_helper_core_run(S5L8950HelperCore *core, bool run);

#endif
