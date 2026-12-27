/*
 * fourscore s5l8950x power manager: clocks, power gates, performance state, core start, and watchdog
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_ARM_S5L8950_PMGR_H
#define HW_ARM_S5L8950_PMGR_H

#include "hw/core/sysbus.h"
#include "qemu/timer.h"
#include "qom/object.h"

#define TYPE_S5L8950_PMGR "s5l8950-pmgr"
OBJECT_DECLARE_SIMPLE_TYPE(S5L8950PMGRState, S5L8950_PMGR)

#define S5L8950_PMGR_SIZE   0x7000
#define S5L8950_PMGR_REGS   (S5L8950_PMGR_SIZE / 4)
#define S5L8950_PMGR_CORES  2

struct S5L8950PMGRState {
    SysBusDevice parent_obj;

    MemoryRegion iomem;
    uint32_t regs[S5L8950_PMGR_REGS];

    /* the watchdog counts up from here, in 24 mhz ticks, and resets the machine when it meets the compare */
    int64_t wdt_start_ns;
    QEMUTimer *wdt_timer;
};

/* the frequency clock generator n of the audio ports is set to, 0 while it is off */
uint32_t s5l8950_pmgr_nco_hz(S5L8950PMGRState *s, unsigned n);

#endif
