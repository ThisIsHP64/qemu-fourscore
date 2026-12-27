/*
 * fourscore s5l8950x audio engine (ae2): its helper core, its memory, and the switches of the audio ports
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_ARM_S5L8950_AE2_H
#define HW_ARM_S5L8950_AE2_H

#include "hw/arm/s5l8950/helper-core.h"
#include "hw/core/sysbus.h"
#include "qemu/timer.h"
#include "qom/object.h"

#define TYPE_S5L8950_AE2 "s5l8950-ae2"
OBJECT_DECLARE_SIMPLE_TYPE(S5L8950AE2State, S5L8950_AE2)

/* the sysbus regions; the first five have the order of the device tree's reg property */
enum {
    AE2_REGION_MCS,
    AE2_REGION_HOST_IRQ,
    AE2_REGION_ACS,
    AE2_REGION_WGT,
    AE2_REGION_SRAM,
    AE2_REGION_CORE_IRQ,
    AE2_REGION_TIMER,
};

#define S5L8950_AE2_PAGE_SIZE   0x1000
#define S5L8950_AE2_WGT_SIZE    0x2000
#define S5L8950_AE2_SRAM_SIZE   0x30000
/* the core's number in the interrupt controller, after the iop */
#define S5L8950_AE2_CORE        3

/* the two sides that can interrupt each other */
enum {
    AE2_SIDE_HOST,
    AE2_SIDE_CORE,
    AE2_SIDES,
};

/* one side's view of its interrupts: the inputs, and which of them raise its irq and its fiq */
typedef struct S5L8950AE2Interrupts {
    MemoryRegion iomem;
    S5L8950AE2State *ae2;
    uint32_t status;
    uint32_t enable[2];
    qemu_irq out[2];
} S5L8950AE2Interrupts;

struct S5L8950AE2State {
    SysBusDevice parent_obj;

    MemoryRegion mcs_iomem;
    MemoryRegion acs_iomem;
    MemoryRegion wgt_iomem;
    MemoryRegion timer_iomem;
    MemoryRegion sram;
    S5L8950HelperCore core;

    uint32_t mcs[S5L8950_AE2_PAGE_SIZE / 4];
    uint32_t acs[S5L8950_AE2_PAGE_SIZE / 4];
    uint32_t wgt[S5L8950_AE2_WGT_SIZE / 4];
    S5L8950AE2Interrupts side[AE2_SIDES];

    QEMUTimer *timer;
    uint32_t timer_control;
    /* where the count stands while the timer is stopped, and when it ends while it runs */
    uint32_t timer_count;
    int64_t timer_deadline;
};

#endif
