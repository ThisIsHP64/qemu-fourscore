/*
 * fourscore s5l8930 interrupt controller: four arm pl192 vics
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_ARM_S5L8930_VIC_H
#define HW_ARM_S5L8930_VIC_H

#include "hw/core/sysbus.h"
#include "qom/object.h"

#define TYPE_S5L8930_VIC "s5l8930-vic"
OBJECT_DECLARE_SIMPLE_TYPE(S5L8930VICState, S5L8930_VIC)

#define S5L8930_VIC_BANKS        4
#define S5L8930_VIC_LINES        32
#define S5L8930_VIC_IRQS         (S5L8930_VIC_BANKS * S5L8930_VIC_LINES)
#define S5L8930_VIC_BANK_STRIDE  0x10000
#define S5L8930_VIC_SIZE         (S5L8930_VIC_BANKS * S5L8930_VIC_BANK_STRIDE)
#define S5L8930_VIC_PRIORITIES   16

typedef struct S5L8930VICBank {
    uint32_t level;          /* current state of the hardware input lines */
    uint32_t soft;
    uint32_t select;         /* 1 routes the line to fiq instead of irq */
    uint32_t enable;
    uint32_t protection;
    uint32_t sw_priority_mask;
    uint32_t priority_daisy;
    uint32_t vect_addr[S5L8930_VIC_LINES];
    uint32_t vect_priority[S5L8930_VIC_LINES];
    uint32_t address;        /* value last returned by or written to vicaddress */
    uint32_t in_service;     /* bitmask of priority levels currently being serviced */
} S5L8930VICBank;

struct S5L8930VICState {
    SysBusDevice parent_obj;

    MemoryRegion iomem;
    S5L8930VICBank bank[S5L8930_VIC_BANKS];
    qemu_irq irq;
    qemu_irq fiq;
    /* traces one bank's irq traffic; for bring up */
    bool debug;
    uint32_t debug_bank;
};

#endif
