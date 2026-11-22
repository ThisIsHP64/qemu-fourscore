/*
 * fourscore s5l8930 catch all io tracer
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_ARM_S5L8930_IOTRACE_H
#define HW_ARM_S5L8930_IOTRACE_H

#include "hw/core/sysbus.h"
#include "qom/object.h"

#define TYPE_S5L8930_IOTRACE "s5l8930-iotrace"
OBJECT_DECLARE_SIMPLE_TYPE(S5L8930IOTraceState, S5L8930_IOTRACE)

struct S5L8930IOTraceState {
    SysBusDevice parent_obj;

    MemoryRegion iomem;
    char *name;
    uint64_t size;

    /* collapse identical back to back accesses so polling loops do not flood the log */
    hwaddr last_addr;
    uint64_t last_value;
    bool last_is_write;
    uint64_t repeat;
};

#endif
