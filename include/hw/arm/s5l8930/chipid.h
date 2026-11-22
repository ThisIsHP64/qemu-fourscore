/*
 * fourscore s5l8930 chip id and fuse block
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_ARM_S5L8930_CHIPID_H
#define HW_ARM_S5L8930_CHIPID_H

#include "hw/core/sysbus.h"
#include "qom/object.h"

#define TYPE_S5L8930_CHIPID "s5l8930-chipid"
OBJECT_DECLARE_SIMPLE_TYPE(S5L8930ChipIDState, S5L8930_CHIPID)

#define S5L8930_CHIPID_SIZE 0x1000

/*
 * fuse word fields, named after how iboot 1219.62.16 consumes them:
 * bit 0 production, bit 1 secure, bits 3:2 security domain, bits 15:9 the
 * performance bin that the pmgr perf state register must agree with
 */
#define CHIPID_FUSE_PRODUCTION   (1u << 0)
#define CHIPID_FUSE_SECURE       (1u << 1)
#define CHIPID_FUSE_SDOM_SHIFT   2
#define CHIPID_FUSE_PERF_SHIFT   9
#define CHIPID_FUSE_PERF_MASK    0x7f

struct S5L8930ChipIDState {
    SysBusDevice parent_obj;

    MemoryRegion iomem;
    uint32_t fuses;
    uint32_t lock;
    uint64_t ecid;
};

/* the performance bin the fuses advertise; the pmgr reports the same value */
uint8_t s5l8930_chipid_perf_bin(const S5L8930ChipIDState *s);

#endif
