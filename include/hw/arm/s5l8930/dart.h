/*
 * fourscore s5l8930 dart (device address resolution table, the iommu in front of bus masters)
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_ARM_S5L8930_DART_H
#define HW_ARM_S5L8930_DART_H

#include "hw/core/sysbus.h"
#include "qom/object.h"

#define TYPE_S5L8930_DART "s5l8930-dart"
OBJECT_DECLARE_SIMPLE_TYPE(S5L8930DartState, S5L8930_DART)

#define S5L8930_DART_SIZE        0x2000
#define S5L8930_DART_REGS        (S5L8930_DART_SIZE / 4)
/* four streams (device tree mapper nodes), each a 256 mb device space of 4 mb first level slots */
#define S5L8930_DART_STREAMS     4
#define S5L8930_DART_L1_ENTRIES  64
#define S5L8930_DART_PAGE_SIZE   0x1000

struct S5L8930DartState {
    SysBusDevice parent_obj;

    MemoryRegion iomem;
    uint32_t regs[S5L8930_DART_REGS];
    /* first level entries live in the block itself; the driver installs them through the command register */
    uint32_t l1[S5L8930_DART_STREAMS][S5L8930_DART_L1_ENTRIES];
};

/*
 * resolves a device address of one stream to a physical address the way the bus master would see it:
 * a stream with translation off passes addresses through. returns false for an unmapped address.
 */
bool s5l8930_dart_translate(S5L8930DartState *s, unsigned sid, uint32_t dva, hwaddr *pa);

#endif
