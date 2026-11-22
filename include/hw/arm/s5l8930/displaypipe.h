/*
 * fourscore s5l8930 display pipe (clcd) scanout
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_ARM_S5L8930_DISPLAYPIPE_H
#define HW_ARM_S5L8930_DISPLAYPIPE_H

#include "hw/core/sysbus.h"
#include "qom/object.h"
#include "ui/console.h"

#define TYPE_S5L8930_DISPLAYPIPE "s5l8930-displaypipe"
OBJECT_DECLARE_SIMPLE_TYPE(S5L8930DisplayPipeState, S5L8930_DISPLAYPIPE)

#define S5L8930_DISPLAYPIPE_SIZE  0x7000
#define S5L8930_DISPLAYPIPE_REGS  (S5L8930_DISPLAYPIPE_SIZE / 4)
/* the clcd timing generator that drives the panel, a separate window at 0x89200000 */
#define S5L8930_CLCD_SIZE         0x2000
#define S5L8930_CLCD_REGS         (S5L8930_CLCD_SIZE / 4)

/* the iphone 4 retina panel */
#define N90_PANEL_WIDTH   640
#define N90_PANEL_HEIGHT  960

struct S5L8930DisplayPipeState {
    SysBusDevice parent_obj;

    MemoryRegion iomem;
    MemoryRegion clcd_iomem;
    QemuConsole *con;
    qemu_irq irq;

    uint32_t regs[S5L8930_DISPLAYPIPE_REGS];
    uint32_t clcd_regs[S5L8930_CLCD_REGS];
    uint8_t *scratch;
};

#endif
