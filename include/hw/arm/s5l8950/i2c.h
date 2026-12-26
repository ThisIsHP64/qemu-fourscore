/*
 * fourscore s5l8950x i2c controller
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_ARM_S5L8950_I2C_H
#define HW_ARM_S5L8950_I2C_H

#include "hw/core/sysbus.h"
#include "hw/i2c/i2c.h"
#include "qemu/fifo8.h"
#include "qom/object.h"

#define TYPE_S5L8950_I2C "s5l8950-i2c"
OBJECT_DECLARE_SIMPLE_TYPE(S5L8950I2CState, S5L8950_I2C)

#define S5L8950_I2C_SIZE       0x1000
/* the driver splits nothing, so a read may be as long as its one byte count allows */
#define S5L8950_I2C_FIFO_DEPTH 256

struct S5L8950I2CState {
    SysBusDevice parent_obj;

    MemoryRegion iomem;
    I2CBus *bus;
    qemu_irq irq;
    Fifo8 rx_fifo;

    uint32_t status;
    uint32_t irq_mask;
    uint32_t control;
    uint32_t read_count;
    uint32_t filter;
    /* the addressed part did not answer; what is queued up to the stop is dropped */
    bool nak;
};

#endif
