/*
 * fourscore s5l8930 i2c controller
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_ARM_S5L8930_I2C_H
#define HW_ARM_S5L8930_I2C_H

#include "hw/core/sysbus.h"
#include "hw/i2c/i2c.h"
#include "qemu/fifo8.h"
#include "qom/object.h"

#define TYPE_S5L8930_I2C "s5l8930-i2c"
OBJECT_DECLARE_SIMPLE_TYPE(S5L8930I2CState, S5L8930_I2C)

#define S5L8930_I2C_SIZE       0x1000
#define S5L8930_I2C_FIFO_DEPTH 256

struct S5L8930I2CState {
    SysBusDevice parent_obj;

    MemoryRegion iomem;
    I2CBus *bus;
    qemu_irq irq;
    Fifo8 rx_fifo;
    Fifo8 tx_fifo;

    uint8_t addr;
    uint8_t timing;
    uint8_t status;
    uint8_t subaddr;
    uint8_t control;
    uint8_t count;

    /* log every transfer under plain qemu_log, for finding what drivers expect */
    bool debug;
};

#endif
