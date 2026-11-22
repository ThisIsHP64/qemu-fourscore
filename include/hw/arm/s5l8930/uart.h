/*
 * fourscore s5l8930 uart
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_ARM_S5L8930_UART_H
#define HW_ARM_S5L8930_UART_H

#include "hw/core/sysbus.h"
#include "chardev/char-fe.h"
#include "qom/object.h"

#define TYPE_S5L8930_UART "s5l8930-uart"
OBJECT_DECLARE_SIMPLE_TYPE(S5L8930UARTState, S5L8930_UART)

#define S5L8930_UART_SIZE       0x4000
#define S5L8930_UART_FIFO_DEPTH 16
#define S5L8930_UART_NUM_REGS   (S5L8930_UART_SIZE / 4)

struct S5L8930UARTState {
    SysBusDevice parent_obj;

    MemoryRegion iomem;
    CharFrontend chr;
    qemu_irq irq;

    uint32_t channel;
    /* plain storage registers, indexed by offset / 4 */
    uint32_t regs[S5L8930_UART_NUM_REGS];
    uint32_t events;                       /* sticky utrstat flag bits, write one to clear */
    uint8_t rx_fifo[S5L8930_UART_FIFO_DEPTH];
    uint32_t rx_count;
};

#endif
