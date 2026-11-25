/*
 * fourscore s5l8930 spi controller
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_ARM_S5L8930_SPI_H
#define HW_ARM_S5L8930_SPI_H

#include "hw/core/sysbus.h"
#include "hw/ssi/ssi.h"
#include "hw/arm/s5l8930/cdma.h"
#include "qemu/fifo8.h"
#include "qom/object.h"

#define TYPE_S5L8930_SPI "s5l8930-spi"
OBJECT_DECLARE_SIMPLE_TYPE(S5L8930SPIState, S5L8930_SPI)

#define S5L8930_SPI_SIZE       0x1000
#define S5L8930_SPI_FIFO_DEPTH 16

struct S5L8930SPIState {
    SysBusDevice parent_obj;

    MemoryRegion iomem;
    SSIBus *bus;
    qemu_irq irq;
    qemu_irq cs_line;

    Fifo8 tx_fifo;
    Fifo8 rx_fifo;

    uint32_t ctrl;
    uint32_t setup;
    uint32_t status;     /* event bits only; fifo levels are computed on read */
    uint32_t pin;
    uint32_t clkdiv;
    uint32_t rx_count;   /* bytes left to clock in for a receive only transfer */
    uint32_t regs_misc[6];
    S5L8930CDMAState *cdma;
    bool tx_seen;        /* bytes were sent since the receive count was set */
    uint32_t dma_sent;   /* bytes a dma transmit has clocked out since the length was set */
};

void s5l8930_spi_connect_cdma(S5L8930SPIState *s, S5L8930CDMAState *cdma, hwaddr base);

#endif
