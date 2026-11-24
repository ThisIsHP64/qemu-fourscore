/*
 * fourscore s5l8930 sdio host controller (sdhci 2.0 register layout)
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_ARM_S5L8930_SDHCI_H
#define HW_ARM_S5L8930_SDHCI_H

#include "hw/core/sysbus.h"
#include "hw/arm/s5l8930/cdma.h"
#include "qom/object.h"

#define TYPE_S5L8930_SDHCI "s5l8930-sdhci"
OBJECT_DECLARE_SIMPLE_TYPE(S5L8930SDHCIState, S5L8930_SDHCI)

#define S5L8930_SDHCI_SIZE      0x1000
#define S5L8930_SDHCI_REGS      0x100
/* the buffer data port, which is also the cdma fifo address named by the device tree */
#define S5L8930_SDHCI_DATA_PORT 0x20
/* cmd53 moves at most 511 blocks and the controller advertises 2048 byte blocks */
#define S5L8930_SDHCI_MAX_XFER  (512 * 2048)

struct S5L8930SDHCIState {
    SysBusDevice parent_obj;

    MemoryRegion iomem;
    qemu_irq irq;
    S5L8930CDMAState *cdma;
    Object *card;
    bool debug;

    uint8_t regs[S5L8930_SDHCI_REGS];
    bool card_irq;
    /* the data phase in flight: direction, total length and bytes moved so far */
    bool xfer_active;
    bool xfer_read;
    uint32_t xfer_len;
    uint32_t xfer_pos;
    uint8_t *buf;
};

/* lets the cdma engine stream the data phase through the buffer data port */
void s5l8930_sdhci_connect_cdma(S5L8930SDHCIState *s, S5L8930CDMAState *cdma, hwaddr base);

#endif
