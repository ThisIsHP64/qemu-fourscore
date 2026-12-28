/*
 * fourscore bcm4329 wi-fi chip, sdio side (high level model)
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_ARM_S5L8930_BCM4329_H
#define HW_ARM_S5L8930_BCM4329_H

#include "hw/core/qdev.h"
#include "hw/arm/s5l8930/bcm-wlan-fw.h"
#include "qom/object.h"

#define TYPE_BCM4329 "bcm4329-sdio"
OBJECT_DECLARE_SIMPLE_TYPE(BCM4329State, BCM4329)

/* chip ram as the apple chip manager sizes it for revision b1 */
#define BCM4329_RAM_SIZE   0x48000
#define BCM4329_NUM_CORES  5
#define BCM4329_CORE_WORDS (0x1000 / 4)
#define BCM4329_CIS_SIZE   0x100
struct BCM4329State {
    DeviceState parent_obj;

    qemu_irq card_irq;
    BCMWLANFw fw;

    /* function 0: cccr bytes and the three function basic register blocks */
    uint8_t cccr[0x100];
    uint8_t fbr[3][0x100];
    uint16_t rca;
    /* common, function 1 and function 2 cis, built once at realize */
    uint8_t cis[3 * BCM4329_CIS_SIZE];
    /* function 1: backplane window and the chip clock and other function registers */
    uint32_t sb_window;
    uint8_t f1_regs[0x20];
    uint32_t core_regs[BCM4329_NUM_CORES][BCM4329_CORE_WORDS];
    uint8_t *ram;
    bool downloaded;
    bool booted;
    /* the latched cmd53: function, start address and address mode */
    uint8_t xfer_func;
    uint32_t xfer_addr;
    bool xfer_incr;
    /* frames queued for the host on function 2, with the read position in the first */
    GQueue rx_frames;
    uint32_t rx_pos;
    uint8_t tx_seq;
    uint8_t host_seq;
};

#endif
