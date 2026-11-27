/*
 * fourscore bcm4329 wi-fi chip, sdio side (high level model)
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_ARM_S5L8930_BCM4329_H
#define HW_ARM_S5L8930_BCM4329_H

#include "hw/core/qdev.h"
#include "net/net.h"
#include "qemu/timer.h"
#include "qom/object.h"

#define TYPE_BCM4329 "bcm4329-sdio"
OBJECT_DECLARE_SIMPLE_TYPE(BCM4329State, BCM4329)

/* chip ram as the apple chip manager sizes it for revision b1 */
#define BCM4329_RAM_SIZE   0x48000
#define BCM4329_NUM_CORES  5
#define BCM4329_CORE_WORDS (0x1000 / 4)
#define BCM4329_CIS_SIZE   0x100
/* the firmware's event bitmap (event_msgs iovar) covers events 0..127 */
#define BCM4329_EVENT_MASK_LEN 16
#define BCM4329_SSID_MAX   32

/* where the emulated firmware's scan and join state machines stand */
typedef enum BCM4329ScanState {
    BCM4329_SCAN_IDLE,
    BCM4329_SCAN_RUNNING,
    BCM4329_SCAN_DONE,
} BCM4329ScanState;

typedef enum BCM4329LinkState {
    BCM4329_LINK_DOWN,
    BCM4329_LINK_JOINING,
    BCM4329_LINK_UP,
} BCM4329LinkState;

struct BCM4329State {
    DeviceState parent_obj;

    qemu_irq card_irq;
    MACAddr mac;
    bool debug;
    /* the one open access point the firmware sees while a netdev backs it */
    char *ap_ssid;
    /* iso 3166 code in the access point's 802.11d country element */
    char *ap_country;
    uint8_t ap_channel;

    /* ethernet frames to and from the host side network backend */
    NICState *nic;
    NICConf conf;
    QEMUBH *rx_flush_bh;

    /* firmware state */
    uint8_t event_mask[BCM4329_EVENT_MASK_LEN];
    bool event_mask_set;
    uint32_t infra;
    uint32_t auth;
    uint32_t wsec;
    uint32_t wpa_auth;
    uint32_t pm;
    uint32_t scan_state;
    uint32_t link_state;
    /* the ssid the host last asked to join, kept for the failure path and get_ssid */
    uint8_t join_ssid[BCM4329_SSID_MAX];
    uint32_t join_ssid_len;
    QEMUTimer *scan_timer;
    QEMUTimer *join_timer;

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
