/*
 * fourscore bcm4329: interface between the sdio side (bcm4329.c) and the
 * emulated dongle firmware (bcm4329-fw.c)
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_ARM_S5L8930_BCM4329_FW_H
#define HW_ARM_S5L8930_BCM4329_FW_H

#include "qemu/log.h"
#include "qapi/error.h"
#include "hw/arm/s5l8930/bcm4329.h"

/* sdpcm channels: ioctl replies, firmware events, ethernet data */
#define SDPCM_CHAN_CTRL 0
#define SDPCM_CHAN_EVT  1
#define SDPCM_CHAN_DATA 2

/* a firmware version string in the shape the host prints */
#define BCM4329_FW_VERSION "wl0: Fourscore BCM4329 model version 4.218.248.0\n"
/* the access point's name unless the ap-ssid property gives another */
#define BCM4329_DEFAULT_SSID "Fourscore"
/* the access point advertises this country, which setup assistant offers first */
#define BCM4329_DEFAULT_COUNTRY "US"

#define BCM_DPRINTF(s, fmt, ...) do {                 \
        if ((s)->debug) {                             \
            qemu_log("bcm4329: " fmt, ## __VA_ARGS__); \
        }                                             \
    } while (0)

/* provided by bcm4329.c: appends one sdpcm frame for the host and raises the frame interrupt */
void bcm4329_queue_frame(BCM4329State *s, uint8_t chan, const uint8_t *payload, size_t len);

/* provided by bcm4329-fw.c */
void bcm4329_fw_realize(BCM4329State *s, Error **errp);
void bcm4329_fw_unrealize(BCM4329State *s);
void bcm4329_fw_reset(BCM4329State *s);
/* one bcdc control message from channel 0, answered on channel 0 */
void bcm4329_fw_ioctl(BCM4329State *s, const uint8_t *msg, size_t len);
/* one bdc framed ethernet packet from channel 2 */
void bcm4329_fw_tx_data(BCM4329State *s, const uint8_t *bdc, size_t len);
/* the host retired a queued frame, so a stalled backend may deliver again */
void bcm4329_fw_rx_drained(BCM4329State *s);

#endif
