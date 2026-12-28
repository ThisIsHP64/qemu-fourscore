/*
 * fourscore broadcom wi-fi firmware model, shared by the bcm4329 (sdio) and the bcm4334 (usb)
 *
 * the chip models own the transport: they pass the host's control messages and data frames in, and take
 * replies, events, and received frames through BCMWLANOps. this part never sees a bus header.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_ARM_S5L8930_BCM_WLAN_FW_H
#define HW_ARM_S5L8930_BCM_WLAN_FW_H

#include "hw/core/qdev.h"
#include "migration/vmstate.h"
#include "net/net.h"
#include "qapi/error.h"
#include "qemu/timer.h"

/* the firmware's event bitmap (event_msgs iovar) covers events 0..127 */
#define BCM_WLAN_EVENT_MASK_LEN 16
#define BCM_WLAN_SSID_MAX       32

/* what a message to the host carries, numbered as the sdpcm channels */
#define BCM_WLAN_CHAN_CTRL 0
#define BCM_WLAN_CHAN_EVT  1
#define BCM_WLAN_CHAN_DATA 2

/* where the firmware's scan and join state machines stand */
typedef enum BCMWLANScanState {
    BCM_WLAN_SCAN_IDLE,
    BCM_WLAN_SCAN_RUNNING,
    BCM_WLAN_SCAN_DONE,
} BCMWLANScanState;

typedef enum BCMWLANLinkState {
    BCM_WLAN_LINK_DOWN,
    BCM_WLAN_LINK_JOINING,
    BCM_WLAN_LINK_UP,
} BCMWLANLinkState;

typedef struct BCMWLANOps {
    /* the chip's name in log messages, and the version string the host prints */
    const char *name;
    const char *version;
    /* queues one message for the host */
    void (*send)(void *opaque, uint8_t chan, const uint8_t *payload, size_t len);
    /* how many messages the host has not taken yet */
    unsigned (*pending)(void *opaque);
} BCMWLANOps;

typedef struct BCMWLANFw {
    const BCMWLANOps *ops;
    void *opaque;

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

    uint8_t event_mask[BCM_WLAN_EVENT_MASK_LEN];
    bool event_mask_set;
    uint32_t infra;
    uint32_t auth;
    uint32_t wsec;
    uint32_t wpa_auth;
    uint32_t pm;
    uint32_t scan_state;
    /* the running scan reports through escan events, which carry the id the host gave it */
    bool escan;
    uint16_t escan_id;
    uint32_t link_state;
    /* the ssid the host last asked to join, kept for the failure path and get_ssid */
    uint8_t join_ssid[BCM_WLAN_SSID_MAX];
    uint32_t join_ssid_len;
    QEMUTimer *scan_timer;
    QEMUTimer *join_timer;
} BCMWLANFw;

extern const VMStateDescription vmstate_bcm_wlan_fw;

/* the properties of a chip whose state holds a BCMWLANFw as _field */
#define DEFINE_BCM_WLAN_PROPERTIES(_state, _field)                      \
    DEFINE_PROP_MACADDR("mac", _state, _field.mac),                     \
    DEFINE_PROP_NETDEV("netdev", _state, _field.conf.peers),            \
    DEFINE_PROP_STRING("ap-ssid", _state, _field.ap_ssid),              \
    DEFINE_PROP_STRING("ap-country", _state, _field.ap_country),        \
    DEFINE_PROP_UINT8("ap-channel", _state, _field.ap_channel, 6),      \
    /* logs every ioctl, event, and frame through qemu_log */           \
    DEFINE_PROP_BOOL("debug", _state, _field.debug, false)

void bcm_wlan_fw_realize(BCMWLANFw *s, DeviceState *dev, const BCMWLANOps *ops, void *opaque, Error **errp);
void bcm_wlan_fw_unrealize(BCMWLANFw *s);
void bcm_wlan_fw_reset(BCMWLANFw *s);
/* one bcdc control message, answered on the control channel */
void bcm_wlan_fw_ioctl(BCMWLANFw *s, const uint8_t *msg, size_t len);
/* one bdc framed ethernet packet */
void bcm_wlan_fw_tx_data(BCMWLANFw *s, const uint8_t *bdc, size_t len);
/* the host took a message, so a stalled backend may deliver again */
void bcm_wlan_fw_rx_drained(BCMWLANFw *s);

#endif
