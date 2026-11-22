/*
 * fourscore usb/ip server: exports the emulated phone's usb device to the host
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_ARM_S5L8930_USBIP_H
#define HW_ARM_S5L8930_USBIP_H

#include "qemu/queue.h"

#define USBIP_MAX_INTERFACES 16

typedef struct UsbipDeviceInfo {
    uint16_t vendor;
    uint16_t product;
    uint16_t bcd_device;
    uint8_t dev_class;
    uint8_t dev_subclass;
    uint8_t dev_protocol;
    uint8_t config_value;
    uint8_t num_configs;
    uint8_t num_interfaces;
    struct {
        uint8_t cls;
        uint8_t subclass;
        uint8_t protocol;
    } intf[USBIP_MAX_INTERFACES];
} UsbipDeviceInfo;

typedef struct UsbipUrb {
    uint32_t seqnum;
    uint8_t ep;
    bool dir_in;
    uint8_t setup[8];
    uint32_t len;          /* requested length (in) or data length (out) */
    uint32_t actual;       /* bytes moved so far */
    uint8_t *data;
    bool internal;         /* issued by the emulator itself, never sent to the host */
    void (*internal_done)(void *opaque, struct UsbipUrb *urb, int status);
    void *internal_opaque;
    /* two links because a transfer sits on the server's list and a device queue at once */
    QTAILQ_ENTRY(UsbipUrb) track;   /* the server's in flight list */
    QTAILQ_ENTRY(UsbipUrb) next;    /* the device's own queues */
} UsbipUrb;

typedef struct UsbipDeviceOps {
    /* hands a new transfer to the device; it completes later via usbip_complete() */
    void (*submit)(void *opaque, UsbipUrb *urb);
    /* withdraws a transfer that has not completed; returns false if the device no longer holds it */
    bool (*unlink)(void *opaque, UsbipUrb *urb);
} UsbipDeviceOps;

typedef struct UsbipServer UsbipServer;

UsbipServer *usbip_server_new(const char *host, uint16_t port,
                              const UsbipDeviceOps *ops, void *opaque,
                              Error **errp);
/* publishes (info != NULL) or unplugs (info == NULL) the device */
void usbip_server_set_device(UsbipServer *s, const UsbipDeviceInfo *info);
/* finishes a transfer with a negative errno or 0; frees it */
void usbip_complete(UsbipServer *s, UsbipUrb *urb, int status);

/* registers an internal transfer so it completes through usbip_complete() like a host one */
void usbip_track_internal(UsbipServer *s, UsbipUrb *urb);

UsbipUrb *usbip_urb_new_internal(uint8_t ep, bool dir_in, const uint8_t setup[8],
                                 uint32_t len,
                                 void (*done)(void *, UsbipUrb *, int), void *opaque);

#endif
