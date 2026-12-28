/*
 * fourscore bcm4334 wi-fi chip, usb (hsic) side
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_ARM_S5L8950_BCM4334_H
#define HW_ARM_S5L8950_BCM4334_H

/* a usb device with two gpio inputs and two outputs beside the bus */
#define TYPE_BCM4334 "bcm4334-usb"

/* in: high while the host may use the bus. out: the chip's answer to it */
#define BCM4334_HOST_READY   "host-ready"
#define BCM4334_DEVICE_READY "device-ready"
/* in: low holds the chip in reset. out: asks the host to take the bus up again */
#define BCM4334_RESET        "reset"
#define BCM4334_REMOTE_WAKE  "remote-wake"

#endif
