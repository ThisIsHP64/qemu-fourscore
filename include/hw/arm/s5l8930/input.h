/*
 * fourscore user input: the touch controller, the device frame, and the web remote of a phone
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_ARM_S5L8930_INPUT_H
#define HW_ARM_S5L8930_INPUT_H

#include "hw/arm/s5l8930/displaypipe.h"
#include "hw/ssi/ssi.h"
#include "qom/object.h"

typedef struct FourscoreInputConfig {
    S5L8930DisplayPipeState *display;
    DeviceState *gpio;
    SSIBus *touch_bus;
    /* told how the host has turned the device; NULL when the phone has no model of one */
    Object *accel;
    /* a MULTITOUCH_N1_FAMILY_* value */
    uint32_t touch_family;
    /* gpio pins, port * 8 + pin */
    unsigned touch_cs_pin;
    unsigned touch_irq_pin;
    unsigned touch_reset_pin;
    /* device frame description, or NULL for the bare panel */
    const char *skin_layout;
    /* web remote, off while the port is 0 */
    uint16_t remote_port;
    const char *remote_token_file;
} FourscoreInputConfig;

/* creates the devices as children of soc and connects them; the parts config names must be realized */
bool fourscore_input_create(Object *soc, const FourscoreInputConfig *config, Error **errp);

#endif
