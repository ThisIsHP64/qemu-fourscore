/*
 * fourscore st lis331dlh accelerometer (i2c2 0x19 on the n90)
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_ARM_S5L8930_LIS331DLH_H
#define HW_ARM_S5L8930_LIS331DLH_H

#include "hw/i2c/i2c.h"
#include "qom/object.h"

#define TYPE_LIS331DLH "lis331dlh-accel"
OBJECT_DECLARE_SIMPLE_TYPE(LIS331DLHState, LIS331DLH)

#define LIS331DLH_REGS 0x40

struct LIS331DLHState {
    I2CSlave parent_obj;

    uint8_t regs[LIS331DLH_REGS];
    uint8_t ptr;
    bool ptr_pending;
    bool auto_inc;
    /* clockwise turn of the device as the user holds it: 0, 90, 180 or 270 */
    uint32_t rotation;
};

/* points gravity for a device turned clockwise by degrees (a multiple of 90) */
void lis331dlh_set_rotation(LIS331DLHState *s, uint32_t degrees);

#endif
