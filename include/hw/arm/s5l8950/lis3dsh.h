/*
 * fourscore st lis3dsh accelerometer (i2c1 0x1d on the n42)
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_ARM_S5L8950_LIS3DSH_H
#define HW_ARM_S5L8950_LIS3DSH_H

#include "hw/arm/s5l8930/i2c-regfile.h"
#include "qom/object.h"

#define TYPE_LIS3DSH "lis3dsh-accel"
OBJECT_DECLARE_SIMPLE_TYPE(LIS3DSHState, LIS3DSH)

struct LIS3DSHState {
    FourscoreI2CRegfileState parent_obj;

    /* clockwise turn of the device as the user holds it: 0, 90, 180, or 270 */
    uint32_t rotation;
    qemu_irq int1;
    QEMUTimer *fifo_timer;
    /* time between two samples, 0 while the fifo does not fill */
    int64_t fifo_period_ns;
    /* the fifo was empty at this time, as far as its samples have been read */
    int64_t fifo_base_ns;
};

#endif
