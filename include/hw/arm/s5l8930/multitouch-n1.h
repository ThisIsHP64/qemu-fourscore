/*
 * fourscore multitouch controller (N1) on spi1
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_ARM_S5L8930_MULTITOUCH_N1_H
#define HW_ARM_S5L8930_MULTITOUCH_N1_H

#include "hw/core/qdev.h"

#define TYPE_MULTITOUCH_N1 "fourscore-multitouch-n1"

/* values of the family-id property: the sensors of the iphone 4 and the iphone 5 */
#define MULTITOUCH_N1_FAMILY_N90 0x50
#define MULTITOUCH_N1_FAMILY_N42 0x57

/*
 * the controller has no pointer handler of its own: the skin owns the host pointer and hands it the
 * finger. x and y span the panel as 0 to INPUT_EVENT_ABS_MAX. a batch of calls ends with sync, which
 * sends one frame however many of them came before it
 */
void multitouch_n1_move(DeviceState *dev, int x, int y);
void multitouch_n1_press(DeviceState *dev, bool down);
void multitouch_n1_sync(DeviceState *dev);

#endif
