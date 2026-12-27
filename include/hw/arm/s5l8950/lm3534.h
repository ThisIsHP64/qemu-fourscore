/*
 * fourscore ti lm3534 backlight driver of the iphone 5
 *
 * ios (AppleLMBacklight) reads register 0x10 when it starts and sets or clears its bit 0 to switch the light. the
 * brightness level goes over the soc's dwi block, so nothing else here is used.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_ARM_S5L8950_LM3534_H
#define HW_ARM_S5L8950_LM3534_H

#define TYPE_LM3534 "lm3534"

#endif
