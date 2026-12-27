/*
 * fourscore: the volume registers that the cirrus codec and speaker amplifier of the iphone 5 share
 *
 * half decibels: 0x01 is 0.5 db, 0x18 the loudest at 12 db, 0xff -0.5 db, and 0x34 the quietest at -102 db. 0x19 is
 * mute, and so is what lies between it and 0x34.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_ARM_S5L8950_CIRRUS_VOLUME_H
#define HW_ARM_S5L8950_CIRRUS_VOLUME_H

#include "hw/arm/s5l8930/audio-stream.h"
#include <math.h>

#define CIRRUS_VOLUME_MAX   0x18
#define CIRRUS_VOLUME_MIN   0x34

/* the gain of a volume register, where top is what the top of the volume bar writes and plays at full level */
static inline uint32_t s5l8950_cirrus_gain(uint8_t volume, uint8_t top)
{
    if (volume > CIRRUS_VOLUME_MAX && volume < CIRRUS_VOLUME_MIN) {
        return 0;
    }
    /* what a mixer sets above the top of the bar has no headroom left here */
    return MIN(lround(S5L8930_AUDIO_UNITY * pow(10, ((volume ^ 0x80) - 0x80 - ((top ^ 0x80) - 0x80)) / 40.0)),
               S5L8930_AUDIO_UNITY);
}

#endif
