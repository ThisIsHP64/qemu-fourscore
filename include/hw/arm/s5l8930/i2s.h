/*
 * fourscore s5l8930 i2s controller
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_ARM_S5L8930_I2S_H
#define HW_ARM_S5L8930_I2S_H

#include "hw/core/sysbus.h"
#include "hw/arm/s5l8930/cdma.h"
#include "qemu/audio.h"
#include "qemu/timer.h"
#include "qom/object.h"

#define TYPE_S5L8930_I2S "s5l8930-i2s"
OBJECT_DECLARE_SIMPLE_TYPE(S5L8930I2SState, S5L8930_I2S)

/* the device tree window of each controller: reg 0x45n0400, size 0xc00 */
#define S5L8930_I2S_SIZE 0xc00
/* the transmit fifo the cdma channel writes to (device tree dma-channels) */
#define S5L8930_I2S_TXDATA 0x10

/* bytes buffered between the dma engine and the host; ~46 ms of 44.1 khz stereo */
#define S5L8930_I2S_FIFO_SIZE 8192

struct S5L8930I2SState {
    SysBusDevice parent_obj;

    MemoryRegion iomem;
    uint32_t regs[S5L8930_I2S_SIZE / 4];

    /* transmit path: cdma pushes into the fifo, the host side drains it */
    S5L8930CDMAState *cdma;
    uint8_t fifo[S5L8930_I2S_FIFO_SIZE];
    uint32_t fifo_head;
    uint32_t fifo_len;
    bool tx_on;

    AudioBackend *audio_be;
    SWVoiceOut *voice;
    uint32_t sample_rate;
    /* without an audiodev a virtual clock timer drains the fifo at the sample rate */
    QEMUTimer *sink_timer;
    int64_t sink_last_ns;
};

void s5l8930_i2s_connect_cdma(S5L8930I2SState *s, S5L8930CDMAState *cdma, hwaddr base);

#endif
