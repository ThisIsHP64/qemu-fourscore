/*
 * fourscore s5l8930 i2s controller
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_ARM_S5L8930_I2S_H
#define HW_ARM_S5L8930_I2S_H

#include "hw/core/sysbus.h"
#include "hw/arm/s5l8930/audio-stream.h"
#include "hw/arm/s5l8930/cdma.h"
#include "hw/arm/s5l8930/pmgr.h"
#include "qom/object.h"

#define TYPE_S5L8930_I2S "s5l8930-i2s"
OBJECT_DECLARE_SIMPLE_TYPE(S5L8930I2SState, S5L8930_I2S)

/* the device tree window of each controller: reg 0x45n0400, size 0xc00 */
#define S5L8930_I2S_SIZE 0xc00
/* the fifos the cdma channels use (device tree dma-channels: tx first, then rx) */
#define S5L8930_I2S_TXDATA 0x10
#define S5L8930_I2S_RXDATA 0x38

struct S5L8930I2SState {
    SysBusDevice parent_obj;

    MemoryRegion iomem;
    uint32_t regs[S5L8930_I2S_SIZE / 4];
    S5L8930AudioStream stream;
    /*
     * the pmgr word holding this interface's bit clock in hz (0 for none): ios writes it before
     * starting a stream, 64 bit clocks per stereo frame, and changes it with the audio session
     * (voice control runs at 22.05 khz, everything else at 44.1 khz)
     */
    S5L8930PMGRState *pmgr;
    uint32_t rate_reg;
};

void s5l8930_i2s_connect_cdma(S5L8930I2SState *s, S5L8930CDMAState *cdma, hwaddr base);

#endif
