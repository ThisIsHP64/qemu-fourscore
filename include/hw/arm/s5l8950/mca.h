/*
 * fourscore s5l8950x mca audio port
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_ARM_S5L8950_MCA_H
#define HW_ARM_S5L8950_MCA_H

#include "hw/arm/s5l8930/audio-stream.h"
#include "hw/arm/s5l8950/pmgr.h"
#include "hw/core/sysbus.h"
#include "qom/object.h"

#define TYPE_S5L8950_MCA "s5l8950-mca"
OBJECT_DECLARE_SIMPLE_TYPE(S5L8950MCAState, S5L8950_MCA)

#define S5L8950_MCA_SIZE    0x1000
/* the fifos the cdma channels use */
#define S5L8950_MCA_TXDATA  0x28
#define S5L8950_MCA_RXDATA  0x3c

struct S5L8950MCAState {
    SysBusDevice parent_obj;

    MemoryRegion iomem;
    uint32_t regs[S5L8950_MCA_SIZE / 4];
    S5L8930AudioStream stream;
    /* the clock generator that feeds the port */
    S5L8950PMGRState *pmgr;
    uint32_t nco;
    /* frames per second from the part that makes the clocks while the port does not, 0 if none has yet */
    uint32_t line_rate;
    /* of the part that plays this port, see S5L8930AudioStream */
    uint32_t gain;
};

void s5l8950_mca_connect_cdma(S5L8950MCAState *s, S5L8930CDMAState *cdma, hwaddr base);

/* for the part on the port that makes its clocks: sets their rate in frames per second */
void s5l8950_mca_set_line_rate(S5L8950MCAState *s, uint32_t rate);
/* sets how loud the part on the port plays, up to S5L8930_AUDIO_UNITY */
void s5l8950_mca_set_gain(S5L8950MCAState *s, uint32_t gain);

#endif
