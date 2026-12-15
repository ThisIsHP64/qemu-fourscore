/*
 * fourscore s5l8930 i2s controller
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_ARM_S5L8930_I2S_H
#define HW_ARM_S5L8930_I2S_H

#include "hw/core/sysbus.h"
#include "hw/arm/s5l8930/cdma.h"
#include "hw/arm/s5l8930/pmgr.h"
#include "qemu/audio.h"
#include "qemu/timer.h"
#include "qom/object.h"

#define TYPE_S5L8930_I2S "s5l8930-i2s"
OBJECT_DECLARE_SIMPLE_TYPE(S5L8930I2SState, S5L8930_I2S)

/* the device tree window of each controller: reg 0x45n0400, size 0xc00 */
#define S5L8930_I2S_SIZE 0xc00
/* the fifos the cdma channels use (device tree dma-channels: tx first, then rx) */
#define S5L8930_I2S_TXDATA 0x10
#define S5L8930_I2S_RXDATA 0x38

/* bytes buffered between the dma engine and the host; ~46 ms of 44.1 khz stereo */
#define S5L8930_I2S_FIFO_SIZE 8192
/*
 * receive is clocked by transmit, which can move a whole transmit fifo in one
 * burst before the receive channel runs; twice the room means it always fits
 */
#define S5L8930_I2S_RX_FIFO_SIZE (2 * S5L8930_I2S_FIFO_SIZE)

typedef struct S5L8930I2SFifo {
    uint8_t buf[S5L8930_I2S_RX_FIFO_SIZE];
    uint32_t size;
    uint32_t head;
    uint32_t len;
} S5L8930I2SFifo;

struct S5L8930I2SState {
    SysBusDevice parent_obj;

    MemoryRegion iomem;
    uint32_t regs[S5L8930_I2S_SIZE / 4];
    S5L8930CDMAState *cdma;

    /*
     * transmit path: cdma pushes into the fifo, the host side drains it. the guest is paced by
     * the virtual clock at the programmed rate (tx_start_ns, tx_pushed), not by host draining
     */
    S5L8930I2SFifo tx;
    bool tx_on;
    int64_t tx_start_ns;
    uint64_t tx_pushed;
    QEMUTimer *pace_timer;
    /* receive path: the codec side fills the fifo, cdma pulls from it */
    S5L8930I2SFifo rx;
    bool rx_on;
    /* host microphone samples waiting for the i2s clock; host data, so not migrated */
    S5L8930I2SFifo mic;
    /* the microphone feeds the clock only once it has a backlog (see i2s_rx_clock) */
    bool mic_primed;

    AudioBackend *audio_be;
    SWVoiceOut *voice;
    SWVoiceIn *voice_in;
    /* the rate without a clock register to follow, and the rate the voices run at now */
    uint32_t sample_rate;
    uint32_t rate;
    /*
     * the pmgr word holding this interface's bit clock in hz (0 for none): ios writes it before
     * starting a stream, 64 bit clocks per stereo frame, and changes it with the audio session
     * (voice control runs at 22.05 khz, everything else at 44.1 khz)
     */
    S5L8930PMGRState *pmgr;
    uint32_t rate_reg;
    /* without an audiodev virtual clock timers move samples at the sample rate */
    QEMUTimer *sink_timer;
    int64_t sink_last_ns;
    QEMUTimer *source_timer;
    int64_t source_last_ns;
};

void s5l8930_i2s_connect_cdma(S5L8930I2SState *s, S5L8930CDMAState *cdma, hwaddr base);

#endif
