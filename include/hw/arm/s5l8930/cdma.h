/*
 * fourscore s5l8930 cdma dma engine with inline aes filters
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_ARM_S5L8930_CDMA_H
#define HW_ARM_S5L8930_CDMA_H

#include "hw/core/sysbus.h"
#include "crypto/cipher.h"
#include "qom/object.h"

#define TYPE_S5L8930_CDMA "s5l8930-cdma"
OBJECT_DECLARE_SIMPLE_TYPE(S5L8930CDMAState, S5L8930_CDMA)

/* the device tree maps 0x26000 of channels and 0x9000 of aes filter contexts */
#define S5L8930_CDMA_CHAN_SIZE    0x26000
#define S5L8930_CDMA_AES_SIZE     0x9000
#define S5L8930_CDMA_CHANNELS     (S5L8930_CDMA_CHAN_SIZE >> 12)
/* the a6 has the same engine with 43 usable channels in a 0x2d000 window */
#define S5L8930_CDMA_MAX_CHANNELS 45
#define S5L8930_CDMA_AES_CTXS     (S5L8930_CDMA_AES_SIZE >> 12)
#define S5L8930_CDMA_IRQ_BASE     0x30
#define S5L8930_CDMA_MAX_PERIPHS  24

/*
 * a peripheral fifo the engine can stream to or from. both callbacks move up to
 * len bytes and return how many were moved; returning 0 means "not ready yet",
 * and the peripheral calls s5l8930_cdma_kick() once it can make progress.
 */
typedef struct S5L8930CDMAPeripheral {
    uint32_t fifo_addr;
    size_t (*pull)(void *opaque, uint8_t *buf, size_t len);
    size_t (*push)(void *opaque, const uint8_t *buf, size_t len);
    void *opaque;
} S5L8930CDMAPeripheral;

typedef struct S5L8930CDMAChannel {
    uint32_t settings;
    uint32_t fifo_addr;
    uint32_t remaining;
    uint32_t chain;
    uint32_t start_cmd;

    bool running;
    bool done_pending;
    uint32_t cur_entry;     /* address of the chain entry being executed */
    uint32_t seg_addr;
    uint32_t seg_left;
    bool seg_last;
    uint8_t iv[16];         /* cbc state: the loaded iv, then the last cipher block */
    uint32_t m2m_cfg;       /* config word of a memory to memory channel */
    bool m2m_armed;         /* started and waiting for its partner channel */
    bool flushed;           /* a flush request was accepted and not yet aborted */
    bool halted;            /* stopped after it ran, by itself or on request */
    bool report_end;        /* the chain register reads back the stop entry once done */
} S5L8930CDMAChannel;

typedef struct S5L8930CDMAAesCtx {
    uint32_t config;
    uint32_t iv[4];
    uint32_t key[8];
} S5L8930CDMAAesCtx;

struct S5L8930CDMAState {
    SysBusDevice parent_obj;

    MemoryRegion chan_iomem;
    MemoryRegion aes_iomem;
    qemu_irq irq[S5L8930_CDMA_MAX_CHANNELS];

    uint32_t active_mask[2];
    S5L8930CDMAChannel chan[S5L8930_CDMA_MAX_CHANNELS];
    /* channel windows this chip has, counting the global one */
    uint32_t num_channels;
    /* whether a stopped channel says so in its status, as on the a6 */
    bool halted_status;
    S5L8930CDMAAesCtx aes[S5L8930_CDMA_AES_CTXS];

    S5L8930CDMAPeripheral periph[S5L8930_CDMA_MAX_PERIPHS];
    int num_periphs;
    /* logs every chain entry and data movement; for bring up */
    bool debug;
};

void s5l8930_cdma_register_peripheral(S5L8930CDMAState *s,
                                      const S5L8930CDMAPeripheral *p);
void s5l8930_cdma_kick(S5L8930CDMAState *s);

#endif
