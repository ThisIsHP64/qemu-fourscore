/*
 * fourscore s5l8950x flash controller and the iphone 5's ppn flash package
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_ARM_S5L8950_FMI_PPN_H
#define HW_ARM_S5L8950_FMI_PPN_H

#include "hw/core/sysbus.h"
#include "hw/arm/s5l8930/cdma.h"
#include "qemu/fifo8.h"
#include "system/block-backend.h"
#include "qom/object.h"

#define TYPE_S5L8950_FMI "s5l8950-fmi"
OBJECT_DECLARE_SIMPLE_TYPE(S5L8950FMIState, S5L8950_FMI)

#define S5L8950_FMI_BUSES       2
#define S5L8950_FMI_BUS_SIZE    0x100000

/* the 16 gb package: one chip enable per bus with two caus, the planes that work on their own */
#define PPN_CAUS                2
#define PPN_BLOCKS              1056
#define PPN_PAGES               256
#define PPN_SLC_PAGES           128
#define PPN_PAGE_DATA           16384
#define PPN_PAGE_META           64
#define PPN_PAGE_RAW            (PPN_PAGE_DATA + PPN_PAGE_META)
#define PPN_BUS_PAGES           (PPN_CAUS * PPN_BLOCKS * PPN_PAGES)

/*
 * backing file record per page: data, metadata, one flag byte, and padding. a zero flag is an erased
 * page, so a hole in a sparse file reads as erased flash. the padding makes a block's records a
 * multiple of 4 kib, so that erasing one leaves a hole. the record of (bus, cau, block, page) is
 * number ((bus * caus + cau) * blocks + block) * pages + page. tools/fourscore_tools writes the same.
 */
#define PPN_RECORD_BYTES        16512
#define PPN_RECORD_META         PPN_PAGE_DATA
#define PPN_RECORD_FLAG         PPN_PAGE_RAW
#define PPN_FLAG_MLC            1
#define PPN_FLAG_SLC            2

#define PPN_QUEUE               64
#define PPN_FEATURES            64
#define PPN_FEATURE_BYTES       16
#define PPN_REPLY_BYTES         1024
#define FMI_SEQ_FIFO            32
#define FMI_SEQ_RAM             64

typedef struct PPNFeature {
    uint32_t address;
    uint8_t value[PPN_FEATURE_BYTES];
} PPNFeature;

typedef struct PPNRead {
    uint32_t row;
    uint32_t column;
    uint32_t bytes;
} PPNRead;

/* a queue of words the driver fills or drains; ram keeps old entries, which the firmware reads back */
typedef struct FMIWordFifo {
    uint32_t word[FMI_SEQ_FIFO];
    unsigned int head;
    unsigned int level;
} FMIWordFifo;

typedef struct S5L8950FMIBus {
    struct S5L8950FMIState *fmi;
    int index;
    MemoryRegion iomem;
    qemu_irq irq;

    uint32_t config;
    uint32_t control;
    uint32_t events;
    uint32_t event_en;
    uint32_t transfer;
    uint32_t seed;
    uint32_t nand_on;
    uint32_t if_ctrl;
    uint32_t ce_mask;
    uint32_t trigger;
    uint32_t cmd;
    uint32_t addr[2];
    uint32_t naddr;
    uint32_t delay;
    uint32_t done_en;
    uint32_t done;
    uint32_t status_byte;
    uint32_t status_match;

    /* the command sequencer */
    uint32_t seq_ram[FMI_SEQ_RAM];
    FMIWordFifo seq_cmd;
    FMIWordFifo seq_arg;
    FMIWordFifo seq_result;
    uint32_t seq_events;
    uint32_t seq_event_en;
    uint32_t seq_code;
    uint32_t seq_timeout;
    unsigned int seq_pc;
    unsigned int seq_end;
    bool seq_halted;
    bool seq_running;

    /* the package */
    /* what a status poll returns, and the outcome of the last command that was not a read */
    uint8_t status;
    uint8_t mutation_status;
    uint32_t row;
    uint32_t feature;
    PPNRead read[PPN_QUEUE];
    unsigned int read_head;
    unsigned int read_level;
    uint8_t out[PPN_PAGE_RAW];
    uint32_t out_len;
    uint32_t out_pos;
    uint8_t in[PPN_PAGE_RAW];
    uint32_t in_len;
    PPNFeature features[PPN_FEATURES];
    unsigned int num_features;

    /* between the bus and the dma engine; fifo8 owns memory, so these stay past a reset */
    Fifo8 data;
    Fifo8 meta;
    /* bytes a transmit by pio still waits for */
    uint32_t pio_tx;
    /* the dma engine is in one of the callbacks */
    bool in_dma;
} S5L8950FMIBus;

struct S5L8950FMIState {
    SysBusDevice parent_obj;

    S5L8950FMIBus bus[S5L8950_FMI_BUSES];
    BlockBackend *blk;
    S5L8930CDMAState *cdma;
    /* log every register access, and every page operation; for bring up */
    bool debug;
    bool trace_pages;
};

/* registers the data and metadata fifos of both buses with the dma engine */
void s5l8950_fmi_connect_cdma(S5L8950FMIState *s, S5L8930CDMAState *cdma, const hwaddr *bus_base);

#endif
