/*
 * fourscore s5l8950x flash controller and the iphone 5's ppn flash package
 *
 * two buses, each with the register blocks of the a4's controller: a core (+0x0), a nand command engine
 * (+0x40000), and an ecc block (+0x80000), which this package does not need. the a6 adds a sequencer at
 * +0xc0000 that runs small programs, so that the iop firmware can queue whole multi page operations:
 *   +0x00 +0x04     command fifo and its level        +0x10  code of the last event
 *   +0x14 +0x18     argument fifo and its level       +0x20 +0x24  events and their enable
 *   +0x30 +0x34     result fifo and its level         +0x2c  timeout
 *   +0x1000         program memory; +0x2000, +0x3000, and +0x4000 show the entries of the fifos
 * its instructions, read from the firmware's programs and what it expects of them:
 *   08 0000oo       send command oo                   09 0000mm  select the chips in mask mm
 *   0a ccmmvv       wait until ready, then raise an event with code cc and the status unless
 *                   status & mm is vv; code 0 raises none
 *   0b 000000       move one transfer                 0c cccccc  raise an event with code cccccc
 *   0d 000000       stop until told to run again      0e nnnnnn  wait nnnnnn clocks
 *   0f rrrrrr v     write v to register r             10 rrrrrr  write an argument to register r
 *   11 00aann       run the nn words at aa            14 rrrrrr  put register r in the result fifo
 *   12 rrrrrr m v   wait until r & m is v
 *
 * the package speaks apple's ppn commands. it corrects errors itself and answers every operation with a
 * status byte. a page crosses the bus as four units of 1024 data, 16 metadata, and 3072 data bytes. a
 * row is the page in bits 0 to 7, the block in 8 to 18, the cau in 19 to 22, and in bit 23 whether to
 * use the block with one bit per cell (slc), which halves its pages.
 *
 * commands and dma are instant here, so the only waits are for dma to supply data that is not there yet.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "qapi/error.h"
#include "hw/core/irq.h"
#include "hw/core/qdev-properties.h"
#include "hw/core/qdev-properties-system.h"
#include "hw/arm/s5l8950/fmi-ppn.h"

#define FMI_CONFIG          0x00000
#define FMI_CONTROL         0x00004
#define FMI_EVENTS          0x0000c
#define FMI_EVENT_EN        0x00010
#define FMI_DATA            0x00014
#define FMI_META            0x00018
#define FMI_FIFO_STATUS     0x0001c
#define FMI_TRANSFER        0x00034
/* the seed that scrambles data for packages that cannot do it themselves; the boot page writer sets it */
#define FMI_SEED            0x0003c
#define FMI_NAND_ON         0x40000
#define FMI_IF_CTRL         0x40008
#define FMI_CE_MASK         0x4000c
#define FMI_TRIGGER         0x40010
#define FMI_CMD             0x40014
#define FMI_ADDR0           0x40018
#define FMI_ADDR1           0x4001c
#define FMI_NADDR           0x40020
#define FMI_DELAY           0x40024
#define FMI_DONE_EN         0x40040
#define FMI_DONE            0x40044
#define FMI_STATUS_BYTE     0x40048
#define FMI_STATUS_MATCH    0x4004c
#define FMI_ECC             0x80000
#define FMI_SEQ             0xc0000
#define SEQ_CMD             0xc0000
#define SEQ_CMD_LEVEL       0xc0004
#define SEQ_CODE            0xc0010
#define SEQ_ARG             0xc0014
#define SEQ_ARG_LEVEL       0xc0018
#define SEQ_EVENTS          0xc0020
#define SEQ_EVENT_EN        0xc0024
#define SEQ_TIMEOUT         0xc002c
#define SEQ_RESULT          0xc0030
#define SEQ_RESULT_LEVEL    0xc0034
#define SEQ_RAM             0xc1000
#define SEQ_CMD_RAM         0xc2000
#define SEQ_ARG_RAM         0xc3000
#define SEQ_RESULT_RAM      0xc4000

#define CONTROL_START       (1u << 0)
#define CONTROL_RX          (1u << 1)
#define CONTROL_TX          (1u << 2)
/* the sequencer clears its run bit when it stops, and goes on when the bit is written again */
#define CONTROL_SEQ_RUN     (1u << 8)
#define CONTROL_SEQ_FLUSH   (1u << 9)

#define EVT_XFER_DONE       (1u << 1)
#define EVT_POLL_MATCH      (1u << 8)
#define EVT_SEQUENCER       (1u << 28)
#define FIFO_READY          0x18

#define TRIG_CMD0           (1u << 0)
#define TRIG_CMD1           (1u << 1)
#define TRIG_ADDR           (1u << 3)
#define TRIG_POLL           0x50
#define TRIG_PHASES         (TRIG_CMD0 | TRIG_CMD1 | TRIG_ADDR)
#define DONE_MATCH          (1u << 5)

#define SEQ_EVENT_CODE      (1u << 0)
#define SEQ_LEVEL_HEAD      16

/* 1024 data bytes come before the metadata in a unit */
#define UNIT_DATA_FIRST     1024
/* the longest operation the package accepts is PPN_QUEUE pages, so a fifo never has to hold more */
#define DATA_FIFO_BYTES     (PPN_QUEUE * PPN_PAGE_RAW)
#define META_FIFO_BYTES     (PPN_QUEUE * PPN_PAGE_META)

#define OP_READ_LAST        0x0a
#define OP_READ_MORE        0x07
#define OP_READ_CONFIRM     0x37
#define OP_PROGRAM_LAST     0x8a
#define OP_PROGRAM_MORE     0x87
#define OP_PROGRAM_CONFIRM  0x17
#define OP_ERASE_LAST       0x6a
#define OP_ERASE_MORE       0x67
#define OP_ERASE_CONFIRM    0xd7
#define OP_PREPARE          0xb0
#define OP_PREPARE_CONFIRM  0xb8
#define OP_STATUS           0x77
#define OP_STATUS_CONFIRM   0x7d
#define OP_MUTATION_STATUS  0x79
#define OP_DATA_OUT         0x7a
#define OP_READ_ID          0x90
#define OP_PARAMETERS       0x92
#define OP_PARAMETERS_CONFIRM 0x97
#define OP_GET_FEATURE      0xee
#define OP_SET_FEATURE      0xef
#define OP_FEATURE_CONFIRM  0xe7
#define OP_RAW_STATUS       0x70
#define OP_RESET            0xff

#define STATUS_READY        0x40
#define STATUS_FAIL         0x01
#define STATUS_ERASED       0x49

#define ROW_PAGE_BITS       8
#define ROW_BLOCK_BITS      11
#define ROW_CAU_BITS        4
#define ROW_CELL_BITS       1

#define FEATURE_FIRMWARE    0x9080
/* plus the cau in bits 8 and up: one bit per block, set for a good one */
#define FEATURE_BAD_BLOCKS  0x0084

typedef struct PPNPage {
    unsigned int cau;
    unsigned int block;
    unsigned int page;
    bool slc;
} PPNPage;

static void fmi_seq_run(S5L8950FMIBus *b);
static uint32_t fmi_read_reg(S5L8950FMIBus *b, hwaddr offset);
static void fmi_write_reg(S5L8950FMIBus *b, hwaddr offset, uint32_t v);

/* the package */

static bool ppn_decode_row(uint32_t row, PPNPage *p)
{
    p->page = extract32(row, 0, ROW_PAGE_BITS);
    p->block = extract32(row, ROW_PAGE_BITS, ROW_BLOCK_BITS);
    p->cau = extract32(row, ROW_PAGE_BITS + ROW_BLOCK_BITS, ROW_CAU_BITS);
    p->slc = extract32(row, ROW_PAGE_BITS + ROW_BLOCK_BITS + ROW_CAU_BITS, ROW_CELL_BITS);
    return p->cau < PPN_CAUS && p->block < PPN_BLOCKS && (!p->slc || p->page < PPN_SLC_PAGES);
}

static int64_t ppn_record_offset(S5L8950FMIBus *b, const PPNPage *p)
{
    int64_t block = ((int64_t)b->index * PPN_CAUS + p->cau) * PPN_BLOCKS + p->block;

    return (block * PPN_PAGES + p->page) * PPN_RECORD_BYTES;
}

static void ppn_trace(S5L8950FMIBus *b, const char *what, uint32_t row, const uint8_t *data,
                      const uint8_t *meta)
{
    PPNPage p;

    if (!b->fmi->trace_pages) {
        return;
    }
    ppn_decode_row(row, &p);
    qemu_log("ppn%d: %s cau %u block %u page %u%s", b->index, what, p.cau, p.block, p.page,
             p.slc ? " slc" : "");
    if (data) {
        qemu_log(" data %08x %08x meta", ldl_le_p(data), ldl_le_p(data + 4));
        for (int i = 0; i < 16; i += 4) {
            qemu_log(" %08x", ldl_le_p(meta + i));
        }
    }
    qemu_log("\n");
}

/* moves a page between the order of the bus and the order of a record */
static void ppn_reorder(uint8_t *raw, uint8_t *data, uint8_t *meta, bool to_raw)
{
    const size_t unit_data = 4096, unit_meta = 16;
    const size_t rest = unit_data - UNIT_DATA_FIRST;

    for (size_t left = PPN_PAGE_DATA; left; left -= unit_data) {
        memcpy(to_raw ? raw : data, to_raw ? data : raw, UNIT_DATA_FIRST);
        raw += UNIT_DATA_FIRST;
        data += UNIT_DATA_FIRST;
        memcpy(to_raw ? raw : meta, to_raw ? meta : raw, unit_meta);
        raw += unit_meta;
        meta += unit_meta;
        memcpy(to_raw ? raw : data, to_raw ? data : raw, rest);
        raw += rest;
        data += rest;
    }
}

/* puts a page in the output buffer and returns its status */
static uint8_t ppn_load_page(S5L8950FMIBus *b, const PPNRead *r)
{
    BlockBackend *blk = b->fmi->blk;
    g_autofree uint8_t *rec = g_malloc(PPN_RECORD_BYTES);
    uint32_t column = MIN(r->column, PPN_PAGE_RAW);
    PPNPage p;

    memset(b->out, 0xff, sizeof(b->out));
    b->out_pos = column;
    b->out_len = r->bytes ? MIN(column + r->bytes, PPN_PAGE_RAW) : PPN_PAGE_RAW;
    if (!ppn_decode_row(r->row, &p)) {
        qemu_log_mask(LOG_GUEST_ERROR, "s5l8950-fmi%d: read of row 0x%08x\n", b->index, r->row);
        return STATUS_READY | STATUS_FAIL;
    }
    if (!blk) {
        return STATUS_ERASED;
    }
    if (blk_pread(blk, ppn_record_offset(b, &p), PPN_RECORD_BYTES, rec, 0) < 0) {
        qemu_log_mask(LOG_GUEST_ERROR, "s5l8950-fmi: backing read failed\n");
        return STATUS_READY | STATUS_FAIL;
    }
    if (!rec[PPN_RECORD_FLAG]) {
        ppn_trace(b, "read erased", r->row, NULL, NULL);
        return STATUS_ERASED;
    }
    ppn_trace(b, "read", r->row, rec, rec + PPN_RECORD_META);
    if (rec[PPN_RECORD_FLAG] != (p.slc ? PPN_FLAG_SLC : PPN_FLAG_MLC)) {
        /* cells read with the wrong number of bits give nothing that can be corrected */
        return STATUS_READY | STATUS_FAIL;
    }
    ppn_reorder(b->out, rec, rec + PPN_RECORD_META, true);
    return STATUS_READY;
}

static bool ppn_program(S5L8950FMIBus *b)
{
    BlockBackend *blk = b->fmi->blk;
    g_autofree uint8_t *rec = g_malloc0(PPN_RECORD_BYTES);
    int64_t offset;
    uint8_t flag = 0;
    PPNPage p;

    if (!ppn_decode_row(b->row, &p) || !blk || !blk_is_writable(blk)) {
        qemu_log_mask(LOG_GUEST_ERROR, "s5l8950-fmi%d: program of row 0x%08x dropped\n", b->index,
                      b->row);
        return false;
    }
    offset = ppn_record_offset(b, &p);
    if (blk_pread(blk, offset + PPN_RECORD_FLAG, 1, &flag, 0) < 0) {
        qemu_log_mask(LOG_GUEST_ERROR, "s5l8950-fmi: backing read failed\n");
        return false;
    }
    if (flag) {
        qemu_log_mask(LOG_GUEST_ERROR, "s5l8950-fmi%d: row 0x%08x programmed twice\n", b->index, b->row);
        return false;
    }
    memset(b->in + b->in_len, 0xff, sizeof(b->in) - b->in_len);
    ppn_reorder(b->in, rec, rec + PPN_RECORD_META, false);
    rec[PPN_RECORD_FLAG] = p.slc ? PPN_FLAG_SLC : PPN_FLAG_MLC;
    ppn_trace(b, "program", b->row, rec, rec + PPN_RECORD_META);
    if (blk_pwrite(blk, offset, PPN_RECORD_BYTES, rec, 0) < 0) {
        qemu_log_mask(LOG_GUEST_ERROR, "s5l8950-fmi: backing write failed\n");
        return false;
    }
    return true;
}

static bool ppn_erase(S5L8950FMIBus *b)
{
    BlockBackend *blk = b->fmi->blk;
    PPNPage p;

    if (!ppn_decode_row(b->row, &p) || !blk || !blk_is_writable(blk)) {
        qemu_log_mask(LOG_GUEST_ERROR, "s5l8950-fmi%d: erase of row 0x%08x dropped\n", b->index, b->row);
        return false;
    }
    ppn_trace(b, "erase", b->row, NULL, NULL);
    p.page = 0;
    /* with discard=unmap on the drive the block becomes a hole and takes no space on the host */
    if (blk_pwrite_zeroes(blk, ppn_record_offset(b, &p), (int64_t)PPN_PAGES * PPN_RECORD_BYTES,
                          BDRV_REQ_MAY_UNMAP) < 0) {
        qemu_log_mask(LOG_GUEST_ERROR, "s5l8950-fmi: backing erase failed\n");
        return false;
    }
    return true;
}

static void ppn_reply(S5L8950FMIBus *b, const void *data, size_t len)
{
    memset(b->out, 0, PPN_REPLY_BYTES);
    memcpy(b->out, data, len);
    b->out_pos = 0;
    b->out_len = PPN_REPLY_BYTES;
    b->mutation_status = STATUS_READY;
}

static void ppn_reply_id(S5L8950FMIBus *b)
{
    static const uint8_t id[] = { 'P', 'P', 'N', 1, 5, 5 };

    ppn_reply(b, id, sizeof(id));
}

/* the field names are those the iop firmware prints when it rejects a value */
static void ppn_reply_parameters(S5L8950FMIBus *b)
{
    static const struct {
        uint16_t offset;
        uint16_t value;
    } fields[] = {
        { 0x10, PPN_CAUS },         /* caus_per_channel */
        { 0x14, ROW_CAU_BITS },     /* cau_bits */
        { 0x18, PPN_BLOCKS },       /* blocks_per_cau */
        { 0x1c, ROW_BLOCK_BITS },   /* block_bits */
        { 0x20, PPN_PAGES },        /* pages_per_block */
        { 0x24, PPN_SLC_PAGES },    /* pages_per_block_slc */
        { 0x28, ROW_PAGE_BITS },    /* page_address_bits */
        { 0x2c, ROW_CELL_BITS },    /* address_bits_bits_per_cell */
        { 0x30, 2 },                /* default_bits_per_cell */
        { 0x34, PPN_PAGE_RAW },     /* page_size */
        { 0xe0, PPN_QUEUE },        /* read_queue_size */
        { 0xe4, PPN_QUEUE },        /* program_queue_size */
        { 0xe8, PPN_QUEUE },        /* erase_queue_size */
        { 0xec, PPN_QUEUE },        /* prep_function_buffer_size */
        { 0xf0, 10 },               /* tRST_ms */
        { 0xf4, 10 },               /* tPURST_ms */
        { 0xf8, 10 },               /* tSCE_ms */
        { 0xfc, 10 },               /* tCERDY_us */
    };
    /* tRC, tREA, tREH, tRHOH, tRHZ, tRLOH, tRP, one unnamed, tWC, tWH, and tWP, in nanoseconds */
    static const uint8_t timing[] = { 20, 16, 7, 15, 60, 5, 10, 0, 20, 7, 10 };
    uint8_t page[512] = "PPN Device Info";

    for (int i = 0; i < ARRAY_SIZE(fields); i++) {
        stl_le_p(page + fields[i].offset, fields[i].value);
    }
    memcpy(page + 0xa0, timing, sizeof(timing));
    ppn_reply(b, page, sizeof(page));
}

static PPNFeature *ppn_find_feature(S5L8950FMIBus *b, uint32_t address)
{
    for (unsigned int i = 0; i < b->num_features; i++) {
        if (b->features[i].address == address) {
            return &b->features[i];
        }
    }
    return NULL;
}

static void ppn_get_feature(S5L8950FMIBus *b)
{
    static const char firmware[] = "FOURSCORE_PPN_1";
    PPNFeature *f = ppn_find_feature(b, b->feature);

    if (b->feature == FEATURE_FIRMWARE) {
        ppn_reply(b, firmware, sizeof(firmware));
    } else if ((b->feature & 0xff) == FEATURE_BAD_BLOCKS) {
        uint8_t good[DIV_ROUND_UP(PPN_BLOCKS, 8)];

        memset(good, 0xff, sizeof(good));
        ppn_reply(b, good, sizeof(good));
    } else if (f) {
        ppn_reply(b, f->value, sizeof(f->value));
    } else {
        if (b->fmi->trace_pages) {
            qemu_log("ppn%d: feature 0x%04x read, never set\n", b->index, b->feature);
        }
        ppn_reply(b, "", 0);
    }
}

static void ppn_set_feature(S5L8950FMIBus *b)
{
    PPNFeature *f = ppn_find_feature(b, b->feature);

    if (b->fmi->trace_pages) {
        qemu_log("ppn%d: feature 0x%04x set to 0x%08x, %u bytes\n", b->index, b->feature,
                 ldl_le_p(b->in), b->in_len);
    }
    if (!f && b->num_features < PPN_FEATURES) {
        f = &b->features[b->num_features++];
        f->address = b->feature;
    }
    if (!f) {
        qemu_log_mask(LOG_GUEST_ERROR, "s5l8950-fmi%d: feature 0x%04x is one too many\n", b->index,
                      b->feature);
        b->mutation_status = STATUS_READY | STATUS_FAIL;
        return;
    }
    memset(f->value, 0, sizeof(f->value));
    memcpy(f->value, b->in, MIN(b->in_len, sizeof(f->value)));
    b->mutation_status = STATUS_READY;
}

static void ppn_queue_read(S5L8950FMIBus *b, unsigned int naddr)
{
    PPNRead *r;

    if (b->read_level == PPN_QUEUE) {
        qemu_log_mask(LOG_GUEST_ERROR, "s5l8950-fmi%d: read queue overrun\n", b->index);
        return;
    }
    r = &b->read[(b->read_head + b->read_level++) % PPN_QUEUE];
    if (naddr > 4) {
        *r = (PPNRead){ .bytes = b->addr[0] & 0xffff, .column = b->addr[0] >> 16, .row = b->addr[1] };
    } else {
        *r = (PPNRead){ .row = b->addr[0] };
    }
}

/* the status of the next operation: a queued read is carried out here, once its status is asked for */
static void ppn_next_status(S5L8950FMIBus *b)
{
    if (b->read_level) {
        b->status = ppn_load_page(b, &b->read[b->read_head]);
        b->read_head = (b->read_head + 1) % PPN_QUEUE;
        b->read_level--;
    } else {
        b->status = b->mutation_status;
    }
}

/* one command with its address, in the phases the trigger names */
static void ppn_command(S5L8950FMIBus *b, uint8_t op, uint8_t confirm, uint32_t phases)
{
    unsigned int naddr = (phases & TRIG_ADDR) ? (b->naddr & 7) + 1 : 0;

    if (!(b->ce_mask & 1)) {
        /* only the first chip enable of a bus has a package behind it */
        b->status = 0xff;
        b->out_len = 0;
        return;
    }
    switch (op) {
    case OP_RESET:
        b->read_level = 0;
        b->out_len = b->out_pos = 0;
        b->status = b->mutation_status = STATUS_READY;
        break;
    case OP_READ_ID:
        ppn_reply_id(b);
        break;
    case OP_PARAMETERS:
        ppn_reply_parameters(b);
        break;
    case OP_GET_FEATURE:
        b->feature = b->addr[0] & 0xffff;
        ppn_get_feature(b);
        break;
    case OP_SET_FEATURE:
        b->feature = b->addr[0] & 0xffff;
        b->in_len = 0;
        break;
    case OP_FEATURE_CONFIRM:
        ppn_set_feature(b);
        break;
    case OP_READ_LAST:
    case OP_READ_MORE:
        ppn_queue_read(b, naddr);
        break;
    case OP_PROGRAM_LAST:
    case OP_PROGRAM_MORE:
        b->row = b->addr[0];
        b->in_len = 0;
        break;
    case OP_PROGRAM_CONFIRM:
        b->mutation_status = STATUS_READY | (ppn_program(b) ? 0 : STATUS_FAIL);
        break;
    case OP_ERASE_LAST:
    case OP_ERASE_MORE:
        b->row = b->addr[0];
        b->mutation_status = STATUS_READY | (ppn_erase(b) ? 0 : STATUS_FAIL);
        break;
    case OP_PREPARE:
        /* the rows that will be programmed next, which a real package uses to plan ahead */
        b->in_len = 0;
        break;
    case OP_PREPARE_CONFIRM:
        b->mutation_status = STATUS_READY;
        break;
    case OP_STATUS:
        if ((phases & TRIG_CMD1) && confirm == OP_STATUS_CONFIRM) {
            ppn_next_status(b);
        }
        break;
    case OP_STATUS_CONFIRM:
        ppn_next_status(b);
        break;
    case OP_MUTATION_STATUS:
        b->status = b->mutation_status;
        break;
    case OP_DATA_OUT:
    case OP_RAW_STATUS:
        break;
    default:
        qemu_log_mask(LOG_UNIMP, "s5l8950-fmi%d: nand command 0x%02x\n", b->index, op);
        break;
    }
}

/* the controller */

static void fmi_update_irq(S5L8950FMIBus *b)
{
    if (b->seq_events & b->seq_event_en) {
        b->events |= EVT_SEQUENCER;
    }
    qemu_set_irq(b->irq, (b->events & b->event_en) != 0);
}

/* the size of a transfer: sectors of data, and the metadata that goes with them */
static uint32_t fmi_transfer_data(S5L8950FMIBus *b)
{
    return extract32(b->transfer, 0, 8) * extract32(b->transfer, 8, 11);
}

static uint32_t fmi_transfer_meta(S5L8950FMIBus *b)
{
    return extract32(b->transfer, 19, 6);
}

static void fmi_kick(S5L8950FMIBus *b)
{
    if (b->fmi->cdma) {
        s5l8930_cdma_kick(b->fmi->cdma);
    }
}

/* takes bytes of the package's output, which floats high once it has no more */
static void fmi_take_out(S5L8950FMIBus *b, Fifo8 *fifo, uint32_t len)
{
    uint32_t have = MIN(len, b->out_len - b->out_pos);

    fifo8_push_all(fifo, b->out + b->out_pos, have);
    b->out_pos += have;
    for (; have < len; have++) {
        fifo8_push(fifo, 0xff);
    }
}

static bool fmi_receive(S5L8950FMIBus *b)
{
    uint32_t data = fmi_transfer_data(b), meta = fmi_transfer_meta(b);
    uint32_t first = meta ? MIN(data, UNIT_DATA_FIRST) : data;

    if (fifo8_num_free(&b->data) < data || fifo8_num_free(&b->meta) < meta) {
        return false;
    }
    fmi_take_out(b, &b->data, first);
    fmi_take_out(b, &b->meta, meta);
    fmi_take_out(b, &b->data, data - first);
    return true;
}

static void fmi_give_in(S5L8950FMIBus *b, Fifo8 *fifo, uint32_t len)
{
    uint32_t keep = MIN(len, sizeof(b->in) - b->in_len);

    fifo8_pop_buf(fifo, b->in + b->in_len, keep);
    b->in_len += keep;
    fifo8_drop(fifo, len - keep);
}

static bool fmi_transmit(S5L8950FMIBus *b)
{
    uint32_t data = fmi_transfer_data(b), meta = fmi_transfer_meta(b);
    uint32_t first = meta ? MIN(data, UNIT_DATA_FIRST) : data;

    if (fifo8_num_used(&b->data) < data || fifo8_num_used(&b->meta) < meta) {
        return false;
    }
    fmi_give_in(b, &b->data, first);
    fmi_give_in(b, &b->meta, meta);
    fmi_give_in(b, &b->data, data - first);
    return true;
}

static void fmi_transfer_done(S5L8950FMIBus *b)
{
    b->events |= EVT_XFER_DONE;
    fmi_update_irq(b);
}

static void fmi_data_arrived(S5L8950FMIBus *b)
{
    if (b->pio_tx) {
        if (fmi_transmit(b)) {
            b->pio_tx = 0;
            fmi_transfer_done(b);
        }
    } else {
        fmi_seq_run(b);
    }
}

/* a transfer the driver starts itself; the driver or dma then fills or drains the fifo */
static void fmi_start_transfer(S5L8950FMIBus *b)
{
    b->pio_tx = 0;
    if (b->control & CONTROL_RX) {
        if (!fmi_receive(b)) {
            qemu_log_mask(LOG_GUEST_ERROR, "s5l8950-fmi%d: receive fifo overrun\n", b->index);
        }
        fmi_transfer_done(b);
        fmi_kick(b);
    } else if (b->control & CONTROL_TX) {
        b->pio_tx = fmi_transfer_data(b) + fmi_transfer_meta(b);
        /* dma may have filled the fifo before the start */
        fmi_data_arrived(b);
        fmi_kick(b);
    }
}

static void fmi_reset_fifos(S5L8950FMIBus *b)
{
    fifo8_reset(&b->data);
    fifo8_reset(&b->meta);
    b->pio_tx = 0;
}

static void fmi_seq_flush(S5L8950FMIBus *b)
{
    b->seq_cmd.level = b->seq_cmd.head = 0;
    b->seq_arg.level = b->seq_arg.head = 0;
    b->seq_result.level = b->seq_result.head = 0;
}

static void fmi_trigger(S5L8950FMIBus *b, uint32_t trig)
{
    if (trig == TRIG_POLL) {
        b->status_byte = b->status;
        b->done |= DONE_MATCH;
        b->events |= EVT_POLL_MATCH;
        fmi_update_irq(b);
        return;
    }
    if (trig & TRIG_CMD0) {
        ppn_command(b, b->cmd & 0xff, (b->cmd >> 8) & 0xff, trig);
    } else if (trig & TRIG_CMD1) {
        ppn_command(b, (b->cmd >> 8) & 0xff, 0, trig);
    }
    b->done |= trig & TRIG_PHASES;
}

static bool fifo_push_word(FMIWordFifo *f, uint32_t v)
{
    if (f->level == FMI_SEQ_FIFO) {
        return false;
    }
    f->word[(f->head + f->level++) % FMI_SEQ_FIFO] = v;
    return true;
}

static uint32_t fifo_pop_word(FMIWordFifo *f)
{
    uint32_t v = f->word[f->head];

    if (!f->level) {
        return 0;
    }
    f->head = (f->head + 1) % FMI_SEQ_FIFO;
    f->level--;
    return v;
}

static uint32_t fifo_level_reg(const FMIWordFifo *f)
{
    return f->level | (f->head << SEQ_LEVEL_HEAD);
}

static uint32_t seq_peek(S5L8950FMIBus *b, unsigned int n)
{
    return b->seq_pc < b->seq_end ? b->seq_ram[(b->seq_pc + n) % FMI_SEQ_RAM]
                                  : b->seq_cmd.word[(b->seq_cmd.head + n) % FMI_SEQ_FIFO];
}

static void seq_skip(S5L8950FMIBus *b, unsigned int n)
{
    if (b->seq_pc < b->seq_end) {
        b->seq_pc += n;
        return;
    }
    while (n--) {
        fifo_pop_word(&b->seq_cmd);
    }
}

static void seq_raise(S5L8950FMIBus *b, uint32_t code)
{
    b->seq_code = code;
    b->seq_events |= SEQ_EVENT_CODE;
    fmi_update_irq(b);
}

/* carries out one instruction; false leaves it in place until something it waits for has changed */
static bool seq_step(S5L8950FMIBus *b)
{
    unsigned int have = b->seq_pc < b->seq_end ? b->seq_end - b->seq_pc : b->seq_cmd.level;
    uint32_t insn = seq_peek(b, 0);
    uint32_t arg = extract32(insn, 0, 24);
    unsigned int words = 1;

    switch (insn >> 24) {
    case 0x08:
        ppn_command(b, arg & 0xff, 0, TRIG_CMD0);
        break;
    case 0x09:
        b->ce_mask = arg & 0xff;
        break;
    case 0x0a:
        b->status_byte = b->status;
        if (extract32(arg, 16, 8) && (b->status & extract32(arg, 8, 8)) != extract32(arg, 0, 8)) {
            b->control &= ~CONTROL_SEQ_RUN;
            b->seq_halted = true;
            seq_raise(b, (arg & 0xff0000) | b->status);
        }
        break;
    case 0x0b:
        if (!((b->control & CONTROL_TX) ? fmi_transmit(b) : fmi_receive(b))) {
            return false;
        }
        break;
    case 0x0c:
        seq_raise(b, arg);
        break;
    case 0x0d:
        b->control &= ~CONTROL_SEQ_RUN;
        b->seq_halted = true;
        break;
    case 0x0e:
        break;
    case 0x0f:
        words = 2;
        if (have < words) {
            return false;
        }
        fmi_write_reg(b, arg, seq_peek(b, 1));
        break;
    case 0x10:
        if (!b->seq_arg.level) {
            return false;
        }
        fmi_write_reg(b, arg, fifo_pop_word(&b->seq_arg));
        break;
    case 0x11:
        if (b->seq_pc < b->seq_end) {
            qemu_log_mask(LOG_GUEST_ERROR, "s5l8950-fmi%d: sequencer program calls another\n", b->index);
            break;
        }
        fifo_pop_word(&b->seq_cmd);
        b->seq_pc = extract32(arg, 8, 8);
        b->seq_end = b->seq_pc + extract32(arg, 0, 8);
        return true;
    case 0x12:
        words = 3;
        if (have < words || (fmi_read_reg(b, arg) & seq_peek(b, 1)) != seq_peek(b, 2)) {
            return false;
        }
        break;
    case 0x14:
        if (b->seq_result.level == FMI_SEQ_FIFO) {
            return false;
        }
        fifo_push_word(&b->seq_result, fmi_read_reg(b, arg));
        break;
    default:
        qemu_log_mask(LOG_UNIMP, "s5l8950-fmi%d: sequencer instruction 0x%08x\n", b->index, insn);
        break;
    }
    seq_skip(b, words);
    return true;
}

static void fmi_seq_run(S5L8950FMIBus *b)
{
    /* an instruction can write registers that lead back here */
    if (b->seq_running) {
        return;
    }
    b->seq_running = true;
    while (!b->seq_halted && (b->seq_pc < b->seq_end || b->seq_cmd.level) &&
           seq_step(b)) {
    }
    b->seq_running = false;
    /* the engine that is handing over data right now goes on by itself */
    if (!b->in_dma) {
        fmi_kick(b);
    }
}

static void fmi_seq_push(S5L8950FMIBus *b, FMIWordFifo *f, uint32_t v)
{
    if (!fifo_push_word(f, v)) {
        qemu_log_mask(LOG_GUEST_ERROR, "s5l8950-fmi%d: sequencer fifo overrun\n", b->index);
        return;
    }
    fmi_seq_run(b);
}

static uint32_t fmi_pio_read(S5L8950FMIBus *b, Fifo8 *fifo)
{
    uint8_t v[4] = { 0xff, 0xff, 0xff, 0xff };

    fifo8_pop_buf(fifo, v, MIN(sizeof(v), fifo8_num_used(fifo)));
    return ldl_le_p(v);
}

static void fmi_pio_write(S5L8950FMIBus *b, Fifo8 *fifo, uint32_t value)
{
    uint8_t v[4];

    stl_le_p(v, value);
    if (fifo8_num_free(fifo) >= sizeof(v)) {
        fifo8_push_all(fifo, v, sizeof(v));
    }
    fmi_data_arrived(b);
}

static uint32_t fmi_read_reg(S5L8950FMIBus *b, hwaddr offset)
{
    switch (offset) {
    case FMI_CONFIG:
        return b->config;
    case FMI_CONTROL:
        return b->control;
    case FMI_EVENTS:
        return b->events;
    case FMI_EVENT_EN:
        return b->event_en;
    case FMI_DATA:
        return fmi_pio_read(b, &b->data);
    case FMI_META:
        return fmi_pio_read(b, &b->meta);
    case FMI_FIFO_STATUS:
        return FIFO_READY;
    case FMI_TRANSFER:
        return b->transfer;
    case FMI_SEED:
        return b->seed;
    case FMI_NAND_ON:
        return b->nand_on;
    case FMI_IF_CTRL:
        return b->if_ctrl;
    case FMI_CE_MASK:
        return b->ce_mask;
    case FMI_TRIGGER:
        return b->trigger;
    case FMI_CMD:
        return b->cmd;
    case FMI_ADDR0:
    case FMI_ADDR1:
        return b->addr[(offset - FMI_ADDR0) / 4];
    case FMI_NADDR:
        return b->naddr;
    case FMI_DELAY:
        return b->delay;
    case FMI_DONE_EN:
        return b->done_en;
    case FMI_DONE:
        return b->done;
    case FMI_STATUS_BYTE:
        return b->status_byte;
    case FMI_STATUS_MATCH:
        return b->status_match;
    case FMI_ECC ... FMI_SEQ - 4:
        /* no errors: the package has already corrected the data */
        return 0;
    case SEQ_CMD_LEVEL:
        return fifo_level_reg(&b->seq_cmd);
    case SEQ_CODE:
        return b->seq_code;
    case SEQ_ARG_LEVEL:
        return fifo_level_reg(&b->seq_arg);
    case SEQ_EVENTS:
        return b->seq_events;
    case SEQ_EVENT_EN:
        return b->seq_event_en;
    case SEQ_TIMEOUT:
        return b->seq_timeout;
    case SEQ_RESULT: {
        uint32_t v = fifo_pop_word(&b->seq_result);

        fmi_seq_run(b);
        return v;
    }
    case SEQ_RESULT_LEVEL:
        return fifo_level_reg(&b->seq_result);
    case SEQ_RAM ... SEQ_RAM + (FMI_SEQ_RAM - 1) * 4:
        return b->seq_ram[(offset - SEQ_RAM) / 4];
    case SEQ_CMD_RAM ... SEQ_CMD_RAM + (FMI_SEQ_FIFO - 1) * 4:
        return b->seq_cmd.word[(offset - SEQ_CMD_RAM) / 4];
    case SEQ_ARG_RAM ... SEQ_ARG_RAM + (FMI_SEQ_FIFO - 1) * 4:
        return b->seq_arg.word[(offset - SEQ_ARG_RAM) / 4];
    case SEQ_RESULT_RAM ... SEQ_RESULT_RAM + (FMI_SEQ_FIFO - 1) * 4:
        return b->seq_result.word[(offset - SEQ_RESULT_RAM) / 4];
    default:
        qemu_log_mask(LOG_UNIMP, "s5l8950-fmi%d: read 0x%05" HWADDR_PRIx "\n", b->index, offset);
        return 0;
    }
}

static void fmi_write_reg(S5L8950FMIBus *b, hwaddr offset, uint32_t v)
{
    switch (offset) {
    case FMI_CONFIG:
        b->config = v;
        break;
    case FMI_CONTROL:
        b->control = v;
        if (v & CONTROL_SEQ_FLUSH) {
            fmi_seq_flush(b);
        }
        if (v & CONTROL_START) {
            fmi_start_transfer(b);
        } else if ((v & CONTROL_SEQ_FLUSH) || (v & (CONTROL_RX | CONTROL_TX)) == (CONTROL_RX | CONTROL_TX)) {
            fmi_reset_fifos(b);
        }
        if (v & CONTROL_SEQ_RUN) {
            b->seq_halted = false;
            fmi_seq_run(b);
        }
        break;
    case FMI_EVENTS:
        b->events &= ~v;
        fmi_update_irq(b);
        break;
    case FMI_EVENT_EN:
        b->event_en = v;
        fmi_update_irq(b);
        break;
    case FMI_DATA:
        fmi_pio_write(b, &b->data, v);
        break;
    case FMI_META:
        fmi_pio_write(b, &b->meta, v);
        break;
    case FMI_TRANSFER:
        b->transfer = v;
        break;
    case FMI_SEED:
        b->seed = v;
        break;
    case FMI_NAND_ON:
        b->nand_on = v;
        break;
    case FMI_IF_CTRL:
        b->if_ctrl = v;
        break;
    case FMI_CE_MASK:
        b->ce_mask = v & 0xff;
        break;
    case FMI_TRIGGER:
        b->trigger = v;
        if (v) {
            fmi_trigger(b, v);
        }
        break;
    case FMI_CMD:
        b->cmd = v;
        break;
    case FMI_ADDR0:
    case FMI_ADDR1:
        b->addr[(offset - FMI_ADDR0) / 4] = v;
        break;
    case FMI_NADDR:
        b->naddr = v;
        break;
    case FMI_DELAY:
        b->delay = v;
        break;
    case FMI_DONE_EN:
        b->done_en = v;
        break;
    case FMI_DONE:
        b->done &= ~v;
        break;
    case FMI_STATUS_MATCH:
        b->status_match = v;
        break;
    case FMI_ECC ... FMI_SEQ - 4:
        break;
    case SEQ_CMD:
        fmi_seq_push(b, &b->seq_cmd, v);
        break;
    case SEQ_ARG:
        fmi_seq_push(b, &b->seq_arg, v);
        break;
    case SEQ_EVENTS:
        b->seq_events &= ~v;
        fmi_update_irq(b);
        break;
    case SEQ_EVENT_EN:
        b->seq_event_en = v;
        fmi_update_irq(b);
        break;
    case SEQ_TIMEOUT:
        b->seq_timeout = v;
        break;
    case SEQ_RAM ... SEQ_RAM + (FMI_SEQ_RAM - 1) * 4:
        b->seq_ram[(offset - SEQ_RAM) / 4] = v;
        break;
    default:
        qemu_log_mask(LOG_UNIMP, "s5l8950-fmi%d: write 0x%05" HWADDR_PRIx " = 0x%08x\n", b->index,
                      offset, v);
        break;
    }
}

static uint64_t fmi_read(void *opaque, hwaddr offset, unsigned size)
{
    S5L8950FMIBus *b = opaque;
    uint32_t v = fmi_read_reg(b, offset);

    if (b->fmi->debug) {
        qemu_log("fmi%d: read  0x%05" HWADDR_PRIx " = 0x%08x\n", b->index, offset, v);
    }
    return v;
}

static void fmi_write(void *opaque, hwaddr offset, uint64_t value, unsigned size)
{
    S5L8950FMIBus *b = opaque;

    if (b->fmi->debug) {
        qemu_log("fmi%d: write 0x%05" HWADDR_PRIx " = 0x%08x\n", b->index, offset, (uint32_t)value);
    }
    fmi_write_reg(b, offset, value);
}

static const MemoryRegionOps fmi_ops = {
    .read = fmi_read,
    .write = fmi_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = {
        .min_access_size = 4,
        .max_access_size = 4,
    },
};

static size_t fmi_pull(S5L8950FMIBus *b, Fifo8 *fifo, uint8_t *buf, size_t len)
{
    size_t n = MIN(len, fifo8_num_used(fifo));

    if ((b->control & (CONTROL_RX | CONTROL_TX)) == CONTROL_TX) {
        return 0;
    }
    return n ? fifo8_pop_buf(fifo, buf, n) : 0;
}

static size_t fmi_push(S5L8950FMIBus *b, Fifo8 *fifo, const uint8_t *buf, size_t len)
{
    /* all or nothing, so that the engine never has to split a cipher block */
    if (fifo8_num_free(fifo) < len) {
        return 0;
    }
    fifo8_push_all(fifo, buf, len);
    b->in_dma = true;
    fmi_data_arrived(b);
    b->in_dma = false;
    return len;
}

static size_t fmi_data_pull(void *opaque, uint8_t *buf, size_t len)
{
    S5L8950FMIBus *b = opaque;

    return fmi_pull(b, &b->data, buf, len);
}

static size_t fmi_meta_pull(void *opaque, uint8_t *buf, size_t len)
{
    S5L8950FMIBus *b = opaque;

    return fmi_pull(b, &b->meta, buf, len);
}

static size_t fmi_data_push(void *opaque, const uint8_t *buf, size_t len)
{
    S5L8950FMIBus *b = opaque;

    return fmi_push(b, &b->data, buf, len);
}

static size_t fmi_meta_push(void *opaque, const uint8_t *buf, size_t len)
{
    S5L8950FMIBus *b = opaque;

    return fmi_push(b, &b->meta, buf, len);
}

void s5l8950_fmi_connect_cdma(S5L8950FMIState *s, S5L8930CDMAState *cdma, const hwaddr *bus_base)
{
    s->cdma = cdma;
    for (int i = 0; i < S5L8950_FMI_BUSES; i++) {
        S5L8930CDMAPeripheral data = {
            .fifo_addr = bus_base[i] + FMI_DATA,
            .pull = fmi_data_pull, .push = fmi_data_push, .opaque = &s->bus[i],
        };
        S5L8930CDMAPeripheral meta = {
            .fifo_addr = bus_base[i] + FMI_META,
            .pull = fmi_meta_pull, .push = fmi_meta_push, .opaque = &s->bus[i],
        };

        s5l8930_cdma_register_peripheral(cdma, &data);
        s5l8930_cdma_register_peripheral(cdma, &meta);
    }
}

static void fmi_reset_hold(Object *obj, ResetType type)
{
    S5L8950FMIState *s = S5L8950_FMI(obj);

    for (int i = 0; i < S5L8950_FMI_BUSES; i++) {
        S5L8950FMIBus *b = &s->bus[i];
        size_t first = offsetof(S5L8950FMIBus, config), end = offsetof(S5L8950FMIBus, data);

        memset((uint8_t *)b + first, 0, end - first);
        b->status = b->mutation_status = STATUS_READY;
        fmi_reset_fifos(b);
    }
}

static void fmi_reset_exit(Object *obj, ResetType type)
{
    S5L8950FMIState *s = S5L8950_FMI(obj);

    for (int i = 0; i < S5L8950_FMI_BUSES; i++) {
        fmi_update_irq(&s->bus[i]);
    }
}

static void fmi_realize(DeviceState *dev, Error **errp)
{
    S5L8950FMIState *s = S5L8950_FMI(dev);
    const int64_t size = (int64_t)S5L8950_FMI_BUSES * PPN_BUS_PAGES * PPN_RECORD_BYTES;

    if (s->blk) {
        uint64_t perm = BLK_PERM_CONSISTENT_READ |
                        (blk_supports_write_perm(s->blk) ? BLK_PERM_WRITE : 0);

        if (blk_set_perm(s->blk, perm, BLK_PERM_ALL, errp) < 0) {
            return;
        }
        if (blk_getlength(s->blk) != size) {
            error_setg(errp, "s5l8950-fmi: the flash image must be %" PRId64 " bytes long", size);
            return;
        }
    }
}

static void fmi_init(Object *obj)
{
    S5L8950FMIState *s = S5L8950_FMI(obj);

    for (int i = 0; i < S5L8950_FMI_BUSES; i++) {
        S5L8950FMIBus *b = &s->bus[i];
        g_autofree char *name = g_strdup_printf("s5l8950-fmi%d", i);

        b->fmi = s;
        b->index = i;
        fifo8_create(&b->data, DATA_FIFO_BYTES);
        fifo8_create(&b->meta, META_FIFO_BYTES);
        memory_region_init_io(&b->iomem, obj, &fmi_ops, b, name, S5L8950_FMI_BUS_SIZE);
        sysbus_init_mmio(SYS_BUS_DEVICE(obj), &b->iomem);
        sysbus_init_irq(SYS_BUS_DEVICE(obj), &b->irq);
    }
}

static void fmi_finalize(Object *obj)
{
    S5L8950FMIState *s = S5L8950_FMI(obj);

    for (int i = 0; i < S5L8950_FMI_BUSES; i++) {
        fifo8_destroy(&s->bus[i].data);
        fifo8_destroy(&s->bus[i].meta);
    }
}

static const Property fmi_properties[] = {
    DEFINE_PROP_DRIVE("drive", S5L8950FMIState, blk),
    DEFINE_PROP_BOOL("debug", S5L8950FMIState, debug, false),
    DEFINE_PROP_BOOL("trace-pages", S5L8950FMIState, trace_pages, false),
};

static void fmi_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    ResettableClass *rc = RESETTABLE_CLASS(klass);

    dc->realize = fmi_realize;
    rc->phases.hold = fmi_reset_hold;
    rc->phases.exit = fmi_reset_exit;
    device_class_set_props(dc, fmi_properties);
    dc->user_creatable = false;
}

static const TypeInfo fmi_info = {
    .name = TYPE_S5L8950_FMI,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(S5L8950FMIState),
    .instance_init = fmi_init,
    .instance_finalize = fmi_finalize,
    .class_init = fmi_class_init,
};

static void fmi_register_types(void)
{
    type_register_static(&fmi_info);
}

type_init(fmi_register_types)
