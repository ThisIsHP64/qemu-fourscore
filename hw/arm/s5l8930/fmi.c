/*
 * fourscore s5l8930 h2fmi nand controller and the iphone 4 nand array
 *
 * two flash buses (fmi0 at 0x81200000, fmi1 at 0x81300000) each with a core
 * block (+0x0), a nand command engine (+0x40000) and an ecc block (+0x80000).
 * register semantics follow docs/nand-a4.md sections 1.2 to 1.9. the command
 * engine completes every request instantly; page data and metadata flow through
 * the cdma engine (fifos at +0x14 and +0x18) or by pio for chip id reads. an
 * engine only talks to chips whose pin is set in its own ce mask, otherwise the
 * bus floats and reads 0xff, which is what the boot chain's id scan expects.
 *
 * the controller strips ecc, so the backing image stores data plus the 10
 * visible metadata bytes; erased pages are reported through the ecc status
 * fifo exactly as the drivers expect (per sector bit 1).
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "qapi/error.h"
#include "migration/vmstate.h"
#include "hw/core/irq.h"
#include "hw/core/qdev-properties.h"
#include "hw/core/qdev-properties-system.h"
#include "system/block-backend.h"
#include "hw/arm/s5l8930/fmi.h"

#define FMI_PAGE_CFG      0x00000
#define FMI_XFER_CTRL     0x00004
#define FMI_BUSY          0x00008
#define FMI_EVENTS        0x0000c
#define FMI_EVENT_EN      0x00010
#define FMI_DATA          0x00014
#define FMI_META          0x00018
#define FMI_FIFO_STATUS   0x0001c
#define FMI_SECTOR_CFG    0x00034
#define FMI_CMD_ENABLE    0x40000
#define FMI_TIMING        0x40008
#define FMI_CE_MASK       0x4000c
#define FMI_TRIGGER       0x40010
#define FMI_CMD           0x40014
#define FMI_ADDR0         0x40018
#define FMI_ADDR1         0x4001c
#define FMI_NADDR         0x40020
#define FMI_POLL_DELAY    0x40024
#define FMI_POLL_EN       0x40040
#define FMI_DONE          0x40044
#define FMI_STATUS_BYTE   0x40048
#define FMI_POLL_CMP      0x4004c
#define FMI_ECC_CFG       0x80008
#define FMI_ECC_FIFO      0x8000c
#define FMI_ECC_SUMMARY   0x80010
#define FMI_REG_80014     0x80014

#define TRIG_CMD0         (1u << 0)
#define TRIG_CMD1         (1u << 1)
#define TRIG_ADDR         (1u << 3)
#define TRIG_POLL         0x50
#define DONE_MASK         (TRIG_CMD0 | TRIG_CMD1 | TRIG_ADDR)

#define EVT_XFER_DONE     (1u << 1)
#define EVT_POLL_MATCH    (1u << 8)

#define XFER_MODE_MASK    0x7
#define XFER_ECC_ACTIVE   0x80
#define XFER_READ         3
#define XFER_WRITE        5

#define ECC_SECTOR_EMPTY  0x2

#define FIFO_READY        0x18

/* page config mode bits 2:0; 0 selects the 512 byte sector boot page format */
#define PAGE_CFG_MODE     0x7
#define PAGE_CFG_BOOT     0x0

/* ready, not write protected, pass */
#define NAND_STATUS_OK    0xe0

/* pins 0 .. chips_per_bus - 1 of each bus are populated; chips are numbered bus major */
static int fmi_slot_to_chip(S5L8930FMIState *s, int bus, int pin)
{
    if (pin >= s->chips_per_bus) {
        return -1;
    }
    return bus * NAND_MAX_CHIPS_PER_BUS + pin;
}

/* the chip an engine is talking to, or -1 when no populated pin is selected */
static int fmi_selected_chip(S5L8930FMIBus *b)
{
    if (!b->ce_mask || (b->ce_mask & (b->ce_mask - 1))) {
        return -1;
    }
    return fmi_slot_to_chip(b->fmi, b->index, ctz32(b->ce_mask));
}

static int64_t fmi_record_offset(int chip, uint32_t row)
{
    return ((int64_t)chip * NAND_PAGES_PER_CHIP + row) * NAND_RECORD_BYTES;
}

static void fmi_update_irq(S5L8930FMIBus *b)
{
    qemu_set_irq(b->irq, (b->events & b->event_en) != 0);
}

/* loads a page into the bus buffer; returns false when the page is erased */
static bool fmi_load_page(S5L8930FMIBus *b, int chip, uint32_t row)
{
    S5L8930FMIState *s = b->fmi;
    uint8_t rec[NAND_RECORD_BYTES];

    memset(b->page, 0xff, sizeof(b->page));
    memset(b->meta, 0xff, sizeof(b->meta));
    if (chip < 0 || row >= NAND_PAGES_PER_CHIP || !s->blk) {
        return false;
    }
    /*
     * each synchronous read is a thread pool round trip that stalls the iop, so the
     * whole record comes in one read; an erased page costs the same as a flag read.
     */
    if (blk_pread(s->blk, fmi_record_offset(chip, row), sizeof(rec), rec, 0) < 0) {
        qemu_log_mask(LOG_GUEST_ERROR, "s5l8930-fmi: backing read failed\n");
        return false;
    }
    if (rec[NAND_RECORD_FLAG] != NAND_FLAG_PROGRAMMED) {
        if (s->trace_pages) {
            qemu_log("fmi%d: load chip %d row 0x%05x erased\n", b->index, chip, row);
        }
        return false;
    }
    memcpy(b->page, rec + NAND_RECORD_DATA, NAND_PAGE_BYTES);
    memcpy(b->meta, rec + NAND_RECORD_META, NAND_META_BYTES);
    /* opt in page trace, cheap enough to leave compiled in */
    if (s->trace_pages) {
        qemu_log("fmi%d: load chip %d row 0x%05x meta %02x%02x%02x%02x%02x%02x%02x%02x%02x%02x\n",
                 b->index, chip, row, b->meta[0], b->meta[1], b->meta[2], b->meta[3],
                 b->meta[4], b->meta[5], b->meta[6], b->meta[7], b->meta[8], b->meta[9]);
    }
    return true;
}

static void fmi_commit_page(S5L8930FMIBus *b)
{
    S5L8930FMIState *s = b->fmi;
    uint8_t rec[NAND_RECORD_BYTES] = { 0 };

    if (b->chip < 0 || b->row >= NAND_PAGES_PER_CHIP) {
        qemu_log_mask(LOG_GUEST_ERROR, "s5l8930-fmi: program with no chip selected\n");
        return;
    }
    if (!s->blk || !blk_is_writable(s->blk)) {
        qemu_log_mask(LOG_GUEST_ERROR, "s5l8930-fmi: nand image is read only, program dropped\n");
        return;
    }
    if (s->trace_pages) {
        qemu_log("fmi%d: program chip %d row 0x%05x data %02x%02x%02x%02x\n", b->index, b->chip, b->row,
                 b->page[0], b->page[1], b->page[2], b->page[3]);
    }
    rec[NAND_RECORD_FLAG] = NAND_FLAG_PROGRAMMED;
    memcpy(rec + NAND_RECORD_DATA, b->page, NAND_PAGE_BYTES);
    memcpy(rec + NAND_RECORD_META, b->meta, NAND_META_BYTES);
    if (blk_pwrite(s->blk, fmi_record_offset(b->chip, b->row), sizeof(rec), rec, 0) < 0) {
        qemu_log_mask(LOG_GUEST_ERROR, "s5l8930-fmi: backing write failed\n");
    }
}

static void fmi_erase_block(S5L8930FMIBus *b, int chip, uint32_t row)
{
    S5L8930FMIState *s = b->fmi;
    uint32_t first = row & ~(NAND_PAGES_PER_BLOCK - 1);

    if (chip < 0 || first >= NAND_PAGES_PER_CHIP || !s->blk || !blk_is_writable(s->blk)) {
        qemu_log_mask(LOG_GUEST_ERROR, "s5l8930-fmi: erase dropped\n");
        return;
    }
    /*
     * the block's records are contiguous and a zero flag reads as erased, so one zero
     * write erases them all; the ftl erases every free block after an unclean stop, and
     * a request per page made that take tens of seconds. with discard=unmap on the drive
     * the range becomes a hole, so erased blocks take no host space.
     */
    if (blk_pwrite_zeroes(s->blk, fmi_record_offset(chip, first),
                          (int64_t)NAND_PAGES_PER_BLOCK * NAND_RECORD_BYTES,
                          BDRV_REQ_MAY_UNMAP) < 0) {
        qemu_log_mask(LOG_GUEST_ERROR, "s5l8930-fmi: backing erase failed\n");
    }
}

/* decodes the latched address cycles into a row address */
static uint32_t fmi_latched_row(S5L8930FMIBus *b)
{
    uint8_t cyc[5] = {
        b->addr0, b->addr0 >> 8, b->addr0 >> 16, b->addr0 >> 24, b->addr1,
    };
    unsigned n = (b->naddr & 7) + 1;

    /* five cycle addresses carry two column bytes first; three cycle ones are row only */
    if (n >= 5) {
        return cyc[2] | (cyc[3] << 8) | (cyc[4] << 16);
    }
    return cyc[0] | (cyc[1] << 8) | (cyc[2] << 16);
}

static void fmi_trigger(S5L8930FMIBus *b, uint32_t trig)
{
    uint8_t op0 = b->cmd & 0xff;
    uint8_t op1 = (b->cmd >> 8) & 0xff;
    int chip = fmi_selected_chip(b);

    if (trig == TRIG_POLL) {
        b->status_byte = NAND_STATUS_OK;
        b->events |= EVT_POLL_MATCH;
        fmi_update_irq(b);
        return;
    }
    if (b->fmi->trace_pages && (op0 == 0x60 || op1 == 0xd0)) {
        qemu_log("fmi%d: erase trigger 0x%x cmd 0x%08x naddr %u addr 0x%08x 0x%02x chip %d row 0x%05x\n",
                 b->index, trig, b->cmd, b->naddr, b->addr0, b->addr1 & 0xff, chip, fmi_latched_row(b));
    }
    if (trig & TRIG_CMD0) {
        switch (op0) {
        case 0x90:
            b->mode = FMI_MODE_ID;
            b->chip = chip;
            break;
        case 0x00:
            if ((trig & TRIG_ADDR) && (trig & TRIG_CMD1) && op1 == 0x30) {
                b->mode = FMI_MODE_READ;
                b->chip = chip;
                b->row = fmi_latched_row(b);
                b->page_loaded = false;
                if (b->ce_mask && !(b->ce_mask & (b->ce_mask - 1))) {
                    unsigned pin = ctz32(b->ce_mask);

                    if (pin < NAND_MAX_CHIPS_PER_BUS) {
                        b->pin_row[pin] = b->row;
                        b->pin_row_valid[pin] = true;
                    }
                }
            }
            break;
        case 0x80:
        case 0x81:
            b->mode = FMI_MODE_WRITE;
            b->chip = chip;
            b->row = fmi_latched_row(b);
            b->boot_pos = 0;
            memset(b->page, 0xff, sizeof(b->page));
            memset(b->meta, 0xff, sizeof(b->meta));
            break;
        case 0x60:
            if ((trig & TRIG_CMD1) && op1 == 0xd0) {
                fmi_erase_block(b, chip, fmi_latched_row(b));
            }
            break;
        case 0xff:
        case 0x70:
            break;
        default:
            qemu_log_mask(LOG_UNIMP, "s5l8930-fmi%d: nand opcode 0x%02x\n", b->index, op0);
            break;
        }
    } else if ((trig & TRIG_CMD1) && b->mode == FMI_MODE_WRITE &&
               (op1 == 0x10 || op1 == 0x11)) {
        fmi_commit_page(b);
        b->mode = FMI_MODE_IDLE;
    }
    b->done |= trig & DONE_MASK;
}

static void fmi_check_xfer_done(S5L8930FMIBus *b)
{
    if (b->xfer_active && b->data_pos >= b->data_len && b->meta_pos >= b->meta_len) {
        b->xfer_active = false;
        b->events |= EVT_XFER_DONE;
        fmi_update_irq(b);
    }
}

/*
 * a data out transfer serves the pin selected now, which can differ from the pin
 * that got the last read command when reads were started on several pins first
 */
static void fmi_retarget_read(S5L8930FMIBus *b)
{
    int chip = fmi_selected_chip(b);
    unsigned pin;

    if (chip < 0) {
        return;
    }
    pin = ctz32(b->ce_mask);
    if (pin >= NAND_MAX_CHIPS_PER_BUS || !b->pin_row_valid[pin]) {
        return;
    }
    if (b->chip != chip || b->row != b->pin_row[pin]) {
        b->chip = chip;
        b->row = b->pin_row[pin];
        b->page_loaded = false;
    }
}

static void fmi_start_xfer(S5L8930FMIBus *b, uint32_t mode)
{
    S5L8930FMIState *s = b->fmi;
    bool programmed;

    if (mode == XFER_READ && b->mode == FMI_MODE_READ) {
        fmi_retarget_read(b);
    }
    b->data_pos = 0;
    b->meta_pos = 0;
    b->ecc_pos = 0;
    if (mode == XFER_READ && b->mode == FMI_MODE_ID) {
        /* the id travels by pio: only a chip selected on this engine answers */
        memset(b->page, 0xff, NAND_ID_BYTES);
        if (fmi_selected_chip(b) >= 0) {
            memcpy(b->page, s->chip_id, NAND_ID_BYTES);
        }
        b->data_len = NAND_ID_BYTES;
        b->meta_len = 0;
    } else if (mode == XFER_READ && b->mode == FMI_MODE_READ &&
               (b->page_cfg & PAGE_CFG_MODE) == PAGE_CFG_BOOT) {
        /* each start moves the next 512 byte boot sector into the pio fifo */
        if (!b->page_loaded) {
            b->page_programmed = fmi_load_page(b, b->chip, b->row);
            b->page_loaded = true;
            b->boot_pos = 0;
        }
        for (int i = 0; i < NAND_SECTORS_PER_PAGE; i++) {
            b->ecc_fifo[i] = b->page_programmed ? 0 : ECC_SECTOR_EMPTY;
        }
        b->data_pos = MIN(b->boot_pos, NAND_PAGE_BYTES - NAND_BOOT_SECTOR_BYTES);
        b->data_len = b->data_pos + NAND_BOOT_SECTOR_BYTES;
        b->boot_pos += NAND_BOOT_SECTOR_BYTES;
        b->meta_len = 0;
        b->xfer_active = true;
        b->events |= EVT_XFER_DONE;
        fmi_update_irq(b);
        /* the iop firmware drains boot sectors by dma where iboot used pio */
        if (s->cdma) {
            s5l8930_cdma_kick(s->cdma);
        }
        return;
    } else if (mode == XFER_READ && b->mode == FMI_MODE_READ) {
        programmed = fmi_load_page(b, b->chip, b->row);
        for (int i = 0; i < NAND_SECTORS_PER_PAGE; i++) {
            b->ecc_fifo[i] = programmed ? 0 : ECC_SECTOR_EMPTY;
        }
        b->data_len = NAND_PAGE_BYTES;
        b->meta_len = NAND_META_BYTES;
    } else if (mode == XFER_WRITE && b->mode == FMI_MODE_WRITE &&
               (b->page_cfg & PAGE_CFG_MODE) == PAGE_CFG_BOOT) {
        /* each start accepts the next 512 byte boot sector by pio */
        b->data_pos = MIN(b->boot_pos, NAND_PAGE_BYTES - NAND_BOOT_SECTOR_BYTES);
        b->data_len = b->data_pos + NAND_BOOT_SECTOR_BYTES;
        b->boot_pos += NAND_BOOT_SECTOR_BYTES;
        b->meta_len = 0;
        b->xfer_active = true;
        if (s->cdma) {
            s5l8930_cdma_kick(s->cdma);
        }
        return;
    } else if (mode == XFER_WRITE && b->mode == FMI_MODE_WRITE) {
        b->data_len = NAND_PAGE_BYTES;
        b->meta_len = NAND_META_BYTES;
    } else {
        return;
    }
    b->xfer_active = true;
    /* the id read has no dma: it is complete once the fifo is loaded */
    if (b->mode == FMI_MODE_ID) {
        b->events |= EVT_XFER_DONE;
        fmi_update_irq(b);
    }
    if (s->cdma) {
        s5l8930_cdma_kick(s->cdma);
    }
}

static size_t fmi_fifo_pull(S5L8930FMIBus *b, bool meta, uint8_t *buf, size_t len)
{
    uint8_t *src = meta ? b->meta : b->page;
    uint32_t *pos = meta ? &b->meta_pos : &b->data_pos;
    uint32_t total = meta ? b->meta_len : b->data_len;
    size_t n;

    if (!b->xfer_active || b->mode != FMI_MODE_READ || *pos >= total) {
        return 0;
    }
    n = MIN(len, total - *pos);
    memcpy(buf, src + *pos, n);
    *pos += n;
    fmi_check_xfer_done(b);
    return n;
}

static size_t fmi_fifo_push(S5L8930FMIBus *b, bool meta, const uint8_t *buf, size_t len)
{
    uint8_t *dst = meta ? b->meta : b->page;
    uint32_t *pos = meta ? &b->meta_pos : &b->data_pos;
    uint32_t total = meta ? b->meta_len : b->data_len;
    size_t n;

    if (!b->xfer_active || b->mode != FMI_MODE_WRITE || *pos >= total) {
        return 0;
    }
    n = MIN(len, total - *pos);
    memcpy(dst + *pos, buf, n);
    *pos += n;
    fmi_check_xfer_done(b);
    return n;
}

static size_t fmi_data_pull(void *opaque, uint8_t *buf, size_t len)
{
    return fmi_fifo_pull(opaque, false, buf, len);
}

static size_t fmi_meta_pull(void *opaque, uint8_t *buf, size_t len)
{
    return fmi_fifo_pull(opaque, true, buf, len);
}

static size_t fmi_data_push(void *opaque, const uint8_t *buf, size_t len)
{
    return fmi_fifo_push(opaque, false, buf, len);
}

static size_t fmi_meta_push(void *opaque, const uint8_t *buf, size_t len)
{
    return fmi_fifo_push(opaque, true, buf, len);
}

static uint32_t fmi_pio_read(S5L8930FMIBus *b)
{
    uint32_t v = 0xffffffff;

    if (b->data_pos + 4 <= b->data_len) {
        v = ldl_le_p(b->page + b->data_pos);
        b->data_pos += 4;
    }
    return v;
}

static void fmi_pio_write(S5L8930FMIBus *b, uint32_t v)
{
    if (b->mode == FMI_MODE_WRITE && b->data_pos + 4 <= b->data_len &&
        b->data_pos + 4 <= sizeof(b->page)) {
        stl_le_p(b->page + b->data_pos, v);
        b->data_pos += 4;
        fmi_check_xfer_done(b);
    }
}

static uint64_t fmi_read_reg(S5L8930FMIBus *b, hwaddr offset);

static uint64_t fmi_read(void *opaque, hwaddr offset, unsigned size)
{
    S5L8930FMIBus *b = opaque;
    uint64_t v = fmi_read_reg(b, offset);

    if (b->fmi->debug) {
        qemu_log("fmi%d: read  0x%05" HWADDR_PRIx " = 0x%08" PRIx64 "\n", b->index, offset, v);
    }
    return v;
}

static uint64_t fmi_read_reg(S5L8930FMIBus *b, hwaddr offset)
{

    switch (offset) {
    case FMI_PAGE_CFG:
        return b->page_cfg;
    case FMI_XFER_CTRL:
        return b->xfer_ctrl;
    case FMI_BUSY:
        return 0;
    case FMI_EVENTS:
        return b->events;
    case FMI_EVENT_EN:
        return b->event_en;
    case FMI_DATA:
        return fmi_pio_read(b);
    case FMI_FIFO_STATUS:
        return FIFO_READY;
    case FMI_SECTOR_CFG:
        return b->sector_cfg;
    case FMI_CMD_ENABLE:
        return b->cmd_enable;
    case FMI_TIMING:
        return b->timing;
    case FMI_CE_MASK:
        return b->ce_mask;
    case FMI_TRIGGER:
        return b->trigger;
    case FMI_CMD:
        return b->cmd;
    case FMI_ADDR0:
        return b->addr0;
    case FMI_ADDR1:
        return b->addr1;
    case FMI_NADDR:
        return b->naddr;
    case FMI_POLL_DELAY:
        return b->poll_delay;
    case FMI_POLL_EN:
        return b->poll_en;
    case FMI_DONE:
        return b->done;
    case FMI_STATUS_BYTE:
        return b->status_byte;
    case FMI_POLL_CMP:
        return b->poll_cmp;
    case FMI_ECC_CFG:
        return b->ecc_cfg;
    case FMI_ECC_FIFO:
        if (b->ecc_pos < NAND_SECTORS_PER_PAGE) {
            return b->ecc_fifo[b->ecc_pos++];
        }
        return 0;
    case FMI_ECC_SUMMARY:
        return b->ecc_summary;
    case FMI_REG_80014:
        return b->reg_80014;
    default:
        qemu_log_mask(LOG_UNIMP, "s5l8930-fmi%d: read 0x%05" HWADDR_PRIx "\n",
                      b->index, offset);
        return 0;
    }
}

static void fmi_write(void *opaque, hwaddr offset, uint64_t value, unsigned size)
{
    S5L8930FMIBus *b = opaque;
    uint32_t v = value;

    if (b->fmi->debug) {
        qemu_log("fmi%d: write 0x%05" HWADDR_PRIx " = 0x%08x\n", b->index, offset, v);
    }
    switch (offset) {
    case FMI_PAGE_CFG:
        b->page_cfg = v;
        break;
    case FMI_XFER_CTRL: {
        uint32_t old = b->xfer_ctrl;

        b->xfer_ctrl = v;
        /*
         * the driver writes 0x83 to start a page with the ecc engine armed and 0x03
         * after reading the previous page's ecc status; that second write only drops
         * the ecc bit, so it must not restart the transfer
         */
        bool ecc_release = (old & XFER_ECC_ACTIVE) && v == (old & ~XFER_ECC_ACTIVE);

        if (!ecc_release &&
            ((v & XFER_MODE_MASK) == XFER_READ || (v & XFER_MODE_MASK) == XFER_WRITE)) {
            fmi_start_xfer(b, v & XFER_MODE_MASK);
        }
        break;
    }
    case FMI_EVENTS:
        b->events &= ~v;
        fmi_update_irq(b);
        break;
    case FMI_EVENT_EN:
        b->event_en = v;
        fmi_update_irq(b);
        break;
    case FMI_DATA:
        fmi_pio_write(b, v);
        break;
    case FMI_SECTOR_CFG:
        b->sector_cfg = v;
        break;
    case FMI_CMD_ENABLE:
        b->cmd_enable = v;
        break;
    case FMI_TIMING:
        b->timing = v;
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
        b->addr0 = v;
        break;
    case FMI_ADDR1:
        b->addr1 = v;
        break;
    case FMI_NADDR:
        b->naddr = v;
        break;
    case FMI_POLL_DELAY:
        b->poll_delay = v;
        break;
    case FMI_POLL_EN:
        b->poll_en = v;
        break;
    case FMI_DONE:
        b->done &= ~v;
        break;
    case FMI_POLL_CMP:
        b->poll_cmp = v;
        break;
    case FMI_ECC_CFG:
        b->ecc_cfg = v;
        break;
    case FMI_ECC_FIFO:
        /* writing 1 resets the per sector status fifo */
        b->ecc_pos = 0;
        break;
    case FMI_ECC_SUMMARY:
        b->ecc_summary &= ~v;
        break;
    case FMI_REG_80014:
        b->reg_80014 = v;
        break;
    default:
        qemu_log_mask(LOG_UNIMP, "s5l8930-fmi%d: write 0x%05" HWADDR_PRIx " = 0x%08x\n",
                      b->index, offset, v);
        break;
    }
}

static const MemoryRegionOps fmi_ops = {
    .read = fmi_read,
    .write = fmi_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};

void s5l8930_fmi_connect_cdma(S5L8930FMIState *s, S5L8930CDMAState *cdma)
{
    static const hwaddr bus_base[S5L8930_FMI_BUSES] = { 0x81200000, 0x81300000 };

    s->cdma = cdma;
    for (int i = 0; i < S5L8930_FMI_BUSES; i++) {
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
    S5L8930FMIState *s = S5L8930_FMI(obj);

    for (int i = 0; i < S5L8930_FMI_BUSES; i++) {
        S5L8930FMIBus *b = &s->bus[i];
        size_t keep = offsetof(S5L8930FMIBus, page_cfg);

        memset((uint8_t *)b + keep, 0, sizeof(*b) - keep);
        b->chip = -1;
    }
}

static void fmi_reset_exit(Object *obj, ResetType type)
{
    S5L8930FMIState *s = S5L8930_FMI(obj);

    for (int i = 0; i < S5L8930_FMI_BUSES; i++) {
        fmi_update_irq(&s->bus[i]);
    }
}

static void fmi_realize(DeviceState *dev, Error **errp)
{
    S5L8930FMIState *s = S5L8930_FMI(dev);

    if (!s->chips_per_bus || s->chips_per_bus > NAND_MAX_CHIPS_PER_BUS) {
        error_setg(errp, "s5l8930-fmi: chips-per-bus must be 1 to %d", NAND_MAX_CHIPS_PER_BUS);
        return;
    }
    for (int i = 0; i < NAND_ID_BYTES; i++) {
        s->chip_id[i] = s->chip_id_prop >> (8 * i);
    }

    if (s->blk) {
        uint64_t perm = BLK_PERM_CONSISTENT_READ |
                        (blk_supports_write_perm(s->blk) ? BLK_PERM_WRITE : 0);

        if (blk_set_perm(s->blk, perm, BLK_PERM_ALL, errp) < 0) {
            return;
        }
    }
}

static void fmi_init(Object *obj)
{
    S5L8930FMIState *s = S5L8930_FMI(obj);
    SysBusDevice *sbd = SYS_BUS_DEVICE(obj);
    for (int i = 0; i < S5L8930_FMI_BUSES; i++) {
        S5L8930FMIBus *b = &s->bus[i];
        g_autofree char *name = g_strdup_printf("s5l8930-fmi%d", i);

        b->fmi = s;
        b->index = i;
        b->chip = -1;
        memory_region_init_io(&b->iomem, obj, &fmi_ops, b, name, S5L8930_FMI_BUS_SIZE);
        sysbus_init_mmio(sbd, &b->iomem);
        sysbus_init_irq(sbd, &b->irq);
    }
}

static const Property fmi_properties[] = {
    DEFINE_PROP_DRIVE("drive", S5L8930FMIState, blk),
    DEFINE_PROP_BOOL("debug", S5L8930FMIState, debug, false),
    DEFINE_PROP_BOOL("trace-pages", S5L8930FMIState, trace_pages, false),
    /* samsung EC D7 94 72, bytes 4 and 5 only need to match across chips */
    DEFINE_PROP_UINT64("chip-id", S5L8930FMIState, chip_id_prop, 0x000043547294d7ecULL),
    DEFINE_PROP_UINT8("chips-per-bus", S5L8930FMIState, chips_per_bus, 2),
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
    .name = TYPE_S5L8930_FMI,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(S5L8930FMIState),
    .instance_init = fmi_init,
    .class_init = fmi_class_init,
};

static void fmi_register_types(void)
{
    type_register_static(&fmi_info);
}

type_init(fmi_register_types)
