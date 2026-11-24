/*
 * fourscore s5l8930 sdio host controller
 *
 * on the a4 the wi-fi chip hangs off this controller at 0x80000000 (device tree
 * /arm-io/sdio, irq 38). the kernel never touches it: AppleIOPSDIO sends messages
 * to the iop, and the iop firmware's own driver (sdiodrv_*) programs the standard
 * sdhci 2.0 register layout and polls it. what that driver relies on:
 *   - command register at 0x0e = index << 8 | flags, issued by the write of its
 *     upper byte; 0x1a for cmd52, 0x02 for cmd5, 0x3a for cmd53 (data present)
 *   - command inhibit (present state bit 0) clears, then normal status bit 0
 *     (command complete) or an error status bit in 0x32 low nibble
 *   - transfer mode 0x03 (dma enable, block count enable), plus 0x10 for reads
 *     and 0x20 for multi block. "dma" here means the buffer data port at 0x20 is
 *     drained or filled by cdma channel 3, not by an sdhci internal engine
 *   - transfer complete (normal status bit 1) or a data error (0x32 bits 4..6)
 *   - status bits are write one to clear; clock control bit 1 (internal clock
 *     stable) follows bit 0; software reset bits in 0x2f self clear
 *   - the card interrupt (normal status bit 8) is enabled through 0x34 and 0x38
 * commands complete synchronously. the data phase moves through a buffer that
 * the card fills right after a read command and consumes once a write transfer
 * has fully arrived.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "qemu/bswap.h"
#include "qapi/error.h"
#include "migration/vmstate.h"
#include "hw/core/irq.h"
#include "hw/core/qdev-properties.h"
#include "hw/arm/s5l8930/sdhci.h"
#include "hw/arm/s5l8930/sdio-card.h"

#define R_BLKSIZE    0x04
#define R_BLKCNT     0x06
#define R_ARG        0x08
#define R_XFERMODE   0x0c
#define R_CMD        0x0e
#define R_RESP0      0x10
#define R_PRESENT    0x24
#define R_HOSTCTL    0x28
#define R_CLKCTL     0x2c
#define R_SWRESET    0x2f
#define R_NIS        0x30
#define R_EIS        0x32
#define R_NISEN      0x34
#define R_EISEN      0x36
#define R_NISSIG     0x38
#define R_EISSIG     0x3a
#define R_CAPS       0x40
#define R_MAXCURR    0x48
#define R_SLOTINT    0xfc
#define R_VERSION    0xfe

#define XFER_BLKCNT_EN  (1u << 1)
#define XFER_READ       (1u << 4)
#define XFER_MULTI      (1u << 5)

#define CMD_RESP_MASK   0x3
#define CMD_DATA        (1u << 5)

#define PS_CMD_INHIBIT  (1u << 0)
#define PS_DAT_INHIBIT  (1u << 1)
#define PS_DAT_ACTIVE   (1u << 2)
#define PS_WRITE_ACTIVE (1u << 8)
#define PS_READ_ACTIVE  (1u << 9)
#define PS_BUF_WRITE    (1u << 10)
#define PS_BUF_READ     (1u << 11)
/* card inserted, stable and detected, not write protected, dat0..3 and cmd high */
#define PS_IDLE_LINES   0x01ff0000u
#define PS_DAT1_LEVEL   (1u << 21)

#define CLK_INT_EN      (1u << 0)
#define CLK_INT_STABLE  (1u << 1)

#define RST_ALL         (1u << 0)
#define RST_CMD         (1u << 1)
#define RST_DAT         (1u << 2)

#define NIS_CMD_DONE    (1u << 0)
#define NIS_XFER_DONE   (1u << 1)
#define NIS_BUF_WRITE   (1u << 4)
#define NIS_BUF_READ    (1u << 5)
#define NIS_CARD_INT    (1u << 8)
#define NIS_ERROR       (1u << 15)

#define EIS_CMD_TIMEOUT (1u << 0)

/* 3.3 v, high speed, 2048 byte blocks, 48 mhz base and timeout clocks, no internal dma */
#define CAPS_VALUE      0x012230b0u
#define MAXCURR_VALUE   0x00000040u
#define VERSION_VALUE   0x0001u

static uint16_t reg16(S5L8930SDHCIState *s, hwaddr off)
{
    return lduw_le_p(s->regs + off);
}

static void set_reg16(S5L8930SDHCIState *s, hwaddr off, uint16_t v)
{
    stw_le_p(s->regs + off, v);
}

static uint32_t reg32(S5L8930SDHCIState *s, hwaddr off)
{
    return ldl_le_p(s->regs + off);
}

static void set_reg32(S5L8930SDHCIState *s, hwaddr off, uint32_t v)
{
    stl_le_p(s->regs + off, v);
}

/* the card interrupt is a level: it shows in the status while enabled, never latched */
static uint16_t sdhci_nis(S5L8930SDHCIState *s)
{
    uint16_t nis = reg16(s, R_NIS) & ~(NIS_CARD_INT | NIS_ERROR);

    if (s->card_irq && (reg16(s, R_NISEN) & NIS_CARD_INT)) {
        nis |= NIS_CARD_INT;
    }
    if (reg16(s, R_EIS)) {
        nis |= NIS_ERROR;
    }
    return nis;
}

static uint32_t sdhci_present(S5L8930SDHCIState *s)
{
    uint32_t ps = PS_IDLE_LINES;

    if (s->xfer_active) {
        ps |= PS_DAT_INHIBIT | PS_DAT_ACTIVE;
        ps |= s->xfer_read ? (PS_READ_ACTIVE | PS_BUF_READ) : (PS_WRITE_ACTIVE | PS_BUF_WRITE);
    }
    /* dat1 is pulled low by the card while it requests service */
    if (s->card_irq) {
        ps &= ~PS_DAT1_LEVEL;
    }
    return ps;
}

static void sdhci_update_irq(S5L8930SDHCIState *s)
{
    bool level = (sdhci_nis(s) & reg16(s, R_NISSIG) & ~NIS_ERROR) ||
                 (reg16(s, R_EIS) & reg16(s, R_EISSIG));

    qemu_set_irq(s->irq, level);
}

static void sdhci_raise(S5L8930SDHCIState *s, uint16_t nis, uint16_t eis)
{
    set_reg16(s, R_NIS, reg16(s, R_NIS) | nis);
    set_reg16(s, R_EIS, reg16(s, R_EIS) | eis);
    sdhci_update_irq(s);
}

static void sdhci_end_xfer(S5L8930SDHCIState *s)
{
    s->xfer_active = false;
    s->xfer_pos = 0;
    s->xfer_len = 0;
}

static void sdhci_xfer_complete(S5L8930SDHCIState *s)
{
    S5L8930SDIOCardClass *cc = S5L8930_SDIO_CARD_GET_CLASS(s->card);

    if (!s->xfer_read) {
        cc->write_data(s->card, s->buf, s->xfer_len);
    }
    if (s->debug) {
        qemu_log("sdhci: %s of %u bytes complete\n", s->xfer_read ? "read" : "write",
                 s->xfer_len);
    }
    sdhci_end_xfer(s);
    set_reg16(s, R_BLKCNT, 0);
    sdhci_raise(s, NIS_XFER_DONE, 0);
}

static void sdhci_start_xfer(S5L8930SDHCIState *s)
{
    uint16_t mode = reg16(s, R_XFERMODE);
    uint32_t blksize = reg16(s, R_BLKSIZE) & 0xfff;
    uint32_t blocks = (mode & XFER_MULTI) ? reg16(s, R_BLKCNT) : 1;
    uint64_t len = (uint64_t)blksize * blocks;

    if ((mode & XFER_BLKCNT_EN) && !reg16(s, R_BLKCNT)) {
        len = 0;
    }
    if (!len) {
        sdhci_raise(s, NIS_XFER_DONE, 0);
        return;
    }
    if (len > S5L8930_SDHCI_MAX_XFER) {
        qemu_log_mask(LOG_GUEST_ERROR, "s5l8930-sdhci: transfer of %" PRIu64
                      " bytes clamped\n", len);
        len = S5L8930_SDHCI_MAX_XFER;
    }
    s->xfer_active = true;
    s->xfer_read = mode & XFER_READ;
    s->xfer_len = len;
    s->xfer_pos = 0;
    if (s->xfer_read) {
        S5L8930SDIOCardClass *cc = S5L8930_SDIO_CARD_GET_CLASS(s->card);

        cc->read_data(s->card, s->buf, len);
        sdhci_raise(s, NIS_BUF_READ, 0);
    } else {
        sdhci_raise(s, NIS_BUF_WRITE, 0);
    }
    if (s->cdma) {
        s5l8930_cdma_kick(s->cdma);
    }
}

static void sdhci_command(S5L8930SDHCIState *s)
{
    uint16_t cmd = reg16(s, R_CMD);
    uint8_t index = (cmd >> 8) & 0x3f;
    uint32_t arg = reg32(s, R_ARG);
    uint32_t resp = 0;
    bool answered = false;

    if (s->xfer_active) {
        /* a new command abandons an unfinished data phase, as a dat line reset would */
        sdhci_end_xfer(s);
    }
    if (s->card) {
        S5L8930SDIOCardClass *cc = S5L8930_SDIO_CARD_GET_CLASS(s->card);

        answered = cc->command(s->card, index, arg, &resp);
    }
    if (s->debug) {
        qemu_log("sdhci: cmd%u arg 0x%08x flags 0x%02x -> %s 0x%08x\n", index, arg,
                 cmd & 0xff, answered ? "resp" : "timeout", resp);
    }
    if (!answered) {
        /* a command that expects no response cannot time out */
        if ((cmd & CMD_RESP_MASK) == 0) {
            sdhci_raise(s, NIS_CMD_DONE, 0);
        } else {
            sdhci_raise(s, 0, EIS_CMD_TIMEOUT);
        }
        return;
    }
    set_reg32(s, R_RESP0, resp);
    memset(s->regs + R_RESP0 + 4, 0, 12);
    sdhci_raise(s, NIS_CMD_DONE, 0);
    if (cmd & CMD_DATA) {
        sdhci_start_xfer(s);
    }
}

static size_t sdhci_fifo_pull(void *opaque, uint8_t *buf, size_t len)
{
    S5L8930SDHCIState *s = opaque;
    size_t n;

    if (!s->xfer_active || !s->xfer_read) {
        return 0;
    }
    n = MIN(len, s->xfer_len - s->xfer_pos);
    memcpy(buf, s->buf + s->xfer_pos, n);
    s->xfer_pos += n;
    if (s->xfer_pos == s->xfer_len) {
        sdhci_xfer_complete(s);
    }
    return n;
}

static size_t sdhci_fifo_push(void *opaque, const uint8_t *buf, size_t len)
{
    S5L8930SDHCIState *s = opaque;
    size_t n;

    if (!s->xfer_active || s->xfer_read) {
        return 0;
    }
    n = MIN(len, s->xfer_len - s->xfer_pos);
    memcpy(s->buf + s->xfer_pos, buf, n);
    s->xfer_pos += n;
    if (s->xfer_pos == s->xfer_len) {
        sdhci_xfer_complete(s);
    }
    return n;
}

static void sdhci_soft_reset(S5L8930SDHCIState *s, uint8_t what)
{
    if (what & RST_ALL) {
        memset(s->regs, 0, sizeof(s->regs));
        set_reg32(s, R_CAPS, CAPS_VALUE);
        set_reg32(s, R_MAXCURR, MAXCURR_VALUE);
        set_reg16(s, R_VERSION, VERSION_VALUE);
        sdhci_end_xfer(s);
    }
    if (what & RST_CMD) {
        set_reg16(s, R_NIS, reg16(s, R_NIS) & ~NIS_CMD_DONE);
    }
    if (what & RST_DAT) {
        sdhci_end_xfer(s);
        set_reg16(s, R_NIS, reg16(s, R_NIS) &
                  ~(NIS_XFER_DONE | NIS_BUF_READ | NIS_BUF_WRITE));
    }
    sdhci_update_irq(s);
}

static uint32_t sdhci_read_byte(S5L8930SDHCIState *s, hwaddr off)
{
    switch (off) {
    case R_PRESENT ... R_PRESENT + 3:
        return (sdhci_present(s) >> ((off - R_PRESENT) * 8)) & 0xff;
    case R_NIS ... R_NIS + 1:
        return (sdhci_nis(s) >> ((off - R_NIS) * 8)) & 0xff;
    case R_CLKCTL: {
        uint8_t v = s->regs[off] & ~CLK_INT_STABLE;

        return (v & CLK_INT_EN) ? (v | CLK_INT_STABLE) : v;
    }
    case R_SWRESET:
        return 0;
    case R_SLOTINT:
        return (sdhci_nis(s) || reg16(s, R_EIS)) ? 1 : 0;
    default:
        return s->regs[off];
    }
}

static uint64_t sdhci_read(void *opaque, hwaddr off, unsigned size)
{
    S5L8930SDHCIState *s = opaque;
    uint64_t v = 0;

    if (off >= S5L8930_SDHCI_REGS) {
        qemu_log_mask(LOG_UNIMP, "s5l8930-sdhci: read of unmodelled 0x%03" HWADDR_PRIx "\n",
                      off);
        return 0;
    }
    if (off >= S5L8930_SDHCI_DATA_PORT && off < S5L8930_SDHCI_DATA_PORT + 4) {
        uint8_t data[8] = { 0 };
        size_t n = sdhci_fifo_pull(s, data, size);

        if (n < size) {
            qemu_log_mask(LOG_GUEST_ERROR, "s5l8930-sdhci: data port read with no data\n");
        }
        return ldn_le_p(data, size);
    }
    for (unsigned i = 0; i < size; i++) {
        v |= (uint64_t)sdhci_read_byte(s, off + i) << (i * 8);
    }
    return v;
}

static void sdhci_write_byte(S5L8930SDHCIState *s, hwaddr off, uint8_t v)
{
    switch (off) {
    case R_RESP0 ... R_RESP0 + 15:
    case R_PRESENT ... R_PRESENT + 3:
    case R_CAPS ... R_CAPS + 7:
    case R_MAXCURR ... R_MAXCURR + 7:
    case R_SLOTINT ... R_VERSION + 1:
        break;
    case R_NIS ... R_EIS + 1:
        s->regs[off] &= ~v;
        break;
    case R_SWRESET:
        sdhci_soft_reset(s, v);
        break;
    default:
        s->regs[off] = v;
        break;
    }
}

static void sdhci_write(void *opaque, hwaddr off, uint64_t value, unsigned size)
{
    S5L8930SDHCIState *s = opaque;
    bool issue;

    if (off >= S5L8930_SDHCI_REGS) {
        qemu_log_mask(LOG_UNIMP, "s5l8930-sdhci: write of unmodelled 0x%03" HWADDR_PRIx
                      " = 0x%" PRIx64 "\n", off, value);
        return;
    }
    if (off >= S5L8930_SDHCI_DATA_PORT && off < S5L8930_SDHCI_DATA_PORT + 4) {
        uint8_t data[8] = { 0 };

        stn_le_p(data, size, value);
        if (sdhci_fifo_push(s, data, size) < size) {
            qemu_log_mask(LOG_GUEST_ERROR, "s5l8930-sdhci: data port write with no room\n");
        }
        return;
    }
    for (unsigned i = 0; i < size; i++) {
        sdhci_write_byte(s, off + i, value >> (i * 8));
    }
    /* the command is issued by the write that reaches the upper byte of the command register */
    issue = off <= R_CMD + 1 && off + size > R_CMD + 1;
    if (issue) {
        sdhci_command(s);
    } else {
        sdhci_update_irq(s);
    }
}

static const MemoryRegionOps sdhci_ops = {
    .read = sdhci_read,
    .write = sdhci_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = {
        .min_access_size = 1,
        .max_access_size = 4,
    },
    .impl = {
        .min_access_size = 1,
        .max_access_size = 4,
    },
};

static void sdhci_card_irq(void *opaque, int n, int level)
{
    S5L8930SDHCIState *s = opaque;

    s->card_irq = level;
    sdhci_update_irq(s);
}

void s5l8930_sdhci_connect_cdma(S5L8930SDHCIState *s, S5L8930CDMAState *cdma, hwaddr base)
{
    S5L8930CDMAPeripheral p = {
        .fifo_addr = base + S5L8930_SDHCI_DATA_PORT,
        .pull = sdhci_fifo_pull,
        .push = sdhci_fifo_push,
        .opaque = s,
    };

    s->cdma = cdma;
    s5l8930_cdma_register_peripheral(cdma, &p);
}

static void sdhci_reset_hold(Object *obj, ResetType type)
{
    S5L8930SDHCIState *s = S5L8930_SDHCI(obj);

    sdhci_soft_reset(s, RST_ALL);
}

static void sdhci_init(Object *obj)
{
    S5L8930SDHCIState *s = S5L8930_SDHCI(obj);

    memory_region_init_io(&s->iomem, obj, &sdhci_ops, s, TYPE_S5L8930_SDHCI,
                          S5L8930_SDHCI_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->iomem);
    sysbus_init_irq(SYS_BUS_DEVICE(obj), &s->irq);
    qdev_init_gpio_in_named(DEVICE(obj), sdhci_card_irq, S5L8930_SDIO_CARD_IRQ, 1);
}

static void sdhci_realize(DeviceState *dev, Error **errp)
{
    S5L8930SDHCIState *s = S5L8930_SDHCI(dev);

    if (s->card && !object_dynamic_cast(s->card, TYPE_S5L8930_SDIO_CARD)) {
        error_setg(errp, "s5l8930-sdhci: card does not implement %s", TYPE_S5L8930_SDIO_CARD);
        return;
    }
    s->buf = g_malloc0(S5L8930_SDHCI_MAX_XFER);
}

static void sdhci_unrealize(DeviceState *dev)
{
    S5L8930SDHCIState *s = S5L8930_SDHCI(dev);

    g_free(s->buf);
    s->buf = NULL;
}

static const VMStateDescription sdhci_vmstate = {
    .name = TYPE_S5L8930_SDHCI,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT8_ARRAY(regs, S5L8930SDHCIState, S5L8930_SDHCI_REGS),
        VMSTATE_BOOL(card_irq, S5L8930SDHCIState),
        VMSTATE_BOOL(xfer_active, S5L8930SDHCIState),
        VMSTATE_BOOL(xfer_read, S5L8930SDHCIState),
        VMSTATE_UINT32(xfer_len, S5L8930SDHCIState),
        VMSTATE_UINT32(xfer_pos, S5L8930SDHCIState),
        VMSTATE_BUFFER_POINTER_UNSAFE(buf, S5L8930SDHCIState, 0, S5L8930_SDHCI_MAX_XFER),
        VMSTATE_END_OF_LIST()
    },
};

static const Property sdhci_properties[] = {
    DEFINE_PROP_LINK("card", S5L8930SDHCIState, card, TYPE_OBJECT, Object *),
    /* logs every command, response and completed data phase */
    DEFINE_PROP_BOOL("debug", S5L8930SDHCIState, debug, false),
};

static void sdhci_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    ResettableClass *rc = RESETTABLE_CLASS(klass);

    rc->phases.hold = sdhci_reset_hold;
    dc->realize = sdhci_realize;
    dc->unrealize = sdhci_unrealize;
    dc->vmsd = &sdhci_vmstate;
    device_class_set_props(dc, sdhci_properties);
    dc->user_creatable = false;
}

static const TypeInfo sdhci_types[] = {
    {
        .name = TYPE_S5L8930_SDHCI,
        .parent = TYPE_SYS_BUS_DEVICE,
        .instance_size = sizeof(S5L8930SDHCIState),
        .instance_init = sdhci_init,
        .class_init = sdhci_class_init,
    },
    {
        .name = TYPE_S5L8930_SDIO_CARD,
        .parent = TYPE_INTERFACE,
        .class_size = sizeof(S5L8930SDIOCardClass),
    },
};

DEFINE_TYPES(sdhci_types)
