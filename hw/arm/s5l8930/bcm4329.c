/*
 * fourscore bcm4329 wi-fi chip, sdio side
 *
 * a high level model: the host driver's firmware download is accepted into chip
 * ram but never executed. instead, when the host releases the arm core the model
 * "boots" and answers the host's control requests itself. what the apple driver
 * stack (IOSDIOFamily, AppleBCMWLANBusInterfaceSdio, AppleBCMWLANCore) needs:
 *
 * function 0: cmd5 with two io functions, cmd3/cmd7, a cccr and a cis whose
 *   manufacturer tuple is 0x02d0/0x4329 and whose version strings carry the
 *   n90 murata personality keys "s=B1", "P=N90" and "V=m".
 * function 1: the silicon backplane. f1 addresses below 0x10000 reach the
 *   backplane through a 32 kb window whose base is set by 0x1000a..0x1000c;
 *   0x10000..0x1001f are the function registers (chip clock csr at 0x1000e).
 *   the cores sit at 0x18000000 + n * 0x1000 as an old sonics backplane: the
 *   chipcommon id word (chip 0x4329, rev 3 = b1, core count) and each core's
 *   sbidhigh at +0xffc let the host enumerate them, sbtmstatelow at +0xf98
 *   carries the reset/clock handshake, and the arm core's release from reset
 *   is the boot trigger. ram is at backplane address 0.
 * function 2: sdpcm frames. host frames carry a 4 byte hardware header (length
 *   and its complement) and an 8 byte software header (sequence, channel, data
 *   offset, credit window). channel 0 holds bcdc ioctls (cmd, len, flags with
 *   the request id in bits 31:16, status) that are answered on channel 0 with
 *   the same id. frames for the host are announced by the sdio device core's
 *   intstatus frame indication bit, which raises the function 1 interrupt.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "qemu/bswap.h"
#include "qemu/cutils.h"
#include "qapi/error.h"
#include "hw/core/irq.h"
#include "hw/core/qdev-properties.h"
#include "hw/core/qdev-properties-system.h"
#include "migration/vmstate.h"
#include "hw/arm/s5l8930/bcm4329.h"
#include "hw/arm/s5l8930/sdio-card.h"

/* cccr */
#define CCCR_REV        0x00
#define CCCR_SD_REV     0x01
#define CCCR_IOEN       0x02
#define CCCR_IORDY      0x03
#define CCCR_IEN        0x04
#define CCCR_INTPEND    0x05
#define CCCR_ABORT      0x06
#define CCCR_CAPS       0x08
#define CCCR_CIS        0x09
#define CCCR_POWER      0x12
#define CCCR_SPEED      0x13
#define FBR_CIS         0x09

#define FUNC1           (1u << 1)
#define FUNC2           (1u << 2)
#define IEN_MASTER      (1u << 0)
#define ABORT_RESET     (1u << 3)

/* where each function's cis lives in function 0 space */
#define CIS_COMMON      0x1000
#define CIS_FUNC(n)     (CIS_COMMON + (n) * BCM4329_CIS_SIZE)
#define CIS_END         CIS_FUNC(3)

/* function 1 register block */
#define F1_REG_BASE     0x10000
#define F1_SBADDR_LOW   0x0a
#define F1_SBADDR_MID   0x0b
#define F1_SBADDR_HIGH  0x0c
#define F1_CHIPCLKCSR   0x0e
#define F1_RFRAMEBC_LO  0x1b
#define F1_RFRAMEBC_HI  0x1c
#define F1_WINDOW_MASK  0x7fff

#define CLK_FORCE_ALP   0x01
#define CLK_FORCE_HT    0x02
#define CLK_ALP_REQ     0x08
#define CLK_HT_REQ      0x10
#define CLK_ALP_AVAIL   0x40
#define CLK_HT_AVAIL    0x80

/* backplane */
#define ENUM_BASE       0x18000000u
/*
 * the apple driver addresses cores by fixed backplane slot (0x18000000 + slot * 0x1000):
 * it resets slot 3 and reads the socram core info there, releases slot 2 after the
 * download, and finds the sdio device core's interrupt registers in slot 0x11
 */
#define CORE_CC         0
#define CORE_D11        1
#define CORE_ARM        2
#define CORE_SOCRAM     3
#define CORE_SDIOD      4
#define CHIP_ID         0x4329
#define CHIP_REV_B1     3

#define SB_TMSTATELOW   0xf98
#define SB_TMSTATEHIGH  0xf9c
#define SB_IMSTATE      0xf90
#define SB_IDLOW        0xff8
#define SB_IDHIGH       0xffc
#define SBTML_RESET     0x00001
#define SBTML_REJ       0x00006
#define SBTML_CLK       0x10000
#define SBTMH_BUSY      0x4
#define SBIM_ERRORS     0x60000
#define SBIDL_REV_2_3   0x10000000u
#define SB_VENDOR_BCM   0x4243u

#define SD_INTSTATUS    0x20
#define SD_HOSTINTMASK  0x24
#define SD_TOSBMAILBOX  0x40
#define SD_TOHOSTMBOX   0x44
#define SD_TOSBMBDATA   0x48
#define SD_TOHOSTMBDATA 0x4c
#define I_HMB_FRAME_IND (1u << 6)

#define SOCRAM_COREINFO 0x00
/* nine banks of 32 kb: srnb 9 in bits 7:4, bank size code 1 (16 kb << 1) */
#define SOCRAM_INFO_VAL 0x91

/* sdpcm and bcdc */
#define SDPCM_HWHDR     4
#define SDPCM_SWHDR     8
#define SDPCM_HDR       (SDPCM_HWHDR + SDPCM_SWHDR)
#define SDPCM_CHAN_CTRL 0
#define SDPCM_CHAN_EVT  1
#define SDPCM_CHAN_DATA 2
#define SDPCM_WINDOW    32
#define BCDC_HDR        16
#define BCDC_FLAG_ERROR 0x01
#define BCDC_MAX_LEN    8192

#define WLC_GET_MAGIC   0
#define WLC_GET_VERSION 1
#define WLC_GET_VAR     262
#define WLC_SET_VAR     263
#define WLC_IOCTL_MAGIC 0x14e46c77u
#define WLC_IOCTL_VER   1

/* a firmware version string in the shape the host prints */
#define FW_VERSION      "wl0: Fourscore BCM4329 model version 4.218.248.0\n"

typedef struct BCM4329CoreDesc {
    uint16_t id;
    uint8_t rev;
    uint8_t slot;
} BCM4329CoreDesc;

static const BCM4329CoreDesc bcm4329_cores[BCM4329_NUM_CORES] = {
    [CORE_CC] = { 0x800, 20, 0x00 },
    [CORE_D11] = { 0x812, 16, 0x01 },
    [CORE_ARM] = { 0x82a, 2, 0x02 },
    [CORE_SOCRAM] = { 0x80e, 3, 0x03 },
    [CORE_SDIOD] = { 0x829, 8, 0x11 },
};

/* returns the core whose 4 kb register window holds addr, or -1 */
static int bcm_core_at(uint32_t addr)
{
    if (addr < ENUM_BASE || addr >= ENUM_BASE + 0x100000) {
        return -1;
    }
    for (int i = 0; i < BCM4329_NUM_CORES; i++) {
        if (((addr - ENUM_BASE) >> 12) == bcm4329_cores[i].slot) {
            return i;
        }
    }
    return -1;
}

#define DPRINTF(s, fmt, ...) do {                     \
        if ((s)->debug) {                             \
            qemu_log("bcm4329: " fmt, ## __VA_ARGS__); \
        }                                             \
    } while (0)

static bool bcm_f1_irq_pending(BCM4329State *s)
{
    uint32_t *sd = s->core_regs[CORE_SDIOD];

    return sd[SD_INTSTATUS / 4] & sd[SD_HOSTINTMASK / 4];
}

static void bcm_update_irq(BCM4329State *s)
{
    uint8_t ien = s->cccr[CCCR_IEN];
    bool level = (ien & IEN_MASTER) && (ien & FUNC1) && bcm_f1_irq_pending(s);

    qemu_set_irq(s->card_irq, level);
}

/* frames for the host stay announced for as long as any is queued */
static void bcm_announce_frames(BCM4329State *s)
{
    if (!g_queue_is_empty(&s->rx_frames)) {
        s->core_regs[CORE_SDIOD][SD_INTSTATUS / 4] |= I_HMB_FRAME_IND;
    }
    bcm_update_irq(s);
}

/* cis */

static size_t cis_put(uint8_t *p, size_t pos, uint8_t code, const uint8_t *body, uint8_t len)
{
    p[pos] = code;
    p[pos + 1] = len;
    memcpy(p + pos + 2, body, len);
    return pos + 2 + len;
}

/*
 * IOSDIOFamily reads the four version strings as manufacturer, product, product
 * info 0 and product info 1; the n90 murata personality wants "s=B1" in info 0
 * and both "P=N90" and "V=m" in info 1
 */
static void bcm_build_cis(uint8_t *cis)
{
    static const uint8_t manfid[] = { 0xd0, 0x02, 0x29, 0x43 };
    static const uint8_t funcid[] = { 0x0c, 0x00 };
    static const uint8_t funce0[] = { 0x00, 0x40, 0x00, 0x32 };
    static const char *const strings[] = {
        "Broadcom", "BCM4329 802.11 Wireless", "s=B1", "P=N90 V=m",
    };
    uint8_t vers[128];
    uint8_t funce[3][42];
    size_t pos = 0, v = 0;

    memset(cis, 0xff, 3 * BCM4329_CIS_SIZE);
    vers[v++] = 0x08;
    vers[v++] = 0x00;
    for (size_t i = 0; i < ARRAY_SIZE(strings); i++) {
        size_t n = strlen(strings[i]) + 1;

        memcpy(vers + v, strings[i], n);
        v += n;
    }
    vers[v++] = 0xff;

    pos = cis_put(cis, pos, 0x20, manfid, sizeof(manfid));
    pos = cis_put(cis, pos, 0x21, funcid, sizeof(funcid));
    pos = cis_put(cis, pos, 0x22, funce0, sizeof(funce0));
    pos = cis_put(cis, pos, 0x15, vers, v);
    cis[pos] = 0xff;

    /* function cis: type 1 extended function tuple with max block size and enable timeout */
    for (int f = 1; f <= 2; f++) {
        uint8_t *fc = cis + f * BCM4329_CIS_SIZE;
        uint16_t blk = f == 1 ? 64 : 512;

        memset(funce[f], 0, sizeof(funce[f]));
        funce[f][0] = 0x01;
        funce[f][12] = blk & 0xff;
        funce[f][13] = blk >> 8;
        funce[f][28] = 100;
        pos = cis_put(fc, 0, 0x21, funcid, sizeof(funcid));
        pos = cis_put(fc, pos, 0x20, manfid, sizeof(manfid));
        pos = cis_put(fc, pos, 0x22, funce[f], sizeof(funce[f]));
        fc[pos] = 0xff;
    }
}

/* function 0 */

static uint8_t bcm_f0_read(BCM4329State *s, uint32_t addr)
{
    if (addr < 0x100) {
        switch (addr) {
        case CCCR_IORDY:
            return (s->cccr[CCCR_IOEN] & FUNC1) |
                   (s->booted ? (s->cccr[CCCR_IOEN] & FUNC2) : 0);
        case CCCR_INTPEND:
            return bcm_f1_irq_pending(s) ? FUNC1 : 0;
        default:
            return s->cccr[addr];
        }
    }
    if (addr < 0x400) {
        return s->fbr[(addr >> 8) - 1][addr & 0xff];
    }
    if (addr >= CIS_COMMON && addr < CIS_END) {
        return s->cis[addr - CIS_COMMON];
    }
    qemu_log_mask(LOG_UNIMP, "bcm4329: f0 read of unmodelled 0x%05x\n", addr);
    return 0;
}

static void bcm_reset_state(BCM4329State *s);

static void bcm_f0_write(BCM4329State *s, uint32_t addr, uint8_t v)
{
    if (addr < 0x100) {
        switch (addr) {
        case CCCR_IOEN:
            s->cccr[addr] = v & (FUNC1 | FUNC2);
            break;
        case CCCR_IEN:
            s->cccr[addr] = v & (IEN_MASTER | FUNC1 | FUNC2);
            break;
        case CCCR_ABORT:
            if (v & ABORT_RESET) {
                DPRINTF(s, "io reset through cccr abort\n");
                bcm_reset_state(s);
            }
            break;
        case 0x07:
        case 0x10:
        case 0x11:
        case 0xf0 ... 0xff:
            s->cccr[addr] = v;
            break;
        case CCCR_SPEED:
            /* bit 0 says high speed is supported, bit 1 is the host's enable */
            s->cccr[addr] = (s->cccr[addr] & 1) | (v & 2);
            break;
        default:
            qemu_log_mask(LOG_UNIMP, "bcm4329: write to read only cccr 0x%02x = 0x%02x\n",
                          addr, v);
            break;
        }
        bcm_update_irq(s);
        return;
    }
    if (addr < 0x400) {
        uint32_t off = addr & 0xff;

        /* only the block size of each function is writable */
        if (off == 0x10 || off == 0x11) {
            s->fbr[(addr >> 8) - 1][off] = v;
        }
        return;
    }
    qemu_log_mask(LOG_UNIMP, "bcm4329: f0 write of unmodelled 0x%05x = 0x%02x\n", addr, v);
}

/* backplane */

static void bcm_boot(BCM4329State *s)
{
    uint32_t shared = BCM4329_RAM_SIZE - 0x100;

    /*
     * a real firmware replaces the nvram length token in the last ram word with a
     * pointer to its sdpcm_shared block; an empty block (version 1, no console, no
     * trap) at least keeps a host that reads it consistent
     */
    memset(s->ram + shared, 0, 0x40);
    stl_le_p(s->ram + shared, 0x0001);
    stl_le_p(s->ram + BCM4329_RAM_SIZE - 4, shared);
    s->booted = true;
    DPRINTF(s, "arm core released, firmware considered running\n");
    bcm_update_irq(s);
}

static uint32_t bcm_core_read(BCM4329State *s, int core, uint32_t off)
{
    uint32_t v = s->core_regs[core][off / 4];
    const BCM4329CoreDesc *d = &bcm4329_cores[core];

    switch (off) {
    case SB_IDHIGH:
        return (SB_VENDOR_BCM << 16) | ((d->id << 4) & 0x8ff0) |
               ((d->rev & 0x70) << 8) | (d->rev & 0xf);
    case SB_IDLOW:
        return SBIDL_REV_2_3;
    case SB_TMSTATEHIGH:
        return v & ~SBTMH_BUSY;
    case SB_IMSTATE:
        return v & ~SBIM_ERRORS;
    }
    if (core == CORE_CC && off == 0) {
        return CHIP_ID | (CHIP_REV_B1 << 16) | (BCM4329_NUM_CORES << 24);
    }
    if (core == CORE_SOCRAM && off == SOCRAM_COREINFO) {
        return SOCRAM_INFO_VAL;
    }
    return v;
}

/* mask has the bits of the bytes actually written, so a byte write never clears other bytes */
static void bcm_core_write(BCM4329State *s, int core, uint32_t off, uint32_t v, uint32_t mask)
{
    uint32_t *reg = &s->core_regs[core][off / 4];
    uint32_t old = *reg;

    if (core == CORE_SDIOD && off == SD_INTSTATUS) {
        *reg &= ~(v & mask);
        bcm_announce_frames(s);
        return;
    }
    *reg = (old & ~mask) | (v & mask);
    if (core == CORE_SDIOD) {
        if (off == SD_TOSBMAILBOX || off == SD_TOSBMBDATA) {
            DPRINTF(s, "host mailbox 0x%02x = 0x%08x\n", off, *reg);
        }
        bcm_update_irq(s);
        return;
    }
    if (core == CORE_ARM && off == SB_TMSTATELOW) {
        bool was_held = old & (SBTML_RESET | SBTML_REJ);
        bool running = (*reg & SBTML_CLK) && !(*reg & (SBTML_RESET | SBTML_REJ));

        if (*reg & (SBTML_RESET | SBTML_REJ)) {
            s->booted = false;
        }
        if (was_held && running && s->downloaded) {
            bcm_boot(s);
        }
    }
}

static void bcm_bp_access(BCM4329State *s, uint32_t addr, uint8_t *buf, size_t len, bool write)
{
    if (addr < BCM4329_RAM_SIZE) {
        size_t n = MIN(len, BCM4329_RAM_SIZE - addr);

        if (write) {
            memcpy(s->ram + addr, buf, n);
            s->downloaded = true;
        } else {
            memcpy(buf, s->ram + addr, n);
        }
        if (n < len) {
            bcm_bp_access(s, addr + n, buf + n, len - n, write);
        }
        return;
    }
    if (bcm_core_at(addr) >= 0) {
        while (len) {
            int core = bcm_core_at(addr);
            uint32_t off = addr & 0xffc;
            unsigned shift = (addr & 3) * 8;
            size_t n = MIN(len, 4 - (addr & 3));

            if (core < 0) {
                break;
            }
            if (write) {
                uint32_t v = 0, mask = 0;

                for (size_t i = 0; i < n; i++) {
                    v |= (uint32_t)buf[i] << (shift + i * 8);
                    mask |= 0xffu << (shift + i * 8);
                }
                bcm_core_write(s, core, off, v, mask);
                if (s->debug && n == 4) {
                    DPRINTF(s, "bp write 0x%08x = 0x%08x\n", addr, v);
                }
            } else {
                uint32_t v = bcm_core_read(s, core, off);

                for (size_t i = 0; i < n; i++) {
                    buf[i] = v >> (shift + i * 8);
                }
                if (s->debug && n == 4) {
                    DPRINTF(s, "bp read  0x%08x = 0x%08x\n", addr, v);
                }
            }
            addr += n;
            buf += n;
            len -= n;
        }
        if (!len) {
            return;
        }
    }
    qemu_log_mask(LOG_UNIMP, "bcm4329: backplane %s of unmodelled 0x%08x (%zu bytes)\n",
                  write ? "write" : "read", addr, len);
    if (!write) {
        memset(buf, 0, len);
    }
}

/* function 1 */

static uint32_t bcm_rx_remaining(BCM4329State *s)
{
    GByteArray *f = g_queue_peek_head(&s->rx_frames);

    return f ? f->len - s->rx_pos : 0;
}

static uint8_t bcm_f1_reg_read(BCM4329State *s, uint32_t reg)
{
    switch (reg) {
    case F1_CHIPCLKCSR: {
        uint8_t v = s->f1_regs[reg];

        /* clocks come up as soon as they are requested or forced */
        if (v & (CLK_ALP_REQ | CLK_FORCE_ALP | CLK_HT_REQ | CLK_FORCE_HT)) {
            v |= CLK_ALP_AVAIL;
        }
        if (v & (CLK_HT_REQ | CLK_FORCE_HT)) {
            v |= CLK_HT_AVAIL;
        }
        return v;
    }
    case F1_RFRAMEBC_LO:
        return bcm_rx_remaining(s) & 0xff;
    case F1_RFRAMEBC_HI:
        return bcm_rx_remaining(s) >> 8;
    default:
        return s->f1_regs[reg];
    }
}

static void bcm_f1_reg_write(BCM4329State *s, uint32_t reg, uint8_t v)
{
    switch (reg) {
    case F1_SBADDR_LOW:
        s->sb_window = (s->sb_window & 0xffff0000u) | ((v & 0x80) << 8);
        break;
    case F1_SBADDR_MID:
        s->sb_window = (s->sb_window & 0xff00ffffu) | ((uint32_t)v << 16);
        break;
    case F1_SBADDR_HIGH:
        s->sb_window = (s->sb_window & 0x00ffffffu) | ((uint32_t)v << 24);
        break;
    case F1_CHIPCLKCSR:
        s->f1_regs[reg] = v & ~(CLK_ALP_AVAIL | CLK_HT_AVAIL);
        return;
    default:
        break;
    }
    s->f1_regs[reg] = v;
}

static void bcm_f1_access(BCM4329State *s, uint32_t addr, uint8_t *buf, size_t len,
                          bool write, bool incr)
{
    for (size_t i = 0; i < len; ) {
        uint32_t a = incr ? addr + i : addr;

        if (a >= F1_REG_BASE) {
            uint32_t reg = a - F1_REG_BASE;

            if (reg < sizeof(s->f1_regs)) {
                if (write) {
                    bcm_f1_reg_write(s, reg, buf[i]);
                } else {
                    buf[i] = bcm_f1_reg_read(s, reg);
                }
            } else if (!write) {
                buf[i] = 0;
            }
            i++;
            continue;
        }
        /* a run of backplane bytes inside the window goes through in one access */
        size_t run = incr ? MIN(len - i, (size_t)(F1_REG_BASE - a)) : 1;

        bcm_bp_access(s, s->sb_window + (a & F1_WINDOW_MASK), buf + i, run, write);
        i += run;
    }
}

/* function 2: sdpcm */

static void bcm_queue_frame(BCM4329State *s, uint8_t chan, const uint8_t *payload, size_t len)
{
    GByteArray *f = g_byte_array_sized_new(SDPCM_HDR + len);
    uint8_t hdr[SDPCM_HDR] = { 0 };
    uint16_t total = SDPCM_HDR + len;

    stw_le_p(hdr, total);
    stw_le_p(hdr + 2, ~total);
    hdr[4] = s->tx_seq++;
    hdr[5] = chan;
    hdr[7] = SDPCM_HDR;
    /* the credit window lets the host send this many frames past its last one */
    hdr[9] = s->host_seq + SDPCM_WINDOW;
    g_byte_array_append(f, hdr, sizeof(hdr));
    g_byte_array_append(f, payload, len);
    g_queue_push_tail(&s->rx_frames, f);
    bcm_announce_frames(s);
}

static uint32_t bcm_iovar_get(BCM4329State *s, const char *name, uint8_t *out, uint32_t len)
{
    memset(out, 0, len);
    if (!strcmp(name, "cur_etheraddr")) {
        memcpy(out, s->mac.a, MIN(len, 6));
    } else if (!strcmp(name, "ver")) {
        pstrcpy((char *)out, len, FW_VERSION);
    } else {
        qemu_log_mask(LOG_UNIMP, "bcm4329: iovar get '%s' answered with zeros\n", name);
    }
    return 0;
}

static void bcm_handle_ioctl(BCM4329State *s, const uint8_t *msg, size_t len)
{
    uint32_t cmd, olen, flags;
    g_autofree uint8_t *resp = NULL;
    uint8_t *data;
    int32_t status = 0;

    if (len < BCDC_HDR) {
        qemu_log_mask(LOG_GUEST_ERROR, "bcm4329: short bcdc message (%zu bytes)\n", len);
        return;
    }
    cmd = ldl_le_p(msg);
    olen = ldl_le_p(msg + 4) & 0xffff;
    flags = ldl_le_p(msg + 8);
    olen = MIN(olen, BCDC_MAX_LEN);
    resp = g_malloc0(BCDC_HDR + olen);
    data = resp + BCDC_HDR;
    /* the request data doubles as the input of a get (an iovar name, for example) */
    memcpy(data, msg + BCDC_HDR, MIN(olen, len - BCDC_HDR));

    switch (cmd) {
    case WLC_GET_MAGIC:
        if (olen >= 4) {
            stl_le_p(data, WLC_IOCTL_MAGIC);
        }
        break;
    case WLC_GET_VERSION:
        if (olen >= 4) {
            stl_le_p(data, WLC_IOCTL_VER);
        }
        break;
    case WLC_GET_VAR: {
        g_autofree char *name = g_strndup((const char *)msg + BCDC_HDR, len - BCDC_HDR);

        DPRINTF(s, "ioctl get_var '%s' len %u\n", name, olen);
        status = bcm_iovar_get(s, name, data, olen);
        break;
    }
    case WLC_SET_VAR: {
        g_autofree char *name = g_strndup((const char *)msg + BCDC_HDR, len - BCDC_HDR);

        DPRINTF(s, "ioctl set_var '%s' len %u\n", name, olen);
        break;
    }
    default:
        DPRINTF(s, "ioctl %u (%s) len %u answered with success\n", cmd,
                (flags & 2) ? "set" : "get", olen);
        if (!(flags & 2)) {
            memset(data, 0, olen);
        }
        break;
    }
    stl_le_p(resp, cmd);
    stl_le_p(resp + 4, olen);
    stl_le_p(resp + 8, (flags & ~BCDC_FLAG_ERROR) | (status ? BCDC_FLAG_ERROR : 0));
    stl_le_p(resp + 12, status);
    bcm_queue_frame(s, SDPCM_CHAN_CTRL, resp, BCDC_HDR + olen);
}

static void bcm_f2_write(BCM4329State *s, const uint8_t *buf, size_t len)
{
    uint16_t flen, fchk;
    uint8_t chan, doff;

    if (len < SDPCM_HDR) {
        qemu_log_mask(LOG_GUEST_ERROR, "bcm4329: f2 write of %zu bytes\n", len);
        return;
    }
    flen = lduw_le_p(buf);
    fchk = lduw_le_p(buf + 2);
    if ((uint16_t)(flen ^ fchk) != 0xffff || flen < SDPCM_HDR || flen > len) {
        qemu_log_mask(LOG_GUEST_ERROR, "bcm4329: bad sdpcm header len 0x%04x chk 0x%04x "
                      "in %zu bytes\n", flen, fchk, len);
        return;
    }
    s->host_seq = buf[4];
    chan = buf[5] & 0x0f;
    doff = buf[7];
    if (doff < SDPCM_HDR || doff > flen) {
        qemu_log_mask(LOG_GUEST_ERROR, "bcm4329: bad sdpcm data offset %u\n", doff);
        return;
    }
    switch (chan) {
    case SDPCM_CHAN_CTRL:
        bcm_handle_ioctl(s, buf + doff, flen - doff);
        break;
    case SDPCM_CHAN_DATA:
        /* no association exists yet, so transmitted packets have nowhere to go */
        DPRINTF(s, "dropped data frame of %u bytes\n", flen - doff);
        break;
    default:
        qemu_log_mask(LOG_UNIMP, "bcm4329: f2 frame on channel %u\n", chan);
        break;
    }
}

/*
 * each read continues the frame at the head of the queue; a read that reaches
 * its end pads with zeros and retires it, so the next read starts a new frame.
 * an empty queue reads as zeros, which the host sees as a zero length header.
 */
static void bcm_f2_read(BCM4329State *s, uint8_t *buf, size_t len)
{
    GByteArray *f = g_queue_peek_head(&s->rx_frames);

    memset(buf, 0, len);
    if (!f) {
        return;
    }
    size_t n = MIN(len, f->len - s->rx_pos);

    memcpy(buf, f->data + s->rx_pos, n);
    s->rx_pos += n;
    if (s->rx_pos >= f->len) {
        g_byte_array_unref(g_queue_pop_head(&s->rx_frames));
        s->rx_pos = 0;
    }
}

/* commands */

static bool bcm_cmd52(BCM4329State *s, uint32_t arg, uint32_t *resp)
{
    bool write = arg >> 31;
    uint8_t func = (arg >> 28) & 7;
    bool raw = (arg >> 27) & 1;
    uint32_t addr = (arg >> 9) & 0x1ffff;
    uint8_t data = arg & 0xff;

    switch (func) {
    case 0:
        if (write) {
            bcm_f0_write(s, addr, data);
        }
        if (!write || raw) {
            data = bcm_f0_read(s, addr);
        }
        break;
    case 1:
        bcm_f1_access(s, addr, &data, 1, write, true);
        if (write && raw) {
            bcm_f1_access(s, addr, &data, 1, false, true);
        }
        break;
    default:
        qemu_log_mask(LOG_UNIMP, "bcm4329: cmd52 to function %u addr 0x%05x\n", func, addr);
        data = 0;
        break;
    }
    /* r5: io current state "command", no error flags */
    *resp = 0x1000 | data;
    return true;
}

static bool bcm_command(Object *obj, uint8_t index, uint32_t arg, uint32_t *resp)
{
    BCM4329State *s = BCM4329(obj);

    switch (index) {
    case 0:
        return false;
    case 5:
        /* ready, two io functions, no memory, 2.7 to 3.6 v */
        *resp = 0x80000000u | (2u << 28) | 0x00ff8000u;
        return true;
    case 3:
        s->rca = 1;
        *resp = (uint32_t)s->rca << 16;
        return true;
    case 7:
        *resp = 0;
        return true;
    case 52:
        return bcm_cmd52(s, arg, resp);
    case 53:
        s->xfer_func = (arg >> 28) & 7;
        s->xfer_incr = (arg >> 26) & 1;
        s->xfer_addr = (arg >> 9) & 0x1ffff;
        *resp = 0x2000;
        return true;
    default:
        qemu_log_mask(LOG_UNIMP, "bcm4329: unsupported cmd%u arg 0x%08x\n", index, arg);
        return false;
    }
}

static void bcm_read_data(Object *obj, uint8_t *buf, size_t len)
{
    BCM4329State *s = BCM4329(obj);

    switch (s->xfer_func) {
    case 1:
        bcm_f1_access(s, s->xfer_addr, buf, len, false, s->xfer_incr);
        break;
    case 2:
        bcm_f2_read(s, buf, len);
        break;
    default:
        for (size_t i = 0; i < len; i++) {
            buf[i] = bcm_f0_read(s, s->xfer_addr + (s->xfer_incr ? i : 0));
        }
        break;
    }
}

static void bcm_write_data(Object *obj, const uint8_t *buf, size_t len)
{
    BCM4329State *s = BCM4329(obj);

    switch (s->xfer_func) {
    case 1:
        bcm_f1_access(s, s->xfer_addr, (uint8_t *)buf, len, true, s->xfer_incr);
        break;
    case 2:
        bcm_f2_write(s, buf, len);
        break;
    default:
        for (size_t i = 0; i < len; i++) {
            bcm_f0_write(s, s->xfer_addr + (s->xfer_incr ? i : 0), buf[i]);
        }
        break;
    }
}

/* lifecycle */

static void bcm_free_frame(gpointer data)
{
    g_byte_array_unref(data);
}

static void bcm_reset_state(BCM4329State *s)
{
    memset(s->cccr, 0, sizeof(s->cccr));
    memset(s->fbr, 0, sizeof(s->fbr));
    memset(s->f1_regs, 0, sizeof(s->f1_regs));
    memset(s->core_regs, 0, sizeof(s->core_regs));
    s->cccr[CCCR_REV] = 0x43;
    s->cccr[CCCR_SD_REV] = 0x02;
    s->cccr[CCCR_CAPS] = 0x13;
    s->cccr[CCCR_CIS] = CIS_COMMON & 0xff;
    s->cccr[CCCR_CIS + 1] = CIS_COMMON >> 8;
    s->cccr[CCCR_POWER] = 0x01;
    s->cccr[CCCR_SPEED] = 0x01;
    for (int f = 1; f <= 2; f++) {
        uint32_t cis = CIS_FUNC(f);

        s->fbr[f - 1][FBR_CIS] = cis & 0xff;
        s->fbr[f - 1][FBR_CIS + 1] = cis >> 8;
    }
    /* the arm core sits in reset until the host has loaded and released it */
    s->core_regs[CORE_ARM][SB_TMSTATELOW / 4] = SBTML_RESET | SBTML_REJ;
    s->sb_window = 0;
    s->rca = 0;
    s->downloaded = false;
    s->booted = false;
    s->tx_seq = 0;
    s->host_seq = 0;
    s->rx_pos = 0;
    g_queue_clear_full(&s->rx_frames, bcm_free_frame);
    bcm_update_irq(s);
}

static void bcm_reset_hold(Object *obj, ResetType type)
{
    BCM4329State *s = BCM4329(obj);

    memset(s->ram, 0, BCM4329_RAM_SIZE);
    bcm_reset_state(s);
}

static void bcm_realize(DeviceState *dev, Error **errp)
{
    BCM4329State *s = BCM4329(dev);
    static const uint8_t zero[6];

    /* a locally administered default keeps the guest away from any real vendor's range */
    if (!memcmp(s->mac.a, zero, sizeof(zero))) {
        static const uint8_t def[6] = { 0x02, 0x46, 0x53, 0x43, 0x00, 0x01 };

        memcpy(s->mac.a, def, sizeof(def));
    }
    bcm_build_cis(s->cis);
    s->ram = g_malloc0(BCM4329_RAM_SIZE);
    g_queue_init(&s->rx_frames);
}

static void bcm_unrealize(DeviceState *dev)
{
    BCM4329State *s = BCM4329(dev);

    g_queue_clear_full(&s->rx_frames, bcm_free_frame);
    g_free(s->ram);
    s->ram = NULL;
}

static void bcm_init(Object *obj)
{
    BCM4329State *s = BCM4329(obj);

    qdev_init_gpio_out_named(DEVICE(obj), &s->card_irq, S5L8930_SDIO_CARD_IRQ, 1);
}

/* queued frames are transient protocol replies and are not migrated */
static const VMStateDescription bcm_vmstate = {
    .name = TYPE_BCM4329,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT8_ARRAY(cccr, BCM4329State, 0x100),
        VMSTATE_UINT8_2DARRAY(fbr, BCM4329State, 3, 0x100),
        VMSTATE_UINT16(rca, BCM4329State),
        VMSTATE_UINT32(sb_window, BCM4329State),
        VMSTATE_UINT8_ARRAY(f1_regs, BCM4329State, 0x20),
        VMSTATE_UINT32_2DARRAY(core_regs, BCM4329State, BCM4329_NUM_CORES,
                               BCM4329_CORE_WORDS),
        VMSTATE_BUFFER_POINTER_UNSAFE(ram, BCM4329State, 0, BCM4329_RAM_SIZE),
        VMSTATE_BOOL(downloaded, BCM4329State),
        VMSTATE_BOOL(booted, BCM4329State),
        VMSTATE_UINT8(xfer_func, BCM4329State),
        VMSTATE_UINT32(xfer_addr, BCM4329State),
        VMSTATE_BOOL(xfer_incr, BCM4329State),
        VMSTATE_UINT8(tx_seq, BCM4329State),
        VMSTATE_UINT8(host_seq, BCM4329State),
        VMSTATE_END_OF_LIST()
    },
};

static const Property bcm_properties[] = {
    DEFINE_PROP_MACADDR("mac", BCM4329State, mac),
    /* logs backplane register accesses, ioctls and the boot */
    DEFINE_PROP_BOOL("debug", BCM4329State, debug, false),
};

static void bcm_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    ResettableClass *rc = RESETTABLE_CLASS(klass);
    S5L8930SDIOCardClass *cc = S5L8930_SDIO_CARD_CLASS(klass);

    rc->phases.hold = bcm_reset_hold;
    dc->realize = bcm_realize;
    dc->unrealize = bcm_unrealize;
    dc->vmsd = &bcm_vmstate;
    device_class_set_props(dc, bcm_properties);
    dc->user_creatable = false;
    cc->command = bcm_command;
    cc->read_data = bcm_read_data;
    cc->write_data = bcm_write_data;
}

static const TypeInfo bcm_info = {
    .name = TYPE_BCM4329,
    .parent = TYPE_DEVICE,
    .instance_size = sizeof(BCM4329State),
    .instance_init = bcm_init,
    .class_init = bcm_class_init,
    .interfaces = (const InterfaceInfo[]) {
        { TYPE_S5L8930_SDIO_CARD },
        { }
    },
};

static void bcm_register_types(void)
{
    type_register_static(&bcm_info);
}

type_init(bcm_register_types)
