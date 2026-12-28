/*
 * fourscore s5l8930 cdma dma engine with inline aes filters
 *
 * register layout follows docs/nand-a4.md section 1.5 (derived from openiboot
 * plat-a4/cdma.c). channel n sits at 0x87000000 + (n << 12):
 *   +0x00 control/status   +0x04 settings   +0x08 peripheral fifo address
 *   +0x0c remaining bytes  +0x14 physical address of the first chain entry
 * the words at 0x87000000 +0x00/+0x08/+0x10 are the global channel activate,
 * deactivate and active mask registers, so channel 0 is not usable.
 *
 * a chain entry is 32 bytes: next pointer, flags, memory address, length and a
 * 16 byte iv. flags 0 ends the chain, 2 loads the iv, bits 1:0 == 3 move data,
 * bit 17 marks the first segment of a new cbc chain and bit 8 the last segment.
 *
 * aes filter context n sits at 0x87800000 + (n << 12): +0x00 config (bits 15:8
 * filtered channel, bit 16 encrypt, bits 19:18 key size, bit 20 software key),
 * +0x10 iv, +0x20 key words. only software keys are supported; that is all the
 * nand path needs, and boot images are stored decrypted by the image builder.
 *
 * transfers run to completion as soon as both the channel and its peripheral
 * are ready; peripherals call s5l8930_cdma_kick() when they become ready.
 *
 * applecdma keeps each channel's chain as a ring: a command ends with an entry
 * flagged 0x300 followed by a terminator, and the next command is appended by
 * overwriting that terminator, possibly while the channel still runs. so a
 * channel started that way raises its done interrupt at every command end and
 * only stops when it really reaches a terminator. its chain register follows
 * the entry being executed and +0x10 reads the current memory address: after
 * stopping a channel the driver checks that this address lies inside that
 * entry (or at the end of the one before) and panics otherwise.
 *
 * the a6 reports a channel that has stopped with bit 17 of its status. applecdma
 * looks for it when an interrupt arrives after another core stopped the channel,
 * and panics without it. the a4's driver never does, so "halted-status" is off there.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/error-report.h"
#include "qemu/module.h"
#include "qapi/error.h"
#include "migration/vmstate.h"
#include "hw/core/irq.h"
#include "system/address-spaces.h"
#include "system/dma.h"
#include "hw/arm/s5l8930/cdma.h"
#include "hw/core/qdev-properties.h"

#define CH_CTRL         0x00
#define CH_SETTINGS     0x04
#define CH_FIFO         0x08
#define CH_REMAINING    0x0c
#define CH_MEM_ADDR     0x10
#define CH_CHAIN        0x14

#define GLOBAL_ACTIVATE   0x00
#define GLOBAL_DEACTIVATE 0x08
#define GLOBAL_ACTIVE     0x10

#define CTRL_ABORT        0x2
#define CTRL_FLUSH        0x4
#define CTRL_START_MASK   0x1c0000u
/* the spi driver starts a stream with go plus bits 4:3 and none of the bits 20:18 */
#define CTRL_START_PLAIN  0x19u
#define CTRL_DONE_ACK     (1u << 19)
#define CTRL_GO           0x1
#define CTRL_M2M_CFG      0x80
#define CTRL_AES_SHIFT    8
#define CTRL_AES_MASK     0xff
#define STATUS_RUNNING    (1u << 16)
#define STATUS_HALTED     (1u << 17)
#define STATUS_DONE       (1u << 19)
#define STATUS_FLUSHED    (1u << 21)

#define SETTINGS_TO_PERIPH (1u << 1)

#define ENTRY_SIZE        32
#define FLAG_IV_LOAD      0x2
#define FLAG_DATA         0x3
#define FLAG_CBC_FIRST    (1u << 17)
#define FLAG_LAST         (1u << 8)

#define AES_CFG           0x00
#define AES_IV            0x10
#define AES_KEY           0x20
#define AES_CHAN_SHIFT    8
#define AES_ENCRYPT       (1u << 16)
#define AES_KEYSIZE_SHIFT 18
#define AES_SOFT_KEY      (1u << 20)
#define AES_HW_KEYS       (3u << 21)

/* bounce buffer size; a multiple of the aes block so cbc never splits a block */
#define XFER_CHUNK        4096
#define M2M_MAX_SEGS      256
#define M2M_MAX_BYTES     (64u << 20)

void s5l8930_cdma_register_peripheral(S5L8930CDMAState *s,
                                      const S5L8930CDMAPeripheral *p)
{
    g_assert(s->num_periphs < S5L8930_CDMA_MAX_PERIPHS);
    s->periph[s->num_periphs++] = *p;
}

static S5L8930CDMAPeripheral *cdma_find_periph(S5L8930CDMAState *s, uint32_t addr)
{
    for (int i = 0; i < s->num_periphs; i++) {
        if (s->periph[i].fifo_addr == addr) {
            return &s->periph[i];
        }
    }
    return NULL;
}

static void cdma_update_irq(S5L8930CDMAState *s, int n)
{
    S5L8930CDMAChannel *c = &s->chan[n];

    qemu_set_irq(s->irq[n], c->done_pending && (c->start_cmd & CTRL_DONE_ACK));
}

/* returns the aes context filtering channel n, or NULL when the data passes in the clear */
static S5L8930CDMAAesCtx *cdma_aes_for(S5L8930CDMAState *s, int n)
{
    unsigned idx = (s->chan[n].start_cmd >> CTRL_AES_SHIFT) & CTRL_AES_MASK;
    S5L8930CDMAAesCtx *a;

    /* context 0 is never used as a filter, so 0 in the start command means none */
    if (!idx || idx >= S5L8930_CDMA_AES_CTXS) {
        return NULL;
    }
    a = &s->aes[idx];
    if (((a->config >> AES_CHAN_SHIFT) & 0xff) != (unsigned)n) {
        return NULL;
    }
    return a;
}

/*
 * the fused uid and gid keys are secret on silicon and unknown here, so a
 * context that does not use a software key gets a synthetic key that depends
 * only on the key selector bits. it is stable across runs, which is all the
 * guest needs for its own derived keys to stay consistent.
 */
static void cdma_aes_key(const S5L8930CDMAAesCtx *a, uint8_t key[32])
{
    if (a->config & AES_SOFT_KEY) {
        for (int i = 0; i < 8; i++) {
            stl_le_p(key + 4 * i, a->key[i]);
        }
        return;
    }
    for (int i = 0; i < 32; i++) {
        key[i] = 0xa5 ^ (i * 7) ^ (((a->config >> 21) & 3) * 0x3d);
    }
}

static bool cdma_aes_apply(S5L8930CDMAState *s, int n, S5L8930CDMAAesCtx *a,
                           uint8_t *buf, size_t len)
{
    static const QCryptoCipherAlgo algos[] = {
        QCRYPTO_CIPHER_ALGO_AES_128, QCRYPTO_CIPHER_ALGO_AES_192,
        QCRYPTO_CIPHER_ALGO_AES_256,
    };
    S5L8930CDMAChannel *c = &s->chan[n];
    unsigned ks = (a->config >> AES_KEYSIZE_SHIFT) & 3;
    bool encrypt = a->config & AES_ENCRYPT;
    g_autoptr(QCryptoCipher) cipher = NULL;
    uint8_t key[32];
    uint8_t next_iv[16];
    Error *err = NULL;

    if (ks > 2 || len % 16) {
        qemu_log_mask(LOG_UNIMP, "s5l8930-cdma: unsupported aes config 0x%08x len %zu\n",
                      a->config, len);
        return false;
    }
    cdma_aes_key(a, key);
    cipher = qcrypto_cipher_new(algos[ks], QCRYPTO_CIPHER_MODE_CBC, key,
                                16 + 8 * ks, &err);
    if (!cipher || qcrypto_cipher_setiv(cipher, c->iv, 16, &err) < 0) {
        error_report_err(err);
        return false;
    }
    /* the cbc state carries across segments: it is the last ciphertext block */
    if (!encrypt) {
        memcpy(next_iv, buf + len - 16, 16);
    }
    if ((encrypt ? qcrypto_cipher_encrypt(cipher, buf, buf, len, &err)
                 : qcrypto_cipher_decrypt(cipher, buf, buf, len, &err)) < 0) {
        error_report_err(err);
        return false;
    }
    if (encrypt) {
        memcpy(next_iv, buf + len - 16, 16);
    }
    memcpy(c->iv, next_iv, 16);
    return true;
}

static void cdma_finish(S5L8930CDMAState *s, int n)
{
    S5L8930CDMAChannel *c = &s->chan[n];

    c->running = false;
    c->halted = true;
    c->remaining = 0;
    c->done_pending = true;
    if (c->report_end) {
        /* the engine leaves the chain register on the entry it stopped at */
        c->chain = c->cur_entry;
    }
    cdma_update_irq(s, n);
}

/* true when the entry the channel would execute next is not a terminator */
static bool cdma_more_queued(S5L8930CDMAState *s, int n)
{
    uint32_t flags;

    if (!s->chan[n].cur_entry ||
        dma_memory_read(&address_space_memory, s->chan[n].cur_entry + 4, &flags,
                        sizeof(flags), MEMTXATTRS_UNSPECIFIED) != MEMTX_OK) {
        return false;
    }
    return le32_to_cpu(flags) != 0;
}

/* moves data for one channel until it completes or its peripheral stalls */
static void cdma_run_channel(S5L8930CDMAState *s, int n)
{
    S5L8930CDMAChannel *c = &s->chan[n];
    S5L8930CDMAPeripheral *p = cdma_find_periph(s, c->fifo_addr);
    S5L8930CDMAAesCtx *aes = cdma_aes_for(s, n);
    bool to_periph = c->settings & SETTINGS_TO_PERIPH;
    uint8_t buf[XFER_CHUNK];

    if (!p) {
        qemu_log_mask(LOG_UNIMP, "s5l8930-cdma: channel %d has no peripheral at 0x%08x\n",
                      n, c->fifo_addr);
        cdma_finish(s, n);
        return;
    }
    while (c->running) {
        if (!c->seg_left) {
            uint8_t entry[ENTRY_SIZE];
            uint32_t flags;

            if (c->seg_last && c->report_end && cdma_more_queued(s, n)) {
                /*
                 * a command ended but the driver already appended the next one
                 * over the old terminator: report the finished command (the
                 * handler retires entries up to the chain register) and go on
                 */
                c->chain = c->cur_entry;
                c->seg_last = false;
                c->done_pending = true;
                cdma_update_irq(s, n);
                continue;
            }
            if (c->seg_last || !c->cur_entry) {
                cdma_finish(s, n);
                return;
            }
            if (dma_memory_read(&address_space_memory, c->cur_entry, entry,
                                ENTRY_SIZE, MEMTXATTRS_UNSPECIFIED) != MEMTX_OK) {
                qemu_log_mask(LOG_GUEST_ERROR, "s5l8930-cdma: bad chain entry 0x%08x\n",
                              c->cur_entry);
                cdma_finish(s, n);
                return;
            }
            flags = ldl_le_p(entry + 4);
            if (s->debug) {
                qemu_log("cdma ch%d: entry 0x%08x next 0x%08x flags 0x%08x addr 0x%08x len %u fifo 0x%08x %s\n",
                         n, c->cur_entry, ldl_le_p(entry), flags, ldl_le_p(entry + 8),
                         ldl_le_p(entry + 12), c->fifo_addr, to_periph ? "mem->dev" : "dev->mem");
            }
            if (!flags) {
                cdma_finish(s, n);
                return;
            }
            if (flags == FLAG_IV_LOAD) {
                memcpy(c->iv, entry + 16, 16);
            } else if ((flags & 3) == FLAG_DATA) {
                c->seg_addr = ldl_le_p(entry + 8);
                c->seg_left = ldl_le_p(entry + 12);
                c->seg_last = flags & FLAG_LAST;
                if (c->report_end) {
                    c->chain = c->cur_entry;
                }
            }
            c->cur_entry = ldl_le_p(entry);
            continue;
        }

        size_t want = MIN(c->seg_left, sizeof(buf));
        size_t got;

        if (to_periph) {
            uint8_t iv_before[16];

            dma_memory_read(&address_space_memory, c->seg_addr, buf, want,
                            MEMTXATTRS_UNSPECIFIED);
            memcpy(iv_before, c->iv, sizeof(iv_before));
            if (aes && !cdma_aes_apply(s, n, aes, buf, want)) {
                cdma_finish(s, n);
                return;
            }
            got = p->push(p->opaque, buf, want);
            /*
             * the chunk is encrypted before the peripheral says how much it takes,
             * so the cbc state must be rewound to the last block it accepted: a
             * busy peripheral retries the same plaintext later, and a page boundary
             * cuts the chunk short. without this the retried chunk starts from a
             * later iv and its first block lands corrupted on flash.
             */
            if (aes && got != want) {
                if (got % 16) {
                    qemu_log_mask(LOG_GUEST_ERROR,
                                  "s5l8930-cdma: ch%d encrypted push split mid block (%zu of %zu)\n",
                                  n, got, want);
                }
                if (got >= 16) {
                    memcpy(c->iv, buf + (got & ~(size_t)15) - 16, 16);
                } else {
                    memcpy(c->iv, iv_before, 16);
                }
            }
        } else {
            got = p->pull(p->opaque, buf, want);
            if (got && aes && !cdma_aes_apply(s, n, aes, buf, got)) {
                cdma_finish(s, n);
                return;
            }
            if (got) {
                dma_memory_write(&address_space_memory, c->seg_addr, buf, got,
                                 MEMTXATTRS_UNSPECIFIED);
            }
        }
        if (!got) {
            /* the peripheral is not ready; it will kick us when it is */
            return;
        }
        c->seg_addr += got;
        c->seg_left -= got;
        c->remaining = c->remaining > got ? c->remaining - got : 0;
    }
}

void s5l8930_cdma_kick(S5L8930CDMAState *s)
{
    for (int n = 1; n < s->num_channels; n++) {
        if (s->chan[n].running) {
            cdma_run_channel(s, n);
        }
    }
}

typedef struct CDMAM2MSeg {
    uint32_t addr;
    uint32_t len;
} CDMAM2MSeg;

/*
 * collects the data segments of one memory to memory chain. the chain ends at
 * an entry with the last flag or an entry whose flags word is zero; *end
 * receives the address of the entry the engine stops on, which the driver
 * reads back from the chain register to learn what completed.
 */
static bool cdma_m2m_segments(S5L8930CDMAState *s, int n, CDMAM2MSeg *segs, int *nsegs,
                              uint64_t *total, uint32_t *end, uint8_t iv[16], bool *iv_loaded)
{
    uint32_t cur = s->chan[n].chain;

    *nsegs = 0;
    *total = 0;
    for (int guard = 0; guard < M2M_MAX_SEGS; guard++) {
        uint8_t entry[ENTRY_SIZE];
        uint32_t flags;

        if (dma_memory_read(&address_space_memory, cur, entry, ENTRY_SIZE,
                            MEMTXATTRS_UNSPECIFIED) != MEMTX_OK) {
            qemu_log_mask(LOG_GUEST_ERROR, "s5l8930-cdma: bad m2m chain entry 0x%08x\n", cur);
            return false;
        }
        flags = ldl_le_p(entry + 4);
        if (s->debug) {
            qemu_log("cdma m2m ch%d: entry 0x%08x next 0x%08x flags 0x%08x addr 0x%08x len %u\n",
                     n, cur, ldl_le_p(entry), flags, ldl_le_p(entry + 8), ldl_le_p(entry + 12));
        }
        if (!flags) {
            *end = cur;
            return true;
        }
        if (flags == FLAG_IV_LOAD) {
            memcpy(iv, entry + 16, 16);
            *iv_loaded = true;
        } else if ((flags & 3) == FLAG_DATA) {
            segs[*nsegs].addr = ldl_le_p(entry + 8);
            segs[*nsegs].len = ldl_le_p(entry + 12);
            *total += segs[*nsegs].len;
            (*nsegs)++;
        }
        cur = ldl_le_p(entry);
        if ((flags & 3) == FLAG_DATA && (flags & FLAG_LAST)) {
            *end = cur;
            return true;
        }
    }
    qemu_log_mask(LOG_GUEST_ERROR, "s5l8930-cdma: m2m chain on ch%d never ends\n", n);
    return false;
}

static void cdma_m2m_finish(S5L8930CDMAState *s, int n, uint32_t end)
{
    S5L8930CDMAChannel *c = &s->chan[n];

    c->m2m_armed = false;
    c->chain = end;
    cdma_finish(s, n);
}

/* moves the source chain of channel tx through the aes filter into the chain of rx */
static void cdma_m2m_run(S5L8930CDMAState *s, int tx, int rx)
{
    CDMAM2MSeg in[M2M_MAX_SEGS], out[M2M_MAX_SEGS];
    int nin, nout;
    uint64_t tin, tout;
    uint32_t end_tx = 0, end_rx = 0;
    uint8_t iv[16] = { 0 };
    bool iv_loaded = false, unused = false;
    uint8_t scratch[16];
    S5L8930CDMAAesCtx *aes = cdma_aes_for(s, tx);
    g_autofree uint8_t *buf = NULL;
    size_t pos = 0;
    bool ok;

    ok = cdma_m2m_segments(s, tx, in, &nin, &tin, &end_tx, iv, &iv_loaded) &&
         cdma_m2m_segments(s, rx, out, &nout, &tout, &end_rx, scratch, &unused);
    if (ok && (tin != tout || tin > M2M_MAX_BYTES)) {
        qemu_log_mask(LOG_GUEST_ERROR, "s5l8930-cdma: m2m length mismatch in %" PRIu64
                      " out %" PRIu64 "\n", tin, tout);
        ok = false;
    }
    if (ok && tin) {
        buf = g_malloc(tin);
        for (int i = 0; i < nin; i++) {
            dma_memory_read(&address_space_memory, in[i].addr, buf + pos, in[i].len,
                            MEMTXATTRS_UNSPECIFIED);
            pos += in[i].len;
        }
        if (aes) {
            if (iv_loaded) {
                memcpy(s->chan[tx].iv, iv, 16);
            } else {
                for (int i = 0; i < 4; i++) {
                    stl_le_p(s->chan[tx].iv + 4 * i, aes->iv[i]);
                }
            }
            ok = cdma_aes_apply(s, tx, aes, buf, tin);
        }
        pos = 0;
        for (int i = 0; ok && i < nout; i++) {
            dma_memory_write(&address_space_memory, out[i].addr, buf + pos, out[i].len,
                             MEMTXATTRS_UNSPECIFIED);
            pos += out[i].len;
        }
    }
    cdma_m2m_finish(s, tx, end_tx);
    cdma_m2m_finish(s, rx, end_rx);
}

/*
 * the kernel drives memory to memory work (aes requests) with a channel pair:
 * it stores a config word in the control register, programs the chain, then
 * writes 1 to each channel. the pair runs once both are armed; the channel
 * bound to an aes context is the source side.
 */
static void cdma_m2m_go(S5L8930CDMAState *s, int n)
{
    S5L8930CDMAChannel *c = &s->chan[n];

    c->m2m_armed = true;
    c->report_end = false;
    c->running = true;
    c->halted = false;
    c->done_pending = false;
    c->start_cmd = c->m2m_cfg | CTRL_DONE_ACK;
    cdma_update_irq(s, n);
    for (int q = 1; q < s->num_channels; q++) {
        if (q != n && s->chan[q].m2m_armed) {
            int tx = n, rx = q;

            if (!cdma_aes_for(s, n) && cdma_aes_for(s, q)) {
                tx = q;
                rx = n;
            } else if (!cdma_aes_for(s, n) && q < n) {
                tx = q;
                rx = n;
            }
            cdma_m2m_run(s, tx, rx);
            return;
        }
    }
}

static void cdma_start(S5L8930CDMAState *s, int n, uint32_t cmd)
{
    S5L8930CDMAChannel *c = &s->chan[n];

    c->start_cmd = cmd;
    c->running = true;
    c->halted = false;
    c->done_pending = false;
    c->cur_entry = c->chain;
    c->seg_left = 0;
    c->seg_last = false;
    memset(c->iv, 0, sizeof(c->iv));
    cdma_update_irq(s, n);
    cdma_run_channel(s, n);
}

static uint64_t cdma_chan_read(void *opaque, hwaddr offset, unsigned size)
{
    S5L8930CDMAState *s = opaque;
    int n = offset >> 12;
    hwaddr reg = offset & 0xfff;
    S5L8930CDMAChannel *c = &s->chan[n];

    /* the nand channels are polled constantly by the iop, so only the low channels are traced */
    if (s->debug && n < 5) {
        qemu_log("cdma ch%d: read +0x%03" HWADDR_PRIx "\n", n, reg);
    }
    if (n == 0) {
        return reg == GLOBAL_ACTIVE ? s->active_mask[0] : 0;
    }
    switch (reg) {
    case CH_CTRL:
        return (c->running ? STATUS_RUNNING : 0) | (c->done_pending ? STATUS_DONE : 0) |
               (c->flushed ? STATUS_FLUSHED : 0) |
               (c->halted && s->halted_status ? STATUS_HALTED : 0);
    case CH_SETTINGS:
        return c->settings;
    case CH_FIFO:
        return c->fifo_addr;
    case CH_REMAINING:
        return c->remaining;
    case CH_MEM_ADDR:
        return c->seg_addr;
    case CH_CHAIN:
        return c->chain;
    default:
        qemu_log_mask(LOG_UNIMP, "s5l8930-cdma: read ch%d +0x%03" HWADDR_PRIx "\n", n, reg);
        return 0;
    }
}

static void cdma_chan_write(void *opaque, hwaddr offset, uint64_t value, unsigned size)
{
    S5L8930CDMAState *s = opaque;
    int n = offset >> 12;
    hwaddr reg = offset & 0xfff;
    S5L8930CDMAChannel *c = &s->chan[n];
    uint32_t v = value;

    if (s->debug) {
        qemu_log("cdma ch%d: write +0x%03" HWADDR_PRIx " = 0x%08x\n", n, reg, v);
    }
    if (n == 0) {
        if (reg == GLOBAL_ACTIVATE) {
            s->active_mask[0] |= v;
        } else if (reg == GLOBAL_DEACTIVATE) {
            s->active_mask[0] &= ~v;
        }
        return;
    }
    switch (reg) {
    case CH_CTRL:
        /* read only, and drivers write back the status they read */
        v &= ~STATUS_HALTED;
        if (v == CTRL_ABORT) {
            c->running = false;
            c->halted = true;
            c->done_pending = false;
            c->m2m_armed = false;
            c->flushed = false;
        } else if ((v & CTRL_START_MASK) == CTRL_START_MASK) {
            c->flushed = false;
            c->report_end = false;
            cdma_start(s, n, v);
            return;
        } else if ((v & CTRL_START_PLAIN) == CTRL_START_PLAIN) {
            if (c->running && c->report_end) {
                /*
                 * applecdma writes the start command after every append, also
                 * while its earlier commands still stream (paced audio). the
                 * engine just carries on through the chain; rewinding to the
                 * chain register would replay finished data
                 */
                c->start_cmd = v | CTRL_DONE_ACK;
                cdma_run_channel(s, n);
                return;
            }
            /* the driver waits for the completion interrupt, so it counts as enabled */
            c->flushed = false;
            c->report_end = true;
            cdma_start(s, n, v | CTRL_DONE_ACK);
            return;
        } else if (v == CTRL_GO) {
            cdma_m2m_go(s, n);
            return;
        } else if ((v & CTRL_ABORT) && (v & STATUS_FLUSHED)) {
            /* the ios driver aborts with the flushed status it read still set in the value */
            c->running = false;
            c->halted = true;
            c->done_pending = false;
            c->m2m_armed = false;
            c->flushed = false;
        } else if (v & CTRL_DONE_ACK) {
            c->done_pending = false;
            /*
             * the driver builds control writes from the status it read, so a stop request
             * can carry the done bit of a command that just ended; it must still stop
             */
            if (v & CTRL_ABORT) {
                c->running = false;
                c->halted = true;
                c->m2m_armed = false;
                c->flushed = false;
            } else if (v & CTRL_FLUSH) {
                c->running = false;
                c->halted = true;
                c->flushed = true;
            }
        } else if (v & CTRL_M2M_CFG) {
            c->m2m_cfg = v;
        } else if (v & CTRL_ABORT) {
            c->running = false;
            c->halted = true;
            c->done_pending = false;
            c->m2m_armed = false;
            c->flushed = false;
        } else if (v & CTRL_FLUSH) {
            /* stop request: the ios driver polls for the flushed status before it aborts */
            c->running = false;
            c->halted = true;
            c->flushed = true;
        }
        cdma_update_irq(s, n);
        break;
    case CH_SETTINGS:
        c->settings = v;
        break;
    case CH_FIFO:
        c->fifo_addr = v;
        break;
    case CH_REMAINING:
        c->remaining = v;
        break;
    case CH_CHAIN:
        c->chain = v;
        break;
    default:
        qemu_log_mask(LOG_UNIMP, "s5l8930-cdma: write ch%d +0x%03" HWADDR_PRIx " = 0x%08x\n",
                      n, reg, v);
        break;
    }
}

static uint64_t cdma_aes_read(void *opaque, hwaddr offset, unsigned size)
{
    S5L8930CDMAState *s = opaque;
    S5L8930CDMAAesCtx *a = &s->aes[offset >> 12];
    hwaddr reg = offset & 0xfff;

    if (reg == AES_CFG) {
        return a->config;
    }
    if (reg >= AES_IV && reg < AES_IV + 16) {
        return a->iv[(reg - AES_IV) / 4];
    }
    /* key words are write only on silicon; never hand them back */
    return 0;
}

static void cdma_aes_write(void *opaque, hwaddr offset, uint64_t value, unsigned size)
{
    S5L8930CDMAState *s = opaque;
    S5L8930CDMAAesCtx *a = &s->aes[offset >> 12];
    hwaddr reg = offset & 0xfff;

    /* key words are never traced so a debug log cannot leak a key */
    if (s->debug && !(reg >= AES_KEY && reg < AES_KEY + 32)) {
        qemu_log("cdma aes%d: write +0x%03" HWADDR_PRIx " = 0x%08x\n",
                 (int)(offset >> 12), reg, (uint32_t)value);
    }
    if (reg == AES_CFG) {
        a->config = value;
    } else if (reg >= AES_IV && reg < AES_IV + 16) {
        a->iv[(reg - AES_IV) / 4] = value;
    } else if (reg >= AES_KEY && reg < AES_KEY + 32) {
        a->key[(reg - AES_KEY) / 4] = value;
    } else {
        qemu_log_mask(LOG_UNIMP, "s5l8930-cdma: aes ctx write +0x%03" HWADDR_PRIx "\n", reg);
    }
}

static const MemoryRegionOps cdma_chan_ops = {
    .read = cdma_chan_read,
    .write = cdma_chan_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};

static const MemoryRegionOps cdma_aes_ops = {
    .read = cdma_aes_read,
    .write = cdma_aes_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};

static void cdma_reset_hold(Object *obj, ResetType type)
{
    S5L8930CDMAState *s = S5L8930_CDMA(obj);

    memset(s->active_mask, 0, sizeof(s->active_mask));
    memset(s->chan, 0, sizeof(s->chan));
    memset(s->aes, 0, sizeof(s->aes));
}

static void cdma_reset_exit(Object *obj, ResetType type)
{
    S5L8930CDMAState *s = S5L8930_CDMA(obj);

    for (int n = 0; n < s->num_channels; n++) {
        cdma_update_irq(s, n);
    }
}

static void cdma_init(Object *obj)
{
    S5L8930CDMAState *s = S5L8930_CDMA(obj);
    SysBusDevice *sbd = SYS_BUS_DEVICE(obj);

    /* cut to the chip's own window at realize, which knows the channel count */
    memory_region_init_io(&s->chan_iomem, obj, &cdma_chan_ops, s, "s5l8930-cdma",
                          (uint64_t)S5L8930_CDMA_MAX_CHANNELS << 12);
    memory_region_init_io(&s->aes_iomem, obj, &cdma_aes_ops, s, "s5l8930-cdma-aes",
                          S5L8930_CDMA_AES_SIZE);
    sysbus_init_mmio(sbd, &s->chan_iomem);
    sysbus_init_mmio(sbd, &s->aes_iomem);
    for (int n = 0; n < S5L8930_CDMA_MAX_CHANNELS; n++) {
        sysbus_init_irq(sbd, &s->irq[n]);
    }
}

static const VMStateDescription cdma_chan_vmstate = {
    .name = "s5l8930-cdma-channel",
    .version_id = 4,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32(settings, S5L8930CDMAChannel),
        VMSTATE_UINT32(fifo_addr, S5L8930CDMAChannel),
        VMSTATE_UINT32(remaining, S5L8930CDMAChannel),
        VMSTATE_UINT32(chain, S5L8930CDMAChannel),
        VMSTATE_UINT32(start_cmd, S5L8930CDMAChannel),
        VMSTATE_BOOL(running, S5L8930CDMAChannel),
        VMSTATE_BOOL(done_pending, S5L8930CDMAChannel),
        VMSTATE_UINT32(cur_entry, S5L8930CDMAChannel),
        VMSTATE_UINT32(seg_addr, S5L8930CDMAChannel),
        VMSTATE_UINT32(seg_left, S5L8930CDMAChannel),
        VMSTATE_BOOL(seg_last, S5L8930CDMAChannel),
        VMSTATE_UINT8_ARRAY(iv, S5L8930CDMAChannel, 16),
        VMSTATE_UINT32_V(m2m_cfg, S5L8930CDMAChannel, 2),
        VMSTATE_BOOL_V(m2m_armed, S5L8930CDMAChannel, 2),
        VMSTATE_BOOL_V(flushed, S5L8930CDMAChannel, 3),
        VMSTATE_BOOL_V(halted, S5L8930CDMAChannel, 4),
        VMSTATE_END_OF_LIST()
    },
};

static const VMStateDescription cdma_aes_vmstate = {
    .name = "s5l8930-cdma-aes",
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32(config, S5L8930CDMAAesCtx),
        VMSTATE_UINT32_ARRAY(iv, S5L8930CDMAAesCtx, 4),
        VMSTATE_UINT32_ARRAY(key, S5L8930CDMAAesCtx, 8),
        VMSTATE_END_OF_LIST()
    },
};

static bool cdma_more_channels_needed(void *opaque)
{
    return S5L8930_CDMA(opaque)->num_channels > S5L8930_CDMA_CHANNELS;
}

static const VMStateDescription cdma_more_channels_vmstate = {
    .name = TYPE_S5L8930_CDMA "/more-channels",
    .version_id = 1,
    .minimum_version_id = 1,
    .needed = cdma_more_channels_needed,
    .fields = (const VMStateField[]) {
        VMSTATE_STRUCT_SUB_ARRAY(chan, S5L8930CDMAState, S5L8930_CDMA_CHANNELS,
                                 S5L8930_CDMA_MAX_CHANNELS - S5L8930_CDMA_CHANNELS, 1,
                                 cdma_chan_vmstate, S5L8930CDMAChannel),
        VMSTATE_END_OF_LIST()
    },
};

static const VMStateDescription cdma_vmstate = {
    .name = TYPE_S5L8930_CDMA,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32_ARRAY(active_mask, S5L8930CDMAState, 2),
        VMSTATE_STRUCT_SUB_ARRAY(chan, S5L8930CDMAState, 0, S5L8930_CDMA_CHANNELS, 1,
                                 cdma_chan_vmstate, S5L8930CDMAChannel),
        VMSTATE_STRUCT_ARRAY(aes, S5L8930CDMAState, S5L8930_CDMA_AES_CTXS, 1,
                             cdma_aes_vmstate, S5L8930CDMAAesCtx),
        VMSTATE_END_OF_LIST()
    },
    .subsections = (const VMStateDescription * const []) {
        &cdma_more_channels_vmstate,
        NULL
    },
};

static void cdma_realize(DeviceState *dev, Error **errp)
{
    S5L8930CDMAState *s = S5L8930_CDMA(dev);

    if (s->num_channels < 2 || s->num_channels > S5L8930_CDMA_MAX_CHANNELS) {
        error_setg(errp, "channels must be 2 to %d", S5L8930_CDMA_MAX_CHANNELS);
        return;
    }
    memory_region_set_size(&s->chan_iomem, (uint64_t)s->num_channels << 12);
}

static const Property cdma_properties[] = {
    DEFINE_PROP_UINT32("channels", S5L8930CDMAState, num_channels, S5L8930_CDMA_CHANNELS),
    DEFINE_PROP_BOOL("halted-status", S5L8930CDMAState, halted_status, false),
    DEFINE_PROP_BOOL("debug", S5L8930CDMAState, debug, false),
};

static void cdma_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    ResettableClass *rc = RESETTABLE_CLASS(klass);

    rc->phases.hold = cdma_reset_hold;
    rc->phases.exit = cdma_reset_exit;
    dc->realize = cdma_realize;
    dc->vmsd = &cdma_vmstate;
    device_class_set_props(dc, cdma_properties);
    dc->user_creatable = false;
}

static const TypeInfo cdma_info = {
    .name = TYPE_S5L8930_CDMA,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(S5L8930CDMAState),
    .instance_init = cdma_init,
    .class_init = cdma_class_init,
};

static void cdma_register_types(void)
{
    type_register_static(&cdma_info);
}

type_init(cdma_register_types)
