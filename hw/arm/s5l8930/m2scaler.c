/*
 * fourscore s5l8930 m2 scaler
 *
 * AppleM2ScalerCSCDriver (kext at 0x80a5f000) blits one surface into another with scaling,
 * rotation and yuv / rgb conversion. the movie player uses it when the picture has to turn with the
 * phone; upright video goes straight to the display pipe's yuv plane instead. registers, from the
 * kext's hal (AppleM2ScalerCSCHal) and its control objects:
 *   0x04 control: bit 0 starts the job, bit 1 resets the block and clears itself (0x80a61b7c)
 *   0x08 bit 0 enables the block for a job (set before each start, 0x80a623f6)
 *   0x0c interrupt status: bit 0 job done, write one to clear (0x80a62536)
 *   0x10 bit 0 is the second reset step the driver polls for after power on (0x80a61ba6)
 * the conversion control (M2ScalerCSCColorConversionControl, 0x80a67d88) also keeps flags in 0x04:
 * bit 9 marks a conversion between video and full range, which for yuv input takes the black level
 * (16) off luma before the matrix. a job, as captured live from the movie player:
 *   0x10 / 0x30 source / destination format in bits 3:0 (0 two plane 4:2:0, 6 32 bit bgra)
 *   0x14, 0x18 source plane 0 and 1 device addresses; 0x34, 0x38 the destination's
 *   0x1c / 0x3c plane 0 pitch in the low half, plane 1 in the high half: bytes for yuv planes,
 *         pixels for bgra
 *   0x24 / 0x40 source / destination size, width << 16 | height
 *   0x50, 0x54 horizontal and vertical step, 16.16; 0x58 the transform (0: none)
 *   0x220 to 0x240 the 3x3 yuv to rgb matrix by output row (r, g, b) and input column (y, cb, cr),
 *         12 bit two's complement with 512 as 1.0
 * the movie player sends yuv to bgra jobs when the phone turns, the youtube app yuv to yuv jobs that
 * shrink its inline picture. the model scales from the two sizes, bilinear on every channel, rather
 * than from the steps, which only ever restate them.
 * the s5l8950 (iphone 5) has two of these blocks with the same registers and a version at 0x260. its driver
 * gives the turn of the picture in bits 1:0 of 0x58: 3 for 90 degrees, 2 for 180, and 1 for 270, and mirrors in
 * bits 3:2 (0x80490a8c there). its 0x04 has a flag each for a video range source, bit 10, and destination, bit 9
 * (0x8049ae06, 0x8049ae1e). landscape video is one yuv to yuv job a picture, turned by 90 or 270.
 * a start takes a copy of the registers and queues the job for a worker thread, so the guest cpu runs on
 * while the picture is converted, as it does beside the real block; the driver waits for the interrupt
 * from its work loop. the worker reads dart2's tables without the bql, as the scanout does: the driver
 * keeps a job's surfaces mapped until the interrupt.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/main-loop.h"
#include "qemu/module.h"
#include "qemu/rcu.h"
#include "migration/vmstate.h"
#include "hw/core/irq.h"
#include "hw/core/qdev-properties.h"
#include "system/address-spaces.h"
#include "hw/arm/s5l8930/m2scaler.h"

#define M2S_CONTROL         0x04
#define M2S_CONTROL_START   (1u << 0)
#define M2S_CONTROL_RESET   (1u << 1)
#define M2S_ENABLE          0x08
#define M2S_INT_STATUS      0x0c
#define M2S_INT_DONE        (1u << 0)
#define M2S_CONTROL_RANGE   (1u << 9)
#define M2S_CONTROL_A6_DST_VIDEO (1u << 9)
#define M2S_CONTROL_A6_SRC_VIDEO (1u << 10)
#define M2S_SRC_FORMAT      0x10
#define M2S_SRC_PLANE0      0x14
#define M2S_SRC_PLANE1      0x18
#define M2S_SRC_PITCH       0x1c
#define M2S_SRC_SIZE        0x24
#define M2S_DST_FORMAT      0x30
#define M2S_DST_PLANE0      0x34
#define M2S_DST_PLANE1      0x38
#define M2S_DST_PITCH       0x3c
#define M2S_DST_SIZE        0x40
#define M2S_TRANSFORM       0x58
#define M2S_TRANSFORM_TURN  0x3
#define M2S_TURN_270        1
#define M2S_TURN_180        2
#define M2S_TURN_90         3
#define M2S_SRC_OFFSET      0x20
#define M2S_DST_OFFSET      0x28
#define M2S_MATRIX          0x220
/* s5l8950 only: the driver picks the block's limits by this (0x8048ffb2 there) */
#define M2S_VERSION         0x260
#define M2S_FORMAT(v)       ((v) & 0xf)
#define M2S_FMT_YUV420_2P   0
#define M2S_FMT_BGRA32      6
#define M2S_W(v)            (((v) >> 16) & 0x7fff)
#define M2S_H(v)            ((v) & 0x7fff)
#define M2S_PITCH0(v)       ((v) & 0xffff)
#define M2S_PITCH1(v)       ((v) >> 16)
/* the largest surface the driver advertises is 2048 wide; keep a margin for pitch rounding */
#define M2S_MAX_WIDTH       4096
#define M2S_MAX_HEIGHT      4096

/* a queued job: the registers as they were at its start write */
typedef struct M2SJob {
    uint32_t regs[S5L8930_M2SCALER_REGS];
} M2SJob;

static void m2s_update_irq(S5L8930M2ScalerState *s)
{
    qemu_set_irq(s->irq, (s->regs[M2S_INT_STATUS / 4] & M2S_INT_DONE) != 0);
}

/* ram only: a surface that the guest puts over a device must not reach that device from the worker */
static const MemTxAttrs m2s_dma_attrs = { .memory = 1 };

/* copies len bytes at a scaler device address, splitting where dart pages end */
static bool m2s_dma(S5L8930M2ScalerState *s, uint32_t dva, void *buf, uint32_t len, bool write)
{
    uint8_t *p = buf;

    while (len) {
        uint32_t chunk = MIN(len, S5L8930_DART_PAGE_SIZE - (dva & (S5L8930_DART_PAGE_SIZE - 1)));
        hwaddr pa = dva;
        MemTxResult r;

        if (s->dart && !s5l8930_dart_translate(s->dart, s->dart_sid, dva, &pa)) {
            return false;
        }
        r = write ? address_space_write(&address_space_memory, pa, m2s_dma_attrs, p, chunk)
                  : address_space_read(&address_space_memory, pa, m2s_dma_attrs, p, chunk);
        if (r != MEMTX_OK) {
            return false;
        }
        dva += chunk;
        p += chunk;
        len -= chunk;
    }
    return true;
}

static inline uint8_t m2s_clamp8(int v)
{
    return v < 0 ? 0 : v > 255 ? 255 : v;
}

/* a source position in 16.16 for destination index i, sample centres aligned, clamped to the source */
static inline void m2s_sample(uint32_t i, uint32_t src, uint32_t dst, uint32_t *i0, uint32_t *i1, uint32_t *w)
{
    int64_t f = ((int64_t)(2 * i + 1) * src << 16) / (2 * dst) - 0x8000;

    if (f < 0) {
        f = 0;
    }
    *i0 = MIN((uint32_t)(f >> 16), src - 1);
    *i1 = MIN(*i0 + 1, src - 1);
    *w = (uint32_t)(f & 0xffff) >> 8;
}

/* a and b mixed by w / 256 in each of four byte lanes, two lanes per multiply */
static inline uint32_t m2s_mix(uint32_t a, uint32_t b, uint32_t w)
{
    uint32_t iw = 256 - w;
    uint32_t rb = (((a & 0x00ff00ff) * iw + (b & 0x00ff00ff) * w + 0x00800080) >> 8) & 0x00ff00ff;
    uint32_t ag = (((a >> 8) & 0x00ff00ff) * iw + ((b >> 8) & 0x00ff00ff) * w + 0x00800080) & 0xff00ff00;

    return rb | ag;
}

/*
 * one row of a scaled plane: each pixel is up to four byte lanes packed little endian in a word, so
 * luma (one lane), interleaved chroma (two) and bgra (four) scale through the same filter
 */
typedef bool (*M2SFetchRow)(S5L8930M2ScalerState *s, const M2SJob *job, uint32_t y, uint32_t w, uint32_t *out,
                            void *ctx);

typedef struct M2SPlane {
    uint32_t addr;
    uint32_t pitch;
    unsigned bpp;
} M2SPlane;

/* scratch for a row read as bytes; sized for the widest bgra row */
typedef struct M2SRowBuf {
    uint8_t bytes[M2S_MAX_WIDTH * 4];
    uint8_t chroma[M2S_MAX_WIDTH + 2];
    M2SPlane plane;
} M2SRowBuf;

static bool m2s_fetch_plane(S5L8930M2ScalerState *s, const M2SJob *job, uint32_t y, uint32_t w, uint32_t *out,
                            void *ctx)
{
    M2SRowBuf *buf = ctx;
    const uint8_t *b = buf->bytes;

    if (!m2s_dma(s, buf->plane.addr + y * buf->plane.pitch, buf->bytes, w * buf->plane.bpp, false)) {
        return false;
    }
    switch (buf->plane.bpp) {
    case 1:
        for (uint32_t x = 0; x < w; x++) {
            out[x] = b[x];
        }
        break;
    case 2:
        for (uint32_t x = 0; x < w; x++) {
            out[x] = lduw_le_p(b + 2 * x);
        }
        break;
    default:
        for (uint32_t x = 0; x < w; x++) {
            out[x] = ldl_le_p(b + 4 * x);
        }
        break;
    }
    return true;
}

/* a row of the two plane 4:2:0 source converted to bgra with the guest's matrix */
static bool m2s_fetch_yuv_as_bgra(S5L8930M2ScalerState *s, const M2SJob *job, uint32_t y, uint32_t w,
                                  uint32_t *out, void *ctx)
{
    M2SRowBuf *buf = ctx;
    const uint32_t *regs = job->regs;
    uint32_t pitch = regs[M2S_SRC_PITCH / 4];
    int m[9];
    int black;

    if (!m2s_dma(s, regs[M2S_SRC_PLANE0 / 4] + y * M2S_PITCH0(pitch), buf->bytes, w, false) ||
        !m2s_dma(s, regs[M2S_SRC_PLANE1 / 4] + (y / 2) * M2S_PITCH1(pitch), buf->chroma, ROUND_UP(w, 2), false)) {
        return false;
    }
    for (int i = 0; i < 9; i++) {
        /* 12 bit two's complement */
        m[i] = (int32_t)(regs[M2S_MATRIX / 4 + i] << 20) >> 20;
    }
    black = regs[M2S_CONTROL / 4] & (s->version ? M2S_CONTROL_A6_SRC_VIDEO : M2S_CONTROL_RANGE) ? 16 : 0;
    for (uint32_t x = 0; x < w; x += 2) {
        int cb = buf->chroma[x] - 128, cr = buf->chroma[x + 1] - 128;
        /* the chroma terms are shared by the two pixels of a pair */
        int rc = m[1] * cb + m[2] * cr + 256, gc = m[4] * cb + m[5] * cr + 256, bc = m[7] * cb + m[8] * cr + 256;

        for (uint32_t i = x; i < MIN(x + 2, w); i++) {
            int yy = buf->bytes[i] - black;

            out[i] = 0xff000000u | m2s_clamp8((m[0] * yy + rc) >> 9) << 16 | m2s_clamp8((m[3] * yy + gc) >> 9) << 8 |
                     m2s_clamp8((m[6] * yy + bc) >> 9);
        }
    }
    return true;
}

/* a destination row, or false with a log line when the guest's address leads nowhere */
static bool m2s_store_row(S5L8930M2ScalerState *s, const M2SPlane *dst, uint32_t y, void *row, uint32_t w)
{
    if (!m2s_dma(s, dst->addr + y * dst->pitch, row, w * dst->bpp, true)) {
        qemu_log_mask(LOG_GUEST_ERROR, "s5l8930-m2scaler: destination 0x%08x row %u not mapped\n",
                      dst->addr, y);
        return false;
    }
    return true;
}

/* stores a packed picture of w x h pixels turned clockwise */
static void m2s_store_turned(S5L8930M2ScalerState *s, const M2SPlane *dst, const uint8_t *pic, uint32_t w,
                             uint32_t h, uint32_t turn)
{
    unsigned bpp = dst->bpp;
    uint32_t out_w = turn == M2S_TURN_180 ? w : h, out_h = turn == M2S_TURN_180 ? h : w;
    g_autofree uint8_t *row = g_malloc(out_w * bpp);

    for (uint32_t y = 0; y < out_h; y++) {
        const uint8_t *from;
        ptrdiff_t step;

        switch (turn) {
        case M2S_TURN_90:
            from = pic + ((size_t)(h - 1) * w + y) * bpp;
            step = -(ptrdiff_t)w * bpp;
            break;
        case M2S_TURN_180:
            from = pic + ((size_t)(h - 1 - y) * w + w - 1) * bpp;
            step = -(ptrdiff_t)bpp;
            break;
        default:
            from = pic + (size_t)(w - 1 - y) * bpp;
            step = (ptrdiff_t)w * bpp;
            break;
        }
        for (uint32_t x = 0; x < out_w; x++) {
            memcpy(row + x * bpp, from + x * step, bpp);
        }
        if (!m2s_store_row(s, dst, y, row, out_w)) {
            return;
        }
    }
}

/*
 * scales sw x sh rows from fetch into dw x dh pixels of dst, bilinear on every byte lane. the filter is
 * separable: each source row is resized across once into a cached row, and output rows mix two of those.
 * a turned picture is scaled upright first, so dw and dh are its sides before the turn
 */
static bool m2s_scale(S5L8930M2ScalerState *s, const M2SJob *job, M2SFetchRow fetch, void *ctx, uint32_t sw,
                      uint32_t sh, const M2SPlane *dst, uint32_t dw, uint32_t dh, uint32_t turn)
{
    g_autofree uint32_t *x0 = g_new(uint32_t, dw), *x1 = g_new(uint32_t, dw), *wx = g_new(uint32_t, dw);
    g_autofree uint32_t *src = g_new(uint32_t, sw);
    g_autofree uint32_t *rows = g_new(uint32_t, 2 * dw);
    size_t row_len = (size_t)dw * dst->bpp;
    g_autofree uint8_t *pic = g_malloc(turn ? row_len * dh : row_len);
    uint32_t *row[2] = { rows, rows + dw };
    uint32_t have[2] = { UINT32_MAX, UINT32_MAX };

    for (uint32_t x = 0; x < dw; x++) {
        m2s_sample(x, sw, dw, &x0[x], &x1[x], &wx[x]);
    }
    for (uint32_t y = 0; y < dh; y++) {
        uint8_t *out = turn ? pic + y * row_len : pic;
        uint32_t want[2], wy;

        m2s_sample(y, sh, dh, &want[0], &want[1], &wy);
        if (have[0] != want[0] && have[1] == want[0]) {
            /* moving down a row: the lower row of the last pass is this pass's upper one */
            uint32_t *t = row[0];

            row[0] = row[1];
            row[1] = t;
            have[1] = have[0];
            have[0] = want[0];
        }
        for (int k = 0; k < 2; k++) {
            if (have[k] == want[k]) {
                continue;
            }
            if (k == 1 && have[0] == want[1]) {
                /* the bottom edge, where both taps are the same row */
                memcpy(row[1], row[0], dw * sizeof(uint32_t));
            } else {
                if (!fetch(s, job, want[k], sw, src, ctx)) {
                    return false;
                }
                for (uint32_t x = 0; x < dw; x++) {
                    row[k][x] = m2s_mix(src[x0[x]], src[x1[x]], wx[x]);
                }
            }
            have[k] = want[k];
        }
        switch (dst->bpp) {
        case 1:
            for (uint32_t x = 0; x < dw; x++) {
                out[x] = m2s_mix(row[0][x], row[1][x], wy);
            }
            break;
        case 2:
            for (uint32_t x = 0; x < dw; x++) {
                stw_le_p(out + 2 * x, m2s_mix(row[0][x], row[1][x], wy));
            }
            break;
        default:
            for (uint32_t x = 0; x < dw; x++) {
                stl_le_p(out + 4 * x, m2s_mix(row[0][x], row[1][x], wy));
            }
            break;
        }
        if (!turn && !m2s_store_row(s, dst, y, out, dw)) {
            return true;
        }
    }
    if (turn) {
        m2s_store_turned(s, dst, pic, dw, dh, turn);
    }
    return true;
}

/* the register file of a job the model cannot run, once, for working out what the driver wanted */
static void m2s_log_skip(S5L8930M2ScalerState *s, const M2SJob *job, const char *why)
{
    if (qatomic_xchg(&s->skip_logged, true)) {
        return;
    }
    qemu_log_mask(LOG_UNIMP, "s5l8930-m2scaler: job skipped (%s), control 0x%08x:", why,
                  job->regs[M2S_CONTROL / 4]);
    for (unsigned i = 0x10 / 4; i < 0x60 / 4; i++) {
        qemu_log_mask(LOG_UNIMP, " %03x=%08x", i * 4, job->regs[i]);
    }
    qemu_log_mask(LOG_UNIMP, "\n");
}

/* why a job cannot be run, or NULL when it can */
static const char *m2s_check(S5L8930M2ScalerState *s, const M2SJob *job)
{
    const uint32_t *regs = job->regs;
    uint32_t sfmt = M2S_FORMAT(regs[M2S_SRC_FORMAT / 4]), dfmt = M2S_FORMAT(regs[M2S_DST_FORMAT / 4]);
    uint32_t sw = M2S_W(regs[M2S_SRC_SIZE / 4]), sh = M2S_H(regs[M2S_SRC_SIZE / 4]);
    uint32_t dw = M2S_W(regs[M2S_DST_SIZE / 4]), dh = M2S_H(regs[M2S_DST_SIZE / 4]);

    if ((sfmt != M2S_FMT_YUV420_2P && sfmt != M2S_FMT_BGRA32) ||
        (dfmt != M2S_FMT_YUV420_2P && dfmt != M2S_FMT_BGRA32)) {
        return "format";
    }
    if (sfmt == M2S_FMT_BGRA32 && dfmt == M2S_FMT_YUV420_2P) {
        return "rgb to yuv";
    }
    /* only the s5l8950's driver has been read for how it writes turns and offsets */
    if (regs[M2S_TRANSFORM / 4] & ~(s->version ? M2S_TRANSFORM_TURN : 0)) {
        return "transform";
    }
    if (s->version && (regs[M2S_SRC_OFFSET / 4] || regs[M2S_DST_OFFSET / 4])) {
        return "offset";
    }
    if (s->version && dfmt == M2S_FMT_YUV420_2P &&
        !(regs[M2S_CONTROL / 4] & M2S_CONTROL_A6_SRC_VIDEO) != !(regs[M2S_CONTROL / 4] & M2S_CONTROL_A6_DST_VIDEO)) {
        return "yuv range";
    }
    if (!sw || !sh || !dw || !dh || sw > M2S_MAX_WIDTH || dw > M2S_MAX_WIDTH || sh > M2S_MAX_HEIGHT ||
        dh > M2S_MAX_HEIGHT) {
        return "size";
    }
    return NULL;
}

/* converts and scales the source surface into the destination; false when the job was skipped */
static bool m2s_blit(S5L8930M2ScalerState *s, const M2SJob *job)
{
    const uint32_t *regs = job->regs;
    uint32_t sfmt = M2S_FORMAT(regs[M2S_SRC_FORMAT / 4]), dfmt = M2S_FORMAT(regs[M2S_DST_FORMAT / 4]);
    uint32_t sw = M2S_W(regs[M2S_SRC_SIZE / 4]), sh = M2S_H(regs[M2S_SRC_SIZE / 4]);
    uint32_t dw = M2S_W(regs[M2S_DST_SIZE / 4]), dh = M2S_H(regs[M2S_DST_SIZE / 4]);
    uint32_t spitch = regs[M2S_SRC_PITCH / 4], dpitch = regs[M2S_DST_PITCH / 4];
    uint32_t turn = regs[M2S_TRANSFORM / 4] & M2S_TRANSFORM_TURN;
    const char *why = m2s_check(s, job);
    g_autofree M2SRowBuf *buf = NULL;
    bool ok;

    if (why) {
        m2s_log_skip(s, job, why);
        return false;
    }
    if (turn == M2S_TURN_90 || turn == M2S_TURN_270) {
        uint32_t side = dw;

        dw = dh;
        dh = side;
    }
    buf = g_new(M2SRowBuf, 1);
    if (dfmt == M2S_FMT_BGRA32) {
        M2SPlane dst = { regs[M2S_DST_PLANE0 / 4], M2S_PITCH0(dpitch) * 4, 4 };

        if (sfmt == M2S_FMT_YUV420_2P) {
            ok = m2s_scale(s, job, m2s_fetch_yuv_as_bgra, buf, sw, sh, &dst, dw, dh, turn);
        } else {
            buf->plane = (M2SPlane) { regs[M2S_SRC_PLANE0 / 4], M2S_PITCH0(spitch) * 4, 4 };
            ok = m2s_scale(s, job, m2s_fetch_plane, buf, sw, sh, &dst, dw, dh, turn);
        }
    } else {
        /* yuv to yuv, as the inline player shrinks a picture: each plane on its own, chroma as pairs */
        M2SPlane luma = { regs[M2S_DST_PLANE0 / 4], M2S_PITCH0(dpitch), 1 };
        M2SPlane chroma = { regs[M2S_DST_PLANE1 / 4], M2S_PITCH1(dpitch), 2 };

        buf->plane = (M2SPlane) { regs[M2S_SRC_PLANE0 / 4], M2S_PITCH0(spitch), 1 };
        ok = m2s_scale(s, job, m2s_fetch_plane, buf, sw, sh, &luma, dw, dh, turn);
        if (ok) {
            buf->plane = (M2SPlane) { regs[M2S_SRC_PLANE1 / 4], M2S_PITCH1(spitch), 2 };
            ok = m2s_scale(s, job, m2s_fetch_plane, buf, DIV_ROUND_UP(sw, 2), DIV_ROUND_UP(sh, 2), &chroma,
                           DIV_ROUND_UP(dw, 2), DIV_ROUND_UP(dh, 2), turn);
        }
    }
    if (!ok) {
        qemu_log_mask(LOG_GUEST_ERROR, "s5l8930-m2scaler: source 0x%08x not mapped\n", regs[M2S_SRC_PLANE0 / 4]);
    }
    return true;
}

/* completions of the worker, under the bql: the counters and the done interrupt */
static void m2s_done_bh(void *opaque)
{
    S5L8930M2ScalerState *s = opaque;
    uint32_t done, skipped;

    qemu_mutex_lock(&s->q_lock);
    done = s->q_done;
    skipped = s->q_skipped;
    s->q_done = s->q_skipped = 0;
    qemu_mutex_unlock(&s->q_lock);
    if (!done) {
        return;
    }
    s->jobs += done;
    s->jobs_skipped += skipped;
    s->regs[M2S_INT_STATUS / 4] |= M2S_INT_DONE;
    m2s_update_irq(s);
}

static void *m2s_worker(void *opaque)
{
    S5L8930M2ScalerState *s = opaque;

    rcu_register_thread();
    qemu_mutex_lock(&s->q_lock);
    for (;;) {
        M2SJob *job;
        bool ran;

        while (g_queue_is_empty(s->q) && !s->q_quit) {
            qemu_cond_wait(&s->q_work, &s->q_lock);
        }
        /* a quit still finishes what was queued, so no picture is left half written */
        if (g_queue_is_empty(s->q)) {
            break;
        }
        job = g_queue_pop_head(s->q);
        s->q_running = true;
        qemu_mutex_unlock(&s->q_lock);
        ran = m2s_blit(s, job);
        g_free(job);
        qemu_mutex_lock(&s->q_lock);
        s->q_running = false;
        s->q_done++;
        s->q_skipped += !ran;
        if (g_queue_is_empty(s->q)) {
            qemu_cond_broadcast(&s->q_idle);
        }
        qemu_bh_schedule(s->done_bh);
    }
    qemu_mutex_unlock(&s->q_lock);
    rcu_unregister_thread();
    return NULL;
}

/* waits until the worker has finished every queued job, letting go of the bql meanwhile */
static void m2s_drain(S5L8930M2ScalerState *s)
{
    bool locked;

    if (!s->worker_started) {
        return;
    }
    locked = bql_locked();
    if (locked) {
        bql_unlock();
    }
    qemu_mutex_lock(&s->q_lock);
    while (!g_queue_is_empty(s->q) || s->q_running) {
        qemu_cond_wait(&s->q_idle, &s->q_lock);
    }
    qemu_mutex_unlock(&s->q_lock);
    if (locked) {
        bql_lock();
    }
}

static void m2s_start(S5L8930M2ScalerState *s)
{
    M2SJob *job = g_new(M2SJob, 1);

    memcpy(job->regs, s->regs, sizeof(job->regs));
    qemu_mutex_lock(&s->q_lock);
    g_queue_push_tail(s->q, job);
    qemu_cond_signal(&s->q_work);
    qemu_mutex_unlock(&s->q_lock);
}

static uint64_t m2s_read(void *opaque, hwaddr offset, unsigned size)
{
    S5L8930M2ScalerState *s = S5L8930_M2SCALER(opaque);

    if (offset == M2S_VERSION && s->version) {
        return s->version;
    }
    return offset < S5L8930_M2SCALER_REG_SIZE ? s->regs[offset / 4] : 0;
}

static void m2s_write(void *opaque, hwaddr offset, uint64_t value, unsigned size)
{
    S5L8930M2ScalerState *s = S5L8930_M2SCALER(opaque);

    if (offset >= S5L8930_M2SCALER_REG_SIZE) {
        qemu_log_mask(LOG_GUEST_ERROR, "s5l8930-m2scaler: write 0x%" HWADDR_PRIx " outside the registers\n",
                      offset);
        return;
    }
    switch (offset) {
    case M2S_CONTROL:
        if (value & M2S_CONTROL_RESET) {
            s->regs[M2S_INT_STATUS / 4] = 0;
            m2s_update_irq(s);
        }
        /* both bits are commands, neither stays set */
        s->regs[offset / 4] = value & ~(uint64_t)(M2S_CONTROL_START | M2S_CONTROL_RESET);
        if (value & M2S_CONTROL_START) {
            /* the job sees the flags written with its start bit */
            s->regs[offset / 4] = value & ~(uint64_t)M2S_CONTROL_RESET;
            m2s_start(s);
            s->regs[offset / 4] &= ~M2S_CONTROL_START;
        }
        break;
    case M2S_INT_STATUS:
        s->regs[offset / 4] &= ~value;
        m2s_update_irq(s);
        break;
    default:
        s->regs[offset / 4] = value;
        break;
    }
}

static const MemoryRegionOps m2s_ops = {
    .read = m2s_read,
    .write = m2s_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    /* the reset polls read single bytes of the control words (ldrb at 0x80a61b80) */
    .valid = {
        .min_access_size = 1,
        .max_access_size = 4,
    },
    .impl = {
        .min_access_size = 4,
        .max_access_size = 4,
    },
};

static void m2s_reset_hold(Object *obj, ResetType type)
{
    S5L8930M2ScalerState *s = S5L8930_M2SCALER(obj);

    /* queued jobs finish first, and their completion is dropped with the rest of the state */
    m2s_drain(s);
    if (s->done_bh) {
        qemu_bh_cancel(s->done_bh);
    }
    s->q_done = s->q_skipped = 0;
    memset(s->regs, 0, sizeof(s->regs));
}

static void m2s_reset_exit(Object *obj, ResetType type)
{
    m2s_update_irq(S5L8930_M2SCALER(obj));
}

static void m2s_init(Object *obj)
{
    S5L8930M2ScalerState *s = S5L8930_M2SCALER(obj);

    memory_region_init_io(&s->iomem, obj, &m2s_ops, s, TYPE_S5L8930_M2SCALER, S5L8930_M2SCALER_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->iomem);
    sysbus_init_irq(SYS_BUS_DEVICE(obj), &s->irq);
    object_property_add_uint32_ptr(obj, "jobs", &s->jobs, OBJ_PROP_FLAG_READ);
    object_property_add_uint32_ptr(obj, "jobs-skipped", &s->jobs_skipped, OBJ_PROP_FLAG_READ);
}

static void m2s_realize(DeviceState *dev, Error **errp)
{
    S5L8930M2ScalerState *s = S5L8930_M2SCALER(dev);

    qemu_mutex_init(&s->q_lock);
    qemu_cond_init(&s->q_work);
    qemu_cond_init(&s->q_idle);
    s->q = g_queue_new();
    s->done_bh = qemu_bh_new_guarded(m2s_done_bh, s, &dev->mem_reentrancy_guard);
    qemu_thread_create(&s->worker, "m2-scaler", m2s_worker, s, QEMU_THREAD_JOINABLE);
    s->worker_started = true;
}

static void m2s_unrealize(DeviceState *dev)
{
    S5L8930M2ScalerState *s = S5L8930_M2SCALER(dev);

    if (!s->worker_started) {
        return;
    }
    qemu_mutex_lock(&s->q_lock);
    s->q_quit = true;
    qemu_cond_signal(&s->q_work);
    qemu_mutex_unlock(&s->q_lock);
    qemu_thread_join(&s->worker);
    s->worker_started = false;
    g_clear_pointer(&s->done_bh, qemu_bh_delete);
    g_queue_free_full(s->q, g_free);
    s->q = NULL;
    qemu_cond_destroy(&s->q_work);
    qemu_cond_destroy(&s->q_idle);
    qemu_mutex_destroy(&s->q_lock);
}

/* a snapshot holds no queue, so every started job is complete in guest memory before the state is taken */
static int m2s_pre_save(void *opaque)
{
    S5L8930M2ScalerState *s = opaque;

    m2s_drain(s);
    m2s_done_bh(s);
    return 0;
}

static const VMStateDescription m2s_vmstate = {
    .name = TYPE_S5L8930_M2SCALER,
    .version_id = 1,
    .minimum_version_id = 1,
    .pre_save = m2s_pre_save,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32_ARRAY(regs, S5L8930M2ScalerState, S5L8930_M2SCALER_REGS),
        VMSTATE_UINT32(jobs, S5L8930M2ScalerState),
        VMSTATE_UINT32(jobs_skipped, S5L8930M2ScalerState),
        VMSTATE_END_OF_LIST()
    },
};

static const Property m2s_properties[] = {
    DEFINE_PROP_LINK("dart", S5L8930M2ScalerState, dart, TYPE_S5L8930_DART, S5L8930DartState *),
    DEFINE_PROP_UINT32("dart-sid", S5L8930M2ScalerState, dart_sid, 0),
    DEFINE_PROP_UINT32("version", S5L8930M2ScalerState, version, 0),
};

static void m2s_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    ResettableClass *rc = RESETTABLE_CLASS(klass);

    rc->phases.hold = m2s_reset_hold;
    rc->phases.exit = m2s_reset_exit;
    dc->realize = m2s_realize;
    dc->unrealize = m2s_unrealize;
    dc->vmsd = &m2s_vmstate;
    dc->user_creatable = false;
    device_class_set_props(dc, m2s_properties);
}

static const TypeInfo m2s_info = {
    .name = TYPE_S5L8930_M2SCALER,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(S5L8930M2ScalerState),
    .instance_init = m2s_init,
    .class_init = m2s_class_init,
};

static void m2s_register_types(void)
{
    type_register_static(&m2s_info);
}

type_init(m2s_register_types)
