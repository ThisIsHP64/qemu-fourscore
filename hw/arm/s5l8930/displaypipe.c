/*
 * fourscore s5l8930 display pipe (clcd) scanout
 *
 * the display pipe composites up to two windows from dram onto the 640x960
 * panel. per window registers, as programmed by iboot and by openiboot's
 * plat-a4/clcd.c createWindow():
 *   +0x40 control: bit 0 linear (clear for a tiled surface), bits 11:8 format
 *         (0 xrgb8888, 4 rgb565)
 *   +0x44 framebuffer device address
 *   +0x48 linear: bytes per row; tiled: bytes per 16 row band (low 6 bits are flags)
 *   +0x50 start corner: x << 16 | y
 *   +0x60 end corner (exclusive): x << 16 | y
 * the corners are 11 bit fields and the ios driver (kernel 0x808982b8) takes
 * the window size as end minus start; openiboot leaves the start at zero, so
 * there the end reads as a size. window a lives at 0x4000 and window b at
 * 0x5000; iboot leaves its framebuffer in window b, and AppleCLCD derives the
 * panel size it reports to userland from that window. window b sits above
 * window a: coreanimation puts a full screen gl layer (a game) in window a and
 * the ui above it (a counter, buttons) in window b, premultiplied and clear
 * elsewhere, so a window over anything drawn beneath blends by its alpha while
 * the lowest one is opaque (its alpha byte is not meaningful then). everything
 * else (timing, blend registers and underrun colour) is stored but does not
 * affect the emulated panel.
 * a window is drawn only while its bit in the layer enable register (0x1038) is
 * set; the control register has no enable of its own. the ios swap code
 * (kernel 0x80894bd6) writes control = !surface tiled | format and stride =
 * bytes per row << 4 for tiled surfaces, which is what the gpu renders to. the panel is composed from
 * guest memory at every vertical blank while a display listens (see dp_present), and only rows that
 * changed reach the display. window addresses are device addresses of the
 * clcd stream of dart2, so scanout reads translate page by page through it.
 *
 * video plays through a third, yuv plane in the 0x3000 block (seen live while the movie player swaps
 * decoded frames; nothing reaches the m2 scaler): nv12 luma and chroma device addresses, their row
 * pitches, the source size, the destination size and corner, and a yuv to rgb matrix the driver fills
 * in. the plane sits under the windows, which then blend over it by their alpha so the player's
 * controls float above the picture.
 *
 * the s5l8950 (iphone 5) kept this pipe and its command fifo. with the "s5l8950" property set the model follows
 * what its ios 7.0.6 driver does differently (AppleH5PDisplayPipe and AppleH5PCLCD, kernel addresses):
 *   +0x4c and +0x50 window: origin and size of what is shown of the source surface, x << 16 | y (0x80bb47fa)
 *   +0x54 and +0x58 window: corner and size on the panel, 11 bit fields (0x80bb4858)
 *   +0x60 and +0x70 window: corners inside the surface, 14 bit fields. at the handoff the driver takes the panel
 *         size from them (0x80bb0cbc)
 *   +0x88 and +0x8c window: source to panel scale, 1.0 is 0x100000
 *   +0x90 window: bit 0 sends the window through the pipe's own mmu (0x80bb4a78); no dart is involved
 *   +0x98 window: physical addresses of 64 page tables, 4 mb of surface each (0x80bb3b76). a table is 1024 words,
 *         the page address in bits 31:12 and bit 0 set when it is valid (0x80bb3d58). the first entry is the page
 *         that the surface address lies in
 *   +0x3020 video plane: three signed 10 bit offsets, then the matrix at 0x302c. the size of the chroma source is at
 *         0x3098. luma and chroma each have their own mmu enable, 0x3d58 and 0x3d5c, and 32 page tables, 0x3d70
 *         and 0x3df0. bit 10 of 0x1038 enables the plane (0x80bb4602), whose surface may well lie at address 0
 * its clcd has an interrupt line and a mask of its own, at 0x64, beside the pipe's at 0x1028. the driver panics on a
 * pipe interrupt that it did not enable (0x80bb1b70).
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
#include "qemu/timer.h"
#include "hw/core/cpu.h"
#include "target/arm/cpu.h"
#include "system/address-spaces.h"
#include "ui/pixel_ops.h"
#include "hw/arm/s5l8930/displaypipe.h"

#define WIN_BASE(n)     (0x4000 + (n) * 0x1000)
#define WIN_CTRL        0x40
#define WIN_ADDR        0x44
#define WIN_STRIDE      0x48
#define WIN_START       0x50
#define WIN_END         0x60
#define WIN_COORD_MASK  0x7ff
/* the window iboot hands over with its framebuffer */
#define WIN_BOOT        1
#define WIN_LINEAR      (1u << 0)
/* s5l8950 only, see the top of the file */
#define A6_WIN_ORIGIN       0x4c
#define A6_WIN_POSITION     0x54
#define A6_WIN_SIZE         0x58
#define A6_WIN_PLACE_MASK   0x07ff07ff
#define A6_WIN_START        0x60
#define A6_WIN_END          0x70
#define A6_WIN_COORD_MASK   0x3fff
#define A6_WIN_SCALE_X      0x88
#define A6_WIN_SCALE_Y      0x8c
#define A6_WIN_SCALE_ONE    0x100000
#define A6_WIN_MMU          0x90
#define A6_WIN_MMU_ON       (1u << 0)
#define A6_WIN_TABLES       0x98
#define A6_WIN_NUM_TABLES   64
#define A6_WIN_FLIP_Y       (1u << 1)
#define A6_WIN_BOOT         0
#define A6_TABLE_SHIFT      22
#define A6_TABLE_ENTRIES    1024
#define A6_PAGE_SHIFT       12
#define A6_PTE_VALID        (1u << 0)
/* stand for the video plane's surfaces where a window number is expected */
#define VIDEO_PLANE         (-1)
#define VIDEO_CHROMA        (-2)
/*
 * tiled surfaces are 4 kb tiles of 16 rows of 256 bytes laid side by side, so a 16 row band of the
 * surface is (bytes per row / 256) tiles; the driver demands bytes per row aligned to 256, height to
 * 16 rows and base to 4 kb. the order inside a tile is taken as row major
 */
#define TILE_ROW_BYTES  256
#define TILE_ROWS       16
#define TILE_BYTES      (TILE_ROW_BYTES * TILE_ROWS)
#define WIN_FMT_SHIFT   8
#define WIN_FMT_MASK    0xf
#define WIN_FMT_XRGB    0
#define WIN_FMT_RGB565  4
#define NUM_WINDOWS     2

/*
 * the yuv plane. 0x3020 holds signed byte offsets added to y, cb, cr before the matrix (y in bits
 * 31:24, then cb, cr), 0x3024 to 0x3044 the 3x3 matrix by output row (r, g, b) and input column
 * (y, cb, cr) as signed 4.12 fixed point. sizes are width << 16 | height, the corner x << 16 | y.
 * pitches keep flags in their low 6 bits like the window strides. the driver clears the plane's
 * addresses when the movie stops, so a zero luma address is the plane switched off
 */
#define VID_OFFSETS     0x3020
#define VID_MATRIX      0x3024
#define VID_CTRL        0x3070
#define VID_CTRL_ON     (1u << 0)
#define VID_LUMA        0x307c
#define VID_CHROMA      0x3080
#define VID_LUMA_PITCH  0x3088
#define VID_CHROMA_PITCH 0x308c
#define VID_SRC_SIZE    0x3094
#define VID_DST_SIZE    0x309c
#define VID_DST_CORNER  0x30a0
#define A6_VID_MATRIX       0x302c
#define A6_VID_LUMA_MMU     0x3d58
#define A6_VID_CHROMA_MMU   0x3d5c
#define A6_VID_LUMA_TABLES  0x3d70
#define A6_VID_CHROMA_TABLES 0x3df0
#define A6_VID_NUM_TABLES   32
#define VID_PITCH_MASK  (~0x3fu)
#define VID_W(v)        (((v) >> 16) & 0xfff)
#define VID_H(v)        ((v) & 0xfff)
/* the widest source the decoder produces (its largest row stride) */
#define VID_MAX_WIDTH   4096
/*
 * layer enables: bit 8 is window a and bit 9 window b; every swap rewrites them. when AppleCLCD
 * adopts a running display (kernel 0x808980a0) it reads the panel size from the first window
 * enabled here, so a handoff without the bit leaves the size it reports to userland at 0x0
 */
#define DP_LAYER_ENABLE 0x1038
#define DP_LAYER_WIN(n) (1u << (8 + (n)))
#define A6_LAYER_VIDEO  (1u << 10)

/* guest accesses are visible with -d unimp, with the pc of the driver code that made them */
static void dp_trace(const char *block, bool is_write, hwaddr offset, uint64_t value)
{
    if (!qemu_loglevel_mask(LOG_UNIMP) || !current_cpu) {
        return;
    }
    qemu_log_mask(LOG_UNIMP, "%s: %s32 0x%05" HWADDR_PRIx " = 0x%08" PRIx64 " pc 0x%08x\n", block,
                  is_write ? "write" : "read", offset, value, ARM_CPU(current_cpu)->env.regs[15]);
}

static uint32_t dp_reg(S5L8930DisplayPipeState *s, hwaddr off)
{
    return s->regs[off / 4];
}

/* the corners of window n on the panel */
static uint32_t dp_start(S5L8930DisplayPipeState *s, int n)
{
    return s->s5l8950 ? dp_reg(s, WIN_BASE(n) + A6_WIN_POSITION) & A6_WIN_PLACE_MASK :
                        dp_reg(s, WIN_BASE(n) + WIN_START);
}

static uint32_t dp_end(S5L8930DisplayPipeState *s, int n)
{
    /* the sums of two 11 bit fields stay inside their halves */
    return s->s5l8950 ? dp_start(s, n) + (dp_reg(s, WIN_BASE(n) + A6_WIN_SIZE) & A6_WIN_PLACE_MASK) :
                        dp_reg(s, WIN_BASE(n) + WIN_END);
}

static uint32_t dp_coord_x(S5L8930DisplayPipeState *s, uint32_t v)
{
    return (v >> 16) & (s->s5l8950 ? A6_WIN_COORD_MASK : WIN_COORD_MASK);
}

static uint32_t dp_coord_y(S5L8930DisplayPipeState *s, uint32_t v)
{
    return v & (s->s5l8950 ? A6_WIN_COORD_MASK : WIN_COORD_MASK);
}

static bool dp_in_dram(S5L8930DisplayPipeState *s, hwaddr pa, uint64_t len)
{
    uint64_t size = memory_region_size(s->dram);

    return pa >= s->dram->addr && len <= size && pa - s->dram->addr <= size - len;
}

/* the s5l8950's own mmu. the guest writes the tables and their addresses, so only dram is ever followed */
static bool dp_a6_translate(S5L8930DisplayPipeState *s, int n, uint32_t dva, hwaddr *pa)
{
    uint32_t num_tables, slot, table, pte;
    hwaddr mmu, tables, surface;
    MemTxResult res;

    if (n == VIDEO_PLANE || n == VIDEO_CHROMA) {
        mmu = n == VIDEO_PLANE ? A6_VID_LUMA_MMU : A6_VID_CHROMA_MMU;
        tables = n == VIDEO_PLANE ? A6_VID_LUMA_TABLES : A6_VID_CHROMA_TABLES;
        surface = n == VIDEO_PLANE ? VID_LUMA : VID_CHROMA;
        num_tables = A6_VID_NUM_TABLES;
    } else {
        mmu = WIN_BASE(n) + A6_WIN_MMU;
        tables = WIN_BASE(n) + A6_WIN_TABLES;
        surface = WIN_BASE(n) + WIN_ADDR;
        num_tables = A6_WIN_NUM_TABLES;
    }
    if (!(dp_reg(s, mmu) & A6_WIN_MMU_ON)) {
        *pa = dva;
        return dp_in_dram(s, dva & ~(S5L8930_DART_PAGE_SIZE - 1), S5L8930_DART_PAGE_SIZE);
    }
    /* the driver's first entry is the page the surface starts in, not page 0 (0x80bb3cda) */
    dva -= dp_reg(s, surface) & ~(S5L8930_DART_PAGE_SIZE - 1);
    slot = dva >> A6_TABLE_SHIFT;
    if (slot >= num_tables) {
        return false;
    }
    table = dp_reg(s, tables + 4 * slot) & ~3u;
    if (!dp_in_dram(s, table, A6_TABLE_ENTRIES * 4)) {
        return false;
    }
    pte = address_space_ldl_le(&address_space_memory,
                               table + 4 * ((dva >> A6_PAGE_SHIFT) & (A6_TABLE_ENTRIES - 1)),
                               MEMTXATTRS_UNSPECIFIED, &res);
    if (res != MEMTX_OK || !(pte & A6_PTE_VALID)) {
        return false;
    }
    *pa = (pte & ~(S5L8930_DART_PAGE_SIZE - 1)) | (dva & (S5L8930_DART_PAGE_SIZE - 1));
    return dp_in_dram(s, *pa & ~(hwaddr)(S5L8930_DART_PAGE_SIZE - 1), S5L8930_DART_PAGE_SIZE);
}

/* physical address behind a device address of window n or a video surface; false when nothing is mapped there */
static bool dp_translate(S5L8930DisplayPipeState *s, int n, uint32_t dva, hwaddr *pa)
{
    if (s->s5l8950) {
        return dp_a6_translate(s, n, dva, pa);
    }
    *pa = dva;
    return !s->dart || s5l8930_dart_translate(s->dart, s->dart_sid, dva, pa);
}

/* reads a run of scanout bytes at a device address, splitting it where pages end */
static bool dp_dma_read(S5L8930DisplayPipeState *s, int n, uint32_t dva, uint8_t *buf, uint32_t len)
{
    while (len) {
        uint32_t chunk = MIN(len, S5L8930_DART_PAGE_SIZE - (dva & (S5L8930_DART_PAGE_SIZE - 1)));
        hwaddr pa;

        if (!dp_translate(s, n, dva, &pa)) {
            return false;
        }
        if (address_space_read(&address_space_memory, pa, MEMTXATTRS_UNSPECIFIED, buf, chunk) != MEMTX_OK) {
            return false;
        }
        dva += chunk;
        buf += chunk;
        len -= chunk;
    }
    return true;
}

/*
 * reads the first len bytes of window row y. stride is the linear row pitch or, for a tiled window,
 * the pitch of a 16 row band
 */
static bool dp_read_row(S5L8930DisplayPipeState *s, int n, uint32_t addr, uint32_t stride, bool tiled,
                        uint32_t y, uint8_t *buf, uint32_t len)
{
    uint32_t row;

    if (!tiled) {
        return dp_dma_read(s, n, addr + y * stride, buf, len);
    }
    row = addr + (y / TILE_ROWS) * stride + (y % TILE_ROWS) * TILE_ROW_BYTES;
    for (uint32_t off = 0; off < len; off += TILE_ROW_BYTES) {
        if (!dp_dma_read(s, n, row + (off / TILE_ROW_BYTES) * TILE_BYTES, buf + off,
                         MIN(TILE_ROW_BYTES, len - off))) {
            return false;
        }
    }
    return true;
}

/* bytes of one 16 row band that hold the first len bytes of each of its rows */
static uint32_t dp_band_bytes(uint32_t len)
{
    return DIV_ROUND_UP(len, TILE_ROW_BYTES) * TILE_BYTES;
}

/*
 * fetches the leading tiles of band b of a tiled window into s->band in one read (split only where
 * pages end), instead of one read per 256 byte tile row
 */
static bool dp_read_band(S5L8930DisplayPipeState *s, int n, uint32_t addr, uint32_t stride, uint32_t b,
                         uint32_t len)
{
    return dp_dma_read(s, n, addr + b * stride, s->band, dp_band_bytes(len));
}

/* gathers row r of the fetched band into the row scratch buffer */
static const uint8_t *dp_band_row(S5L8930DisplayPipeState *s, uint32_t r, uint32_t len)
{
    for (uint32_t off = 0; off < len; off += TILE_ROW_BYTES) {
        memcpy(s->scratch + off, s->band + (off / TILE_ROW_BYTES) * TILE_BYTES + r * TILE_ROW_BYTES,
               MIN(TILE_ROW_BYTES, len - off));
    }
    return s->scratch;
}

static inline uint8_t dp_clamp8(int v)
{
    return v < 0 ? 0 : v > 255 ? 255 : v;
}

/* the source position of output sample i, sample centres aligned: the index << 8 | the next one's weight */
static uint32_t dp_video_sample(uint32_t i, uint32_t src, uint32_t dst)
{
    int64_t f = ((int64_t)(2 * i + 1) * src << 16) / (2 * dst) - 0x8000;

    if (f < 0) {
        return 0;
    }
    return MIN((uint32_t)(f >> 16), src - 1) << 8 | (uint32_t)(f & 0xffff) >> 8;
}

static bool dp_video_on(S5L8930DisplayPipeState *s)
{
    if (!(dp_reg(s, VID_CTRL) & VID_CTRL_ON)) {
        return false;
    }
    return s->s5l8950 ? (dp_reg(s, DP_LAYER_ENABLE) & A6_LAYER_VIDEO) != 0
                      : dp_reg(s, VID_LUMA) && dp_reg(s, VID_CHROMA);
}

/*
 * draws the yuv plane into the composed panel (rows of stride bytes); false when it is
 * off. luma is filtered bilinearly to the destination size, chroma taken from the nearest sample
 */
static bool dp_draw_video(S5L8930DisplayPipeState *s, uint8_t *panel, int dst_stride)
{
    uint32_t luma = dp_reg(s, VID_LUMA), chroma = dp_reg(s, VID_CHROMA);
    uint32_t lpitch = dp_reg(s, VID_LUMA_PITCH) & VID_PITCH_MASK;
    uint32_t cpitch = dp_reg(s, VID_CHROMA_PITCH) & VID_PITCH_MASK;
    uint32_t sw = VID_W(dp_reg(s, VID_SRC_SIZE)), sh = VID_H(dp_reg(s, VID_SRC_SIZE));
    uint32_t dw = VID_W(dp_reg(s, VID_DST_SIZE)), dh = VID_H(dp_reg(s, VID_DST_SIZE));
    uint32_t dx = VID_W(dp_reg(s, VID_DST_CORNER)), dy = VID_H(dp_reg(s, VID_DST_CORNER));
    uint32_t offsets = dp_reg(s, VID_OFFSETS);
    int off[3] = { (int8_t)(offsets >> 24), (int8_t)(offsets >> 16), (int8_t)(offsets >> 8) };
    int m[9];
    g_autofree uint32_t *xmap = NULL;
    g_autofree uint8_t *src = NULL;
    g_autofree uint16_t *across = NULL;
    g_autofree int16_t *colour = NULL;
    uint16_t *row[2];
    uint32_t have[2] = { UINT32_MAX, UINT32_MAX }, have_c = UINT32_MAX;
    uint32_t full_w = dw, full_h = dh;

    if (!dp_video_on(s) || !sw || !sh || !dw || !dh || sw > VID_MAX_WIDTH || lpitch < sw || cpitch < (sw & ~1u)) {
        return false;
    }
    for (int i = 0; i < 9; i++) {
        m[i] = (int16_t)dp_reg(s, (s->s5l8950 ? A6_VID_MATRIX : VID_MATRIX) + 4 * i);
    }
    for (int i = 0; s->s5l8950 && i < 3; i++) {
        off[i] = sextract32(dp_reg(s, VID_OFFSETS + 4 * i), 0, 10) / 4;
    }
    dw = MIN(dw, s->panel_width - MIN(dx, s->panel_width));
    dh = MIN(dh, s->panel_height - MIN(dy, s->panel_height));
    if (!dw || !dh) {
        return true;
    }
    /* source column and weight of every output column, so that a source row is resized across only once */
    xmap = g_new(uint32_t, dw);
    for (uint32_t x = 0; x < dw; x++) {
        xmap[x] = dp_video_sample(x, sw, full_w);
    }
    src = g_malloc(VID_MAX_WIDTH);
    across = g_new(uint16_t, 2 * dw);
    colour = g_new(int16_t, 2 * dw);
    row[0] = across;
    row[1] = across + dw;
    for (uint32_t y = 0; y < dh; y++) {
        uint32_t ymap = dp_video_sample(y, sh, full_h), y0 = ymap >> 8, wy = ymap & 0xff;
        uint32_t want[2] = { y0, MIN(y0 + 1, sh - 1) };
        uint32_t cy = MIN(y0 + (wy >= 128), sh - 1) / 2;
        uint32_t *out = (uint32_t *)(panel + (dy + y) * dst_stride) + dx;

        if (have[0] != want[0] && have[1] == want[0]) {
            uint16_t *t = row[0];

            row[0] = row[1];
            row[1] = t;
            have[0] = have[1];
            have[1] = UINT32_MAX;
        }
        for (int k = 0; k < 2; k++) {
            if (have[k] == want[k]) {
                continue;
            }
            if (!dp_dma_read(s, VIDEO_PLANE, luma + want[k] * lpitch, src, sw)) {
                goto unreadable;
            }
            for (uint32_t x = 0; x < dw; x++) {
                uint32_t x0 = xmap[x] >> 8, wx = xmap[x] & 0xff;

                row[k][x] = src[x0] * (256 - wx) + src[MIN(x0 + 1, sw - 1)] * wx;
            }
            have[k] = want[k];
        }
        if (cy != have_c) {
            if (!dp_dma_read(s, VIDEO_CHROMA, chroma + cy * cpitch, src, sw & ~1u)) {
                goto unreadable;
            }
            for (uint32_t x = 0; x < dw; x++) {
                uint32_t cx = MIN((xmap[x] >> 8) + ((xmap[x] & 0xff) >= 128), sw - 1) & ~1u;

                colour[2 * x] = src[cx] + off[1];
                colour[2 * x + 1] = src[cx + 1] + off[2];
            }
            have_c = cy;
        }
        for (uint32_t x = 0; x < dw; x++) {
            int yy = (int)((row[0][x] * (256 - wy) + row[1][x] * wy + (1u << 15)) >> 16) + off[0];
            int cb = colour[2 * x], cr = colour[2 * x + 1];

            out[x] = rgb_to_pixel32(dp_clamp8((m[0] * yy + m[1] * cb + m[2] * cr + 0x800) >> 12),
                                    dp_clamp8((m[3] * yy + m[4] * cb + m[5] * cr + 0x800) >> 12),
                                    dp_clamp8((m[6] * yy + m[7] * cb + m[8] * cr + 0x800) >> 12));
        }
    }
    return true;

unreadable:
    qemu_log_mask(LOG_GUEST_ERROR, "s5l8930-displaypipe: video plane 0x%08x / 0x%08x unreadable\n", luma,
                  chroma);
    return true;
}

/* what an enabled window shows: the source, its pitch, and the panel area it covers */
typedef struct WindowView {
    uint32_t addr, stride;
    uint32_t x, y, w, h;
    unsigned bpp;
    bool tiled;
} WindowView;

/*
 * moves the view to the window's origin inside its surface and reports what the s5l8950 can do to a window
 * and this model cannot yet
 */
static void dp_a6_apply_source(S5L8930DisplayPipeState *s, int n, WindowView *v)
{
    hwaddr base = WIN_BASE(n);
    uint32_t origin = dp_reg(s, base + A6_WIN_ORIGIN);
    uint32_t ox = origin >> 16, oy = origin & 0xffff;
    uint32_t sx = dp_reg(s, base + A6_WIN_SCALE_X), sy = dp_reg(s, base + A6_WIN_SCALE_Y);

    if (v->tiled) {
        if (ox || oy % TILE_ROWS) {
            qemu_log_mask(LOG_UNIMP, "s5l8930-displaypipe: window %d tiled origin %u,%u\n", n, ox, oy);
        }
        v->addr += oy / TILE_ROWS * v->stride;
    } else {
        v->addr += oy * v->stride + ox * v->bpp;
    }
    if ((sx && sx != A6_WIN_SCALE_ONE) || (sy && sy != A6_WIN_SCALE_ONE)) {
        qemu_log_mask(LOG_UNIMP, "s5l8930-displaypipe: window %d scaled by 0x%x, 0x%x\n", n, sx, sy);
    }
    if (dp_reg(s, base + WIN_CTRL) & A6_WIN_FLIP_Y) {
        qemu_log_mask(LOG_UNIMP, "s5l8930-displaypipe: window %d is flipped\n", n);
    }
}

/* false when the window is off, empty, or in a format the model does not know */
static bool dp_window_view(S5L8930DisplayPipeState *s, int n, WindowView *v)
{
    hwaddr base = WIN_BASE(n);
    uint32_t ctrl = dp_reg(s, base + WIN_CTRL);
    uint32_t fmt = (ctrl >> WIN_FMT_SHIFT) & WIN_FMT_MASK;
    uint32_t start = dp_start(s, n), end = dp_end(s, n);
    uint32_t x1 = MIN(dp_coord_x(s, end), s->panel_width), y1 = MIN(dp_coord_y(s, end), s->panel_height);

    v->x = dp_coord_x(s, start);
    v->y = dp_coord_y(s, start);
    if (!(dp_reg(s, DP_LAYER_ENABLE) & DP_LAYER_WIN(n)) || x1 <= v->x || y1 <= v->y) {
        return false;
    }
    if (fmt != WIN_FMT_XRGB && fmt != WIN_FMT_RGB565) {
        qemu_log_mask(LOG_UNIMP, "s5l8930-displaypipe: window %d format %u\n", n, fmt);
        return false;
    }
    v->w = x1 - v->x;
    v->h = y1 - v->y;
    v->bpp = fmt == WIN_FMT_RGB565 ? 2 : 4;
    v->tiled = !(ctrl & WIN_LINEAR);
    v->addr = dp_reg(s, base + WIN_ADDR);
    /* a pitch too small for the row would make rows overlap; read them as packed instead */
    v->stride = MAX(dp_reg(s, base + WIN_STRIDE) & ~0x3fu,
                    v->tiled ? dp_band_bytes(v->w * v->bpp) : v->w * v->bpp);
    if (s->s5l8950) {
        dp_a6_apply_source(s, n, v);
    }
    return true;
}

/* saturates the two sums of 8 bit values in the halves of v */
static inline uint32_t dp_saturate2(uint32_t v)
{
    uint32_t over = v & 0x01000100;

    return (v | (over - (over >> 8))) & 0x00ff00ff;
}

/*
 * p, premultiplied by its alpha, over the pixel under it: p + (under * (255 - alpha) + 127) / 255 in every colour.
 * this runs for each pixel of each frame and sound waits for it, so it takes two colours at a time and divides by
 * 255 with the exact (v + 1 + (v >> 8)) >> 8
 */
static inline uint32_t dp_blend(uint32_t p, uint32_t under)
{
    uint32_t through = 255 - (p >> 24);
    uint32_t rb = (under & 0x00ff00ff) * through + 0x007f007f;
    uint32_t g = ((under >> 8) & 0xff) * through + 0x7f;

    rb = ((rb + 0x00010001 + ((rb >> 8) & 0x00ff00ff)) >> 8) & 0x00ff00ff;
    g = (g + 1 + (g >> 8)) >> 8;
    rb = dp_saturate2(rb + (p & 0x00ff00ff));
    g = dp_saturate2(g + ((p >> 8) & 0xff));
    return rb | g << 8;
}

/*
 * draws window n into the composed panel (rows of dst_stride bytes). with blend set (the video plane
 * or a lower window is beneath) its premultiplied alpha lets that picture through. false if it is off
 */
static bool dp_draw_window(S5L8930DisplayPipeState *s, int n, uint8_t *panel, int dst_stride, bool blend)
{
    WindowView v;
    uint32_t band_rows = 0, band_y = UINT32_MAX;
    uint32_t addr, stride, w, h;
    unsigned bpp;
    bool tiled;
    uint8_t *dst;

    if (!dp_window_view(s, n, &v)) {
        return false;
    }
    addr = v.addr;
    stride = v.stride;
    w = v.w;
    h = v.h;
    bpp = v.bpp;
    tiled = v.tiled;
    /* the source rows start at the window's own origin; only the panel position moves */
    dst = panel + v.y * dst_stride + v.x * 4;
    for (uint32_t y = 0; y < h; y++) {
        uint32_t *out = (uint32_t *)(dst + y * dst_stride);
        const uint8_t *src = s->scratch;

        if (tiled && y / TILE_ROWS != band_y) {
            /* a band that cannot be fetched whole (unmapped tail) falls back to row by row reads */
            band_y = y / TILE_ROWS;
            band_rows = dp_read_band(s, n, addr, stride, band_y, w * bpp) ? TILE_ROWS : 0;
        }
        if (band_rows) {
            src = dp_band_row(s, y % TILE_ROWS, w * bpp);
        } else if (!dp_read_row(s, n, addr, stride, tiled, y, s->scratch, w * bpp)) {
            qemu_log_mask(LOG_GUEST_ERROR, "s5l8930-displaypipe: window %d row %u of 0x%08x unreadable\n",
                          n, y, addr);
            return true;
        }
        if (bpp == 4 && blend) {
            for (uint32_t x = 0; x < w; x++) {
                uint32_t p = ldl_le_p(src + 4 * x);

                /* most of a window is clear or opaque */
                if (p >> 24 == 255) {
                    out[x] = p & 0xffffff;
                } else if (p) {
                    out[x] = dp_blend(p, out[x]);
                }
            }
        } else if (bpp == 4) {
            memcpy(out, src, w * 4);
        } else {
            for (uint32_t x = 0; x < w; x++) {
                uint16_t p = lduw_le_p(src + 2 * x);
                uint8_t r = (p >> 11) << 3, g = ((p >> 5) & 0x3f) << 2, b = (p & 0x1f) << 3;

                out[x] = rgb_to_pixel32(r, g, b);
            }
        }
    }
    return true;
}

/* the device frame never changes, so it is copied only into a new surface or after an invalidate */
static void dp_draw_frame(S5L8930DisplayPipeState *s, DisplaySurface *ds)
{
    int stride = surface_stride(ds);

    if (!s->frame) {
        return;
    }
    for (int y = 0; y < s->frame_height; y++) {
        memcpy(surface_data(ds) + y * stride, s->frame + (size_t)y * s->frame_width, s->frame_width * 4);
    }
}

/* the console size for the current frame and rotation */
static void dp_out_size(S5L8930DisplayPipeState *s, int *w, int *h)
{
    bool sideways = s->rotation == 90 || s->rotation == 270;

    *w = sideways ? s->frame_height : s->frame_width;
    *h = sideways ? s->frame_width : s->frame_height;
}

/*
 * copies the rect x, y, w, h of the upright picture turned into the console surface and reports
 * the console area it landed on
 */
static void dp_rotate_rect(S5L8930DisplayPipeState *s, DisplaySurface *src, DisplaySurface *dst,
                           int x, int y, int w, int h)
{
    int fw = s->frame_width, fh = s->frame_height;
    int sstride = surface_stride(src) / 4, dstride = surface_stride(dst) / 4;
    const uint32_t *in = (const uint32_t *)surface_data(src);
    uint32_t *out = (uint32_t *)surface_data(dst);

    for (int sy = y; sy < y + h; sy++) {
        const uint32_t *row = in + (size_t)sy * sstride;

        switch (s->rotation) {
        case 90:
            for (int sx = x; sx < x + w; sx++) {
                out[(size_t)sx * dstride + (fh - 1 - sy)] = row[sx];
            }
            break;
        case 180: {
            uint32_t *orow = out + (size_t)(fh - 1 - sy) * dstride + (fw - 1);

            for (int sx = x; sx < x + w; sx++) {
                orow[-sx] = row[sx];
            }
            break;
        }
        default:
            for (int sx = x; sx < x + w; sx++) {
                out[(size_t)(fw - 1 - sx) * dstride + sy] = row[sx];
            }
            break;
        }
    }
    switch (s->rotation) {
    case 90:
        qemu_console_update(s->con, fh - (y + h), x, h, w);
        break;
    case 180:
        qemu_console_update(s->con, fw - (x + w), fh - (y + h), w, h);
        break;
    default:
        qemu_console_update(s->con, y, fw - (x + w), h, w);
        break;
    }
}

/* buckets of present-gaps, in host milliseconds: early, one frame, two frames, longer */
static const int64_t dp_gap_limits[] = { 12, 21, 38 };

static void dp_count_present(S5L8930DisplayPipeState *s)
{
    int64_t now = qemu_clock_get_ms(QEMU_CLOCK_REALTIME);
    unsigned bucket = 0;

    if (s->presents++) {
        while (bucket < ARRAY_SIZE(dp_gap_limits) && now - s->last_present_ms >= dp_gap_limits[bucket]) {
            bucket++;
        }
        s->present_gaps[bucket]++;
    }
    s->last_present_ms = now;
}

/* composes the panel from the video plane and the windows into s->panel */
static void dp_compose_panel(S5L8930DisplayPipeState *s)
{
    int stride = s->panel_width * 4;
    bool under;

    memset(s->panel, 0, (size_t)s->panel_height * stride);
    /* each layer blends over whatever is already drawn beneath it, bottom up */
    under = dp_draw_video(s, (uint8_t *)s->panel, stride);
    for (int n = 0; n < NUM_WINDOWS; n++) {
        under |= dp_draw_window(s, n, (uint8_t *)s->panel, stride, under);
    }
}

/*
 * composes the panel and hands the console only the rows that changed since the last compose, so
 * an unchanged frame neither uploads nor presents. a stale device frame redraws everything
 */
static void dp_present(S5L8930DisplayPipeState *s)
{
    DisplaySurface *ds = qemu_console_surface(s->con);
    DisplaySurface *target;
    int stride, out_w, out_h, first = -1, last = -1;
    int row_bytes = s->panel_width * 4;
    int64_t t0 = g_get_monotonic_time();
    bool full;

    dp_out_size(s, &out_w, &out_h);
    if (surface_width(ds) != out_w || surface_height(ds) != out_h) {
        qemu_console_resize(s->con, out_w, out_h);
        ds = qemu_console_surface(s->con);
        s->frame_stale = true;
    }
    if (s->rotation && (!s->upright || surface_width(s->upright) != s->frame_width ||
                        surface_height(s->upright) != s->frame_height)) {
        if (s->upright) {
            qemu_free_displaysurface(s->upright);
        }
        s->upright = qemu_create_displaysurface(s->frame_width, s->frame_height);
        s->frame_stale = true;
    }
    /* upright pictures are composed straight into the console, turned ones go through the copy */
    target = s->rotation ? s->upright : ds;
    full = s->frame_stale;
    if (full) {
        s->frame_stale = false;
        dp_draw_frame(s, target);
    }
    s->picture_changed = false;
    dp_compose_panel(s);
    stride = surface_stride(target);
    for (int y = 0; y < (int)s->panel_height; y++) {
        uint8_t *dst = surface_data(target) + (s->screen_y + y) * stride + s->screen_x * 4;
        const uint32_t *src = s->panel + (size_t)y * s->panel_width;

        if (full || memcmp(dst, src, row_bytes)) {
            memcpy(dst, src, row_bytes);
            if (first < 0) {
                first = y;
            }
            last = y;
        }
    }
    s->composes++;
    s->compose_us += g_get_monotonic_time() - t0;
    if ((full || first >= 0) && s->panel_notify) {
        s->panel_notify(s->panel_notify_opaque);
    }
    if (full) {
        if (s->rotation) {
            dp_rotate_rect(s, target, ds, 0, 0, s->frame_width, s->frame_height);
        } else {
            qemu_console_update(s->con, 0, 0, s->frame_width, s->frame_height);
        }
    } else if (first >= 0) {
        if (s->rotation) {
            dp_rotate_rect(s, target, ds, s->screen_x, s->screen_y + first, s->panel_width,
                           last - first + 1);
        } else {
            qemu_console_update(s->con, s->screen_x, s->screen_y + first, s->panel_width,
                                last - first + 1);
        }
    } else {
        return;
    }
    dp_count_present(s);
}

/* adds the dram pages behind len bytes at device address dva to the run list; false when untrackable */
static bool dp_add_span(S5L8930DisplayPipeState *s, int n, uint32_t dva, uint64_t len)
{
    hwaddr base = s->dram->addr, size = memory_region_size(s->dram);
    uint64_t end = (uint64_t)dva + len;

    for (uint64_t page = dva & ~(uint64_t)(S5L8930_DART_PAGE_SIZE - 1); page < end;
         page += S5L8930_DART_PAGE_SIZE) {
        hwaddr pa;

        if (page > UINT32_MAX || !dp_translate(s, n, page, &pa)) {
            return false;
        }
        if (pa < base || pa - base >= size) {
            return false;
        }
        pa -= base;
        if (s->n_runs && s->runs[s->n_runs - 1].start + s->runs[s->n_runs - 1].len == pa) {
            s->runs[s->n_runs - 1].len += S5L8930_DART_PAGE_SIZE;
        } else if (s->n_runs == S5L8930_DISPLAYPIPE_MAX_RUNS) {
            return false;
        } else {
            s->runs[s->n_runs].start = pa;
            s->runs[s->n_runs].len = S5L8930_DART_PAGE_SIZE;
            s->n_runs++;
        }
    }
    return true;
}

/* collects the dram runs the next compose reads: every enabled window and the video plane */
static bool dp_collect_runs(S5L8930DisplayPipeState *s)
{
    s->n_runs = 0;
    for (int n = 0; n < NUM_WINDOWS; n++) {
        WindowView v;
        uint64_t len;

        if (!dp_window_view(s, n, &v)) {
            continue;
        }
        len = v.tiled ? (uint64_t)v.stride * DIV_ROUND_UP(v.h, TILE_ROWS)
                      : (uint64_t)v.stride * (v.h - 1) + v.w * v.bpp;
        if (!dp_add_span(s, n, v.addr, len)) {
            return false;
        }
    }
    if (dp_video_on(s)) {
        uint32_t sh = VID_H(dp_reg(s, VID_SRC_SIZE));
        uint64_t lpitch = dp_reg(s, VID_LUMA_PITCH) & VID_PITCH_MASK;
        uint64_t cpitch = dp_reg(s, VID_CHROMA_PITCH) & VID_PITCH_MASK;

        if (!dp_add_span(s, VIDEO_PLANE, dp_reg(s, VID_LUMA), MAX(lpitch, VID_W(dp_reg(s, VID_SRC_SIZE))) * sh) ||
            !dp_add_span(s, VIDEO_CHROMA, dp_reg(s, VID_CHROMA), MAX(cpitch, VID_W(dp_reg(s, VID_SRC_SIZE))) *
                         DIV_ROUND_UP(sh, 2))) {
            return false;
        }
    }
    return true;
}

/*
 * whether the next blank can leave the picture as it is: no picture register written, the scanout on
 * the same pages, and none of them written since the last check. the check clears the write log before
 * the compose reads, so a write racing the compose is seen at the next blank
 */
static bool dp_picture_unchanged(S5L8930DisplayPipeState *s)
{
    typeof(s->runs) old;
    uint32_t old_n = s->n_runs;
    bool same, written = false;

    if (!s->dirty_log) {
        return false;
    }
    memcpy(old, s->runs, sizeof(old));
    if (!dp_collect_runs(s)) {
        s->runs_valid = false;
        return false;
    }
    same = s->runs_valid && old_n == s->n_runs && !memcmp(old, s->runs, s->n_runs * sizeof(s->runs[0]));
    for (uint32_t i = 0; i < s->n_runs; i++) {
        DirtyBitmapSnapshot *snap = memory_region_snapshot_and_clear_dirty(s->dram, s->runs[i].start,
                                                                           s->runs[i].len,
                                                                           DIRTY_MEMORY_VGA);

        written |= memory_region_snapshot_get_dirty(s->dram, snap, s->runs[i].start, s->runs[i].len);
        g_free(snap);
    }
    s->runs_valid = true;
    return same && !written && !s->picture_changed && !s->frame_stale;
}

/* the vertical blank presents while a display shows the console; without one the refresh path does */
static bool dp_vblank_presenting(S5L8930DisplayPipeState *s)
{
    return s->vblank_present && s->vblank_timer && qemu_console_has_listeners(s->con);
}

/*
 * the gui refresh and screendump. while the blank presents, a refresh only redraws what the display
 * lost (expose, resize, rotation, a new frame); before the first blank and without a display it
 * composes every time, so a dump always shows guest memory as it is now
 */
static bool dp_update_display(void *opaque)
{
    S5L8930DisplayPipeState *s = opaque;

    if (!dp_vblank_presenting(s) || !s->presented || s->frame_stale) {
        dp_present(s);
    }
    return true;
}

void s5l8930_displaypipe_set_rotation(S5L8930DisplayPipeState *s, uint32_t degrees)
{
    int w, h;

    s->rotation = degrees % 360 / 90 * 90;
    s->frame_stale = true;
    if (s->con && s->frame_width) {
        /* the window takes its new shape right away instead of at the next refresh */
        dp_out_size(s, &w, &h);
        qemu_console_resize(s->con, w, h);
    }
}

static void dp_invalidate_display(void *opaque)
{
    S5L8930DisplayPipeState *s = opaque;

    s->frame_stale = true;
}

void s5l8930_displaypipe_set_panel_notify(S5L8930DisplayPipeState *s, void (*fn)(void *opaque),
                                          void *opaque)
{
    s->panel_notify = fn;
    s->panel_notify_opaque = opaque;
}

const uint32_t *s5l8930_displaypipe_panel(S5L8930DisplayPipeState *s, uint32_t *rotation)
{
    *rotation = s->rotation;
    return s->panel;
}

static const GraphicHwOps dp_gfx_ops = {
    .gfx_update = dp_update_display,
    .invalidate = dp_invalidate_display,
};

void s5l8930_displaypipe_set_frame(S5L8930DisplayPipeState *s, const uint32_t *pixels, int width,
                                   int height, int screen_x, int screen_y)
{
    assert(width >= (int)s->panel_width && height >= (int)s->panel_height);
    assert(screen_x >= 0 && screen_x + (int)s->panel_width <= width);
    assert(screen_y >= 0 && screen_y + (int)s->panel_height <= height);
    s->frame = pixels;
    s->frame_width = width;
    s->frame_height = height;
    s->screen_x = screen_x;
    s->screen_y = screen_y;
    s->frame_stale = true;
    if (s->con) {
        int w, h;

        dp_out_size(s, &w, &h);
        qemu_console_resize(s->con, w, h);
    }
}

/*
 * the ios driver's isr (kernel 0x80893ad0) reads the pipe status at 0x102c, ands it with the mask it
 * enabled (bit 0 for the panel) and writes the handled bits back to acknowledge them, so the status
 * is write one to clear. bit 0 is the vertical blank.
 */
#define DP_INT_STATUS     0x102c
/* the interrupt lines follow only the status bits set here */
#define DP_INT_MASK       0x1028
#define DP_INT_VBLANK     (1u << 0)

/*
 * the ios driver programs the windows through a command fifo. a packet is a header word (bit 31 set, the
 * word count in bits 25:16 and a sequence token in the low half; kernel 0x808935c0 also sets bit 29 on
 * most swaps but not on the display off packet) followed by that many words, and
 * writing the commit bit makes the pipe execute it at the next vertical blank. the driver finishes a swap when
 * status bit 8 is set and the token register holds the token it put in the header (kernel 0x80897530).
 * the payload is pairs of an opcode word (1 in the high half, a pipe register offset in the low half)
 * and the value to store there, so a swap moves the window and blend registers all at once.
 */
#define DP_FIFO_COMMIT    0x1034
#define DP_FIFO_COMMIT_GO (1u << 3)
#define DP_FIFO_DATA      0x103c
#define DP_FIFO_DONE_TOKEN 0x1048
#define DP_FIFO_HDR       (1u << 31)
#define DP_FIFO_HDR_COUNT(v) (((v) >> 16) & 0x3ff)
#define DP_INT_FIFO_DONE  (1u << 8)
#define DP_FIFO_OP_WRITE  1

/* s5l8950: the driver sets bit 6 to have new timings taken over and waits for it to clear */
#define A6_CLCD_UPDATE     0x2c
#define A6_CLCD_UPDATE_GO  (1u << 6)
/* s5l8950: clcd interrupt mask and write one to clear status. the driver waits for bits 0 and 2 (0x80e60b20) */
#define A6_CLCD_INT_MASK   0x64
#define A6_CLCD_INT_STATUS 0x68
#define A6_CLCD_INT_BLANK  ((1u << 0) | (1u << 2))

static void dp_update_irq(S5L8930DisplayPipeState *s)
{
    /*
     * a masked status bit waits. ios commits its first swap after a boot before it unmasks the blank, and its isr
     * clears every bit when an interrupt comes while masked, so that swap's completion would be lost
     */
    bool level = (s->regs[DP_INT_STATUS / 4] & s->regs[DP_INT_MASK / 4]) != 0;

    if (s->s5l8950) {
        qemu_set_irq(s->irq[0], level);
        qemu_set_irq(s->irq[1], (s->clcd_regs[A6_CLCD_INT_STATUS / 4] &
                                 s->clcd_regs[A6_CLCD_INT_MASK / 4]) != 0);
        return;
    }
    for (int i = 0; i < 2; i++) {
        if (s->vblank_lines & (1u << i)) {
            qemu_set_irq(s->irq[i], level);
        }
    }
}

static void dp_fifo_push(S5L8930DisplayPipeState *s, uint32_t value)
{
    if (!s->fifo_left) {
        if (!(value & DP_FIFO_HDR)) {
            qemu_log_mask(LOG_GUEST_ERROR, "s5l8930-displaypipe: fifo word 0x%08x outside a packet\n", value);
            return;
        }
        s->fifo_left = DP_FIFO_HDR_COUNT(value);
        s->fifo_token = value & 0xffff;
        if ((s->fifo_left & 1) || s->fifo_count + s->fifo_left > S5L8930_DISPLAYPIPE_FIFO_WORDS) {
            /* the words are still counted off so the next header is recognised, but none are kept */
            qemu_log_mask(LOG_GUEST_ERROR, "s5l8930-displaypipe: fifo packet of %u words dropped\n",
                          s->fifo_left);
            s->fifo_count = S5L8930_DISPLAYPIPE_FIFO_WORDS + 1;
        }
        return;
    }
    s->fifo_left--;
    if (s->fifo_count < S5L8930_DISPLAYPIPE_FIFO_WORDS) {
        s->fifo_words[s->fifo_count++] = value;
    }
}

/* runs the pairs uploaded since the last commit; a dropped packet discards the whole batch */
static void dp_fifo_execute(S5L8930DisplayPipeState *s)
{
    if (s->fifo_count <= S5L8930_DISPLAYPIPE_FIFO_WORDS) {
        for (uint32_t i = 0; i + 1 < s->fifo_count; i += 2) {
            uint32_t op = s->fifo_words[i] >> 16;
            uint32_t reg = s->fifo_words[i] & 0xfffc;

            if (op != DP_FIFO_OP_WRITE || reg >= S5L8930_DISPLAYPIPE_SIZE) {
                qemu_log_mask(LOG_GUEST_ERROR, "s5l8930-displaypipe: fifo command 0x%08x ignored\n",
                              s->fifo_words[i]);
                continue;
            }
            s->regs[reg / 4] = s->fifo_words[i + 1];
        }
    }
    s->fifo_count = 0;
    s->picture_changed = true;
}

static uint64_t dp_read(void *opaque, hwaddr offset, unsigned size)
{
    uint32_t v = S5L8930_DISPLAYPIPE(opaque)->regs[offset / 4];

    dp_trace("displaypipe", false, offset, v);
    return v;
}

static void dp_write(void *opaque, hwaddr offset, uint64_t value, unsigned size)
{
    S5L8930DisplayPipeState *s = S5L8930_DISPLAYPIPE(opaque);

    dp_trace("displaypipe", true, offset, value);
    if (offset == DP_INT_STATUS) {
        s->regs[offset / 4] &= ~value;
        dp_update_irq(s);
        return;
    }
    if (offset == DP_FIFO_DATA) {
        dp_fifo_push(s, value);
        return;
    }
    if (offset == DP_FIFO_COMMIT && (value & DP_FIFO_COMMIT_GO)) {
        s->fifo_commit = true;
        return;
    }
    s->regs[offset / 4] = value;
    s->picture_changed = true;
    if (offset == DP_INT_MASK) {
        dp_update_irq(s);
    }
}

static const MemoryRegionOps dp_ops = {
    .read = dp_read,
    .write = dp_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = {
        .min_access_size = 4,
        .max_access_size = 4,
    },
};

/*
 * clcd timing generator (openiboot plat-a4/clcd.c): 0x00 bit 8 is a self clearing
 * reset; 0x50 bit 0 enables scanout and bit 1 reports that scanout has stopped.
 */
#define CLCD_CTRL         0x00
#define CLCD_CTRL_RESET   (1u << 8)
#define CLCD_VIDCON       0x50
#define CLCD_VIDCON_EN    (1u << 0)
#define CLCD_VIDCON_IDLE  (1u << 1)
/* active size iboot programs once the panel runs: (width - 1) << 16 | (height - 1); the ios driver
 * adopts a display that is already scanning out only when this and the enable bit look sane */
#define CLCD_VIDTCON2     0x60

static uint64_t clcd_read(void *opaque, hwaddr offset, unsigned size)
{
    S5L8930DisplayPipeState *s = opaque;
    uint32_t v = s->clcd_regs[offset / 4];

    dp_trace("clcd", false, offset, v);
    switch (offset) {
    case CLCD_CTRL:
        return v & ~CLCD_CTRL_RESET;
    case CLCD_VIDCON:
        return (v & ~CLCD_VIDCON_IDLE) | ((v & CLCD_VIDCON_EN) ? 0 : CLCD_VIDCON_IDLE);
    default:
        return v;
    }
}

static void clcd_write(void *opaque, hwaddr offset, uint64_t value, unsigned size)
{
    S5L8930DisplayPipeState *s = opaque;

    dp_trace("clcd", true, offset, value);
    if (s->s5l8950 && offset == A6_CLCD_UPDATE) {
        value &= ~(uint64_t)A6_CLCD_UPDATE_GO;
    }
    if (s->s5l8950 && offset == A6_CLCD_INT_STATUS) {
        s->clcd_regs[offset / 4] &= ~value;
    } else {
        s->clcd_regs[offset / 4] = value;
    }
    if (s->s5l8950) {
        dp_update_irq(s);
    }
}

static const MemoryRegionOps clcd_ops = {
    .read = clcd_read,
    .write = clcd_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = {
        .min_access_size = 4,
        .max_access_size = 4,
    },
};

static void dp_vblank_tick(void *opaque)
{
    S5L8930DisplayPipeState *s = opaque;
    int64_t period = NANOSECONDS_PER_SECOND / s->vblank_hz, now;

    s->regs[DP_INT_STATUS / 4] |= DP_INT_VBLANK;
    if (s->s5l8950 && (s->clcd_regs[CLCD_VIDCON / 4] & CLCD_VIDCON_EN)) {
        s->clcd_regs[A6_CLCD_INT_STATUS / 4] |= A6_CLCD_INT_BLANK;
    }
    if (s->fifo_commit) {
        /* the packet latches on the blank, so completion shows up together with the blank bit: the ios isr
         * acknowledges only the bit it enabled and leaves this one for its work handler to read */
        s->fifo_commit = false;
        dp_fifo_execute(s);
        s->regs[DP_FIFO_DONE_TOKEN / 4] = s->fifo_token;
        s->regs[DP_INT_STATUS / 4] |= DP_INT_FIFO_DONE;
    }
    dp_update_irq(s);
    /* the swap latched above reaches the display in the same blank, as on the panel */
    if (dp_vblank_presenting(s)) {
        if (s->presented && dp_picture_unchanged(s)) {
            s->compose_skips++;
        } else {
            dp_present(s);
            s->presented = true;
        }
    }
    qemu_irq_pulse(s->vblank_out);
    /*
     * counted from this blank's due time, since the work above and the wait for the timer would otherwise stretch every
     * period. after a pause the blanks missed are dropped
     */
    s->vblank_due += period;
    now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    if (s->vblank_due <= now) {
        s->vblank_due = now + period;
    }
    timer_mod(s->vblank_timer, s->vblank_due);
}

static void dp_apply_boot_fb(S5L8930DisplayPipeState *s)
{
    int n = s->s5l8950 ? A6_WIN_BOOT : WIN_BOOT;
    hwaddr base = WIN_BASE(n);

    if (!s->boot_fb_stride) {
        return;
    }
    s->regs[(base + WIN_ADDR) / 4] = s->boot_fb_addr;
    s->regs[(base + WIN_STRIDE) / 4] = s->boot_fb_stride;
    s->regs[(base + (s->s5l8950 ? A6_WIN_START : WIN_START)) / 4] = 0;
    s->regs[(base + (s->s5l8950 ? A6_WIN_END : WIN_END)) / 4] = (s->boot_fb_width << 16) | s->boot_fb_height;
    if (s->s5l8950) {
        s->regs[(base + A6_WIN_POSITION) / 4] = 0;
        s->regs[(base + A6_WIN_SIZE) / 4] = (s->boot_fb_width << 16) | s->boot_fb_height;
    }
    s->regs[(base + WIN_CTRL) / 4] = WIN_LINEAR | (WIN_FMT_XRGB << WIN_FMT_SHIFT);
    s->regs[DP_LAYER_ENABLE / 4] |= DP_LAYER_WIN(n);
    if (s->clcd_handoff) {
        s->clcd_regs[CLCD_VIDCON / 4] |= CLCD_VIDCON_EN;
        s->clcd_regs[CLCD_VIDTCON2 / 4] = ((s->panel_width - 1) << 16) | (s->panel_height - 1);
    }
}

void s5l8930_displaypipe_set_boot_fb(S5L8930DisplayPipeState *s, uint32_t addr,
                                     uint32_t width, uint32_t height, uint32_t stride)
{
    s->boot_fb_addr = addr;
    s->boot_fb_width = width;
    s->boot_fb_height = height;
    s->boot_fb_stride = stride;
    dp_apply_boot_fb(s);
}

static void dp_reset_hold(Object *obj, ResetType type)
{
    S5L8930DisplayPipeState *s = S5L8930_DISPLAYPIPE(obj);

    memset(s->regs, 0, sizeof(s->regs));
    memset(s->clcd_regs, 0, sizeof(s->clcd_regs));
    s->fifo_left = 0;
    s->fifo_token = 0;
    s->fifo_commit = false;
    s->fifo_count = 0;
    s->picture_changed = true;
    s->runs_valid = false;
    /* a direct kernel boot has no iboot to draw the logo, so the reset state is the one it leaves */
    dp_apply_boot_fb(s);
}

static void dp_realize(DeviceState *dev, Error **errp)
{
    S5L8930DisplayPipeState *s = S5L8930_DISPLAYPIPE(dev);

    if (!s->panel_width || !s->panel_height || s->panel_width > S5L8930_DISPLAYPIPE_MAX_SIDE ||
        s->panel_height > S5L8930_DISPLAYPIPE_MAX_SIDE) {
        error_setg(errp, "s5l8930-displaypipe: panel size %ux%u", s->panel_width, s->panel_height);
        return;
    }
    if (s->s5l8950 && !s->dram) {
        error_setg(errp, "s5l8930-displaypipe: the s5l8950's pipe needs the dram link");
        return;
    }
    s->scratch = g_malloc(s->panel_width * 4);
    s->band = g_malloc(dp_band_bytes(s->panel_width * 4));
    s->panel = g_new0(uint32_t, (size_t)s->panel_width * s->panel_height);
    if (!s->frame_width) {
        /* until a device frame is set the console is just the panel */
        s->frame_width = s->panel_width;
        s->frame_height = s->panel_height;
    }
    if (s->dram && s->vblank_present) {
        /* display writes to dram are logged so an unchanged picture is not composed again */
        memory_region_set_log(s->dram, true, DIRTY_MEMORY_VGA);
        s->dirty_log = true;
    }
    s->picture_changed = true;
    s->con = qemu_graphic_console_create(dev, 0, &dp_gfx_ops, s);
    qemu_console_resize(s->con, s->frame_width, s->frame_height);
    if (s->vblank_hz) {
        s->vblank_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, dp_vblank_tick, s);
        s->vblank_due = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + NANOSECONDS_PER_SECOND;
        timer_mod(s->vblank_timer, s->vblank_due);
    }
}

static void dp_unrealize(DeviceState *dev)
{
    S5L8930DisplayPipeState *s = S5L8930_DISPLAYPIPE(dev);

    g_free(s->scratch);
    s->scratch = NULL;
    g_free(s->band);
    s->band = NULL;
    g_free(s->panel);
    s->panel = NULL;
    if (s->upright) {
        qemu_free_displaysurface(s->upright);
        s->upright = NULL;
    }
    timer_free(s->vblank_timer);
    s->vblank_timer = NULL;
    if (s->dirty_log) {
        memory_region_set_log(s->dram, false, DIRTY_MEMORY_VGA);
        s->dirty_log = false;
    }
}

/*
 * debugger view of the scanout: each enabled window's device address and the physical page runs
 * behind it, so captures of other engines (the sgx dump) can be matched against the framebuffer
 */
static char *dp_get_scanout(Object *obj, Error **errp)
{
    S5L8930DisplayPipeState *s = S5L8930_DISPLAYPIPE(obj);
    GString *out = g_string_new(NULL);

    for (int n = 0; n < NUM_WINDOWS; n++) {
        hwaddr base = WIN_BASE(n);
        uint32_t ctrl = dp_reg(s, base + WIN_CTRL);
        uint32_t addr = dp_reg(s, base + WIN_ADDR);
        uint32_t stride = dp_reg(s, base + WIN_STRIDE) & ~0x3fu;
        uint32_t end = dp_end(s, n), end_y = dp_coord_y(s, end);
        uint32_t rows = end_y - MIN(dp_coord_y(s, dp_start(s, n)), end_y);
        bool tiled = !(ctrl & WIN_LINEAR);
        uint32_t len = tiled ? stride * DIV_ROUND_UP(rows, TILE_ROWS) : stride * rows;
        hwaddr run_start = 0, run_end = 0, pa;

        if (!(dp_reg(s, DP_LAYER_ENABLE) & DP_LAYER_WIN(n))) {
            continue;
        }
        g_string_append_printf(out, "win%d dva 0x%08x stride 0x%x size %ux%u fmt %u%s pa", n, addr,
                               stride, dp_coord_x(s, end), end_y,
                               (ctrl >> WIN_FMT_SHIFT) & WIN_FMT_MASK, tiled ? " tiled" : "");
        for (uint32_t off = 0; off < len; off += 0x1000 - ((addr + off) & 0xfff)) {
            if (!dp_translate(s, n, addr + off, &pa)) {
                break;
            }
            if (pa != run_end) {
                if (run_end) {
                    g_string_append_printf(out, " 0x%" HWADDR_PRIx "+0x%" HWADDR_PRIx, run_start,
                                           run_end - run_start);
                }
                run_start = pa;
            }
            run_end = (pa | 0xfff) + 1;
        }
        if (run_end) {
            g_string_append_printf(out, " 0x%" HWADDR_PRIx "+0x%" HWADDR_PRIx, run_start,
                                   run_end - run_start);
        }
        g_string_append(out, "\n");
    }
    return g_string_free(out, false);
}

/* gaps between presents as "<12ms 12-21ms 21-38ms >38ms" counts */
static char *dp_get_present_gaps(Object *obj, Error **errp)
{
    S5L8930DisplayPipeState *s = S5L8930_DISPLAYPIPE(obj);

    return g_strdup_printf("%" PRIu64 " %" PRIu64 " %" PRIu64 " %" PRIu64, s->present_gaps[0],
                           s->present_gaps[1], s->present_gaps[2], s->present_gaps[3]);
}

static void dp_init(Object *obj)
{
    S5L8930DisplayPipeState *s = S5L8930_DISPLAYPIPE(obj);

    memory_region_init_io(&s->iomem, obj, &dp_ops, s, "s5l8930-displaypipe",
                          S5L8930_DISPLAYPIPE_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->iomem);
    memory_region_init_io(&s->clcd_iomem, obj, &clcd_ops, s, "s5l8930-clcd",
                          S5L8930_CLCD_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->clcd_iomem);
    sysbus_init_irq(SYS_BUS_DEVICE(obj), &s->irq[0]);
    sysbus_init_irq(SYS_BUS_DEVICE(obj), &s->irq[1]);
    object_property_add_str(obj, "scanout", dp_get_scanout, NULL);
    qdev_init_gpio_out_named(DEVICE(obj), &s->vblank_out, "vblank", 1);
    object_property_add_uint64_ptr(obj, "composes", &s->composes, OBJ_PROP_FLAG_READ);
    object_property_add_uint64_ptr(obj, "presents", &s->presents, OBJ_PROP_FLAG_READ);
    object_property_add_uint64_ptr(obj, "compose-skips", &s->compose_skips, OBJ_PROP_FLAG_READ);
    object_property_add_uint64_ptr(obj, "compose-us", &s->compose_us, OBJ_PROP_FLAG_READ);
    object_property_add_str(obj, "present-gaps", dp_get_present_gaps, NULL);
}

static const Property dp_properties[] = {
    DEFINE_PROP_UINT32("panel-width", S5L8930DisplayPipeState, panel_width, N90_PANEL_WIDTH),
    DEFINE_PROP_UINT32("panel-height", S5L8930DisplayPipeState, panel_height, N90_PANEL_HEIGHT),
    DEFINE_PROP_BOOL("s5l8950", S5L8930DisplayPipeState, s5l8950, false),
    DEFINE_PROP_UINT32("vblank-hz", S5L8930DisplayPipeState, vblank_hz, 60),
    DEFINE_PROP_UINT32("vblank-lines", S5L8930DisplayPipeState, vblank_lines, 3),
    DEFINE_PROP_BOOL("clcd-handoff", S5L8930DisplayPipeState, clcd_handoff, true),
    DEFINE_PROP_BOOL("vblank-present", S5L8930DisplayPipeState, vblank_present, true),
    DEFINE_PROP_LINK("dart", S5L8930DisplayPipeState, dart, TYPE_S5L8930_DART, S5L8930DartState *),
    DEFINE_PROP_LINK("dram", S5L8930DisplayPipeState, dram, TYPE_MEMORY_REGION, MemoryRegion *),
    DEFINE_PROP_UINT32("dart-sid", S5L8930DisplayPipeState, dart_sid, 0),
};

static const VMStateDescription dp_vmstate = {
    .name = TYPE_S5L8930_DISPLAYPIPE,
    .version_id = 4,
    .minimum_version_id = 4,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32_ARRAY(regs, S5L8930DisplayPipeState, S5L8930_DISPLAYPIPE_REGS),
        VMSTATE_UINT32_ARRAY(clcd_regs, S5L8930DisplayPipeState, S5L8930_CLCD_REGS),
        VMSTATE_UINT32(fifo_left, S5L8930DisplayPipeState),
        VMSTATE_UINT32(fifo_token, S5L8930DisplayPipeState),
        VMSTATE_BOOL(fifo_commit, S5L8930DisplayPipeState),
        VMSTATE_UINT32_ARRAY(fifo_words, S5L8930DisplayPipeState, S5L8930_DISPLAYPIPE_FIFO_WORDS),
        VMSTATE_UINT32(fifo_count, S5L8930DisplayPipeState),
        VMSTATE_END_OF_LIST()
    },
};

static void dp_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    ResettableClass *rc = RESETTABLE_CLASS(klass);

    dc->realize = dp_realize;
    dc->unrealize = dp_unrealize;
    rc->phases.hold = dp_reset_hold;
    dc->vmsd = &dp_vmstate;
    device_class_set_props(dc, dp_properties);
    dc->user_creatable = false;
}

static const TypeInfo dp_info = {
    .name = TYPE_S5L8930_DISPLAYPIPE,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(S5L8930DisplayPipeState),
    .instance_init = dp_init,
    .class_init = dp_class_init,
};

static void dp_register_types(void)
{
    type_register_static(&dp_info);
}

type_init(dp_register_types)
