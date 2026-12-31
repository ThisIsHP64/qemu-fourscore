/*
 * pixel back end of the sgx535, see pbe.h
 */
#include <stdlib.h>
#include <string.h>
#include "pbe.h"
#include "twiddle.h"

#define SPAN_PIXELS 1024u
#define PIXEL_MAX_BYTES 8u

uint32_t sgx_pbe_format_bytes(uint32_t format)
{
    switch (format) {
    case SGX_PBE_F16X4:
        return 8;
    case SGX_PBE_BGRA8888:
    case SGX_PBE_RGBA8888:
    case SGX_PBE_RAW32:
        return 4;
    case SGX_PBE_RGB565:
    case SGX_PBE_ARGB1555:
    case SGX_PBE_ARGB4444:
        return 2;
    default:
        return 0;
    }
}

const char *sgx_pbe_decode(const uint32_t words[4], SGXPbeTarget *t)
{
    memset(t, 0, sizeof(*t));
    t->x0 = words[0] & 0xfff;
    t->y0 = words[0] >> 12 & 0xfff;
    t->x1 = words[1] & 0xfff;
    t->y1 = words[1] >> 12 & 0xfff;
    t->format = words[2] & SGX_PBE_HALVES ? SGX_PBE_F16X4 : sgx_pbe_format(words[2]);
    t->bpp = sgx_pbe_format_bytes(t->format);
    t->pitch = sgx_pbe_pitch(words[2]);
    t->addr = words[3] & ~3u;
    t->rotation = words[3] & 3;
    if (!t->bpp) {
        return "pbe pixel format the driver never packs";
    }
    if (t->format == SGX_PBE_F16X4) {
        if (sgx_pbe_format(words[2]) || words[2] & SGX_PBE_MEMORY_BGRA) {
            return "pbe half float format that is not modelled";
        }
    } else if (words[2] & SGX_PBE_FRAME_RGBA) {
        if (t->format == SGX_PBE_BGRA8888) {
            /* a swap of the two four byte orders is the other one */
            t->format = words[2] & SGX_PBE_MEMORY_BGRA ? SGX_PBE_RGBA8888 : SGX_PBE_BGRA8888;
        } else if (!(words[2] & SGX_PBE_MEMORY_BGRA) || t->bpp != 2) {
            return "pbe pixel format of the sgx543 that is not modelled";
        } else {
            t->swap = true;
        }
    }
    if (sgx_pbe_is_twiddled(words[2])) {
        t->layout = SGX_PBE_TWIDDLED;
        t->tw_width = 16u << (words[0] >> 28);
        t->tw_height = 16u << (words[0] >> 24 & 0xf);
    } else {
        t->layout = sgx_pbe_is_blocked(words[2]) ? SGX_PBE_BLOCKED : SGX_PBE_LINEAR;
    }
    return NULL;
}

/* widens an n bit channel to 8 bits by repeating its top bits, as the texture unit does */
static uint32_t widen(uint32_t v, int bits)
{
    return bits == 1 ? (v ? 0xff : 0) : (v << (8 - bits)) | (v >> (2 * bits - 8));
}

/* the pbe's rounding is not documented; round to nearest keeps a load followed by a store stable */
static uint32_t narrow(uint32_t v, int bits)
{
    uint32_t max = (1u << bits) - 1;

    return (v * max + 127) / 255;
}

uint32_t sgx_pbe_unpack(uint32_t format, uint32_t v)
{
    switch (format) {
    case SGX_PBE_RGBA8888:
        return (v & 0xff00ff00u) | (v >> 16 & 0xffu) | (v & 0xffu) << 16;
    case SGX_PBE_RGB565:
        return 0xff000000u | widen(v >> 11 & 0x1f, 5) << 16 | widen(v >> 5 & 0x3f, 6) << 8 | widen(v & 0x1f, 5);
    case SGX_PBE_ARGB1555:
        return widen(v >> 15 & 1, 1) << 24 | widen(v >> 10 & 0x1f, 5) << 16 | widen(v >> 5 & 0x1f, 5) << 8 |
               widen(v & 0x1f, 5);
    case SGX_PBE_ARGB4444:
        return widen(v >> 12 & 0xf, 4) << 24 | widen(v >> 8 & 0xf, 4) << 16 | widen(v >> 4 & 0xf, 4) << 8 |
               widen(v & 0xf, 4);
    default:
        return v;
    }
}

uint32_t sgx_pbe_pack(uint32_t format, uint32_t c)
{
    uint32_t a = c >> 24, r = c >> 16 & 0xff, g = c >> 8 & 0xff, b = c & 0xff;

    switch (format) {
    case SGX_PBE_RGBA8888:
        return (c & 0xff00ff00u) | r | b << 16;
    case SGX_PBE_RGB565:
        return narrow(r, 5) << 11 | narrow(g, 6) << 5 | narrow(b, 5);
    case SGX_PBE_ARGB1555:
        return (a >= 0x80 ? 1u : 0u) << 15 | narrow(r, 5) << 10 | narrow(g, 5) << 5 | narrow(b, 5);
    case SGX_PBE_ARGB4444:
        return narrow(a, 4) << 12 | narrow(r, 4) << 8 | narrow(g, 4) << 4 | narrow(b, 4);
    default:
        return c;
    }
}

static uint32_t swap_rb(uint32_t v)
{
    return (v & 0xff00ff00u) | (v >> 16 & 0xffu) | (v & 0xffu) << 16;
}

static uint32_t unpack(const SGXPbeTarget *t, uint32_t v)
{
    v = sgx_pbe_unpack(t->format, v);
    return t->swap ? swap_rb(v) : v;
}

static uint32_t pack(const SGXPbeTarget *t, uint32_t c)
{
    return sgx_pbe_pack(t->format, t->swap ? swap_rb(c) : c);
}

static uint32_t get_pixel(const uint8_t *p, uint32_t bpp)
{
    if (bpp == 2) {
        return (uint32_t)p[0] | (uint32_t)p[1] << 8;
    }
    return (uint32_t)p[0] | (uint32_t)p[1] << 8 | (uint32_t)p[2] << 16 | (uint32_t)p[3] << 24;
}

static void put_pixel(uint8_t *p, uint32_t bpp, uint32_t v)
{
    p[0] = v;
    p[1] = v >> 8;
    if (bpp == 4) {
        p[2] = v >> 16;
        p[3] = v >> 24;
    }
}

/* 32 bit pixels at any alignment, in memory or in the frame */
typedef uint32_t __attribute__((aligned(1), may_alias)) Pixel32;

/* the frame's words of one pixel */
static uint32_t frame_words(const SGXPbeTarget *t)
{
    return t->bpp > 4 ? 2 : 1;
}

/* true when memory holds the frame's own words */
static bool same_words(const SGXPbeTarget *t)
{
    return t->format == SGX_PBE_BGRA8888 || t->format == SGX_PBE_RAW32 || t->format == SGX_PBE_F16X4;
}

__attribute__((optimize("O3")))
static void swap_words(void *dst, const void *src, uint32_t n)
{
    const Pixel32 *from = src;
    Pixel32 *to = dst;

    for (uint32_t i = 0; i < n; i++) {
        uint32_t v = from[i];

        to[i] = (v & 0xff00ff00u) | (v >> 16 & 0xffu) | (v & 0xffu) << 16;
    }
}

/* n pixels of memory into the frame; the two byte orders of 32 bit pixels go in bulk, as every full screen layer is one */
static void load_pixels(const SGXPbeTarget *t, uint32_t *to, const uint8_t *from, uint32_t n)
{
    if (same_words(t)) {
        memcpy(to, from, (size_t)n * t->bpp);
    } else if (t->format == SGX_PBE_RGBA8888) {
        swap_words(to, from, n);
    } else {
        for (uint32_t i = 0; i < n; i++) {
            to[i] = unpack(t, get_pixel(from + i * t->bpp, t->bpp));
        }
    }
}

static void store_pixels(const SGXPbeTarget *t, uint8_t *to, const uint32_t *from, uint32_t n)
{
    if (same_words(t)) {
        memcpy(to, from, (size_t)n * t->bpp);
    } else if (t->format == SGX_PBE_RGBA8888) {
        swap_words(to, from, n);
    } else {
        for (uint32_t i = 0; i < n; i++) {
            put_pixel(to + i * t->bpp, t->bpp, pack(t, from[i]));
        }
    }
}

/* the address of pixel (x, y) of a linear, tiled or blocked target and how many pixels from it on are contiguous */
static uint32_t span_at(const SGXPbeTarget *t, uint32_t x, uint32_t y, uint32_t *addr)
{
    if (t->layout == SGX_PBE_BLOCKED) {
        *addr = t->addr + sgx_block_index(x, y, t->pitch) * t->bpp;
        return SGX_BLOCK_PIXELS - x % SGX_BLOCK_PIXELS;
    }
    if (t->layout == SGX_PBE_LINEAR) {
        *addr = t->addr + (y * t->pitch + x) * t->bpp;
        return SPAN_PIXELS;
    }
    uint32_t per_tile = SGX_TILE_ROW_BYTES / t->bpp;

    *addr = t->addr + y / SGX_TILE_ROWS * (t->pitch * t->bpp * SGX_TILE_ROWS) + x / per_tile * SGX_TILE_BYTES +
            y % SGX_TILE_ROWS * SGX_TILE_ROW_BYTES + x % per_tile * t->bpp;
    return per_tile - x % per_tile;
}

/* the rows and columns of the frame a transfer covers: the requested rows inside the clip rectangle */
static bool clip_range(const SGXPbeTarget *t, uint32_t width, uint32_t height, uint32_t *y0, uint32_t *y1,
                       uint32_t *x0, uint32_t *x1)
{
    *x0 = t->x0;
    *x1 = t->x1 + 1 < width ? t->x1 + 1 : width;
    *y0 = *y0 > t->y0 ? *y0 : t->y0;
    *y1 = *y1 < t->y1 + 1 ? *y1 : t->y1 + 1;
    *y1 = *y1 < height ? *y1 : height;
    return *x0 < *x1 && *y0 < *y1;
}

static bool span_transfer(const SGXMem *mem, const SGXPbeTarget *t, uint32_t width, uint32_t y0, uint32_t y1,
                            uint32_t x0, uint32_t x1, uint32_t *pixels, bool store)
{
    uint8_t buf[SPAN_PIXELS * PIXEL_MAX_BYTES];

    for (uint32_t y = y0; y < y1; y++) {
        for (uint32_t x = x0; x < x1;) {
            uint32_t addr, n = span_at(t, x, y, &addr);
            uint32_t *row = pixels + ((size_t)y * width + x) * frame_words(t);

            n = n < x1 - x ? n : x1 - x;
            n = n < SPAN_PIXELS ? n : SPAN_PIXELS;
            if (store) {
                if (same_words(t)) {
                    if (!sgx_mem_write(mem, addr, row, (size_t)n * t->bpp)) {
                        return false;
                    }
                } else {
                    store_pixels(t, buf, row, n);
                    if (!sgx_mem_write(mem, addr, buf, (size_t)n * t->bpp)) {
                        return false;
                    }
                }
            } else {
                if (!sgx_mem_read(mem, addr, buf, (size_t)n * t->bpp)) {
                    return false;
                }
                load_pixels(t, row, buf, n);
            }
            x += n;
        }
    }
    return true;
}

/*
 * a tiled or blocked target a whole tile or block at a time: the rows a band needs of one unit are contiguous,
 * so each unit costs one memory access instead of one per row. a store into a unit the clip only partly covers
 * keeps the pixels outside the clip by writing that unit's rows as spans
 */
static bool unit_transfer(const SGXMem *mem, const SGXPbeTarget *t, uint32_t width, uint32_t y0, uint32_t y1,
                          uint32_t x0, uint32_t x1, uint32_t *pixels, bool store)
{
    bool tiled = t->layout == SGX_PBE_TILED;
    uint32_t per_tile = tiled ? SGX_TILE_ROW_BYTES / t->bpp : SGX_BLOCK_PIXELS;
    uint32_t unit_rows = tiled ? SGX_TILE_ROWS : SGX_BLOCK_PIXELS;
    uint32_t row_bytes = tiled ? SGX_TILE_ROW_BYTES : SGX_BLOCK_PIXELS * t->bpp;
    uint8_t buf[SGX_BLOCK_PIXELS * SGX_BLOCK_PIXELS * PIXEL_MAX_BYTES];

    _Static_assert(SGX_TILE_BYTES <= sizeof(buf), "a tile fits the unit buffer");
    for (uint32_t y = y0; y < y1;) {
        uint32_t r0 = y % unit_rows, rows = unit_rows - r0;

        rows = rows < y1 - y ? rows : y1 - y;
        for (uint32_t tx = x0 / per_tile * per_tile; tx < x1; tx += per_tile) {
            uint32_t px0 = tx > x0 ? tx : x0, px1 = tx + per_tile < x1 ? tx + per_tile : x1, addr;
            size_t len = (size_t)rows * row_bytes;

            span_at(t, tx, y, &addr);
            if (store && (px0 != tx || px1 != tx + per_tile)) {
                if (!span_transfer(mem, t, width, y, y + rows, px0, px1, pixels, true)) {
                    return false;
                }
                continue;
            }
            if (!store && !sgx_mem_read(mem, addr, buf, len)) {
                return false;
            }
            for (uint32_t r = 0; r < rows; r++) {
                uint32_t *row = pixels + (size_t)(y + r) * width * frame_words(t);
                uint8_t *line = buf + (size_t)r * row_bytes;

                if (store) {
                    store_pixels(t, line + (px0 - tx) * t->bpp, row + px0 * frame_words(t), px1 - px0);
                } else {
                    load_pixels(t, row + px0 * frame_words(t), line + (px0 - tx) * t->bpp, px1 - px0);
                }
            }
            if (store && !sgx_mem_write(mem, addr, buf, len)) {
                return false;
            }
        }
        y += rows;
    }
    return true;
}

/* twiddled targets move a square tile of the layout at a time; a store reads the tile first when the frame
 * covers only part of it, so the rows outside the range keep their contents */
static bool twiddled_transfer(const SGXMem *mem, const SGXPbeTarget *t, uint32_t width, uint32_t y0,
                              uint32_t y1, uint32_t x0, uint32_t x1, uint32_t *pixels, bool store)
{
    uint32_t tile = sgx_twiddle_tile(t->tw_width, t->tw_height);
    uint8_t buf[16 * 16 * PIXEL_MAX_BYTES];

    x1 = x1 < t->tw_width ? x1 : t->tw_width;
    y1 = y1 < t->tw_height ? y1 : t->tw_height;
    for (uint32_t ty = y0 / tile * tile; ty < y1; ty += tile) {
        for (uint32_t tx = x0 / tile * tile; tx < x1; tx += tile) {
            uint32_t addr = t->addr + (uint32_t)sgx_twiddle_index(tx, ty, t->tw_width, t->tw_height) * t->bpp;
            size_t bytes = (size_t)tile * tile * t->bpp;
            bool whole = tx >= x0 && ty >= y0 && tx + tile <= x1 && ty + tile <= y1;

            if ((!store || !whole) && !sgx_mem_read(mem, addr, buf, bytes)) {
                return false;
            }
            for (uint32_t y = ty; y < ty + tile; y++) {
                for (uint32_t x = tx; x < tx + tile; x++) {
                    uint8_t *p;

                    if (x < x0 || x >= x1 || y < y0 || y >= y1) {
                        continue;
                    }
                    p = buf + (sgx_twiddle_index(x, y, t->tw_width, t->tw_height) -
                               sgx_twiddle_index(tx, ty, t->tw_width, t->tw_height)) * t->bpp;
                    if (store) {
                        store_pixels(t, p, pixels + ((size_t)y * width + x) * frame_words(t), 1);
                    } else {
                        load_pixels(t, pixels + ((size_t)y * width + x) * frame_words(t), p, 1);
                    }
                }
            }
            if (store && !sgx_mem_write(mem, addr, buf, bytes)) {
                return false;
            }
        }
    }
    return true;
}

/* moves frame pixels [x0, x1) x [y0, y1) of an unrotated target in whatever layout it has */
static bool layout_transfer(const SGXMem *mem, const SGXPbeTarget *t, uint32_t width, uint32_t y0, uint32_t y1,
                            uint32_t x0, uint32_t x1, uint32_t *pixels, bool store)
{
    if (t->layout == SGX_PBE_TWIDDLED) {
        return twiddled_transfer(mem, t, width, y0, y1, x0, x1, pixels, store);
    }
    if (t->layout == SGX_PBE_TILED || t->layout == SGX_PBE_BLOCKED) {
        return unit_transfer(mem, t, width, y0, y1, x0, x1, pixels, store);
    }
    return span_transfer(mem, t, width, y0, y1, x0, x1, pixels, store);
}

/*
 * a rotated target: frame rows run along memory columns (or backwards). a quarter turn maps the frame
 * rectangle onto one memory rectangle, so that rectangle moves in bulk through the unrotated layout code into
 * a buffer in memory order, and the pixels turn in host memory. the driver rotates a full screen layer once per
 * frame, so moving it pixel by pixel through the mmu cost tens of milliseconds a frame
 */
static bool rotated_transfer(const SGXMem *mem, const SGXPbeTarget *t, uint32_t width, uint32_t height,
                             uint32_t y0, uint32_t y1, uint32_t x0, uint32_t x1, uint32_t *pixels, bool store)
{
    const uint32_t cx[2] = { x0, x1 - 1 }, cy[2] = { y0, y1 - 1 };
    uint32_t mx0 = UINT32_MAX, my0 = UINT32_MAX, mx1 = 0, my1 = 0, mw;
    SGXPbeTarget m = *t;
    uint32_t *mbuf;
    bool ok = true;

    for (int i = 0; i < 2; i++) {
        for (int j = 0; j < 2; j++) {
            uint32_t mx, my;

            sgx_pbe_rotate(t->rotation, width, height, cx[i], cy[j], &mx, &my);
            mx0 = mx < mx0 ? mx : mx0;
            mx1 = mx > mx1 ? mx : mx1;
            my0 = my < my0 ? my : my0;
            my1 = my > my1 ? my : my1;
        }
    }
    /* the buffer is indexed by absolute memory coordinates, as the layout code indexes its frame */
    mw = mx1 + 1;
    mbuf = malloc((size_t)(my1 + 1) * mw * frame_words(t) * sizeof(*mbuf));
    if (!mbuf) {
        return false;
    }
    m.rotation = 0;
    if (!store) {
        ok = layout_transfer(mem, &m, mw, my0, my1 + 1, mx0, mx1 + 1, mbuf, false);
    }
    for (uint32_t y = y0; ok && y < y1; y++) {
        for (uint32_t x = x0; x < x1; x++) {
            uint32_t mx, my;

            sgx_pbe_rotate(t->rotation, width, height, x, y, &mx, &my);
            /* outside a twiddled target's power of two square nothing is stored or loaded */
            if (t->layout == SGX_PBE_TWIDDLED && (mx >= t->tw_width || my >= t->tw_height)) {
                continue;
            }
            for (uint32_t k = 0; k < frame_words(t); k++) {
                uint32_t *in_memory = &mbuf[((size_t)my * mw + mx) * frame_words(t) + k];
                uint32_t *in_frame = &pixels[((size_t)y * width + x) * frame_words(t) + k];

                *(store ? in_memory : in_frame) = *(store ? in_frame : in_memory);
            }
        }
    }
    if (ok && store) {
        ok = layout_transfer(mem, &m, mw, my0, my1 + 1, mx0, mx1 + 1, mbuf, true);
    }
    free(mbuf);
    return ok;
}

static bool target_transfer(const SGXMem *mem, const SGXPbeTarget *t, uint32_t width, uint32_t height,
                            uint32_t y0, uint32_t y1, uint32_t *pixels, bool store)
{
    uint32_t x0, x1;

    if (!clip_range(t, width, height, &y0, &y1, &x0, &x1)) {
        return true;
    }
    if (t->rotation) {
        return rotated_transfer(mem, t, width, height, y0, y1, x0, x1, pixels, store);
    }
    return layout_transfer(mem, t, width, y0, y1, x0, x1, pixels, store);
}

bool sgx_pbe_target_spans(const SGXPbeTarget *t, uint32_t width, uint32_t height,
                          bool (*span)(void *opaque, uint32_t dva, uint64_t len), void *opaque)
{
    uint64_t pitch = (uint64_t)t->pitch * t->bpp;
    /* a rotated frame counts from the padded edge (sgx_pbe_rotate) */
    uint32_t w = t->rotation ? (width + 15u) & ~15u : width, h = t->rotation ? (height + 15u) & ~15u : height;

    if (t->rotation & 1) {
        uint32_t swap = w;

        w = h;
        h = swap;
    }
    switch (t->layout) {
    case SGX_PBE_TWIDDLED:
        return span(opaque, t->addr, (uint64_t)t->tw_width * t->tw_height * t->bpp);
    case SGX_PBE_BLOCKED:
        w = (w + SGX_BLOCK_PIXELS - 1) / SGX_BLOCK_PIXELS * SGX_BLOCK_PIXELS;
        h = (h + SGX_BLOCK_PIXELS - 1) / SGX_BLOCK_PIXELS * SGX_BLOCK_PIXELS;
        pitch = (uint64_t)((t->pitch + SGX_BLOCK_PIXELS - 1) / SGX_BLOCK_PIXELS * SGX_BLOCK_PIXELS) * t->bpp;
        /* a frame wider than the pitch runs into the blocks of the next rows */
        return span(opaque, t->addr, pitch * h + (uint64_t)w * SGX_BLOCK_PIXELS * t->bpp);
    case SGX_PBE_TILED:
        h = (h + SGX_TILE_ROWS - 1) / SGX_TILE_ROWS * SGX_TILE_ROWS;
        w = (w * t->bpp + SGX_TILE_ROW_BYTES - 1) / SGX_TILE_ROW_BYTES;
        return span(opaque, t->addr, pitch * h + (uint64_t)w * SGX_TILE_BYTES);
    default:
        for (uint32_t y = 0; y < h; y++) {
            if (t->addr + y * pitch >= 1ull << 32 ||
                !span(opaque, (uint32_t)(t->addr + y * pitch), (uint64_t)w * t->bpp)) {
                return false;
            }
        }
        return true;
    }
}

bool sgx_pbe_target_load(const SGXMem *mem, const SGXPbeTarget *t, uint32_t width, uint32_t height,
                         uint32_t y0, uint32_t y1, uint32_t *pixels)
{
    return target_transfer(mem, t, width, height, y0, y1, pixels, false);
}

bool sgx_pbe_target_store(const SGXMem *mem, const SGXPbeTarget *t, uint32_t width, uint32_t height,
                          uint32_t y0, uint32_t y1, const uint32_t *pixels)
{
    return target_transfer(mem, t, width, height, y0, y1, (uint32_t *)pixels, true);
}

static SGXPbeTarget swap_chain(uint32_t target, uint32_t width, uint32_t height)
{
    return (SGXPbeTarget){ .addr = target, .x1 = width - 1, .y1 = height - 1, .format = SGX_PBE_BGRA8888,
                           .layout = SGX_PBE_TILED, .pitch = sgx_pbe_band_stride(width) / SGX_TILE_ROWS / 4,
                           .bpp = 4 };
}

bool sgx_pbe_load(const SGXMem *mem, uint32_t target, uint32_t width, uint32_t height, uint32_t y0,
                  uint32_t y1, uint32_t *pixels)
{
    SGXPbeTarget t = swap_chain(target, width, height);

    return sgx_pbe_target_load(mem, &t, width, height, y0, y1, pixels);
}

bool sgx_pbe_store(const SGXMem *mem, uint32_t target, uint32_t width, uint32_t height, uint32_t y0,
                   uint32_t y1, const uint32_t *pixels)
{
    SGXPbeTarget t = swap_chain(target, width, height);

    return sgx_pbe_target_store(mem, &t, width, height, y0, y1, pixels);
}

static bool surface_transfer(const SGXMem *mem, const uint32_t words[4], uint32_t width, uint32_t height,
                             uint32_t y0, uint32_t y1, uint32_t *pixels, const char **why, bool store)
{
    SGXPbeTarget t;
    const char *err = sgx_pbe_decode(words, &t);

    if (!err && !target_transfer(mem, &t, width, height, y0, y1, pixels, store)) {
        err = store ? "target surface is not writable" : "target surface is not mapped";
    }
    if (why) {
        *why = err;
    }
    return !err;
}

bool sgx_pbe_surface_load(const SGXMem *mem, const uint32_t words[4], uint32_t width, uint32_t height,
                          uint32_t y0, uint32_t y1, uint32_t *pixels, const char **why)
{
    return surface_transfer(mem, words, width, height, y0, y1, pixels, why, false);
}

bool sgx_pbe_surface_store(const SGXMem *mem, const uint32_t words[4], uint32_t width, uint32_t height,
                           uint32_t y0, uint32_t y1, const uint32_t *pixels, const char **why)
{
    return surface_transfer(mem, words, width, height, y0, y1, (uint32_t *)pixels, why, true);
}
