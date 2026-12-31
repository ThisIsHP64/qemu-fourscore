/*
 * texture unit of the sgx535 software renderer, see tex.h
 */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "tex.h"

/* 4096 texels of 4 bytes, the longest row a texture can have */
#define TEX543_MAX_STRIDE 16384u

/* the block order of pvrtc: morton over the smaller dimension's bits with y lowest, the larger dimension's
 * remaining bits on top */
static uint32_t block_twiddle(uint32_t x, uint32_t y, uint32_t bw, uint32_t bh)
{
    uint32_t min = bw < bh ? bw : bh, out = 0, shift = 0;

    for (uint32_t bit = 1; bit < min; bit <<= 1, shift++) {
        out |= (y & bit ? 1u : 0u) << (2 * shift) | (x & bit ? 1u : 0u) << (2 * shift + 1);
    }
    return out | (bw > bh ? x : y) >> shift << (2 * shift);
}

static uint32_t expand(uint32_t v, int bits)
{
    switch (bits) {
    case 1:
        return v ? 255 : 0;
    case 3:
        return v << 5 | v << 2 | v >> 1;
    case 4:
        return v * 17;
    case 5:
        return v << 3 | v >> 2;
    case 6:
        return v << 2 | v >> 4;
    default:
        return v;
    }
}

static uint32_t bgra(uint32_t r, uint32_t g, uint32_t b, uint32_t a)
{
    return b | g << 8 | r << 16 | a << 24;
}

/* pvrtc colour a (bits 0-15, mode bit 0 of the low colour is the modulation mode) and colour b (16-31), as
 * 5 bit rgb and 4 bit alpha */
static void pvrtc_colour(uint32_t w, bool b_colour, int out[4])
{
    if (b_colour) {
        if (w & 0x80000000u) {
            out[0] = (int)(w >> 26 & 0x1f);
            out[1] = (int)(w >> 21 & 0x1f);
            out[2] = (int)(w >> 16 & 0x1f);
            out[3] = 0xf;
        } else {
            out[0] = (int)((w >> 23 & 0x1e) | (w >> 27 & 1));
            out[1] = (int)((w >> 19 & 0x1e) | (w >> 23 & 1));
            out[2] = (int)((w >> 15 & 0x1e) | (w >> 19 & 1));
            out[3] = (int)(w >> 27 & 0xe);
        }
    } else {
        if (w & 0x8000) {
            out[0] = (int)(w >> 10 & 0x1f);
            out[1] = (int)(w >> 5 & 0x1f);
            out[2] = (int)((w & 0x1e) | (w >> 4 & 1));
            out[3] = 0xf;
        } else {
            out[0] = (int)((w >> 7 & 0x1e) | (w >> 11 & 1));
            out[1] = (int)((w >> 3 & 0x1e) | (w >> 7 & 1));
            out[2] = (int)((w << 1 & 0x1c) | (w >> 2 & 3));
            out[3] = (int)(w >> 11 & 0xe);
        }
    }
}

/*
 * pvrtc 1: every 64 bit block holds a modulation word and two colours; the colours of the four nearest
 * blocks are upscaled bilinearly (block centres at the middle of each block) and the pixel blends a and b by
 * its modulation value: 0, 3/8, 5/8, 1 in the standard mode, 0, 1/2, 1/2 with zero alpha, 1 in punch through.
 * a 2 bpp block is 8 x 4 with one modulation bit per pixel (the interpolated modes read the stored 2 bit
 * values of the neighbours)
 */
void sgx_tex_decode_pvrtc(const uint8_t *src, uint32_t w, uint32_t h, bool two_bpp, uint32_t *out)
{
    uint32_t bxs = two_bpp ? 8 : 4, bys = 4;
    uint32_t bw = (w + bxs - 1) / bxs, bh = (h + bys - 1) / bys;
    uint32_t pbw = bw < 2 ? 2 : bw, pbh = bh < 2 ? 2 : bh;

    for (uint32_t y = 0; y < h; y++) {
        for (uint32_t x = 0; x < w; x++) {
            /* the four blocks whose centres surround the pixel */
            int fx = (int)x - (int)bxs / 2, fy = (int)y - (int)bys / 2;
            int bx0 = fx < 0 ? -1 : fx / (int)bxs, by0 = fy < 0 ? -1 : fy / (int)bys;
            int dx = fx - bx0 * (int)bxs, dy = fy - by0 * (int)bys;
            int acc_a[4] = { 0 }, acc_b[4] = { 0 };

            for (int k = 0; k < 4; k++) {
                uint32_t cx = (uint32_t)((bx0 + (k & 1) + (int)pbw) % (int)pbw);
                uint32_t cy = (uint32_t)((by0 + (k >> 1) + (int)pbh) % (int)pbh);
                const uint8_t *blk = src + 8 * (size_t)block_twiddle(cx, cy, pbw, pbh);
                uint32_t colour = (uint32_t)blk[4] | (uint32_t)blk[5] << 8 | (uint32_t)blk[6] << 16 |
                                  (uint32_t)blk[7] << 24;
                int wx = k & 1 ? dx : (int)bxs - dx, wy = k >> 1 ? dy : (int)bys - dy, ca[4], cb[4];

                pvrtc_colour(colour, false, ca);
                pvrtc_colour(colour, true, cb);
                for (int c = 0; c < 4; c++) {
                    acc_a[c] += ca[c] * wx * wy;
                    acc_b[c] += cb[c] * wx * wy;
                }
            }
            /* the pixel's own block: modulation data and mode */
            uint32_t ox = x / bxs, oy = y / bys;
            const uint8_t *own = src + 8 * (size_t)block_twiddle(ox % pbw, oy % pbh, pbw, pbh);
            uint32_t mod = (uint32_t)own[0] | (uint32_t)own[1] << 8 | (uint32_t)own[2] << 16 |
                           (uint32_t)own[3] << 24;
            bool mode = own[4] & 1;
            uint32_t px = x % bxs, py = y % bys;
            int m8;  /* weight of colour b out of 8 */
            bool punch = false;

            if (!two_bpp) {
                uint32_t v = mod >> (2 * (py * 4 + px)) & 3;
                static const int std_w[4] = { 0, 3, 5, 8 };

                if (mode) {
                    m8 = v == 0 ? 0 : (v == 3 ? 8 : 4);
                    punch = v == 2;
                } else {
                    m8 = std_w[v];
                }
            } else if (!mode) {
                m8 = (mod >> (py * 8 + px) & 1) ? 8 : 0;
            } else {
                /* 2 bit values on a checkerboard; the others average their neighbours */
                static const int std_w[4] = { 0, 3, 5, 8 };
                uint32_t idx = (py * 8 + px) / 2;

                if (((px ^ py) & 1) == 0) {
                    m8 = std_w[mod >> (2 * idx) & 3];
                } else {
                    uint32_t l = mod >> (2 * ((py * 8 + (px ? px - 1 : px + 1)) / 2)) & 3;
                    uint32_t r = mod >> (2 * ((py * 8 + (px < 7 ? px + 1 : px - 1)) / 2)) & 3;

                    m8 = (std_w[l] + std_w[r]) / 2;
                }
            }
            uint32_t ch[4];

            for (int c = 0; c < 4; c++) {
                /* the accumulators are 16 x the 5 bit (4 bit alpha) colour; blend and expand to 8 bits */
                int v = (acc_a[c] * (8 - m8) + acc_b[c] * m8);
                int maxv = 16 * 8 * (c == 3 ? 15 : 31);

                ch[c] = (uint32_t)((v * 255 + maxv / 2) / maxv);
            }
            if (punch) {
                ch[3] = 0;
            }
            out[(size_t)y * w + x] = bgra(ch[0], ch[1], ch[2], ch[3]);
        }
    }
}

/* the 3 bit signed colour delta of etc1 differential mode */
static int sign_extend3_impl(int v)
{
    return v & 4 ? v - 8 : v;
}

#define sign_extend3(v) sign_extend3_impl((int)(v))

void sgx_tex_decode_etc1_block(const uint8_t b[8], uint32_t out[16])
{
    static const int table[8][4] = {
        { 2, 8, -2, -8 }, { 5, 17, -5, -17 }, { 9, 29, -9, -29 }, { 13, 42, -13, -42 },
        { 18, 60, -18, -60 }, { 24, 80, -24, -80 }, { 33, 106, -33, -106 }, { 47, 183, -47, -183 },
    };
    bool diff = b[3] & 2, flip = b[3] & 1;
    int base[2][3];
    uint32_t pix = (uint32_t)b[4] << 24 | (uint32_t)b[5] << 16 | (uint32_t)b[6] << 8 | b[7];

    for (int c = 0; c < 3; c++) {
        if (diff) {
            int v = b[c] >> 3, d = sign_extend3(b[c] & 7);

            base[0][c] = (int)expand((uint32_t)v, 5);
            base[1][c] = (int)expand((uint32_t)(v + d) & 0x1f, 5);
        } else {
            base[0][c] = (int)expand((uint32_t)(b[c] >> 4), 4);
            base[1][c] = (int)expand((uint32_t)(b[c] & 0xf), 4);
        }
    }
    for (uint32_t x = 0; x < 4; x++) {
        for (uint32_t y = 0; y < 4; y++) {
            uint32_t i = x * 4 + y, sub = flip ? y >= 2 : x >= 2;
            uint32_t cw = b[3] >> (sub ? 2 : 5) & 7;
            uint32_t idx = (pix >> i & 1) | (pix >> (i + 16) & 1) << 1;
            int ch[3];

            for (int c = 0; c < 3; c++) {
                int v = base[sub][c] + table[cw][idx];

                ch[c] = v < 0 ? 0 : (v > 255 ? 255 : v);
            }
            out[y * 4 + x] = bgra((uint32_t)ch[0], (uint32_t)ch[1], (uint32_t)ch[2], 255);
        }
    }
}

static void dxt_colours(const uint8_t *p, bool four, uint32_t c[4])
{
    uint32_t c0 = (uint32_t)p[0] | (uint32_t)p[1] << 8, c1 = (uint32_t)p[2] | (uint32_t)p[3] << 8;
    uint32_t r[4], g[4], bl[4], a[4] = { 255, 255, 255, 255 };

    r[0] = expand(c0 >> 11, 5);
    g[0] = expand(c0 >> 5 & 0x3f, 6);
    bl[0] = expand(c0 & 0x1f, 5);
    r[1] = expand(c1 >> 11, 5);
    g[1] = expand(c1 >> 5 & 0x3f, 6);
    bl[1] = expand(c1 & 0x1f, 5);
    if (c0 > c1 || four) {
        r[2] = (2 * r[0] + r[1]) / 3;
        g[2] = (2 * g[0] + g[1]) / 3;
        bl[2] = (2 * bl[0] + bl[1]) / 3;
        r[3] = (r[0] + 2 * r[1]) / 3;
        g[3] = (g[0] + 2 * g[1]) / 3;
        bl[3] = (bl[0] + 2 * bl[1]) / 3;
    } else {
        r[2] = (r[0] + r[1]) / 2;
        g[2] = (g[0] + g[1]) / 2;
        bl[2] = (bl[0] + bl[1]) / 2;
        r[3] = g[3] = bl[3] = a[3] = 0;
    }
    for (int i = 0; i < 4; i++) {
        c[i] = bgra(r[i], g[i], bl[i], a[i]);
    }
}

/* one dxt block (8 or 16 bytes) into 16 bgra words */
static void decode_dxt_block(const uint8_t *p, uint32_t format, uint32_t out[16])
{
    const uint8_t *colour = format == TEXFMT_DXT1 ? p : p + 8;
    uint32_t c[4], idx = (uint32_t)colour[4] | (uint32_t)colour[5] << 8 | (uint32_t)colour[6] << 16 |
                         (uint32_t)colour[7] << 24;

    dxt_colours(colour, format != TEXFMT_DXT1, c);
    for (int i = 0; i < 16; i++) {
        uint32_t v = c[idx >> (2 * i) & 3], a = v >> 24;

        if (format == TEXFMT_DXT3) {
            a = expand((uint32_t)(p[i / 2] >> (4 * (i & 1)) & 0xf), 4);
        } else if (format == TEXFMT_DXT5) {
            uint32_t a0 = p[0], a1 = p[1], ai, al[8];
            uint64_t bits = 0;

            for (int k = 0; k < 6; k++) {
                bits |= (uint64_t)p[2 + k] << (8 * k);
            }
            al[0] = a0;
            al[1] = a1;
            for (int k = 2; k < 8; k++) {
                al[k] = a0 > a1 ? ((8 - (uint32_t)k) * a0 + ((uint32_t)k - 1) * a1) / 7
                                : (k < 6 ? ((6 - (uint32_t)k) * a0 + ((uint32_t)k - 1) * a1) / 5 : (k == 6 ? 0 : 255));
            }
            ai = (uint32_t)(bits >> (3 * i) & 7);
            a = al[ai];
        }
        out[i] = (v & 0x00ffffff) | a << 24;
    }
}

/* bytes per texel of the uncompressed formats, 0 for block formats */
static uint32_t texel_bytes(uint32_t format)
{
    switch (format) {
    case TEXFMT_8:
        return 1;
    case TEXFMT_ARGB4444:
    case TEXFMT_ARGB1555:
    case TEXFMT_RGB565:
    case TEXFMT_88:
    case TEXFMT_F16:
    case TEXFMT_YUY2:
    case TEXFMT_UYVY:
        return 2;
    case TEXFMT_BGRA8888:
    case TEXFMT_RGBA8888:
    case TEXFMT_F16X2:
    case TEXFMT_F32:
        return 4;
    case TEXFMT_F16X4:
    case TEXFMT_F32X2:
        return 8;
    default:
        return 0;
    }
}

static bool block_format(uint32_t format)
{
    return format == TEXFMT_DXT1 || format == TEXFMT_DXT3 || format == TEXFMT_DXT5 ||
           format == TEXFMT_PVRTC2 || format == TEXFMT_PVRTC4 || format == TEXFMT_ETC1;
}

/* the texels of a row that hold w of them: 4:2:2 formats store pairs */
static uint32_t stored_width(uint32_t format, uint32_t w)
{
    return format == TEXFMT_YUY2 || format == TEXFMT_UYVY ? (w + 1) & ~1u : w;
}

/* bytes of one w x h level */
static size_t level_bytes(uint32_t format, uint32_t w, uint32_t h)
{
    switch (format) {
    case TEXFMT_PVRTC4:
        return (size_t)(w < 8 ? 8 : w) * (h < 8 ? 8 : h) / 2;
    case TEXFMT_PVRTC2:
        return (size_t)(w < 16 ? 16 : w) * (h < 8 ? 8 : h) / 4;
    case TEXFMT_DXT1:
    case TEXFMT_ETC1:
        return (size_t)((w + 3) / 4) * ((h + 3) / 4) * 8;
    case TEXFMT_DXT3:
    case TEXFMT_DXT5:
        return (size_t)((w + 3) / 4) * ((h + 3) / 4) * 16;
    default:
        return (size_t)stored_width(format, w) * h * texel_bytes(format);
    }
}

/* one stored texel into the word the texture unit returns */
static uint32_t convert_texel(uint32_t format, uint32_t v)
{
    switch (format) {
    case TEXFMT_ARGB4444:
        return bgra(expand(v >> 8 & 0xf, 4), expand(v >> 4 & 0xf, 4), expand(v & 0xf, 4), expand(v >> 12 & 0xf, 4));
    case TEXFMT_ARGB1555:
        return bgra(expand(v >> 10 & 0x1f, 5), expand(v >> 5 & 0x1f, 5), expand(v & 0x1f, 5), v >> 15 & 1 ? 255 : 0);
    case TEXFMT_RGB565:
        return bgra(expand(v >> 11 & 0x1f, 5), expand(v >> 5 & 0x3f, 6), expand(v & 0x1f, 5), 255);
    case TEXFMT_RGBA8888:
        /* memory r g b a: the unit returns b g r a from byte 0 (ISA.md smp, hwt_smp) */
        return (v & 0xff00ff00u) | (v >> 16 & 0xff) | (v & 0xff) << 16;
    default:
        return v;
    }
}

/* a texel's channels as bytes, from the lowest bits up */
static void split_texel(uint32_t format, uint32_t v, uint32_t c[4])
{
    memset(c, 0, 4 * sizeof(c[0]));
    switch (format) {
    case TEXFMT_ARGB4444:
        for (int i = 0; i < 4; i++) {
            c[i] = expand(v >> (4 * i) & 0xf, 4);
        }
        break;
    case TEXFMT_ARGB1555:
        for (int i = 0; i < 3; i++) {
            c[i] = expand(v >> (5 * i) & 0x1f, 5);
        }
        c[3] = v >> 15 & 1 ? 255 : 0;
        break;
    case TEXFMT_RGB565:
        c[0] = expand(v & 0x1f, 5);
        c[1] = expand(v >> 5 & 0x3f, 6);
        c[2] = expand(v >> 11 & 0x1f, 5);
        break;
    default:
        for (int i = 0; i < 4; i++) {
            c[i] = v >> (8 * i) & 0xff;
        }
        break;
    }
}

enum { LANE_0 = 4, LANE_1 = 5 };

/* a stored 32 bit texel at any alignment */
typedef uint32_t __attribute__((aligned(1), may_alias)) Texel32;

static uint32_t swizzle_texel(const SGXTexture *t, uint32_t v)
{
    uint32_t c[6], out = 0;

    split_texel(t->format, v, c);
    c[LANE_0] = 0;
    c[LANE_1] = 255;
    for (int i = 0; i < 4; i++) {
        out |= c[t->lane[i]] << (8 * i);
    }
    return out;
}

static bool read_bytes(const SGXMem *mem, uint32_t addr, void *buf, size_t len)
{
    return sgx_mem_read(mem, addr, buf, len);
}

/*
 * a linear texture with a stride wider than its rows reads each row on its own: the padding need not be mapped. the
 * rows land to_stride bytes apart.
 * a tiled swap buffer sampled through the bif has a 1024 texel stride over a 640 texel image, and only the
 * pages under the image are mapped in each band
 */
static bool read_rows(const SGXMem *mem, uint32_t addr, uint8_t *buf, size_t stride, size_t to_stride, size_t row,
                      uint32_t h)
{
    if (row == stride) {
        return read_bytes(mem, addr, buf, stride * h);
    }
    if (to_stride != row) {
        memset(buf, 0, to_stride * (h - 1) + row);
    }
    for (uint32_t y = 0; y < h; y++) {
        if (!read_bytes(mem, addr + (uint32_t)(y * stride), buf + y * to_stride, row)) {
            return false;
        }
    }
    return true;
}

/* the row length in texels of a linear level as read_level returns it: 32 bit texels lose the stride's padding, a pair
 * of smaller ones may share chroma across it */
static uint32_t raw_pitch(const SGXTexture *t, uint32_t w)
{
    return texel_bytes(t->format) == 4 ? w : t->pitch;
}

/* reads the stored bytes of one face's level of size w x h at addr into a new buffer (*raw, *len) */
static bool read_level(const SGXMem *mem, const SGXTexture *t, uint32_t addr, uint32_t w, uint32_t h,
                       uint8_t **out_raw, size_t *out_len, char *err, size_t errlen)
{
    size_t bytes = level_bytes(t->format, w, h);
    uint32_t bpp = texel_bytes(t->format);
    uint8_t *raw;

    if (t->layout == TEXLAYOUT_LINEAR || t->layout == TEXLAYOUT_SURFACE) {
        if (block_format(t->format)) {
            snprintf(err, errlen, "block format %#x in linear layout", t->format);
            return false;
        }
        if (t->layout == TEXLAYOUT_SURFACE) {
            /* up to the last texel of the last block row's rightmost block that holds a row of the image */
            uint32_t across = (t->pitch + SGX_BLOCK_PIXELS - 1) / SGX_BLOCK_PIXELS;

            bytes = ((size_t)sgx_block_index(across * SGX_BLOCK_PIXELS - 1, h - 1, t->pitch) + 1) * bpp;
        } else {
            bytes = (size_t)raw_pitch(t, w) * bpp * (h - 1) + (size_t)stored_width(t->format, w) * bpp;
        }
    }
    raw = malloc(bytes);
    if (!raw || !(t->layout == TEXLAYOUT_LINEAR ? read_rows(mem, addr, raw, (size_t)t->pitch * bpp,
                                                            (size_t)raw_pitch(t, w) * bpp,
                                                            (size_t)stored_width(t->format, w) * bpp, h)
                                                : read_bytes(mem, addr, raw, bytes))) {
        snprintf(err, errlen, "texture at %#x (%zu bytes) unmapped", addr, bytes);
        free(raw);
        return false;
    }
    *out_raw = raw;
    *out_len = bytes;
    return true;
}

/*
 * n consecutive 32 bit texels: every output byte is one of the texel's bytes, 0 or 255. render targets come back as
 * such textures in each step of a blur, so they decode in bulk
 */
__attribute__((optimize("O3")))
static void swizzle_words(const SGXTexture *t, const uint8_t *from, uint32_t *to, uint32_t n)
{
    uint32_t shift[4], keep[4], set = 0;

    for (int i = 0; i < 4; i++) {
        keep[i] = t->lane[i] < 4 ? 0xffu : 0;
        shift[i] = t->lane[i] < 4 ? 8u * t->lane[i] : 0;
        set |= t->lane[i] == LANE_1 ? 0xffu << (8 * i) : 0;
    }
    for (uint32_t k = 0; k < n; k++) {
        uint32_t v = ((const Texel32 *)from)[k];

        to[k] = set | (v >> shift[0] & keep[0]) | (v >> shift[1] & keep[1]) << 8 | (v >> shift[2] & keep[2]) << 16 |
                (v >> shift[3] & keep[3]) << 24;
    }
}

/* a linear or blocked image of 32 bit texels a row or a block's row at a time */
static void decode_words(const SGXTexture *t, const uint8_t *raw, uint32_t w, uint32_t h, uint32_t *out)
{
    bool linear = t->layout == TEXLAYOUT_LINEAR;

    for (uint32_t y = 0; y < h; y++) {
        for (uint32_t x = 0, n; x < w; x += n) {
            size_t idx = linear ? (size_t)y * raw_pitch(t, w) : sgx_block_index(x, y, t->pitch);

            n = linear || w - x < SGX_BLOCK_PIXELS ? w - x : SGX_BLOCK_PIXELS;
            swizzle_words(t, raw + idx * 4, out + (size_t)y * w + x, n);
        }
    }
}

/* decodes one face's level of size w x h from the bytes read_level returned */
static void decode_texels(const SGXTexture *t, const uint8_t *raw, uint32_t w, uint32_t h, uint32_t *out)
{
    uint32_t bpp = texel_bytes(t->format);

    if (t->format == TEXFMT_PVRTC2 || t->format == TEXFMT_PVRTC4) {
        sgx_tex_decode_pvrtc(raw, w, h, t->format == TEXFMT_PVRTC2, out);
    } else if (t->rgba && (t->format == TEXFMT_BGRA8888 || t->format == TEXFMT_RGBA8888) &&
               (t->layout == TEXLAYOUT_LINEAR || t->layout == TEXLAYOUT_SURFACE)) {
        decode_words(t, raw, w, h, out);
    } else if (block_format(t->format)) {
        /* dxt and etc1 blocks, 4 x 4 texels, in the twiddled order of the block grid */
        uint32_t bw = (w + 3) / 4, bh = (h + 3) / 4, bsize = t->format == TEXFMT_DXT1 || t->format == TEXFMT_ETC1 ? 8 : 16;

        for (uint32_t by = 0; by < bh; by++) {
            for (uint32_t bx = 0; bx < bw; bx++) {
                uint32_t px[16];
                size_t idx = bw == 1 || bh == 1 ? (size_t)by * bw + bx : sgx_twiddle_index(bx, by, bw, bh);
                const uint8_t *p = raw + bsize * idx;

                if (t->format == TEXFMT_ETC1) {
                    sgx_tex_decode_etc1_block(p, px);
                } else {
                    decode_dxt_block(p, t->format, px);
                }
                for (uint32_t k = 0; k < 16; k++) {
                    uint32_t x = bx * 4 + k % 4, y = by * 4 + k / 4;

                    if (x < w && y < h) {
                        out[(size_t)y * w + x] = px[k];
                    }
                }
            }
        }
    } else {
        for (uint32_t y = 0; y < h; y++) {
            for (uint32_t x = 0; x < w; x++) {
                size_t idx;
                uint32_t v = 0;

                if (t->layout == TEXLAYOUT_LINEAR) {
                    idx = (size_t)y * raw_pitch(t, w) + x;
                } else if (t->layout == TEXLAYOUT_SURFACE) {
                    idx = sgx_block_index(x, y, t->pitch);
                } else {
                    idx = sgx_twiddle_index(x, y, w, h);
                }
                if (t->format == TEXFMT_YUY2 || t->format == TEXFMT_UYVY) {
                    /* a pair of texels shares its chroma: y0 u y1 v (yuy2) or u y0 v y1 (uyvy). gl's red is cr, green
                     * y and blue cb. the 535's order in the register is not captured: blue in byte 0 is a guess */
                    const uint8_t *q = raw + (idx & ~(size_t)1) * 2;
                    uint32_t luma, cb, cr;

                    if (t->format == TEXFMT_YUY2) {
                        luma = q[(idx & 1) * 2];
                        cb = q[1];
                        cr = q[3];
                    } else {
                        luma = q[(idx & 1) * 2 + 1];
                        cb = q[0];
                        cr = q[2];
                    }
                    out[(size_t)y * w + x] = t->rgba ? cr | luma << 8 | cb << 16 | 0xffu << 24
                                                     : cb | luma << 8 | cr << 16 | 0xffu << 24;
                    continue;
                }
                if (t->float_bits) {
                    /* kept as stored, the sample picks its channels */
                    uint32_t *to = &out[((size_t)y * w + x) * sgx_tex_texel_words(t)];

                    *to = 0;
                    memcpy(to, raw + idx * bpp, bpp);
                    continue;
                }
                memcpy(&v, raw + idx * bpp, bpp);
                if (t->rgba) {
                    out[(size_t)y * w + x] = swizzle_texel(t, v);
                    continue;
                }
                if (t->replicate) {
                    /* the driver's l8 program takes rgb from the texel and alpha from a constant */
                    v &= 0xff;
                    out[(size_t)y * w + x] = v | v << 8 | v << 16 | 0xffu << 24;
                    continue;
                }
                out[(size_t)y * w + x] = convert_texel(t->format, v);
            }
        }
    }
}

/*
 * the sgx543's texture words, which are the ps vita's (vita3k's SceGxmTexture) and match what ios 7's driver writes:
 * T0 as the 535's, except in a strided texture, where the mip and lod fields hold the stride; T1 size, base format
 * and layout; T3 b28-30 the swizzle. the names give the channel of a, b, g and r, high bits of a texel first
 */
static bool parse_words_543(SGXTexture *t, const uint32_t w[4], char *err, size_t errlen)
{
#define LANES(r, g, b, a) { r, g, b, a }
#define Z LANE_0
#define O LANE_1
    /* r, g, b and a of each swizzle, by the format's channel count: abgr argb rgba bgra 1bgr 1rgb rgb1 bgr1 */
    static const uint8_t four[8][4] = {
        LANES(0, 1, 2, 3), LANES(2, 1, 0, 3), LANES(3, 2, 1, 0), LANES(1, 2, 3, 0),
        LANES(0, 1, 2, O), LANES(2, 1, 0, O), LANES(3, 2, 1, O), LANES(1, 2, 3, O),
    };
    /* r 000r 111r rrrr 0rrr 1rrr r000 r111 */
    static const uint8_t one[8][4] = {
        LANES(0, Z, Z, Z), LANES(0, Z, Z, Z), LANES(0, O, O, O), LANES(0, 0, 0, 0),
        LANES(0, 0, 0, Z), LANES(0, 0, 0, O), LANES(Z, Z, Z, 0), LANES(O, O, O, 0),
    };
    /* gr 00gr grrr rggg grgr 00rg */
    static const uint8_t two[6][4] = {
        LANES(0, 1, Z, Z), LANES(0, 1, Z, Z), LANES(0, 0, 0, 1), LANES(1, 1, 1, 0), LANES(0, 1, 0, 1),
        LANES(1, 0, Z, Z),
    };
#undef O
#undef Z
#undef LANES
    enum { TYPE_TWIDDLED = 0, TYPE_CUBE = 2, TYPE_LINEAR = 3, TYPE_TILED = 4, TYPE_STRIDED = 6 };
    uint32_t t0 = w[0], t1 = w[1], type = t1 >> 29, swz = w[3] >> 28 & 7;
    uint32_t base = (t1 >> 24 & 0x1f) | (t0 >> 31) << 5;
    const uint8_t *lane = NULL;
    bool block = false;

    memcpy(t->words, w, sizeof(t->words));
    t->rgba = true;
    t->filterable = true;
    t->address = w[2] & ~3u;
    switch (base) {
    case 0x00:
        t->format = TEXFMT_8;
        lane = one[swz];
        break;
    case 0x02:
        t->format = TEXFMT_ARGB4444;
        lane = four[swz];
        break;
    case 0x04:
        t->format = TEXFMT_ARGB1555;
        lane = four[swz];
        break;
    case 0x05:
        /* no fourth channel, so only the swizzles that give 1 for alpha make sense: 1bgr and 1rgb */
        t->format = TEXFMT_RGB565;
        lane = swz == 4 || swz == 5 ? four[swz] : NULL;
        break;
    case 0x07:
        t->format = TEXFMT_88;
        lane = swz < 6 ? two[swz] : NULL;
        break;
    case 0x0c:
        t->format = TEXFMT_BGRA8888;
        lane = four[swz];
        break;
    /* one and two channel floats. the driver spreads them over r, g, b and a in the shader and never sets a swizzle, and
     * it stores three and four channel 32 bit textures as two of these, one plane behind the other */
    case 0x0b:
    case 0x12:
        t->format = base == 0x0b ? TEXFMT_F16 : TEXFMT_F32;
        t->float_bits = base == 0x0b ? 16 : 32;
        t->chans = 1;
        lane = swz ? NULL : one[0];
        break;
    case 0x11:
    case 0x1e:
        t->format = base == 0x11 ? TEXFMT_F16X2 : TEXFMT_F32X2;
        t->float_bits = base == 0x11 ? 16 : 32;
        t->chans = 2;
        lane = swz ? NULL : two[0];
        break;
    case 0x1b:
        t->format = TEXFMT_F16X4;
        t->float_bits = 16;
        t->chans = 4;
        lane = four[swz];
        break;
    case 0x32:
        /* 4:2:2 pairs in rows, the one layout the driver gives them. the decoder orders the channels itself */
        t->format = swz == 1 ? TEXFMT_UYVY : TEXFMT_YUY2;
        lane = type == TYPE_STRIDED && (swz == 1 || swz == 3) ? four[0] : NULL;
        break;
    case 0x20:
    case 0x21:
    case 0x25:
    case 0x26:
    case 0x27: {
        static const uint32_t formats[8] = { TEXFMT_PVRTC2, TEXFMT_PVRTC4, 0, 0, 0, TEXFMT_DXT1, TEXFMT_DXT3,
                                             TEXFMT_DXT5 };

        /* the driver gives its compressed rgba formats code 2 and rgb code 5. the decoders return b in byte 0 */
        t->format = formats[base & 7];
        lane = swz == 2 ? four[1] : (swz == 5 ? four[5] : NULL);
        block = true;
        break;
    }
    default:
        break;
    }
    if (!lane) {
        snprintf(err, errlen, "sgx543 texture format %#x swizzle %u is not modelled", base, swz);
        return false;
    }
    memcpy(t->lane, lane, sizeof(t->lane));
    if (t0 >> 27 & 3) {
        snprintf(err, errlen, "sgx543 texture with a gamma ramp is not modelled");
        return false;
    }
    t->mag_linear = t0 >> 12 & 1;
    t->levels = t->faces = 1;
    t->width = (t1 >> 12 & 0xfff) + 1;
    t->height = (t1 & 0xfff) + 1;
    t->wrap_s = t0 >> 6 & 7;
    t->wrap_t = t0 >> 3 & 7;
    t->wrap_r = 2;
    if (type == TYPE_STRIDED) {
        /* a stride in dwords less one: b9-11, b17-26, b1-2 from the lowest bit up */
        uint32_t stride = ((t0 >> 9 & 7) | (t0 >> 17 & 0x3ff) << 3 | (t0 >> 1 & 3) << 13) + 1;

        t->layout = TEXLAYOUT_LINEAR;
        t->pitch = stride * 4 / (block ? 1 : texel_bytes(t->format));
        t->min_linear = t->mag_linear;
        if (stride * 4 > TEX543_MAX_STRIDE) {
            snprintf(err, errlen, "sgx543 texture stride of %u bytes is too large", stride * 4);
            return false;
        }
    } else {
        t->min_linear = (t0 >> 10 & 3) == 1 || (t0 >> 10 & 3) == 2;
        t->mip_linear = t0 >> 9 & 1;
        t->lod_bias = ((float)(t0 >> 21 & 0x3f) - 31.0f) / 8.0f;
        switch (type) {
        case TYPE_CUBE:
            t->faces = 6;
            /* fall through */
        case TYPE_TWIDDLED: {
            uint32_t chain = 1;

            t->layout = type == TYPE_CUBE ? TEXLAYOUT_CUBE : TEXLAYOUT_TWIDDLED;
            t->width = 1u << (t1 >> 16 & 0xf);
            t->height = 1u << (t1 & 0xf);
            t->pitch = t->width;
            t->mipmapped = (t0 >> 17 & 0xf) != 0xf;
            for (uint32_t d = t->width > t->height ? t->width : t->height; d > 1 && chain < TEX_MAX_LEVELS; d /= 2) {
                chain++;
            }
            if (t->mipmapped) {
                t->levels = (t0 >> 17 & 0xf) + 1;
                t->levels = t->levels > chain ? chain : t->levels;
            }
            break;
        }
        case TYPE_LINEAR:
            t->layout = TEXLAYOUT_LINEAR;
            t->pitch = (t->width + 7) & ~7u;
            break;
        case TYPE_TILED:
            t->layout = TEXLAYOUT_SURFACE;
            t->pitch = (t->width + 31) & ~31u;
            break;
        default:
            snprintf(err, errlen, "sgx543 texture layout %u is not modelled", type);
            return false;
        }
        if (!t->mipmapped) {
            t->lod_bias = 0.0f;  /* the driver leaves the field 0, which would read as a bias of -4 */
        }
    }
    if (t->wrap_s > 3 || t->wrap_t > 3 || t->width > 4096 || t->height > 4096 || t->pitch < t->width) {
        snprintf(err, errlen, "sgx543 texture %ux%u pitch %u wrap %u %u is not modelled", t->width, t->height, t->pitch,
                 t->wrap_s, t->wrap_t);
        return false;
    }
    return true;
}

static void decode_level(const SGXTexture *t, const uint8_t *raw, uint32_t w, uint32_t h, uint32_t *out)
{
    decode_texels(t, raw, w, h, out);
    if (t->rgba && block_format(t->format)) {
        for (size_t i = 0; i < (size_t)w * h; i++) {
            out[i] = swizzle_texel(t, out[i]);
        }
    }
}

/* reads the control words into the texture's parameters (no memory access) */
static bool parse_words(SGXTexture *t, const uint32_t w[4], char *err, size_t errlen)
{
    uint32_t t0 = w[0], t1 = w[1];

    memcpy(t->words, w, sizeof(t->words));
    t->format = t1 >> 24 & 0x1f;
    t->layout = t1 >> 29;
    t->address = w[2];
    if (t->layout == TEXLAYOUT_LINEAR || t->layout == TEXLAYOUT_SURFACE) {
        t->width = (t1 >> 12 & 0xfff) + 1;
        t->height = (t1 & 0xfff) + 1;
    } else if (t->layout <= TEXLAYOUT_CUBE) {
        t->width = 1u << (t1 >> 16 & 0xf);
        t->height = 1u << (t1 & 0xf);
    } else {
        snprintf(err, errlen, "texture layout %u is not modelled", t->layout);
        return false;
    }
    if (t->format == TEXFMT_PVRTCII2 || t->format == TEXFMT_PVRTCII4) {
        /* the 535's gl driver has the codes, but ios 5 exposes no pvrtc-ii extension on this gpu */
        snprintf(err, errlen, "pvrtc-ii format %#x is not modelled", t->format);
        return false;
    }
    if (!texel_bytes(t->format) && !block_format(t->format)) {
        snprintf(err, errlen, "texture format %#x is not modelled", t->format);
        return false;
    }
    t->filterable = t->format != TEXFMT_F16 && t->format != TEXFMT_F16X2 && t->format != TEXFMT_F32;
    t->replicate = t->format == TEXFMT_8 && (t0 >> 30 & 1);
    t->min_linear = t0 >> 10 & 1;
    t->mag_linear = t0 >> 12 & 1;
    t->mip_linear = t0 >> 9 & 1;
    if (t->layout == TEXLAYOUT_LINEAR) {
        /* the stride in dwords: b0-8 and b18-20 hold pitch - 1; wrap bits do not exist here */
        uint32_t dwords = ((t0 & 0x1ff) | (t0 >> 18 & 7) << 9) + 1;

        t->pitch = dwords * 4 / texel_bytes(t->format);
        t->wrap_s = t->wrap_t = t->wrap_r = 2;
        t->mipmapped = false;
    } else {
        t->pitch = t->layout == TEXLAYOUT_SURFACE ? (t->width + 31) & ~31u : t->width;
        t->wrap_s = t0 >> 6 & 3;
        t->wrap_t = t0 >> 3 & 3;
        t->wrap_r = t0 & 3;
        t->mipmapped = t->layout != TEXLAYOUT_SURFACE && (t0 >> 17 & 0xf) != 0xf;
    }
    t->levels = 1;
    if (t->mipmapped) {
        uint32_t chain = 1, w0 = t->width, h0 = t->height;

        while ((w0 > 1 || h0 > 1) && chain < TEX_MAX_LEVELS) {
            w0 = w0 > 1 ? w0 / 2 : 1;
            h0 = h0 > 1 ? h0 / 2 : 1;
            chain++;
        }
        t->levels = (t0 >> 17 & 0xf) + 1;
        t->levels = t->levels > chain ? chain : t->levels;
    }
    t->lod_bias = ((float)(t0 >> 21 & 0x1f) - 31.0f) / 8.0f;
    t->faces = t->layout == TEXLAYOUT_CUBE ? 6 : 1;
    if (t->width > 4096 || t->height > 4096) {
        snprintf(err, errlen, "texture %ux%u too large", t->width, t->height);
        return false;
    }
    return true;
}

static void free_texture(SGXTexture *t)
{
    for (uint32_t f = 0; f < TEX_MAX_FACES; f++) {
        for (uint32_t l = 0; l < TEX_MAX_LEVELS; l++) {
            free(t->data[f][l]);
        }
    }
    free(t);
}

/*
 * a 64 bit hash of a texture's bytes: four independent multiply lanes over 8 byte words, so it runs near memory
 * speed. it only has to tell a rewritten texture from the one stored, not resist an adversary
 */
static uint64_t hash_mix(uint64_t h, uint64_t v)
{
    h ^= v;
    h *= 0x9e3779b97f4a7c15ull;
    return h ^ (h >> 29);
}

static uint64_t hash_bytes(uint64_t seed, const uint8_t *p, size_t len)
{
    uint64_t lane[4] = { seed, seed ^ 0x6a09e667f3bcc909ull, seed ^ 0xbb67ae8584caa73bull, seed ^ 0x3c6ef372fe94f82bull };
    size_t i = 0;

    for (; i + 32 <= len; i += 32) {
        for (int k = 0; k < 4; k++) {
            uint64_t v;

            memcpy(&v, p + i + 8 * k, 8);
            lane[k] = hash_mix(lane[k], v);
        }
    }
    for (; i < len; i++) {
        lane[0] = hash_mix(lane[0], p[i]);
    }
    return hash_mix(hash_mix(hash_mix(hash_mix(len, lane[0]), lane[1]), lane[2]), lane[3]);
}

typedef struct StoreEntry {
    SGXTexture *tex;
    uint64_t hash;
    uint64_t used;   /* store clock at the last lookup, for the least recently used eviction */
    size_t bytes;    /* decoded size */
    uint32_t refs;   /* renders holding it */
} StoreEntry;

struct SGXTexStore {
    pthread_mutex_t lock;
    StoreEntry *e;
    size_t n, cap;
    size_t bytes, limit;
    uint64_t clock, hits, misses;
};

SGXTexStore *sgx_tex_store_new(size_t limit)
{
    SGXTexStore *s = calloc(1, sizeof(*s));

    if (s) {
        pthread_mutex_init(&s->lock, NULL);
        s->limit = limit;
    }
    return s;
}

void sgx_tex_store_free(SGXTexStore *s)
{
    if (!s) {
        return;
    }
    for (size_t i = 0; i < s->n; i++) {
        free_texture(s->e[i].tex);
    }
    free(s->e);
    pthread_mutex_destroy(&s->lock);
    free(s);
}

void sgx_tex_store_counts(SGXTexStore *s, uint64_t *hits, uint64_t *misses)
{
    pthread_mutex_lock(&s->lock);
    *hits = s->hits;
    *misses = s->misses;
    pthread_mutex_unlock(&s->lock);
}

/* drops unheld entries, oldest first, until the store fits its limit; called with the lock held */
static void store_evict(SGXTexStore *s)
{
    while (s->bytes > s->limit) {
        size_t victim = SIZE_MAX;

        for (size_t i = 0; i < s->n; i++) {
            if (!s->e[i].refs && (victim == SIZE_MAX || s->e[i].used < s->e[victim].used)) {
                victim = i;
            }
        }
        if (victim == SIZE_MAX) {
            return;
        }
        s->bytes -= s->e[victim].bytes;
        free_texture(s->e[victim].tex);
        s->e[victim] = s->e[--s->n];
    }
}

/* the held stored texture of these words and bytes, or NULL */
static SGXTexture *store_take(SGXTexStore *s, const uint32_t words[4], uint64_t hash)
{
    SGXTexture *t = NULL;

    pthread_mutex_lock(&s->lock);
    for (size_t i = 0; i < s->n; i++) {
        StoreEntry *e = &s->e[i];

        if (e->hash == hash && e->tex->words[0] == words[0] && e->tex->words[1] == words[1] &&
            e->tex->words[2] == words[2]) {
            e->refs++;
            e->used = ++s->clock;
            s->hits++;
            t = e->tex;
            break;
        }
    }
    pthread_mutex_unlock(&s->lock);
    return t;
}

/* hands a new decode to the store, held by the caller; false (the caller keeps it) when out of memory */
static bool store_put(SGXTexStore *s, SGXTexture *t, uint64_t hash, size_t bytes)
{
    bool ok = true;

    pthread_mutex_lock(&s->lock);
    s->misses++;
    if (s->n == s->cap) {
        size_t cap = s->cap ? s->cap * 2 : 64;
        StoreEntry *e = realloc(s->e, cap * sizeof(*e));

        if (!e) {
            ok = false;
        } else {
            s->e = e;
            s->cap = cap;
        }
    }
    if (ok) {
        s->e[s->n++] = (StoreEntry){ .tex = t, .hash = hash, .used = ++s->clock, .bytes = bytes, .refs = 1 };
        s->bytes += bytes;
        store_evict(s);
    }
    pthread_mutex_unlock(&s->lock);
    return ok;
}

/* gives back a render's hold on a stored texture; false when the store does not know it */
static bool store_release(SGXTexStore *s, const SGXTexture *t)
{
    bool found = false;

    pthread_mutex_lock(&s->lock);
    for (size_t i = 0; i < s->n; i++) {
        if (s->e[i].tex == t) {
            if (s->e[i].refs) {
                s->e[i].refs--;
            }
            found = true;
            break;
        }
    }
    if (found) {
        store_evict(s);
    }
    pthread_mutex_unlock(&s->lock);
    return found;
}

/*
 * reads every level of every face, then takes the store's decode of those bytes or decodes them. the result
 * belongs to the store when the store knows it (sgx_tex_cache_free releases it), else to the caller
 */
/* serials of decoded textures; 0 is never handed out */
static uint64_t next_serial;

static SGXTexture *decode_texture(SGXTexCache *c, const uint32_t words[4], char *err, size_t errlen)
{
    const SGXMem *mem = c->mem;
    SGXCore core = c->core;
    SGXTexStore *store = c->store;
    SGXTexture *t = calloc(1, sizeof(*t)), *hit;
    uint8_t *raw[TEX_MAX_FACES][TEX_MAX_LEVELS] = { { NULL } };
    size_t len[TEX_MAX_FACES][TEX_MAX_LEVELS] = { { 0 } };
    uint32_t addr;
    size_t chain = 0, decoded = 0, image = 0;
    uint64_t hash;
    bool ok = true;

    if (!t || !(core == SGX_CORE_543 ? parse_words_543 : parse_words)(t, words, err, errlen)) {
        free(t);
        return NULL;
    }
    for (uint32_t l = 0; l < t->levels; l++) {
        uint32_t lw = t->width >> l ? t->width >> l : 1, lh = t->height >> l ? t->height >> l : 1;

        chain += level_bytes(t->format, lw, lh);
        image += (size_t)lw * lh * 4 * sgx_tex_texel_words(t) * t->faces;
    }
    if (core == SGX_CORE_543) {
        if (image > c->budget) {
            snprintf(err, errlen, "textures of one render decode to more than %zu bytes", TEX543_BUDGET);
            free(t);
            return NULL;
        }
        c->budget -= image;
    }
    addr = t->address;
    /* the swizzle changes the sgx543's decoded image, not only the sample */
    hash = hash_bytes(((uint64_t)words[1] << 32 | words[0]) ^ words[2] ^
                      (core == SGX_CORE_543 ? (uint64_t)(words[3] >> 28 & 7) << 40 : 0), NULL, 0);
    for (uint32_t f = 0; ok && f < t->faces; f++) {
        uint32_t level_addr = addr;

        for (uint32_t l = 0; ok && l < t->levels; l++) {
            uint32_t lw = t->width >> l ? t->width >> l : 1, lh = t->height >> l ? t->height >> l : 1;

            ok = read_level(mem, t, level_addr, lw, lh, &raw[f][l], &len[f][l], err, errlen);
            if (ok) {
                hash = hash_bytes(hash, raw[f][l], len[f][l]);
                decoded += (size_t)lw * lh * 4 * sgx_tex_texel_words(t);
            }
            level_addr += (uint32_t)level_bytes(t->format, lw, lh);
        }
        if (t->faces > 1) {
            /* faces follow each other: packed below one 16 x 16 tile, 0x800 aligned above (TEX.md 8) */
            size_t stride = chain;

            if (t->width >= 16 && t->height >= 16) {
                stride = (stride + 0x7ff) & ~(size_t)0x7ff;
            }
            addr += (uint32_t)stride;
        }
    }
    hit = ok && store ? store_take(store, words, hash) : NULL;
    for (uint32_t f = 0; ok && !hit && f < t->faces; f++) {
        for (uint32_t l = 0; ok && l < t->levels; l++) {
            uint32_t lw = t->width >> l ? t->width >> l : 1, lh = t->height >> l ? t->height >> l : 1;

            t->data[f][l] = malloc((size_t)lw * lh * 4 * sgx_tex_texel_words(t));
            if (!t->data[f][l]) {
                snprintf(err, errlen, "out of memory decoding a %u x %u texture", lw, lh);
                ok = false;
            } else {
                decode_level(t, raw[f][l], lw, lh, t->data[f][l]);
            }
        }
    }
    for (uint32_t f = 0; f < TEX_MAX_FACES; f++) {
        for (uint32_t l = 0; l < TEX_MAX_LEVELS; l++) {
            free(raw[f][l]);
        }
    }
    if (hit || !ok) {
        free_texture(t);
        return hit;
    }
    t->serial = __atomic_add_fetch(&next_serial, 1, __ATOMIC_RELAXED);
    if (store) {
        /* out of memory for the entry leaves the texture to this render alone */
        store_put(store, t, hash, decoded);
    }
    return t;
}

void sgx_tex_cache_init(SGXTexCache *c, const SGXMem *mem, SGXCore core, SGXTexStore *store)
{
    memset(c, 0, sizeof(*c));
    pthread_mutex_init(&c->lock, NULL);
    c->mem = mem;
    c->core = core;
    c->store = store;
    c->budget = TEX543_BUDGET;
}

void sgx_tex_cache_free(SGXTexCache *c)
{
    for (uint32_t i = 0; i < c->count; i++) {
        /* a texture the store does not know was decoded for this render alone */
        if (!c->store || !store_release(c->store, c->tex[i])) {
            free_texture(c->tex[i]);
        }
    }
    pthread_mutex_destroy(&c->lock);
    c->count = 0;
}

/* the words that decide the decoded image: T3 is the sample's half, except the sgx543's swizzle */
static bool same_image(SGXCore core, const uint32_t a[4], const uint32_t b[4])
{
    return a[0] == b[0] && a[1] == b[1] && a[2] == b[2] &&
           (core == SGX_CORE_535 || !((a[3] ^ b[3]) & 0x70000000u));
}

static const SGXTexture *find(SGXTexCache *c, const uint32_t words[4], uint32_t from, uint32_t to)
{
    for (uint32_t i = from; i < to; i++) {
        if (same_image(c->core, c->tex[i]->words, words)) {
            return c->tex[i];
        }
    }
    return NULL;
}

const SGXTexture *sgx_tex_get(SGXTexCache *c, const uint32_t words[4], char *err, size_t errlen)
{
    uint32_t seen = __atomic_load_n(&c->count, __ATOMIC_ACQUIRE);
    const SGXTexture *hit = find(c, words, 0, seen);
    SGXTexture *t;

    if (hit) {
        return hit;
    }
    pthread_mutex_lock(&c->lock);
    /* another thread may have decoded it since the lock free look */
    hit = find(c, words, seen, c->count);
    if (hit) {
        pthread_mutex_unlock(&c->lock);
        return hit;
    }
    if (c->count == TEX_CACHE_MAX) {
        pthread_mutex_unlock(&c->lock);
        snprintf(err, errlen, "more than %u textures in one render", TEX_CACHE_MAX);
        return NULL;
    }
    t = decode_texture(c, words, err, errlen);
    if (t) {
        c->tex[c->count] = t;
        __atomic_store_n(&c->count, c->count + 1, __ATOMIC_RELEASE);
    }
    pthread_mutex_unlock(&c->lock);
    return t;
}

/* a texel coordinate wrapped into [0, size) */
static int wrap_coord(int i, int size, uint32_t mode)
{
    switch (mode) {
    case 0:
        i %= size;
        return i < 0 ? i + size : i;
    case 1: {
        int period = 2 * size, m = i % period;

        m = m < 0 ? m + period : m;
        return m < size ? m : period - 1 - m;
    }
    case 3:
        /* mirror once: mirrored below 0, clamped beyond the mirrored copy */
        i = i < 0 ? -1 - i : i;
        return i >= size ? size - 1 : i;
    default:
        return i < 0 ? 0 : (i >= size ? size - 1 : i);
    }
}

static const uint32_t *fetch_texel(const SGXTexture *t, uint32_t face, uint32_t level, int x, int y)
{
    uint32_t w = t->width >> level ? t->width >> level : 1, h = t->height >> level ? t->height >> level : 1;

    x = wrap_coord(x, (int)w, t->wrap_s);
    y = wrap_coord(y, (int)h, t->wrap_t);
    return &t->data[face][level][((size_t)y * w + (uint32_t)x) * sgx_tex_texel_words(t)];
}

static uint32_t fetch(const SGXTexture *t, uint32_t face, uint32_t level, int x, int y)
{
    return *fetch_texel(t, face, level, x, y);
}

/* r, g, b and a of a float texel */
static void fetch_floats(const SGXTexture *t, uint32_t face, uint32_t level, int x, int y, float out[4])
{
    const uint32_t *texel = fetch_texel(t, face, level, x, y);

    for (int c = 0; c < 4; c++) {
        uint8_t lane = t->lane[c];

        if (lane > 3) {
            out[c] = lane == LANE_1 ? 1.0f : 0.0f;
        } else if (t->float_bits == 16) {
            out[c] = usse_f16_to_f32(texel[lane >> 1] >> (16 * (lane & 1)) & 0xffff);
        } else {
            memcpy(&out[c], &texel[lane], sizeof(out[c]));
        }
    }
}

/* one level's sample: nearest, or bilinear per byte channel */
static void sample_level(const SGXTexture *t, uint32_t face, uint32_t level, float s, float tt, bool linear,
                         float out[4], uint32_t *raw)
{
    uint32_t w = t->width >> level ? t->width >> level : 1, h = t->height >> level ? t->height >> level : 1;
    float fx = s * (float)w, fy = tt * (float)h;

    if (t->float_bits) {
        float v[4][4], bx = fx - 0.5f, by = fy - 0.5f, px = bx - floorf(bx), py = by - floorf(by);

        if (!linear) {
            /* apart from the sums below, which would turn an infinite texel into a nan */
            fetch_floats(t, face, level, (int)floorf(fx), (int)floorf(fy), out);
            return;
        }
        for (int i = 0; i < 4; i++) {
            fetch_floats(t, face, level, (int)floorf(bx) + (i & 1), (int)floorf(by) + (i >> 1), v[i]);
        }
        for (int c = 0; c < 4; c++) {
            out[c] = (v[0][c] * (1 - px) + v[1][c] * px) * (1 - py) + (v[2][c] * (1 - px) + v[3][c] * px) * py;
        }
        return;
    }
    if (!linear || !t->filterable) {
        uint32_t v = fetch(t, face, level, (int)floorf(fx), (int)floorf(fy));

        *raw = v;
        for (int c = 0; c < 4; c++) {
            out[c] = (float)(v >> (8 * c) & 0xff);
        }
        return;
    }
    fx -= 0.5f;
    fy -= 0.5f;
    int x0 = (int)floorf(fx), y0 = (int)floorf(fy);
    float ax = fx - (float)x0, ay = fy - (float)y0;
    uint32_t t00 = fetch(t, face, level, x0, y0), t10 = fetch(t, face, level, x0 + 1, y0);
    uint32_t t01 = fetch(t, face, level, x0, y0 + 1), t11 = fetch(t, face, level, x0 + 1, y0 + 1);

    *raw = t00;
    for (int c = 0; c < 4; c++) {
        float a = (float)(t00 >> (8 * c) & 0xff) * (1 - ax) + (float)(t10 >> (8 * c) & 0xff) * ax;
        float b = (float)(t01 >> (8 * c) & 0xff) * (1 - ax) + (float)(t11 >> (8 * c) & 0xff) * ax;

        out[c] = a * (1 - ay) + b * ay;
    }
}

/* the cube face of a direction and its 2d coordinates (gl's major axis rule, faces +x -x +y -y +z -z) */
static uint32_t cube_face(const float d[3], float *s, float *t, float *major)
{
    float ax = fabsf(d[0]), ay = fabsf(d[1]), az = fabsf(d[2]), sc, tc, ma;
    uint32_t face;

    if (ax >= ay && ax >= az) {
        face = d[0] >= 0 ? 0 : 1;
        ma = ax;
        sc = d[0] >= 0 ? -d[2] : d[2];
        tc = -d[1];
    } else if (ay >= az) {
        face = d[1] >= 0 ? 2 : 3;
        ma = ay;
        sc = d[0];
        tc = d[1] >= 0 ? d[2] : -d[2];
    } else {
        face = d[2] >= 0 ? 4 : 5;
        ma = az;
        sc = d[2] >= 0 ? d[0] : -d[0];
        tc = -d[1];
    }
    ma = ma == 0.0f ? 1.0f : ma;
    *s = (sc / ma + 1.0f) * 0.5f;
    *t = (tc / ma + 1.0f) * 0.5f;
    *major = ma;
    return face;
}

/*
 * the constants of sgx_tex_log2f as float bits, which the gpu pixel stage (vk/glsl/raster-head.glsl) spells
 * the same way: for c_j = 1 + (j + 1/2) / 16, 1 / c_j and the natural log of the inverse of that float, then
 * 1 / ln 2 and (-1)^(n+1) / n, the coefficients of the series of ln(1 + z)
 */
static const uint32_t log2_invc[16] = {
    0x3f783e10u, 0x3f6a0ea1u, 0x3f5d67c9u, 0x3f520d21u, 0x3f47ce0cu, 0x3f3e82fau, 0x3f360b61u, 0x3f2e4c41u,
    0x3f272f05u, 0x3f20a0a1u, 0x3f1a90e8u, 0x3f14f209u, 0x3f0fb824u, 0x3f0ad8f3u, 0x3f064b8au, 0x3f020821u,
};
static const uint32_t log2_logc[16] = {
    0x3cfc14c8u, 0x3db78694u, 0x3e14aa96u, 0x3e4a92d4u, 0x3e7dc8c6u, 0x3e974716u, 0x3eae8dedu, 0x3ec4d19du,
    0x3eda27bdu, 0x3eeea34fu, 0x3f012a95u, 0x3f0aa61fu, 0x3f13caf0u, 0x3f1c9f07u, 0x3f2527c4u, 0x3f2d6a01u,
};
#define LOG2_LN2INV 0x3fb8aa3bu
static const uint32_t ln1p_coef[5] = { 0x3f800000u, 0xbf000000u, 0x3eaaaaabu, 0xbe800000u, 0x3e4ccccdu };

static float bits_float(uint32_t b)
{
    float f;

    memcpy(&f, &b, sizeof(f));
    return f;
}

/*
 * log2 of a positive finite float with plain adds and multiplies only: libm's log2f is not the same on every
 * host and no gpu's matches it, while these ieee operations round alike everywhere, so the gpu computes the
 * same bits. the mantissa m in [1, 2) is m / c_j times c_j for the c_j of its top four fraction bits, which
 * leaves ln(1 + z) with |z| <= 1/32 for a five term series; a power of two gives its exact exponent
 */
__attribute__((optimize("fp-contract=off")))
float sgx_tex_log2f(float x)
{
    uint32_t b, frac, j;
    int e;
    float m, z, p;

    memcpy(&b, &x, sizeof(b));
    if (!(b >> 23)) {
        /* a subnormal, made normal by an exact scale */
        x *= 8388608.0f;
        memcpy(&b, &x, sizeof(b));
        e = (int)(b >> 23) - 150;
    } else {
        e = (int)(b >> 23) - 127;
    }
    frac = b & 0x7fffffu;
    if (!frac) {
        return (float)e;
    }
    j = frac >> 19;
    m = bits_float(frac | 0x3f800000u);
    z = m * bits_float(log2_invc[j]) - 1.0f;
    p = bits_float(ln1p_coef[4]);
    for (int n = 3; n >= 0; n--) {
        p = p * z + bits_float(ln1p_coef[n]);
    }
    return (float)e + (bits_float(log2_logc[j]) + p * z) * bits_float(LOG2_LN2INV);
}

__attribute__((optimize("fp-contract=off")))
bool sgx_tex_sample(const SGXTexture *t, const USSESampleRequest *req, uint32_t out[4], uint32_t *count)
{
    float s = req->coord[0], tt = req->dim >= 2 ? req->coord[1] : 0.5f, lambda = 0.0f, scale = 1.0f;
    uint32_t face = 0, raw = 0;
    float c0[4], c1[4];
    bool linear;

    if (t->layout == TEXLAYOUT_CUBE) {
        float major;

        face = cube_face(req->coord, &s, &tt, &major);
        scale = 0.5f / major;  /* d(s) = d(direction) / (2 |major|) */
    }
    if (req->lod_mode == 2) {
        lambda = req->lod;
    } else if (req->has_grad && ((t->mipmapped && t->levels > 1) || t->min_linear != t->mag_linear)) {
        /* log2 of the longer gradient as half the log2 of its square, which needs no square root. only a
         * mip chain or a filter that differs between minification and magnification looks at it */
        float ax = req->grad[0] * scale * (float)t->width, ay = req->grad[1] * scale * (float)t->height;
        float bx = req->grad[3] * scale * (float)t->width, by = req->grad[4] * scale * (float)t->height;
        float dx2 = ax * ax + ay * ay, dy2 = bx * bx + by * by;
        float rho2 = dx2 > dy2 ? dx2 : dy2;

        lambda = !(rho2 > 0.0f) ? -1000.0f : (isinf(rho2) ? 1000.0f : 0.5f * sgx_tex_log2f(rho2));
    }
    lambda += t->lod_bias + (req->lod_mode == 1 ? req->lod : 0.0f);
    linear = lambda <= 0.0f ? t->mag_linear : t->min_linear;
    if (req->raw) {
        linear = false;
        lambda = 0.0f;
    }
    if (!t->mipmapped || lambda <= 0.0f || t->levels == 1) {
        sample_level(t, face, 0, s, tt, linear, c0, &raw);
    } else if (!t->mip_linear) {
        /* nearest level: gl's ceil(lambda + 1/2) - 1 */
        float d = ceilf(lambda + 0.5f) - 1.0f;
        uint32_t level = d < 0 ? 0 : (d > (float)(t->levels - 1) ? t->levels - 1 : (uint32_t)d);

        sample_level(t, face, level, s, tt, linear, c0, &raw);
    } else {
        uint32_t l0 = (uint32_t)floorf(lambda), l1;
        float f = lambda - floorf(lambda);

        l0 = l0 > t->levels - 1 ? t->levels - 1 : l0;
        l1 = l0 + 1 > t->levels - 1 ? t->levels - 1 : l0 + 1;
        sample_level(t, face, l0, s, tt, linear, c0, &raw);
        sample_level(t, face, l1, s, tt, linear, c1, &raw);
        for (int c = 0; c < 4; c++) {
            c0[c] = c0[c] * (1 - f) + c1[c] * f;
        }
    }
    if (req->channels) {
        for (int c = 0; c < 4; c++) {
            float v = t->float_bits ? c0[c] : c0[c] / 255.0f;

            memcpy(&out[c], &v, sizeof(v));
        }
        *count = t->float_bits ? t->chans : 4;
        return true;
    }
    if (t->float_bits == 16) {
        return false;  /* its native result was never captured */
    }
    if (t->float_bits) {
        memcpy(out, c0, t->chans * sizeof(c0[0]));
        *count = t->chans;
        return true;
    }
    if (!t->filterable) {
        out[0] = raw;
    } else {
        out[0] = 0;
        for (int c = 0; c < 4; c++) {
            float v = c0[c] + 0.5f;

            out[0] |= (uint32_t)(v < 0 ? 0 : (v > 255 ? 255 : v)) << (8 * c);
        }
    }
    *count = 1;
    return true;
}
