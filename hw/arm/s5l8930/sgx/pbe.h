/*
 * pixel back end of the sgx535: moves a frame between the renderer's linear buffer of 32 bit words and the
 * target surface the end of tile program names
 *
 * the four pbe words, from the guest driver's _SetupPBESidebandWords (IMGSGX535GLDriver 0x36251ccc):
 *   word 0: clip x0 b0-11, clip y0 b12-23; twiddled targets add log2(height / 16) in b24-27 and
 *           log2(width / 16) in b28-31
 *   word 1: clip x1 b0-11, clip y1 b12-23 (inclusive, so the frame is x1 + 1 by y1 + 1)
 *   word 2: b15 always, b16-25 half the pitch in pixels minus one, b26 blocked, b27 twiddled (neither is
 *           linear rows at the pitch), b28-31 the pixel format (_TexFormat* record + 0x40)
 *   word 3: the target address, b0-1 a rotation of the store (see sgx_pbe_rotate)
 *
 * the swap chain is a linear target inside a bif tiled range (bif.h), so in memory it is 4 kb tiles of 16 rows
 * of 256 bytes side by side along a 16 row band, bands pitch * bytes per pixel * 16 apart; the display pipe
 * reads that layout and sgx_pbe_load / sgx_pbe_store write it straight
 *
 * the blocked layout (b26, the driver's surface layout 2, sampled as texture layout 4): blocks of 32 x 32
 * pixels, rows of 32 pixels inside a block, blocks row by row over the pitch rounded up to 32. the guest's
 * glReadPixels reads it that way (its deblocker walks 32 row bands, `_glrGetPassthroughDeblocker`), which the
 * probe's layout case pins pixel for pixel (docs/sgx535.md, session 51)
 */
#ifndef HW_ARM_S5L8930_SGX_PBE_H
#define HW_ARM_S5L8930_SGX_PBE_H

#include "sgx-mem.h"
#include "twiddle.h"

#define SGX_TILE_ROW_BYTES 256u
#define SGX_TILE_ROWS 16u
#define SGX_TILE_BYTES (SGX_TILE_ROW_BYTES * SGX_TILE_ROWS)

/* word 2 b28-31, one per renderable _TexFormat* record */
enum {
    SGX_PBE_BGRA8888 = 0x0,   /* ARGB8888, the frame's own word */
    SGX_PBE_RGBA8888 = 0x1,   /* ABGR8888 and RGB888: r and b swap places in memory */
    SGX_PBE_RGB565 = 0x3,
    SGX_PBE_ARGB1555 = 0x4,
    SGX_PBE_ARGB4444 = 0x5,
    SGX_PBE_RAW32 = 0xb,      /* float and half float chunks: the fragment's dword is stored as it is */
    SGX_PBE_F16X4 = 0x10,     /* sgx543: four half floats, from SGX_PBE_HALVES and not a value of the field */
};

/*
 * word 2 bits no driver sets, for the converted words of an sgx543: its frame has red in byte 0, and memory has blue
 * there when its b20 is set. halves: the frame has two words a pixel, red and green in the first
 */
#define SGX_PBE_FRAME_RGBA 0x1u
#define SGX_PBE_MEMORY_BGRA 0x2u
#define SGX_PBE_HALVES 0x4u

/* tiled is the layout a linear target takes in a bif tiled range, for callers that see memory raw */
enum { SGX_PBE_LINEAR = 0, SGX_PBE_BLOCKED = 1, SGX_PBE_TWIDDLED = 2, SGX_PBE_TILED = 3 };

typedef struct SGXPbeTarget {
    uint32_t addr;
    uint32_t x0, y0, x1, y1;  /* clip rectangle, inclusive */
    uint32_t format;
    uint32_t layout;
    uint32_t pitch;           /* row length in pixels of linear, tiled and blocked targets */
    uint32_t tw_width, tw_height;  /* the power of two size of a twiddled target */
    uint32_t bpp;
    bool swap;                /* red and blue swap places between the frame and format's own order */
    uint32_t rotation;        /* word 3 b0-1, quarter turns of the frame in memory */
} SGXPbeTarget;

/* bytes of one 16 row band of a 4 byte surface width pixels wide in physical memory (what the display reads) */
static inline uint32_t sgx_pbe_band_bytes(uint32_t width)
{
    return (width * 4 + SGX_TILE_ROW_BYTES - 1) / SGX_TILE_ROW_BYTES * SGX_TILE_BYTES;
}

/* the swap chain's band stride: its pitch is the width rounded up to a power of two, so a 640 pixel surface
 * uses 10 of the 16 pages of every 64 kb and the three swap buffers sit 0x3c0000 apart */
static inline uint32_t sgx_pbe_band_stride(uint32_t width)
{
    uint32_t n = sgx_pbe_band_bytes(width), p = SGX_TILE_BYTES;

    while (p < n) {
        p <<= 1;
    }
    return p;
}

static inline bool sgx_pbe_is_blocked(uint32_t word2)
{
    return word2 & 0x04000000u;
}

static inline bool sgx_pbe_is_twiddled(uint32_t word2)
{
    return word2 & 0x08000000u;
}

static inline uint32_t sgx_pbe_format(uint32_t word2)
{
    return word2 >> 28;
}

/* format 1 is the only one with b28 alone: every offscreen target of the captures (0x153f8000) */
static inline bool sgx_pbe_swaps_rb(uint32_t word2)
{
    return sgx_pbe_format(word2) == SGX_PBE_RGBA8888;
}

/* the words of one pixel of the frame */
static inline uint32_t sgx_pbe_pixel_words(uint32_t word2)
{
    return word2 & SGX_PBE_HALVES ? 2 : 1;
}

static inline uint32_t sgx_pbe_pitch(uint32_t word2)
{
    return ((word2 >> 16 & 0x3ffu) + 1) * 2;
}

/*
 * where frame pixel (x, y) of a width x height frame lands in memory under a rotation. the driver picks it from
 * the drawable's orientation (+0xc4, 0x8a7a to 0x8a7d, _sgxSetupRenderPixelEventProgram) for a rotated full
 * screen layer, swaps the frame's width and height for 1 and 3, and moves the address back by the 16 pixel
 * padding of each axis it reverses (_SetupPBESidebandWords: rotation 1 by the padded height in x, 2 by both,
 * 3 by the padded width in y). so the pbe counts a reversed axis from the 16 aligned edge and the address
 * shift cancels the padding: 1 is (h - 1 - y, x), 2 is (w - 1 - x, h - 1 - y), 3 is (y, w - 1 - x) from the
 * real base. no capture has a rotated store; the mapping is the driver's arithmetic
 */
static inline void sgx_pbe_rotate(uint32_t rotation, uint32_t width, uint32_t height, uint32_t x, uint32_t y,
                                  uint32_t *mx, uint32_t *my)
{
    uint32_t wpad = (width + 15u) & ~15u, hpad = (height + 15u) & ~15u;

    switch (rotation & 3) {
    case 1:
        *mx = hpad - 1 - y;
        *my = x;
        break;
    case 2:
        *mx = wpad - 1 - x;
        *my = hpad - 1 - y;
        break;
    case 3:
        *mx = y;
        *my = wpad - 1 - x;
        break;
    default:
        *mx = x;
        *my = y;
        break;
    }
}

/* bytes per pixel of a pbe format, 0 for a format the driver never packs */
uint32_t sgx_pbe_format_bytes(uint32_t format);

/* decodes the four words; NULL on success, otherwise why the target cannot be stored */
const char *sgx_pbe_decode(const uint32_t words[4], SGXPbeTarget *t);

/* converts one stored pixel to the frame's bgra word and back */
uint32_t sgx_pbe_unpack(uint32_t format, uint32_t v);
uint32_t sgx_pbe_pack(uint32_t format, uint32_t bgra);

/*
 * hands span every range of device addresses that storing a width x height frame may write (a range can hold more than
 * is written). false when span returned false, which stops it, or the target reaches past the address space
 */
bool sgx_pbe_target_spans(const SGXPbeTarget *t, uint32_t width, uint32_t height,
                          bool (*span)(void *opaque, uint32_t dva, uint64_t len), void *opaque);

/* loads rows y0 to y1 (half open) of a width x height frame from the target; pixels outside the clip
 * rectangle are left alone */
bool sgx_pbe_target_load(const SGXMem *mem, const SGXPbeTarget *t, uint32_t width, uint32_t height,
                         uint32_t y0, uint32_t y1, uint32_t *pixels);
/* stores rows y0 to y1 of the frame inside the clip rectangle */
bool sgx_pbe_target_store(const SGXMem *mem, const SGXPbeTarget *t, uint32_t width, uint32_t height,
                          uint32_t y0, uint32_t y1, const uint32_t *pixels);

/* the swap chain's layout: tiled bgra at the power of two band stride */
bool sgx_pbe_load(const SGXMem *mem, uint32_t target, uint32_t width, uint32_t height,
                  uint32_t y0, uint32_t y1, uint32_t *pixels);
bool sgx_pbe_store(const SGXMem *mem, uint32_t target, uint32_t width, uint32_t height,
                   uint32_t y0, uint32_t y1, const uint32_t *pixels);

/* decode and transfer in one step; why (may be NULL) receives the reason of a failure */
bool sgx_pbe_surface_load(const SGXMem *mem, const uint32_t words[4], uint32_t width, uint32_t height,
                          uint32_t y0, uint32_t y1, uint32_t *pixels, const char **why);
bool sgx_pbe_surface_store(const SGXMem *mem, const uint32_t words[4], uint32_t width, uint32_t height,
                           uint32_t y0, uint32_t y1, const uint32_t *pixels, const char **why);

#endif
