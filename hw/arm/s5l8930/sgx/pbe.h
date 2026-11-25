/*
 * pixel back end of the sgx535: moves a frame between the renderer's linear bgra buffer and the
 * tiled surface layout the display pipe scans out (displaypipe.c): 4 kb tiles of 16 rows of
 * 256 bytes, laid side by side along a 16 row band, bands one below the other
 */
#ifndef HW_ARM_S5L8930_SGX_PBE_H
#define HW_ARM_S5L8930_SGX_PBE_H

#include "sgx-mem.h"

#define SGX_TILE_ROW_BYTES 256u
#define SGX_TILE_ROWS 16u
#define SGX_TILE_BYTES (SGX_TILE_ROW_BYTES * SGX_TILE_ROWS)

/* bytes of one 16 row band of a surface width pixels wide in physical memory (what the display pipe reads) */
static inline uint32_t sgx_pbe_band_bytes(uint32_t width)
{
    return (width * 4 + SGX_TILE_ROW_BYTES - 1) / SGX_TILE_ROW_BYTES * SGX_TILE_BYTES;
}

/* distance between bands in the sgx address space, which pads each band to a power of two: a 640 pixel
 * surface uses 10 of the 16 pages of every 64 kb, so the three swap buffers sit 0x3c0000 apart */
static inline uint32_t sgx_pbe_band_stride(uint32_t width)
{
    uint32_t n = sgx_pbe_band_bytes(width), p = SGX_TILE_BYTES;

    while (p < n) {
        p <<= 1;
    }
    return p;
}

/* loads rows y0 to y1 (half open) of the surface at target into pixels (a width x height frame) */
bool sgx_pbe_load(const SGXMem *mem, uint32_t target, uint32_t width, uint32_t height,
                  uint32_t y0, uint32_t y1, uint32_t *pixels);

/* stores rows y0 to y1 (half open) of the frame to the surface at target */
bool sgx_pbe_store(const SGXMem *mem, uint32_t target, uint32_t width, uint32_t height,
                   uint32_t y0, uint32_t y1, const uint32_t *pixels);

/*
 * word 2 of the end of tile program: bits 16 to 25 hold half the pitch in pixels minus one, bit 26 marks
 * a linear surface. The cpu allocated the offscreen surface of the language list as 640 x 960 x 4 bytes
 * (word 2 0x153f8000) right in front of other buffers, so storing it with the tiled band stride
 * of the swap buffers (word 2 0x01ff8000) wrote over the texture behind it.
 */
static inline bool sgx_pbe_is_linear(uint32_t word2)
{
    return word2 & 0x04000000u;
}

/*
 * bit 28 stores rgba bytes instead of bgra. every offscreen target of the captures sets it (0x153f8000) and
 * the swap chain does not (0x01ff8000), and every format 0x0d (rgba) texture the guest samples is one of
 * those targets: the texture unit swaps 0x0d back, so a surface rendered and then sampled keeps its colours
 */
static inline bool sgx_pbe_swaps_rb(uint32_t word2)
{
    return word2 & 0x10000000u;
}

static inline uint32_t sgx_pbe_pitch(uint32_t word2)
{
    return ((word2 >> 16 & 0x3ffu) + 1) * 2;
}

/* load or store in whichever layout word 2 names */
bool sgx_pbe_surface_load(const SGXMem *mem, uint32_t word2, uint32_t target, uint32_t width,
                          uint32_t height, uint32_t y0, uint32_t y1, uint32_t *pixels);
bool sgx_pbe_surface_store(const SGXMem *mem, uint32_t word2, uint32_t target, uint32_t width,
                           uint32_t height, uint32_t y0, uint32_t y1, const uint32_t *pixels);

#endif
