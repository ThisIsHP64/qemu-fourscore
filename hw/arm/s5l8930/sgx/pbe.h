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

#endif
