/*
 * the twiddled and blocked layouts shared by the texture unit and the pixel back end: a surface rendered
 * twiddled is sampled as a layout 0 texture and a blocked one (pbe b26) as a layout 4 texture, so both sides
 * must agree on the order
 */
#ifndef HW_ARM_S5L8930_SGX_TWIDDLE_H
#define HW_ARM_S5L8930_SGX_TWIDDLE_H

#include <stddef.h>
#include <stdint.h>

/* index of texel (x, y) in a twiddled w x h surface, as the 535 driver's getTwiddledAddress builds it: y and x
 * bits interleave from the bottom (y lowest) while both sides have bits left, the longer side's remaining bits
 * go on top. that is morton order inside squares of min(w, h) texels laid one after another along the longer
 * side; the sgx545's 16 texel cap (TEX.md section 1) does not apply, the probe's 64 x 64 copy pins it */
static inline size_t sgx_twiddle_index(uint32_t x, uint32_t y, uint32_t w, uint32_t h)
{
    uint32_t t = w < h ? w : h, m = 0;

    for (uint32_t b = 0; (1u << b) < t; b++) {
        m |= (y >> b & 1) << (2 * b) | (x >> b & 1) << (2 * b + 1);
    }
    return m + (size_t)t * t * ((size_t)(y / t) * (w / t) + x / t);
}

/* the edge of a square of texels that is contiguous in the twiddled order, small enough for a store buffer */
static inline uint32_t sgx_twiddle_tile(uint32_t w, uint32_t h)
{
    uint32_t t = w < h ? w : h;

    return t > 16 ? 16 : t;
}

/* the edge of the square blocks of the blocked layout, in pixels whatever their size */
#define SGX_BLOCK_PIXELS 32u

/* the pixel index of (x, y) in a blocked surface pitch pixels wide */
static inline uint32_t sgx_block_index(uint32_t x, uint32_t y, uint32_t pitch)
{
    uint32_t across = (pitch + SGX_BLOCK_PIXELS - 1) / SGX_BLOCK_PIXELS;

    return ((y / SGX_BLOCK_PIXELS) * across + x / SGX_BLOCK_PIXELS) * SGX_BLOCK_PIXELS * SGX_BLOCK_PIXELS +
           (y % SGX_BLOCK_PIXELS) * SGX_BLOCK_PIXELS + x % SGX_BLOCK_PIXELS;
}

#endif
