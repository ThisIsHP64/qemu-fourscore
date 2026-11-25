/*
 * the twiddled layout shared by the texture unit and the pixel back end: a surface rendered twiddled is
 * sampled as a layout 0 texture, so both sides must agree on the order
 */
#ifndef HW_ARM_S5L8930_SGX_TWIDDLE_H
#define HW_ARM_S5L8930_SGX_TWIDDLE_H

#include <stddef.h>
#include <stdint.h>

/* index of texel (x, y) in a twiddled w x h surface: square tiles of min(w, h, 16) texels, morton order inside
 * a tile with y in the lowest bit, tiles row by row (TEX.md section 1) */
static inline size_t sgx_twiddle_index(uint32_t x, uint32_t y, uint32_t w, uint32_t h)
{
    uint32_t t = w < h ? w : h, m = 0;

    t = t > 16 ? 16 : t;
    for (uint32_t b = 0; (1u << b) < t; b++) {
        m |= (y >> b & 1) << (2 * b) | (x >> b & 1) << (2 * b + 1);
    }
    return m + (size_t)t * t * ((size_t)(y / t) * (w / t) + x / t);
}

/* the edge of the square tiles sgx_twiddle_index lays out one after another */
static inline uint32_t sgx_twiddle_tile(uint32_t w, uint32_t h)
{
    uint32_t t = w < h ? w : h;

    return t > 16 ? 16 : t;
}

#endif
