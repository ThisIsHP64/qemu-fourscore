/*
 * pixel back end of the sgx535, see pbe.h
 */
#include <string.h>
#include "pbe.h"

typedef bool (*RowFn)(const SGXMem *mem, uint32_t dva, uint32_t *pix, size_t bytes);

static bool row_load(const SGXMem *mem, uint32_t dva, uint32_t *pix, size_t bytes)
{
    return sgx_mem_read(mem, dva, pix, bytes);
}

static bool row_store(const SGXMem *mem, uint32_t dva, uint32_t *pix, size_t bytes)
{
    return sgx_mem_write(mem, dva, pix, bytes);
}

static bool transfer(const SGXMem *mem, uint32_t target, uint32_t width, uint32_t height, uint32_t y0,
                     uint32_t y1, uint32_t *pixels, RowFn fn)
{
    uint32_t band = sgx_pbe_band_stride(width);

    if (y1 > height) {
        y1 = height;
    }
    for (uint32_t y = y0; y < y1; y++) {
        uint32_t row = target + y / SGX_TILE_ROWS * band + y % SGX_TILE_ROWS * SGX_TILE_ROW_BYTES;

        for (uint32_t x = 0; x < width; x += SGX_TILE_ROW_BYTES / 4) {
            uint32_t n = width - x < SGX_TILE_ROW_BYTES / 4 ? width - x : SGX_TILE_ROW_BYTES / 4;

            if (!fn(mem, row + x / (SGX_TILE_ROW_BYTES / 4) * SGX_TILE_BYTES, pixels + (size_t)y * width + x,
                    n * 4)) {
                return false;
            }
        }
    }
    return true;
}

bool sgx_pbe_load(const SGXMem *mem, uint32_t target, uint32_t width, uint32_t height, uint32_t y0,
                  uint32_t y1, uint32_t *pixels)
{
    return transfer(mem, target, width, height, y0, y1, pixels, row_load);
}

bool sgx_pbe_store(const SGXMem *mem, uint32_t target, uint32_t width, uint32_t height, uint32_t y0,
                   uint32_t y1, const uint32_t *pixels)
{
    return transfer(mem, target, width, height, y0, y1, (uint32_t *)pixels, row_store);
}

/* linear surfaces (word 2 bit 26) are plain rows at the stride the word names; everything else is tiled */
static bool linear_transfer(const SGXMem *mem, uint32_t target, uint32_t pitch, uint32_t width,
                            uint32_t height, uint32_t y0, uint32_t y1, uint32_t *pixels, RowFn fn)
{
    if (y1 > height) {
        y1 = height;
    }
    for (uint32_t y = y0; y < y1; y++) {
        if (!fn(mem, target + y * pitch * 4, pixels + (size_t)y * width, width * 4)) {
            return false;
        }
    }
    return true;
}

bool sgx_pbe_surface_load(const SGXMem *mem, uint32_t word2, uint32_t target, uint32_t width,
                          uint32_t height, uint32_t y0, uint32_t y1, uint32_t *pixels)
{
    if (sgx_pbe_is_linear(word2)) {
        return linear_transfer(mem, target, sgx_pbe_pitch(word2), width, height, y0, y1, pixels, row_load);
    }
    return sgx_pbe_load(mem, target, width, height, y0, y1, pixels);
}

bool sgx_pbe_surface_store(const SGXMem *mem, uint32_t word2, uint32_t target, uint32_t width,
                           uint32_t height, uint32_t y0, uint32_t y1, const uint32_t *pixels)
{
    if (sgx_pbe_is_linear(word2)) {
        return linear_transfer(mem, target, sgx_pbe_pitch(word2), width, height, y0, y1,
                               (uint32_t *)pixels, row_store);
    }
    return sgx_pbe_store(mem, target, width, height, y0, y1, pixels);
}
