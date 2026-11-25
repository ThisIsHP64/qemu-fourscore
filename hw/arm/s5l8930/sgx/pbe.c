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

/* r and b trade places: the renderer's frame is bgra, a swapped surface holds rgba bytes */
static uint32_t swap_rb(uint32_t v)
{
    return (v & 0xff00ff00u) | (v >> 16 & 0xffu) | (v & 0xffu) << 16;
}

static bool row_load_swap(const SGXMem *mem, uint32_t dva, uint32_t *pix, size_t bytes)
{
    if (!sgx_mem_read(mem, dva, pix, bytes)) {
        return false;
    }
    for (size_t i = 0; i < bytes / 4; i++) {
        pix[i] = swap_rb(pix[i]);
    }
    return true;
}

static bool row_store_swap(const SGXMem *mem, uint32_t dva, uint32_t *pix, size_t bytes)
{
    uint32_t buf[64];

    for (size_t done = 0; done < bytes; done += sizeof(buf)) {
        size_t n = bytes - done < sizeof(buf) ? bytes - done : sizeof(buf);

        for (size_t i = 0; i < n / 4; i++) {
            buf[i] = swap_rb(pix[done / 4 + i]);
        }
        if (!sgx_mem_write(mem, dva + (uint32_t)done, buf, n)) {
            return false;
        }
    }
    return true;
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
    RowFn fn = sgx_pbe_swaps_rb(word2) ? row_load_swap : row_load;

    if (sgx_pbe_is_linear(word2)) {
        return linear_transfer(mem, target, sgx_pbe_pitch(word2), width, height, y0, y1, pixels, fn);
    }
    return transfer(mem, target, width, height, y0, y1, pixels, fn);
}

bool sgx_pbe_surface_store(const SGXMem *mem, uint32_t word2, uint32_t target, uint32_t width,
                           uint32_t height, uint32_t y0, uint32_t y1, const uint32_t *pixels)
{
    RowFn fn = sgx_pbe_swaps_rb(word2) ? row_store_swap : row_store;

    if (sgx_pbe_is_linear(word2)) {
        return linear_transfer(mem, target, sgx_pbe_pitch(word2), width, height, y0, y1, (uint32_t *)pixels, fn);
    }
    return transfer(mem, target, width, height, y0, y1, (uint32_t *)pixels, fn);
}
