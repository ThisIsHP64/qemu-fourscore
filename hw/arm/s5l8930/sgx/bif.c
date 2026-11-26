/*
 * bif tiling of the sgx535, see bif.h
 */
#include "bif.h"

#define TILE_ROW_BYTES 256u
#define TILE_ROWS 16u
#define TILE_BYTES (TILE_ROW_BYTES * TILE_ROWS)

bool sgx_bif_range(uint32_t reg, uint32_t *min, uint32_t *max, uint32_t *stride)
{
    uint32_t cfg = reg >> 24 & 0xf;

    if (!(cfg & SGX_BIF_TILE_ENABLE)) {
        return false;
    }
    *min = (reg & 0xfff) << 20;
    *max = (reg >> 12 & 0xfff) << 20 | 0xfffffu;
    *stride = 1u << ((cfg & 7) + 9);
    return *min <= *max;
}

uint32_t sgx_bif_translate(const uint32_t tiles[SGX_BIF_TILES], uint32_t dva, uint32_t *contiguous)
{
    for (int i = 0; i < SGX_BIF_TILES; i++) {
        uint32_t min, max, stride, o, row, xb, band;

        if (!sgx_bif_range(tiles[i], &min, &max, &stride) || dva < min || dva > max) {
            continue;
        }
        o = dva - min;
        row = o / stride;
        xb = o % stride;
        band = stride * TILE_ROWS;
        *contiguous = TILE_ROW_BYTES - xb % TILE_ROW_BYTES;
        return min + o / band * band + xb / TILE_ROW_BYTES * TILE_BYTES + row % TILE_ROWS * TILE_ROW_BYTES +
               xb % TILE_ROW_BYTES;
    }
    /* untiled: contiguous up to the next range that could start (ranges are 1 mb aligned) */
    *contiguous = 0x100000u - (dva & 0xfffffu);
    return dva;
}

static bool bif_access(void *opaque, uint32_t dva, void *buf, size_t len, bool write)
{
    const SGXBifMem *b = opaque;
    uint8_t *p = buf;

    while (len) {
        uint32_t n, addr = sgx_bif_translate(b->tiles, dva, &n);
        bool ok;

        n = n < len ? n : (uint32_t)len;
        ok = write ? sgx_mem_write(b->raw, addr, p, n) : sgx_mem_read(b->raw, addr, p, n);
        if (!ok) {
            return false;
        }
        p += n;
        dva += n;
        len -= n;
    }
    return true;
}

static bool bif_read(void *opaque, uint32_t dva, void *buf, size_t len)
{
    return bif_access(opaque, dva, buf, len, false);
}

static bool bif_write(void *opaque, uint32_t dva, const void *buf, size_t len)
{
    return bif_access(opaque, dva, (void *)buf, len, true);
}

const SGXMem *sgx_bif_mem_init(SGXBifMem *b, const SGXMem *raw, const uint32_t tiles[SGX_BIF_TILES])
{
    bool any = false;

    b->raw = raw;
    for (int i = 0; i < SGX_BIF_TILES; i++) {
        uint32_t min, max, stride;

        b->tiles[i] = tiles[i];
        any |= sgx_bif_range(tiles[i], &min, &max, &stride);
    }
    if (!any) {
        return raw;
    }
    b->mem = (SGXMem){ .opaque = b, .read = bif_read, .write = bif_write };
    return &b->mem;
}
