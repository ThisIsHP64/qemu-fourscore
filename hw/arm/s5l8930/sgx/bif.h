/*
 * bif tiling of the sgx535: the memory interface remaps device addresses inside up to ten configured ranges
 * (EUR_CR_BIF_TILE0 to 9, registers 0xc0c to 0xc30) so the gpu reads and writes rows while memory holds
 * tiles. a register holds the range's first and last mb in b0-11 and b12-23 and its config in b24-27:
 * b3 enable, b0-2 the row stride as log2(bytes) - 9 (the open ddk's tiling stride). memory is laid out in
 * 4 kb tiles of 16 rows of 256 bytes, side by side along a 16 row band of stride * 16 bytes: the layout the
 * display pipe scans out. iOS 5 tiles 0xe0000000 to 0xefffffff with a 4 kb stride (the swap chain, 1024
 * pixels of 4 bytes) and 0xf0000000 up with 8 kb (docs/sgx535.md, session 51)
 */
#ifndef HW_ARM_S5L8930_SGX_BIF_H
#define HW_ARM_S5L8930_SGX_BIF_H

#include "sgx-mem.h"

#define SGX_BIF_TILES 10
#define SGX_BIF_TILE0_REG 0xc0cu
#define SGX_BIF_TILE_ENABLE 0x8u

/* the ranges the guest programs at boot, for captures that do not record the registers */
#define SGX_BIF_IOS5_TILE1 0x0beffe00u
#define SGX_BIF_IOS5_TILE2 0x0cffff00u

typedef struct SGXBifMem {
    SGXMem mem;
    const SGXMem *raw;
    uint32_t tiles[SGX_BIF_TILES];
} SGXBifMem;

/* decodes one register; false when the range is off */
bool sgx_bif_range(uint32_t reg, uint32_t *min, uint32_t *max, uint32_t *stride);

/* the address the bif sends dva to, and how many bytes from it on stay contiguous */
uint32_t sgx_bif_translate(const uint32_t tiles[SGX_BIF_TILES], uint32_t dva, uint32_t *contiguous);

/* a view of raw through the bif ranges; returns raw itself when no range is enabled */
const SGXMem *sgx_bif_mem_init(SGXBifMem *b, const SGXMem *raw, const uint32_t tiles[SGX_BIF_TILES]);

#endif
