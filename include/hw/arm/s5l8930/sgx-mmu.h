/*
 * fourscore powervr sgx mmu, shared by the sgx535 and the sgx543
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_ARM_S5L8930_SGX_MMU_H
#define HW_ARM_S5L8930_SGX_MMU_H

#include "exec/hwaddr.h"

#define SGX_PAGE_SIZE           0x1000u
#define SGX_PAGE_MASK           (SGX_PAGE_SIZE - 1)

/*
 * a job reads and writes guest memory in many small pieces (tile rows, texture levels, stream words), and each
 * would walk the two level page table again. the job keeps its translations in a direct mapped cache of words
 * {device page, valid bit, physical page}, single words so the render threads can share it without a lock
 */
#define SGX_TLB_ENTRIES 64

/*
 * every function takes the physical address of the page directory (two levels of 4 kb pages), and the ones with
 * a tlb argument a cache of SGX_TLB_ENTRIES words that may be null
 */
bool sgx_mmu_translate(uint32_t pd, uint32_t dva, hwaddr *pa);

/* copy len bytes; return how many were copied before an unmapped page */
uint32_t sgx_mmu_read(uint32_t pd, uint64_t *tlb, uint32_t dva, void *buf, uint32_t len);
uint32_t sgx_mmu_write(uint32_t pd, uint64_t *tlb, uint32_t dva, const void *buf, uint32_t len);

/* one little endian word; false for an unmapped address */
bool sgx_mmu_load(uint32_t pd, uint32_t dva, uint32_t *value);
bool sgx_mmu_store(uint32_t pd, uint32_t dva, uint32_t value);

#endif
