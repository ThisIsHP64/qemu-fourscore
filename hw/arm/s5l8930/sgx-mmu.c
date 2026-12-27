/*
 * fourscore powervr sgx mmu, shared by the sgx535 and the sgx543
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "system/address-spaces.h"
#include "system/memory.h"
#include "hw/arm/s5l8930/sgx-mmu.h"

#define SGX_PDE_VALID           (1u << 0)
#define SGX_PDE_PAGE_SIZE_MASK  0xeu
#define SGX_PTE_VALID           (1u << 0)

#define SGX_TLB_VALID   (1ull << 32)

static bool sgx_tlb_lookup(uint64_t *tlb, uint32_t dva, hwaddr *pa)
{
    uint64_t e = __atomic_load_n(&tlb[(dva >> 12) % SGX_TLB_ENTRIES], __ATOMIC_RELAXED);

    if ((e & SGX_TLB_VALID) && (uint32_t)(e >> 44) == dva >> 12) {
        *pa = (hwaddr)(e & 0xfffff) << 12 | (dva & SGX_PAGE_MASK);
        return true;
    }
    return false;
}

static void sgx_tlb_fill(uint64_t *tlb, uint32_t dva, hwaddr pa)
{
    uint64_t e = (uint64_t)(dva >> 12) << 44 | SGX_TLB_VALID | (pa >> 12 & 0xfffff);

    /* the cache packs 32 bit physical pages, which is all the soc's dram */
    if (pa >> 32 == 0) {
        __atomic_store_n(&tlb[(dva >> 12) % SGX_TLB_ENTRIES], e, __ATOMIC_RELAXED);
    }
}

bool sgx_mmu_translate(uint32_t pd, uint32_t dva, hwaddr *pa)
{
    uint32_t pde, pte;
    MemTxResult res;

    if (!pd) {
        return false;
    }
    pde = address_space_ldl_le(&address_space_memory, pd + (dva >> 22) * 4,
                               MEMTXATTRS_UNSPECIFIED, &res);
    /* the kext only builds 4 kb page tables, so larger page sizes are treated as unmapped */
    if (res != MEMTX_OK || !(pde & SGX_PDE_VALID) || (pde & SGX_PDE_PAGE_SIZE_MASK)) {
        return false;
    }
    pte = address_space_ldl_le(&address_space_memory,
                               (pde & ~SGX_PAGE_MASK) + ((dva >> 12) & 0x3ff) * 4,
                               MEMTXATTRS_UNSPECIFIED, &res);
    if (res != MEMTX_OK || !(pte & SGX_PTE_VALID)) {
        return false;
    }
    *pa = (pte & ~SGX_PAGE_MASK) | (dva & SGX_PAGE_MASK);
    return true;
}

static bool sgx_translate_cached(uint32_t pd, uint64_t *tlb, uint32_t dva, hwaddr *pa)
{
    if (!tlb) {
        return sgx_mmu_translate(pd, dva, pa);
    }
    if (sgx_tlb_lookup(tlb, dva, pa)) {
        return true;
    }
    if (!sgx_mmu_translate(pd, dva, pa)) {
        return false;
    }
    sgx_tlb_fill(tlb, dva, *pa);
    return true;
}

uint32_t sgx_mmu_read(uint32_t pd, uint64_t *tlb, uint32_t dva, void *buf, uint32_t len)
{
    uint32_t done = 0;

    while (done < len) {
        uint32_t chunk = MIN(len - done, SGX_PAGE_SIZE - ((dva + done) & SGX_PAGE_MASK));
        hwaddr pa;

        if (!sgx_translate_cached(pd, tlb, dva + done, &pa) ||
            address_space_read(&address_space_memory, pa, MEMTXATTRS_UNSPECIFIED,
                               (uint8_t *)buf + done, chunk) != MEMTX_OK) {
            break;
        }
        done += chunk;
    }
    return done;
}

uint32_t sgx_mmu_write(uint32_t pd, uint64_t *tlb, uint32_t dva, const void *buf, uint32_t len)
{
    uint32_t done = 0;

    while (done < len) {
        uint32_t chunk = MIN(len - done, SGX_PAGE_SIZE - ((dva + done) & SGX_PAGE_MASK));
        hwaddr pa;

        if (!sgx_translate_cached(pd, tlb, dva + done, &pa) ||
            address_space_write(&address_space_memory, pa, MEMTXATTRS_UNSPECIFIED,
                                (const uint8_t *)buf + done, chunk) != MEMTX_OK) {
            break;
        }
        done += chunk;
    }
    return done;
}

bool sgx_mmu_load(uint32_t pd, uint32_t dva, uint32_t *value)
{
    hwaddr pa;
    MemTxResult res;

    if (!sgx_mmu_translate(pd, dva, &pa)) {
        return false;
    }
    *value = address_space_ldl_le(&address_space_memory, pa, MEMTXATTRS_UNSPECIFIED, &res);
    return res == MEMTX_OK;
}

bool sgx_mmu_store(uint32_t pd, uint32_t dva, uint32_t value)
{
    hwaddr pa;
    MemTxResult res;

    if (!sgx_mmu_translate(pd, dva, &pa)) {
        qemu_log_mask(LOG_GUEST_ERROR, "sgx: store to unmapped device address 0x%08x\n",
                      dva);
        return false;
    }
    address_space_stl_le(&address_space_memory, pa, value, MEMTXATTRS_UNSPECIFIED, &res);
    return res == MEMTX_OK;
}
