/*
 * what lets the front of a render run while the render before it is still being finished: the pages that one will
 * store, and a view of memory that holds a read of them back until they are stored
 *
 * the guest orders its renders by stamps, but it does not have to name every dependency: the hardware's pixel stage
 * takes renders in order, so a render may read an earlier one's target without waiting for it. pages are named by
 * their physical address, since two address spaces can map one page
 */
#ifndef HW_ARM_S5L8930_SGX_OVERLAP_H
#define HW_ARM_S5L8930_SGX_OVERLAP_H

#include "render.h"

/* the page of a device address, as a 32 bit physical address holds it (its upper 20 bits); false when unmapped */
typedef bool (*SGXPageFn)(void *opaque, uint32_t dva, uint32_t *page);

#define SGX_OVERLAP_PAGE_BITS 12
#define SGX_OVERLAP_PAGES (1u << (32 - SGX_OVERLAP_PAGE_BITS))

/* a bit for every page a 32 bit address can name, so no guest input makes it grow */
typedef struct SGXPageSet {
    uint32_t bits[SGX_OVERLAP_PAGES / 32];
} SGXPageSet;

static inline bool sgx_page_set_has(const SGXPageSet *s, uint32_t page)
{
    return page < SGX_OVERLAP_PAGES && (s->bits[page / 32] >> (page % 32) & 1);
}

/*
 * fills set with every page that finishing the task may store: its target, depth, and stencil. false when that cannot
 * be told, because a pixel program stores to memory or the target reaches past the address space; nothing may then run
 * beside the finish
 */
bool sgx_overlap_outputs(const SGXRenderTask *task, SGXPageFn page, void *opaque, SGXPageSet *set);

#define SGX_GUARD_CLEAN 64

/*
 * memory whose reads of the pages in a set, and whose writes, first wait for the earlier render to finish. any number
 * of threads may use it. its owner opens it once that render is finished, after which it lets everything through
 */
typedef struct SGXGuardMem {
    SGXMem mem;
    const SGXMem *raw;
    SGXPageFn page;
    void *opaque;            /* page's */
    const SGXPageSet *set;
    void (*wait)(void *opaque);
    void *wait_opaque;
    bool open;               /* atomic */
    uint32_t hits;           /* atomic: 1 when an access had to wait */
    uint32_t clean[SGX_GUARD_CLEAN];  /* atomic: device pages + 1 that are not in the set, so few reads look it up */
} SGXGuardMem;

/* a view of raw that calls wait (which returns once the earlier render is finished) before it touches a page of set */
const SGXMem *sgx_guard_mem_init(SGXGuardMem *g, const SGXMem *raw, SGXPageFn page, void *opaque,
                                 const SGXPageSet *set, void (*wait)(void *opaque), void *wait_opaque);
/* the earlier render is finished: set may change from now on */
void sgx_guard_mem_open(SGXGuardMem *g);

#endif
