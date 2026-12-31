/*
 * which memory a render still has to store, and reads that wait for it, see overlap.h
 */
#include <string.h>
#include "overlap.h"
#include "pbe.h"
#include "render-internal.h"

#define PAGE_SIZE (1u << SGX_OVERLAP_PAGE_BITS)
/* more than the largest frame there is (4096 pixels square, 8 bytes each) takes, so a broken target costs no time */
#define MAX_SPAN (256ull << 20)

typedef struct Collect {
    const uint32_t *tiles;
    SGXPageFn page;
    void *opaque;
    SGXPageSet *set;
    uint32_t last;           /* the device page added last: rows of a surface share pages */
} Collect;

/* adds the pages of len bytes from dva on, which the bif may scatter; false when they reach past the address space */
static bool collect_span(void *opaque, uint32_t dva, uint64_t len)
{
    Collect *c = opaque;

    if (len > MAX_SPAN || dva + len > 1ull << 32) {
        return false;
    }
    while (len) {
        uint32_t n, addr = sgx_bif_translate(c->tiles, dva, &n), to_page = PAGE_SIZE - addr % PAGE_SIZE, page;

        n = n < to_page ? n : to_page;
        n = n < len ? n : (uint32_t)len;
        /* an unmapped page is one the store fails on */
        if (addr / PAGE_SIZE != c->last) {
            c->last = addr / PAGE_SIZE;
            if (c->page(c->opaque, addr, &page)) {
                if (page >= SGX_OVERLAP_PAGES) {
                    return false;
                }
                c->set->bits[page / 32] |= 1u << (page % 32);
            }
        }
        dva += n;
        len -= n;
    }
    return true;
}

bool sgx_overlap_outputs(const SGXRenderTask *task, SGXPageFn page, void *opaque, SGXPageSet *set)
{
    const SGXRenderJob *job = sgx_task_job(task);
    const SGXZls *z = &job->zls;
    Collect c = { .tiles = job->bif, .page = page, .opaque = opaque, .set = set, .last = UINT32_MAX };
    uint32_t zls_w = (sgx_job_frame_width(job) + 31) & ~31u, zls_h = (sgx_job_frame_height(job) + 15) & ~15u;
    uint64_t zls_pixels = (uint64_t)zls_w * zls_h;
    SGXPbeTarget t;

    memset(set, 0, sizeof(*set));
    if (sgx_task_stores(task)) {
        return false;
    }
    /* a target that does not decode is never stored, and neither is anything else of its render */
    if (sgx_pbe_decode(job->pbe, &t)) {
        return true;
    }
    if (!sgx_pbe_target_spans(&t, sgx_job_width(job), sgx_job_height(job), collect_span, &c)) {
        return false;
    }
    if (!z->ctl || !z->depth) {
        return true;
    }
    return collect_span(&c, z->depth, zls_pixels * sizeof(float)) &&
           (!z->stencil || collect_span(&c, z->stencil, zls_pixels));
}

static void guard_wait(SGXGuardMem *g)
{
    __atomic_store_n(&g->hits, 1, __ATOMIC_RELAXED);
    g->wait(g->wait_opaque);
    __atomic_store_n(&g->open, true, __ATOMIC_RELEASE);
}

/* true when the page holds nothing that is still to be stored */
static bool guard_clean(SGXGuardMem *g, uint32_t dva)
{
    uint32_t key = dva / PAGE_SIZE + 1, *slot = &g->clean[key % SGX_GUARD_CLEAN], page;

    if (__atomic_load_n(slot, __ATOMIC_RELAXED) == key) {
        return true;
    }
    /* an unmapped page fails the read whatever is stored */
    if (g->page(g->opaque, dva, &page) && sgx_page_set_has(g->set, page)) {
        return false;
    }
    __atomic_store_n(slot, key, __ATOMIC_RELAXED);
    return true;
}

static bool guard_read(void *opaque, uint32_t dva, void *buf, size_t len)
{
    SGXGuardMem *g = opaque;

    for (uint64_t at = dva; at < (uint64_t)dva + len && !__atomic_load_n(&g->open, __ATOMIC_ACQUIRE);
         at = (at / PAGE_SIZE + 1) * PAGE_SIZE) {
        if (!guard_clean(g, (uint32_t)at)) {
            guard_wait(g);
        }
    }
    return sgx_mem_read(g->raw, dva, buf, len);
}

/* the earlier render may still read what a vertex program stores to */
static bool guard_write(void *opaque, uint32_t dva, const void *buf, size_t len)
{
    SGXGuardMem *g = opaque;

    if (!__atomic_load_n(&g->open, __ATOMIC_ACQUIRE)) {
        guard_wait(g);
    }
    return sgx_mem_write(g->raw, dva, buf, len);
}

const SGXMem *sgx_guard_mem_init(SGXGuardMem *g, const SGXMem *raw, SGXPageFn page, void *opaque,
                                 const SGXPageSet *set, void (*wait)(void *opaque), void *wait_opaque)
{
    *g = (SGXGuardMem){ .raw = raw, .page = page, .opaque = opaque, .set = set, .wait = wait,
                        .wait_opaque = wait_opaque };
    g->mem = (SGXMem){ .opaque = g, .read = guard_read, .write = guard_write };
    return &g->mem;
}

void sgx_guard_mem_open(SGXGuardMem *g)
{
    __atomic_store_n(&g->open, true, __ATOMIC_RELEASE);
}
