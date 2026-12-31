/*
 * unit test of what lets two renders overlap (sgx/overlap.h): the pages a render stores, checked against what its store
 * really writes in every target layout, and the memory view that holds a read of such a page back
 */
#include "qemu/osdep.h"
#include "qemu/host-utils.h"
#include "../../hw/arm/s5l8930/sgx/overlap.h"
#include "../../hw/arm/s5l8930/sgx/pbe.h"

#define PAGE 4096u
#define FRAME_W 200u
#define FRAME_H 120u

/* a physical address a fixed distance from the device one; pages from hole on are unmapped */
#define SHIFT 0x20000u

typedef struct Memory {
    uint32_t hole;
    GHashTable *stored;      /* physical pages written */
    uint32_t reads;
} Memory;

static bool page_cb(void *opaque, uint32_t dva, uint32_t *page)
{
    const Memory *m = opaque;

    *page = (dva / PAGE + SHIFT) % SGX_OVERLAP_PAGES;
    return dva < m->hole;
}

static bool read_cb(void *opaque, uint32_t dva, void *buf, size_t len)
{
    Memory *m = opaque;

    m->reads++;
    memset(buf, 0, len);
    return true;
}

static bool write_cb(void *opaque, uint32_t dva, const void *buf, size_t len)
{
    Memory *m = opaque;

    for (uint64_t at = dva / PAGE; at <= (dva + (uint64_t)len - 1) / PAGE; at++) {
        uint32_t page;

        g_assert_true(page_cb(m, (uint32_t)(at * PAGE), &page));
        g_hash_table_add(m->stored, GUINT_TO_POINTER(page));
    }
    return true;
}

static uint32_t set_count(const SGXPageSet *s)
{
    uint32_t n = 0;

    for (uint32_t i = 0; i < G_N_ELEMENTS(s->bits); i++) {
        n += ctpop32(s->bits[i]);
    }
    return n;
}

/* a job without a stream: its front ends in an error, and its target and depth are the ones it names */
static SGXRenderJob target_job(uint32_t word0, uint32_t word2, uint32_t addr)
{
    SGXRenderJob job = { .scale = 1, .threads = 1,
                         .pbe = { word0, (FRAME_H - 1) << 12 | (FRAME_W - 1), 0x8000 | word2, addr } };

    return job;
}

static void test_outputs(void)
{
    static const struct { const char *name; uint32_t word0, word2, addr; } cases[] = {
        { "linear", 0, 127u << 16, 0x10000040 },
        { "linear 16 bit", 0, 127u << 16 | 3u << 28, 0x10000040 },
        { "clipped", 60u << 12 | 50, 127u << 16, 0x10000000 },
        { "blocked", 0, 127u << 16 | 1u << 26, 0x10000000 },
        { "blocked, narrow pitch", 0, 49u << 16 | 1u << 26, 0x10000000 },
        { "twiddled", 4u << 28 | 3u << 24, 1u << 27, 0x10000000 },
        { "swap chain", 0, 511u << 16, 0xe0400000 },
        { "rotated once", 0, 127u << 16, 0x10000001 },
        { "rotated twice", 0, 127u << 16, 0x10000002 },
        { "rotated three times", 0, 127u << 16, 0x10000003 },
        { "rotated swap chain", 0, 511u << 16, 0xe0400001 },
        { "rotated blocked", 0, 127u << 16 | 1u << 26, 0x10000001 },
    };
    g_autofree SGXPageSet *set = g_new(SGXPageSet, 1);
    g_autofree uint32_t *pixels = g_new0(uint32_t, FRAME_W * FRAME_H);

    for (size_t i = 0; i < G_N_ELEMENTS(cases); i++) {
        Memory m = { .hole = UINT32_MAX, .stored = g_hash_table_new(NULL, NULL) };
        SGXMem raw = { .opaque = &m, .read = read_cb, .write = write_cb };
        SGXRenderJob job = target_job(cases[i].word0, cases[i].word2, cases[i].addr);
        SGXRenderStats stats;
        SGXBifMem bif;
        GHashTableIter it;
        gpointer key;
        SGXRenderTask *task;
        const char *why;
        bool ended;

        g_test_message("%s", cases[i].name);
        job.bif[1] = SGX_BIF_IOS5_TILE1;
        task = sgx_job_begin(&job, &raw);
        g_assert_nonnull(task);
        g_assert_true(sgx_overlap_outputs(task, page_cb, &m, set));
        g_assert_true(sgx_pbe_surface_store(sgx_bif_mem_init(&bif, &raw, job.bif), job.pbe, FRAME_W, FRAME_H, 0,
                                            FRAME_H, pixels, &why));
        g_assert_cmpuint(g_hash_table_size(m.stored), >, 0);
        g_hash_table_iter_init(&it, m.stored);
        while (g_hash_table_iter_next(&it, &key, NULL)) {
            g_assert_true(sgx_page_set_has(set, GPOINTER_TO_UINT(key)));
        }
        /* a set that holds everything would pass too */
        g_assert_cmpuint(set_count(set), <=, 4 * g_hash_table_size(m.stored) + 16);
        sgx_job_finish(task, &stats, &ended, &why);
        g_hash_table_destroy(m.stored);
    }
}

static void test_outputs_depth(void)
{
    g_autofree SGXPageSet *set = g_new(SGXPageSet, 1);
    Memory m = { .hole = 0x50001000 };
    SGXMem raw = { .opaque = &m, .read = read_cb };
    SGXRenderJob job = target_job(0, 127u << 16, 0x10000000);
    /* the depth is 224 x 128 pixels once padded, 28 pages, and the stencil 7 */
    const uint32_t depth = 0x40000000, stencil = 0x50000000;
    SGXRenderStats stats;
    SGXRenderTask *task;
    const char *why;
    uint32_t page, target;
    bool ended;

    task = sgx_job_begin(&job, &raw);
    g_assert_true(sgx_overlap_outputs(task, page_cb, &m, set));
    target = set_count(set);
    sgx_job_finish(task, &stats, &ended, &why);

    job.zls = (SGXZls){ .ctl = 0x3d9, .depth = depth, .stencil = stencil };
    task = sgx_job_begin(&job, &raw);
    g_assert_true(sgx_overlap_outputs(task, page_cb, &m, set));
    /* only the stencil's first page is mapped */
    g_assert_cmpuint(set_count(set), ==, target + 28 + 1);
    for (uint32_t i = 0; i < 28; i++) {
        g_assert_true(page_cb(&m, depth + i * PAGE, &page));
        g_assert_true(sgx_page_set_has(set, page));
    }
    page_cb(&m, stencil, &page);
    g_assert_true(sgx_page_set_has(set, page));
    sgx_job_finish(task, &stats, &ended, &why);
}

/* what the guest could name to make the set wrong or slow */
static void test_outputs_refused(void)
{
    g_autofree SGXPageSet *set = g_new(SGXPageSet, 1);
    Memory m = { .hole = UINT32_MAX };
    SGXMem raw = { .opaque = &m, .read = read_cb };
    const struct { uint32_t word0, word2, addr; } cases[] = {
        { 0, 511u << 16, 0xfffff000 },                        /* past the address space */
        { 15u << 28 | 15u << 24, 1u << 27, 0x10000000 },      /* twiddled, half a million pixels square */
    };

    for (size_t i = 0; i < G_N_ELEMENTS(cases); i++) {
        SGXRenderJob job = target_job(cases[i].word0, cases[i].word2, cases[i].addr);
        SGXRenderTask *task = sgx_job_begin(&job, &raw);
        SGXRenderStats stats;
        const char *why;
        bool ended;

        g_assert_false(sgx_overlap_outputs(task, page_cb, &m, set));
        sgx_job_finish(task, &stats, &ended, &why);
    }
}

typedef struct Waits {
    uint32_t count;
} Waits;

static void wait_cb(void *opaque)
{
    ((Waits *)opaque)->count++;
}

static void test_guard(void)
{
    g_autofree SGXPageSet *set = g_new0(SGXPageSet, 1);
    Memory m = { .hole = 0x20000000, .stored = g_hash_table_new(NULL, NULL) };
    SGXMem raw = { .opaque = &m, .read = read_cb, .write = write_cb };
    g_autofree uint8_t *buf = g_malloc(4 * PAGE);
    Waits w = { 0 };
    SGXGuardMem g;
    const SGXMem *mem = sgx_guard_mem_init(&g, &raw, page_cb, &m, set, wait_cb, &w);
    uint32_t page;

    page_cb(&m, 0x10003000, &page);
    set->bits[page / 32] |= 1u << (page % 32);
    /* pages beside it, one whose slot in the guard's cache is the same, and an unmapped one */
    g_assert_true(sgx_mem_read(mem, 0x10002ffc, buf, 4));
    g_assert_true(sgx_mem_read(mem, 0x10004000, buf, 4));
    g_assert_true(sgx_mem_read(mem, 0x10003000 + SGX_GUARD_CLEAN * PAGE, buf, 4));
    g_assert_true(sgx_mem_read(mem, 0x20000000, buf, 4));
    g_assert_true(sgx_mem_read(mem, 0x10003000, buf, 0));
    g_assert_cmpuint(w.count, ==, 0);
    g_assert_cmpuint(g.hits, ==, 0);
    /* a read that only ends in the page, after which nothing is held back */
    g_assert_true(sgx_mem_read(mem, 0x10001ff0, buf, 2 * PAGE));
    g_assert_cmpuint(w.count, ==, 1);
    g_assert_cmpuint(g.hits, ==, 1);
    g_assert_true(sgx_mem_read(mem, 0x10003000, buf, 4));
    g_assert_true(sgx_mem_write(mem, 0x10003000, buf, 4));
    g_assert_cmpuint(w.count, ==, 1);

    /* any write waits, as the earlier render may still read what it changes */
    mem = sgx_guard_mem_init(&g, &raw, page_cb, &m, set, wait_cb, &w);
    g_assert_true(sgx_mem_write(mem, 0x10008000, buf, 4));
    g_assert_cmpuint(w.count, ==, 2);

    mem = sgx_guard_mem_init(&g, &raw, page_cb, &m, set, wait_cb, &w);
    sgx_guard_mem_open(&g);
    g_assert_true(sgx_mem_read(mem, 0x10003000, buf, 4));
    g_assert_cmpuint(w.count, ==, 2);
    g_assert_cmpuint(g.hits, ==, 0);
    g_hash_table_destroy(m.stored);
}

int main(int argc, char **argv)
{
    g_test_init(&argc, &argv, NULL);
    g_test_add_func("/sgx/overlap/outputs", test_outputs);
    g_test_add_func("/sgx/overlap/outputs-depth", test_outputs_depth);
    g_test_add_func("/sgx/overlap/outputs-refused", test_outputs_refused);
    g_test_add_func("/sgx/overlap/guard", test_guard);
    return g_test_run();
}
