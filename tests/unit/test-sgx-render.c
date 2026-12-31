/*
 * unit test of the sgx535 software renderer on a render captured from coreanimation (render 32 of an
 * activation screen boot): one draw of two triangles, a black full screen quad with a vertex colour. its
 * state entry loads the vertex constants with two dma blocks (sa0 to sa15 and sa16 to sa22), and the
 * second block holds the w row of the projection, so a renderer that drops the first block or reads a
 * control word's register field too wide ends with clip w 0 on every vertex.
 *
 * built a second time as test-sgx-render-vk (SGX_TEST_GPU): every render then also runs through the gpu pixel
 * stage on the software vulkan device, from the same frame and memory, and must leave the same frame, memory
 * and stats as the cpu one.
 */
#include "qemu/osdep.h"
#include <glib/gstdio.h>
#include "../../hw/arm/s5l8930/sgx/overlap.h"
#include "../../hw/arm/s5l8930/sgx/pbe.h"
#include "../../hw/arm/s5l8930/sgx/pds-exec.h"
#include "../../hw/arm/s5l8930/sgx/render-internal.h"
#include "../../hw/arm/s5l8930/sgx/render.h"
#include "../../hw/arm/s5l8930/sgx/tex.h"
#ifdef SGX_TEST_GPU
#include "../../hw/arm/s5l8930/sgx/vk/vk-pixel.h"
#include "../../hw/arm/s5l8930/sgx/vk/vk-stage.h"
#include "../../hw/arm/s5l8930/sgx/vk/usse-shader.h"
#include "../../hw/arm/s5l8930/sgx/vk/vk-vertex.h"

static SGXVkPixel *gpu;
#endif

#define TARGET 0xe0000000u
#define TARGET_BYTES (60u * 0x10000u)
#define WIDTH 640u
#define HEIGHT 960u

typedef struct Region {
    uint32_t dva;
    const uint32_t *words;
    uint32_t count;
} Region;

static const uint32_t region0[] = {
    0x00086102, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000020, 0x1fc0000f, 0x00000000, 0x00000000, 0x07000365, 0x070418a2, 0xaf000000, 0xaf000000, 0x9808c224, 0x00000004, 0x00206202, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000020, 0x00000000, 0x00000000, 0x00000000, 0x07030223, 0x07040345, 0xaf000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000,
};

/*
 * the vdm state entries. the capture predates the renderer reading an entry's info word, so each gets info 0: no
 * row count, which selects the default 12 word pds data segment these programs use
 */
static const uint32_t region1[] = {
    0x49808c1e, 0x00000000,
};

static const uint32_t region2[] = {
    0x49808c1e, 0x00000000,
};

static const uint32_t region3[] = {
    0x49808c2a, 0x00000000,
};

static const uint32_t region4[] = {
    0x81c00006, 0x9809e000, 0xa0000000, 0x003fffff, 0x79808c2e, 0x05800703, 0x49808c14, 0x00000000,
};

static const uint32_t region5[] = {
    0x49808c14, 0x00000000,
};

static const uint32_t region6[] = {
    0x69808c10,
};

static const uint32_t region7[] = {
    0xc0000000,
};

static const uint32_t region8[] = {
    0xa0000000, 0x28a1f001, 0xa2000800, 0x28a14001, 0xa0200a80, 0xfb274000,
};

static const uint32_t region9[] = {
    0xa2e70a00, 0x40a001be, 0xa2c60a00, 0x40a001be, 0xa2a50a00, 0x40a001be, 0xa2840a00, 0x40a401be, 0xa0800a00, 0x28a13801, 0x00010404, 0xfa100000, 0xf0060388, 0x10a83205, 0xf026048a, 0x38980e05, 0xf006468e, 0x38820606, 0xf0068892, 0x38820606, 0xf046ca96, 0x38a20205, 0xe0600080, 0x28831001, 0xa0200000, 0xfb275000,
};

static const uint32_t region10[] = {
    0x00000000, 0xf8040140,
};

static const uint32_t region11[] = {
    0xa0002041, 0x81840005,
};

static const uint32_t region12[] = {
    0x00001902, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000020, 0x00000000, 0x00000000, 0x00000000, 0x07000305, 0xaf000000, 0x3c008081, 0x3b808081, 0x38000080, 0x37800080, 0x00000000, 0x00000000, 0x00000000, 0x3b4ccccd, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x3b088889, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0xbf800000, 0xbf800000, 0x00000000, 0x3f800000, 0x3f800000, 0x3f800000, 0x00000000, 0x9808c178, 0x01e0000f, 0x9808c1b8, 0x00001006, 0x00206002, 0x00000000, 0x00000000, 0x00000000, 0x00000020, 0x00000000, 0x00000000, 0x00000000, 0x07030223, 0x07070223, 0x07080345, 0xaf000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x0000dfc7, 0x01d00300, 0x000000f0, 0x0e000000, 0x0c00000a, 0x1e078002, 0x0c000006, 0x80000027, 0x0000003b, 0x43a00000, 0x43a00000, 0x43f00000, 0x43f00000, 0x3f000000, 0x3f000000, 0x00000000, 0x08001000, 0x3727c5ac, 0x00088000, 0x00000007, 0x00000001, 0x3f000000, 0x00000000, 0x06001000, 0x3727c5ac, 0x00088000, 0x9808c238, 0x00c00026, 0x00204402, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00c00026, 0x00204403, 0x00000000, 0x07030223, 0x07040345, 0xaf000000, 0x00000000, 0x9808c330, 0x00001400, 0x9808c334, 0x00001803, 0x00005902, 0x000000b7, 0x00000000, 0x00000000, 0x00000014, 0x00000000, 0x00000000, 0x00000000, 0x67800072, 0x2f032343, 0x2f072343, 0x030803e5, 0xaf000000, 0x00000000, 0x00000000, 0x00000000, 0xff000000, 0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0xff000000, 0x44200000, 0x00000000, 0x00000000, 0x3f800000, 0xff000000, 0x44200000, 0x44700000, 0x00000000, 0x3f800000, 0xff000000, 0x44200000, 0x44700000, 0x00000000, 0x3f800000, 0xff000000, 0x00000000, 0x44700000, 0x00000000, 0x3f800000, 0xff000000, 0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x3f800000, 0x00000000, 0x3f800000, 0x00000000, 0x44700000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000,
};

static const uint32_t region13[] = {
    0x00010000, 0x00030002, 0x00050004,
};

/* the pixel secondary program's task, which the capture did not record: coreanimation's is a nop [end]
 * (docs/sgx535.md), the same word as region10 */
static const uint32_t region14[] = {
    0x00000000, 0xf8040140,
};

static const Region regions[] = {
    { 0x8c000060, region0, ARRAY_SIZE(region0) },
    { 0x90000000, region1, ARRAY_SIZE(region1) },
    { 0x90000008, region2, ARRAY_SIZE(region2) },
    { 0x90000010, region3, ARRAY_SIZE(region3) },
    { 0x90000018, region4, ARRAY_SIZE(region4) },
    { 0x90000038, region5, ARRAY_SIZE(region5) },
    { 0x90000040, region6, ARRAY_SIZE(region6) },
    { 0x90000048, region7, ARRAY_SIZE(region7) },
    { 0x94000440, region8, ARRAY_SIZE(region8) },
    { 0x94000590, region9, ARRAY_SIZE(region9) },
    { 0x94000600, region10, ARRAY_SIZE(region10) },
    { 0x94000610, region11, ARRAY_SIZE(region11) },
    { 0x9808c140, region12, ARRAY_SIZE(region12) },
    { 0x9809e000, region13, ARRAY_SIZE(region13) },
    { 0x94000620, region14, ARRAY_SIZE(region14) },
};

typedef struct Fake {
    uint8_t *surface;
} Fake;

static bool fake_read(void *opaque, uint32_t dva, void *buf, size_t len)
{
    const Fake *f = opaque;
    uint8_t *out = buf;

    if (dva >= TARGET) {
        if (dva - TARGET + len > TARGET_BYTES) {
            return false;
        }
        memcpy(buf, f->surface + (dva - TARGET), len);
        return true;
    }
    for (size_t i = 0; i < len; i++) {
        bool found = false;

        for (size_t r = 0; r < ARRAY_SIZE(regions) && !found; r++) {
            uint32_t off = dva + i - regions[r].dva;

            if (dva + i >= regions[r].dva && off < regions[r].count * 4) {
                out[i] = ((const uint8_t *)regions[r].words)[off];
                found = true;
            }
        }
        if (!found) {
            return false;
        }
    }
    return true;
}

static bool fake_write(void *opaque, uint32_t dva, const void *buf, size_t len)
{
    Fake *f = opaque;

    if (dva < TARGET || dva - TARGET + len > TARGET_BYTES) {
        return false;
    }
    memcpy(f->surface + (dva - TARGET), buf, len);
    return true;
}

/* memory a render may write, which the gpu build puts back before its second run */
typedef struct Mutable {
    uint8_t *p;
    size_t len;
} Mutable;

#define MAX_MUTABLE 2

#ifdef SGX_TEST_GPU
static void assert_same(const char *what, const void *a, const void *b, size_t len)
{
    const uint8_t *x = a, *y = b;

    for (size_t i = 0; i < len; i++) {
        if (x[i] != y[i]) {
            g_test_message("%s differs from byte %zu: cpu %02x gpu %02x", what, i, x[i], y[i]);
            g_assert_not_reached();
        }
    }
}

/*
 * runs fn (a cpu render or execute of job) and then the same on the gpu from the frame and memory it started
 * with; both must agree. the gpu's draws must all reach it unless a test flag sends some to the cpu
 */
typedef bool (*RenderFn)(const SGXRenderJob *job, const SGXMem *mem, SGXFrame *fb, SGXRenderStats *stats,
                         void *ctx);

static bool render_both(RenderFn fn, const SGXRenderJob *job, const SGXMem *mem, SGXFrame *fb,
                        SGXRenderStats *stats, void *ctx, const Mutable *m, size_t nm)
{
    size_t npx = fb ? (size_t)fb->width * fb->height : 0;
    uint32_t *start_px = fb ? g_memdup2(fb->pixels, npx * 4) : NULL, *cpu_px = NULL;
    uint8_t *start_mem[MAX_MUTABLE], *cpu_mem[MAX_MUTABLE];
    SGXRenderJob gj = *job;
    SGXRenderStats gs;
    bool ok_cpu, ok_gpu;

    g_assert_cmpuint(nm, <=, MAX_MUTABLE);
    for (size_t i = 0; i < nm; i++) {
        start_mem[i] = g_memdup2(m[i].p, m[i].len);
    }
    gj.gpu = NULL;
    ok_cpu = fn(&gj, mem, fb, stats, ctx);
    if (fb) {
        cpu_px = g_memdup2(fb->pixels, npx * 4);
        memcpy(fb->pixels, start_px, npx * 4);
    }
    for (size_t i = 0; i < nm; i++) {
        cpu_mem[i] = g_memdup2(m[i].p, m[i].len);
        memcpy(m[i].p, start_mem[i], m[i].len);
    }
    gj.gpu = gpu;
    ok_gpu = fn(&gj, mem, fb, &gs, ctx);
    g_assert_cmpint(ok_gpu, ==, ok_cpu);
    g_assert_cmpuint(gs.errors, ==, stats->errors);
    g_assert_cmpuint(gs.skipped_draws, ==, stats->skipped_draws);
    g_assert_cmpuint(gs.draws, ==, stats->draws);
    g_assert_cmpuint(gs.pixels, ==, stats->pixels);
    /* a render that does not wait for compiles may leave draws to the cpu, by design */
    if (!gpu->test_flags) {
        if (gpu->wait) {
            g_assert_cmpuint(gs.cpu_fallback_draws, ==, 0);
        }
        g_assert_cmpuint(gs.gpu_reruns, ==, 0);
        if (gpu->wait) {
            g_assert_cmpuint(gs.cpu_vertex_draws, ==, 0);
        }
        g_assert_cmpuint(gs.vertex_reruns, ==, 0);
    }
    if (fb) {
        assert_same("frame", cpu_px, fb->pixels, npx * 4);
        g_free(cpu_px);
    }
    for (size_t i = 0; i < nm; i++) {
        assert_same("memory", cpu_mem[i], m[i].p, m[i].len);
        g_free(cpu_mem[i]);
        g_free(start_mem[i]);
    }
    g_free(start_px);
    stats->gpu_draws = gs.gpu_draws;
    stats->cpu_fallback_draws = gs.cpu_fallback_draws;
    stats->cpu_unsupported_draws = gs.cpu_unsupported_draws;
    stats->gpu_reruns = gs.gpu_reruns;
    stats->gpu_vertices = gs.gpu_vertices;
    stats->cpu_vertex_draws = gs.cpu_vertex_draws;
    stats->vertex_reruns = gs.vertex_reruns;
    return ok_gpu;
}
#endif

static bool run_fn(const SGXRenderJob *job, const SGXMem *mem, SGXFrame *fb, SGXRenderStats *stats, void *ctx)
{
    (void)ctx;
    return sgx_render_run(job, mem, fb, stats);
}

/* sgx_render_run, on both pixel stages in the gpu build; m is the memory the render may write */
static bool render(const SGXRenderJob *job, const SGXMem *mem, SGXFrame *fb, SGXRenderStats *stats,
                   const Mutable *m, size_t nm)
{
#ifdef SGX_TEST_GPU
    if (gpu) {
        return render_both(run_fn, job, mem, fb, stats, NULL, m, nm);
    }
#endif
    (void)m;
    (void)nm;
    return run_fn(job, mem, fb, stats, NULL);
}

typedef struct ExecuteCtx {
    bool *ended;
    const char **why;
} ExecuteCtx;

static bool execute_fn(const SGXRenderJob *job, const SGXMem *mem, SGXFrame *fb, SGXRenderStats *stats, void *ctx)
{
    ExecuteCtx *c = ctx;

    (void)fb;
    return sgx_job_execute(job, mem, stats, c->ended, c->why);
}

/* sgx_job_execute, on both pixel stages in the gpu build */
static bool execute(const SGXRenderJob *job, const SGXMem *mem, SGXRenderStats *stats, bool *ended,
                    const char **why, const Mutable *m, size_t nm)
{
    ExecuteCtx c = { .ended = ended, .why = why };

#ifdef SGX_TEST_GPU
    if (gpu) {
        return render_both(execute_fn, job, mem, NULL, stats, &c, m, nm);
    }
#endif
    (void)m;
    (void)nm;
    return execute_fn(job, mem, NULL, stats, &c);
}

static void test_black_quad_with_split_constants(void)
{
    Fake fake = { .surface = g_malloc(TARGET_BYTES) };
    SGXMem mem = { .opaque = &fake, .read = fake_read, .write = fake_write };
    SGXRenderJob job = { .vdm_start = 0x90000000, .pbe = { 0, 0x003bf27f, 0x01ff8000, TARGET }, .threads = 1 };
    SGXFrame fb = { .width = WIDTH, .height = HEIGHT };
    SGXRenderStats stats;

    job.code_base[2] = 0x94000000;
    memset(fake.surface, 0x55, TARGET_BYTES);
    fb.pixels = g_new(uint32_t, WIDTH * HEIGHT);
    g_assert_true(sgx_pbe_load(&mem, TARGET, WIDTH, HEIGHT, 0, HEIGHT, fb.pixels));
    g_assert_true(render(&job, &mem, &fb, &stats, (const Mutable[]){ { fake.surface, TARGET_BYTES } }, 1));
    g_assert_cmpuint(stats.errors, ==, 0);
    g_assert_cmpuint(stats.skipped_draws, ==, 0);
    g_assert_cmpuint(stats.draws, ==, 1);
    g_assert_cmpuint(stats.prims, ==, 2);
    g_assert_cmpuint(stats.pixels, ==, WIDTH * HEIGHT);
    g_assert_cmpuint(fb.dirty_y0, ==, 0);
    g_assert_cmpuint(fb.dirty_y1, ==, HEIGHT);
    for (uint32_t i = 0; i < WIDTH * HEIGHT; i++) {
        g_assert_cmphex(fb.pixels[i] & 0x00ffffff, ==, 0);
    }
    g_free(fb.pixels);
    g_free(fake.surface);
}

/* twiddled textures (the 535 driver's getTwiddledAddress): y and x bits interleave from y0 up while both sides
 * have bits, the longer side's rest goes on top; no 16 texel tiles as on the 545 */
static void test_twiddle_index(void)
{
    /* 64 x 64: plain morton order, x4 is bit 9 and y4 bit 8 (the probe's copy-tex case pins it) */
    g_assert_cmpuint(sgx_twiddle_index(1, 0, 64, 64), ==, 2);
    g_assert_cmpuint(sgx_twiddle_index(0, 1, 64, 64), ==, 1);
    g_assert_cmpuint(sgx_twiddle_index(16, 0, 64, 64), ==, 512);
    g_assert_cmpuint(sgx_twiddle_index(0, 16, 64, 64), ==, 256);
    g_assert_cmpuint(sgx_twiddle_index(32, 32, 64, 64), ==, 3072);
    /* 128 x 32: squares of 32 one after another along x */
    g_assert_cmpuint(sgx_twiddle_index(31, 31, 128, 32), ==, 1023);
    g_assert_cmpuint(sgx_twiddle_index(32, 0, 128, 32), ==, 1024);
    g_assert_cmpuint(sgx_twiddle_index(96, 1, 128, 32), ==, 3073);
    /* 1024 x 2 (the settings pinstripe): a row of 2 x 2 tiles */
    g_assert_cmpuint(sgx_twiddle_index(0, 1, 1024, 2), ==, 1);
    g_assert_cmpuint(sgx_twiddle_index(1, 0, 1024, 2), ==, 2);
    g_assert_cmpuint(sgx_twiddle_index(1, 1, 1024, 2), ==, 3);
    g_assert_cmpuint(sgx_twiddle_index(2, 0, 1024, 2), ==, 4);
    g_assert_cmpuint(sgx_twiddle_index(1023, 1, 1024, 2), ==, 2047);
    /* every texel of a size lands on its own index */
    uint8_t seen[32 * 8] = { 0 };

    for (uint32_t y = 0; y < 8; y++) {
        for (uint32_t x = 0; x < 32; x++) {
            size_t i = sgx_twiddle_index(x, y, 32, 8);

            g_assert_cmpuint(i, <, sizeof(seen));
            g_assert_cmpuint(seen[i], ==, 0);
            seen[i] = 1;
        }
    }
}

/*
 * synthetic jobs: the fixture's pixel program (the iterated colour to o0), state task and end of tile
 * program, with ta state blocks, vertex data and index lists built per test. a pass through vertex
 * program (mov o0, pa0 [rpt=8]; emit) takes clip space positions and a float colour straight from the
 * vertex data, so the tests choose depth, winding and clipping freely. the colour block's four components
 * are r, g, b, a and land in the frame as c3 << 24 | c0 << 16 | c1 << 8 | c2, so the helpers take a bgra word
 */
#define SYN_HEAP 0x98100000u
#define SYN_HEAP_BYTES 0x40000u
#define SYN_VDM 0x90100000u
#define SYN_VDM_BYTES 0x1000u
#define SYN_CODE 0x94001000u
#define SYN_CLEAR 0xff202020u

enum { ISPA_NO_DEPTH_WRITE = 1u << 20, ISPA_NO_COLOUR = 1u << 21, ISPA_STENCIL = 1u << 8 };
enum { Z_NEVER, Z_LESS, Z_EQUAL, Z_LEQUAL, Z_GREATER, Z_NOTEQUAL, Z_GEQUAL, Z_ALWAYS };

static const uint32_t syn_code[] = { 0xa0000000, 0x28a17001, 0xa0200000, 0xfb275000 };

/* st [pa7 + 4 * (pa5 + 1)], pa6 in front of the same program, for draws whose colours are not colours */
#define SYN_STORE_CODE (SYN_CODE + 0x100)
static const uint32_t syn_store_code[] = { 0xa001c286, 0xf0000004, 0xa0000000, 0x28a17001, 0xa0200000, 0xfb275000 };

/* a zls buffer for the whole frame: float depth for 640 x 960 (already padded), then a stencil byte each */
#define SYN_ZLS_BASE 0x99000000u
#define SYN_ZLS_DEPTH 0x1000u
#define SYN_ZLS_STENCIL (SYN_ZLS_DEPTH + WIDTH * HEIGHT * 4u)
#define SYN_ZLS_BYTES (SYN_ZLS_STENCIL + WIDTH * HEIGHT)

typedef struct Synth {
    uint8_t *surface, *heap, *vdm;
    uint8_t *zls;          /* shared between the renders of a zls test, null otherwise */
    uint32_t heap_used, vdm_used;
    SGXZls job_zls;        /* the zls words syn_run gives its job; ctl 0 leaves zls off */
    uint32_t threads;      /* the job's host threads, 0 for syn_run's default of 2 */
    uint32_t index_lead;   /* entries of another object in front of each draw's indices */
    uint32_t colours;      /* where syn_draw's vertices take their four colour floats, 0 for their own data */
    bool pixel_stores;     /* the pixel program begins with a store to memory */
    bool vertex_stores;    /* syn_draw's vertices run syn_store_code */
} Synth;

/* a second address of the target's pages, as another app's address space could have */
#define SYN_ALIAS 0xd0000000u
#define SYN_PIXEL_CODE 0x94000610u

static bool syn_read(void *opaque, uint32_t dva, void *buf, size_t len)
{
    Synth *s = opaque;

    if (dva >= SYN_ALIAS && dva < TARGET) {
        dva += TARGET - SYN_ALIAS;
    }
    if (s->pixel_stores && dva >= SYN_PIXEL_CODE && dva - SYN_PIXEL_CODE + len <= 16) {
        /* a store, then the end */
        const uint64_t code[2] = { 0x1eull << 59 | 1ull << 50, 0xf804014000000000ull };

        memcpy(buf, (const uint8_t *)code + (dva - SYN_PIXEL_CODE), len);
        return true;
    }
    if (dva >= SYN_HEAP && dva - SYN_HEAP + len <= SYN_HEAP_BYTES) {
        memcpy(buf, s->heap + (dva - SYN_HEAP), len);
        return true;
    }
    if (dva >= SYN_VDM && dva - SYN_VDM + len <= SYN_VDM_BYTES) {
        memcpy(buf, s->vdm + (dva - SYN_VDM), len);
        return true;
    }
    if (dva >= SYN_CODE && dva - SYN_CODE + len <= sizeof(syn_code)) {
        memcpy(buf, (const uint8_t *)syn_code + (dva - SYN_CODE), len);
        return true;
    }
    if (dva >= SYN_STORE_CODE && dva - SYN_STORE_CODE + len <= sizeof(syn_store_code)) {
        memcpy(buf, (const uint8_t *)syn_store_code + (dva - SYN_STORE_CODE), len);
        return true;
    }
    if (s->zls && dva >= SYN_ZLS_BASE && dva - SYN_ZLS_BASE + len <= SYN_ZLS_BYTES) {
        memcpy(buf, s->zls + (dva - SYN_ZLS_BASE), len);
        return true;
    }
    Fake fake = { .surface = s->surface };

    return fake_read(&fake, dva, buf, len);
}

static bool syn_write(void *opaque, uint32_t dva, const void *buf, size_t len)
{
    Synth *s = opaque;
    Fake fake = { .surface = s->surface };

    if (s->zls && dva >= SYN_ZLS_BASE && dva - SYN_ZLS_BASE + len <= SYN_ZLS_BYTES) {
        memcpy(s->zls + (dva - SYN_ZLS_BASE), buf, len);
        return true;
    }
    return fake_write(&fake, dva, buf, len);
}

static uint32_t syn_alloc(Synth *s, const void *data, uint32_t bytes)
{
    uint32_t at = SYN_HEAP + s->heap_used;

    g_assert_cmpuint(s->heap_used + bytes, <=, SYN_HEAP_BYTES);
    memcpy(s->heap + s->heap_used, data, bytes);
    s->heap_used = (s->heap_used + bytes + 15) & ~15u;
    return at;
}

static void syn_vdm(Synth *s, uint32_t word)
{
    g_assert_cmpuint(s->vdm_used + 4, <=, SYN_VDM_BYTES);
    memcpy(s->vdm + s->vdm_used, &word, 4);
    s->vdm_used += 4;
}

static uint32_t fbits(float f)
{
    uint32_t v;

    memcpy(&v, &f, sizeof(v));
    return v;
}

static Synth *syn_new(void)
{
    Synth *s = g_new0(Synth, 1);

    s->surface = g_malloc(TARGET_BYTES);
    s->heap = g_malloc0(SYN_HEAP_BYTES);
    s->vdm = g_malloc0(SYN_VDM_BYTES);
    /* the fixture's vertex constants state entry runs first, as in the capture */
    syn_vdm(s, 0x49808c1e);
    syn_vdm(s, 0);
    return s;
}

static void syn_free(Synth *s)
{
    g_free(s->surface);
    g_free(s->heap);
    g_free(s->vdm);
    g_free(s);
}

/* a ta state entry with both face groups set to the same isp words; ispb b8-15 is the line width in 1/16 */
static void syn_state2(Synth *s, const uint32_t front[3], const uint32_t back[3], uint32_t mte)
{
    const uint32_t block[] = {
        0xdfff, front[0], front[1], front[2], back[0], back[1], back[2],
        0x0c00000a, 0x1e078002, 0x0c000006,   /* the fixture's pixel program */
        0x80000027, 0x0000003b,               /* every tile of 640 x 960 */
        0x43a00000, 0x43a00000, 0x43f00000, 0x43f00000, 0x3f000000, 0x3f000000,
        0, 0x08001000, 0x3727c5ac, mte, 7, 1,
    };
    uint32_t at = syn_alloc(s, block, sizeof(block));
    const uint32_t pds[] = { at, 0x00c00026, 0x00204402, 0, 0, 0, 0, 0, 0, 0x00c00026, 0x00204403, 0,
                             0x07030223, 0x07040345, 0xaf000000 };

    syn_vdm(s, 0x40000000u | syn_alloc(s, pds, sizeof(pds)) >> 4);
    syn_vdm(s, 0);
}

/* a ta state entry carrying the given block, through the same state program as syn_state2 */
static void syn_state_block(Synth *s, const uint32_t *block, uint32_t words)
{
    uint32_t at = syn_alloc(s, block, words * 4);
    const uint32_t pds[] = { at, 0x00c00026, 0x00204402, 0, 0, 0, 0, 0, 0, 0x00c00026, 0x00204403, 0,
                             0x07030223, 0x07040345, 0xaf000000 };

    syn_vdm(s, 0x40000000u | syn_alloc(s, pds, sizeof(pds)) >> 4);
    syn_vdm(s, 0);
}

static void syn_state(Synth *s, uint32_t ispa, uint32_t ispb, uint32_t ispc, uint32_t mte)
{
    const uint32_t isp[3] = { ispa, ispb, ispc };

    syn_state2(s, isp, isp, mte);
}

typedef struct SynVertex {
    float x, y, z, w;   /* clip space */
    uint32_t bgra;
} SynVertex;

/* a vertex at pixel (px, py) of the 640 x 960 viewport and window depth z in 0..1 */
static SynVertex syn_px(float px, float py, float z, uint32_t bgra)
{
    return (SynVertex){ px / 320.0f - 1.0f, py / 480.0f - 1.0f, z * 2.0f - 1.0f, 1.0f, bgra };
}

/* prim: 0 list, 1 lines, 2 points, 3 strip; fan adds vdm b28 to a list */
static void syn_draw(Synth *s, uint32_t prim, bool fan, const SynVertex *v, uint32_t n)
{
    uint32_t *data = g_new(uint32_t, n * 8);
    uint32_t lead = s->index_lead;
    uint16_t *idx = g_new0(uint16_t, lead + n + 2);
    uint32_t vb, ib, pds_at, code = s->vertex_stores ? SYN_STORE_CODE : SYN_CODE;

    for (uint32_t i = 0; i < n; i++) {
        uint32_t *w = data + i * 8;

        w[0] = fbits(v[i].x);
        w[1] = fbits(v[i].y);
        w[2] = fbits(v[i].z);
        w[3] = fbits(v[i].w);
        /* components r, g, b, a as a gl colour; the bgra word holds them in bytes 2, 1, 0, 3 */
        for (int c = 0; c < 4; c++) {
            static const int byte_of[4] = { 2, 1, 0, 3 };

            w[4 + c] = fbits((float)(v[i].bgra >> (8 * byte_of[c]) & 0xff) / 255.0f);
        }
        idx[lead + i] = (uint16_t)i;
    }
    vb = syn_alloc(s, data, n * 32);
    ib = syn_alloc(s, idx, (lead + n + 2) * 2) + lead * 2;
    /* the fixture's vertex pds with two 4 dword blocks at a 32 byte stride and the pass through task, which
     * is whole in one phase (the fixture's w1 0xb7 would start its colour shader as a second phase) */
    const uint32_t pds[] = { vb, 0x0003, s->colours ? s->colours : vb + 16, 0x0403, (code - 0x94000000u) << 4 | 2, 0, 0, 0, 0x20, 0, 0, 0,
                             0x67800072, 0x2f032343, 0x2f072343, 0x030803e5, 0xaf000000 };

    pds_at = syn_alloc(s, pds, sizeof(pds));
    syn_vdm(s, 0x80000000u | (fan ? 1u << 28 : 0) | prim << 26 | 0x01c00000u | n);
    syn_vdm(s, ib);
    syn_vdm(s, 0xa0000000u);
    syn_vdm(s, 0x003fffffu);
    syn_vdm(s, 0x70000000u | pds_at >> 4);
    syn_vdm(s, 0x05800703u);
    g_free(data);
    g_free(idx);
}

/* a pixel rectangle as two triangles wound clockwise in memory */
static void syn_rect(Synth *s, float x0, float y0, float x1, float y1, float z, uint32_t bgra)
{
    const SynVertex v[6] = {
        syn_px(x0, y0, z, bgra), syn_px(x1, y0, z, bgra), syn_px(x1, y1, z, bgra),
        syn_px(x1, y1, z, bgra), syn_px(x0, y1, z, bgra), syn_px(x0, y0, z, bgra),
    };

    syn_draw(s, 0, false, v, 6);
}

/* runs the job and returns the frame (g_free it); every synthetic job must draw without errors */
static uint32_t *syn_run(Synth *s, SGXRenderStats *stats)
{
    SGXMem mem = { .opaque = s, .read = syn_read, .write = syn_write };
    SGXRenderJob job = { .vdm_start = SYN_VDM, .pbe = { 0, 0x003bf27f, 0x01ff8000, TARGET }, .threads = 2 };
    SGXFrame fb = { .width = WIDTH, .height = HEIGHT };

    job.zls = s->job_zls;
    if (s->threads) {
        job.threads = s->threads;
    }
    if (!job.zls.ctl) {
        job.zls.bg_depth = 1.0f;
    }
    syn_vdm(s, 0xc0000000u);
    job.code_base[2] = 0x94000000;
    fb.pixels = g_new(uint32_t, WIDTH * HEIGHT);
    for (uint32_t i = 0; i < WIDTH * HEIGHT; i++) {
        fb.pixels[i] = SYN_CLEAR;
    }
    {
        Mutable m[2] = { { s->surface, TARGET_BYTES }, { s->zls, SYN_ZLS_BYTES } };

        g_assert_true(render(&job, &mem, &fb, stats, m, s->zls ? 2 : 1));
    }
    if (stats->errors || stats->skipped_draws) {
        g_test_message("render error: %s", stats->last_error);
    }
    g_assert_cmpuint(stats->errors, ==, 0);
    g_assert_cmpuint(stats->skipped_draws, ==, 0);
    return fb.pixels;
}

#define AT(f, x, y) ((f)[(y) * WIDTH + (x)])
#define RED 0xffff0000u
#define GREEN 0xff00ff00u
#define BLUE 0xff0000ffu

static bool z_passes(int func, float a, float b)
{
    switch (func) {
    case Z_NEVER: return false;
    case Z_LESS: return a < b;
    case Z_EQUAL: return a == b;
    case Z_LEQUAL: return a <= b;
    case Z_GREATER: return a > b;
    case Z_NOTEQUAL: return a != b;
    case Z_GEQUAL: return a >= b;
    default: return true;
    }
}

/* every depth compare (ispa b22-24) against a first draw at depth 0.5, with the second draw nearer, equal
 * and farther; outside the overlap the second draw meets the cleared depth 1.0 */
static void test_synth_depth_compare(void)
{
    const float second[] = { 0.25f, 0.5f, 0.75f };

    for (int func = Z_NEVER; func <= Z_ALWAYS; func++) {
        for (size_t k = 0; k < G_N_ELEMENTS(second); k++) {
            Synth *s = syn_new();
            SGXRenderStats stats;
            uint32_t *f;

            syn_state(s, Z_ALWAYS << 22, 0xf0, 0, 0);
            syn_rect(s, 100, 100, 300, 300, 0.5f, RED);
            syn_state(s, (uint32_t)func << 22, 0xf0, 0, 0);
            syn_rect(s, 200, 200, 400, 400, second[k], GREEN);
            f = syn_run(s, &stats);
            g_assert_cmphex(AT(f, 150, 150), ==, RED);
            g_assert_cmphex(AT(f, 250, 250), ==, z_passes(func, second[k], 0.5f) ? GREEN : RED);
            g_assert_cmphex(AT(f, 350, 350), ==, z_passes(func, second[k], 1.0f) ? GREEN : SYN_CLEAR);
            g_assert_cmphex(AT(f, 50, 50), ==, SYN_CLEAR);
            g_free(f);
            syn_free(s);
        }
    }
}

/* ispa b20 keeps the depth buffer as it was: a later farther draw still passes less */
static void test_synth_depth_no_write(void)
{
    Synth *s = syn_new();
    SGXRenderStats stats;
    uint32_t *f;

    syn_state(s, Z_LESS << 22 | ISPA_NO_DEPTH_WRITE, 0xf0, 0, 0);
    syn_rect(s, 100, 100, 300, 300, 0.25f, RED);
    syn_state(s, Z_LESS << 22, 0xf0, 0, 0);
    syn_rect(s, 100, 100, 300, 300, 0.75f, GREEN);
    syn_rect(s, 100, 100, 300, 300, 0.9f, BLUE);   /* farther than the green that did write */
    f = syn_run(s, &stats);
    g_assert_cmphex(AT(f, 200, 200), ==, GREEN);
    g_free(f);
    syn_free(s);
}

/* depth is interpolated across a triangle: a slanted rectangle crosses a flat one along x = 320 */
static void test_synth_depth_interpolated(void)
{
    Synth *s = syn_new();
    SGXRenderStats stats;
    uint32_t *f;
    const SynVertex slant[6] = {
        syn_px(0, 100, 0.0f, GREEN), syn_px(640, 100, 1.0f, GREEN), syn_px(640, 200, 1.0f, GREEN),
        syn_px(640, 200, 1.0f, GREEN), syn_px(0, 200, 0.0f, GREEN), syn_px(0, 100, 0.0f, GREEN),
    };

    syn_state(s, Z_LESS << 22, 0xf0, 0, 0);
    syn_rect(s, 0, 100, 640, 200, 0.5f, RED);
    syn_draw(s, 0, false, slant, 6);
    f = syn_run(s, &stats);
    g_assert_cmphex(AT(f, 100, 150), ==, GREEN);
    g_assert_cmphex(AT(f, 310, 150), ==, GREEN);
    g_assert_cmphex(AT(f, 330, 150), ==, RED);
    g_assert_cmphex(AT(f, 600, 150), ==, RED);
    g_free(f);
    syn_free(s);
}

/* a stencil mask: the first draw writes ref 5 with replace on depth pass and no colour, the second draws a
 * full screen rectangle where the stencil equals 5, the third where it does not; ispc b0-7 write mask,
 * b8-15 compare mask, b16-18 zpass, b19-21 zfail, b22-24 sfail, b25-27 compare */
static void test_synth_stencil(void)
{
    Synth *s = syn_new();
    SGXRenderStats stats;
    uint32_t *f;

    syn_state(s, Z_ALWAYS << 22 | ISPA_STENCIL | ISPA_NO_COLOUR | 5, 0, 7u << 25 | 2u << 16 | 0xff00 | 0xff, 0);
    syn_rect(s, 100, 100, 300, 300, 0.5f, RED);
    syn_state(s, Z_ALWAYS << 22 | ISPA_STENCIL | ISPA_NO_DEPTH_WRITE | 5, 0xf0, 2u << 25 | 0xff00, 0);
    syn_rect(s, 0, 0, 640, 960, 0.5f, GREEN);
    syn_state(s, Z_ALWAYS << 22 | ISPA_STENCIL | ISPA_NO_DEPTH_WRITE | 5, 0xf0, 5u << 25 | 0xff00, 0);
    syn_rect(s, 0, 0, 640, 480, 0.5f, BLUE);
    f = syn_run(s, &stats);
    g_assert_cmphex(AT(f, 200, 200), ==, GREEN);
    g_assert_cmphex(AT(f, 50, 50), ==, BLUE);
    g_assert_cmphex(AT(f, 400, 400), ==, BLUE);
    g_assert_cmphex(AT(f, 400, 700), ==, SYN_CLEAR);
    g_free(f);
    syn_free(s);
}

/*
 * a depth only draw whose ta state leaves out the pds group, as games send a depth and stencil clear (header
 * d485: ispa, ispc, region, output select 08001800, mte, tsp 0): the pixel program it inherits iterates an
 * output set this draw does not have, and the draw must still write its depth. the green rectangle then
 * loses to it in the left half and passes over the red in the right
 */
static void test_synth_depth_only_inherits_program(void)
{
    Synth *s = syn_new();
    SGXRenderStats stats;
    uint32_t *f;
    const uint32_t clear[] = {
        0xd485, Z_ALWAYS << 22 | ISPA_NO_COLOUR, 0, 0x80000027, 0x0000003b, 0x08001800, 0, 0, 0,
    };

    syn_state(s, Z_ALWAYS << 22, 0xf0, 0, 0);
    syn_rect(s, 100, 100, 300, 300, 0.5f, RED);
    syn_state_block(s, clear, G_N_ELEMENTS(clear));
    syn_rect(s, 100, 100, 200, 300, 0.25f, BLUE);
    syn_state(s, Z_LESS << 22, 0xf0, 0, 0);
    syn_rect(s, 100, 100, 300, 300, 0.4f, GREEN);
    f = syn_run(s, &stats);
    g_assert_cmpuint(stats.draws, ==, 3);
    g_assert_cmphex(AT(f, 150, 200), ==, RED);
    g_assert_cmphex(AT(f, 250, 200), ==, GREEN);
    g_free(f);
    syn_free(s);
}

/* stencil ops on depth fail and increment: a nearer rectangle first, then two passes over a larger one */
static void test_synth_stencil_ops(void)
{
    Synth *s = syn_new();
    SGXRenderStats stats;
    uint32_t *f;

    syn_state(s, Z_ALWAYS << 22 | ISPA_NO_COLOUR, 0, 0, 0);
    syn_rect(s, 100, 100, 200, 200, 0.1f, RED);
    /* incr (3) on depth pass, replace with 9 (2) on depth fail */
    syn_state(s, Z_LESS << 22 | ISPA_STENCIL | ISPA_NO_COLOUR | ISPA_NO_DEPTH_WRITE | 9, 0,
              7u << 25 | 2u << 19 | 3u << 16 | 0xff00 | 0xff, 0);
    syn_rect(s, 50, 50, 250, 250, 0.5f, RED);
    syn_rect(s, 50, 50, 250, 250, 0.5f, RED);
    /* show the stencil values: 9 inside, 2 in the ring, 0 outside */
    syn_state(s, Z_ALWAYS << 22 | ISPA_STENCIL | ISPA_NO_DEPTH_WRITE | 9, 0xf0, 2u << 25 | 0xff00, 0);
    syn_rect(s, 0, 0, 640, 480, 0.0f, GREEN);
    syn_state(s, Z_ALWAYS << 22 | ISPA_STENCIL | ISPA_NO_DEPTH_WRITE | 2, 0xf0, 2u << 25 | 0xff00, 0);
    syn_rect(s, 0, 0, 640, 480, 0.0f, BLUE);
    f = syn_run(s, &stats);
    g_assert_cmphex(AT(f, 150, 150), ==, GREEN);
    g_assert_cmphex(AT(f, 60, 60), ==, BLUE);
    g_assert_cmphex(AT(f, 300, 300), ==, SYN_CLEAR);
    g_free(f);
    syn_free(s);
}

/* two sided stencil: ispa b11 in both groups; the second group serves faces wound clockwise in memory */
static void test_synth_stencil_two_sided(void)
{
    Synth *s = syn_new();
    SGXRenderStats stats;
    uint32_t *f;
    const uint32_t front[3] = { Z_ALWAYS << 22 | ISPA_STENCIL | ISPA_NO_COLOUR | 1u << 11 | 1, 0,
                                7u << 25 | 2u << 16 | 0xff00 | 0xff };
    const uint32_t back[3] = { Z_ALWAYS << 22 | ISPA_STENCIL | ISPA_NO_COLOUR | 1u << 11 | 2, 0,
                               7u << 25 | 2u << 16 | 0xff00 | 0xff };
    /* counter clockwise in memory: the first group writes 1 */
    const SynVertex ccw[3] = { syn_px(400, 100, 0.5f, RED), syn_px(600, 300, 0.5f, RED),
                               syn_px(600, 100, 0.5f, RED) };

    syn_state2(s, front, back, 0);
    syn_rect(s, 100, 100, 300, 300, 0.5f, RED);   /* clockwise: the second group writes 2 */
    syn_draw(s, 0, false, ccw, 3);
    syn_state(s, Z_ALWAYS << 22 | ISPA_STENCIL | 2, 0xf0, 2u << 25 | 0xff00, 0);
    syn_rect(s, 0, 0, 640, 480, 0.5f, GREEN);
    syn_state(s, Z_ALWAYS << 22 | ISPA_STENCIL | 1, 0xf0, 2u << 25 | 0xff00, 0);
    syn_rect(s, 0, 0, 640, 480, 0.5f, BLUE);
    f = syn_run(s, &stats);
    g_assert_cmphex(AT(f, 200, 200), ==, GREEN);
    g_assert_cmphex(AT(f, 580, 120), ==, BLUE);
    g_assert_cmphex(AT(f, 50, 50), ==, SYN_CLEAR);
    g_free(f);
    syn_free(s);
}

/* mte b0-1: 1 culls faces wound clockwise in memory, 2 the others, 0 none */
static void test_synth_cull(void)
{
    for (uint32_t cull = 0; cull < 3; cull++) {
        Synth *s = syn_new();
        SGXRenderStats stats;
        uint32_t *f;
        const SynVertex ccw[3] = { syn_px(400, 100, 0.5f, GREEN), syn_px(600, 300, 0.5f, GREEN),
                                   syn_px(600, 100, 0.5f, GREEN) };

        syn_state(s, Z_ALWAYS << 22, 0xf0, 0, 0x00088000u | cull);
        syn_rect(s, 100, 100, 300, 300, 0.5f, RED);
        syn_draw(s, 0, false, ccw, 3);
        f = syn_run(s, &stats);
        g_assert_cmphex(AT(f, 200, 200), ==, cull == 1 ? SYN_CLEAR : RED);
        g_assert_cmphex(AT(f, 580, 120), ==, cull == 2 ? SYN_CLEAR : GREEN);
        g_free(f);
        syn_free(s);
    }
}

/* ispb b4-7 colour write mask: r 8, g 4, b 2, a 1 */
static void test_synth_colour_mask(void)
{
    Synth *s = syn_new();
    SGXRenderStats stats;
    uint32_t *f;

    syn_state(s, Z_ALWAYS << 22, 0x80, 0, 0);
    syn_rect(s, 100, 100, 300, 300, 0.5f, 0x80ffffffu);
    syn_state(s, Z_ALWAYS << 22, 0x30, 0, 0);
    syn_rect(s, 400, 100, 600, 300, 0.5f, 0x80ffffffu);
    f = syn_run(s, &stats);
    g_assert_cmphex(AT(f, 200, 200), ==, 0xffff2020u);
    g_assert_cmphex(AT(f, 500, 200), ==, 0x802020ffu);
    g_free(f);
    syn_free(s);
}

/* strips (vdm prim 3) and fans (list with b28) cover the same rectangle as the two triangles of a list */
static void test_synth_strip_fan(void)
{
    Synth *s = syn_new();
    SGXRenderStats stats;
    uint32_t *f;
    const SynVertex strip[4] = { syn_px(100, 100, 0.5f, RED), syn_px(300, 100, 0.5f, RED),
                                 syn_px(100, 300, 0.5f, RED), syn_px(300, 300, 0.5f, RED) };
    const SynVertex fan[5] = { syn_px(500, 200, 0.5f, GREEN), syn_px(400, 100, 0.5f, GREEN),
                               syn_px(600, 100, 0.5f, GREEN), syn_px(600, 300, 0.5f, GREEN),
                               syn_px(400, 300, 0.5f, GREEN) };

    syn_state(s, Z_ALWAYS << 22, 0xf0, 0, 0);
    syn_draw(s, 3, false, strip, 4);
    syn_draw(s, 0, true, fan, 5);
    f = syn_run(s, &stats);
    g_assert_cmpuint(stats.prims, ==, 5);
    for (int y = 100; y < 300; y += 13) {
        for (int x = 100; x < 300; x += 13) {
            g_assert_cmphex(AT(f, x, y), ==, RED);
        }
    }
    g_assert_cmphex(AT(f, 500, 120), ==, GREEN);   /* the three triangles of the fan */
    g_assert_cmphex(AT(f, 590, 200), ==, GREEN);
    g_assert_cmphex(AT(f, 500, 290), ==, GREEN);
    g_assert_cmphex(AT(f, 410, 200), ==, SYN_CLEAR);  /* the fan stays open between its last and first edge */
    g_assert_cmphex(AT(f, 99, 200), ==, SYN_CLEAR);
    g_assert_cmphex(AT(f, 300, 200), ==, SYN_CLEAR);
    g_free(f);
    syn_free(s);
}

/* 16 bit indices may start on either half of a word: one index too early, the rectangle loses a triangle */
static void test_synth_index_start(void)
{
    for (uint32_t lead = 0; lead < 4; lead++) {
        Synth *s = syn_new();
        SGXRenderStats stats;
        uint32_t *f;

        s->index_lead = lead;
        syn_state(s, Z_ALWAYS << 22, 0xf0, 0, 0);
        syn_rect(s, 100, 100, 300, 300, 0.5f, RED);
        f = syn_run(s, &stats);
        g_assert_cmpuint(stats.prims, ==, 2);
        for (int y = 90; y < 310; y++) {
            for (int x = 90; x < 310; x++) {
                bool in = x >= 100 && x < 300 && y >= 100 && y < 300;

                g_assert_cmphex(AT(f, x, y), ==, in ? RED : SYN_CLEAR);
            }
        }
        g_free(f);
        syn_free(s);
    }
}

/*
 * a mesh big enough for the vertex worker pool (a strip of 600 vertices whose colours and depths all differ)
 * draws the same frame shaded on one thread and on eight
 */
static void test_synth_parallel_vertices(void)
{
    enum { N = 600 };
    uint32_t *frames[2];
    SGXRenderStats stats[2];

    for (int run = 0; run < 2; run++) {
        Synth *s = syn_new();
        SynVertex *v = g_new(SynVertex, N);

        for (uint32_t i = 0; i < N; i++) {
            float px = 20.0f + (float)(i / 2) * 2.0f, py = i & 1 ? 900.0f - (float)(i % 37) * 9.0f : 40.0f + (float)(i % 29) * 7.0f;
            uint32_t bgra = 0xff000000u | (i * 2654435761u >> 8 & 0xffffffu);

            v[i] = syn_px(px, py, (float)(i % 101) / 101.0f, bgra);
        }
        s->threads = run ? 8 : 1;
        syn_state(s, Z_LESS << 22, 0xf0, 0, 0);
        syn_draw(s, 3, false, v, N);
        frames[run] = syn_run(s, &stats[run]);
        g_free(v);
        syn_free(s);
    }
    g_assert_cmpuint(stats[0].parallel_vertices, ==, 0);
    g_assert_cmpuint(stats[1].parallel_vertices, ==, N);
    g_assert_cmpuint(stats[0].prims, ==, stats[1].prims);
    g_assert_cmpuint(stats[0].pixels, ==, stats[1].pixels);
    g_assert_cmpmem(frames[0], WIDTH * HEIGHT * 4, frames[1], WIDTH * HEIGHT * 4);
    g_free(frames[0]);
    g_free(frames[1]);
}

/*
 * a list of 300 triangles, a third of them with no area, set up on one thread and on eight: the gpu build sets
 * primitives up on the worker pool and closes the gaps the dropped ones leave
 */
static void test_synth_parallel_setup(void)
{
    enum { N = 300 };
    uint32_t *frames[2];
    SGXRenderStats stats[2];

    for (int run = 0; run < 2; run++) {
        Synth *s = syn_new();
        SynVertex *v = g_new(SynVertex, N * 3);

        for (uint32_t i = 0; i < N; i++) {
            float px = 20.0f + (float)(i % 20) * 30.0f, py = 20.0f + (float)(i / 20) * 40.0f;
            uint32_t bgra = 0xff000000u | (i * 2654435761u >> 8 & 0xffffffu);

            v[3 * i] = syn_px(px, py, 0.5f, bgra);
            v[3 * i + 1] = syn_px(px + 45.0f, py + 5.0f, 0.5f, bgra);
            v[3 * i + 2] = i % 3 == 1 ? v[3 * i + 1] : syn_px(px + 10.0f, py + 55.0f, 0.5f, bgra);
        }
        s->threads = run ? 8 : 1;
        syn_state(s, Z_ALWAYS << 22, 0xf0, 0, 0);
        syn_draw(s, 0, false, v, N * 3);
        frames[run] = syn_run(s, &stats[run]);
        g_free(v);
        syn_free(s);
    }
    g_assert_cmpuint(stats[0].pixels, ==, stats[1].pixels);
    g_assert_cmpmem(frames[0], WIDTH * HEIGHT * 4, frames[1], WIDTH * HEIGHT * 4);
    g_free(frames[0]);
    g_free(frames[1]);
}

/* lines (vdm prim 1) are ispa b28-31 + 1 pixels wide; points (prim 2) without a size output are one pixel */
static void test_synth_lines_points(void)
{
    Synth *s = syn_new();
    SGXRenderStats stats;
    uint32_t *f;
    const SynVertex lines[4] = { syn_px(100, 500.5f, 0.5f, RED), syn_px(300, 500.5f, 0.5f, RED),
                                 syn_px(400.5f, 400, 0.5f, GREEN), syn_px(400.5f, 600, 0.5f, GREEN) };
    const SynVertex points[2] = { syn_px(50.5f, 50.5f, 0.5f, BLUE), syn_px(600.5f, 900.5f, 0.5f, BLUE) };

    syn_state(s, Z_ALWAYS << 22, 0xf0, 0, 0);
    syn_draw(s, 1, false, lines, 4);
    syn_state(s, Z_ALWAYS << 22 | 3u << 28, 0xf0, 0, 0);
    syn_draw(s, 1, false, (const SynVertex[2]){ syn_px(100, 700, 0.5f, GREEN), syn_px(300, 700, 0.5f, GREEN) }, 2);
    syn_draw(s, 2, false, points, 2);
    f = syn_run(s, &stats);
    g_assert_cmphex(AT(f, 200, 500), ==, RED);
    g_assert_cmphex(AT(f, 200, 499), ==, SYN_CLEAR);
    g_assert_cmphex(AT(f, 200, 501), ==, SYN_CLEAR);
    g_assert_cmphex(AT(f, 400, 500), ==, GREEN);
    g_assert_cmphex(AT(f, 399, 500), ==, SYN_CLEAR);
    /* 4 pixels wide around y = 700 */
    g_assert_cmphex(AT(f, 200, 698), ==, GREEN);
    g_assert_cmphex(AT(f, 200, 701), ==, GREEN);
    g_assert_cmphex(AT(f, 200, 696), ==, SYN_CLEAR);
    g_assert_cmphex(AT(f, 200, 703), ==, SYN_CLEAR);
    g_assert_cmphex(AT(f, 50, 50), ==, BLUE);
    g_assert_cmphex(AT(f, 51, 50), ==, SYN_CLEAR);
    g_assert_cmphex(AT(f, 50, 51), ==, SYN_CLEAR);
    g_assert_cmphex(AT(f, 600, 900), ==, BLUE);
    g_free(f);
    syn_free(s);
}

/* a triangle crossing the near plane (z < -w) and one with a vertex behind the eye (w < 0) are clipped,
 * not dropped and not drawn wrapped around */
static void test_synth_clipping(void)
{
    Synth *s = syn_new();
    SGXRenderStats stats;
    uint32_t *f;
    /* clip z runs from -0.5 at the left to -1.5 at the right, so the near plane cuts it at x = 320 */
    const SynVertex near[3] = {
        { -1.0f, -0.6f, -0.5f, 1.0f, RED }, { 1.0f, -0.6f, -1.5f, 1.0f, RED }, { 1.0f, -0.4f, -1.5f, 1.0f, RED },
    };
    const SynVertex near2[3] = {
        { -1.0f, -0.6f, -0.5f, 1.0f, RED }, { 1.0f, -0.4f, -1.5f, 1.0f, RED }, { -1.0f, -0.4f, -0.5f, 1.0f, RED },
    };
    /* the third vertex sits behind the eye: only the part with w > 0 is drawn, towards the first two */
    const SynVertex behind[3] = {
        { -0.5f, 0.4f, 0.0f, 1.0f, GREEN }, { 0.5f, 0.4f, 0.0f, 1.0f, GREEN }, { 0.0f, 0.6f, 0.0f, -1.0f, GREEN },
    };

    syn_state(s, Z_ALWAYS << 22, 0xf0, 0, 0);
    syn_draw(s, 0, false, near, 3);
    syn_draw(s, 0, false, near2, 3);
    syn_draw(s, 0, false, behind, 3);
    f = syn_run(s, &stats);
    g_assert_cmphex(AT(f, 100, 240), ==, RED);
    g_assert_cmphex(AT(f, 310, 240), ==, RED);
    g_assert_cmphex(AT(f, 330, 240), ==, SYN_CLEAR);
    g_assert_cmphex(AT(f, 600, 240), ==, SYN_CLEAR);
    /* window y of the first two vertices is 672; the w > 0 part lies between them and y = 960 */
    g_assert_cmphex(AT(f, 320, 680), ==, GREEN);
    g_assert_cmphex(AT(f, 320, 660), ==, SYN_CLEAR);
    g_free(f);
    syn_free(s);
}

/*
 * the guard band (vertex.c) cuts a triangle reaching 100000 pixels left of the target, which keeps the snapped
 * edge functions in their integers; the part on screen keeps its exact edges. its long edges run from (-100000,
 * 480) to (600, 0) and (600, 960), crossing x = 300 at y = 1.43 and 958.57 and x = 599 at y = 0.005 and 959.995
 */
static void test_synth_guard_band(void)
{
    Synth *s = syn_new();
    SGXRenderStats stats;
    uint32_t *f;
    const SynVertex far[3] = { syn_px(-100000, 480, 0.5f, RED), syn_px(600, 0, 0.5f, RED),
                               syn_px(600, 960, 0.5f, RED) };

    syn_state(s, Z_ALWAYS << 22, 0xf0, 0, 0);
    syn_draw(s, 0, false, far, 3);
    f = syn_run(s, &stats);
    g_assert_cmphex(AT(f, 0, 480), ==, RED);
    g_assert_cmphex(AT(f, 300, 0), ==, SYN_CLEAR);
    g_assert_cmphex(AT(f, 300, 1), ==, RED);
    g_assert_cmphex(AT(f, 300, 958), ==, RED);
    g_assert_cmphex(AT(f, 300, 959), ==, SYN_CLEAR);
    g_assert_cmphex(AT(f, 599, 0), ==, RED);
    g_assert_cmphex(AT(f, 599, 959), ==, RED);
    g_assert_cmphex(AT(f, 600, 480), ==, SYN_CLEAR);
    g_free(f);
    syn_free(s);
}

/*
 * depth bias as the probe's depth-bias case draws it: coplanar rectangles with depth less, the second pulled
 * nearer (ispb units field -16, the driver's clamp of glPolygonOffset(0, -64)) and the third pushed away (15);
 * a slope factor alone (ispb b20-24) lifts a slanted rectangle off an identical one
 */
static void test_synth_depth_bias(void)
{
    Synth *s = syn_new();
    SGXRenderStats stats;
    uint32_t *f;
    const SynVertex slant[6] = {
        syn_px(0, 600, 0.2f, RED), syn_px(640, 600, 0.8f, RED), syn_px(640, 700, 0.8f, RED),
        syn_px(640, 700, 0.8f, RED), syn_px(0, 700, 0.2f, RED), syn_px(0, 600, 0.2f, RED),
    };
    SynVertex slant2[6];

    for (int i = 0; i < 6; i++) {
        slant2[i] = slant[i];
        slant2[i].bgra = GREEN;
    }
    syn_state(s, Z_LESS << 22, 0xf0, 0, 0);
    syn_rect(s, 0, 0, 640, 400, 0.25f, RED);
    syn_state(s, Z_LESS << 22, 0xf0 | 0x10u << 15, 0, 0);
    syn_rect(s, 0, 0, 320, 400, 0.25f, GREEN);
    syn_state(s, Z_LESS << 22, 0xf0 | 0x0fu << 15, 0, 0);
    syn_rect(s, 320, 0, 640, 400, 0.25f, BLUE);
    syn_state(s, Z_LESS << 22, 0xf0, 0, 0);
    syn_draw(s, 0, false, slant, 6);
    syn_state(s, Z_LESS << 22, 0xf0 | 0x1fu << 20, 0, 0);
    syn_draw(s, 0, false, slant2, 6);
    f = syn_run(s, &stats);
    g_assert_cmphex(AT(f, 160, 200), ==, GREEN);
    g_assert_cmphex(AT(f, 480, 200), ==, RED);
    g_assert_cmphex(AT(f, 320, 650), ==, GREEN);
    g_free(f);
    syn_free(s);
}

/* a 4x msaa render (job scale 2) keeps its pixel sized viewport and region clips while the frame holds
 * 2 x 2 samples a pixel: a rectangle lands at twice its coordinates */
static void test_synth_msaa_scale(void)
{
    Synth *s = syn_new();
    SGXRenderStats stats;
    SGXMem mem = { .opaque = s, .read = syn_read, .write = syn_write };
    SGXRenderJob job = { .vdm_start = SYN_VDM, .pbe = { 0, 0x003bf27f, 0x01ff8000, TARGET }, .threads = 2,
                         .scale = 2 };
    SGXFrame fb = { .width = 2 * WIDTH, .height = 2 * HEIGHT };

    job.zls.bg_depth = 1.0f;
    job.code_base[2] = 0x94000000;
    syn_state(s, Z_ALWAYS << 22, 0xf0, 0, 0);
    syn_rect(s, 100, 100, 300, 300, 0.5f, RED);
    syn_vdm(s, 0xc0000000u);
    fb.pixels = g_new(uint32_t, (size_t)fb.width * fb.height);
    for (size_t i = 0; i < (size_t)fb.width * fb.height; i++) {
        fb.pixels[i] = SYN_CLEAR;
    }
    g_assert_true(render(&job, &mem, &fb, &stats, (const Mutable[]){ { s->surface, TARGET_BYTES } }, 1));
    g_assert_cmpuint(stats.errors, ==, 0);
    g_assert_cmphex(fb.pixels[(size_t)200 * fb.width + 200], ==, RED);
    g_assert_cmphex(fb.pixels[(size_t)599 * fb.width + 599], ==, RED);
    g_assert_cmphex(fb.pixels[(size_t)199 * fb.width + 400], ==, SYN_CLEAR);
    g_assert_cmphex(fb.pixels[(size_t)400 * fb.width + 600], ==, SYN_CLEAR);
    g_free(fb.pixels);
    syn_free(s);
}

/* sgx_job_execute with a frame twice the pbe's clip stores every 2 x 2 pixels as their average: a rectangle
 * that starts on an odd frame column leaves a half covered target column (the msaa resolve's downscale) */
static void test_synth_execute_downscale(void)
{
    Synth *s = syn_new();
    SGXRenderStats stats;
    SGXMem mem = { .opaque = s, .read = syn_read, .write = syn_write };
    /* a linear 320 x 480 target at the pitch of 1024 */
    SGXRenderJob job = { .vdm_start = SYN_VDM, .pbe = { 0, 479u << 12 | 319u, 0x01ff8000, TARGET }, .threads = 2,
                         .scale = 1, .frame_w = WIDTH, .frame_h = HEIGHT };
    const char *why = "unset";
    bool ended = false;
    uint32_t px[3];

    memset(s->surface, 0, TARGET_BYTES);
    job.zls.bg_depth = 1.0f;
    job.code_base[2] = 0x94000000;
    syn_state(s, Z_ALWAYS << 22, 0xf0, 0, 0);
    syn_rect(s, 101, 100, 300, 300, 0.5f, 0xff0000feu);
    syn_vdm(s, 0xc0000000u);
    g_assert_cmpuint(sgx_job_downscale(&job), ==, 2);
    g_assert_true(execute(&job, &mem, &stats, &ended, &why, (const Mutable[]){ { s->surface, TARGET_BYTES } }, 1));
    g_assert_true(ended);
    g_assert_null(why);
    g_assert_cmpuint(stats.errors, ==, 0);
    memcpy(&px[0], s->surface + ((size_t)100 * 1024 + 100) * 4, 4);
    memcpy(&px[1], s->surface + ((size_t)100 * 1024 + 50) * 4, 4);
    memcpy(&px[2], s->surface + ((size_t)100 * 1024 + 49) * 4, 4);
    g_assert_cmphex(px[0], ==, 0xff0000feu);
    g_assert_cmphex(px[1], ==, 0x8000007fu);   /* half of 0xff0000fe over the cleared 0, rounded */
    g_assert_cmphex(px[2], ==, 0);
    syn_free(s);
}

/*
 * a job loads only the rows it draws, and draws without a common tile may run at once. so: what it does not cover keeps
 * the target's old pixels, and where rectangles overlap the later one is on top
 */
static void test_synth_execute_partial(void)
{
    Synth *s = syn_new();
    SGXRenderStats stats;
    SGXMem mem = { .opaque = s, .read = syn_read, .write = syn_write };
    SGXRenderJob job = { .vdm_start = SYN_VDM, .pbe = { 0, (HEIGHT - 1) << 12 | (WIDTH - 1), 0x01ff8000, TARGET },
                         .threads = 2, .scale = 1 };
    const struct { int x0, y0, x1, y1; uint32_t colour; } rects[] = {
        { 101, 203, 300, 300, 0xff0000feu }, { 400, 210, 500, 260, 0xff00fe00u }, { 250, 250, 420, 330, 0xfffe0000u },
        { 10, 220, 60, 240, 0xff808080u }, { 260, 255, 280, 270, 0xff102030u },
    };
    uint32_t *want = g_new(uint32_t, TARGET_BYTES / 4), *got = (uint32_t *)s->surface;
    const char *why = "unset";
    bool ended = false;

    for (uint32_t i = 0; i < TARGET_BYTES / 4; i++) {
        want[i] = got[i] = i * 2654435761u;
    }
    job.zls.bg_depth = 1.0f;
    job.code_base[2] = 0x94000000;
    syn_state(s, Z_ALWAYS << 22, 0xf0, 0, 0);
    for (size_t k = 0; k < ARRAY_SIZE(rects); k++) {
        syn_rect(s, rects[k].x0, rects[k].y0, rects[k].x1, rects[k].y1, 0.5f, rects[k].colour);
        for (int y = rects[k].y0; y < rects[k].y1; y++) {
            for (int x = rects[k].x0; x < rects[k].x1; x++) {
                want[(size_t)y * 1024 + x] = rects[k].colour;
            }
        }
    }
    syn_vdm(s, 0xc0000000u);
    g_assert_true(execute(&job, &mem, &stats, &ended, &why, (const Mutable[]){ { s->surface, TARGET_BYTES } }, 1));
    g_assert_true(ended);
    g_assert_null(why);
    g_assert_cmpuint(stats.errors, ==, 0);
    g_assert_cmpmem(want, TARGET_BYTES, got, TARGET_BYTES);
    g_free(want);
    syn_free(s);
}

/* a job whose only rectangle has no width has something to draw and still draws nothing, so the target stays as it is */
static void test_synth_execute_empty(void)
{
    Synth *s = syn_new();
    SGXRenderStats stats;
    SGXMem mem = { .opaque = s, .read = syn_read, .write = syn_write };
    SGXRenderJob job = { .vdm_start = SYN_VDM, .pbe = { 0, (HEIGHT - 1) << 12 | (WIDTH - 1), 0x01ff8000, TARGET },
                         .threads = 2, .scale = 1 };
    uint32_t *want = g_new(uint32_t, TARGET_BYTES / 4), *got = (uint32_t *)s->surface;
    const char *why = "unset";
    bool ended = false;

    for (uint32_t i = 0; i < TARGET_BYTES / 4; i++) {
        want[i] = got[i] = i * 2654435761u;
    }
    job.zls.bg_depth = 1.0f;
    job.code_base[2] = 0x94000000;
    syn_state(s, Z_ALWAYS << 22, 0xf0, 0, 0);
    syn_rect(s, 100, 100, 100, 300, 0.5f, RED);
    syn_vdm(s, 0xc0000000u);
    g_assert_true(execute(&job, &mem, &stats, &ended, &why, (const Mutable[]){ { s->surface, TARGET_BYTES } }, 1));
    g_assert_true(ended);
    g_assert_null(why);
    g_assert_cmpuint(stats.errors, ==, 0);
    g_assert_cmpmem(want, TARGET_BYTES, got, TARGET_BYTES);
    g_free(want);
    syn_free(s);
}

/* the zls order covers every pixel of a padded buffer once, and a tile is 512 words of 32 x 16 */
static void test_zls_index(void)
{
    const uint32_t w = 72, pw = 96, ph = 48;
    uint8_t *seen = g_malloc0(pw * ph);

    for (uint32_t y = 0; y < ph; y++) {
        for (uint32_t x = 0; x < pw; x++) {
            uint32_t i = sgx_zls_index(x, y, w);

            g_assert_cmpuint(i, <, pw * ph);
            g_assert_cmpuint(seen[i], ==, 0);
            seen[i] = 1;
        }
    }
    g_free(seen);
    /* the 545 captures' order: y0 x0 y1 x1 ..., the right 16 columns of a tile after the left ones */
    g_assert_cmpuint(sgx_zls_index(0, 1, w), ==, 1);
    g_assert_cmpuint(sgx_zls_index(1, 0, w), ==, 2);
    g_assert_cmpuint(sgx_zls_index(16, 0, w), ==, 256);
    g_assert_cmpuint(sgx_zls_index(32, 0, w), ==, 512);
    g_assert_cmpuint(sgx_zls_index(0, 16, w), ==, 3 * 512);
}

/* the table driven whole buffer moves match sgx_zls_index pixel by pixel, padding included, at odd sizes */
static void test_zls_tiling(void)
{
    static const uint32_t sizes[][2] = { { 640, 960 }, { 72, 40 }, { 33, 17 }, { 1, 1 }, { 31, 15 } };

    for (size_t k = 0; k < G_N_ELEMENTS(sizes); k++) {
        uint32_t w = sizes[k][0], h = sizes[k][1];
        uint32_t pw = (w + 31) & ~31u, ph = (h + 15) & ~15u;
        size_t n = (size_t)pw * ph;
        float *lin = g_new(float, (size_t)w * h), *back = g_new(float, (size_t)w * h), *tiled = g_new(float, n);
        uint8_t *lin8 = g_new(uint8_t, (size_t)w * h), *back8 = g_new(uint8_t, (size_t)w * h);
        uint8_t *tiled8 = g_new(uint8_t, n);

        for (size_t i = 0; i < (size_t)w * h; i++) {
            lin[i] = (float)i * 0.25f;
            lin8[i] = (uint8_t)(i * 7 + 1);
        }
        sgx_zls_tile_f32(lin, tiled, w, h, -2.0f);
        sgx_zls_tile_u8(lin8, tiled8, w, h, 0xee);
        for (uint32_t y = 0; y < ph; y++) {
            for (uint32_t x = 0; x < pw; x++) {
                uint32_t i = sgx_zls_index(x, y, w);
                bool in = x < w && y < h;

                g_assert_cmpfloat(tiled[i], ==, in ? lin[(size_t)y * w + x] : -2.0f);
                g_assert_cmpuint(tiled8[i], ==, in ? lin8[(size_t)y * w + x] : 0xee);
            }
        }
        sgx_zls_untile_f32(tiled, back, w, h);
        sgx_zls_untile_u8(tiled8, back8, w, h);
        g_assert_cmpmem(back, (size_t)w * h * 4, lin, (size_t)w * h * 4);
        g_assert_cmpmem(back8, (size_t)w * h, lin8, (size_t)w * h);
        g_free(lin);
        g_free(back);
        g_free(tiled);
        g_free(lin8);
        g_free(back8);
        g_free(tiled8);
    }
}

/*
 * depth and stencil kept across two renders, as the probe's depth-reload cases need: the first render stores
 * (zls control 3d9) a near rectangle's depth and a stencil of 7, the second loads both (3ff); its farther
 * draw stays hidden where the first one was, and a stencil equal test finds the 7s. a third render without
 * the load bits starts from the background depth again
 */
static void test_synth_zls_reload(void)
{
    uint8_t *zls = g_malloc0(SYN_ZLS_BYTES);
    const SGXZls store = { .ctl = 0x3d9, .depth = SYN_ZLS_BASE + SYN_ZLS_DEPTH,
                           .stencil = SYN_ZLS_BASE + SYN_ZLS_STENCIL, .bg_depth = 1.0f };
    SGXZls load = store;
    SGXRenderStats stats;
    Synth *s;
    uint32_t *f;

    load.ctl = 0x3ff;
    s = syn_new();
    s->zls = zls;
    s->job_zls = store;
    syn_state(s, Z_LESS << 22 | ISPA_STENCIL | 7, 0xf0, 7u << 25 | 2u << 16 | 0xff00 | 0xff, 0);
    syn_rect(s, 100, 100, 300, 300, 0.25f, RED);
    f = syn_run(s, &stats);
    g_assert_cmphex(AT(f, 200, 200), ==, RED);
    g_free(f);
    syn_free(s);

    s = syn_new();
    s->zls = zls;
    s->job_zls = load;
    syn_state(s, Z_LESS << 22, 0xf0, 0, 0);
    syn_rect(s, 0, 0, 640, 480, 0.5f, GREEN);
    syn_state(s, Z_ALWAYS << 22 | ISPA_STENCIL | ISPA_NO_DEPTH_WRITE | 7, 0xf0, 2u << 25 | 0xff00, 0);
    syn_rect(s, 0, 600, 640, 960, 0.5f, BLUE);
    syn_rect(s, 150, 150, 160, 160, 0.0f, BLUE);
    f = syn_run(s, &stats);
    g_assert_cmphex(AT(f, 200, 200), ==, SYN_CLEAR);  /* hidden by the loaded depth 0.25 */
    g_assert_cmphex(AT(f, 400, 400), ==, GREEN);
    g_assert_cmphex(AT(f, 155, 155), ==, BLUE);       /* the loaded stencil is 7 there */
    g_assert_cmphex(AT(f, 200, 700), ==, SYN_CLEAR);  /* and 0 everywhere else */
    g_free(f);
    syn_free(s);

    s = syn_new();
    s->zls = zls;
    s->job_zls = store;
    syn_state(s, Z_LESS << 22, 0xf0, 0, 0);
    syn_rect(s, 0, 0, 640, 480, 0.5f, GREEN);
    f = syn_run(s, &stats);
    g_assert_cmphex(AT(f, 200, 200), ==, GREEN);
    g_free(f);
    syn_free(s);
    g_free(zls);
}

/*
 * the sgx543's pixel inputs: draws built straight into the renderer, each showing one register its program was
 * given in a column of its own. with a full colour mask the frame holds the register as it is
 */
#define IN_COL 8u
#define IN_COLS 8u
#define IN_W (IN_COL * IN_COLS)
#define IN_H 64u
#define IN_FLAT 32u  /* rows above it have constant inputs, rows below varying ones in perspective */
#define IN_CODE 0x1000u
#define IN_TEX 0x8000u
#define IN_BYTES 0xf000u

typedef struct Inputs {
    uint8_t mem[IN_BYTES];
    USSEProgram *prog[IN_COLS];
    uint32_t code_used;
    Renderer r;
    SGXRenderJob job;
    SGXFrame fb;
    SGXRenderStats stats;
    DrawState draws[IN_COLS];
    Vertex verts[8];
    Prim prims[IN_COLS * 4];
    uint32_t *cpu;  /* the cpu's frame */
} Inputs;

static bool in_read(void *opaque, uint32_t dva, void *buf, size_t len)
{
    Inputs *in = opaque;

    if (dva >= IN_BYTES || len > IN_BYTES - dva) {
        return false;
    }
    memcpy(buf, in->mem + dva, len);
    return true;
}

static bool in_write(void *opaque, uint32_t dva, const void *buf, size_t len)
{
    return false;
}

static const SGXMem *in_mem(Inputs *in)
{
    static SGXMem mem = { .read = in_read, .write = in_write };

    mem.opaque = in;
    return &mem;
}

/* two rectangles: set 0 is a texture coordinate, set 1 four components */
static Inputs *in_new(void)
{
    static const float corner[4][2] = { { 0, 0 }, { 1, 0 }, { 1, 1 }, { 0, 1 } };
    static const float constant[4] = { 0.25f, 0.5f, 1.0f, 0.75f };
    Inputs *in = g_new0(Inputs, 1);
    Renderer *r = &in->r;

    for (uint32_t i = 0; i < 8; i++) {
        const float *c = corner[i & 3];
        bool vary = i >= 4;
        Vertex *v = &in->verts[i];

        v->x = c[0] * IN_W;
        v->y = (vary ? IN_FLAT : 0) + c[1] * IN_FLAT;
        v->z = 0.5f;
        v->w = vary ? 1.0f + c[0] + 0.5f * c[1] : 1.0f;
        v->var[0] = vary ? c[0] * 3.0f - 1.0f : 0.5f;
        v->var[1] = vary ? c[1] * 2.0f - 0.5f : 0.5f;
        for (int k = 0; k < 4; k++) {
            v->var[2 + k] = vary ? c[k & 1] * 1.5f - 0.25f * (float)k : constant[k];
        }
    }
    in->job = (SGXRenderJob){ .core = SGX_CORE_543, .threads = 2 };
    in->fb = (SGXFrame){ .width = IN_W, .height = IN_H, .pixels = g_new(uint32_t, IN_W * IN_H) };
    r->job = &in->job;
    r->mem = in_mem(in);
    r->fb = &in->fb;
    r->stats = &in->stats;
    r->scale = 1.0f;
    r->env = (USSEEnv){ .opaque = r, .sample = tsp_sample, .mem = r->mem };
    r->draws = in->draws;
    r->verts = in->verts;
    r->nverts = 8;
    r->prims = in->prims;
    r->mask = g_malloc(IN_W * IN_H);
    r->depth = g_new(float, IN_W * IN_H);
    r->stencil = g_malloc(IN_W * IN_H);
    pthread_mutex_init(&r->programs.lock, NULL);
    sgx_tex_cache_init(&r->tex, r->mem, SGX_CORE_543, NULL);
    return in;
}

static void in_free(Inputs *in)
{
    for (uint32_t i = 0; i < in->r.ndraws; i++) {
        g_free(in->prog[i]);
    }
    sgx_tex_cache_free(&in->r.tex);
    pthread_mutex_destroy(&in->r.programs.lock);
    g_free(in->r.mask);
    g_free(in->r.depth);
    g_free(in->r.stencil);
    g_free(in->fb.pixels);
    g_free(in->cpu);
    g_free(in);
}

/* the next column shows pa[reg] after the program's n words; the caller adds the inputs */
static PixelProgram *in_draw(Inputs *in, const uint64_t *words, uint32_t n, uint32_t reg)
{
    static const uint32_t tri[4][3] = { { 0, 1, 2 }, { 2, 3, 0 }, { 4, 5, 6 }, { 6, 7, 4 } };
    /* mov o0, pa[reg], then nop [end] */
    const uint64_t tail[2] = { 0x50810009a0000000ull | (uint64_t)reg << 7, 0xfb275000a0200000ull };
    uint32_t i = in->r.ndraws++, at = IN_CODE + in->code_used;
    DrawState *ds = &in->draws[i];

    g_assert_cmpuint(i, <, IN_COLS);
    memcpy(in->mem + at, words, n * 8);
    memcpy(in->mem + at + n * 8, tail, sizeof(tail));
    in->code_used += (n * 8 + sizeof(tail) + 15) & ~15u;
    in->prog[i] = g_new0(USSEProgram, 1);
    g_assert_cmpint(usse_program_load(in->prog[i], in->r.mem, true, 0, at, 0), ==, USSE_OK);
    ds->isp[0][0] = ds->isp[1][0] = Z_ALWAYS << 22;
    ds->pass = PASS_OPAQUE;
    ds->clip[0] = (int)(i * IN_COL);
    ds->clip[2] = (int)((i + 1) * IN_COL);
    ds->clip[3] = IN_H;
    ds->layout = (OutputLayout){ .count = 10, .colour0 = -1, .psize = -1, .set_off = { 4, 6 }, .set_size = { 2, 4 },
                                 .nsets = 2 };
    ds->pix.valid = true;
    ds->pix.code = in->prog[i];
    for (uint32_t k = 0; k < 4; k++) {
        Prim *p = &in->prims[in->r.nprims++];

        *p = (Prim){ .v = { tri[k][0], tri[k][1], tri[k][2] }, .provoking = tri[k][0], .draw = i };
    }
    return &ds->pix;
}

static void in_iterate(PixelProgram *p, uint32_t set, uint32_t comps, uint32_t fmt)
{
    p->ent[p->nent++] = (TspEntry){ .src = set, .comps = comps, .fmt = fmt };
}

static void in_sample(Inputs *in, PixelProgram *p, const uint32_t words[4], uint32_t format)
{
    TspEntry *e = &p->ent[p->nent++];
    char err[96] = "";

    *e = (TspEntry){ .sample = true, .sample_format = format };
    memcpy(e->tex_words, words, sizeof(e->tex_words));
    e->tex = sgx_tex_get(&in->r.tex, words, err, sizeof(err));
    g_assert_nonnull(e->tex);
}

static void in_reset(Inputs *in)
{
    memset(&in->stats, 0, sizeof(in->stats));
    for (uint32_t i = 0; i < IN_W * IN_H; i++) {
        in->fb.pixels[i] = SYN_CLEAR;
        in->r.mask[i] = 1;
        in->r.depth[i] = 1.0f;
        in->r.stencil[i] = 0;
    }
    for (uint32_t i = 0; i < in->r.ndraws; i++) {
        in->draws[i].pix.failed = false;
    }
}

/* draws on the cpu, then on the gpu, whose frame must be the same. fails is how many draws end in an error */
static void in_run(Inputs *in, uint32_t fails)
{
    in_reset(in);
    render_cpu_setups(&in->r, NULL, 0, 0, IN_H);
    if (in->stats.skipped_draws != fails) {
        g_test_message("render error: %s", in->stats.last_error);
    }
    g_assert_cmpuint(in->stats.skipped_draws, ==, fails);
    in->cpu = g_memdup2(in->fb.pixels, IN_W * IN_H * 4);
#ifdef SGX_TEST_GPU
    if (gpu) {
        in_reset(in);
        in->job.gpu = gpu;
        sgx_vk_stage_run(&in->r, 0, IN_H);
        g_assert_cmpuint(in->stats.skipped_draws, ==, fails);
        if (!fails) {
            g_assert_cmpuint(in->stats.gpu_draws, ==, in->r.ndraws);
            g_assert_cmpuint(in->stats.gpu_reruns, ==, 0);
            assert_same("frame", in->cpu, in->fb.pixels, IN_W * IN_H * 4);
        }
    }
#endif
}

/* the register column col shows where the inputs are constant */
static uint32_t in_at(const Inputs *in, uint32_t col)
{
    return in->cpu[(IN_FLAT / 2) * IN_W + col * IN_COL + IN_COL / 2];
}

/* iterated colours keep x in the low channel, whatever their component count */
static void test_543_iterated_c10(void)
{
    /* alpha is 191, whose two low bits end the first register */
    static const struct { uint32_t comps, reg, want; } cases[] = {
        { 1, 0, 64 }, { 2, 0, 64 | 128 << 10 }, { 3, 0, 64 | 128 << 10 | 255 << 20 },
        { 4, 0, 64 | 128 << 10 | 255 << 20 | 3u << 30 }, { 4, 1, 191 >> 2 },
    };
    Inputs *in = in_new();

    for (size_t i = 0; i < ARRAY_SIZE(cases); i++) {
        in_iterate(in_draw(in, NULL, 0, cases[i].reg), 1, cases[i].comps, ITER_C10);
    }
    in_run(in, 0);
    for (size_t i = 0; i < ARRAY_SIZE(cases); i++) {
        g_assert_cmphex(in_at(in, i), ==, cases[i].want);
    }
    in_free(in);
}

/* the sgx543 keeps its colour write mask in ispb b12-15, with the sgx535's order of bits to bytes */
static void test_543_colour_mask(void)
{
    static const struct { uint32_t mask, want; } cases[] = {
        { 0xf, 0x0ff20040 }, { 0xe, 0xfff20040 }, { 0x2, 0xff202040 }, { 0x1, 0x0f202020 },
    };
    Inputs *in = in_new();

    for (size_t i = 0; i < ARRAY_SIZE(cases); i++) {
        in_iterate(in_draw(in, NULL, 0, 0), 1, 3, ITER_C10);
        in->draws[i].isp[0][1] = in->draws[i].isp[1][1] = cases[i].mask << 12;
    }
    in_run(in, 0);
    for (size_t i = 0; i < ARRAY_SIZE(cases); i++) {
        g_assert_cmphex(in_at(in, i), ==, cases[i].want);
    }
    in_free(in);
}

/* the sgx543's depth bias: units in ispb b16-20 and the slope factor after them. each column draws a slanted
 * plane, then the same plane again with depth less and the bias, which shows when it was pulled nearer */
static void test_543_depth_bias(void)
{
    static const struct { uint32_t field; bool pulled; } cases[] = {
        { 0x10u << 16, true }, { 0x0fu << 16, false }, { 0x1fu << 21, true }, { 0x01u << 21, false },
    };
    Inputs *in = in_new();

    for (uint32_t i = 0; i < 8; i++) {
        in->verts[i].z = in->verts[i].x / IN_W * 0.5f + 0.25f;
    }
    for (size_t i = 0; i < ARRAY_SIZE(cases); i++) {
        DrawState *first = &in->draws[2 * i], *second = first + 1;

        in_iterate(in_draw(in, NULL, 0, 0), 1, 1, ITER_C10);
        in_iterate(in_draw(in, NULL, 0, 0), 1, 2, ITER_C10);
        memcpy(second->clip, first->clip, sizeof(second->clip));
        first->isp[0][1] = first->isp[1][1] = 0xf000;
        second->isp[0][0] = second->isp[1][0] = Z_LESS << 22;
        second->isp[0][1] = second->isp[1][1] = 0xf000 | cases[i].field;
    }
    in_run(in, 0);
    for (size_t i = 0; i < ARRAY_SIZE(cases); i++) {
        g_assert_cmphex(in_at(in, 2 * i), ==, cases[i].pulled ? (64 | 128 << 10) : 64);
    }
    in_free(in);
}

/* two 8888 texels, and two of half floats, both filtered; sampled in the middle they give the mean */
static const uint32_t in_bytes[2] = { 0xff000000, 0xff66cc00 };
static const uint16_t in_halves[2][4] = { { 0x3c00, 0x3800, 0x0000, 0x3c00 }, { 0x4000, 0x3800, 0x3c00, 0x0000 } };
static const uint32_t in_tex_bytes[4] = { 1u << 12, 0x0cu << 24 | 3u << 29 | 1u << 12, IN_TEX, 1u << 31 };
static const uint32_t in_tex_halves[4] = { 1u << 12, 0x1bu << 24 | 1u << 16, IN_TEX + 0x100, 1u << 31 };

static void in_textures(Inputs *in)
{
    memcpy(in->mem + IN_TEX, in_bytes, sizeof(in_bytes));
    memcpy(in->mem + IN_TEX + 0x100, in_halves, sizeof(in_halves));
}

/* each format a sample can arrive in, followed by another input to show how many registers it took */
static void test_543_sample_formats(void)
{
    static const struct { const uint32_t *tex; uint32_t format, reg, want; } cases[2][IN_COLS] = {
        {
            { in_tex_bytes, PDS_SAMPLE_NATIVE, 0, 0xff336600 }, { in_tex_bytes, PDS_SAMPLE_NATIVE, 1, 0x3e800000 },
            { in_tex_bytes, PDS_SAMPLE_F16, 0, 0x36660000 }, { in_tex_bytes, PDS_SAMPLE_F16, 1, 0x3c003266 },
            { in_tex_bytes, PDS_SAMPLE_F16, 2, 0x3e800000 }, { in_tex_bytes, PDS_SAMPLE_F32, 1, 0x3ecccccd },
            { in_tex_bytes, PDS_SAMPLE_F32, 3, 0x3f800000 }, { in_tex_bytes, PDS_SAMPLE_F32, 4, 0x3e800000 },
        }, {
            { in_tex_halves, PDS_SAMPLE_F16, 0, 0x38003e00 }, { in_tex_halves, PDS_SAMPLE_F16, 1, 0x38003800 },
            { in_tex_halves, PDS_SAMPLE_F16, 2, 0x3e800000 }, { in_tex_halves, PDS_SAMPLE_F32, 0, 0x3fc00000 },
            { in_tex_halves, PDS_SAMPLE_F32, 1, 0x3f000000 }, { in_tex_halves, PDS_SAMPLE_F32, 2, 0x3f000000 },
            { in_tex_halves, PDS_SAMPLE_F32, 3, 0x3f000000 }, { in_tex_halves, PDS_SAMPLE_F32, 4, 0x3e800000 },
        },
    };

    for (size_t s = 0; s < ARRAY_SIZE(cases); s++) {
        Inputs *in = in_new();

        in_textures(in);
        for (uint32_t i = 0; i < IN_COLS; i++) {
            PixelProgram *p = in_draw(in, NULL, 0, cases[s][i].reg);

            in_sample(in, p, cases[s][i].tex, cases[s][i].format);
            in_iterate(p, 1, 1, ITER_F32);
        }
        in_run(in, 0);
        for (uint32_t i = 0; i < IN_COLS; i++) {
            g_test_message("set %zu column %u", s, i);
            g_assert_cmphex(in_at(in, i), ==, cases[s][i].want);
        }
        in_free(in);
    }
}

/* float textures of one and two channels, and an rgb one without its alpha, each followed by another input */
static void test_543_float_samples(void)
{
    static const uint32_t f32[4] = { 1u << 12, 0x12u << 24, IN_TEX + 0x200, 0 };
    static const uint32_t f32x2[4] = { 1u << 12, 0x1eu << 24, IN_TEX + 0x200, 0 };
    static const uint32_t f16[4] = { 1u << 12, 0x0bu << 24, IN_TEX + 0x210, 0 };
    static const uint32_t f16x2[4] = { 1u << 12, 0x11u << 24, IN_TEX + 0x210, 0 };
    static const uint32_t rgb[4] = { 1u << 12, 0x1bu << 24, IN_TEX + 0x210, 4u << 28 | 1u << 31 };
    static const uint32_t stored[6] = { 0x3fc00000, 0x40200000, 0, 0, 0x41003e00, 0x00004200 };
    static const struct { const uint32_t *tex; uint32_t format, regs, reg, want; } cases[2][IN_COLS] = {
        {
            { f32, PDS_SAMPLE_F32, 1, 0, 0x3fc00000 }, { f32, PDS_SAMPLE_F32, 1, 1, 0x3e800000 },
            { f32, PDS_SAMPLE_F32, 2, 1, 0 }, { f32, PDS_SAMPLE_NATIVE, 2, 2, 0x3e800000 },
            { f32x2, PDS_SAMPLE_F32, 2, 1, 0x40200000 }, { f32x2, PDS_SAMPLE_F32, 0, 2, 0x3e800000 },
            { f32x2, PDS_SAMPLE_NATIVE, 2, 1, 0x40200000 }, { f32, PDS_SAMPLE_NATIVE, 1, 0, 0x3fc00000 },
        }, {
            { f16, PDS_SAMPLE_F16, 1, 0, 0x00003e00 }, { f16, PDS_SAMPLE_F32, 1, 1, 0x3e800000 },
            { f16x2, PDS_SAMPLE_F16, 1, 0, 0x41003e00 }, { f16x2, PDS_SAMPLE_F16, 1, 1, 0x3e800000 },
            { f16x2, PDS_SAMPLE_F32, 2, 1, 0x40200000 }, { f16x2, PDS_SAMPLE_F32, 2, 2, 0x3e800000 },
            { rgb, PDS_SAMPLE_F32, 3, 2, 0x40400000 }, { rgb, PDS_SAMPLE_F32, 3, 3, 0x3e800000 },
        },
    };

    for (size_t s = 0; s < ARRAY_SIZE(cases); s++) {
        Inputs *in = in_new();

        memcpy(in->mem + IN_TEX + 0x200, stored, sizeof(stored));
        for (uint32_t i = 0; i < IN_COLS; i++) {
            PixelProgram *p = in_draw(in, NULL, 0, cases[s][i].reg);

            in_sample(in, p, cases[s][i].tex, cases[s][i].format);
            p->ent[p->nent - 1].regs = cases[s][i].regs;
            in_iterate(p, 1, 1, ITER_F32);
        }
        in_run(in, 0);
        for (uint32_t i = 0; i < IN_COLS; i++) {
            g_test_message("set %zu column %u", s, i);
            g_assert_cmphex(in_at(in, i), ==, cases[s][i].want);
        }
        in_free(in);
    }
}

/* a 64 x 64 8888 texture with all seven levels: level 0 is noise, level n is n * 32 + 16 to + 23 in every byte */
#define IN_MIPS 0x9000u
#define IN_MIP_LEVELS 7u

static void in_mip_texture(Inputs *in)
{
    uint8_t *p = in->mem + IN_MIPS;
    uint32_t seed = 1;

    for (uint32_t l = 0; l < IN_MIP_LEVELS; l++) {
        uint32_t side = 64u >> l;

        for (uint32_t i = 0; i < side * side * 4; i++) {
            seed = seed * 1103515245u + 12345u;
            *p++ = l ? (uint8_t)(l * 32 + 16 + (seed >> 16 & 7)) : (uint8_t)(seed >> 16);
        }
    }
    g_assert_cmpuint(p - in->mem, <=, IN_BYTES);
}

/* every byte of the pixel comes from level l alone */
static bool in_from_level(uint32_t pixel, uint32_t l)
{
    for (int c = 0; c < 4; c++) {
        uint32_t b = pixel >> (8 * c) & 0xff;

        if (b < l * 32 + 16 || b > l * 32 + 23) {
            return false;
        }
    }
    return true;
}

/*
 * mipmapped sampling with the nearest level and between two, at lod biases that reach different levels of the
 * chain (the field is 31 plus eight times the bias)
 */
static void test_543_mipmaps(void)
{
    static const uint32_t bias[4] = { 15, 31, 39, 55 };
    uint32_t words[IN_COLS][4];
    Inputs *in = in_new();
    uint32_t nearest_level[IN_MIP_LEVELS] = { 0 };

    in_mip_texture(in);
    for (uint32_t i = 0; i < IN_COLS; i++) {
        words[i][0] = bias[i / 2] << 21 | (IN_MIP_LEVELS - 1) << 17 | 1u << 12 | 1u << 10 | (i & 1) << 9;
        words[i][1] = 0x0cu << 24 | 6u << 16 | 6u;
        words[i][2] = IN_MIPS;
        words[i][3] = 1u << 31;
        in_sample(in, in_draw(in, NULL, 0, 0), words[i], PDS_SAMPLE_NATIVE);
    }
    in_run(in, 0);
    for (uint32_t i = 0; i < IN_W * IN_H; i++) {
        for (uint32_t l = 1; !(i % IN_W / IN_COL & 1) && l < IN_MIP_LEVELS; l++) {
            nearest_level[l] += in_from_level(in->cpu[i], l);
        }
    }
    /* the nearest level columns reach the levels the gradients and biases name */
    g_assert_cmpuint(nearest_level[1], >, 0);
    g_assert_cmpuint(nearest_level[2], >, 0);
    g_assert_cmpuint(nearest_level[3], >, 0);
    in_free(in);
}

/* the gpu is sent only as much of each vertex as the render's draws read */
static void test_543_short_vertices(void)
{
    static const struct { OutputLayout layout; uint32_t src, want; } cases[] = {
        { { .count = 6, .colour0 = -1, .psize = -1, .set_off = { 4 }, .set_size = { 2 }, .nsets = 1 }, 0, 0x3f000000 },
        { { .count = 4, .colour0 = 4, .psize = -1 }, 0xa, 0x3f000000 },
    };

    for (size_t c = 0; c < ARRAY_SIZE(cases); c++) {
        Inputs *in = in_new();

        for (uint32_t i = 0; i < IN_COLS; i++) {
            PixelProgram *p = in_draw(in, NULL, 0, i & 1);

            in->draws[i].layout = cases[c].layout;
            in_iterate(p, cases[c].src, 2, ITER_F32);
        }
        in_run(in, 0);
        for (uint32_t i = 0; i < IN_COLS; i++) {
            g_test_message("case %zu column %u", c, i);
            g_assert_cmphex(in_at(in, i), ==, cases[c].want);
        }
        in_free(in);
    }
}

/* a frame of half floats has two words a pixel, and a mask covers half a word a channel */
static void test_543_half_float_frame(void)
{
    static const struct { uint32_t mask, want[2]; } cases[] = {
        { 0xf, { 0x3e800000, 0x3f000000 } }, { 0x2, { 0x20200000, 0x40404040 } },
        { 0xc, { 0x3e802020, 0x40400000 } }, { 0x1, { 0x20202020, 0x3f004040 } },
    };
    const uint64_t second = 0x50810009a0200080ull;  /* mov o1, pa1 */
    Inputs *in = in_new();
    const uint32_t pixels = IN_W * IN_H;

    for (size_t i = 0; i < ARRAY_SIZE(cases); i++) {
        in_iterate(in_draw(in, &second, 1, 0), 1, 2, ITER_F32);
        in->draws[i].isp[0][1] = in->draws[i].isp[1][1] = cases[i].mask << 12;
    }
    in_reset(in);
    g_free(in->fb.pixels);
    in->fb.pixels = g_new(uint32_t, pixels * 2);
    in->fb.words = 2;
    for (uint32_t i = 0; i < pixels; i++) {
        in->fb.pixels[2 * i] = 0x20202020;
        in->fb.pixels[2 * i + 1] = 0x40404040;
    }
    render_cpu_setups(&in->r, NULL, 0, 0, IN_H);
    g_assert_cmpuint(in->stats.skipped_draws, ==, 0);
    for (size_t i = 0; i < ARRAY_SIZE(cases); i++) {
        const uint32_t *px = &in->fb.pixels[2 * (IN_W + i * IN_COL + 1)];

        g_test_message("mask %#x", cases[i].mask);
        g_assert_cmphex(px[0], ==, cases[i].want[0]);
        g_assert_cmphex(px[1], ==, cases[i].want[1]);
    }
    /* past the last draw nothing changed */
    g_assert_cmphex(in->fb.pixels[2 * (IN_W + ARRAY_SIZE(cases) * IN_COL + 1)], ==, 0x20202020);
    in_free(in);
}

/* smp pa[dst], coordinate pa0 and pa1, texture words sa[sa]; conv 0 the texel's format, 2 half floats, 3 floats */
static uint64_t in_smp(uint32_t dst, uint32_t sa, uint32_t conv)
{
    return (uint64_t)(0xe0000484u | conv << 14) << 32 | 0xc0000000u | dst << 21 | (sa / 2) << 7;
}

/* dependent samples: the fourth texture word orders the channels, so words that differ only there are two textures */
static void test_543_dependent_samples(void)
{
    static const uint32_t swapped = 1u << 28 | 1u << 31;
    const struct { uint64_t smp; uint32_t reg, want; } cases[] = {
        { in_smp(4, 0, 0), 4, 0xff336600 }, { in_smp(4, 4, 0), 4, 0xff006633 },
        { in_smp(4, 0, 3), 6, 0x3e4ccccd }, { in_smp(4, 4, 3), 4, 0x3e4ccccd },
        { in_smp(4, 8, 3), 4, 0x3fc00000 }, { in_smp(4, 8, 2), 5, 0x38003800 },
    };
    Inputs *in = in_new();

    in_textures(in);
    for (size_t i = 0; i < ARRAY_SIZE(cases); i++) {
        /* both orders are sampled, so the draw's table holds words that only the fourth tells apart */
        const uint64_t words[3] = { in_smp(12, 0, 0), in_smp(16, 4, 0), cases[i].smp };
        PixelProgram *p = in_draw(in, words, 3, cases[i].reg);

        in_iterate(p, 0, 2, ITER_F32);
        p->has_sa = true;
        memcpy(&p->sa[0], in_tex_bytes, 16);
        memcpy(&p->sa[4], in_tex_bytes, 16);
        p->sa[7] = swapped;
        memcpy(&p->sa[8], in_tex_halves, 16);
    }
    in_run(in, 0);
    for (size_t i = 0; i < ARRAY_SIZE(cases); i++) {
        g_test_message("column %zu", i);
        g_assert_cmphex(in_at(in, i), ==, cases[i].want);
    }
    in_free(in);
}

/* what the cpu refuses, the gpu must not draw: a half float texel in its own format, and converting integers */
static void test_543_refused_samples(void)
{
    for (int kind = 0; kind < 3; kind++) {
        const uint64_t smp = in_smp(4, 0, kind == 1 ? 0 : 3);
        Inputs *in = in_new();
        PixelProgram *p;

        in_textures(in);
        p = in_draw(in, &smp, kind ? 1 : 0, 0);
        if (kind == 0) {
            in_sample(in, p, in_tex_halves, PDS_SAMPLE_NATIVE);
        } else {
            in_iterate(p, 0, 2, ITER_F32);
            p->has_sa = true;
            memcpy(p->sa, kind == 1 ? in_tex_halves : in_tex_bytes, 16);
            p->sa[3] = kind == 1 ? p->sa[3] : 0;
        }
        in_run(in, 1);
        in_free(in);
    }
}

/*
 * two renders of one target the way the sgx543 overlaps them: the second one's front runs before the first is finished.
 * here the first is finished as late as it can be, when the second reaches for something the first has yet to store, or
 * else after the second's front
 */
typedef struct Pair {
    Synth *syn[2];
    SGXRenderJob job[2];
    SGXRenderTask *first;
    pthread_mutex_t lock;
    SGXRenderStats stats[2];
    bool stored[2], hit;
    bool unknown;            /* the first's outputs could not be told */
} Pair;

static bool pair_page(void *opaque, uint32_t dva, uint32_t *page)
{
    *page = (dva >= SYN_ALIAS && dva < TARGET ? dva + (TARGET - SYN_ALIAS) : dva) >> SGX_OVERLAP_PAGE_BITS;
    return true;
}

static void pair_finish_first(void *opaque)
{
    Pair *p = opaque;
    bool ended;

    pthread_mutex_lock(&p->lock);
    if (p->first) {
        p->stored[0] = sgx_job_finish(p->first, &p->stats[0], &ended, NULL);
        p->first = NULL;
    }
    pthread_mutex_unlock(&p->lock);
}

static void *pair_finish_thread(void *opaque)
{
    pair_finish_first(opaque);
    return NULL;
}

static void pair_overlapped(Pair *p, bool threaded)
{
    g_autofree SGXPageSet *set = g_new(SGXPageSet, 1);
    SGXMem mem[2];
    SGXRenderTask *second;
    SGXGuardMem guard;
    GThread *t = NULL;
    bool ended;

    for (int i = 0; i < 2; i++) {
        mem[i] = (SGXMem){ .opaque = p->syn[i], .read = syn_read, .write = syn_write };
    }
    p->first = sgx_job_begin(&p->job[0], &mem[0]);
    g_assert_nonnull(p->first);
    p->unknown = !sgx_overlap_outputs(p->first, pair_page, NULL, set);
    if (p->unknown) {
        pair_finish_first(p);
    } else if (threaded) {
        t = g_thread_new("finish", pair_finish_thread, p);
    }
    p->job[1].beside = true;
    second = sgx_job_begin(&p->job[1], sgx_guard_mem_init(&guard, &mem[1], pair_page, NULL, set, pair_finish_first, p));
    g_assert_nonnull(second);
    if (t) {
        g_thread_join(t);
    }
    pair_finish_first(p);
    sgx_guard_mem_open(&guard);
    p->hit = guard.hits;
    p->stored[1] = sgx_job_finish(second, &p->stats[1], &ended, NULL);
    p->job[1].beside = false;
}

/* renders the pair one after the other and overlapped, on each back end, and expects the same memory every time. the
 * scenes share the first one's surface and depth */
static void pair_run(Pair *p, bool threaded)
{
    Synth *a = p->syn[0], *b = p->syn[1];
    uint8_t *start, *start_zls = NULL, *want, *want_zls = NULL;

    pthread_mutex_init(&p->lock, NULL);
    g_free(b->surface);
    b->surface = a->surface;
    b->zls = a->zls;
    for (int i = 0; i < 2; i++) {
        syn_vdm(p->syn[i], 0xc0000000u);
        p->job[i] = (SGXRenderJob){ .vdm_start = SYN_VDM, .pbe = { 0, 0x003bf27f, 0x01ff8000, TARGET }, .threads = 2,
                                    .scale = 1, .zls = p->syn[i]->job_zls };
        p->job[i].code_base[2] = 0x94000000;
    }
    memset(a->surface, 0, TARGET_BYTES);
    start = g_memdup2(a->surface, TARGET_BYTES);
    start_zls = a->zls ? g_memdup2(a->zls, SYN_ZLS_BYTES) : NULL;
    for (int i = 0; i < 2; i++) {
        SGXMem mem = { .opaque = p->syn[i], .read = syn_read, .write = syn_write };
        SGXRenderStats stats;
        bool ended;

        g_assert_true(sgx_job_execute(&p->job[i], &mem, &stats, &ended, NULL));
        g_assert_cmpuint(stats.errors, ==, 0);
    }
    want = g_memdup2(a->surface, TARGET_BYTES);
    want_zls = a->zls ? g_memdup2(a->zls, SYN_ZLS_BYTES) : NULL;
    for (int back = 0; back < 2; back++) {
#ifdef SGX_TEST_GPU
        p->job[0].gpu = p->job[1].gpu = back ? gpu : NULL;
        if (back && !gpu) {
            break;
        }
#else
        if (back) {
            break;
        }
#endif
        memcpy(a->surface, start, TARGET_BYTES);
        if (a->zls) {
            memcpy(a->zls, start_zls, SYN_ZLS_BYTES);
        }
        pair_overlapped(p, threaded);
        g_assert_true(p->stored[0] && p->stored[1]);
        g_assert_cmpuint(p->stats[0].errors, ==, 0);
        g_assert_cmpuint(p->stats[1].errors, ==, 0);
        g_assert_cmpint(memcmp(want, a->surface, TARGET_BYTES), ==, 0);
        if (a->zls) {
            g_assert_cmpint(memcmp(want_zls, a->zls, SYN_ZLS_BYTES), ==, 0);
        }
    }
    g_free(start);
    g_free(start_zls);
    g_free(want);
    g_free(want_zls);
    pthread_mutex_destroy(&p->lock);
    b->surface = NULL;
}

static uint32_t pair_at(const Pair *p, uint32_t x, uint32_t y)
{
    return ((const uint32_t *)p->syn[0]->surface)[y * 1024 + x];
}

static void pair_free(Pair *p)
{
    syn_free(p->syn[1]);
    syn_free(p->syn[0]);
}

/* the first render draws pixels that are the float 1, and the second takes its vertex colours from them */
#define ONE 0x3f800000u

static void pair_dependent(Pair *p, uint32_t colours)
{
    *p = (Pair){ .syn = { syn_new(), syn_new() } };
    syn_state(p->syn[0], Z_ALWAYS << 22, 0xf0, 0, 0);
    syn_rect(p->syn[0], 0, 0, 128, 32, 0.5f, ONE);
    p->syn[1]->colours = colours;
    syn_state(p->syn[1], Z_ALWAYS << 22, 0xf0, 0, 0);
    syn_rect(p->syn[1], 300, 300, 400, 400, 0.5f, 0);
}

static void test_overlap_reads_target(void)
{
    static const uint32_t colours[] = { TARGET, SYN_ALIAS };

    for (int i = 0; i < 2; i++) {
        for (int threaded = 0; threaded < 2; threaded++) {
            Pair p;

            pair_dependent(&p, colours[i]);
            pair_run(&p, threaded);
            g_assert_false(p.unknown);
            g_assert_true(p.hit);
            g_assert_cmphex(pair_at(&p, 10, 10), ==, ONE);
            g_assert_cmphex(pair_at(&p, 350, 350), ==, 0xffffffffu);
            pair_free(&p);
        }
    }
}

/* nothing holds the second one's front back: its pixels cover the first one's, and its depth comes from it */
static void test_overlap_loads_depth(void)
{
    uint8_t *zls = g_malloc0(SYN_ZLS_BYTES);

    for (int threaded = 0; threaded < 2; threaded++) {
        Pair p = { .syn = { syn_new(), syn_new() } };
        SGXZls store = { .ctl = 0x3d9, .depth = SYN_ZLS_BASE + SYN_ZLS_DEPTH, .stencil = SYN_ZLS_BASE + SYN_ZLS_STENCIL,
                         .bg_depth = 1.0f };

        p.syn[0]->zls = zls;
        p.syn[0]->job_zls = store;
        syn_state(p.syn[0], Z_LESS << 22, 0xf0, 0, 0);
        syn_rect(p.syn[0], 100, 100, 300, 300, 0.25f, RED);
        store.ctl = 0x3ff;
        p.syn[1]->job_zls = store;
        syn_state(p.syn[1], Z_LESS << 22, 0xf0, 0, 0);
        syn_rect(p.syn[1], 0, 0, 640, 480, 0.5f, GREEN);
        pair_run(&p, threaded);
        g_assert_false(p.unknown);
        g_assert_false(p.hit);
        g_assert_cmphex(pair_at(&p, 200, 200), ==, RED);
        g_assert_cmphex(pair_at(&p, 400, 400), ==, GREEN);
        pair_free(&p);
    }
    g_free(zls);
}

/* the second one's vertex program stores to a pixel the first one draws, and its value has to stay */
static void test_overlap_vertex_stores(void)
{
    const uint32_t value = 0x12345678, x = 20, y = 10;

    for (int threaded = 0; threaded < 2; threaded++) {
        Pair p;
        uint32_t data[6][8] = { { 0 } };

        for (int i = 0; i < 6; i++) {
            data[i][2] = value;
            data[i][3] = TARGET + (y * 1024 + x) * 4 - 4;
        }
        pair_dependent(&p, 0);
        p.syn[1]->colours = syn_alloc(p.syn[1], data, sizeof(data));
        p.syn[1]->vertex_stores = true;
        syn_rect(p.syn[1], 300, 500, 400, 600, 0.5f, 0);
        pair_run(&p, threaded);
        g_assert_true(p.hit);
        g_assert_cmphex(pair_at(&p, x, y), ==, value);
        g_assert_cmphex(pair_at(&p, x + 1, y), ==, ONE);
        pair_free(&p);
    }
}

/* a pixel program that stores could write anywhere, so nothing may run beside it */
static void test_overlap_pixel_stores(void)
{
    g_autofree SGXPageSet *set = g_new(SGXPageSet, 1);

    for (int stores = 0; stores < 2; stores++) {
        Synth *s = syn_new();
        SGXMem mem = { .opaque = s, .read = syn_read, .write = syn_write };
        SGXRenderJob job = { .vdm_start = SYN_VDM, .pbe = { 0, 0x003bf27f, 0x01ff8000, TARGET }, .threads = 1,
                             .scale = 1 };
        SGXRenderStats stats;
        SGXRenderTask *t;
        bool ended;

        s->pixel_stores = stores;
        job.code_base[2] = 0x94000000;
        syn_state(s, Z_ALWAYS << 22, 0xf0, 0, 0);
        syn_rect(s, 0, 0, 32, 32, 0.5f, RED);
        syn_vdm(s, 0xc0000000u);
        t = sgx_job_begin(&job, &mem);
        g_assert_nonnull(t);
        g_assert_cmpint(sgx_overlap_outputs(t, pair_page, NULL, set), ==, !stores);
        sgx_job_finish(t, &stats, &ended, NULL);
        syn_free(s);
    }
}

#ifdef SGX_TEST_GPU
/* five draws that hand depth, stencil and colour on to each other: a stencil mask, depth tests both ways */
static uint32_t *syn_layered(uint32_t flags, SGXRenderStats *stats)
{
    Synth *s = syn_new();
    uint32_t *f;

    syn_state(s, Z_LESS << 22, 0xf0, 0, 0);
    syn_rect(s, 0, 0, 640, 480, 0.5f, GREEN);
    syn_state(s, Z_ALWAYS << 22 | ISPA_STENCIL | ISPA_NO_DEPTH_WRITE | 7, 0xf0, 7u << 25 | 2u << 16 | 0xff00 | 0xff, 0);
    syn_rect(s, 100, 100, 300, 300, 0.25f, RED);
    syn_state(s, Z_LESS << 22 | ISPA_STENCIL | 7, 0xf0, 2u << 25 | 0xff00, 0);
    syn_rect(s, 0, 0, 640, 960, 0.4f, BLUE);
    syn_state(s, Z_GREATER << 22, 0xf0, 0, 0);
    syn_rect(s, 50, 50, 600, 900, 0.45f, RED);
    syn_state(s, Z_LEQUAL << 22, 0x80, 0, 0);
    syn_rect(s, 200, 0, 400, 960, 0.5f, 0xff123456u);
    gpu->test_flags = flags;
    f = syn_run(s, stats);
    gpu->test_flags = 0;
    syn_free(s);
    return f;
}

/* the stage drawn again on the cpu after a gpu failure starts from the frame state the render began with */
static void test_gpu_rerun(void)
{
    SGXRenderStats stats;
    uint32_t *f;

    if (!gpu) {
        g_test_skip("no software vulkan device");
        return;
    }
    f = syn_layered(SGX_VK_TEST_RERUN, &stats);
    g_assert_cmpuint(stats.gpu_reruns, ==, 1);
    /* the blue draw passed the stencil there, and the red one's greater test beat its depth */
    g_assert_cmphex(AT(f, 200, 200), ==, RED);
    g_free(f);
}

/* draws alternating between the gpu and the cpu move the frame, depth, stencil and visible bits each time */
static void test_gpu_mixed(void)
{
    SGXRenderStats stats;
    uint32_t *f;

    if (!gpu) {
        g_test_skip("no software vulkan device");
        return;
    }
    f = syn_layered(SGX_VK_TEST_ODD_DRAWS_CPU, &stats);
    g_assert_cmpuint(stats.gpu_draws, >, 0);
    g_assert_cmpuint(stats.cpu_fallback_draws, >, 0);
    /* the odd draws were sent to the cpu by the test, not because the gpu path refused them */
    g_assert_cmpuint(stats.cpu_unsupported_draws, ==, 0);
    g_assert_cmpuint(stats.gpu_reruns, ==, 0);
    g_free(f);
}

/* a rerun after cpu segments already changed the state restores what the stage started with, since only a pure gpu
 * stage keeps its result out of the renderer until the check */
static void test_gpu_mixed_rerun(void)
{
    SGXRenderStats stats;
    uint32_t *f;

    if (!gpu) {
        g_test_skip("no software vulkan device");
        return;
    }
    f = syn_layered(SGX_VK_TEST_RERUN | SGX_VK_TEST_ODD_DRAWS_CPU, &stats);
    g_assert_cmpuint(stats.gpu_reruns, ==, 1);
    g_assert_cmphex(AT(f, 200, 200), ==, RED);
    g_free(f);
}

/* every draw of the scene on the gpu, which must agree with the cpu */
static void test_gpu_layered(void)
{
    SGXRenderStats stats;
    uint32_t *f;

    if (!gpu) {
        g_test_skip("no software vulkan device");
        return;
    }
    f = syn_layered(0, &stats);
    g_assert_cmpuint(stats.gpu_draws, ==, stats.draws);
    g_free(f);
}

/*
 * the vertex programs of the layered scene (five draws of six vertices) and of a scene with clipped triangles run
 * on the gpu, and render_both holds the pictures to the cpu's
 */
static void test_gpu_vertices(void)
{
    SGXRenderStats stats;
    uint32_t *f;
    Synth *s;

    if (!gpu) {
        g_test_skip("no software vulkan device");
        return;
    }
    f = syn_layered(0, &stats);
    g_assert_cmpuint(stats.gpu_vertices, ==, 30);
    g_free(f);

    s = syn_new();
    syn_state(s, Z_ALWAYS << 22, 0xf0, 0, 0);
    /* cut by the near plane, and with a vertex behind the eye */
    syn_draw(s, 0, false, (const SynVertex[3]){ { -1.0f, -0.6f, -0.5f, 1.0f, RED }, { 1.0f, -0.6f, -1.5f, 1.0f, RED },
                                                { 1.0f, -0.4f, -1.5f, 1.0f, RED } }, 3);
    syn_draw(s, 0, false, (const SynVertex[3]){ { -0.5f, 0.4f, 0.0f, 1.0f, GREEN }, { 0.5f, 0.4f, 0.0f, 1.0f, GREEN },
                                                { 0.0f, 0.6f, 0.0f, -1.0f, GREEN } }, 3);
    f = syn_run(s, &stats);
    g_assert_cmpuint(stats.gpu_vertices, ==, 6);
    g_assert_cmphex(AT(f, 310, 200), ==, RED);
    g_assert_cmphex(AT(f, 330, 200), ==, SYN_CLEAR);
    g_assert_cmphex(AT(f, 320, 680), ==, GREEN);
    g_free(f);
    syn_free(s);
}

/* draws the gpu could not shade are shaded again on the cpu */
static void test_gpu_vertex_rerun(void)
{
    SGXRenderStats stats;
    uint32_t *f;

    if (!gpu) {
        g_test_skip("no software vulkan device");
        return;
    }
    f = syn_layered(SGX_VK_TEST_VERTEX_RERUN, &stats);
    g_assert_cmpuint(stats.vertex_reruns, ==, stats.draws);
    g_assert_cmpuint(stats.gpu_vertices, ==, 0);
    g_assert_cmphex(AT(f, 200, 200), ==, RED);
    g_free(f);
}

/*
 * draws too small for the gpu are shaded on the cpu between ones that are not, and keep their place; the queue
 * also empties in the middle of the render
 */
static void test_gpu_vertex_mixed(void)
{
    static const uint32_t flags[] = { 0, SGX_VK_TEST_SMALL_QUEUE, SGX_VK_TEST_SMALL_QUEUE | SGX_VK_TEST_VERTEX_RERUN };

    if (!gpu) {
        g_test_skip("no software vulkan device");
        return;
    }
    for (int run = 0; run < (int)G_N_ELEMENTS(flags); run++) {
        SGXRenderStats stats;
        uint32_t *f;
        Synth *s = syn_new();

        /* later triangles and rectangles cover earlier ones, so a draw assembled out of turn shows */
        syn_state(s, Z_ALWAYS << 22, 0xf0, 0, 0);
        for (int i = 0; i < 12; i++) {
            float x = 20.0f + 40.0f * (float)i;
            uint32_t colour = i % 3 == 0 ? RED : (i % 3 == 1 ? GREEN : BLUE);

            if (i & 1) {
                syn_rect(s, x, 100, x + 120, 300, 0.5f, colour);
            } else {
                syn_draw(s, 0, false, (const SynVertex[3]){ syn_px(x, 100, 0.5f, colour),
                                                            syn_px(x + 120, 100, 0.5f, colour),
                                                            syn_px(x + 120, 300, 0.5f, colour) }, 3);
            }
        }
        gpu->vertex_min = 4;
        gpu->test_flags = flags[run];
        f = syn_run(s, &stats);
        gpu->test_flags = 0;
        gpu->vertex_min = 1;
        if (flags[run] & SGX_VK_TEST_VERTEX_RERUN) {
            g_assert_cmpuint(stats.vertex_reruns, ==, 6);
        } else {
            g_assert_cmpuint(stats.gpu_vertices, ==, 36);
        }
        g_assert_cmphex(AT(f, 470, 110), ==, BLUE);
        g_free(f);
        syn_free(s);
    }
}

/*
 * programs that could run for ever, or that the shader cannot run as the cpu does, never reach the gpu: a branch,
 * a second phase behind the first, a store, and a load from memory
 */
static void test_gpu_vertex_refused(void)
{
    static const struct {
        const char *what;
        uint64_t insn[2];
        bool stores, straight;
    } cases[] = {
        { "branch", { 0x1full << 59 | 1ull << 38, 0 }, false, false },
        { "phase behind", { 0x1full << 59 | 4ull << 52 | 2ull << 56 | 1ull << 50 | 1, 1ull << 50 }, false, false },
        { "store", { 0x1eull << 59 | 1ull << 50, 0 }, true, true },
        { "load", { 0x1dull << 59 | 1ull << 50, 0 }, false, true },
    };
    SGXVkVertexShape shape;

    if (!gpu) {
        g_test_skip("no software vulkan device");
        return;
    }
    for (size_t i = 0; i < G_N_ELEMENTS(cases); i++) {
        g_autofree USSEProgram *p = g_new0(USSEProgram, 1);

        p->count = 2;
        p->phase1 = UINT32_MAX;
        p->mem_stores = cases[i].stores;
        memcpy(p->insn, cases[i].insn, sizeof(cases[i].insn));
        g_test_message("%s", cases[i].what);
        g_assert_cmpint(sgx_usse_program_straight(p), ==, cases[i].straight);
        g_assert_null(sgx_vk_vertex_pipeline(gpu, p, 4, 4, &shape));
    }
}

/* the first render is drawn again on the cpu, or its vertices are, while the second one's front uses the other lane */
static void test_gpu_overlap_rerun(void)
{
    static const uint32_t flags[] = { SGX_VK_TEST_RERUN, SGX_VK_TEST_ODD_DRAWS_CPU, SGX_VK_TEST_VERTEX_RERUN };

    if (!gpu) {
        g_test_skip("no software vulkan device");
        return;
    }
    for (size_t i = 0; i < G_N_ELEMENTS(flags); i++) {
        Pair p;

        pair_dependent(&p, 0);
        syn_rect(p.syn[0], 200, 200, 500, 500, 0.5f, GREEN);
        syn_rect(p.syn[0], 210, 210, 450, 450, 0.5f, BLUE);
        gpu->test_flags = flags[i];
        pair_run(&p, true);
        gpu->test_flags = 0;
        g_assert_false(p.hit);
        if (flags[i] == SGX_VK_TEST_RERUN) {
            g_assert_cmpuint(p.stats[0].gpu_reruns, ==, 1);
        }
        pair_free(&p);
    }
}

/* removes a directory of plain files, the spir-v cache a test made */
static void remove_tree(const char *path)
{
    GDir *dir = g_dir_open(path, 0, NULL);
    const char *name;

    if (!dir) {
        return;
    }
    while ((name = g_dir_read_name(dir))) {
        g_autofree char *child = g_build_filename(path, name, NULL);

        if (g_file_test(child, G_FILE_TEST_IS_DIR)) {
            remove_tree(child);
        } else {
            g_unlink(child);
        }
    }
    g_dir_close(dir);
    g_rmdir(path);
}

/*
 * a run that does not wait never builds a pipeline the driver would have to compile on the render's thread:
 * with the modules on disk from an earlier run, each draw runs on the gpu or falls back to the cpu with the
 * same picture, and once the compiles are done every draw runs on the gpu
 */
static void test_gpu_cached_no_wait(void)
{
    g_autofree char *dir = g_dir_make_tmp("sgx-vk-XXXXXX", NULL);
    g_autofree char *cache = NULL;
    SGXVkPixel *keep = gpu;
    SGXRenderStats stats;
    char err[256];
    uint32_t *f;

    if (!gpu) {
        g_test_skip("no software vulkan device");
        return;
    }
    g_assert_nonnull(dir);
    cache = g_build_filename(dir, "cache", NULL);
    for (int run = 0; run < 2; run++) {
        gpu = sgx_vk_pixel_new("cpu", cache, err, sizeof(err));
        g_assert_nonnull(gpu);
        /* the first run waits so the modules reach the disk; the second starts with nothing in memory */
        sgx_vk_pixel_set_wait(gpu, run == 0);
        gpu->vertex_min = 1;
        f = syn_layered(0, &stats);
        g_assert_cmpuint(stats.gpu_draws + stats.cpu_fallback_draws, ==, stats.draws);
        if (run == 0) {
            g_assert_cmpuint(stats.cpu_fallback_draws, ==, 0);
        }
        g_free(f);
        if (run == 1) {
            /* the compile threads finish what the first render queued; waiting now only blocks on those */
            sgx_vk_pixel_set_wait(gpu, true);
            f = syn_layered(0, &stats);
            g_assert_cmpuint(stats.gpu_draws, ==, stats.draws);
            g_assert_cmpuint(stats.cpu_fallback_draws, ==, 0);
            g_assert_cmpuint(stats.cpu_vertex_draws, ==, 0);
            g_assert_cmpuint(stats.gpu_vertices, ==, 30);
            g_free(f);
        }
        sgx_vk_pixel_free(gpu);
    }
    gpu = keep;
    remove_tree(dir);
}
#endif

int main(int argc, char **argv)
{
    int status;

    g_test_init(&argc, &argv, NULL);
#ifdef SGX_TEST_GPU
    {
        char err[256];

        /* the software device: the results must not depend on a gpu being present */
        gpu = sgx_vk_pixel_new("cpu", NULL, err, sizeof(err));
        if (gpu) {
            sgx_vk_pixel_set_wait(gpu, true);
            /* draws this small would stay on the cpu, and every test should take the gpu's vertex path */
            gpu->vertex_min = 1;
        } else {
            g_printerr("# no gpu pixel stage, cpu only: %s\n", err);
        }
    }
    g_test_add_func("/sgx/render/gpu/layered", test_gpu_layered);
    g_test_add_func("/sgx/render/gpu/rerun", test_gpu_rerun);
    g_test_add_func("/sgx/render/gpu/mixed", test_gpu_mixed);
    g_test_add_func("/sgx/render/gpu/mixed-rerun", test_gpu_mixed_rerun);
    g_test_add_func("/sgx/render/gpu/cached-no-wait", test_gpu_cached_no_wait);
    g_test_add_func("/sgx/render/gpu/vertices", test_gpu_vertices);
    g_test_add_func("/sgx/render/gpu/vertex-rerun", test_gpu_vertex_rerun);
    g_test_add_func("/sgx/render/gpu/vertex-mixed", test_gpu_vertex_mixed);
    g_test_add_func("/sgx/render/gpu/vertex-refused", test_gpu_vertex_refused);
    g_test_add_func("/sgx/render/gpu/overlap-rerun", test_gpu_overlap_rerun);
#endif
    g_test_add_func("/sgx/render/black-quad-split-constants", test_black_quad_with_split_constants);
    g_test_add_func("/sgx/render/twiddle-index", test_twiddle_index);
    g_test_add_func("/sgx/render/synth/depth-compare", test_synth_depth_compare);
    g_test_add_func("/sgx/render/synth/depth-no-write", test_synth_depth_no_write);
    g_test_add_func("/sgx/render/synth/depth-interpolated", test_synth_depth_interpolated);
    g_test_add_func("/sgx/render/synth/depth-only-inherits-program", test_synth_depth_only_inherits_program);
    g_test_add_func("/sgx/render/synth/stencil", test_synth_stencil);
    g_test_add_func("/sgx/render/synth/stencil-ops", test_synth_stencil_ops);
    g_test_add_func("/sgx/render/synth/stencil-two-sided", test_synth_stencil_two_sided);
    g_test_add_func("/sgx/render/synth/cull", test_synth_cull);
    g_test_add_func("/sgx/render/synth/colour-mask", test_synth_colour_mask);
    g_test_add_func("/sgx/render/synth/strip-fan", test_synth_strip_fan);
    g_test_add_func("/sgx/render/synth/index-start", test_synth_index_start);
    g_test_add_func("/sgx/render/synth/parallel-vertices", test_synth_parallel_vertices);
    g_test_add_func("/sgx/render/synth/parallel-setup", test_synth_parallel_setup);
    g_test_add_func("/sgx/render/synth/lines-points", test_synth_lines_points);
    g_test_add_func("/sgx/render/synth/clipping", test_synth_clipping);
    g_test_add_func("/sgx/render/synth/guard-band", test_synth_guard_band);
    g_test_add_func("/sgx/render/synth/depth-bias", test_synth_depth_bias);
    g_test_add_func("/sgx/render/zls-index", test_zls_index);
    g_test_add_func("/sgx/render/zls-tiling", test_zls_tiling);
    g_test_add_func("/sgx/render/synth/msaa-scale", test_synth_msaa_scale);
    g_test_add_func("/sgx/render/synth/execute-downscale", test_synth_execute_downscale);
    g_test_add_func("/sgx/render/synth/zls-reload", test_synth_zls_reload);
    g_test_add_func("/sgx/render/synth/execute-partial", test_synth_execute_partial);
    g_test_add_func("/sgx/render/synth/execute-empty", test_synth_execute_empty);
    g_test_add_func("/sgx/render/overlap/reads-target", test_overlap_reads_target);
    g_test_add_func("/sgx/render/overlap/loads-depth", test_overlap_loads_depth);
    g_test_add_func("/sgx/render/overlap/vertex-stores", test_overlap_vertex_stores);
    g_test_add_func("/sgx/render/overlap/pixel-stores", test_overlap_pixel_stores);
    g_test_add_func("/sgx/render/543/iterated-c10", test_543_iterated_c10);
    g_test_add_func("/sgx/render/543/sample-formats", test_543_sample_formats);
    g_test_add_func("/sgx/render/543/dependent-samples", test_543_dependent_samples);
    g_test_add_func("/sgx/render/543/float-samples", test_543_float_samples);
    g_test_add_func("/sgx/render/543/mipmaps", test_543_mipmaps);
    g_test_add_func("/sgx/render/543/short-vertices", test_543_short_vertices);
    g_test_add_func("/sgx/render/543/refused-samples", test_543_refused_samples);
    g_test_add_func("/sgx/render/543/colour-mask", test_543_colour_mask);
    g_test_add_func("/sgx/render/543/half-float-frame", test_543_half_float_frame);
    g_test_add_func("/sgx/render/543/depth-bias", test_543_depth_bias);
    status = g_test_run();
#ifdef SGX_TEST_GPU
    sgx_vk_pixel_free(gpu);
#endif
    return status;
}
