/*
 * unit test of the sgx535 software renderer on a render captured from coreanimation (render 32 of an
 * activation screen boot): one draw of two triangles, a black full screen quad with a vertex colour. its
 * state entry loads the vertex constants with two dma blocks (sa0 to sa15 and sa16 to sa22), and the
 * second block holds the w row of the projection, so a renderer that drops the first block or reads a
 * control word's register field too wide ends with clip w 0 on every vertex.
 */
#include "qemu/osdep.h"
#include "../../hw/arm/s5l8930/sgx/pbe.h"
#include "../../hw/arm/s5l8930/sgx/render.h"
#include "../../hw/arm/s5l8930/sgx/tex.h"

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

static const uint32_t region1[] = {
    0x49808c1e,
};

static const uint32_t region2[] = {
    0x49808c1e,
};

static const uint32_t region3[] = {
    0x49808c2a,
};

static const uint32_t region4[] = {
    0x81c00006, 0x9809e000, 0xa0000000, 0x003fffff, 0x79808c2e, 0x05800703, 0x49808c14,
};

static const uint32_t region5[] = {
    0x49808c14,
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
    g_assert_true(sgx_render_run(&job, &mem, &fb, &stats));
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

/* twiddled textures: square tiles of min(w, h, 16), morton order with y in the lowest bit inside a tile */
static void test_twiddle_index(void)
{
    /* 64 x 64: the 16 x 16 tiles show up, x4 is bit 8 and y4 bit 10 */
    g_assert_cmpuint(sgx_twiddle_index(1, 0, 64, 64), ==, 2);
    g_assert_cmpuint(sgx_twiddle_index(0, 1, 64, 64), ==, 1);
    g_assert_cmpuint(sgx_twiddle_index(16, 0, 64, 64), ==, 256);
    g_assert_cmpuint(sgx_twiddle_index(0, 16, 64, 64), ==, 1024);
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

int main(int argc, char **argv)
{
    g_test_init(&argc, &argv, NULL);
    g_test_add_func("/sgx/render/black-quad-split-constants", test_black_quad_with_split_constants);
    g_test_add_func("/sgx/render/twiddle-index", test_twiddle_index);
    return g_test_run();
}
