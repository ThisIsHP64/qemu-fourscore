/*
 * unit tests of the sgx535 tiled surface layout: 4 kb tiles of 16 rows by 256 bytes, tiles side by
 * side along a band, bands a power of two apart in the sgx address space
 */
#include "qemu/osdep.h"
#include "../../hw/arm/s5l8930/sgx/pbe.h"

#define BASE 0xe0000000u
#define W 130u   /* three tiles wide, the last one partial */
#define H 40u    /* three bands, the last one partial */
#define SIZE (3 * 0x10000u)

static bool mem_read(void *opaque, uint32_t dva, void *buf, size_t len)
{
    if (dva < BASE || dva - BASE + len > SIZE) {
        return false;
    }
    memcpy(buf, (uint8_t *)opaque + (dva - BASE), len);
    return true;
}

static bool mem_write(void *opaque, uint32_t dva, const void *buf, size_t len)
{
    if (dva < BASE || dva - BASE + len > SIZE) {
        return false;
    }
    memcpy((uint8_t *)opaque + (dva - BASE), buf, len);
    return true;
}

static void test_layout(void)
{
    uint8_t *surface = g_malloc0(SIZE);
    uint32_t *frame = g_new0(uint32_t, W * H);
    SGXMem mem = { .opaque = surface, .read = mem_read, .write = mem_write };

    for (uint32_t i = 0; i < W * H; i++) {
        frame[i] = 0xff000000 | i;
    }
    g_assert_true(sgx_pbe_store(&mem, BASE, W, H, 0, H, frame));
    /* pixel (x, y) lives at band y / 16, tile x / 64, row y % 16, column x % 64 */
    for (uint32_t y = 0; y < H; y += 7) {
        for (uint32_t x = 0; x < W; x += 5) {
            uint32_t off = y / 16 * sgx_pbe_band_stride(W) + x / 64 * SGX_TILE_BYTES +
                           y % 16 * SGX_TILE_ROW_BYTES + x % 64 * 4;
            uint32_t v;

            memcpy(&v, surface + off, 4);
            g_assert_cmphex(v, ==, frame[y * W + x]);
        }
    }
    g_assert_cmpuint(sgx_pbe_band_stride(640), ==, 0x10000);
    g_assert_cmpuint(sgx_pbe_band_bytes(640), ==, 40960);
    g_free(surface);
    g_free(frame);
}

static void test_roundtrip_rows(void)
{
    uint8_t *surface = g_malloc0(SIZE);
    uint32_t *frame = g_new0(uint32_t, W * H);
    uint32_t *back = g_new0(uint32_t, W * H);
    SGXMem mem = { .opaque = surface, .read = mem_read, .write = mem_write };

    for (uint32_t i = 0; i < W * H; i++) {
        frame[i] = i * 2654435761u;
    }
    g_assert_true(sgx_pbe_store(&mem, BASE, W, H, 16, 33, frame));
    g_assert_true(sgx_pbe_load(&mem, BASE, W, H, 16, 33, back));
    for (uint32_t y = 16; y < 33; y++) {
        g_assert_cmpint(memcmp(&back[y * W], &frame[y * W], W * 4), ==, 0);
    }
    g_assert_cmpuint(back[0], ==, 0);  /* rows outside the range are untouched */
    g_assert_false(sgx_pbe_load(&mem, BASE + SIZE, W, H, 0, H, back));
    g_free(surface);
    g_free(frame);
    g_free(back);
}

/* word 2 0x153f8000 names a linear surface of pitch 640 that holds rgba bytes (b28); the bytes behind it
 * must stay untouched */
static void test_linear_surface(void)
{
    const uint32_t word2 = 0x153f8000u, lw = 640, lh = 4;
    uint8_t *surface = g_malloc0(SIZE);
    uint32_t *frame = g_new0(uint32_t, lw * lh);
    uint32_t *back = g_new0(uint32_t, lw * lh);
    SGXMem mem = { .opaque = surface, .read = mem_read, .write = mem_write };

    g_assert_true(sgx_pbe_is_linear(word2));
    g_assert_false(sgx_pbe_is_linear(0x01ff8000u));
    g_assert_cmpuint(sgx_pbe_pitch(word2), ==, 640);
    g_assert_true(sgx_pbe_swaps_rb(word2));
    g_assert_false(sgx_pbe_swaps_rb(0x01ff8000u));
    for (uint32_t i = 0; i < lw * lh; i++) {
        frame[i] = 0x80000000 | i * 0x10307u;
    }
    g_assert_true(sgx_pbe_surface_store(&mem, word2, BASE, lw, lh, 0, lh, frame));
    for (uint32_t i = 0; i < lw * lh; i++) {
        uint32_t v = frame[i], rgba = (v & 0xff00ff00u) | (v >> 16 & 0xff) | (v & 0xff) << 16;

        g_assert_cmphex(((uint32_t *)surface)[i], ==, rgba);
    }
    g_assert_cmpuint(((uint32_t *)surface)[lw * lh], ==, 0);
    g_assert_true(sgx_pbe_surface_load(&mem, word2, BASE, lw, lh, 0, lh, back));
    g_assert_cmpint(memcmp(back, frame, lw * lh * 4), ==, 0);
    g_free(surface);
    g_free(frame);
    g_free(back);
}

int main(int argc, char **argv)
{
    g_test_init(&argc, &argv, NULL);
    g_test_add_func("/sgx/pbe/layout", test_layout);
    g_test_add_func("/sgx/pbe/roundtrip-rows", test_roundtrip_rows);
    g_test_add_func("/sgx/pbe/linear-surface", test_linear_surface);
    return g_test_run();
}
