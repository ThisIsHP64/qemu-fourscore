/*
 * unit tests of the sgx535 tiled surface layout: 4 kb tiles of 16 rows by 256 bytes, tiles side by
 * side along a band, bands pitch * bytes per pixel * 16 apart; the linear and twiddled layouts and the
 * pixel formats of word 2
 */
#include "qemu/osdep.h"
#include "../../hw/arm/s5l8930/sgx/pbe.h"
#include "../../hw/arm/s5l8930/sgx/twiddle.h"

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
    const uint32_t words[4] = { 0, (lh - 1) << 12 | (lw - 1), word2, BASE };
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
    g_assert_true(sgx_pbe_surface_store(&mem, words, lw, lh, 0, lh, frame, NULL));
    for (uint32_t i = 0; i < lw * lh; i++) {
        uint32_t v = frame[i], rgba = (v & 0xff00ff00u) | (v >> 16 & 0xff) | (v & 0xff) << 16;

        g_assert_cmphex(((uint32_t *)surface)[i], ==, rgba);
    }
    g_assert_cmpuint(((uint32_t *)surface)[lw * lh], ==, 0);
    g_assert_true(sgx_pbe_surface_load(&mem, words, lw, lh, 0, lh, back, NULL));
    g_assert_cmpint(memcmp(back, frame, lw * lh * 4), ==, 0);
    g_free(surface);
    g_free(frame);
    g_free(back);
}

/* the 640 pitch tiled target of the captures (word 2 0x013f8000): bands 40 kb apart, not 64 kb */
static void test_tiled_pitch(void)
{
    const uint32_t tw = 640, th = 20;
    const uint32_t words[4] = { 0, (th - 1) << 12 | (tw - 1), 0x013f8000u, BASE };
    uint8_t *surface = g_malloc0(SIZE);
    uint32_t *frame = g_new0(uint32_t, tw * th);
    SGXMem mem = { .opaque = surface, .read = mem_read, .write = mem_write };
    SGXPbeTarget t;

    g_assert_null(sgx_pbe_decode(words, &t));
    g_assert_cmpuint(t.layout, ==, SGX_PBE_TILED);
    g_assert_cmpuint(t.pitch, ==, 640);
    for (uint32_t i = 0; i < tw * th; i++) {
        frame[i] = 0xff000000u | i;
    }
    g_assert_true(sgx_pbe_surface_store(&mem, words, tw, th, 0, th, frame, NULL));
    for (uint32_t y = 0; y < th; y += 3) {
        for (uint32_t x = 0; x < tw; x += 37) {
            uint32_t off = y / 16 * 40960 + x / 64 * SGX_TILE_BYTES + y % 16 * SGX_TILE_ROW_BYTES + x % 64 * 4;
            uint32_t v;

            memcpy(&v, surface + off, 4);
            g_assert_cmphex(v, ==, frame[y * tw + x]);
        }
    }
    g_free(surface);
    g_free(frame);
}

static void test_pack_formats(void)
{
    /* every 16 bit value survives unpack then pack, so a load and store of untouched pixels is lossless */
    for (uint32_t v = 0; v < 0x10000; v++) {
        g_assert_cmphex(sgx_pbe_pack(SGX_PBE_RGB565, sgx_pbe_unpack(SGX_PBE_RGB565, v)), ==, v);
        g_assert_cmphex(sgx_pbe_pack(SGX_PBE_ARGB1555, sgx_pbe_unpack(SGX_PBE_ARGB1555, v)), ==, v);
        g_assert_cmphex(sgx_pbe_pack(SGX_PBE_ARGB4444, sgx_pbe_unpack(SGX_PBE_ARGB4444, v)), ==, v);
    }
    g_assert_cmphex(sgx_pbe_pack(SGX_PBE_RGB565, 0xffff0000u), ==, 0xf800);
    g_assert_cmphex(sgx_pbe_pack(SGX_PBE_RGB565, 0xff00ff00u), ==, 0x07e0);
    g_assert_cmphex(sgx_pbe_pack(SGX_PBE_ARGB1555, 0x7f0000ffu), ==, 0x001f);
    g_assert_cmphex(sgx_pbe_pack(SGX_PBE_ARGB1555, 0x800000ffu), ==, 0x801f);
    g_assert_cmphex(sgx_pbe_pack(SGX_PBE_ARGB4444, 0x88ff4400u), ==, 0x8f40);
    g_assert_cmphex(sgx_pbe_unpack(SGX_PBE_RGB565, 0xffff), ==, 0xffffffffu);
    g_assert_cmphex(sgx_pbe_pack(SGX_PBE_RAW32, 0x3f800000u), ==, 0x3f800000u);
    g_assert_cmphex(sgx_pbe_pack(SGX_PBE_RGBA8888, 0x11223344u), ==, 0x11443322u);
    g_assert_cmpuint(sgx_pbe_format_bytes(SGX_PBE_RGB565), ==, 2);
    g_assert_cmpuint(sgx_pbe_format_bytes(2), ==, 0);
}

/* a 565 linear target stores two bytes per pixel at the pitch of word 2 */
static void test_linear_565(void)
{
    const uint32_t lw = 8, lh = 3;
    const uint32_t words[4] = { 0, (lh - 1) << 12 | (lw - 1), 0x34078000u, BASE };  /* pitch 16 */
    uint8_t *surface = g_malloc0(SIZE);
    uint32_t frame[8 * 3], back[8 * 3] = { 0 };
    SGXMem mem = { .opaque = surface, .read = mem_read, .write = mem_write };
    const char *why = "unset";

    for (uint32_t i = 0; i < lw * lh; i++) {
        frame[i] = 0xff000000u | (i & 1 ? 0xff0000u : 0x0000ffu);
    }
    g_assert_true(sgx_pbe_surface_store(&mem, words, lw, lh, 0, lh, frame, &why));
    g_assert_null(why);
    for (uint32_t y = 0; y < lh; y++) {
        for (uint32_t x = 0; x < lw; x++) {
            uint16_t v;

            memcpy(&v, surface + (y * 16 + x) * 2, 2);
            g_assert_cmphex(v, ==, (y * lw + x) & 1 ? 0xf800 : 0x001f);
        }
    }
    g_assert_true(sgx_pbe_surface_load(&mem, words, lw, lh, 0, lh, back, NULL));
    g_assert_cmpint(memcmp(back, frame, sizeof(frame)), ==, 0);
    g_free(surface);
}

/* a twiddled 32 x 32 target (log2 sizes in units of 16 in word 0) lands where the texture unit samples a
 * layout 0 texture */
static void test_twiddled(void)
{
    const uint32_t n = 32;
    const uint32_t words[4] = { 1u << 28 | 1u << 24, (n - 1) << 12 | (n - 1), 0x08008000u, BASE };
    uint8_t *surface = g_malloc0(SIZE);
    uint32_t *frame = g_new0(uint32_t, n * n);
    uint32_t *back = g_new0(uint32_t, n * n);
    SGXMem mem = { .opaque = surface, .read = mem_read, .write = mem_write };
    SGXPbeTarget t;

    g_assert_null(sgx_pbe_decode(words, &t));
    g_assert_cmpuint(t.tw_width, ==, 32);
    g_assert_cmpuint(t.tw_height, ==, 32);
    for (uint32_t i = 0; i < n * n; i++) {
        frame[i] = 0xff000000u | i * 7919u;
    }
    /* rows 5 to 20 only: partial tiles keep the rest of their contents */
    memset(surface, 0xab, n * n * 4);
    g_assert_true(sgx_pbe_surface_store(&mem, words, n, n, 5, 21, frame, NULL));
    for (uint32_t y = 0; y < n; y++) {
        for (uint32_t x = 0; x < n; x++) {
            uint32_t v;

            memcpy(&v, surface + sgx_twiddle_index(x, y, n, n) * 4, 4);
            g_assert_cmphex(v, ==, y >= 5 && y < 21 ? frame[y * n + x] : 0xababababu);
        }
    }
    g_assert_true(sgx_pbe_surface_load(&mem, words, n, n, 5, 21, back, NULL));
    g_assert_cmpint(memcmp(back + 5 * n, frame + 5 * n, 16 * n * 4), ==, 0);
    g_free(surface);
    g_free(frame);
    g_free(back);
}

/* the clip rectangle of words 0 and 1 bounds the store; formats the driver never packs and rotated stores
 * are refused with a reason */
static void test_clip_and_refusals(void)
{
    const uint32_t cw = 64, ch = 16;
    uint32_t words[4] = { 4u << 12 | 8, 9u << 12 | 15, 0x01ff8000u, BASE };
    uint8_t *surface = g_malloc0(SIZE);
    uint32_t *frame = g_new0(uint32_t, cw * ch);
    SGXMem mem = { .opaque = surface, .read = mem_read, .write = mem_write };
    const char *why = NULL;

    for (uint32_t i = 0; i < cw * ch; i++) {
        frame[i] = 0xff000000u | i;
    }
    g_assert_true(sgx_pbe_surface_store(&mem, words, cw, ch, 0, ch, frame, NULL));
    for (uint32_t y = 0; y < ch; y++) {
        for (uint32_t x = 0; x < cw; x++) {
            uint32_t v;
            bool inside = x >= 8 && x <= 15 && y >= 4 && y <= 9;

            memcpy(&v, surface + y * SGX_TILE_ROW_BYTES + x * 4, 4);
            g_assert_cmphex(v, ==, inside ? frame[y * cw + x] : 0);
        }
    }
    words[2] = 0x21ff8000u;
    g_assert_false(sgx_pbe_surface_store(&mem, words, cw, ch, 0, ch, frame, &why));
    g_assert_nonnull(strstr(why, "format"));
    words[2] = 0x01ff8000u;
    words[3] = BASE | 1;
    g_assert_false(sgx_pbe_surface_load(&mem, words, cw, ch, 0, ch, frame, &why));
    g_assert_nonnull(strstr(why, "rotated"));
    words[3] = BASE + SIZE;
    g_assert_false(sgx_pbe_surface_load(&mem, words, cw, ch, 0, ch, frame, &why));
    g_assert_nonnull(strstr(why, "not mapped"));
    g_free(surface);
    g_free(frame);
}

int main(int argc, char **argv)
{
    g_test_init(&argc, &argv, NULL);
    g_test_add_func("/sgx/pbe/layout", test_layout);
    g_test_add_func("/sgx/pbe/roundtrip-rows", test_roundtrip_rows);
    g_test_add_func("/sgx/pbe/linear-surface", test_linear_surface);
    g_test_add_func("/sgx/pbe/tiled-pitch", test_tiled_pitch);
    g_test_add_func("/sgx/pbe/pack-formats", test_pack_formats);
    g_test_add_func("/sgx/pbe/linear-565", test_linear_565);
    g_test_add_func("/sgx/pbe/twiddled", test_twiddled);
    g_test_add_func("/sgx/pbe/clip-and-refusals", test_clip_and_refusals);
    return g_test_run();
}
