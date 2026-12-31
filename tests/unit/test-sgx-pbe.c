/*
 * unit tests of the sgx535 tiled surface layout: 4 kb tiles of 16 rows by 256 bytes, tiles side by
 * side along a band, bands pitch * bytes per pixel * 16 apart; the blocked and twiddled layouts and the
 * pixel formats of word 2
 */
#include "qemu/osdep.h"
#include "../../hw/arm/s5l8930/sgx/bif.h"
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

/* rows of 32 bit pixels go in bulk: every length and start must give what the one pixel conversion gives */
static void test_bulk_rows(void)
{
    uint8_t *surface = g_malloc0(SIZE);
    uint32_t *frame = g_new0(uint32_t, W * H), *back = g_new0(uint32_t, W * H);
    SGXMem mem = { .opaque = surface, .read = mem_read, .write = mem_write };
    const uint32_t formats[] = { SGX_PBE_BGRA8888, SGX_PBE_RGBA8888 };

    for (uint32_t i = 0; i < W * H; i++) {
        frame[i] = i * 2654435761u;
    }
    for (int f = 0; f < 2; f++) {
        for (uint32_t x0 = 0; x0 < 9; x0++) {
            uint32_t x1 = W - 1 - 7 * x0;
            SGXPbeTarget t = { .addr = BASE, .x0 = x0, .x1 = x1, .y1 = H - 1, .format = formats[f],
                               .layout = SGX_PBE_LINEAR, .pitch = 256, .bpp = 4 };

            memset(surface, 0x5a, SIZE);
            memset(back, 0, W * H * sizeof(*back));
            g_assert_true(sgx_pbe_target_store(&mem, &t, W, H, 0, H, frame));
            g_assert_true(sgx_pbe_target_load(&mem, &t, W, H, 0, H, back));
            for (uint32_t y = 0; y < H; y++) {
                for (uint32_t x = 0; x < W; x++) {
                    bool in = x >= x0 && x <= x1;
                    uint32_t v;

                    memcpy(&v, surface + (y * 256 + x) * 4, 4);
                    g_assert_cmphex(v, ==, in ? sgx_pbe_pack(formats[f], frame[y * W + x]) : 0x5a5a5a5au);
                    g_assert_cmphex(back[y * W + x], ==, in ? frame[y * W + x] : 0);
                }
            }
        }
    }
    g_free(surface);
    g_free(frame);
    g_free(back);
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

/* word 2 0x153f8000 names a blocked surface of pitch 640 that holds rgba bytes (b28): 32 x 32 pixel blocks,
 * 20 across, rows of 32 pixels inside a block; the bytes the frame does not cover must stay untouched */
static void test_blocked_surface(void)
{
    const uint32_t word2 = 0x153f8000u, lw = 640, lh = 4;
    const uint32_t words[4] = { 0, (lh - 1) << 12 | (lw - 1), word2, BASE };
    uint8_t *surface = g_malloc0(SIZE);
    uint32_t *frame = g_new0(uint32_t, lw * lh);
    uint32_t *back = g_new0(uint32_t, lw * lh);
    SGXMem mem = { .opaque = surface, .read = mem_read, .write = mem_write };

    g_assert_true(sgx_pbe_is_blocked(word2));
    g_assert_false(sgx_pbe_is_blocked(0x01ff8000u));
    g_assert_cmpuint(sgx_pbe_pitch(word2), ==, 640);
    g_assert_true(sgx_pbe_swaps_rb(word2));
    g_assert_false(sgx_pbe_swaps_rb(0x01ff8000u));
    for (uint32_t i = 0; i < lw * lh; i++) {
        frame[i] = 0x80000000 | i * 0x10307u;
    }
    g_assert_true(sgx_pbe_surface_store(&mem, words, lw, lh, 0, lh, frame, NULL));
    for (uint32_t i = 0; i < lw * lh; i++) {
        uint32_t v = frame[i], rgba = (v & 0xff00ff00u) | (v >> 16 & 0xff) | (v & 0xff) << 16;
        uint32_t x = i % lw, y = i / lw, at = (x / 32) * 1024 + y * 32 + x % 32;

        g_assert_cmpuint(sgx_block_index(x, y, 640), ==, at);
        g_assert_cmphex(((uint32_t *)surface)[at], ==, rgba);
    }
    /* rows 4 to 31 of each block are outside the frame */
    g_assert_cmpuint(((uint32_t *)surface)[lh * 32], ==, 0);
    g_assert_cmpuint(((uint32_t *)surface)[1024 - 1], ==, 0);
    g_assert_true(sgx_pbe_surface_load(&mem, words, lw, lh, 0, lh, back, NULL));
    g_assert_cmpint(memcmp(back, frame, lw * lh * 4), ==, 0);
    g_free(surface);
    g_free(frame);
    g_free(back);
}

/*
 * a clip that cuts through blocks: whole blocks move in one access and the cut ones row by row, and either way
 * only clipped pixels change; a load through the same words gives the clipped pixels back
 */
static void test_blocked_partial_clip(void)
{
    const uint32_t word2 = 0x153f8000u, fw = 130, fh = 40, cx0 = 5, cx1 = 100, cy0 = 3, cy1 = 37;
    const uint32_t words[4] = { cy0 << 12 | cx0, cy1 << 12 | cx1, word2, BASE };
    uint8_t *surface = g_malloc(SIZE);
    uint32_t *frame = g_new0(uint32_t, fw * fh), *back = g_new0(uint32_t, fw * fh);
    SGXMem mem = { .opaque = surface, .read = mem_read, .write = mem_write };

    memset(surface, 0xab, SIZE);
    for (uint32_t i = 0; i < fw * fh; i++) {
        frame[i] = 0x80000000u | i * 0x10307u;
    }
    g_assert_true(sgx_pbe_surface_store(&mem, words, fw, fh, 0, fh, frame, NULL));
    for (uint32_t y = 0; y < 64; y++) {
        for (uint32_t x = 0; x < 160; x++) {
            uint32_t at = (uint32_t)sgx_block_index(x, y, 640), got = ((uint32_t *)surface)[at];
            bool inside = x >= cx0 && x <= cx1 && y >= cy0 && y <= cy1;

            if (inside) {
                uint32_t v = frame[y * fw + x];

                g_assert_cmphex(got, ==, (v & 0xff00ff00u) | (v >> 16 & 0xff) | (v & 0xff) << 16);
            } else {
                g_assert_cmphex(got, ==, 0xababababu);
            }
        }
    }
    g_assert_true(sgx_pbe_surface_load(&mem, words, fw, fh, 0, fh, back, NULL));
    for (uint32_t y = cy0; y <= cy1; y++) {
        g_assert_cmpint(memcmp(&back[y * fw + cx0], &frame[y * fw + cx0], (cx1 - cx0 + 1) * 4), ==, 0);
    }
    g_assert_cmphex(back[0], ==, 0);  /* outside the clip the frame is left alone */
    g_free(surface);
    g_free(frame);
    g_free(back);
}

/* the 640 pitch target of the captures (word 2 0x013f8000, neither blocked nor twiddled) is linear rows: its
 * mapping ends exactly at 640 * 920 * 4 bytes */
static void test_linear_pitch(void)
{
    const uint32_t tw = 640, th = 20;
    const uint32_t words[4] = { 0, (th - 1) << 12 | (tw - 1), 0x013f8000u, BASE };
    uint8_t *surface = g_malloc0(SIZE);
    uint32_t *frame = g_new0(uint32_t, tw * th);
    SGXMem mem = { .opaque = surface, .read = mem_read, .write = mem_write };
    SGXPbeTarget t;

    g_assert_null(sgx_pbe_decode(words, &t));
    g_assert_cmpuint(t.layout, ==, SGX_PBE_LINEAR);
    g_assert_cmpuint(t.pitch, ==, 640);
    for (uint32_t i = 0; i < tw * th; i++) {
        frame[i] = 0xff000000u | i;
    }
    g_assert_true(sgx_pbe_surface_store(&mem, words, tw, th, 0, th, frame, NULL));
    g_assert_cmpint(memcmp(surface, frame, (size_t)tw * th * 4), ==, 0);
    g_free(surface);
    g_free(frame);
}

/* the swap chain (word 2 0x01ff8000, pitch 1024) is a linear target in the bif range iOS 5 tiles with a 4 kb
 * stride: stored through the bif it lands in the tiled layout the display pipe reads */
static void test_bif_swap_chain(void)
{
    const uint32_t words[4] = { 0, (H - 1) << 12 | (W - 1), 0x01ff8000u, BASE };
    const uint32_t tiles[SGX_BIF_TILES] = { 0, SGX_BIF_IOS5_TILE1, SGX_BIF_IOS5_TILE2 };
    uint8_t *surface = g_malloc0(SIZE);
    uint32_t *frame = g_new0(uint32_t, W * H), *back = g_new0(uint32_t, W * H);
    const SGXMem raw = { .opaque = surface, .read = mem_read, .write = mem_write };
    SGXBifMem bif;
    const SGXMem *mem = sgx_bif_mem_init(&bif, &raw, tiles);
    uint32_t n, min, max, stride;

    g_assert_true(sgx_bif_range(SGX_BIF_IOS5_TILE1, &min, &max, &stride));
    g_assert_cmphex(min, ==, 0xe0000000u);
    g_assert_cmphex(max, ==, 0xefffffffu);
    g_assert_cmpuint(stride, ==, 4096);
    g_assert_cmphex(sgx_bif_translate(tiles, 0xe0001000u, &n), ==, 0xe0000100u);   /* row 1 */
    g_assert_cmpuint(n, ==, 256);
    g_assert_cmphex(sgx_bif_translate(tiles, 0xe0000100u, &n), ==, 0xe0001000u);   /* second tile */
    g_assert_cmphex(sgx_bif_translate(tiles, 0x98000000u, &n), ==, 0x98000000u);   /* outside every range */
    for (uint32_t i = 0; i < W * H; i++) {
        frame[i] = 0xff000000u | i * 7;
    }
    g_assert_true(sgx_pbe_surface_store(mem, words, W, H, 0, H, frame, NULL));
    /* raw memory: 64 kb bands of 4 kb tiles, 16 rows of 64 pixels each */
    for (uint32_t y = 0; y < H; y++) {
        for (uint32_t x = 0; x < W; x++) {
            uint32_t off = y / 16 * 0x10000u + x / 64 * SGX_TILE_BYTES + y % 16 * SGX_TILE_ROW_BYTES + x % 64 * 4, v;

            memcpy(&v, surface + off, 4);
            g_assert_cmphex(v, ==, frame[y * W + x]);
        }
    }
    g_assert_true(sgx_pbe_surface_load(mem, words, W, H, 0, H, back, NULL));
    g_assert_cmpint(memcmp(back, frame, (size_t)W * H * 4), ==, 0);
    g_free(surface);
    g_free(frame);
    g_free(back);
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

/* a 565 blocked target stores two bytes per pixel, still 32 pixels to a block row */
static void test_blocked_565(void)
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

            memcpy(&v, surface + (y * 32 + x) * 2, 2);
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

/* the clip rectangle of words 0 and 1 bounds the store; formats the driver never packs are refused with a
 * reason */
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

            memcpy(&v, surface + (y * 1024 + x) * 4, 4);   /* linear rows at the pitch of 1024 */
            g_assert_cmphex(v, ==, inside ? frame[y * cw + x] : 0);
        }
    }
    words[2] = 0x21ff8000u;
    g_assert_false(sgx_pbe_surface_store(&mem, words, cw, ch, 0, ch, frame, &why));
    g_assert_nonnull(strstr(why, "format"));
    words[2] = 0x01ff8000u;
    words[3] = BASE + SIZE;
    g_assert_false(sgx_pbe_surface_load(&mem, words, cw, ch, 0, ch, frame, &why));
    g_assert_nonnull(strstr(why, "not mapped"));
    g_free(surface);
    g_free(frame);
}

/*
 * rotated stores: a 20 x 12 frame (neither axis 16 aligned) into linear rows of 64 pixels at the address the
 * driver computes, the base moved back by the padding of each reversed axis (_SetupPBESidebandWords). frame
 * pixel (x, y) must land at (h - 1 - y, x), (w - 1 - x, h - 1 - y) and (y, w - 1 - x) from the real base, and
 * a load through the same words gives the frame back
 */
static void test_rotation(void)
{
    const uint32_t fw = 20, fh = 12, pitch = 64, real = BASE + 0x8000u;
    const uint32_t padw = (16 - fw % 16) % 16, padh = (16 - fh % 16) % 16;
    uint8_t *surface = g_malloc0(SIZE);
    uint32_t *frame = g_new0(uint32_t, fw * fh), *back = g_new0(uint32_t, fw * fh);
    SGXMem mem = { .opaque = surface, .read = mem_read, .write = mem_write };

    for (uint32_t i = 0; i < fw * fh; i++) {
        frame[i] = 0xff000000u | i;
    }
    for (uint32_t rot = 0; rot < 4; rot++) {
        uint32_t shift_x = rot == 1 ? padh : (rot == 2 ? padw : 0);
        uint32_t shift_y = rot == 2 ? padh : (rot == 3 ? padw : 0);
        uint32_t base = real - shift_x * 4 - shift_y * pitch * 4;
        uint32_t words[4] = { 0, (fh - 1) << 12 | (fw - 1), (pitch / 2 - 1) << 16 | 0x8000u, base | rot };

        memset(surface, 0, SIZE);
        g_assert_true(sgx_pbe_surface_store(&mem, words, fw, fh, 0, fh, frame, NULL));
        for (uint32_t y = 0; y < fh; y++) {
            for (uint32_t x = 0; x < fw; x++) {
                static const int map[4][4] = { { 1, 0, 0, 1 }, { 0, -1, 1, 0 }, { -1, 0, 0, -1 }, { 0, 1, -1, 0 } };
                int mx = map[rot][0] * (int)x + map[rot][1] * (int)y + (rot == 1 ? (int)fh - 1 : 0) +
                         (rot == 2 ? (int)fw - 1 : 0);
                int my = map[rot][2] * (int)x + map[rot][3] * (int)y + (rot == 2 ? (int)fh - 1 : 0) +
                         (rot == 3 ? (int)fw - 1 : 0);
                uint32_t v;

                memcpy(&v, surface + (real - BASE) + ((uint32_t)my * pitch + (uint32_t)mx) * 4, 4);
                g_assert_cmphex(v, ==, frame[y * fw + x]);
            }
        }
        memset(back, 0, fw * fh * 4);
        g_assert_true(sgx_pbe_surface_load(&mem, words, fw, fh, 0, fh, back, NULL));
        g_assert_cmpint(memcmp(back, frame, fw * fh * 4), ==, 0);

        /* a store of some frame rows writes exactly those pixels and nothing around them */
        memset(surface, 0, SIZE);
        g_assert_true(sgx_pbe_surface_store(&mem, words, fw, fh, 3, 8, frame, NULL));
        {
            uint32_t written = 0;

            for (uint32_t i = 0; i < SIZE / 4; i++) {
                uint32_t v;

                memcpy(&v, surface + i * 4, 4);
                if (v) {
                    uint32_t fy = (v & 0xffffff) / fw;

                    g_assert_cmpuint(fy, >=, 3);
                    g_assert_cmpuint(fy, <, 8);
                    written++;
                }
            }
            g_assert_cmpuint(written, ==, 5 * fw);
        }
        /* and a load of some rows reads only those */
        memset(back, 0, fw * fh * 4);
        g_assert_true(sgx_pbe_surface_load(&mem, words, fw, fh, 3, 8, back, NULL));
        g_assert_cmpint(memcmp(back + 3 * fw, frame + 3 * fw, 5 * fw * 4), ==, 0);
        g_assert_cmphex(back[2 * fw], ==, 0);
        g_assert_cmphex(back[8 * fw], ==, 0);
    }
    g_free(surface);
    g_free(frame);
    g_free(back);
}

/* a target of half floats moves two words a pixel in every layout, and a part of it leaves the rest alone */
static void test_half_floats(void)
{
    enum { N = 64 };
    static const uint32_t layouts[] = { 0, 0x04000000u, 0x08000000u };
    static uint32_t frame[N * N * 2], back[N * N * 2];
    uint8_t *surface = g_malloc0(SIZE);
    SGXMem mem = { .opaque = surface, .read = mem_read, .write = mem_write };

    for (size_t l = 0; l < ARRAY_SIZE(layouts); l++) {
        for (uint32_t turn = 0; turn < 4; turn++) {
            const uint32_t words[4] = { 2u << 24 | 2u << 28, (N - 1) << 12 | (N - 1),
                                        layouts[l] | (N / 2 - 1) << 16 | 1u << 15 | SGX_PBE_FRAME_RGBA | SGX_PBE_HALVES,
                                        BASE | turn };
            const uint32_t swapped[4] = { words[0], words[1], words[2] | SGX_PBE_MEMORY_BGRA, words[3] };
            const char *why = NULL;

            g_test_message("layout %#x turn %u", layouts[l], turn);
            for (uint32_t i = 0; i < N * N * 2; i++) {
                frame[i] = 0x3c000000u + i;
            }
            memset(surface, 0, SIZE);
            g_assert_true(sgx_pbe_surface_store(&mem, words, N, N, 0, N, frame, &why));
            if (!turn) {
                g_assert_cmpmem(surface, 8, frame, 8);
            }
            if (!turn && !layouts[l]) {
                g_assert_cmpmem(surface + 8 * N, 8, &frame[2 * N], 8);
            }
            memset(back, 0, sizeof(back));
            g_assert_true(sgx_pbe_surface_load(&mem, words, N, N, 0, N, back, &why));
            g_assert_cmpmem(back, sizeof(back), frame, sizeof(frame));

            memset(frame, 0xff, sizeof(frame));
            g_assert_true(sgx_pbe_surface_store(&mem, words, N, N, 16, 32, frame, &why));
            g_assert_true(sgx_pbe_surface_load(&mem, words, N, N, 0, N, back, &why));
            for (uint32_t i = 0; i < N * N * 2; i++) {
                bool stored = i >= 16 * N * 2 && i < 32 * N * 2;

                g_assert_cmphex(back[i], ==, stored ? 0xffffffffu : 0x3c000000u + i);
            }
            g_assert_false(sgx_pbe_surface_store(&mem, swapped, N, N, 0, N, frame, &why));
            g_assert_nonnull(why);
        }
    }
    g_free(surface);
}

int main(int argc, char **argv)
{
    g_test_init(&argc, &argv, NULL);
    g_test_add_func("/sgx/pbe/layout", test_layout);
    g_test_add_func("/sgx/pbe/bulk-rows", test_bulk_rows);
    g_test_add_func("/sgx/pbe/roundtrip-rows", test_roundtrip_rows);
    g_test_add_func("/sgx/pbe/blocked-surface", test_blocked_surface);
    g_test_add_func("/sgx/pbe/blocked-partial-clip", test_blocked_partial_clip);
    g_test_add_func("/sgx/pbe/linear-pitch", test_linear_pitch);
    g_test_add_func("/sgx/pbe/bif-swap-chain", test_bif_swap_chain);
    g_test_add_func("/sgx/pbe/pack-formats", test_pack_formats);
    g_test_add_func("/sgx/pbe/blocked-565", test_blocked_565);
    g_test_add_func("/sgx/pbe/twiddled", test_twiddled);
    g_test_add_func("/sgx/pbe/clip-and-refusals", test_clip_and_refusals);
    g_test_add_func("/sgx/pbe/rotation", test_rotation);
    g_test_add_func("/sgx/pbe/half-floats", test_half_floats);
    return g_test_run();
}
