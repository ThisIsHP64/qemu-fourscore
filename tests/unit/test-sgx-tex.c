/*
 * unit tests of the sgx535 texture unit: the 535's own format codes, twiddled, linear and cube layouts,
 * wrap modes, filtering, mip level selection and the block decoders, on textures built in a small buffer
 */
#include "qemu/osdep.h"
#include "../../hw/arm/s5l8930/sgx/tex.h"

#define BASE 0x90000000u
#define SIZE 0x1000u

/* t0 with every field at its "off" value: no mip chain, bias field 0x1f (no bias) */
#define T0_PLAIN ((0xfu << 17) | (0x1fu << 21))
#define WRAP(s, t) ((uint32_t)(s) << 6 | (uint32_t)(t) << 3)
#define T1_POT(fmt, layout, lw, lh) ((uint32_t)(fmt) << 24 | (uint32_t)(layout) << 29 | (lw) << 16 | (lh))
#define T1_LINEAR(fmt, w, h) ((uint32_t)(fmt) << 24 | 3u << 29 | ((w) - 1) << 12 | ((h) - 1))

static uint8_t texmem[SIZE];

static bool mem_read(void *opaque, uint32_t dva, void *buf, size_t len)
{
    if (dva < BASE || dva - BASE + len > SIZE) {
        return false;
    }
    memcpy(buf, texmem + (dva - BASE), len);
    return true;
}

static const SGXMem mem = { .read = mem_read };

static void put32(uint32_t off, uint32_t v)
{
    memcpy(texmem + off, &v, 4);
}

static void put16(uint32_t off, uint16_t v)
{
    memcpy(texmem + off, &v, 2);
}

/* one sample of the texture the words describe, decoding it in a fresh cache */
static uint32_t sample_core(SGXCore core, const uint32_t words[4], const USSESampleRequest *req)
{
    SGXTexCache c;
    char err[96] = "";
    const SGXTexture *t;
    uint32_t out[4] = { 0 }, count = 0;

    sgx_tex_cache_init(&c, &mem, core, NULL);
    t = sgx_tex_get(&c, words, err, sizeof(err));
    if (!t) {
        g_test_message("decode failed: %s", err);
    }
    g_assert_nonnull(t);
    g_assert_true(sgx_tex_sample(t, req, out, &count));
    g_assert_cmpuint(count, ==, 1);
    sgx_tex_cache_free(&c);
    return out[0];
}

static uint32_t sample_req(const uint32_t words[4], const USSESampleRequest *req)
{
    return sample_core(SGX_CORE_535, words, req);
}

static uint32_t sample2d(const uint32_t words[4], float s, float t)
{
    USSESampleRequest req = { .dim = 2, .coord = { s, t } };

    return sample_req(words, &req);
}

static void test_formats(void)
{
    uint32_t w[4] = { T0_PLAIN, 0, BASE, 0 };

    memset(texmem, 0, SIZE);
    /* a 2x2 twiddled texture: (0,0) at index 0, (0,1) at 1, (1,0) at 2 */
    w[1] = T1_POT(TEXFMT_RGB565, TEXLAYOUT_TWIDDLED, 1, 1);
    put16(0, 0xf800);
    put16(2, 0x07e0);
    put16(4, 0x001f);
    g_assert_cmphex(sample2d(w, 0.25f, 0.25f), ==, 0xffff0000);
    g_assert_cmphex(sample2d(w, 0.25f, 0.75f), ==, 0xff00ff00);
    g_assert_cmphex(sample2d(w, 0.75f, 0.25f), ==, 0xff0000ff);

    w[1] = T1_POT(TEXFMT_ARGB4444, TEXLAYOUT_TWIDDLED, 1, 1);
    put16(0, 0x8f00);
    g_assert_cmphex(sample2d(w, 0.25f, 0.25f), ==, 0x88ff0000);

    w[1] = T1_POT(TEXFMT_ARGB1555, TEXLAYOUT_TWIDDLED, 1, 1);
    put16(0, 0x83e0);
    g_assert_cmphex(sample2d(w, 0.25f, 0.25f), ==, 0xff00ff00);
    put16(0, 0x03e0);
    g_assert_cmphex(sample2d(w, 0.25f, 0.25f), ==, 0x0000ff00);

    /* rgba bytes come back in the bgra order every other 8 bit format uses */
    w[0] = 0;
    w[1] = T1_LINEAR(TEXFMT_RGBA8888, 1, 1);
    put32(0, 0x40302010);
    g_assert_cmphex(sample2d(w, 0.5f, 0.5f), ==, 0x40102030);
    w[1] = T1_LINEAR(TEXFMT_BGRA8888, 1, 1);
    g_assert_cmphex(sample2d(w, 0.5f, 0.5f), ==, 0x40302010);

    /* two channel and one channel formats return their raw bits for the shader to swizzle */
    w[1] = T1_LINEAR(TEXFMT_88, 2, 1);
    put16(0, 0x80ff);
    g_assert_cmphex(sample2d(w, 0.25f, 0.5f), ==, 0x80ff);

    /* format 0x00 is the raw byte for alpha (a8), and gl luminance with T0 b30: the byte fills b, g and r
     * (glprobe case 23: l8 sends 43fe0090, a8 03fe0090) */
    w[1] = T1_LINEAR(TEXFMT_8, 4, 1);
    put32(0, 0x00000080);
    g_assert_cmphex(sample2d(w, 0.125f, 0.5f), ==, 0x80);
    w[0] = 1u << 30;
    g_assert_cmphex(sample2d(w, 0.125f, 0.5f), ==, 0xff808080);
}

static void test_linear_stride(void)
{
    /* a 2x2 bgra texture whose rows are 4 dwords apart: stride field 3 */
    uint32_t w[4] = { 3, T1_LINEAR(TEXFMT_BGRA8888, 2, 2), BASE, 0 };

    memset(texmem, 0, SIZE);
    put32(0, 0x11);
    put32(4, 0x22);
    put32(16, 0x33);
    put32(20, 0x44);
    g_assert_cmphex(sample2d(w, 0.75f, 0.25f), ==, 0x22);
    g_assert_cmphex(sample2d(w, 0.25f, 0.75f), ==, 0x33);
    g_assert_cmphex(sample2d(w, 0.75f, 0.75f), ==, 0x44);
}

/* sgx543 words: layouts 0 twiddled, 3 linear, 4 tiled and 6 with a stride; w[3] b28-30 is the swizzle */
#define T1_543(fmt, type, w, h) ((uint32_t)(fmt) << 24 | (uint32_t)(type) << 29 | ((w) - 1) << 12 | ((h) - 1))

static uint32_t sample2d_543(const uint32_t words[4], float s, float t)
{
    USSESampleRequest req = { .dim = 2, .coord = { s, t } };

    return sample_core(SGX_CORE_543, words, &req);
}

/* the sample has red in byte 0, whatever order the memory has */
static void test_543_swizzles(void)
{
    uint32_t w[4] = { 0, T1_543(0x0c, 3, 1, 1), BASE, 0 };

    memset(texmem, 0, SIZE);
    put32(0, 0x40302010);
    g_assert_cmphex(sample2d_543(w, 0.5f, 0.5f), ==, 0x40302010);  /* abgr */
    w[3] = 1u << 28;
    g_assert_cmphex(sample2d_543(w, 0.5f, 0.5f), ==, 0x40102030);  /* argb */
    w[3] = 5u << 28;
    g_assert_cmphex(sample2d_543(w, 0.5f, 0.5f), ==, 0xff102030);  /* 1rgb */

    w[1] = T1_543(0x00, 3, 1, 1);
    w[3] = 2u << 28;
    g_assert_cmphex(sample2d_543(w, 0.5f, 0.5f), ==, 0xffffff10);  /* 111r */
    w[3] = 6u << 28;
    g_assert_cmphex(sample2d_543(w, 0.5f, 0.5f), ==, 0x10000000);  /* r000 */

    w[1] = T1_543(0x05, 3, 1, 1);
    w[3] = 5u << 28;
    put16(0, 0xf800);
    g_assert_cmphex(sample2d_543(w, 0.5f, 0.5f), ==, 0xff0000ff);
}

/* setup's progress bar: 378 pixels wide, rows 1536 bytes apart */
static void test_543_stride(void)
{
    uint32_t w[4] = { 0x005e0e90, 0xcc179005, BASE, 0x10000000 };

    w[1] = (w[1] & ~0xfffu) | 1;  /* two rows of the six, as much as the buffer holds */
    memset(texmem, 0, SIZE);
    put32(0, 0xff112233);
    put32(1536, 0xff445566);
    g_assert_cmphex(sample2d_543(w, 0.5f / 378, 0.25f), ==, 0xff332211);
    g_assert_cmphex(sample2d_543(w, 0.5f / 378, 0.75f), ==, 0xff665544);
}

/* weather's sky is a row of half float colours, sampled to floats between its texels */
static void test_543_half_float(void)
{
    static const uint16_t texels[2][4] = { { 0x3c00, 0x3800, 0x0000, 0x3c00 }, { 0x4000, 0x3800, 0x3c00, 0x0000 } };
    uint32_t w[4] = { 0x03fe1490, 0x1b010000, BASE, 1u << 31 };
    USSESampleRequest req = { .dim = 2, .coord = { 0.5f, 0.5f }, .channels = true };
    const float want[4] = { 1.5f, 0.5f, 0.5f, 0.5f };
    SGXTexCache c;
    const SGXTexture *t;
    char err[96] = "";
    uint32_t out[4], count;

    memset(texmem, 0, SIZE);
    memcpy(texmem, texels, sizeof(texels));
    sgx_tex_cache_init(&c, &mem, SGX_CORE_543, NULL);
    t = sgx_tex_get(&c, w, err, sizeof(err));
    g_assert_nonnull(t);
    g_assert_true(sgx_tex_sample(t, &req, out, &count));
    g_assert_cmpuint(count, ==, 4);
    for (int i = 0; i < 4; i++) {
        float v;

        memcpy(&v, &out[i], sizeof(v));
        g_assert_cmpfloat(v, ==, want[i]);
    }
    /* the packed result of such a texture is not known */
    req.channels = false;
    g_assert_false(sgx_tex_sample(t, &req, out, &count));
    sgx_tex_cache_free(&c);
}

/* one and two channel floats, as planes of the test app's textures: how many registers they give in each form */
static void test_543_float_channels(void)
{
    static const struct { uint32_t format, bits, chans; } formats[] = {
        { 0x0b, 16, 1 }, { 0x11, 16, 2 }, { 0x12, 32, 1 }, { 0x1e, 32, 2 },
    };

    for (size_t i = 0; i < ARRAY_SIZE(formats); i++) {
        uint32_t w[4] = { 0x03fe0090, formats[i].format << 24 | 1u << 16, BASE, 1u << 31 }, out[4], count;
        USSESampleRequest req = { .dim = 2, .coord = { 0.75f, 0.5f }, .channels = true };
        SGXTexCache c;
        const SGXTexture *t;
        char err[96] = "";
        uint32_t ch = formats[i].chans;

        g_test_message("format %#x", formats[i].format);
        memset(texmem, 0, SIZE);
        for (uint32_t k = 0; k < 2 * ch; k++) {
            static const uint32_t whole[4] = { 0x3f800000, 0x40000000, 0x40400000, 0x7f800000 };
            static const uint16_t half[4] = { 0x3c00, 0x4000, 0x4200, 0x7c00 };

            if (formats[i].bits == 32) {
                put32(4 * k, whole[k + 4 - 2 * ch]);
            } else {
                put16(2 * k, half[k + 4 - 2 * ch]);
            }
        }
        sgx_tex_cache_init(&c, &mem, SGX_CORE_543, NULL);
        t = sgx_tex_get(&c, w, err, sizeof(err));
        g_assert_nonnull(t);
        g_assert_true(sgx_tex_sample(t, &req, out, &count));
        g_assert_cmpuint(count, ==, ch);
        g_assert_cmphex(out[ch - 1], ==, 0x7f800000);  /* an infinite texel stays one */
        if (ch == 2) {
            g_assert_cmphex(out[0], ==, 0x40400000);
        }
        req.channels = false;
        if (formats[i].bits == 16) {
            g_assert_false(sgx_tex_sample(t, &req, out, &count));
        } else {
            g_assert_true(sgx_tex_sample(t, &req, out, &count));
            g_assert_cmpuint(count, ==, ch);
            g_assert_cmphex(out[ch - 1], ==, 0x7f800000);
        }
        sgx_tex_cache_free(&c);
    }
}

/* packed 4:2:2 rows of 16 bytes: cr in red, y in green and cb in blue. an odd width still stores whole pairs */
static void test_543_yuv(void)
{
    uint32_t w[4] = { 0x80000690, 0xd2002000, BASE, 1u << 28 };

    memset(texmem, 0, SIZE);
    put32(0, 0x80c07040);
    put32(4, 0x91d08141);
    g_assert_cmphex(sample2d_543(w, 0.5f / 3, 0.5f), ==, 0xff4070c0);
    g_assert_cmphex(sample2d_543(w, 1.5f / 3, 0.5f), ==, 0xff4080c0);
    g_assert_cmphex(sample2d_543(w, 2.5f / 3, 0.5f), ==, 0xff4181d0);
    w[3] = 3u << 28;
    put32(0, 0xc0804070);
    g_assert_cmphex(sample2d_543(w, 0.5f / 3, 0.5f), ==, 0xff4070c0);
    g_assert_cmphex(sample2d_543(w, 1.5f / 3, 0.5f), ==, 0xff4080c0);
}

/* many large textures over the same few pages must not decode to more memory than the budget */
static void test_543_budget(void)
{
    uint32_t w[4] = { 0x03fe1490, 0x1b000000 | 12u << 16 | 12u, BASE, 1u << 31 };
    SGXTexCache c;
    char err[96] = "";

    sgx_tex_cache_init(&c, &mem, SGX_CORE_543, NULL);
    /* 4096 x 4096 of 8 bytes is a quarter of it */
    c.budget = ((size_t)128 << 20) - 1;
    g_assert_null(sgx_tex_get(&c, w, err, sizeof(err)));
    g_assert_nonnull(strstr(err, "more than"));
    sgx_tex_cache_free(&c);
}

static void test_543_unmodelled(void)
{
    static const uint32_t bad[][4] = {
        { 1u << 27, T1_543(0x0c, 3, 1, 1), BASE, 0 },         /* a gamma ramp */
        { 0, T1_543(0x1f, 3, 1, 1), BASE, 0 },                /* an unknown format */
        { 0, T1_543(0x0c, 5, 1, 1), BASE, 0 },                /* an unknown layout */
        { 0x07fe0e06, T1_543(0x0c, 6, 1, 1), BASE, 0 },       /* the widest stride the words can say */
        { 0, T1_543(0x0c, 6, 64, 1), BASE, 0 },               /* a stride shorter than a row */
        { 0, T1_543(0x05, 3, 1, 1), BASE, 0 },                /* 565 with an alpha channel */
        { 0, T1_543(0x12, 3, 1, 1), BASE, 1u << 28 },         /* a float with a swizzle */
        { 1u << 31, T1_543(0x12, 3, 2, 1), BASE, 1u << 28 },  /* 4:2:2 that is not in strided rows */
        { 1u << 31, T1_543(0x12, 6, 2, 1), BASE, 0 },         /* 4:2:2 in an order the driver does not use */
    };

    for (size_t i = 0; i < ARRAY_SIZE(bad); i++) {
        SGXTexCache c;
        char err[96] = "";

        sgx_tex_cache_init(&c, &mem, SGX_CORE_543, NULL);
        g_assert_null(sgx_tex_get(&c, bad[i], err, sizeof(err)));
        g_assert_cmpstr(err, !=, "");
        sgx_tex_cache_free(&c);
    }
}

static void test_wrap(void)
{
    uint32_t w[4] = { 0, T1_POT(TEXFMT_BGRA8888, TEXLAYOUT_TWIDDLED, 2, 0), BASE, 0 };

    memset(texmem, 0, SIZE);
    /* a 4x1 texture is one row of texels in order */
    for (uint32_t i = 0; i < 4; i++) {
        put32(4 * i, 0x10 + i);
    }
    w[0] = T0_PLAIN | WRAP(0, 0);
    g_assert_cmphex(sample2d(w, 1.125f, 0.5f), ==, 0x10);
    g_assert_cmphex(sample2d(w, -0.125f, 0.5f), ==, 0x13);
    w[0] = T0_PLAIN | WRAP(1, 0);
    g_assert_cmphex(sample2d(w, 1.125f, 0.5f), ==, 0x13);
    g_assert_cmphex(sample2d(w, -0.125f, 0.5f), ==, 0x10);
    g_assert_cmphex(sample2d(w, 1.375f, 0.5f), ==, 0x12);
    w[0] = T0_PLAIN | WRAP(2, 0);
    g_assert_cmphex(sample2d(w, 1.125f, 0.5f), ==, 0x13);
    g_assert_cmphex(sample2d(w, -0.125f, 0.5f), ==, 0x10);
}

static void test_bilinear(void)
{
    /* two texels, 0 and 200 in blue: halfway between their centres is 100; clamp keeps the edges */
    uint32_t w[4] = { T0_PLAIN | WRAP(2, 2) | 1u << 10 | 1u << 12, T1_POT(TEXFMT_BGRA8888, TEXLAYOUT_TWIDDLED, 1, 0),
                      BASE, 0 };

    memset(texmem, 0, SIZE);
    put32(0, 0);
    put32(4, 200);
    g_assert_cmphex(sample2d(w, 0.5f, 0.5f), ==, 100);
    g_assert_cmphex(sample2d(w, 0.375f, 0.5f), ==, 50);
    g_assert_cmphex(sample2d(w, 0.0f, 0.5f), ==, 0);
    g_assert_cmphex(sample2d(w, 1.0f, 0.5f), ==, 200);
}

static void test_mip_levels(void)
{
    /* 4x4, 2x2 and 1x1 levels one after the other; nearest mip filter */
    uint32_t w[4] = { (2u << 17) | (0x1fu << 21), T1_POT(TEXFMT_BGRA8888, TEXLAYOUT_TWIDDLED, 2, 2), BASE, 0 };
    USSESampleRequest req = { .dim = 2, .coord = { 0.5f, 0.5f }, .has_grad = true };

    memset(texmem, 0, SIZE);
    for (uint32_t i = 0; i < 16; i++) {
        put32(4 * i, 0x11);
    }
    for (uint32_t i = 0; i < 4; i++) {
        put32(64 + 4 * i, 0x22);
    }
    put32(80, 0x33);
    /* one texel per pixel: level 0 */
    req.grad[0] = 0.25f;
    req.grad[4] = 0.25f;
    g_assert_cmphex(sample_req(w, &req), ==, 0x11);
    /* two texels per pixel: lambda 1 */
    req.grad[0] = 0.5f;
    req.grad[4] = 0.5f;
    g_assert_cmphex(sample_req(w, &req), ==, 0x22);
    /* far beyond the chain: the last level */
    req.grad[0] = 8.0f;
    req.grad[4] = 8.0f;
    g_assert_cmphex(sample_req(w, &req), ==, 0x33);
    /* an explicit level replaces the gradients */
    req.lod_mode = 2;
    req.lod = 2.0f;
    req.grad[0] = req.grad[4] = 0.25f;
    g_assert_cmphex(sample_req(w, &req), ==, 0x33);
    /* a trilinear filter halfway between levels 0 and 1 */
    w[0] |= 1u << 9;
    req.lod = 0.5f;
    g_assert_cmphex(sample_req(w, &req), ==, (0x11 + 0x22 + 1) / 2);
}

static void test_cube_faces(void)
{
    /* six 1x1 faces packed one after the other (faces below one 16x16 tile are not 0x800 aligned) */
    uint32_t w[4] = { T0_PLAIN, T1_POT(TEXFMT_BGRA8888, TEXLAYOUT_CUBE, 0, 0), BASE, 0 };
    static const struct { float d[3]; uint32_t face; } cases[] = {
        { { 1, 0.1f, 0.2f }, 0 }, { { -1, 0.1f, 0.2f }, 1 }, { { 0.1f, 1, 0.2f }, 2 },
        { { 0.1f, -1, 0.2f }, 3 }, { { 0.1f, 0.2f, 1 }, 4 }, { { 0.1f, 0.2f, -1 }, 5 },
    };

    memset(texmem, 0, SIZE);
    for (uint32_t f = 0; f < 6; f++) {
        put32(4 * f, 0xa0 + f);
    }
    for (size_t i = 0; i < sizeof(cases) / sizeof(cases[0]); i++) {
        USSESampleRequest req = { .dim = 3 };

        memcpy(req.coord, cases[i].d, sizeof(req.coord));
        g_assert_cmphex(sample_req(w, &req), ==, 0xa0 + cases[i].face);
    }
}

static void test_etc1(void)
{
    /* individual mode, codeword 0 on both halves, every index 0 (+2): left half 0x88 + 2, right 0x44 + 2 */
    static const uint8_t block[8] = { 0x84, 0x84, 0x84, 0x00, 0, 0, 0, 0 };
    uint32_t out[16];

    sgx_tex_decode_etc1_block(block, out);
    for (uint32_t y = 0; y < 4; y++) {
        for (uint32_t x = 0; x < 4; x++) {
            uint32_t v = x < 2 ? 0x8a : 0x46;

            g_assert_cmphex(out[y * 4 + x], ==, 0xff000000 | v << 16 | v << 8 | v);
        }
    }
}

static void test_pvrtc_uniform(void)
{
    /* every block holds opaque red as colour a and modulation 0: the whole 8x8 texture is red */
    uint8_t src[32];
    uint32_t out[64];

    for (int b = 0; b < 4; b++) {
        uint32_t mod = 0, colour = (0x8000u | 31u << 10) | (0x8000u | 31u) << 16;

        memcpy(src + 8 * b, &mod, 4);
        memcpy(src + 8 * b + 4, &colour, 4);
    }
    sgx_tex_decode_pvrtc(src, 8, 8, false, out);
    for (int i = 0; i < 64; i++) {
        g_assert_cmphex(out[i], ==, 0xffff0000);
    }
    /* modulation 3 everywhere picks colour b: opaque blue */
    for (int b = 0; b < 4; b++) {
        uint32_t mod = 0xffffffffu;

        memcpy(src + 8 * b, &mod, 4);
    }
    sgx_tex_decode_pvrtc(src, 8, 8, false, out);
    for (int i = 0; i < 64; i++) {
        g_assert_cmphex(out[i], ==, 0xff0000ff);
    }
}

static void test_unmodelled(void)
{
    uint32_t w[4] = { T0_PLAIN, T1_POT(TEXFMT_PVRTCII4, TEXLAYOUT_TWIDDLED, 2, 2), BASE, 0 };
    SGXTexCache c;
    char err[96] = "";

    sgx_tex_cache_init(&c, &mem, SGX_CORE_535, NULL);
    g_assert_null(sgx_tex_get(&c, w, err, sizeof(err)));
    g_assert_nonnull(strstr(err, "pvrtc-ii"));
    /* a texture outside mapped memory fails cleanly */
    w[1] = T1_POT(TEXFMT_BGRA8888, TEXLAYOUT_TWIDDLED, 6, 6);
    w[2] = BASE + SIZE - 16;
    g_assert_null(sgx_tex_get(&c, w, err, sizeof(err)));
    g_assert_nonnull(strstr(err, "unmapped"));
    sgx_tex_cache_free(&c);
}

/* the first texel of a 4 x 4 bgra texture at BASE, decoded through a render cache backed by the store */
static uint32_t stored_texel(SGXTexStore *store, const SGXTexture **out)
{
    uint32_t w[4] = { T0_PLAIN, T1_POT(TEXFMT_BGRA8888, TEXLAYOUT_TWIDDLED, 2, 2), BASE, 0 };
    SGXTexCache c;
    char err[96] = "";
    const SGXTexture *t;
    uint32_t v;

    sgx_tex_cache_init(&c, &mem, SGX_CORE_535, store);
    t = sgx_tex_get(&c, w, err, sizeof(err));
    g_assert_nonnull(t);
    v = t->data[0][0][0];
    *out = t;
    sgx_tex_cache_free(&c);
    return v;
}

/* a later render reuses the decode of unchanged bytes and decodes again once the guest rewrote them */
static void test_store_reuse(void)
{
    SGXTexStore *store = sgx_tex_store_new(1u << 20);
    const SGXTexture *a, *b, *c;
    uint64_t hits, misses;

    memset(texmem, 0, 64);
    put32(0, 0xff112233);
    g_assert_cmphex(stored_texel(store, &a), ==, 0xff112233);
    g_assert_cmphex(stored_texel(store, &b), ==, 0xff112233);
    g_assert_true(a == b);
    put32(0, 0xff445566);
    g_assert_cmphex(stored_texel(store, &c), ==, 0xff445566);
    /* the gpu stage keeps textures on the device by serial: a hit keeps it, a rewrite gets a new one */
    g_assert_cmpuint(a->serial, !=, 0);
    g_assert_cmpuint(b->serial, ==, a->serial);
    g_assert_cmpuint(c->serial, !=, a->serial);
    sgx_tex_store_counts(store, &hits, &misses);
    g_assert_cmpuint(hits, ==, 1);
    g_assert_cmpuint(misses, ==, 2);
    sgx_tex_store_free(store);
}

/* over its limit the store drops released decodes but never one a running render holds */
static void test_store_evicts_unheld(void)
{
    SGXTexStore *store = sgx_tex_store_new(0);
    uint32_t w[4] = { T0_PLAIN, T1_POT(TEXFMT_BGRA8888, TEXLAYOUT_TWIDDLED, 2, 2), BASE, 0 };
    SGXTexCache c;
    char err[96] = "";
    const SGXTexture *t;
    uint64_t hits, misses;

    memset(texmem, 0, 64);
    put32(0, 0xff0000ff);
    sgx_tex_cache_init(&c, &mem, SGX_CORE_535, store);
    t = sgx_tex_get(&c, w, err, sizeof(err));
    g_assert_nonnull(t);
    /* held: still readable although the store is over its zero byte limit */
    g_assert_cmphex(t->data[0][0][0], ==, 0xff0000ff);
    sgx_tex_cache_free(&c);
    /* released and evicted, so the same bytes decode again */
    sgx_tex_cache_init(&c, &mem, SGX_CORE_535, store);
    g_assert_nonnull(sgx_tex_get(&c, w, err, sizeof(err)));
    sgx_tex_cache_free(&c);
    sgx_tex_store_counts(store, &hits, &misses);
    g_assert_cmpuint(hits, ==, 0);
    g_assert_cmpuint(misses, ==, 2);
    sgx_tex_store_free(store);
}

int main(int argc, char **argv)
{
    g_test_init(&argc, &argv, NULL);
    g_test_add_func("/sgx/tex/formats", test_formats);
    g_test_add_func("/sgx/tex/linear-stride", test_linear_stride);
    g_test_add_func("/sgx/tex/543-swizzles", test_543_swizzles);
    g_test_add_func("/sgx/tex/543-stride", test_543_stride);
    g_test_add_func("/sgx/tex/543-half-float", test_543_half_float);
    g_test_add_func("/sgx/tex/543-float-channels", test_543_float_channels);
    g_test_add_func("/sgx/tex/543-yuv", test_543_yuv);
    g_test_add_func("/sgx/tex/543-budget", test_543_budget);
    g_test_add_func("/sgx/tex/543-unmodelled", test_543_unmodelled);
    g_test_add_func("/sgx/tex/wrap", test_wrap);
    g_test_add_func("/sgx/tex/bilinear", test_bilinear);
    g_test_add_func("/sgx/tex/mip-levels", test_mip_levels);
    g_test_add_func("/sgx/tex/cube-faces", test_cube_faces);
    g_test_add_func("/sgx/tex/etc1", test_etc1);
    g_test_add_func("/sgx/tex/pvrtc-uniform", test_pvrtc_uniform);
    g_test_add_func("/sgx/tex/unmodelled", test_unmodelled);
    g_test_add_func("/sgx/tex/store-reuse", test_store_reuse);
    g_test_add_func("/sgx/tex/store-evicts-unheld", test_store_evicts_unheld);
    return g_test_run();
}
