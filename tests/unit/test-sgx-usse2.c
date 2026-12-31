/*
 * unit tests of the sgx543's usse2 interpreter. unless a test says otherwise the instruction words are copied from
 * shaders ios 7 ran on the emulated gpu (fourscore_tools.usse2 disassembles them)
 */
#include "qemu/osdep.h"
#include <math.h>
#include "../../hw/arm/s5l8930/sgx/usse-exec.h"

static USSEState st;

static uint32_t f2u(float f)
{
    uint32_t u;

    memcpy(&u, &f, sizeof(u));
    return u;
}

static float u2f(uint32_t u)
{
    float f;

    memcpy(&f, &u, sizeof(f));
    return f;
}

#define RUN(...) run((const uint64_t[]){ __VA_ARGS__ }, ARRAY_SIZE(((const uint64_t[]){ __VA_ARGS__ })))

/* appends a nop with the end flag, for words that do not end a program themselves */
static USSEStatus run(const uint64_t *words, uint32_t n)
{
    USSEProgram *p = g_new0(USSEProgram, 1);
    USSEStatus status;

    p->usse2 = true;
    p->phase1 = UINT32_MAX;
    p->count = n + 1;
    memcpy(p->insn, words, n * sizeof(*words));
    p->insn[n] = 0xf804014000000000ull;
    status = usse_run(&st, p);
    g_free(p);
    return status;
}

static void fresh(void)
{
    usse_state_init(&st);
}

/* builds a word from the fields of the disassembler's patterns, for forms no capture holds yet */
#define F(value, shift) ((uint64_t)(value) << (shift))

static uint32_t halves(float lo, float hi)
{
    return usse_f32_to_f16(lo, true) | (uint32_t)usse_f32_to_f16(hi, true) << 16;
}

/* a c10 colour in a register pair: four signed 10 bit channels on end */
static void set_c10(uint32_t reg[2], uint32_t x, uint32_t y, uint32_t z, uint32_t w)
{
    reg[0] = x | y << 10 | z << 20 | w << 30;
    reg[1] = w >> 2;
}

static void assert_c10(const uint32_t reg[2], uint32_t x, uint32_t y, uint32_t z, uint32_t w)
{
    g_assert_cmphex(reg[0], ==, x | y << 10 | z << 20 | w << 30);
    g_assert_cmphex(reg[1] & 0xff, ==, w >> 2);
}

/* coreanimation's vertex program: the position by a 4x4 matrix in sa, two colours from bytes to floats */
static void test_layer_vertex(void)
{
    fresh();
    /* clip = (x / 320 - 1, 1 - y / 568, 0, 1) */
    st.sa[18] = f2u(1.0f / 320);
    st.sa[15] = f2u(-1.0f / 568);
    st.sa[22] = f2u(-1.0f);
    st.sa[23] = f2u(1.0f);
    st.sa[8] = f2u(1.0f);  /* z and w of the last column are sa6.yz */
    st.pa[20] = 0x80ff4000;
    st.pa[24] = f2u(480.0f);
    st.pa[25] = f2u(142.0f);
    st.pa[26] = f2u(0.0f);
    st.pa[27] = f2u(1.0f);
    g_assert_cmpint(RUN(0x4080018ea2c70a02, 0x4080018ea2850a00), ==, USSE_OK);
    g_assert_cmpfloat_with_epsilon(u2f(st.pa[20]), 0.0f, 1e-6);
    g_assert_cmpfloat_with_epsilon(u2f(st.pa[21]), 64.0f / 255, 1e-6);
    g_assert_cmpfloat_with_epsilon(u2f(st.pa[22]), 1.0f, 1e-6);
    g_assert_cmpfloat_with_epsilon(u2f(st.pa[23]), 128.0f / 255, 1e-6);
    g_assert_cmpint(RUN(0xfa44070000000000, 0x38801d2183080280, 0x40c00dbcaf998c1a, 0x08a40f84cf44027c,
                        0x18b18f80cf451107, 0x18b18f80cf491105, 0x18b18181c00d110b, 0x18b18181c04ed143,
                        0xfb275000a0200000), ==, USSE_OK);
    g_assert_cmpfloat_with_epsilon(u2f(st.o[0]), 0.5f, 1e-6);
    g_assert_cmpfloat_with_epsilon(u2f(st.o[1]), 0.75f, 1e-6);
    g_assert_cmpfloat_with_epsilon(u2f(st.o[2]), 0.0f, 1e-6);
    g_assert_cmpfloat_with_epsilon(u2f(st.o[3]), 1.0f, 1e-6);
    /* the two iterations of the colour move step the registers by two */
    g_assert_cmpfloat_with_epsilon(u2f(st.o[5]), 64.0f / 255, 1e-6);
    g_assert_cmpfloat_with_epsilon(u2f(st.o[7]), 128.0f / 255, 1e-6);
    g_assert_cmpuint(st.emits, ==, 1);
    g_assert_cmpuint(st.last_emit_target, ==, 1);
}

/* vmad.f32 o4.xy = pa12 * sa26 + sa28: texture coordinates scaled and offset */
static void test_vmad2(void)
{
    fresh();
    st.pa[12] = f2u(0.5f);
    st.pa[13] = f2u(2.0f);
    st.sa[26] = f2u(4.0f);
    st.sa[27] = f2u(-3.0f);
    st.sa[28] = f2u(0.25f);
    st.sa[29] = f2u(10.0f);
    st.o[6] = 0x1234;
    g_assert_cmpint(RUN(0x00a09185f080634e), ==, USSE_OK);
    g_assert_cmpfloat(u2f(st.o[4]), ==, 2.25f);
    g_assert_cmpfloat(u2f(st.o[5]), ==, 4.0f);
    g_assert_cmphex(st.o[6], ==, 0x1234);
}

/* pck.u8.f16 and pck.f16.u8 over whole colours, both ending their program */
static void test_pack_colour(void)
{
    fresh();
    st.pa[0] = halves(1.0f, 0.5f);
    st.pa[1] = halves(-2.0f, 7.0f);
    g_assert_cmpint(RUN(0x40850a3da01d8000), ==, USSE_OK);
    g_assert_cmphex(st.o[0], ==, 0xff0080ff);

    fresh();
    st.pa[0] = 0xff008040;
    g_assert_cmpint(RUN(0x4085017da01d8000), ==, USSE_OK);
    g_assert_cmpfloat_with_epsilon(usse_f16_to_f32((uint16_t)st.o[0]), 64.0f / 255, 1e-3);
    g_assert_cmpfloat_with_epsilon(usse_f16_to_f32((uint16_t)(st.o[0] >> 16)), 128.0f / 255, 1e-3);
    g_assert_cmphex(st.o[1], ==, 0x3c000000);
}

/* a secondary program makes its constant colour opaque with the all ones constant */
static void test_pack_constant(void)
{
    fresh();
    st.pa[5] = 0x00112233;
    g_assert_cmpint(RUN(0x4087002260a01c03), ==, USSE_OK);
    g_assert_cmphex(st.pa[5] | st.sa[5], ==, 0xff112233);
}

/* the driver's f16 colour masks go through i0, which holds a float per channel: green only here */
static void test_f16_colour_mask(void)
{
    fresh();
    st.o[0] = halves(1.0f, 2.0f);
    st.o[1] = halves(3.0f, 4.0f);
    st.sa[0] = halves(5.0f, 6.0f);
    st.sa[1] = halves(7.0f, 8.0f);
    g_assert_cmpint(RUN(0x388004204ff00000, 0x38800420c2f00000, 0x3884042105000f00), ==, USSE_OK);
    g_assert_cmphex(st.o[0], ==, halves(1.0f, 6.0f));
    g_assert_cmphex(st.o[1], ==, halves(3.0f, 4.0f));
}

/* sop2m's mask is stored rotated: h11 is w, the highest byte, and h12 to h14 are x to z, x the lowest */
static void test_u8_colour_mask(void)
{
    static const struct { uint64_t word; uint32_t want; } cases[] = {
        { 0x90b40601f0000000, 0x11111111 }, { 0x90b40e01f0000000, 0xaa111111 },
        { 0x90b41601f0000000, 0x111111dd }, { 0x90b42601f0000000, 0x1111cc11 },
        { 0x90b44601f0000000, 0x11bb1111 }, { 0x90b47601f0000000, 0x11bbccdd },
    };

    for (size_t i = 0; i < ARRAY_SIZE(cases); i++) {
        fresh();
        st.o[0] = 0x11111111;
        st.sa[0] = 0xaabbccdd;
        g_assert_cmpint(RUN(cases[i].word), ==, USSE_OK);
        g_assert_cmphex(st.o[0], ==, cases[i].want);
    }
}

/* two words of a game's fragment shaders: one copies the tint's alpha into pa0, one multiplies only rgb */
static void test_partial_mask_of_a_game(void)
{
    fresh();
    st.pa[0] = 0x11223344;
    set_c10(&st.pa[2], 10, 20, 30, 255);
    g_assert_cmpint(RUN(0x91810802a0002100ull), ==, USSE_OK);
    g_assert_cmphex(st.pa[0], ==, 0xff223344);

    fresh();
    set_c10(&st.r[0], 1, 2, 3, 0x155);
    st.pa[3] = 0x44332211;
    set_c10(&st.sa[6], 255, 255, 255, 255);
    g_assert_cmpint(RUN(0x90807180b80001c6ull), ==, USSE_OK);
    assert_c10(&st.r[0], 0x11, 0x22, 0x33, 0x155);
}

/* coreanimation's crossfade: sop3 pa0 = mix(pa3, pa2, alpha of the c10 colour in pa0 and pa1), then over o0 */
static void test_crossfade(void)
{
    static const uint32_t alpha[3] = { 0, 255, 128 };
    static const uint32_t want[3] = { 0xff302010, 0xff908070, 0xff605040 };

    for (int i = 0; i < 3; i++) {
        fresh();
        set_c10(&st.pa[0], 255, 255, 255, alpha[i]);  /* red is 1.0, so taking alpha from it would show */
        st.pa[2] = 0xff908070;
        st.pa[3] = 0xff302010;
        st.o[0] = 0xffffffff;
        g_assert_cmpint(RUN(0x8980356ea0100182, 0x81848a1d90000000), ==, USSE_OK);
        for (int c = 0; c < 32; c += 8) {
            g_assert_cmpint(abs((int)(st.o[0] >> c & 0xff) - (int)(want[i] >> c & 0xff)), <=, 1);
        }
    }
}

/* clears: position copies under a repeat, with w (and z) the constant 1.0 */
static void test_clear_vertex(void)
{
    fresh();
    for (uint32_t i = 0; i < 5; i++) {
        st.pa[i] = 100 + i;
    }
    g_assert_cmpint(RUN(0x50812009a0000000, 0x5083000960600180, 0x50811009a0800180, 0xfb275000a0200000), ==, USSE_OK);
    g_assert_cmpuint(st.o[0], ==, 100);
    g_assert_cmpuint(st.o[2], ==, 102);
    g_assert_cmphex(st.o[3], ==, 0x3f800000);
    g_assert_cmpuint(st.o[4], ==, 103);
    g_assert_cmpuint(st.o[5], ==, 104);

    /* o2 and o3 = c3 repeated: a constant does not step */
    g_assert_cmpint(RUN(0x50811009a0000000, 0x5083100960400180), ==, USSE_OK);
    g_assert_cmphex(st.o[2], ==, 0x3f800000);
    g_assert_cmphex(st.o[3], ==, 0x3f800000);
}

/* the end of tile program: three register pairs reach the pixel back end */
static void test_end_of_tile(void)
{
    static const uint32_t want[6] = { 0x00110000, 0xe0000000, 0x1ff, 0, 0, 0x0046f27f };

    fresh();
    g_assert_cmpint(RUN(0xfa44070000000000, 0xfca0000000110000, 0xfca3800000200000, 0xfca00000004001ff,
                        0xfca0000000600000, 0xfca0000000800000, 0xfca0002000a6f27f, 0xfb24000001200082), ==, USSE_OK);
    g_assert_cmpuint(st.emit_word_count, ==, 6);
    for (int i = 0; i < 6; i++) {
        g_assert_cmphex(st.emit_words[i], ==, want[i]);
    }
}

/* an indexed operand has a 5 bit offset and counts pairs of registers. the word is or o0, pa[idx1+0], #0 */
static void test_indexed(void)
{
    fresh();
    st.idx[0] = 3;
    st.pa[3] = 3;
    st.pa[6] = 6;
    st.pa[6 + 17] = 23;
    g_assert_cmpint(RUN(0x5087000920002000), ==, USSE_OK);
    g_assert_cmpuint(st.o[0], ==, 6);
    /* offset 17, which usse would read as the second index register */
    g_assert_cmpint(RUN(0x5087000920002000 | F(17, 7)), ==, USSE_OK);
    g_assert_cmpuint(st.o[0], ==, 23);
    /* far out of the file */
    st.idx[0] = 0x7fffffff;
    g_assert_cmpint(RUN(0x5087000920002000), ==, USSE_ERR_REGISTER);
}

/* special registers nothing has explained fail instead of reading as zero: or index1, g20, #0 */
static void test_unknown_special(void)
{
    fresh();
    g_assert_cmpint(RUN(0x508b000a60202a00), ==, USSE_ERR_REGISTER);
    g_assert_cmphex(st.fault_word, ==, 0x508b000a60202a00);
}

/* hand built from here on */

#define VNMAD32(op, mask, dst, s1, s2) \
    (F(1, 59) | F(op, 12) | F(mask, 39) | F(1, 32) | F((dst) / 2, 22) | F(2, 30) | F((s1) / 2, 6) | F(2, 28) | \
     F((s2) / 2, 0) | F(4, 44) | F(0x688 & 0x7f, 15) | F(0x688 >> 7 & 3, 34) | F(0x688 >> 9 & 1, 50) | \
     F(0x688 >> 10 & 3, 53))

static void test_vnmad(void)
{
    /* on (1.5, 2.5) and b: mul, add, a minus the floor of b, min, max */
    static const struct { int op; float b[2], want[2]; } cases[] = {
        { 0, { 2.0f, -1.0f }, { 3.0f, -2.5f } }, { 1, { 2.5f, -1.0f }, { 4.0f, 1.5f } },
        { 2, { 1.75f, -2.5f }, { 0.5f, 5.5f } }, { 5, { 2.5f, -1.0f }, { 1.5f, -1.0f } },
        { 6, { 2.5f, -1.0f }, { 2.5f, 2.5f } },
    };

    for (size_t i = 0; i < ARRAY_SIZE(cases); i++) {
        fresh();
        st.pa[0] = f2u(1.5f);
        st.pa[1] = f2u(2.5f);
        st.pa[2] = f2u(cases[i].b[0]);
        st.pa[3] = f2u(cases[i].b[1]);
        g_assert_cmpint(RUN(VNMAD32(cases[i].op, 3, 0, 0, 2)), ==, USSE_OK);
        g_assert_cmpfloat(u2f(st.o[0]), ==, cases[i].want[0]);
        g_assert_cmpfloat(u2f(st.o[1]), ==, cases[i].want[1]);
    }
    /* dp4 reads all four channels whatever the mask */
    fresh();
    for (int i = 0; i < 4; i++) {
        st.pa[i] = f2u((float)(i + 1));
        st.pa[4 + i] = f2u(2.0f);
    }
    g_assert_cmpint(RUN(VNMAD32(7, 1, 0, 0, 4)), ==, USSE_OK);
    g_assert_cmpfloat(u2f(st.o[0]), ==, 20.0f);
}

/* the derivatives need the other lanes of the quad */
static void test_derivative(void)
{
    USSEProgram *p = g_new0(USSEProgram, 1);
    USSEState *q = g_new0(USSEState, 4), *lanes[4];
    uint32_t fault;

    p->usse2 = true;
    p->phase1 = UINT32_MAX;
    p->count = 3;
    p->insn[0] = VNMAD32(3, 1, 0, 0, 0);
    p->insn[1] = VNMAD32(4, 1, 2, 0, 0);
    p->insn[2] = 0xf804014000000000ull;
    for (uint32_t i = 0; i < 4; i++) {
        usse_state_init(&q[i]);
        lanes[i] = &q[i];
    }
    for (uint32_t i = 0; i < 4; i++) {
        memcpy(q[i].quad, lanes, sizeof(lanes));
        q[i].lane = i;
        q[i].pa[0] = f2u((float)(i & 1) * 3.0f + (float)(i >> 1) * 10.0f);
    }
    g_assert_cmpint(usse_run_quad(lanes, p, &fault), ==, USSE_OK);
    for (int i = 0; i < 4; i++) {
        g_assert_cmpfloat(u2f(q[i].o[0]), ==, 3.0f);
        g_assert_cmpfloat(u2f(q[i].o[2]), ==, 10.0f);
    }
    g_free(p);
    g_free(q);
}

/* vdp3 o0.x = pa0.xyz . i1.xyz, repeated once: the mask moves on to y and pa0 to pa4 */
static void test_vdp_repeat(void)
{
    uint64_t load = 0x40c00dbcaf998c1aull;  /* pck.f32.f32 i0.xyzw, pa24, pa26 */
    uint64_t vdp = F(3, 59) | F(0, 53) | F(1, 44) | F(1, 39) | F(1, 32) | F(2, 30) | F(0, 28) | F(4, 18) |
                   F(3, 15) | F(2, 12) | F(1, 9) | F(0, 6) | F(0, 0);

    fresh();
    for (int i = 0; i < 4; i++) {
        st.pa[24 + i] = f2u((float)(i + 1));
        st.pa[i] = f2u(1.0f);
        st.pa[4 + i] = f2u(2.0f);
    }
    g_assert_cmpint(RUN(load, vdp), ==, USSE_OK);
    g_assert_cmpfloat(u2f(st.o[0]), ==, 6.0f);
    g_assert_cmpfloat(u2f(st.o[1]), ==, 12.0f);
}

/* vmul o0.xy = pa0 * i0 with frcp i1 = i0.x: both read before either writes */
static void test_vdual(void)
{
    uint64_t load = 0x40c00dbcaf998c1aull;
    /* vec4, f32, first operation vmul into the unified register, sources i0 and pa0 (configuration 1), second
     * operation frcp of i1, written to i1 */
    uint64_t dual = F(2, 60) | F(1, 59) | F(4, 48) | F(3, 44) | F(1, 42) | F(4, 38) | F(0, 34) | F(1, 32) |
                    F(2, 30) | F(1, 28) | F(0, 21) | F(7, 18) | F(1, 16) | F(1, 12) | F(0, 10) | F(1, 7) | F(0, 0);

    fresh();
    for (int i = 0; i < 4; i++) {
        st.pa[24 + i] = f2u((float)(i + 2));
    }
    st.pa[0] = f2u(5.0f);
    st.pa[1] = f2u(7.0f);
    st.r[125] = f2u(4.0f);  /* i1.x */
    g_assert_cmpint(RUN(load, dual), ==, USSE_OK);
    g_assert_cmpfloat(u2f(st.o[0]), ==, 10.0f);
    g_assert_cmpfloat(u2f(st.o[1]), ==, 21.0f);
    g_assert_cmpfloat(u2f(st.r[125]), ==, 0.25f);
    /* the second operation has no form 0 */
    g_assert_cmpint(RUN(dual & ~F(7, 18)), ==, USSE_ERR_UNSUPPORTED);
}

static void test_vcomp(void)
{
    static const float want[4] = { 0.25f, 0.5f, 2.0f, 16.0f };

    for (uint64_t op = 0; op < 4; op++) {
        fresh();
        st.pa[3] = f2u(4.0f);
        /* o0.xy = op(pa2.y) */
        g_assert_cmpint(RUN(F(6, 59) | F(op, 41) | F(1, 35) | F(1, 32) | F(2, 30) | F(1, 7) | 3), ==, USSE_OK);
        g_assert_cmpfloat(u2f(st.o[0]), ==, want[op]);
        g_assert_cmpfloat(u2f(st.o[1]), ==, want[op]);
    }
}

/* vtst p1 = pa0.y < pa2.y, then a move under p1 and one under !p1 */
static void test_vtst(void)
{
    uint64_t cmp = F(9, 59) | F(1, 47) | F(1, 42) | F(1, 39) | F(1, 36) | F(1, 34) | F(2, 30) | F(2, 28) |
                   F(14, 14) | F(0, 7) | F(1, 0);
    uint64_t mov = 0x50810009a0000000ull;  /* or o0, pa0, #0 */

    fresh();
    st.pa[1] = f2u(1.0f);
    st.pa[3] = f2u(2.0f);
    st.pa[0] = 77;
    g_assert_cmpint(RUN(cmp, mov | F(2, 56), mov | F(6, 56) | F(4, 21)), ==, USSE_OK);
    g_assert_true(st.p[1]);
    g_assert_cmpuint(st.o[0], ==, 77);
    g_assert_cmpuint(st.o[4], ==, 0);
    /* with the operands' values swapped it fails */
    st.pa[1] = f2u(3.0f);
    g_assert_cmpint(RUN(cmp), ==, USSE_OK);
    g_assert_false(st.p[1]);
}

/* vmovc.f32 o0.xy = pa0 < 0 ? pa2 : pa4, per channel */
static void test_vmovc(void)
{
    uint64_t w = F(7, 59) | F(1, 54) | F(1, 46) | F(5, 40) | F(4, 35) | F(1, 34) | F(1, 32) | F(2, 30) | F(2, 28) |
                 F(3, 24) | F(0, 12) | F(1, 6) | F(2, 0);

    fresh();
    st.pa[0] = f2u(-1.0f);
    st.pa[1] = f2u(1.0f);
    st.pa[2] = 2;
    st.pa[3] = 3;
    st.pa[4] = 4;
    st.pa[5] = 5;
    g_assert_cmpint(RUN(w), ==, USSE_OK);
    g_assert_cmpuint(st.o[0], ==, 2);
    g_assert_cmpuint(st.o[1], ==, 5);
}

/* what the texture unit gives back and what it was asked */
static USSESampleRequest asked;

static bool fake_sample(void *opaque, const USSESampleRequest *req, uint32_t out[4], uint32_t *count)
{
    asked = *req;
    if (req->channels) {
        for (int i = 0; i < 4; i++) {
            out[i] = f2u(0.25f * (float)(i + 1));
        }
        *count = 4;
    } else {
        out[0] = 0x44332211;
        *count = 1;
    }
    return true;
}

static void test_sample(void)
{
    /* smp2d pa8, coordinate pa2 (f32), texture words sa4 */
    uint64_t w = F(0x1c, 59) | F(1, 42) | F(1, 39) | F(1, 34) | F(3, 30) | F(8, 21) | F(1, 14) | F(2, 7);
    USSEEnv env = { .sample = fake_sample };

    fresh();
    st.env = &env;
    st.pa[2] = f2u(0.5f);
    st.pa[3] = f2u(0.75f);
    for (uint32_t i = 0; i < 4; i++) {
        st.sa[4 + i] = 0x1000 + i;
    }
    g_assert_cmpint(RUN(w), ==, USSE_OK);
    g_assert_cmpfloat(asked.coord[0], ==, 0.5f);
    g_assert_cmpfloat(asked.coord[1], ==, 0.75f);
    g_assert_cmphex(asked.state[3], ==, 0x1003);
    g_assert_false(asked.channels);
    g_assert_cmphex(st.pa[8], ==, 0x44332211);
    /* as f16: four halves */
    g_assert_cmpint(RUN(w | F(2, 46)), ==, USSE_OK);
    g_assert_cmphex(st.pa[8], ==, halves(0.25f, 0.5f));
    g_assert_cmphex(st.pa[9], ==, halves(0.75f, 1.0f));
    /* gather is not modelled */
    g_assert_cmpint(RUN(w | F(1, 37)), ==, USSE_ERR_UNSUPPORTED);
}

static void test_kill(void)
{
    uint64_t w = F(0x1f, 59) | F(1, 56) | F(3, 52) | F(0, 41) | F(0xf, 28);

    fresh();
    g_assert_cmpint(RUN(w | F(1, 41)), ==, USSE_OK);
    g_assert_false(st.killed);
    g_assert_cmpint(RUN(w), ==, USSE_OK);
    g_assert_true(st.killed);
}

/* gl's discard: (p1) atst8 pa0, pa0, sa5. a false predicate kills, and so does the alpha test in sa5 */
static void test_discard(void)
{
    static const struct { uint32_t alpha_word; bool keep, killed; } cases[] = {
        { 0x0000e008, true, false }, { 0x0000e008, false, true },  /* always, as the driver sends it */
        { 0x80008008, true, false }, { 0xff008008, true, true },   /* greater than */
    };

    for (size_t i = 0; i < ARRAY_SIZE(cases); i++) {
        fresh();
        st.pa[0] = 0xc0112233;
        st.sa[5] = cases[i].alpha_word;
        st.p[1] = cases[i].keep;
        g_assert_cmpint(RUN(0xf9340426c0000280ull), ==, USSE_OK);
        g_assert_cmpint(st.killed, ==, cases[i].killed);
        g_assert_cmphex(st.pa[0], ==, 0xc0112233);
    }
}

/* a game's fragment shader: fpma pa0.c10 = pa7 * sa10.c10 + pa0 */
static void test_fpma(void)
{
    fresh();
    st.pa[0] = 0x01010101;
    st.pa[7] = 0x80c86432;
    set_c10(&st.sa[10], 255, 255, 255, 255);
    g_assert_cmpint(RUN(0xc8800806b80003caull), ==, USSE_OK);
    assert_c10(&st.pa[0], 51, 101, 201, 129);
}

/* pck.c10.c10 pa12.w = pa10.z: a copy names its source channels in order, so the first select is alpha's */
static void test_c10_copy(void)
{
    fresh();
    set_c10(&st.pa[10], 10, 20, 0x2aa, 40);
    set_c10(&st.pa[12], 1, 2, 3, 4);
    g_assert_cmpint(RUN(0x40810fe2a1800502ull), ==, USSE_OK);
    assert_c10(&st.pa[12], 1, 2, 3, 0x2aa);
}

/* a game's vertex shader: dot4 pa2.c10 = pa10.c10 . sa63.c10, into all four channels */
static void test_dot4(void)
{
    fresh();
    set_c10(&st.pa[10], 10, 20, 30, 40);
    set_c10(&st.sa[63], 255, 255, 255, 255);
    g_assert_cmpint(RUN(0xc1800602b840257full), ==, USSE_OK);
    assert_c10(&st.pa[2], 100, 100, 100, 100);
}

/* random words must fail cleanly: no crash, no endless loop, no access outside the state (run under asan) */
static void test_random_words(void)
{
    GRand *r = g_rand_new_with_seed(543);
    USSEProgram *p = g_new0(USSEProgram, 1);
    USSEEnv env = { .sample = fake_sample };

    p->usse2 = true;
    p->phase1 = UINT32_MAX;
    p->count = 32;
    for (int n = 0; n < 200000; n++) {
        for (uint32_t i = 0; i < p->count; i++) {
            p->insn[i] = (uint64_t)g_rand_int(r) << 32 | g_rand_int(r);
        }
        fresh();
        st.env = &env;
        st.idx[0] = g_rand_int(r);
        for (uint32_t i = 0; i < USSE_REGS; i++) {
            st.pa[i] = st.r[i] = st.sa[i] = 0x01010101 * i;
        }
        usse_run(&st, p);
        g_assert_cmpuint(st.emit_word_count, <=, USSE_EMIT_LOG);
    }
    g_free(p);
    g_rand_free(r);
}

int main(int argc, char **argv)
{
    g_test_init(&argc, &argv, NULL);
    g_test_add_func("/sgx/usse2/layer-vertex", test_layer_vertex);
    g_test_add_func("/sgx/usse2/vmad2", test_vmad2);
    g_test_add_func("/sgx/usse2/pack-constant", test_pack_constant);
    g_test_add_func("/sgx/usse2/pack-colour", test_pack_colour);
    g_test_add_func("/sgx/usse2/f16-colour-mask", test_f16_colour_mask);
    g_test_add_func("/sgx/usse2/u8-colour-mask", test_u8_colour_mask);
    g_test_add_func("/sgx/usse2/partial-mask-of-a-game", test_partial_mask_of_a_game);
    g_test_add_func("/sgx/usse2/crossfade", test_crossfade);
    g_test_add_func("/sgx/usse2/c10-copy", test_c10_copy);
    g_test_add_func("/sgx/usse2/discard", test_discard);
    g_test_add_func("/sgx/usse2/clear-vertex", test_clear_vertex);
    g_test_add_func("/sgx/usse2/end-of-tile", test_end_of_tile);
    g_test_add_func("/sgx/usse2/indexed", test_indexed);
    g_test_add_func("/sgx/usse2/unknown-special", test_unknown_special);
    g_test_add_func("/sgx/usse2/vnmad", test_vnmad);
    g_test_add_func("/sgx/usse2/derivative", test_derivative);
    g_test_add_func("/sgx/usse2/vdp-repeat", test_vdp_repeat);
    g_test_add_func("/sgx/usse2/vdual", test_vdual);
    g_test_add_func("/sgx/usse2/vcomp", test_vcomp);
    g_test_add_func("/sgx/usse2/vtst", test_vtst);
    g_test_add_func("/sgx/usse2/vmovc", test_vmovc);
    g_test_add_func("/sgx/usse2/sample", test_sample);
    g_test_add_func("/sgx/usse2/kill", test_kill);
    g_test_add_func("/sgx/usse2/fpma", test_fpma);
    g_test_add_func("/sgx/usse2/dot4", test_dot4);
    g_test_add_func("/sgx/usse2/random-words", test_random_words);
    return g_test_run();
}
