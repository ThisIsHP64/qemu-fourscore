/*
 * unit tests of the sgx535 usse interpreter. the instruction words are copied from a captured
 * coreanimation render (fourscore-tools sgx-disasm), so the tests pin what the guest really runs.
 */
#include "qemu/osdep.h"
#include <math.h>
#include "../../hw/arm/s5l8930/sgx/usse-exec.h"

static USSEProgram prog_of(const uint64_t *words, uint32_t n)
{
    USSEProgram p = { .count = n, .phase1 = UINT32_MAX };

    memcpy(p.insn, words, n * sizeof(*words));
    return p;
}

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

#define W(lo, hi) ((uint64_t)(lo) | (uint64_t)(hi) << 32)

/* program 0x94000170: mov o0, pa0 rpt=2; mov o2, c3 rpt=2; emit.t1 */
static void test_clip_vertex(void)
{
    static const uint64_t code[] = {
        W(0xa0000000, 0x28a11001), W(0x60400180, 0x28a31001), W(0xa0200000, 0xfb275000),
    };
    USSEProgram prog = prog_of(code, 3);
    USSEState st;

    usse_state_init(&st);
    st.pa[0] = f2u(12.0f);
    st.pa[1] = f2u(34.0f);
    g_assert_cmpint(usse_run(&st, &prog), ==, USSE_OK);
    g_assert_cmpfloat(u2f(st.o[0]), ==, 12.0f);
    g_assert_cmpfloat(u2f(st.o[1]), ==, 34.0f);
    g_assert_cmpfloat(u2f(st.o[2]), ==, 1.0f);
    g_assert_cmpfloat(u2f(st.o[3]), ==, 1.0f);  /* c3 does not step under the repeat */
    g_assert_cmpuint(st.emits, ==, 1);
    g_assert_cmpuint(st.last_emit_target, ==, 1);
}

/* program 0x94000590, the textured quad vertex shader, with the constants of render 349 */
static void test_quad_vertex(void)
{
    static const uint64_t code[] = {
        W(0xf0830b99, 0x00a01805), W(0x00010404, 0xfa100000), W(0xf0060388, 0x10a83205),
        W(0xf026048a, 0x38980e05), W(0xf006468e, 0x38820606), W(0xf0068892, 0x38820606),
        W(0xf046ca96, 0x38a20205), W(0xe0600080, 0x28831001), W(0xa0200000, 0xfb275000),
    };
    USSEProgram prog = prog_of(code, 9);
    USSEState st;

    usse_state_init(&st);
    /* matrix: x ndc = 2x/640 - 1, y ndc = 2y/960 - 1, z 0, w 1 (sa7 to sa22), texcoord scale 1 */
    st.sa[7] = f2u(0.003125f);
    st.sa[12] = f2u(0.00208333f);
    st.sa[19] = f2u(-1.0f);
    st.sa[20] = f2u(-1.0f);
    st.sa[22] = f2u(1.0f);
    st.sa[23] = st.sa[24] = f2u(1.0f);
    st.pa[12] = f2u(0.4375f);
    st.pa[13] = f2u(0.875f);
    st.pa[24] = f2u(284.0f);
    st.pa[25] = f2u(840.0f);
    st.pa[26] = f2u(0.0f);
    st.pa[27] = f2u(1.0f);
    g_assert_cmpint(usse_run(&st, &prog), ==, USSE_OK);
    g_assert_cmpfloat_with_epsilon(u2f(st.o[0]), -0.1125f, 1e-5);
    g_assert_cmpfloat_with_epsilon(u2f(st.o[1]), 0.75f, 1e-4);
    g_assert_cmpfloat(u2f(st.o[2]), ==, 0.0f);
    g_assert_cmpfloat(u2f(st.o[3]), ==, 1.0f);
    g_assert_cmpfloat(u2f(st.o[4]), ==, 0.4375f);
    g_assert_cmpfloat(u2f(st.o[5]), ==, 0.875f);
    g_assert_cmpuint(st.emits, ==, 1);
}

static void test_fragment_copy(void)
{
    static const uint64_t code[] = { W(0xa0000000, 0x28851001) };
    USSEProgram prog = prog_of(code, 1);
    USSEState st;

    usse_state_init(&st);
    st.pa[0] = 0x11223344;
    st.o[0] = 0xffffffff;
    g_assert_cmpint(usse_run(&st, &prog), ==, USSE_OK);
    g_assert_cmphex(st.o[0], ==, 0x11223344);
}

/* sop2 o0, pa0, o0 with c1 = one, c2 = 1 - s1a: premultiplied source over */
static void test_fragment_blend(void)
{
    static const uint64_t code[] = { W(0x90000000, 0x81848a1d) };
    USSEProgram prog = prog_of(code, 1);
    USSEState st;

    usse_state_init(&st);
    st.pa[0] = 0xff102030;  /* opaque source replaces the destination */
    st.o[0] = 0xff404040;
    g_assert_cmpint(usse_run(&st, &prog), ==, USSE_OK);
    g_assert_cmphex(st.o[0], ==, 0xff102030);

    st.pa[0] = 0x00000000;  /* transparent source keeps it */
    st.o[0] = 0xff404040;
    g_assert_cmpint(usse_run(&st, &prog), ==, USSE_OK);
    g_assert_cmphex(st.o[0], ==, 0xff404040);

    st.pa[0] = 0x80400000;  /* half alpha, premultiplied red 0x40 over 0x40: 0x40 + 0x40 * 127 / 255 */
    st.o[0] = 0xff404040;
    g_assert_cmpint(usse_run(&st, &prog), ==, USSE_OK);
    g_assert_cmphex(st.o[0] & 0xff000000, ==, 0xff000000);
    g_assert_cmphex((st.o[0] >> 16) & 0xff, ==, 0x40 + (0x40 * 127) / 255);
    g_assert_cmphex(st.o[0] & 0xff, ==, 0x00 + (0x40 * 127) / 255);
}

/* sop3 pa0, pa2, pa64, pa65 then the blend: modulate the texel (pa2, u8) by the iterated colour (pa0, pa1 as c10) */
static void test_fragment_modulate(void)
{
    static const uint64_t code[] = { W(0xa000a041, 0x88801506), W(0x90000000, 0x81848a1d) };
    USSEProgram prog = prog_of(code, 2);
    USSEState st;

    usse_state_init(&st);
    st.pa[0] = 255 | 128 << 10 | 0 << 20;  /* colour r 1.0, g 0.5, b 0 */
    st.pa[1] = 255;                          /* alpha 1.0 */
    st.pa[2] = 0xff808080;                   /* opaque grey texel */
    st.o[0] = 0xff000000;
    g_assert_cmpint(usse_run(&st, &prog), ==, USSE_OK);
    g_assert_cmphex(st.o[0] & 0xff000000, ==, 0xff000000);
    g_assert_cmpuint((st.o[0] >> 0) & 0xff, ==, (255 * 128) / 255);  /* channel 0 */
    g_assert_cmpuint((st.o[0] >> 8) & 0xff, ==, (128 * 128) / 255);  /* channel 1 */
    g_assert_cmpuint((st.o[0] >> 16) & 0xff, ==, 0);
}

/*
 * the text label shader of the home screen icons: two pck.u8.u8 build (l, l, l, a) out of a two channel texel
 * (byte 0 luminance, byte 1 alpha), then the colour modulate and the blend
 */
static void test_label_two_channel(void)
{
    static const uint64_t code[] = {
        W(0xa0000102, 0x40801018), W(0xa0004102, 0x40801024), W(0xa0002041, 0x88801502), W(0x90000000, 0x81848a1d),
    };
    USSEProgram prog = prog_of(code, 4);
    USSEState st;

    usse_state_init(&st);
    st.pa[0] = 255 | 255 << 10 | 255 << 20;  /* white, opaque */
    st.pa[1] = 255;
    st.pa[2] = 0xcc80;                       /* luminance 0x80, alpha 0xcc */
    st.o[0] = 0xff000000;
    g_assert_cmpint(usse_run(&st, &prog), ==, USSE_OK);
    g_assert_cmphex(st.r[0], ==, 0xcc808080);
    /* source over: rgb = 0x80 + 0 * (1 - a), alpha = 0xcc + 0xff * (1 - 0xcc / 255) */
    g_assert_cmphex(st.o[0], ==, 0xff808080);
}

/* program 0x94003b80 of a text label draw: mov o0, pa[idx1+0]; the index register is zero when a program starts */
static void test_indexed_source(void)
{
    static const uint64_t code[] = { W(0x20002000, 0x28871001) };
    USSEProgram prog = prog_of(code, 1);
    USSEState st;

    usse_state_init(&st);
    st.pa[0] = 0x1111;
    st.pa[3] = 0x3333;
    g_assert_cmpint(usse_run(&st, &prog), ==, USSE_OK);
    g_assert_cmphex(st.o[0], ==, 0x1111);
    usse_state_init(&st);
    st.idx[0] = 3;
    st.pa[0] = 0x1111;
    st.pa[3] = 0x3333;
    g_assert_cmpint(usse_run(&st, &prog), ==, USSE_OK);
    g_assert_cmphex(st.o[0], ==, 0x3333);
}

/*
 * sopwm o0, pa0, pa0 [end mask=6 cop=max aop=max] with zero factors: max ignores the factors, so the masked
 * bytes take pa0's and the rest keep the destination's. this is the driver's colour mask epilogue, which
 * keeps the colour on hardware (STATE.md "Blending and the color mask are shader code")
 */
static void test_sopwm_mask(void)
{
    static const uint64_t code[] = { W(0xa0000000, 0x90b46601) };
    USSEProgram prog = prog_of(code, 1);
    USSEState st;

    usse_state_init(&st);
    st.pa[0] = 0x12345678;
    st.o[0] = 0xffffffff;
    g_assert_cmpint(usse_run(&st, &prog), ==, USSE_OK);
    g_assert_cmphex(st.o[0], ==, 0xff3456ff);
}


/* nop [end], appended after forms that have no end bit of their own */
#define NOP_END W(0x00000000, 0xf8040140)

/* movc.ltz.u8 r3, r0, r1, r2: per signed byte (hwt_p2: 0x00ff8001 takes bytes 1 and 2 from s1) */
static void test_movc_u8(void)
{
    static const uint64_t code[] = { W(0x00600082, 0x28640100) };
    USSEProgram prog = prog_of(code, 1);
    USSEState st;

    usse_state_init(&st);
    st.r[0] = 0x00ff8001;
    st.r[1] = 0x11111111;
    st.r[2] = 0x22222222;
    g_assert_cmpint(usse_run(&st, &prog), ==, USSE_OK);
    g_assert_cmphex(st.r[3], ==, 0x22111122);
}

/*
 * the transition renders' pck.c10.c10 i0, pa0, pa1 [dmask=15]: a whole colour, rgb from src1 and alpha from
 * src2's channel 0, kept in full by the 40 bit internal register (the es2 lowp probe, glprobe case 35)
 */
static void test_pck_c10(void)
{
    static const uint64_t code[] = { W(0xa0040001, 0x40881fff), NOP_END };
    USSEProgram prog = prog_of(code, 2);
    USSEState st;

    usse_state_init(&st);
    st.pa[0] = 0x0ff | 0x80 << 10 | 0x10 << 20;
    st.pa[1] = 0x040;
    g_assert_cmpint(usse_run(&st, &prog), ==, USSE_OK);
    g_assert_cmphex(st.r[124] & 0x3fffffff, ==, 0x0ff | 0x80 << 10 | 0x10 << 20);
    g_assert_cmpint(st.c10_alpha[0], ==, 0x040);
}

/*
 * glprobe case 35's lowp `v.wzyx * b.yxwz * 0.5 + c.zwxy`: four fmads into f32, two packs into i0's four
 * channels, c and 0.5 packed into i1 and i2 as colours, then `fpma o0, i1, i0, i2` adds its src0. the
 * registers are the capture's; the guest's readback wants (ff, af, 10, 60) as rgba
 */
static void test_lowp_mad_program(void)
{
    static const uint64_t code[] = {
        W(0xd010c5b0, 0x00c1100c), W(0xd0108630, 0x00c1100d), W(0xd0304530, 0x00c1100e),
        W(0xd01004b0, 0x00c1180e), W(0x40040000, 0x40881ddb), W(0xa0040080, 0x40c81de7),
        W(0xf0240407, 0x40881fff), W(0xf0440286, 0x40881fff), W(0xf01f6042, 0xc8870801),
    };
    static const uint32_t sa[] = { 0x08020080, 0x00000080, 0x00010040, 0x02020000,
                                   0x3f008081, 0x3f008081, 0x40000000, 0x3f008081 };
    USSEProgram prog = prog_of(code, 9);
    USSEState st;

    usse_state_init(&st);
    st.pa[0] = 0x34003800;
    st.pa[1] = 0x3c003a00;
    memcpy(&st.sa[5], sa, sizeof(sa));
    g_assert_cmpint(usse_run(&st, &prog), ==, USSE_OK);
    g_assert_cmphex(st.o[0], ==, 0x60ffb010);
}

/*
 * glprobe case 38's `vec4(clamp(v.xyz, u.x, u.y), min(max(v.w, u.z), u.w))`: hw 3 is a two source min / max
 * on the 535 (h9 set max), src0 unread. u is (0.3, 0.6, 0.1, 0.9) laid out x z y w from sa5
 */
static void test_minmax_clamp_program(void)
{
    static const uint64_t code[] = {
        W(0xe00002c0, 0x18c01200), W(0xe02002c1, 0x18c01200), W(0xe04002c2, 0x18c01200),
        W(0x01010001, 0xfa100000), W(0xc0000380, 0x18a02000), W(0x00040080, 0x40801c19),
        W(0xe0000343, 0x18c01202), W(0xe0000400, 0x18801002), W(0x20040100, 0x40841c25),
    };
    USSEProgram prog = prog_of(code, 9);
    USSEState st;

    usse_state_init(&st);
    st.pa[0] = 0x34003800;
    st.pa[1] = 0x3c003a00;
    st.sa[5] = f2u(0.3f);
    st.sa[6] = f2u(0.1f);
    st.sa[7] = f2u(0.6f);
    st.sa[8] = f2u(0.9f);
    g_assert_cmpint(usse_run(&st, &prog), ==, USSE_OK);
    g_assert_cmphex(st.o[0], ==, 0xe5804d99);  /* bgra (0.6, 0.3, 0.5, 0.9) */
}

/* glprobe case 21's vertex constants task clamps gl_PointSize 8 to the 511 limit: `fmin pa7, pa8.lo, pa7.lo` */
static void test_minmax_point_size(void)
{
    static const uint64_t code[] = { W(0xa0e0284e, 0x18c41002) };
    USSEProgram prog = prog_of(code, 1);
    USSEState st;

    usse_state_init(&st);
    st.pa[7] = 0x00004800;
    st.pa[8] = 0x00005ffc;
    g_assert_true(usse_insn_is_end(code[0]));
    g_assert_cmpint(usse_run(&st, &prog), ==, USSE_OK);
    g_assert_cmphex(st.pa[7], ==, f2u(8.0f));
}

/* glprobe case 39's secondary for `1.0 - b`: `fmad pa13, pa5 [h7], c52, c52 [rcnt rpt=4]`, h7 negates src0 */
static void test_fmad_negate_src0(void)
{
    static const uint64_t code[] = { W(0x51a15a34, 0x00a33086), NOP_END };
    USSEProgram prog = prog_of(code, 2);
    USSEState st;

    usse_state_init(&st);
    st.pa[5] = f2u(0.5f);
    st.pa[6] = f2u(0.25f);
    st.pa[7] = f2u(0.75f);
    st.pa[8] = f2u(0.5f);
    g_assert_cmpint(usse_run(&st, &prog), ==, USSE_OK);
    g_assert_cmpfloat(u2f(st.pa[13]), ==, 0.5f);
    g_assert_cmpfloat(u2f(st.pa[14]), ==, 0.75f);
    g_assert_cmpfloat(u2f(st.pa[15]), ==, 0.25f);
    g_assert_cmpfloat(u2f(st.pa[16]), ==, 0.5f);
}

/*
 * subway surfers' fog (vertex program 0x94000710, glprobe case 45): efo pa0, -pa5, sa32, sa33 then
 * fmad pa0, r125, sa35, -c48. on the 535 h7 is src0's negate, not a src2 bank extension: a0 = end - w goes to
 * pa0 and i1 = start - w is scaled into the fog factor
 */
static void test_efo_negate_src0(void)
{
    static const uint64_t efo = W(0xf0015021, 0x38a30686), fmad = W(0xd01f51b0, 0x0081180a);
    const uint64_t one[] = { efo, NOP_END }, two[] = { efo, fmad, NOP_END };
    USSEProgram p1 = prog_of(one, 2), p2 = prog_of(two, 3);
    USSEState st;

    for (int k = 0; k < 2; k++) {
        usse_state_init(&st);
        st.pa[5] = f2u(450.0f);
        st.sa[32] = f2u(1000.0f);
        st.sa[33] = f2u(700.0f);
        st.sa[35] = f2u(1.0f / 500.0f);
        g_assert_cmpint(usse_run(&st, k ? &p2 : &p1), ==, USSE_OK);
        g_assert_cmpfloat_with_epsilon(u2f(st.pa[0]), k ? 0.5f : 550.0f, 1e-5f);
    }
}

/*
 * a denormal intermediate flushes to zero like the gpu path's: efo r10, -pa16, |pa14|, |r13| [a0rneg] has
 * m0 = |pa14| * -pa16 = -2.4e-42, so r10 = 0 - m1 = 0x0369f273, where keeping m0 would give 0x0369f23d. the
 * caller's host float mode is left as it was
 */
static void test_efo_denormal_intermediate(void)
{
    static const uint64_t code[] = { W(0x8144070d, 0x3de42ad4), NOP_END };
    USSEProgram prog = prog_of(code, 2);
    USSEState st;
    volatile float tiny = 1e-30f;

    usse_state_init(&st);
    st.p[0] = true;
    st.pa[16] = 0x14902fba;
    st.pa[14] = 0x2540cd19;
    st.r[13] = 0x2e4faf1f;
    g_assert_cmpint(usse_run(&st, &prog), ==, USSE_OK);
    g_assert_cmphex(st.r[10], ==, 0x0369f273);
    /* a host denormal still survives outside the interpreter */
    g_assert_cmpfloat(tiny * 1e-10f, !=, 0.0f);
}

/* without the scale bit a c10 to c10 pack stays per channel: case 39 broadcasts c.a with pck.c10.c10 pa7, pa5, pa5 */
static void test_pck_c10_broadcast(void)
{
    static const uint64_t code[] = { W(0xa0e00285, 0x40841ffe) };
    USSEProgram prog = prog_of(code, 1);
    USSEState st;

    usse_state_init(&st);
    st.pa[5] = 0x000000bf;
    g_assert_cmpint(usse_run(&st, &prog), ==, USSE_OK);
    g_assert_cmphex(st.pa[7] & 0x3fffffff, ==, 0x0bf2fcbf);
}

/* an alpha only sopwm into a 32 bit c10 register lands in channel 0, where alpha is read (case 39's
 * `v.a * b.a - c.a`: sopwm pa0, pa0, sa6 [mask=8] with pa0 = 0.5 and sa6 = 0.75) */
static void test_sopwm_alpha_channel0(void)
{
    static const uint64_t code[] = { W(0xb8002046, 0x91908a02), NOP_END };
    USSEProgram prog = prog_of(code, 2);
    USSEState st;

    usse_state_init(&st);
    st.pa[0] = 0x3f008080;
    st.sa[6] = 0x000000bf;
    g_assert_cmpint(usse_run(&st, &prog), ==, USSE_OK);
    g_assert_cmphex(st.pa[0] & 0x3ff, ==, (uint32_t)(0x80 - 0xbf) & 0x3ff);
    g_assert_cmphex(st.pa[0] & 0x3ffffc00, ==, 0x3f008080 & 0x3ffffc00);
}

/* glprobe case 41's lowp products t = v.wzyx * b.yxwz into i0; strips differ only in their b registers (src1) */
#define CASE41_PRODUCTS(b0, b1, b2, b3) \
    W(0xd010c530 + (b0), 0x00c1100c), W(0xd01085b0 + (b1), 0x00c1100d), W(0xd03044b0 + (b2), 0x00c1100e), \
    W(0xd0100430 + (b3), 0x00c1180e), W(0x40040000, 0x40881ddb), W(0xa0040080, 0x40c81de7)

static void case41_inputs(USSEState *st, const uint32_t *sa, int n)
{
    usse_state_init(st);
    st->pa[0] = 0x34003800;
    st->pa[1] = 0x3c003a00;
    memcpy(&st->sa[5], sa, n * sizeof(*sa));
}

/* `t * 0.5 + c.aaaa`: fpma o0, pa0(c.a), i0(t), i1(0.5) with c0 = s0a (h21); fpma is c1 * c2 + c0 */
static void test_fpma_alpha_select(void)
{
    static const uint64_t code[] = {
        CASE41_PRODUCTS(0, 0, 0, 0), W(0xf0240307, 0x40881fff), W(0xe0000280, 0x28811002),
        W(0xf0102041, 0xc8a70805),
    };
    static const uint32_t sa[] = { 0x000000bf, 0x08020080, 0x00000080, 0x3f3fbfc0, 0x3f008081, 0x3e808081,
                                   0x3f008081 };
    USSEProgram prog = prog_of(code, 9);
    USSEState st;

    case41_inputs(&st, sa, 7);
    g_assert_cmpint(usse_run(&st, &prog), ==, USSE_OK);
    g_assert_cmphex(st.o[0], ==, 0xefdfefcf);
}

/* `t * 0.5 + (1.0 - c)`: fpma o0, i1(c), i0(t), i2(0.5) with the c0 and a0 complements (h10, h6) */
static void test_fpma_complement(void)
{
    static const uint64_t code[] = {
        CASE41_PRODUCTS(0x80, 0x80, 0x80, 0x80), W(0xf0240388, 0x40881fff), W(0xf0440286, 0x40881fff),
        W(0xf01f6042, 0xc8870c41),
    };
    static const uint32_t sa[] = { 0x08020080, 0x00000080, 0x04020020, 0x000000bf, 0x3f3fbfc0, 0x3f008081,
                                   0x3e808081, 0x3f008081 };
    USSEProgram prog = prog_of(code, 9);
    USSEState st;

    case41_inputs(&st, sa, 8);
    g_assert_cmpint(usse_run(&st, &prog), ==, USSE_OK);
    g_assert_cmphex(st.o[0], ==, 0x70dfafef);
}

/*
 * the driver's assembler lowers a per channel 8 bit add to `ima8 r0, r1, #1, r3` (selects zero) and a
 * subtract to `ima8 r0, -r3, #1, r1` (h3), h11 saturating: ima8 multiplies integers and the immediate reaches
 * every channel. r1 is bgra (c0, 80, f0, 10), r3 (50, 40, 30, 20)
 */
static uint32_t run_ima8(uint32_t hi, uint32_t lo)
{
    const uint64_t code[] = { W(lo, hi), NOP_END };
    USSEProgram prog = prog_of(code, 2);
    USSEState st;

    usse_state_init(&st);
    st.r[1] = 0x10f080c0;
    st.r[3] = 0x20304050;
    g_assert_cmpint(usse_run(&st, &prog), ==, USSE_OK);
    return st.r[0];
}

static void test_ima8_add(void)
{
    g_assert_cmphex(run_ima8(0x98020000, 0x80004083), ==, 0x3020c010);  /* wraps */
    g_assert_cmphex(run_ima8(0x98020800, 0x80004083), ==, 0x30ffc0ff);  /* h11 clamps */
}

static void test_ima8_sub(void)
{
    g_assert_cmphex(run_ima8(0x98020008, 0x8000c081), ==, 0xf0c04070);  /* wraps */
    g_assert_cmphex(run_ima8(0x98020808, 0x8000c081), ==, 0x00c04070);  /* h11 clamps */
}

/*
 * `ima8 r0, r1, r2, r3`, the cleanroom word with zero selects: a register multiplier, the form the driver never
 * emits, so this pins the chosen c0 * c1 + c2 order (it also prints the unverified order note)
 */
static void test_ima8_register_multiplier(void)
{
    static const uint64_t code[] = { W(0x00004103, 0x98000000), NOP_END };
    USSEProgram prog = prog_of(code, 2);
    USSEState st;

    usse_state_init(&st);
    st.r[1] = 0x05040302;
    st.r[2] = 0x281e140a;
    st.r[3] = 0x01010101;
    g_assert_cmpint(usse_run(&st, &prog), ==, USSE_OK);
    g_assert_cmphex(st.r[0], ==, 0xc9793d15);
}

/* `(1.0 - t) * 0.5 + c`: sopwm i0, i1(0.5), i0(t) [c1 = 1 - s2] writes the internal register through h19 */
static void test_sopwm_internal_dst(void)
{
    static const uint64_t code[] = {
        CASE41_PRODUCTS(0x80, 0x80, 0x80, 0x80), W(0xf0240286, 0x40881fff), W(0xf80020c0, 0x918b7983),
        W(0xf0240388, 0x40881fff), W(0xf0002041, 0x9187f801),
    };
    static const uint32_t sa[] = { 0x08020080, 0x00000080, 0x04020020, 0x000000bf, 0x3f3fbfc0, 0x3f008081,
                                   0x3e808081, 0x3f008081 };
    USSEProgram prog = prog_of(code, 10);
    USSEState st;

    case41_inputs(&st, sa, 8);
    g_assert_cmpint(usse_run(&st, &prog), ==, USSE_OK);
    g_assert_cmphex(st.o[0] & 0x00ffffff, ==, 0x9fcf8f);
}

/* v = (0.5, 0.25, 0.75, 1), b = (0.5, 2, 0.5, 0.5), c = (0, 0.25, 0.125, 0.5) as f16 pairs, glprobe case 35 */
static void half_inputs(USSEState *st)
{
    usse_state_init(st);
    st->pa[0] = 0x34003800;
    st->pa[1] = 0x3c003a00;
    st->sa[5] = 0x40003800;
    st->sa[6] = 0x38003800;
    st->sa[7] = 0x34000000;
    st->sa[8] = 0x38003000;
}

/* fmad16 pa0, pa0, sa5, sa7 [rcnt rpt=2]: the vec4 `v * b + c` covers two registers through the moe steps */
static void test_fmad16_rcnt(void)
{
    static const uint64_t code[] = { W(0xf0000287, 0x30a01006), NOP_END };
    USSEProgram prog = prog_of(code, 2);
    USSEState st;

    half_inputs(&st);
    g_assert_cmpint(usse_run(&st, &prog), ==, USSE_OK);
    g_assert_cmphex(st.pa[0], ==, 0x3a003400);  /* (0.25, 0.75) */
    g_assert_cmphex(st.pa[1], ==, 0x3c003800);  /* (0.5, 1) */
}

/* the same word with h7, the compiler's `-v * b + c`: h7 negates src0 */
static void test_fmad16_negate(void)
{
    static const uint64_t code[] = { W(0xf0000287, 0x30a01086), NOP_END };
    USSEProgram prog = prog_of(code, 2);
    USSEState st;

    half_inputs(&st);
    g_assert_cmpint(usse_run(&st, &prog), ==, USSE_OK);
    g_assert_cmphex(st.pa[0], ==, 0xb400b400);  /* (-0.25, -0.25) */
    g_assert_cmphex(st.pa[1], ==, 0x0000b400);  /* (-0.25, 0) */
}

/* fmad16 o0, pa0, c45, sa9 with only h12 (mask 1): one register, o1 untouched */
static void test_fmad16_mask(void)
{
    static const uint64_t code[] = { W(0x70001689, 0x30821005), NOP_END };
    USSEProgram prog = prog_of(code, 2);
    USSEState st;

    usse_state_init(&st);
    st.pa[0] = 0x3a003400;
    st.sa[9] = 0x38003800;
    st.o[1] = 0x12345678;
    g_assert_cmpint(usse_run(&st, &prog), ==, USSE_OK);
    g_assert_cmphex(st.o[0], ==, 0x3d003a00);  /* (0.75, 1.25) */
    g_assert_cmphex(st.o[1], ==, 0x12345678);
}

/* a pixel secondary that is one fmad16 with h18 and zeros after it: h18 ends an fmad16 on the 535 */
static void test_fmad16_end(void)
{
    static const uint64_t code[] = { W(0x90a1c2b0, 0x30a51006) };
    USSEProgram prog = prog_of(code, 1);
    USSEState st;

    usse_state_init(&st);
    st.pa[5] = 0x38003800;
    st.pa[6] = 0x38003800;
    st.pa[7] = 0x40003800;
    st.pa[8] = 0x34003000;
    g_assert_true(usse_insn_is_end(code[0]));
    g_assert_cmpint(usse_run(&st, &prog), ==, USSE_OK);
    g_assert_cmphex(st.pa[5], ==, 0x3c003400);  /* (0.25, 1) */
    g_assert_cmphex(st.pa[6], ==, 0x30002c00);  /* (0.0625, 0.125) */
}

/* pck.f16.f32 r1, r0, #0 [dmask=3] truncates (hwt_p4: 1 + 3 * 2^-12 gives 1.0) */
static void test_pck_f16_truncates(void)
{
    static const uint64_t code[] = { W(0x20200000, 0x40011d4c), NOP_END };
    USSEProgram prog = prog_of(code, 2);
    USSEState st;

    usse_state_init(&st);
    st.r[0] = f2u(1.0f + 3.0f / 4096.0f);
    st.r[1] = 0xdead0000;
    g_assert_cmpint(usse_run(&st, &prog), ==, USSE_OK);
    g_assert_cmphex(st.r[1], ==, 0xdead3c00);
}

/* frcp r4, r0 and fsin r4, r0 (quarter turns) */
static void test_scalar(void)
{
    static const uint64_t rcp[] = { W(0x00800000, 0x08240000) };
    static const uint64_t sin[] = { W(0x00800000, 0x08250200) };
    USSEProgram prog = prog_of(rcp, 1);
    USSEState st;

    usse_state_init(&st);
    st.r[0] = f2u(4.0f);
    g_assert_cmpint(usse_run(&st, &prog), ==, USSE_OK);
    g_assert_cmpfloat(u2f(st.r[4]), ==, 0.25f);
    prog = prog_of(sin, 1);
    st.r[0] = f2u(1.0f);
    g_assert_cmpint(usse_run(&st, &prog), ==, USSE_OK);
    g_assert_cmpfloat(fabsf(u2f(st.r[4]) - 1.0f), <, 1e-6f);
}

/*
 * hw 3 with h9 is max(src1, src2) on the 535 and src0 is not read (glprobe case 38); the 545's three source
 * reading (hwt_p4: min(max(s0, s1), s2)) would give 3 here
 */
static void test_fminmax(void)
{
    static const uint64_t code[] = { W(0x00800082, 0x18040200) };
    USSEProgram prog = prog_of(code, 1);
    USSEState st;

    usse_state_init(&st);
    st.r[0] = f2u(3.0f);
    st.r[1] = f2u(1.0f);
    st.r[2] = f2u(5.0f);
    g_assert_cmpint(usse_run(&st, &prog), ==, USSE_OK);
    g_assert_cmpfloat(u2f(st.r[4]), ==, 5.0f);
}

/* test.fsub.lt p0, r0, r1 then (p0) mov r2, r3 [end] */
static void test_test_predicate(void)
{
    static const uint64_t code[] = { W(0x00038001, 0x48081781), W(0x20400180, 0x29250000) };
    USSEProgram prog = prog_of(code, 2);
    USSEState st;

    usse_state_init(&st);
    st.r[0] = f2u(1.0f);
    st.r[1] = f2u(2.0f);
    st.r[2] = 7;
    st.r[3] = 9;
    g_assert_cmpint(usse_run(&st, &prog), ==, USSE_OK);
    g_assert_true(st.p[0]);
    g_assert_cmpuint(st.r[2], ==, 9);
    st.r[0] = f2u(2.0f);
    st.r[2] = 7;
    g_assert_cmpint(usse_run(&st, &prog), ==, USSE_OK);
    g_assert_false(st.p[0]);
    g_assert_cmpuint(st.r[2], ==, 7);
}

/* a do while loop: fmad r0, r0, c52, c52; test.fsub.lt p0, r0, r1; (p0) br #-2; mov r2, r0 [end] */
static void test_branch_loop(void)
{
    static const uint64_t code[] = {
        W(0x50001a34, 0x00030000),
        W(0x00038001, 0x48081781),
        W(0x0003fffe, 0xf9000040),
        W(0x20400000, 0x28250000),
    };
    USSEProgram prog = prog_of(code, 4);
    USSEState st;

    usse_state_init(&st);
    st.r[1] = f2u(3.0f);
    g_assert_cmpint(usse_run(&st, &prog), ==, USSE_OK);
    g_assert_cmpfloat(u2f(st.r[2]), ==, 3.0f);
}

/* phas.i #2 then nop [end]: the next phase runs from instruction 2 */
static void test_phases(void)
{
    static const uint64_t code[] = { W(0x00000002, 0xfa440000), NOP_END, W(0x60001a00, 0x28270000) };
    USSEProgram prog = prog_of(code, 3);
    USSEState st;

    usse_state_init(&st);
    g_assert_cmpint(usse_run(&st, &prog), ==, USSE_OK);
    g_assert_cmpfloat(u2f(st.r[0]), ==, 1.0f);
}

/* the driver's discard atst8 pa0, p0.nw, pa0, sa3, sa4 [end] kills unless p1 holds */
static void test_atst8_kill(void)
{
    static const uint64_t code[] = { W(0xf0000184, 0xf9340406) };
    USSEProgram prog = prog_of(code, 1);
    USSEState st;

    usse_state_init(&st);
    st.sa[4] = 0x8000ee00;  /* alpha function always */
    st.p[1] = true;
    g_assert_cmpint(usse_run(&st, &prog), ==, USSE_OK);
    g_assert_false(st.killed);
    st.p[1] = false;
    g_assert_cmpint(usse_run(&st, &prog), ==, USSE_OK);
    g_assert_true(st.killed);
}

/* and r1, r0, #0xff00 [rot=16] = r0 & 0xff000000 (hwt_p7) */
static void test_bitwise_rotated_immediate(void)
{
    static const uint64_t code[] = { W(0x203f8000, 0x50250430) };
    USSEProgram prog = prog_of(code, 1);
    USSEState st;

    usse_state_init(&st);
    st.r[0] = 0xffffffff;
    g_assert_cmpint(usse_run(&st, &prog), ==, USSE_OK);
    g_assert_cmphex(st.r[1], ==, 0xff000000);
}

/* fmad16 r3, r0, r0, r1 rounds to nearest (hwt_p7: (1 + 23 * 2^-10)^2 = 0x3c2f) */
static void test_fmad16_rounds(void)
{
    static const uint64_t code[] = { W(0x00600001, 0x30000000), NOP_END };
    USSEProgram prog = prog_of(code, 2);
    USSEState st;

    usse_state_init(&st);
    st.r[0] = 0x3c173c17;
    st.r[1] = 0;
    g_assert_cmpint(usse_run(&st, &prog), ==, USSE_OK);
    g_assert_cmphex(st.r[3], ==, 0x3c2f3c2f);
}

/* ima32 r2, r0, r1, #0: the low word of the product (hwt_int) */
static void test_ima32(void)
{
    static const uint64_t code[] = { W(0x20400080, 0xd0050000) };
    USSEProgram prog = prog_of(code, 1);
    USSEState st;

    usse_state_init(&st);
    st.r[0] = 0x12345678;
    st.r[1] = 0x09abcdef;
    g_assert_cmpint(usse_run(&st, &prog), ==, USSE_OK);
    g_assert_cmphex(st.r[2], ==, 0xe242d208);
}

static bool word_read(void *opaque, uint32_t dva, void *buf, size_t len)
{
    for (size_t i = 0; i < len; i++) {
        ((uint8_t *)buf)[i] = (uint8_t)(dva + i);
    }
    (void)opaque;
    return true;
}

/* ld.a.d r1, r0, #2 reads the dword at base + 4 * 3 (ISA.md "Address") */
static void test_load(void)
{
    static const uint64_t code[] = { W(0xa0200100, 0xe8030000), NOP_END };
    SGXMem mem = { .read = word_read };
    USSEEnv env = { .mem = &mem };
    USSEProgram prog = prog_of(code, 2);
    USSEState st;

    usse_state_init(&st);
    st.env = &env;
    st.r[0] = 0x100;
    g_assert_cmpint(usse_run(&st, &prog), ==, USSE_OK);
    g_assert_cmphex(st.r[1], ==, 0x0f0e0d0c);
}

static USSESampleRequest last_req;

static bool fake_sample(void *opaque, const USSESampleRequest *req, uint32_t out[4], uint32_t *count)
{
    last_req = *req;
    out[0] = f2u(req->coord[0] + req->coord[1]);
    *count = 1;
    (void)opaque;
    return true;
}

/* smp.2d r4, r0, sa0 then nop [end]: one instance samples level 0, a quad gets its gradients */
static void test_sample_gradients(void)
{
    static const uint64_t code[] = { W(0xe0800000, 0xe0011400), NOP_END };
    USSEEnv env = { .sample = fake_sample };
    USSEProgram prog = prog_of(code, 2);
    USSEState lanes[USSE_QUAD], *ptr[USSE_QUAD];
    uint32_t fault;

    for (uint32_t l = 0; l < USSE_QUAD; l++) {
        usse_state_init(&lanes[l]);
        ptr[l] = &lanes[l];
    }
    lanes[0].env = &env;
    lanes[0].r[0] = f2u(0.5f);
    lanes[0].r[1] = f2u(0.25f);
    g_assert_cmpint(usse_run(&lanes[0], &prog), ==, USSE_OK);
    g_assert_false(last_req.has_grad);
    g_assert_cmpfloat(u2f(lanes[0].r[4]), ==, 0.75f);
    for (uint32_t l = 0; l < USSE_QUAD; l++) {
        lanes[l].env = &env;
        lanes[l].lane = l;
        memcpy(lanes[l].quad, ptr, sizeof(ptr));
        lanes[l].r[0] = f2u(0.25f * (float)(l & 1));
        lanes[l].r[1] = f2u(0.5f * (float)(l >> 1));
    }
    g_assert_cmpint(usse_run_quad(ptr, &prog, &fault), ==, USSE_OK);
    g_assert_true(last_req.has_grad);
    g_assert_cmpfloat(last_req.grad[0], ==, 0.25f);
    g_assert_cmpfloat(last_req.grad[4], ==, 0.5f);
    g_assert_cmpfloat(last_req.grad[1], ==, 0.0f);
}

/* fdsx r0, pa0, pa0 over a quad whose pa0 grows by 2 per column */
static void test_derivative(void)
{
    static const uint64_t code[] = { W(0xa0000000, 0x20040000) };
    USSEProgram prog = prog_of(code, 1);
    USSEState lanes[USSE_QUAD], *ptr[USSE_QUAD];
    uint32_t fault;

    for (uint32_t l = 0; l < USSE_QUAD; l++) {
        usse_state_init(&lanes[l]);
        ptr[l] = &lanes[l];
    }
    for (uint32_t l = 0; l < USSE_QUAD; l++) {
        lanes[l].lane = l;
        memcpy(lanes[l].quad, ptr, sizeof(ptr));
        lanes[l].pa[0] = f2u(2.0f * (float)(l & 1) + 10.0f * (float)(l >> 1));
    }
    g_assert_cmpint(usse_run_quad(ptr, &prog, &fault), ==, USSE_OK);
    for (uint32_t l = 0; l < USSE_QUAD; l++) {
        g_assert_cmpfloat(u2f(lanes[l].r[0]), ==, 2.0f);
    }
}

static void test_unsupported_is_reported(void)
{
    /* hw 16 (bilin and its kin) is never emitted for this family: the run must fail cleanly and name the word */
    static const uint64_t code[] = { W(0x00000000, 0xb0000000), W(0x90000000, 0x81848a1d) };
    USSEProgram prog = prog_of(code, 2);
    USSEState st;

    usse_state_init(&st);
    g_assert_cmpint(usse_run(&st, &prog), ==, USSE_ERR_UNSUPPORTED);
    g_assert_cmpuint(st.fault_pc, ==, 0);
    g_assert_cmphex(st.fault_word, ==, W(0x00000000, 0xb0000000));
}

static bool mem_read(void *opaque, uint32_t dva, void *buf, size_t len)
{
    const uint64_t *code = opaque;

    if (dva < 0x1000 || dva + len > 0x1000 + 16) {
        return false;
    }
    memcpy(buf, (const uint8_t *)code + (dva - 0x1000), len);
    return true;
}

typedef struct LongProgram {
    uint32_t count;
} LongProgram;

/* nops at 0x1000, the last with the end flag */
static bool long_read(void *opaque, uint32_t dva, void *buf, size_t len)
{
    const LongProgram *l = opaque;
    uint32_t i = (dva - 0x1000) / 8;
    uint64_t w = i + 1 == l->count ? 0xf804014000000000ull : 0xf800014000000000ull;

    if (dva < 0x1000 || i >= l->count || len != 8) {
        return false;
    }
    memcpy(buf, &w, 8);
    return true;
}

/* programs on both sides of the size of the small walk table, and one too long for either */
static void test_program_load_long(void)
{
    const uint32_t counts[] = { 1, 255, 256, 257, 1000, USSE_MAX_INSNS };
    USSEProgram *prog = g_new(USSEProgram, 1);
    LongProgram l;
    SGXMem mem = { .opaque = &l, .read = long_read };

    for (size_t i = 0; i < ARRAY_SIZE(counts); i++) {
        l.count = counts[i];
        g_assert_cmpint(usse_program_load(prog, &mem, true, 0x1000, 0x1000, 0), ==, USSE_OK);
        g_assert_cmpuint(prog->count, ==, counts[i]);
        g_assert_cmphex(prog->insn[counts[i] - 1], ==, 0xf804014000000000ull);
    }
    l.count = USSE_MAX_INSNS + 1;
    g_assert_cmpint(usse_program_load(prog, &mem, true, 0x1000, 0x1000, 0), ==, USSE_ERR_FETCH);
    g_free(prog);
}

static void test_program_load_stops_at_end(void)
{
    static const uint64_t code[2] = { W(0xa0000000, 0x28851001), W(0xa0000000, 0x28851001) };
    SGXMem mem = { .opaque = (void *)code, .read = mem_read };
    USSEProgram prog;

    g_assert_cmpint(usse_program_load(&prog, &mem, false, 0x1000, 0x1000, 0), ==, USSE_OK);
    g_assert_cmpuint(prog.count, ==, 1);
    g_assert_cmpint(usse_program_load(&prog, &mem, false, 0x2000, 0x2000, 0), ==, USSE_ERR_FETCH);
}

/*
 * h18 ends a pck in both repeat forms: the es2 uniform loader's mask form (glprobe render 1), the one
 * instruction secondary `pck.f16.f16 pa5, pa5.l2, pa5 [rcnt rpt=2]` (glprobe case 36, stale code after it)
 * and the ca vertex task's colour expansion, whose shader runs as the doutu's second phase
 */
static void test_pck_end(void)
{
    static const uint64_t loader[] = { W(0xa0a60285, 0x40801a1a), W(0xa0a48306, 0x40841a26) };
    static const uint64_t swizzle = W(0xa0a20285, 0x40a41b7e);
    static const uint64_t expand = W(0xa2840a00, 0x40a401be);
    SGXMem mem = { .opaque = (void *)loader, .read = mem_read };
    USSEProgram prog;

    g_assert_false(usse_insn_is_end(loader[0]));
    g_assert_true(usse_insn_is_end(loader[1]));
    g_assert_true(usse_insn_is_end(swizzle));
    g_assert_true(usse_insn_is_end(expand));
    g_assert_cmpint(usse_program_load(&prog, &mem, false, 0x1000, 0x1000, 0), ==, USSE_OK);
    g_assert_cmpuint(prog.count, ==, 2);
}

/*
 * gl_FrontFacing's test reads g16 (bit 0 set for a primitive clockwise in memory), and fdp without moe
 * leaves its single result in the named destination: the 535 driver's facing program is
 * `test.and.ne p0, g16, #1; mov r0, c52; (p0) fdp r0, -c52, c52 [rpt=2]` and reads r0 next
 */
/*
 * the 535 driver's gl_FrontFacing program (glprobe case 19, pixel task 0x940005b0): every float op has h12 set,
 * the rcnt mask of one iteration, so the fdp gives -1 and o0 = r0 * sa5 + 1 is 0 for a face counter clockwise
 * in memory. sa5 = 1 is the framebuffer object sign, sa6 green, sa7 blue
 */
static void test_facing_program(void)
{
    static const uint64_t code[] = {
        W(0x600c2801, 0x488b1281),  /* test.and.ne p0, g16, #1 */
        W(0x60001a00, 0x28831000),  /* mov r0, c52 [mask=1] */
        W(0x50001a34, 0x11831020),  /* (p0) fdp r0, -c52, c52 [mask=1] */
        W(0xd00002b4, 0x00811001),  /* fmad o0, r0, sa5, c52 [mask=1] */
        W(0x50034700, 0x488a1281),  /* test.fmul.ne p0, c14, o0 */
        W(0xe0000300, 0x28811001),  /* mov o0, sa6 */
        W(0xe0000380, 0x2d851001),  /* (!p0) mov o0, sa7 [end] */
    };
    USSEProgram prog = prog_of(code, 7);
    USSEState st;

    for (uint32_t facing = 0; facing < 2; facing++) {
        usse_state_init(&st);
        st.facing = facing;
        st.sa[5] = 0x3f800000;
        st.sa[6] = 0xff00ff00;
        st.sa[7] = 0xff0000ff;
        st.r[1] = 0x12345678;
        st.o[1] = 0x9abcdef0;
        g_assert_cmpint(usse_run(&st, &prog), ==, USSE_OK);
        g_assert_cmphex(st.r[0], ==, facing ? 0xbf800000 : 0x3f800000);
        g_assert_cmphex(st.r[1], ==, 0x12345678);  /* one iteration: the next register stays */
        g_assert_cmphex(st.o[1], ==, 0x9abcdef0);
        g_assert_cmphex(st.o[0], ==, facing ? 0xff0000ff : 0xff00ff00);
    }
}

/*
 * the driver's gl_FragCoord program (glprobe case 20) for floor(gl_FragCoord.xy) / 255.0 and z: pa0-2 are the
 * pixel corner and depth (douti source 0xd), sa5.hi = 1/255, sa6 = (1, 0) the framebuffer object y flip,
 * sa7.lo = 1/255. the first fmad runs once and must leave z in pa2
 */
static void test_fragcoord_program(void)
{
    static const uint64_t code[] = {
        W(0xf020664d, 0x00c01006),  /* fmad pa1, pa1, sa6.f16.lo, sa6.f16.hi [fmt] */
        W(0xa0440100, 0x40811c06),  /* pck.u8.f32 pa2, pa2, #0 [dmask=1 scale] */
        W(0xa0000000, 0x00a01600),  /* fsubflr r0, pa0, pa0 [moe rpt=2] */
        W(0x60001a00, 0x00821081),  /* fmad o0, |r0|, c52, pa0 */
        W(0x60005a01, 0x00821082),  /* fmad pa0, |r1|, c52, pa1 */
        W(0xd0202700, 0x10c01002),  /* fdp pa1, sa7.f16.lo, o0 [fmt] */
        W(0xd00025b0, 0x00c1100e),  /* fmad pa0, pa0, sa5.f16.hi, -c48 [fmt] */
        W(0xa0040001, 0x40801c19),  /* pck.u8.f32 o0, pa0, pa1 [dmask=6 scale] */
        W(0x90000138, 0x40851025),  /* pck.u8.u8 o0, pa2, c56 [end dmask=9] */
    };
    USSEProgram prog = prog_of(code, 9);
    USSEState st;

    usse_state_init(&st);
    st.pa[0] = f2u(5.0f);
    st.pa[1] = f2u(9.0f);
    st.pa[2] = f2u(0.75f);
    st.sa[5] = 0x1c040000;
    st.sa[6] = 0x00003c00;
    st.sa[7] = 0x00001c04;
    g_assert_cmpint(usse_run(&st, &prog), ==, USSE_OK);
    g_assert_cmphex(st.o[0], ==, 0xff0509bf);
}

/* code at 0x1000 for the loader tests that need more than two instructions */
static bool mem_read_long(void *opaque, uint32_t dva, void *buf, size_t len)
{
    const uint64_t *code = opaque;

    if (dva < 0x1000 || dva + len > 0x1000 + 4 * sizeof(uint64_t)) {
        return false;
    }
    memcpy(buf, (const uint8_t *)code + (dva - 0x1000), len);
    return true;
}

/*
 * the 535's discard program (glprobe case 14, pixel task 0x940005c0 from its fifth instruction): phase 0 ends
 * at the visibility test, and the colour write after it is a second phase only the doutu names (w1 010000c1).
 * a pixel whose keep predicate p1 holds goes on to phase 1 and writes o0; a killed one stops at the test
 */
static void test_doutu_second_phase(void)
{
    static const uint64_t code[] = {
        W(0xe0000600, 0x28811002),  /* mov pa0, sa12 */
        W(0xf0000287, 0xf9340426),  /* (p1) atst8 pa0, p0.nw, pa0, sa5, sa7 [end] */
        W(0x00000000, 0xf8000140),  /* nop */
        W(0xa0000000, 0x28a50001),  /* mov o0, pa0 [end] */
    };
    SGXMem mem = { .opaque = (void *)code, .read = mem_read_long };
    USSEProgram prog;
    USSEState st;

    g_assert_cmpint(usse_program_load(&prog, &mem, false, 0x1000, 0x1000, 0), ==, USSE_OK);
    g_assert_cmpuint(prog.count, ==, 2);
    g_assert_cmpuint(prog.phase1, ==, UINT32_MAX);
    g_assert_cmpint(usse_program_load(&prog, &mem, false, 0x1000, 0x1000, 0x1018), ==, USSE_OK);
    g_assert_cmpuint(prog.count, ==, 4);
    g_assert_cmpuint(prog.phase1, ==, 3);

    usse_state_init(&st);
    st.sa[12] = 0xff00ff00;
    st.sa[7] = 7u << 13;  /* the es1 alpha test is gl's always */
    st.p[1] = true;
    g_assert_cmpint(usse_run(&st, &prog), ==, USSE_OK);
    g_assert_false(st.killed);
    g_assert_cmphex(st.o[0], ==, 0xff00ff00);

    usse_state_init(&st);
    st.sa[12] = 0xff00ff00;
    st.sa[7] = 7u << 13;
    st.p[1] = false;
    g_assert_cmpint(usse_run(&st, &prog), ==, USSE_OK);
    g_assert_true(st.killed);
    g_assert_cmphex(st.o[0], ==, 0);
}

/* end of tile program 0x94000560 (render 99): limm loads, then emit.t0 sends the pixel back end state words */
static void test_end_of_tile_emit_log(void)
{
    static const uint64_t code[] = {
        W(0x00000000, 0xfca00000), W(0x003bf27f, 0xfca00010), W(0x005f8000, 0xfca000f0),
        W(0x00600000, 0xfca38000), W(0x04200080, 0xfb200000), W(0x01208180, 0xfb240000),
    };
    USSEProgram prog = prog_of(code, 6);
    USSEState st;

    usse_state_init(&st);
    g_assert_cmpint(usse_run(&st, &prog), ==, USSE_OK);
    g_assert_cmpuint(st.emits, ==, 2);
    g_assert_cmpuint(st.emit_word_count, ==, 4);
    g_assert_cmphex(st.emit_words[0], ==, 0x00000000);
    g_assert_cmphex(st.emit_words[1], ==, 0x003bf27f);
    g_assert_cmphex(st.emit_words[2], ==, 0x01ff8000);
    g_assert_cmphex(st.emit_words[3], ==, 0xe0000000);
}

int main(int argc, char **argv)
{
    g_test_init(&argc, &argv, NULL);
    g_test_add_func("/sgx/usse/clip-vertex", test_clip_vertex);
    g_test_add_func("/sgx/usse/quad-vertex", test_quad_vertex);
    g_test_add_func("/sgx/usse/fragment-copy", test_fragment_copy);
    g_test_add_func("/sgx/usse/fragment-blend", test_fragment_blend);
    g_test_add_func("/sgx/usse/fragment-modulate", test_fragment_modulate);
    g_test_add_func("/sgx/usse/label-two-channel", test_label_two_channel);
    g_test_add_func("/sgx/usse/indexed-source", test_indexed_source);
    g_test_add_func("/sgx/usse/sopwm-mask", test_sopwm_mask);
    g_test_add_func("/sgx/usse/movc-u8", test_movc_u8);
    g_test_add_func("/sgx/usse/pck-c10", test_pck_c10);
    g_test_add_func("/sgx/usse/pck-f16-truncates", test_pck_f16_truncates);
    g_test_add_func("/sgx/usse/scalar", test_scalar);
    g_test_add_func("/sgx/usse/fminmax", test_fminmax);
    g_test_add_func("/sgx/usse/test-predicate", test_test_predicate);
    g_test_add_func("/sgx/usse/branch-loop", test_branch_loop);
    g_test_add_func("/sgx/usse/phases", test_phases);
    g_test_add_func("/sgx/usse/atst8-kill", test_atst8_kill);
    g_test_add_func("/sgx/usse/bitwise-rotated-immediate", test_bitwise_rotated_immediate);
    g_test_add_func("/sgx/usse/fmad16-rounds", test_fmad16_rounds);
    g_test_add_func("/sgx/usse/fmad16-rcnt", test_fmad16_rcnt);
    g_test_add_func("/sgx/usse/fmad16-negate", test_fmad16_negate);
    g_test_add_func("/sgx/usse/fmad16-mask", test_fmad16_mask);
    g_test_add_func("/sgx/usse/fmad16-end", test_fmad16_end);
    g_test_add_func("/sgx/usse/lowp-mad-program", test_lowp_mad_program);
    g_test_add_func("/sgx/usse/minmax-clamp-program", test_minmax_clamp_program);
    g_test_add_func("/sgx/usse/minmax-point-size", test_minmax_point_size);
    g_test_add_func("/sgx/usse/fmad-negate-src0", test_fmad_negate_src0);
    g_test_add_func("/sgx/usse/efo-negate-src0", test_efo_negate_src0);
    g_test_add_func("/sgx/usse/efo-denormal-intermediate", test_efo_denormal_intermediate);
    g_test_add_func("/sgx/usse/pck-c10-broadcast", test_pck_c10_broadcast);
    g_test_add_func("/sgx/usse/sopwm-alpha-channel0", test_sopwm_alpha_channel0);
    g_test_add_func("/sgx/usse/fpma-alpha-select", test_fpma_alpha_select);
    g_test_add_func("/sgx/usse/fpma-complement", test_fpma_complement);
    g_test_add_func("/sgx/usse/ima8-add", test_ima8_add);
    g_test_add_func("/sgx/usse/ima8-sub", test_ima8_sub);
    g_test_add_func("/sgx/usse/ima8-register-multiplier", test_ima8_register_multiplier);
    g_test_add_func("/sgx/usse/sopwm-internal-dst", test_sopwm_internal_dst);
    g_test_add_func("/sgx/usse/ima32", test_ima32);
    g_test_add_func("/sgx/usse/load", test_load);
    g_test_add_func("/sgx/usse/sample-gradients", test_sample_gradients);
    g_test_add_func("/sgx/usse/derivative", test_derivative);
    g_test_add_func("/sgx/usse/unsupported", test_unsupported_is_reported);
    g_test_add_func("/sgx/usse/program-load", test_program_load_stops_at_end);
    g_test_add_func("/sgx/usse/program-load-long", test_program_load_long);
    g_test_add_func("/sgx/usse/end-of-tile-emit-log", test_end_of_tile_emit_log);
    g_test_add_func("/sgx/usse/pck-end", test_pck_end);
    g_test_add_func("/sgx/usse/doutu-second-phase", test_doutu_second_phase);
    g_test_add_func("/sgx/usse/facing-program", test_facing_program);
    g_test_add_func("/sgx/usse/fragcoord-program", test_fragcoord_program);
    return g_test_run();
}
