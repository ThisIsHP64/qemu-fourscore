/*
 * unit tests of the sgx535 usse interpreter. the instruction words are copied from a captured
 * coreanimation render (fourscore-tools sgx-disasm), so the tests pin what the guest really runs.
 */
#include "qemu/osdep.h"
#include <math.h>
#include "../../hw/arm/s5l8930/sgx/usse-exec.h"

static USSEProgram prog_of(const uint64_t *words, uint32_t n)
{
    USSEProgram p = { .count = n };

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

/* sopwm o0, pa0, pa0 [end mask=6 cop=max aop=max] with zero factors clears the masked bytes of the destination */
static void test_sopwm_mask(void)
{
    static const uint64_t code[] = { W(0xa0000000, 0x90b46601) };
    USSEProgram prog = prog_of(code, 1);
    USSEState st;

    usse_state_init(&st);
    st.pa[0] = 0x12345678;
    st.o[0] = 0xffffffff;
    g_assert_cmpint(usse_run(&st, &prog), ==, USSE_OK);
    g_assert_cmphex(st.o[0], ==, 0xff0000ff);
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

/* the transition renders' pck.c10.c10 i0, pa0, pa1 [dmask=15]: channels alternate src1, src2 */
static void test_pck_c10(void)
{
    static const uint64_t code[] = { W(0xa0040001, 0x40881fff), NOP_END };
    USSEProgram prog = prog_of(code, 2);
    USSEState st;

    usse_state_init(&st);
    st.pa[0] = 0x0ff | 0x80 << 10 | 0x10 << 20;
    st.pa[1] = 0x040;
    g_assert_cmpint(usse_run(&st, &prog), ==, USSE_OK);
    g_assert_cmphex(st.r[124] & 0x3fffffff, ==, 0x0ff | 0x040 << 10 | 0x0ff << 20);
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

/* fminmax r4, r0, r1, r2 = min(max(s0, s1), s2) (hwt_p4) */
static void test_fminmax(void)
{
    static const uint64_t code[] = { W(0x00800082, 0x18040200) };
    USSEProgram prog = prog_of(code, 1);
    USSEState st;

    usse_state_init(&st);
    st.r[0] = f2u(3.0f);
    st.r[1] = f2u(1.0f);
    st.r[2] = f2u(2.0f);
    g_assert_cmpint(usse_run(&st, &prog), ==, USSE_OK);
    g_assert_cmpfloat(u2f(st.r[4]), ==, 2.0f);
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

static void test_program_load_stops_at_end(void)
{
    static const uint64_t code[2] = { W(0xa0000000, 0x28851001), W(0xa0000000, 0x28851001) };
    SGXMem mem = { .opaque = (void *)code, .read = mem_read };
    USSEProgram prog;

    g_assert_cmpint(usse_program_load(&prog, &mem, 0x1000, 0x1000), ==, USSE_OK);
    g_assert_cmpuint(prog.count, ==, 1);
    g_assert_cmpint(usse_program_load(&prog, &mem, 0x2000, 0x2000), ==, USSE_ERR_FETCH);
}

/* pck ends on h18 in the mask form (the es2 uniform loader, glprobe render 1) but not in the rcnt form (the
 * ca vertex task's colour expansion, whose position code follows) */
static void test_pck_end_needs_mask_form(void)
{
    static const uint64_t loader[] = { W(0xa0a60285, 0x40801a1a), W(0xa0a48306, 0x40841a26) };
    static const uint64_t expand[] = { W(0xa2840a00, 0x40a401be), W(0xa0200000, 0xfb275000) };
    SGXMem mem = { .opaque = (void *)loader, .read = mem_read };
    USSEProgram prog;

    g_assert_false(usse_insn_is_end(loader[0]));
    g_assert_true(usse_insn_is_end(loader[1]));
    g_assert_false(usse_insn_is_end(expand[0]));
    g_assert_cmpint(usse_program_load(&prog, &mem, 0x1000, 0x1000), ==, USSE_OK);
    g_assert_cmpuint(prog.count, ==, 2);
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
    g_test_add_func("/sgx/usse/ima32", test_ima32);
    g_test_add_func("/sgx/usse/load", test_load);
    g_test_add_func("/sgx/usse/sample-gradients", test_sample_gradients);
    g_test_add_func("/sgx/usse/derivative", test_derivative);
    g_test_add_func("/sgx/usse/unsupported", test_unsupported_is_reported);
    g_test_add_func("/sgx/usse/program-load", test_program_load_stops_at_end);
    g_test_add_func("/sgx/usse/end-of-tile-emit-log", test_end_of_tile_emit_log);
    g_test_add_func("/sgx/usse/pck-end", test_pck_end_needs_mask_form);
    return g_test_run();
}
