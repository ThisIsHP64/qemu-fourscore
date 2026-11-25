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

static void test_unsupported_is_reported(void)
{
    /* a movc word is not modelled: the run must fail cleanly and name the word */
    static const uint64_t code[] = { W(0x00000000, 0x28851101), W(0x90000000, 0x81848a1d) };
    USSEProgram prog = prog_of(code, 2);
    USSEState st;

    usse_state_init(&st);
    g_assert_cmpint(usse_run(&st, &prog), ==, USSE_ERR_UNSUPPORTED);
    g_assert_cmpuint(st.fault_pc, ==, 0);
    g_assert_cmphex(st.fault_word, ==, W(0x00000000, 0x28851101));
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

    g_assert_cmpint(usse_program_load(&prog, &mem, 0x1000), ==, USSE_OK);
    g_assert_cmpuint(prog.count, ==, 1);
    g_assert_cmpint(usse_program_load(&prog, &mem, 0x2000), ==, USSE_ERR_FETCH);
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
    g_test_add_func("/sgx/usse/unsupported", test_unsupported_is_reported);
    g_test_add_func("/sgx/usse/program-load", test_program_load_stops_at_end);
    g_test_add_func("/sgx/usse/end-of-tile-emit-log", test_end_of_tile_emit_log);
    return g_test_run();
}
