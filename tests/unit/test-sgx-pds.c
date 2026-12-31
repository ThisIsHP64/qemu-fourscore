/*
 * unit tests of the pds interpreter, on programs copied from captured coreanimation renders
 */
#include "qemu/osdep.h"
#include "../../hw/arm/s5l8930/sgx/pds-exec.h"

#define PDS_BASE 0x9808c300u

/* vertex fetch of the textured quad: two streams and one usse task (render 274) */
static const uint32_t quad_vertex_pds[0x60 / 4] = {
    0x9808c350, 0x00000c01, 0x9808c358, 0x00001803, 0x00005903, 0x00000000, 0x00006503, 0x000000cf,
    0x00000018, 0x00000000, 0x00000000, 0x00000000,
    0x67800072, 0x2f032343, 0x2f072343, 0x030803e5, 0xaf000000,
};

/* sgx543 pixel programs: one usse task, one iterator word and its texture. the first samples to a packed register,
 * the second to four half floats */
static const uint32_t packed_sample_pds[] = {
    0x00003903, 0x0000000a, 0x00000000, 0x0c00f900, 0x00220e90, 0xcc08009d, 0x98095000, 0x10000000,
    0x070001b5, 0x07040c02, 0x07041004, 0xaf000000,
};
static const uint32_t half_sample_pds[] = {
    0x00003b83, 0x0000000a, 0x00000000, 0x0c00f900, 0x00561e90, 0xcc158069, 0x981af020, 0x90000000,
    0x070001b5, 0x07040c52, 0x07041024, 0xaf000000,
};
/* two textures. the second one's words lie the other way round in the data segment, which b11 of its dout says */
static const uint32_t two_texture_pds[] = {
    0x00003902, 0x0000000e, 0x00000000, 0x1fc01100, 0x005e0e90, 0xcc179005, 0x980f7020, 0x10000000,
    0x0c00f902, 0x00000000, 0x005e0e90, 0xcc179005, 0x98157020, 0x10000000, 0x00000000, 0x00000000,
    0x070001b5, 0x07041004, 0x070c2804, 0xaf000000,
};

#define PROGRAM_BYTES 0x60

static bool mem_read(void *opaque, uint32_t dva, void *buf, size_t len)
{
    const uint8_t *bytes = opaque ? opaque : (const uint8_t *)quad_vertex_pds;
    size_t off = dva - PDS_BASE;

    if (dva < PDS_BASE || off + len > 0x100) {
        return false;
    }
    memset(buf, 0, len);
    /* every program fits, and what follows its halt does not run */
    if (off < PROGRAM_BYTES) {
        memcpy(buf, bytes + off, MIN(len, PROGRAM_BYTES - off));
    }
    return true;
}

static void test_vertex_fetch(void)
{
    SGXMem mem = { .read = mem_read };
    PDSResult res;

    g_assert_true(pds_run(&mem, SGX_CORE_535, PDS_BASE, 12, 3, 0, &res));
    g_assert_cmpuint(res.count, ==, 3);
    g_assert_cmpuint(res.ev[0].dest, ==, PDS_DOUTD);
    g_assert_true(res.ev[0].x2);
    g_assert_cmphex(res.ev[0].w[0], ==, 0x9808c350);
    g_assert_cmphex(res.ev[0].w[1], ==, 0x00000c01);
    g_assert_cmpuint(res.ev[0].w[2], ==, 3 * 0x18);  /* mul16 in0 * stride */
    g_assert_cmphex(res.ev[1].w[0], ==, 0x9808c358);
    g_assert_cmphex(res.ev[1].w[1], ==, 0x00001803);
    g_assert_cmpuint(res.ev[2].dest, ==, PDS_DOUTU);
    g_assert_cmphex(res.ev[2].w[0], ==, 0x00005903);
}

/* a game's skinned mesh: texture coordinates 8 bytes apart, positions and normals 24, one stride to a word */
static void test_543_two_strides(void)
{
    static const uint32_t program[] = {
        0x9a375000, 0x00000001, 0x00000008, 0x00000018, 0x992f000c, 0x00000402, 0x00000000, 0x00000000,
        0x992f0000, 0x00000802, 0x00000000, 0x00000000, 0x00005e08, 0x00000000, 0x00000000, 0x00000000,
        0x67800072, 0x2f0191a3, 0x67800272, 0x2f0591a3, 0x2f0991a3, 0x030c11a5, 0xaf000000,
    };
    uint32_t image[64] = { 0 };
    SGXMem mem = { .opaque = image, .read = mem_read };
    PDSResult res;

    memcpy(image, program, sizeof(program));
    g_assert_true(pds_run(&mem, SGX_CORE_543, PDS_BASE, 16, 5, 0, &res));
    g_assert_cmpuint(res.count, ==, 4);
    g_assert_cmphex(res.ev[0].w[2], ==, 5 * 8);
    g_assert_cmphex(res.ev[1].w[0], ==, 0x992f000c);
    g_assert_cmphex(res.ev[1].w[2], ==, 5 * 24);
    g_assert_cmphex(res.ev[2].w[2], ==, 5 * 24);

    /* the third stride, as with three or more buffers: ds1 word 2 follows the second pair of ds0 words */
    image[6] = 36;
    image[18] = 0x67800472;
    g_assert_true(pds_run(&mem, SGX_CORE_543, PDS_BASE, 16, 5, 0, &res));
    g_assert_cmphex(res.ev[0].w[2], ==, 5 * 8);
    g_assert_cmphex(res.ev[1].w[2], ==, 5 * 36);

    /* ds1 word 8 would be behind the 16 words of data */
    image[18] = 0x67801072;
    g_assert_false(pds_run(&mem, SGX_CORE_543, PDS_BASE, 16, 5, 0, &res));
}

static void test_unreadable_program(void)
{
    SGXMem mem = { .read = mem_read };
    PDSResult res;

    g_assert_false(pds_run(&mem, SGX_CORE_535, 0x1000, 12, 0, 0, &res));
}

static void run_543(const uint32_t *program, size_t size, uint32_t data_words, PDSResult *res)
{
    uint32_t image[64] = { 0 };
    SGXMem mem = { .opaque = image, .read = mem_read };

    g_assert_cmpuint(size, <=, sizeof(image));
    memcpy(image, program, size);
    g_assert_true(pds_run(&mem, SGX_CORE_543, PDS_BASE, data_words, 0, 0, res));
}

static void check_words(const PDSEvent *ev, uint32_t dest, const uint32_t want[4])
{
    g_assert_cmpuint(ev->dest, ==, dest);
    for (int i = 0; i < 4; i++) {
        g_assert_cmphex(ev->w[i], ==, want[i]);
    }
}

static void test_543_sample_formats(void)
{
    static const uint32_t packed[4] = { 0x00220e90, 0xcc08009d, 0x98095000, 0x10000000 };
    static const uint32_t half[4] = { 0x00561e90, 0xcc158069, 0x981af020, 0x90000000 };
    PDSResult res;

    run_543(packed_sample_pds, sizeof(packed_sample_pds), 8, &res);
    g_assert_cmpuint(res.count, ==, 3);
    g_assert_cmpuint(res.ev[0].dest, ==, PDS_DOUTU);
    g_assert_cmphex(res.ev[0].w[0], ==, 0x00003903);
    g_assert_cmpuint(res.ev[1].dest, ==, PDS_DOUTI);
    g_assert_cmphex(res.ev[1].w[0], ==, 0x0c00f900);
    g_assert_cmpuint(res.ev[1].format, ==, 0);
    check_words(&res.ev[2], PDS_DOUTT, packed);
    g_assert_cmpuint(res.ev[2].format, ==, PDS_SAMPLE_NATIVE);

    run_543(half_sample_pds, sizeof(half_sample_pds), 8, &res);
    g_assert_cmpuint(res.count, ==, 3);
    g_assert_cmphex(res.ev[1].w[0], ==, 0x0c00f900);
    g_assert_cmpuint(res.ev[1].format, ==, 1);
    check_words(&res.ev[2], PDS_DOUTT, half);
    g_assert_cmpuint(res.ev[2].format, ==, PDS_SAMPLE_F16);
}

static void test_543_texture_order(void)
{
    static const uint32_t first[4] = { 0x005e0e90, 0xcc179005, 0x980f7020, 0x10000000 };
    static const uint32_t second[4] = { 0x005e0e90, 0xcc179005, 0x98157020, 0x10000000 };
    PDSResult res;

    run_543(two_texture_pds, sizeof(two_texture_pds), 16, &res);
    g_assert_cmpuint(res.count, ==, 3);
    check_words(&res.ev[1], PDS_DOUTT, first);
    check_words(&res.ev[2], PDS_DOUTT, second);
}

/* a selector never captured ends the program instead of sending a guess */
static void test_543_unknown_selector(void)
{
    uint32_t image[64] = { 0 };
    SGXMem mem = { .opaque = image, .read = mem_read };
    PDSResult res;

    memcpy(image, packed_sample_pds, sizeof(packed_sample_pds));
    image[10] |= 1u << 9;
    g_assert_false(pds_run(&mem, SGX_CORE_543, PDS_BASE, 8, 0, 0, &res));
}

int main(int argc, char **argv)
{
    g_test_init(&argc, &argv, NULL);
    g_test_add_func("/sgx/pds/vertex-fetch", test_vertex_fetch);
    g_test_add_func("/sgx/pds/unreadable", test_unreadable_program);
    g_test_add_func("/sgx/pds/543-sample-formats", test_543_sample_formats);
    g_test_add_func("/sgx/pds/543-texture-order", test_543_texture_order);
    g_test_add_func("/sgx/pds/543-unknown-selector", test_543_unknown_selector);
    g_test_add_func("/sgx/pds/543-two-strides", test_543_two_strides);
    return g_test_run();
}
