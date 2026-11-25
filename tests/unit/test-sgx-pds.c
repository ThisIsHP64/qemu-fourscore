/*
 * unit tests of the sgx535 pds interpreter, on programs copied from a captured coreanimation render
 */
#include "qemu/osdep.h"
#include "../../hw/arm/s5l8930/sgx/pds-exec.h"

#define PDS_BASE 0x9808c300u

/* vertex fetch of the textured quad: two streams and one usse task (render 274) */
static const uint32_t quad_vertex_pds[] = {
    0x9808c350, 0x00000c01, 0x9808c358, 0x00001803, 0x00005903, 0x00000000, 0x00006503, 0x000000cf,
    0x00000018, 0x00000000, 0x00000000, 0x00000000,
    0x67800072, 0x2f032343, 0x2f072343, 0x030803e5, 0xaf000000,
};

static bool mem_read(void *opaque, uint32_t dva, void *buf, size_t len)
{
    const uint8_t *bytes = (const uint8_t *)quad_vertex_pds;
    size_t off = dva - PDS_BASE;

    (void)opaque;
    if (dva < PDS_BASE || off + len > 0x100) {
        return false;
    }
    memset(buf, 0, len);
    if (off < sizeof(quad_vertex_pds)) {
        memcpy(buf, bytes + off, MIN(len, sizeof(quad_vertex_pds) - off));
    }
    return true;
}

static void test_vertex_fetch(void)
{
    SGXMem mem = { .read = mem_read };
    PDSResult res;

    g_assert_true(pds_run(&mem, PDS_BASE, 12, 3, 0, &res));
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

static void test_unreadable_program(void)
{
    SGXMem mem = { .read = mem_read };
    PDSResult res;

    g_assert_false(pds_run(&mem, 0x1000, 12, 0, 0, &res));
}

int main(int argc, char **argv)
{
    g_test_init(&argc, &argv, NULL);
    g_test_add_func("/sgx/pds/vertex-fetch", test_vertex_fetch);
    g_test_add_func("/sgx/pds/unreadable", test_unreadable_program);
    return g_test_run();
}
