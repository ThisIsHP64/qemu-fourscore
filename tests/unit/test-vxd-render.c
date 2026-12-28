/*
 * fourscore vxd375: finding slice nal units from the kernel's bitstream records
 *
 * the render code is built in here whole so its static helpers can be driven against a fake
 * device memory: the bitstream records point just past each unit's first bytes, and the avcc
 * length in front of the unit says where it ends.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "../../hw/arm/s5l8930/vxd375-render.c"

/* device addresses BASE .. BASE + sizeof(mem) are mapped, everything else is not */
#define BASE        0x00100000u
#define MEM_SIZE    (256u << 10)

static uint8_t mem[MEM_SIZE];

uint32_t s5l8930_vxd_read(uint32_t pd, uint32_t dva, void *buf, uint32_t len)
{
    uint32_t got;

    if (dva < BASE || dva >= BASE + MEM_SIZE) {
        return 0;
    }
    got = MIN(len, BASE + MEM_SIZE - dva);
    memcpy(buf, mem + (dva - BASE), got);
    return got;
}

uint32_t s5l8930_vxd_write(uint32_t pd, uint32_t dva, const void *buf, uint32_t len)
{
    return 0;
}

uint32_t s5l8930_vxd_page_directory(S5L8930VXDState *s)
{
    return 0;
}

uint32_t s5l8930_vxd_read_kernel(uint32_t va, void *buf, uint32_t len)
{
    return 0;
}

/*
 * lays out one avcc unit at device address unit (its length word sits just in front) with first
 * byte header and the rest a counting pattern, then returns where the kernel's record would point
 */
static uint32_t put_unit(uint32_t unit, uint32_t len, uint8_t header, uint32_t skip)
{
    uint8_t *p = mem + (unit - BASE);

    stl_be_p(p - 4, len);
    p[0] = header;
    for (uint32_t i = 1; i < len; i++) {
        p[i] = (uint8_t)(i * 7 + 1);
    }
    return unit + skip;
}

/* the recovered annex b bytes must be a start code and then the unit exactly */
static void check_unit(GByteArray *out, uint32_t unit, uint32_t len)
{
    static const uint8_t start[4] = { 0, 0, 0, 1 };

    g_assert_cmpuint(out->len, ==, 4 + len);
    g_assert_cmpmem(out->data, 4, start, 4);
    g_assert_cmpmem(out->data + 4, len, mem + (unit - BASE), len);
}

static void test_exact_end(void)
{
    g_autoptr(GByteArray) out = g_byte_array_new();
    uint32_t unit = BASE + 0x100, len = 3000;
    uint32_t addr = put_unit(unit, len, 0x41, 5);
    uint32_t recs[1][2] = { { addr, unit + len - addr } };

    g_assert_cmpuint(vxd_recover_nal(0, recs, 1, out), ==, 1);
    check_unit(out, unit, len);
}

/* a record may also point at the unit's first byte, right behind its length */
static void test_record_at_unit_start(void)
{
    g_autoptr(GByteArray) out = g_byte_array_new();
    uint32_t unit = BASE + 0x100, len = 21143;
    uint32_t addr = put_unit(unit, len, 0x41, 0);
    uint32_t recs[1][2] = { { addr, len } };

    g_assert_cmpuint(vxd_recover_nal(0, recs, 1, out), ==, 1);
    check_unit(out, unit, len);
}

/* a slice of 64 KiB or more: the record's size is clamped and the unit runs on past its end */
static void test_clamped_record(void)
{
    g_autoptr(GByteArray) out = g_byte_array_new();
    uint32_t unit = BASE + 0x100, len = 100000;
    uint32_t addr = put_unit(unit, len, 0x65, 6);
    uint32_t recs[1][2] = { { addr, VXD_REC_SIZE_CLAMPED } };

    g_assert_cmpuint(vxd_recover_nal(0, recs, 1, out), ==, 1);
    check_unit(out, unit, len);
}

/* past a clamped record the length is only trusted ahead of a slice header */
static void test_clamped_needs_slice_header(void)
{
    g_autoptr(GByteArray) out = g_byte_array_new();
    uint32_t unit = BASE + 0x100, len = 100000;
    /* forbidden bit set, and then a parameter set type: neither starts a slice */
    uint32_t addr = put_unit(unit, len, 0xe5, 6);
    uint32_t recs[1][2] = { { addr, VXD_REC_SIZE_CLAMPED } };

    g_assert_cmpuint(vxd_recover_nal(0, recs, 1, out), ==, 0);
    addr = put_unit(unit, len, 0x67, 6);
    recs[0][0] = addr;
    g_assert_cmpuint(vxd_recover_nal(0, recs, 1, out), ==, 0);
    g_assert_cmpuint(out->len, ==, 0);
}

/* below the clamp the record's end is exact, so a unit running past it is not this record's */
static void test_unclamped_must_match(void)
{
    g_autoptr(GByteArray) out = g_byte_array_new();
    uint32_t unit = BASE + 0x100, len = 3000;
    uint32_t addr = put_unit(unit, len, 0x41, 5);
    uint32_t recs[1][2] = { { addr, 1000 } };

    g_assert_cmpuint(vxd_recover_nal(0, recs, 1, out), ==, 0);
    g_assert_cmpuint(out->len, ==, 0);
}

/* one unit split over several records ends where the last one ends */
static void test_unit_over_records(void)
{
    g_autoptr(GByteArray) out = g_byte_array_new();
    uint32_t unit = BASE + 0x100, len = 5000;
    uint32_t addr = put_unit(unit, len, 0x41, 4);
    uint32_t recs[2][2] = { { addr, 2000 }, { addr + 2000, unit + len - addr - 2000 } };

    g_assert_cmpuint(vxd_recover_nal(0, recs, 2, out), ==, 2);
    check_unit(out, unit, len);
}

/* a vxd390 stream in short: the picture setup, the row stride, and one slice */
#define V390_OPMODE 0x10211000u
#define V390_SIZE   ((368u - 1) << 12 | (640u - 1))

static uint32_t v390_stream(uint32_t *w, uint32_t addr, uint32_t size)
{
    uint32_t n = 0;

    w[n++] = 0x90000000;
    w[n++] = 0x50051000;
    w[n++] = V390_SIZE;
    w[n++] = V390_SIZE;
    w[n++] = V390_OPMODE;
    w[n++] = 0x4fe000;
    w[n++] = 0x538000;
    w[n++] = 0x5002103c;
    w[n++] = 0;
    w[n++] = 640;
    w[n++] = 0xb0000001;
    w[n++] = 41;
    w[n++] = size;
    w[n++] = 0xa0000000 | size;
    w[n++] = addr;
    w[n++] = 0x60000000;
    return n;
}

static void test_v390_target(void)
{
    uint32_t w[32], n = v390_stream(w, BASE, 1);
    VXDTarget t = { 0 };

    g_assert_true(vxd390_find_target(w, n, V390_OPMODE, 7, &t));
    g_assert_cmpuint(t.pd, ==, 7);
    g_assert_cmpuint(t.width, ==, 640);
    g_assert_cmpuint(t.height, ==, 368);
    g_assert_cmpuint(t.stride, ==, 640);
    g_assert_cmphex(t.luma, ==, 0x4fe000);
    g_assert_cmphex(t.chroma, ==, 0x538000);
    /* the message's operating mode has to be the one of the setup run */
    g_assert_false(vxd390_find_target(w, n, V390_OPMODE + 1, 7, &t));
    /* cut anywhere before the stride's value, the stream describes no surface */
    for (uint32_t cut = 0; cut <= 9; cut++) {
        g_assert_false(vxd390_find_target(w, cut, V390_OPMODE, 7, &t));
    }
    /* a stride below the width or past the largest one is refused */
    w[9] = 576;
    g_assert_false(vxd390_find_target(w, n, V390_OPMODE, 7, &t));
    w[9] = 4096 + 64;
    g_assert_false(vxd390_find_target(w, n, V390_OPMODE, 7, &t));
}

/* a slice of any length ends exactly at its record's end, however long the skipped header is */
static void test_v390_slice(void)
{
    static const uint32_t skips[] = { 0, 4, 200, 2048 };
    uint32_t w[32], unit = BASE + 0x100, len = 100000;

    for (unsigned i = 0; i < ARRAY_SIZE(skips); i++) {
        g_autoptr(GByteArray) out = g_byte_array_new();
        uint32_t addr = put_unit(unit, len, 0x65, skips[i]);
        uint32_t n = v390_stream(w, addr, unit + len - addr);

        g_assert_true(vxd390_gather_slices(0, w, n, out));
        check_unit(out, unit, len);
    }
}

static void test_v390_slice_refused(void)
{
    g_autoptr(GByteArray) out = g_byte_array_new();
    uint32_t w[32], unit = BASE + 0x100, len = 3000, n;
    uint32_t addr = put_unit(unit, len, 0x41, 4);

    /* no slice at all, a cut record, one that ends elsewhere, an empty one, and one past the mapped memory */
    n = v390_stream(w, addr, len - 4);
    g_assert_false(vxd390_gather_slices(0, w, 10, out));
    g_assert_false(vxd390_gather_slices(0, w, 14, out));
    n = v390_stream(w, addr, len - 5);
    g_assert_false(vxd390_gather_slices(0, w, n, out));
    n = v390_stream(w, addr, 0);
    g_assert_false(vxd390_gather_slices(0, w, n, out));
    n = v390_stream(w, BASE + MEM_SIZE + 0x10000, len);
    g_assert_false(vxd390_gather_slices(0, w, n, out));
    n = v390_stream(w, 0xfffffff0, 0x0fffffff);
    g_assert_false(vxd390_gather_slices(0, w, n, out));
    g_assert_cmpuint(out->len, ==, 0);
}

/* random words around the markers never read outside the stream; the sanitizers watch */
static void test_v390_damaged(void)
{
    static const uint32_t marks[] = { 0x50051000, 0x5002103c, 0xb0000001, 0xa0000100, V390_OPMODE, BASE + 0x100 };

    for (int round = 0; round < 20000; round++) {
        uint32_t n = g_test_rand_int_range(1, 40);
        g_autofree uint32_t *w = g_new(uint32_t, n);
        g_autoptr(GByteArray) out = g_byte_array_new();
        VXDTarget t = { 0 };

        for (uint32_t i = 0; i < n; i++) {
            w[i] = g_test_rand_bit() ? marks[g_test_rand_int_range(0, ARRAY_SIZE(marks))]
                                     : (uint32_t)g_test_rand_int();
        }
        if (vxd390_find_target(w, n, V390_OPMODE, 0, &t)) {
            g_assert_cmpuint(t.width, <=, t.stride);
            g_assert_cmpuint(t.stride, <=, VXD390_STRIDE_MAX);
        }
        vxd390_gather_slices(0, w, n, out);
        g_assert_cmpuint(out->len, <=, 8 * MEM_SIZE);
    }
}

int main(int argc, char **argv)
{
    g_test_init(&argc, &argv, NULL);
    g_test_add_func("/vxd-render/exact-end", test_exact_end);
    g_test_add_func("/vxd-render/record-at-unit-start", test_record_at_unit_start);
    g_test_add_func("/vxd-render/clamped-record", test_clamped_record);
    g_test_add_func("/vxd-render/clamped-needs-slice-header", test_clamped_needs_slice_header);
    g_test_add_func("/vxd-render/unclamped-must-match", test_unclamped_must_match);
    g_test_add_func("/vxd-render/unit-over-records", test_unit_over_records);
    g_test_add_func("/vxd-render/vxd390/target", test_v390_target);
    g_test_add_func("/vxd-render/vxd390/slice", test_v390_slice);
    g_test_add_func("/vxd-render/vxd390/slice-refused", test_v390_slice_refused);
    g_test_add_func("/vxd-render/vxd390/damaged", test_v390_damaged);
    return g_test_run();
}
