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

int main(int argc, char **argv)
{
    g_test_init(&argc, &argv, NULL);
    g_test_add_func("/vxd-render/exact-end", test_exact_end);
    g_test_add_func("/vxd-render/record-at-unit-start", test_record_at_unit_start);
    g_test_add_func("/vxd-render/clamped-record", test_clamped_record);
    g_test_add_func("/vxd-render/clamped-needs-slice-header", test_clamped_needs_slice_header);
    g_test_add_func("/vxd-render/unclamped-must-match", test_unclamped_must_match);
    g_test_add_func("/vxd-render/unit-over-records", test_unit_over_records);
    return g_test_run();
}
