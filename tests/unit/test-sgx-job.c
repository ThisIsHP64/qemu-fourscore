/*
 * unit tests of the render job derivation: a render packet's vdm stream, code bases and end of tile
 * state, on words copied from a captured coreanimation render (render 99 of the lock screen capture)
 */
#include "qemu/osdep.h"
#include "../../hw/arm/s5l8930/sgx/job.h"

#define PACKET 0x8480e080u
#define CMD    0x84834000u
#define PDS    0x9808c000u
#define CODE   0x94000000u

typedef struct Region {
    uint32_t dva;
    const uint32_t *words;
    uint32_t count;
} Region;

typedef struct Fake {
    const Region *regions;
    uint32_t count;
} Fake;

static const uint32_t packet_cmd[] = { CMD };
static const uint32_t packet_vdm[] = { 0x90000000 };
static const uint32_t cmd_event[] = { PDS, 4 };
/* pixel event pds: 16 data dwords, then its code */
static const uint32_t pixel_event[] = {
    0x00004e02, 0x00000000, 0x00004f02, 0x08000000, 0x0007f800, 0x10000000, 0x07f80000, 0x08000000,
    0x00000000, 0x18000000, 0x00005602, 0x20000000, 0x00000008, 0x00000002, 0x00000004, 0x00000000,
    0xcf821070, 0x8700c100, 0x90000005, 0x07000305, 0xaf000000, 0xcf821470, 0x8700c100, 0x90000013,
    0xf7800b70, 0xcf08c070, 0xc70ac030, 0xf7800b70, 0xcf0cc070, 0xc760c030, 0xf7811970, 0xcf0ec070,
    0xc760c030, 0x07603605, 0xaf000000, 0xcf821870, 0x8700c100, 0x90000017, 0x07040385, 0xaf000000,
};
static const uint32_t task_a[] = { 0x00000000, 0xf8348000 };
static const uint32_t task_eot[] = {
    0x00000000, 0xfca00000, 0x003bf27f, 0xfca00010, 0x005f8000, 0xfca000f0,
    0x00600000, 0xfca38000, 0x04200080, 0xfb200000, 0x01208180, 0xfb240000,
};
static const uint32_t task_b[] = { 0x00000000, 0xfca00000, 0x81200000, 0xfb260000 };

#define R(addr, arr) { addr, arr, ARRAY_SIZE(arr) }

static const Region all[] = {
    R(PACKET + SGX_PACKET_CMD_WORD, packet_cmd), R(PACKET + SGX_PACKET_VDM_WORD, packet_vdm),
    R(CMD + SGX_CMD_PIXEL_EVENT, cmd_event), R(PDS, pixel_event),
    R(CODE + 0x4e0, task_a), R(CODE + 0x560, task_eot), R(CODE + 0x4f0, task_b),
};

static bool fake_read(void *opaque, uint32_t dva, void *buf, size_t len)
{
    const Fake *f = opaque;
    uint8_t *out = buf;

    for (size_t i = 0; i < len; i++) {
        bool found = false;

        for (uint32_t r = 0; r < f->count && !found; r++) {
            const Region *g = &f->regions[r];
            uint32_t off = dva + i - g->dva;

            if (dva + i >= g->dva && off < g->count * 4) {
                out[i] = ((const uint8_t *)g->words)[off];
                found = true;
            }
        }
        if (!found) {
            return false;
        }
    }
    return true;
}

static void code_bases(uint32_t regs[SGX_CODE_BASES])
{
    memset(regs, 0, SGX_CODE_BASES * sizeof(regs[0]));
    regs[2] = CODE >> 7;
}

static void test_capture_render(void)
{
    Fake fake = { all, ARRAY_SIZE(all) };
    SGXMem mem = { .opaque = &fake, .read = fake_read };
    uint32_t regs[SGX_CODE_BASES];
    SGXRenderJob job;

    code_bases(regs);
    g_assert_true(sgx_job_from_packet(&mem, PACKET, regs, &job));
    g_assert_cmphex(job.vdm_start, ==, 0x90000000);
    g_assert_cmphex(job.code_base[2], ==, CODE);
    g_assert_cmphex(job.pbe[0], ==, 0);
    g_assert_cmphex(job.pbe[1], ==, 0x003bf27f);
    g_assert_cmphex(job.pbe[2], ==, 0x01ff8000);
    g_assert_cmphex(job.pbe[3], ==, 0xe0000000);
    g_assert_cmpuint(sgx_job_width(&job), ==, 640);
    g_assert_cmpuint(sgx_job_height(&job), ==, 960);
}

static void test_missing_command_block(void)
{
    static const uint32_t none[] = { 0 };
    Region regions[ARRAY_SIZE(all)];
    Fake fake = { regions, ARRAY_SIZE(all) };
    SGXMem mem = { .opaque = &fake, .read = fake_read };
    uint32_t regs[SGX_CODE_BASES];
    SGXRenderJob job;

    memcpy(regions, all, sizeof(all));
    regions[0].words = none;
    regions[0].count = 1;
    code_bases(regs);
    g_assert_false(sgx_job_from_packet(&mem, PACKET, regs, &job));
}

static void test_end_of_tile_program_not_mapped(void)
{
    /* without the programs the pixel event starts nothing that emits four words */
    Fake fake = { all, 4 };
    SGXMem mem = { .opaque = &fake, .read = fake_read };
    uint32_t regs[SGX_CODE_BASES];
    SGXRenderJob job;

    code_bases(regs);
    g_assert_false(sgx_job_from_packet(&mem, PACKET, regs, &job));
}

static void test_wrong_code_base(void)
{
    Fake fake = { all, ARRAY_SIZE(all) };
    SGXMem mem = { .opaque = &fake, .read = fake_read };
    uint32_t regs[SGX_CODE_BASES];
    SGXRenderJob job;

    code_bases(regs);
    regs[2] = 0;
    g_assert_false(sgx_job_from_packet(&mem, PACKET, regs, &job));
}

int main(int argc, char **argv)
{
    g_test_init(&argc, &argv, NULL);
    g_test_add_func("/sgx/job/capture-render", test_capture_render);
    g_test_add_func("/sgx/job/missing-command-block", test_missing_command_block);
    g_test_add_func("/sgx/job/end-of-tile-not-mapped", test_end_of_tile_program_not_mapped);
    g_test_add_func("/sgx/job/wrong-code-base", test_wrong_code_base);
    return g_test_run();
}
