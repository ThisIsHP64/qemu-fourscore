/*
 * unit tests of the render job derivation: a render packet's vdm stream, code bases and end of tile
 * state, on words copied from a captured coreanimation render (render 99 of the lock screen capture)
 */
#include "qemu/osdep.h"
#include "../../hw/arm/s5l8930/sgx/job.h"
#include "../../hw/arm/s5l8930/sgx/pbe.h"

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

/* the same for the sgx543, from a render of ios 7's setup */
#define PACKET_543  0x84810200u
#define DETAILS_543 0x848dc000u
#define PDS_543     0x98044000u
#define CODE_543    0x94012000u

static const uint32_t packet543_details[] = { DETAILS_543 };
static const uint32_t packet543_vdm[] = { 0x90008000 };
static const uint32_t details543_base[] = { 0x98000000 };
static const uint32_t details543_samples[] = { 0 };
static const uint32_t details543_zls[] = { 0, 0, 0, 0, 0, 0x3f800000 };
static const uint32_t details543_event[] = { PDS_543, 5 };
static const uint32_t pixel_event_543[84] = {
    0x00003282, 0x00000000, 0x00003482, 0x00000000, 0x00003202, 0x00000000, 0x00000000, 0xffff0000,
    0x000000ff, 0x0000ff00, 0x000000ff, 0x0000ff00, 0x00000100, 0x00020000, 0xfffeffff, 0x00000000,
    0x00030000, 0x00000000, 0x00000000, 0x00000000, 0x9380000c, 0xcf800630, 0xcf800870, 0xf7700070,
    0xcf086070, 0xc7606030, 0xcf800a70, 0xf7700070, 0xcf0a6070, 0xc7606030, 0x07600b05, 0xaf000000,
    0x94800014, 0xcf0c8270, 0x8700c100, 0xcf800c70, 0xc70e6070, 0x100010e0, 0x07018185, 0xaf000000,
    0x07041185, 0xaf000000,
};
static const uint32_t task543_a[] = { 0x00000000, 0xfa440700, 0x00000000, 0xf8348000 };
static const uint32_t task543_b[] = {
    0x00000000, 0xfa440700, 0x00000000, 0xfca00000, 0x00200000, 0xfca00000, 0x81200000, 0xfb260000,
};
static const uint32_t task543_eot[] = {
    0x00000000, 0xfa440700, 0x00110000, 0xfca00000, 0x00200000, 0xfca38000, 0x004001ff, 0xfca00000,
    0x00600000, 0xfca00000, 0x00800000, 0xfca00000, 0x00a6f27f, 0xfca00020, 0x01200082, 0xfb240000,
};

static const Region all_543[] = {
    R(CODE_543 + 0x1a40, task543_eot), R(PACKET_543 + SGX543_PACKET_DETAILS_WORD, packet543_details),
    R(PACKET_543 + SGX543_PACKET_VDM_WORD, packet543_vdm), R(DETAILS_543 + SGX543_DETAILS_ZLS_CTL, details543_zls),
    R(DETAILS_543 + SGX543_DETAILS_PIXEL_EVENT, details543_event), R(PDS_543, pixel_event_543),
    R(DETAILS_543 + SGX543_DETAILS_BASE, details543_base), R(DETAILS_543 + SGX543_DETAILS_SAMPLES, details543_samples),
    R(CODE_543 + 0x1900, task543_a), R(CODE_543 + 0x1940, task543_b),
};

static void test_543_capture_render(void)
{
    Fake f = { all_543, ARRAY_SIZE(all_543) };
    SGXMem mem = { .opaque = &f, .read = fake_read };
    uint32_t regs[SGX_CODE_BASES] = { 0 };
    SGXRenderJob job;
    const char *why;

    regs[2] = CODE_543 >> 6;
    g_assert_true(sgx543_job_from_packet(&mem, PACKET_543, regs, &job, &why));
    g_assert_cmpint(job.core, ==, SGX_CORE_543);
    g_assert_cmphex(job.vdm_start, ==, 0x90008000);
    g_assert_cmphex(job.pbe[3], ==, 0xe0000000);
    g_assert_cmpuint(sgx_job_width(&job), ==, 640);
    g_assert_cmpuint(sgx_job_height(&job), ==, 1136);
    g_assert_cmpuint(sgx_pbe_pitch(job.pbe[2]), ==, 1024);
    g_assert_cmpfloat(job.zls.bg_depth, ==, 1.0f);
    g_assert_cmphex(job.zls.ctl, ==, 0);
    g_assert_cmpuint(job.scale, ==, 1);

    /* the end of tile task unmapped, then each other block */
    for (uint32_t skip = 0; skip < 8; skip++) {
        Region some[ARRAY_SIZE(all_543)];

        memcpy(some, all_543, sizeof(some));
        some[skip].count = 0;
        f.regions = some;
        why = NULL;
        g_assert_false(sgx543_job_from_packet(&mem, PACKET_543, regs, &job, &why));
        g_assert_nonnull(why);
    }
}

/* the words of the gl probe's renders with a depth buffer: depth alone, with a stencil, and at 4x multisampling */
static void test_543_depth_and_samples(void)
{
    static const struct {
        uint32_t zls[6], samples, ctl, depth, stencil, scale;
        bool dropped;
    } cases[] = {
        { { 0x15100c, 0xa6000, 0xa6000, 0, 0, 0x3f800000 }, 0, SGX_ZLS_ON, 0x980a6000, 0, 1 },
        { { 0x15500e, 0xa6000, 0xa6000, 0, 0, 0x3f800000 }, 0, SGX_ZLS_ON | SGX_ZLS_DEPTH_LOAD, 0x980a6000, 0, 1 },
        { { 0x17100c, 0xc1000, 0xc1000, 0xc5001, 0xc5001, 0x3f800000 }, 0, SGX_ZLS_ON | SGX_ZLS_STENCIL_STORE,
          0x980c1000, 0x980c5000, 1 },
        { { 0x17700e, 0xc1000, 0xc1000, 0xc5001, 0xc5001, 0x3f800000 }, 0,
          SGX_ZLS_ON | SGX_ZLS_DEPTH_LOAD | SGX_ZLS_STENCIL_LOAD | SGX_ZLS_STENCIL_STORE, 0x980c1000, 0x980c5000, 1 },
        { { 0x15101c, 0x4000, 0x4000, 0, 0, 0x3f800000 }, 2, SGX_ZLS_ON, 0x98004000, 0, 2 },
        { { 0x111008, 0x12000, 0x12000, 0, 0, 0x3f800000 }, 0, SGX_ZLS_ON, 0x98012000, 0, 1, true },
    };
    uint32_t regs[SGX_CODE_BASES] = { 0 }, odd = 1;
    Region some[ARRAY_SIZE(all_543)];
    Fake f = { some, ARRAY_SIZE(some) };
    SGXMem mem = { .opaque = &f, .read = fake_read };
    SGXRenderJob job;
    const char *why;

    regs[2] = CODE_543 >> 6;
    memcpy(some, all_543, sizeof(some));
    for (size_t i = 0; i < ARRAY_SIZE(cases); i++) {
        some[3].words = cases[i].zls;
        some[7].words = &cases[i].samples;
        g_assert_true(sgx543_job_from_packet(&mem, PACKET_543, regs, &job, &why));
        g_assert_cmphex(job.zls.ctl, ==, cases[i].ctl);
        g_assert_cmphex(job.zls.depth, ==, cases[i].depth);
        g_assert_cmphex(job.zls.stencil, ==, cases[i].stencil);
        g_assert_cmpint(job.zls.depth_dropped, ==, cases[i].dropped);
        g_assert_cmpuint(job.scale, ==, cases[i].scale);
    }
    some[7].words = &odd;
    g_assert_false(sgx543_job_from_packet(&mem, PACKET_543, regs, &job, &why));
}

/* the resolve of a 4x render: a grid of 4 x 4 tiles of 32 pixels, twice the 64 x 64 target */
static void test_543_transfer(void)
{
    static const uint32_t packet[] = {
        0x02000000, 0x00000300, 0x3f800000, 0x00000002, 0x00000200, 0x00000100, 0x8c000000, 0x00000000,
        0x00000088, PDS_543, 0x00000005, 0x00004000, 0x00000000, 0x00030003,
    };
    static const uint32_t eot[] = {
        0x00000000, 0xfa440700, 0x00010000, 0xfca00000, 0x0020001f, 0xfca00000, 0x00400000, 0xfca00000,
        0x00600000, 0xfca00000, 0x00800000, 0xfca00000, 0x00a3f03f, 0xfca00000, 0x01200082, 0xfb240000,
    };
    uint32_t words[ARRAY_SIZE(packet)], regs[SGX_CODE_BASES] = { 0 }, block[17] = { 0 };
    Region some[ARRAY_SIZE(all_543) + 1] = { 0 };
    Fake f = { some, ARRAY_SIZE(some) };
    SGXMem mem = { .opaque = &f, .read = fake_read };
    SGXRenderJob job;
    const char *why;

    regs[2] = CODE_543 >> 6;
    memcpy(some, all_543, sizeof(all_543));
    memcpy(words, packet, sizeof(words));
    some[0].words = eot;
    some[1] = (Region){ PACKET_543, words, ARRAY_SIZE(words) };
    g_assert_true(sgx543_job_from_transfer(&mem, PACKET_543, regs, &job, &why));
    g_assert_cmpint(job.core, ==, SGX_CORE_543);
    g_assert_cmpuint(job.kind, ==, SGX_JOB_TRANSFER);
    g_assert_cmphex(job.xfer_bg, ==, 0x8c000000);
    g_assert_cmphex(job.xfer_stream, ==, 0x8c000200);
    g_assert_cmpuint(sgx_job_width(&job), ==, 64);
    g_assert_cmpuint(sgx_job_frame_width(&job), ==, 128);
    g_assert_cmpuint(sgx_job_downscale(&job), ==, 2);

    /* corners as far apart as the target make the same grid a copy, and corners decide where the grid is odd too */
    some[2] = (Region){ 0x8c000000, block, ARRAY_SIZE(block) };
    block[11] = 0x40004000;
    block[13] = 0x44004000;
    block[15] = 0x40004400;
    g_assert_true(sgx543_job_from_transfer(&mem, PACKET_543, regs, &job, &why));
    g_assert_cmpuint(sgx_job_downscale(&job), ==, 1);
    g_assert_cmpuint(sgx_job_frame_width(&job), ==, 64);
    block[13] = 0x48004000;
    block[15] = 0x40004800;
    words[13] = 0x00040003;
    g_assert_true(sgx543_job_from_transfer(&mem, PACKET_543, regs, &job, &why));
    g_assert_cmpuint(sgx_job_downscale(&job), ==, 2);
    g_assert_cmpuint(sgx_job_frame_width(&job), ==, 128);

    /* the grid of a plain copy, one smaller than the target, and no objects */
    words[13] = 0x00010001;
    some[2] = (Region){ 0 };
    g_assert_true(sgx543_job_from_transfer(&mem, PACKET_543, regs, &job, &why));
    g_assert_cmpuint(sgx_job_downscale(&job), ==, 1);
    words[13] = 0;
    g_assert_false(sgx543_job_from_transfer(&mem, PACKET_543, regs, &job, &why));
    words[13] = 0x00010001;
    words[0] = words[4] = 0;
    g_assert_false(sgx543_job_from_transfer(&mem, PACKET_543, regs, &job, &why));
    g_assert_nonnull(why);
}

static void test_543_end_of_tile_words(void)
{
    static const uint32_t swap_chain[SGX543_PBE_WORDS] = { 0x00110000, 0xe0000000, 0x1ff, 0, 0, 0x0046f27f };
    static const uint32_t offscreen[SGX543_PBE_WORDS] = { 0x04010000, 0x98201000, 0x13f, 0, 0, 0x0003f27f };
    uint32_t words[SGX543_PBE_WORDS], pbe[4];

    g_assert_null(sgx543_convert_pbe(swap_chain, pbe));
    g_assert_cmphex(pbe[2] & (SGX_PBE_FRAME_RGBA | SGX_PBE_MEMORY_BGRA), ==,
                    SGX_PBE_FRAME_RGBA | SGX_PBE_MEMORY_BGRA);
    g_assert_false(sgx_pbe_is_blocked(pbe[2]));
    g_assert_null(sgx543_convert_pbe(offscreen, pbe));
    g_assert_cmphex(pbe[2] & (SGX_PBE_FRAME_RGBA | SGX_PBE_MEMORY_BGRA), ==, SGX_PBE_FRAME_RGBA);
    g_assert_true(sgx_pbe_is_blocked(pbe[2]));
    g_assert_cmpuint(sgx_pbe_pitch(pbe[2]), ==, 640);

    /* the four half floats of a render target texture */
    memcpy(words, offscreen, sizeof(words));
    words[0] = 0x09010000;
    g_assert_null(sgx543_convert_pbe(words, pbe));
    g_assert_cmpuint(sgx_pbe_pixel_words(pbe[2]), ==, 2);
    g_assert_true(sgx_pbe_is_twiddled(pbe[2]));

    /* a format bit, a fourth word and a pitch never captured, and no target */
    for (int i = 0; i < 4; i++) {
        memcpy(words, swap_chain, sizeof(words));
        words[0] |= i == 0 ? 1u << 17 : 0;
        words[3] |= i == 1 ? 1 : 0;
        words[2] |= i == 2 ? 0x400 : 0;
        words[1] = i == 3 ? 0 : words[1];
        g_assert_nonnull(sgx543_convert_pbe(words, pbe));
    }
}

int main(int argc, char **argv)
{
    g_test_init(&argc, &argv, NULL);
    g_test_add_func("/sgx/job/capture-render", test_capture_render);
    g_test_add_func("/sgx/job/missing-command-block", test_missing_command_block);
    g_test_add_func("/sgx/job/end-of-tile-not-mapped", test_end_of_tile_program_not_mapped);
    g_test_add_func("/sgx/job/wrong-code-base", test_wrong_code_base);
    g_test_add_func("/sgx/job/543-capture-render", test_543_capture_render);
    g_test_add_func("/sgx/job/543-depth-and-samples", test_543_depth_and_samples);
    g_test_add_func("/sgx/job/543-transfer", test_543_transfer);
    g_test_add_func("/sgx/job/543-end-of-tile-words", test_543_end_of_tile_words);
    return g_test_run();
}
