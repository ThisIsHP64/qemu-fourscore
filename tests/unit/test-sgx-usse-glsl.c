/*
 * differential tests of the gpu usse interpreter (hw/arm/s5l8930/sgx/vk/glsl) against the c one: random
 * programs of mostly valid instruction words run on both, and every register file, predicate, index, moe,
 * clip and status word must come out the same. lone instances and 2x2 quads (derivatives, samples with
 * implicit lod) are both covered; texture samples go to the same deterministic stub on both sides. the
 * transcendental ops (frcp, frsq, flog2, fexp2, fsqrt, fsin, fcos) are compared with a tolerance, since the
 * gpu's versions are not libm's. the tests run on the software device and skip without one
 */
#include "qemu/osdep.h"
#include <math.h>
#include "../../hw/arm/s5l8930/sgx/usse-exec.h"
#include "../../hw/arm/s5l8930/sgx/vk/vk-context.h"
#include "../../hw/arm/s5l8930/sgx/vk/usse-shader.h"

#define STRIDE 560u
#define OFF_P 512u
#define OFF_IDX 516u
#define OFF_ALPHA 518u
#define OFF_CLIP 522u
#define OFF_FC 530u
#define OFF_MOE_INC 532u
#define OFF_MOE_SWZF 536u
#define OFF_MOE_SWZ 540u
#define OFF_MOE_BASE 544u
#define OFF_FACING 548u
#define OFF_KILLED 549u
#define OFF_STATUS 550u
#define OFF_EMITS 551u
#define PROG_HEADER 8u
#define MAX_PROG 48u
#define LANES 256u

static const char harness_prefix[] =
    "layout(local_size_x = 64) in;\n"
    "layout(std430, binding = 0) buffer State { uint st[]; };\n"
    "layout(std430, binding = 1) readonly buffer Prog { uint prog[]; };\n"
    "uvec2 usse_fetch(uint i)\n"
    "{\n"
    "    return uvec2(prog[8u + 2u * i], prog[9u + 2u * i]);\n"
    "}\n"
    /* the same stub as sample_stub below */
    "bool usse_texture_sample(uint state[4], uint dim, vec3 coord, int lod_mode, float lod, float grad[6],\n"
    "                         bool has_grad, bool raw, out uint res[4], out uint count)\n"
    "{\n"
    "    precise float a = coord.x * 2.0;\n"
    "    precise float a2 = a + coord.y;\n"
    "    precise float b = grad[0] - grad[4];\n"
    "    precise float b2 = b + lod;\n"
    "    res[0] = floatBitsToUint(a2);\n"
    "    res[1] = floatBitsToUint(b2);\n"
    "    res[2] = state[0] ^ (dim | uint(lod_mode) << 4 | (has_grad ? 256u : 0u) | (raw ? 512u : 0u));\n"
    "    precise float d = coord.z + grad[3];\n"
    "    res[3] = floatBitsToUint(d);\n"
    "    count = (state[1] & 3u) + 1u;\n"
    "    return (state[2] & 0xffu) != 0xffu;\n"
    "}\n";

static const char harness_suffix[] =
    "void main()\n"
    "{\n"
    "    uint b = gl_GlobalInvocationID.x * 560u;\n"
    "    usse_state_init();\n"
    "    for (uint i = 0u; i < USSE_FILE; i++) {\n"
    "        for (uint f = 0u; f < 4u; f++) {\n"
    "            usse_regs[f * USSE_FILE + i] = st[b + f * 128u + i];\n"
    "        }\n"
    "    }\n"
    "    for (uint i = 0u; i < 4u; i++) {\n"
    "        usse_regs[USSE_I + i] = st[b + 124u + i];\n"
    "        usse_p[i] = st[b + 512u + i] != 0u;\n"
    "    }\n"
    "    usse_facing = st[b + 548u];\n"
    "    usse_prog_count = prog[0];\n"
    "    usse_prog_entry = prog[1];\n"
    "    usse_prog_phase1 = prog[2];\n"
    "    usse_prog_code_base = prog[3];\n"
    "    usse_prog_base_va = prog[4];\n"
    "    usse_run();\n"
    "    for (uint i = 0u; i < USSE_FILE; i++) {\n"
    "        for (uint f = 0u; f < 4u; f++) {\n"
    "            st[b + f * 128u + i] = usse_regs[f * USSE_FILE + i];\n"
    "        }\n"
    "    }\n"
    "    for (uint i = 0u; i < 4u; i++) {\n"
    "        st[b + 124u + i] = usse_regs[USSE_I + i];\n"
    "        st[b + 512u + i] = usse_p[i] ? 1u : 0u;\n"
    "        st[b + 518u + i] = uint(usse_c10_alpha[i]);\n"
    "        st[b + 532u + i] = uint(usse_moe_inc[i]);\n"
    "        st[b + 536u + i] = usse_moe_swizzle[i] ? 1u : 0u;\n"
    "        st[b + 540u + i] = usse_moe_swz[i];\n"
    "        st[b + 544u + i] = usse_moe_base[i];\n"
    "    }\n"
    "    st[b + 516u] = usse_idx[0];\n"
    "    st[b + 517u] = usse_idx[1];\n"
    "    for (uint i = 0u; i < 8u; i++) {\n"
    "        st[b + 522u + i] = usse_clip[i];\n"
    "    }\n"
    "    st[b + 530u] = usse_fc_c10 ? 1u : 0u;\n"
    "    st[b + 531u] = usse_fc_efo_f16 ? 1u : 0u;\n"
    "    st[b + 549u] = usse_killed ? 1u : 0u;\n"
    "    st[b + 550u] = usse_status;\n"
    "    st[b + 551u] = usse_emits;\n"
    "}\n";

static bool sample_stub(void *opaque, const USSESampleRequest *req, uint32_t out[4], uint32_t *count)
{
    volatile float a = req->coord[0] * 2.0f;
    volatile float a2 = a + req->coord[1];
    volatile float b = req->grad[0] - req->grad[4];
    volatile float b2 = b + req->lod;
    volatile float d = req->coord[2] + req->grad[3];
    float f[3] = { a2, b2, d };
    uint32_t u[3];

    memcpy(u, f, sizeof(u));
    out[0] = u[0];
    out[1] = u[1];
    out[2] = req->state[0] ^ (req->dim | (uint32_t)req->lod_mode << 4 | (req->has_grad ? 256u : 0u) |
                              (req->raw ? 512u : 0u));
    out[3] = u[2];
    *count = (req->state[1] & 3) + 1;
    return (req->state[2] & 0xff) != 0xff;
}

static uint64_t rng_state;

static uint32_t rnd(void)
{
    rng_state ^= rng_state << 13;
    rng_state ^= rng_state >> 7;
    rng_state ^= rng_state << 17;
    return (uint32_t)rng_state;
}

static uint32_t set_bits(uint32_t v, int lo, int hi, uint32_t x)
{
    uint32_t mask = (hi - lo == 31 ? 0xffffffffu : ((1u << (hi - lo + 1)) - 1)) << lo;

    return (v & ~mask) | (x << lo & mask);
}

/* the transcendental forms, compared with a tolerance */
static bool is_transcendental(uint64_t w)
{
    uint32_t hi = (uint32_t)(w >> 32), lo = (uint32_t)w, op = hi >> 27;

    if (op == 0x01) {
        return true;
    }
    if (op == 0x1b) {
        uint32_t sec = hi >> 6 & 0xf;

        return sec >= 5 && sec <= 10;
    }
    if (op == 0x09 || op == 0x0f) {
        uint32_t alu = lo >> 14 & 0x3f;

        return (alu >> 4 & 3) == 0 && (alu & 0xf) >= 4 && (alu & 0xf) <= 7;
    }
    return false;
}

/*
 * one instruction of a class with small register numbers and mostly plain banks, so most programs run to
 * their end instead of stopping at a register out of range. the rest of the word is random
 */
static uint64_t gen_word(uint32_t op, bool allow_transcendental)
{
    for (;;) {
        uint32_t lo = rnd(), hi = rnd();
        uint64_t w;

        hi = set_bits(hi, 27, 31, op);
        lo = set_bits(lo, 21, 27, rnd() % 20);
        hi = set_bits(hi, 0, 1, rnd() % 3);
        hi = set_bits(hi, 19, 19, rnd() % 8 == 0);
        lo = set_bits(lo, 7, 13, rnd() % 20);
        lo = set_bits(lo, 30, 31, rnd() % 4);
        hi = set_bits(hi, 17, 17, rnd() % 8 == 0);
        lo = set_bits(lo, 0, 6, rnd() % 20);
        lo = set_bits(lo, 28, 29, rnd() % 4);
        hi = set_bits(hi, 16, 16, rnd() % 8 == 0);
        lo = set_bits(lo, 14, 20, rnd() % 20);
        if (rnd() % 4) {
            hi = set_bits(hi, 24, 26, 0);
        }
        hi = set_bits(hi, 12, 15, rnd() % 4);
        if (op == 0x1f) {
            /* the special class without branches (their targets would mostly leave the program) */
            static const uint32_t groups[] = { 1, 2, 3, 4, 6, 7 };

            hi = set_bits(hi, 20, 22, groups[rnd() % 6]);
        }
        if (op == 0x1d || op == 0x1e) {
            hi = set_bits(hi, 10, 11, 1);  /* local memory: global memory is the cpu's */
        }
        w = (uint64_t)hi << 32 | lo;
        if (allow_transcendental || !is_transcendental(w)) {
            return w;
        }
    }
}

/* every class the interpreter models; derivatives and samples only in quad programs */
static uint32_t gen_class(bool quad)
{
    static const uint32_t ops[] = { 0x00, 0x01, 0x02, 0x03, 0x05, 0x06, 0x07, 0x08, 0x09, 0x0a, 0x0b, 0x0c, 0x0d,
                                    0x0e, 0x0f, 0x10, 0x11, 0x12, 0x13, 0x14, 0x15, 0x18, 0x19, 0x1a, 0x1b, 0x1d,
                                    0x1e, 0x1f };

    if (quad && rnd() % 4 == 0) {
        return rnd() % 2 ? 0x04 : 0x1c;
    }
    return ops[rnd() % (sizeof(ops) / sizeof(ops[0]))];
}

typedef struct Harness {
    SGXVk *vk;
    SGXVkPipeline pipe[2];  /* lone, quad */
    bool have_quad;
    SGXVkBuffer state, prog;
} Harness;

static bool harness_init(Harness *h, uint32_t file, uint32_t scratch)
{
    char err[1024];

    memset(h, 0, sizeof(*h));
    h->vk = sgx_vk_new(getenv("SGX_VK_DEVICE") ? getenv("SGX_VK_DEVICE") : "cpu", NULL, err, sizeof(err));
    if (!h->vk) {
        g_test_skip(err);
        return false;
    }
    if (!sgx_vk_info(h->vk)->float64) {
        g_test_skip("the device has no shaderFloat64");
        sgx_vk_free(h->vk);
        return false;
    }
    h->have_quad = sgx_vk_info(h->vk)->quad_compute && sgx_vk_info(h->vk)->subgroup >= 4;
    for (int q = 0; q < 2; q++) {
        SGXUsseVariant v = { .file = file, .scratch = scratch, .quad = q == 1, .interpreter = true };
        g_autofree char *src = sgx_usse_shader_source(&v, harness_prefix, harness_suffix);
        uint32_t *spv;
        size_t nwords;

        if (q == 1 && !h->have_quad) {
            break;
        }
        g_assert_nonnull(src);
        if (!sgx_vk_compile(h->vk, q ? "usse-quad" : "usse-lone", src, &spv, &nwords, err, sizeof(err))) {
            g_error("%s", err);
        }
        g_assert_true(sgx_vk_pipeline_init(h->vk, &h->pipe[q], spv, nwords, 2, 0, err, sizeof(err)));
        g_free(spv);
    }
    g_assert_true(sgx_vk_buffer_reserve(h->vk, &h->state, (VkDeviceSize)LANES * STRIDE * 4, err, sizeof(err)));
    g_assert_true(sgx_vk_buffer_reserve(h->vk, &h->prog, (PROG_HEADER + 2 * MAX_PROG) * 4, err, sizeof(err)));
    return true;
}

static void harness_free(Harness *h)
{
    for (int q = 0; q < 2; q++) {
        if (h->pipe[q].pipe) {
            sgx_vk_pipeline_destroy(h->vk, &h->pipe[q]);
        }
    }
    sgx_vk_buffer_destroy(h->vk, &h->state);
    sgx_vk_buffer_destroy(h->vk, &h->prog);
    sgx_vk_free(h->vk);
}

/* random register contents: floats in a modest range, f16 pairs, small integers and raw bits */
static uint32_t rnd_value(void)
{
    uint32_t r = rnd();
    float f;
    uint32_t v;

    switch (r >> 29) {
    case 0:
    case 1:
    case 2:
        f = (float)((int32_t)(rnd() % 40001) - 20000) / 1009.0f;
        memcpy(&v, &f, sizeof(v));
        return v;
    case 3:
        return rnd() & 0x3fff3fffu;
    case 4:
        return rnd() % 600;
    default:
        /*
         * raw bits with the float exponent kept at or below 2^32: no nan or inf inputs, and no products that
         * overflow into inf - inf. nan sign and payload propagation differ between x86 and gpus and no guest
         * program depends on them
         */
        v = rnd();
        if ((v >> 23 & 0xff) > 0x9f) {
            v = (v & ~(0xffu << 23)) | (v >> 23 & 0x7f) << 23;
        }
        return v;
    }
}

static void fill_lane(uint32_t *s)
{
    memset(s, 0, STRIDE * 4);
    for (uint32_t k = 0; k < 512; k++) {
        s[k] = rnd_value();
    }
    for (uint32_t k = 0; k < 4; k++) {
        s[OFF_P + k] = rnd() & 1;
    }
    s[OFF_FACING] = rnd() & 1;
}

static void load_c(USSEState *st, const uint32_t *s)
{
    usse_state_init(st);
    memcpy(st->r, s, 128 * 4);
    memcpy(st->o, s + 128, 128 * 4);
    memcpy(st->pa, s + 256, 128 * 4);
    memcpy(st->sa, s + 384, 128 * 4);
    for (int k = 0; k < 4; k++) {
        st->p[k] = s[OFF_P + k];
    }
    st->facing = s[OFF_FACING];
}

static void store_c(const USSEState *st, USSEStatus status, uint32_t *s)
{
    memcpy(s, st->r, 128 * 4);
    memcpy(s + 128, st->o, 128 * 4);
    memcpy(s + 256, st->pa, 128 * 4);
    memcpy(s + 384, st->sa, 128 * 4);
    for (int k = 0; k < 4; k++) {
        s[OFF_P + k] = st->p[k];
        s[OFF_ALPHA + k] = (uint32_t)(int32_t)st->c10_alpha[k];
        s[OFF_MOE_INC + k] = (uint32_t)st->moe_inc[k];
        s[OFF_MOE_SWZF + k] = st->moe_swizzle[k];
        s[OFF_MOE_SWZ + k] = st->moe_swz[k];
        s[OFF_MOE_BASE + k] = st->moe_base[k];
    }
    s[OFF_IDX] = st->idx[0];
    s[OFF_IDX + 1] = st->idx[1];
    memcpy(s + OFF_CLIP, st->clip, 8 * 4);
    s[OFF_FC] = st->fc_c10;
    s[OFF_FC + 1] = st->fc_efo_f16;
    s[OFF_FACING] = st->facing;
    s[OFF_KILLED] = st->killed;
    s[OFF_STATUS] = status;
    s[OFF_EMITS] = st->emits;
}

static bool half_nan(uint32_t h)
{
    return (h & 0x7c00) == 0x7c00 && (h & 0x3ff);
}

/*
 * exact equality, except that a nan matches any nan and a zero any zero: as an f32 word or per f16 half.
 * x86 and gpus propagate nan signs and payloads differently, the f16 halves of the fuzz's raw inputs
 * include nans, and glibc's fminf / fmaxf do not even agree with each other on the sign of a +0 / -0 tie
 */
static bool same_bits(uint32_t a, uint32_t b)
{
    bool fa = (a >> 23 & 0xff) == 0xff && (a & 0x7fffff), fb = (b >> 23 & 0xff) == 0xff && (b & 0x7fffff);

    if (a == b || (fa && fb) || ((a | b) << 1) == 0) {
        return true;
    }
    for (int i = 0; i < 2; i++) {
        uint32_t ha = a >> (16 * i) & 0xffff, hb = b >> (16 * i) & 0xffff;

        if (ha != hb && !(half_nan(ha) && half_nan(hb)) && ((ha | hb) & 0x7fff) != 0) {
            return false;
        }
    }
    return true;
}

static bool float_close(uint32_t a, uint32_t b)
{
    float x, y;

    if (a == b) {
        return true;
    }
    memcpy(&x, &a, 4);
    memcpy(&y, &b, 4);
    if (isnan(x) && isnan(y)) {
        return true;
    }
    if (isinf(x) || isinf(y)) {
        return false;
    }
    /* the gpu's sin and cos are only accurate to about 2^-11 absolute; the rest to a few ulp */
    return fabsf(x - y) <= 1e-3f + 1e-5f * fmaxf(fabsf(x), fabsf(y));
}

typedef struct Tally {
    uint32_t runs, ok, errors, mismatches;
} Tally;

static void run_case(Harness *h, const SGXVkPipeline *pipe, const uint64_t *words, uint32_t n, bool quad,
                     bool tolerant, Tally *t);

/* fills the lanes from saved ones instead of random values: lane l takes forced_lane[l % forced_count] */
static const uint32_t *forced_lane;
static uint32_t forced_count;

/*
 * for a mismatch: runs the program's prefixes on the mismatching lane's inputs to name the first word whose
 * result differs, and prints the registers that differ after it (lone programs only)
 */
static void bisect(Harness *h, const uint64_t *words, uint32_t n, const uint32_t *lane_in, bool quad)
{
    uint64_t prefix[MAX_PROG];
    Tally sub = { 0 };

    forced_lane = lane_in;
    forced_count = quad ? 4 : 1;
    for (uint32_t k = 1; k < n; k++) {
        memcpy(prefix, words, k * sizeof(words[0]));
        prefix[k] = words[n - 1];
        sub.mismatches = 0;
        run_case(h, &h->pipe[quad], prefix, k + 1, quad, false, &sub);
        if (sub.mismatches) {
            g_test_message("  first differing word: %u (%016" PRIx64 ")", k - 1, words[k - 1]);
            if (getenv("SGX_USSE_GLSL_DUMP")) {
                for (uint32_t f = 0; f < 4 * forced_count; f++) {
                    const uint32_t *lane_in_f = lane_in + (f / 4) * STRIDE;
                    uint32_t ff = f % 4;

                    g_test_message("  lane %u %s0-19: %08x %08x %08x %08x %08x %08x %08x %08x %08x %08x %08x %08x %08x "
                                   "%08x %08x %08x %08x %08x %08x %08x", f / 4,
                                   ff == 0 ? "r" : ff == 1 ? "o" : ff == 2 ? "pa" : "sa",
                                   lane_in_f[ff * 128 + 0], lane_in_f[ff * 128 + 1], lane_in_f[ff * 128 + 2], lane_in_f[ff * 128 + 3],
                                   lane_in_f[ff * 128 + 4], lane_in_f[ff * 128 + 5], lane_in_f[ff * 128 + 6], lane_in_f[ff * 128 + 7],
                                   lane_in_f[ff * 128 + 8], lane_in_f[ff * 128 + 9], lane_in_f[ff * 128 + 10], lane_in_f[ff * 128 + 11],
                                   lane_in_f[ff * 128 + 12], lane_in_f[ff * 128 + 13], lane_in_f[ff * 128 + 14],
                                   lane_in_f[ff * 128 + 15], lane_in_f[ff * 128 + 16], lane_in_f[ff * 128 + 17],
                                   lane_in_f[ff * 128 + 18], lane_in_f[ff * 128 + 19]);
                }
            }
            break;
        }
    }
    forced_lane = NULL;
}

/* runs one program on every lane both ways and compares; transcendental programs compare with tolerance */
static void run_case(Harness *h, const SGXVkPipeline *pipe, const uint64_t *words, uint32_t n, bool quad,
                     bool tolerant, Tally *t)
{
    static uint32_t in[LANES * STRIDE], gpu[LANES * STRIDE], cpu[LANES * STRIDE];
    uint32_t prog[PROG_HEADER + 2 * MAX_PROG] = { n, 0, UINT32_MAX, 0, 0 };
    SGXVkBuffer *bufs[2] = { &h->state, &h->prog };
    USSEEnv env = { .sample = sample_stub };
    g_autofree USSEProgram *p = g_new0(USSEProgram, 1);
    char err[512];

    for (uint32_t i = 0; i < n; i++) {
        prog[PROG_HEADER + 2 * i] = (uint32_t)words[i];
        prog[PROG_HEADER + 2 * i + 1] = (uint32_t)(words[i] >> 32);
        p->insn[i] = words[i];
    }
    p->count = n;
    p->phase1 = UINT32_MAX;
    for (uint32_t l = 0; l < LANES; l++) {
        if (forced_lane) {
            memcpy(&in[l * STRIDE], forced_lane + (l % forced_count) * STRIDE, STRIDE * 4);
        } else {
            fill_lane(&in[l * STRIDE]);
        }
    }
    g_assert_true(sgx_vk_upload(h->vk, &h->prog, 0, prog, sizeof(prog), err, sizeof(err)));
    g_assert_true(sgx_vk_upload(h->vk, &h->state, 0, in, sizeof(in), err, sizeof(err)));
    g_assert_true(sgx_vk_dispatch(h->vk, pipe, bufs, NULL, LANES / 64, 1, 1, err, sizeof(err)));
    g_assert_true(sgx_vk_download(h->vk, &h->state, 0, gpu, sizeof(gpu), err, sizeof(err)));
    g_assert_true(sgx_vk_flush(h->vk, err, sizeof(err)));

    for (uint32_t q = 0; q < LANES; q += quad ? 4 : 1) {
        USSEState st[4];
        USSEState *lanes[4] = { NULL };
        USSEStatus status[4] = { USSE_OK };
        uint32_t nl = quad ? 4 : 1, fault;

        for (uint32_t l = 0; l < nl; l++) {
            load_c(&st[l], &in[(q + l) * STRIDE]);
            st[l].env = &env;
            st[l].lane = l;
            lanes[l] = &st[l];
        }
        if (quad) {
            for (uint32_t l = 0; l < nl; l++) {
                memcpy(st[l].quad, lanes, sizeof(lanes));
            }
            USSEStatus s = usse_run_quad(lanes, p, &fault);

            if (s != USSE_OK) {
                status[fault] = s;
            }
        } else {
            status[0] = usse_run(&st[0], p);
        }
        for (uint32_t l = 0; l < nl; l++) {
            store_c(&st[l], status[l], &cpu[(q + l) * STRIDE]);
        }
    }

    for (uint32_t q = 0; q < LANES; q += quad ? 4 : 1) {
        uint32_t nl = quad ? 4 : 1;
        bool c_err = false, g_err = false, differ = false;

        for (uint32_t l = 0; l < nl; l++) {
            c_err |= cpu[(q + l) * STRIDE + OFF_STATUS] != USSE_OK;
            g_err |= gpu[(q + l) * STRIDE + OFF_STATUS] != USSE_OK;
        }
        t->runs++;
        /* an error voids the run on both sides (the host falls back to the cpu), so only its presence counts */
        if (c_err != g_err) {
            differ = true;
        } else if (c_err) {
            t->errors++;
            continue;
        }
        for (uint32_t l = 0; l < nl && !differ; l++) {
            const uint32_t *c = &cpu[(q + l) * STRIDE], *g = &gpu[(q + l) * STRIDE];

            for (uint32_t k = 0; k < OFF_STATUS; k++) {
                /* register like words: the files, the index registers (a mov can fill one with a float) and
                 * the clip outputs */
                bool fl = k < 512 || k == OFF_IDX || k == OFF_IDX + 1 || (k >= OFF_CLIP && k < OFF_CLIP + 8);

                if (c[k] != g[k] && !(fl && same_bits(c[k], g[k])) && !(tolerant && fl && float_close(c[k], g[k]))) {
                    differ = true;
                    if (t->mismatches < 4) {
                        g_test_message("%s %s lane %u word %u: cpu %08x gpu %08x", quad ? "quad" : "lone",
                                       tolerant ? "tolerant" : "exact", q + l, k, c[k], g[k]);
                    }
                    break;
                }
            }
        }
        if (differ) {
            if (t->mismatches < 4 && !forced_lane) {
                static uint32_t saved[4 * STRIDE];

                g_test_message("  status cpu %u %u %u %u gpu %u %u %u %u, program:", cpu[q * STRIDE + OFF_STATUS],
                               nl > 1 ? cpu[(q + 1) * STRIDE + OFF_STATUS] : 0,
                               nl > 2 ? cpu[(q + 2) * STRIDE + OFF_STATUS] : 0,
                               nl > 3 ? cpu[(q + 3) * STRIDE + OFF_STATUS] : 0, gpu[q * STRIDE + OFF_STATUS],
                               nl > 1 ? gpu[(q + 1) * STRIDE + OFF_STATUS] : 0,
                               nl > 2 ? gpu[(q + 2) * STRIDE + OFF_STATUS] : 0,
                               nl > 3 ? gpu[(q + 3) * STRIDE + OFF_STATUS] : 0);
                for (uint32_t i = 0; i < n; i++) {
                    g_test_message("    %016" PRIx64, words[i]);
                }
                memcpy(saved, &in[q * STRIDE], nl * STRIDE * 4);
                t->mismatches++;
                bisect(h, words, n, saved, quad);
                continue;
            }
            t->mismatches++;
        } else {
            t->ok++;
        }
    }
}

/*
 * a random program of a few instructions and a final end (an emit with the end flag). a tolerant program is
 * one transcendental instruction: chained ones would magnify the gpu's last bit differences without bound,
 * and the exact runs already cover how instructions chain
 */
static uint32_t gen_program(uint64_t *words, bool quad, bool tolerant)
{
    uint32_t n = 1 + rnd() % 6;

    if (tolerant) {
        do {
            words[0] = gen_word(rnd() % 2 ? 0x01 : gen_class(false), true);
        } while (!is_transcendental(words[0]));
        words[1] = (uint64_t)0xfb275000u << 32 | 0xa0200000u;
        return 2;
    }

    for (uint32_t i = 0; i < n; i++) {
        uint32_t op = gen_class(quad);

        /* the exact runs leave out the scalar class, every form of which is transcendental */
        while (!tolerant && op == 0x01) {
            op = gen_class(quad);
        }
        words[i] = gen_word(tolerant && rnd() % 2 ? 0x01 : op, tolerant);
    }
    words[n] = (uint64_t)0xfb275000u << 32 | 0xa0200000u;
    return n + 1;
}

static void run_fuzz(bool quad, bool tolerant, uint32_t file, uint32_t programs, uint64_t seed)
{
    Harness h;
    Tally t = { 0 };
    uint64_t words[MAX_PROG];

    if (!harness_init(&h, file, 64)) {
        return;
    }
    if (quad && !h.have_quad) {
        g_test_skip("the device has no subgroup quad operations in compute shaders");
        harness_free(&h);
        return;
    }
    rng_state = seed;
    for (uint32_t i = 0; i < programs; i++) {
        uint32_t n = gen_program(words, quad, tolerant);

        run_case(&h, &h.pipe[quad], words, n, quad, tolerant, &t);
    }
    g_test_message("%s %s: %u runs, %u ran to the end, %u ended in an error on both sides, %u mismatches",
                   quad ? "quad" : "lone", tolerant ? "tolerant" : "exact", t.runs, t.ok, t.errors, t.mismatches);
    /* most programs must really run, or the test proves little */
    g_assert_cmpuint(t.ok, >, t.runs / 4);
    g_assert_cmpuint(t.mismatches, ==, 0);
    harness_free(&h);
}

static void test_lone_exact(void)
{
    run_fuzz(false, false, 128, 400, 0x9e3779b97f4a7c15ull);
}

static void test_quad_exact(void)
{
    run_fuzz(true, false, 128, 300, 0xd1b54a32d192ed03ull);
}

static void test_lone_tolerant(void)
{
    run_fuzz(false, true, 128, 150, 0x8cb92ba72f3d8dd7ull);
}

/* a small variant must give the same results as long as the program stays inside it, and say when not */
static void test_small_variant(void)
{
    Harness h;
    char err[512];
    static uint32_t in[LANES * STRIDE], gpu[LANES * STRIDE];
    /* fmad r3, r1, r2, r0 then the end; then the same reading r40 */
    const uint64_t ok_prog[2] = { (uint64_t)0x00001000u << 32 | 0x00600082u, (uint64_t)0xfb275000u << 32 | 0xa0200000u };
    const uint64_t far_prog[2] = { (uint64_t)0x00001000u << 32 | 0x006000a8u, (uint64_t)0xfb275000u << 32 | 0xa0200000u };
    SGXVkBuffer *bufs[2];

    if (!harness_init(&h, 16, 0)) {
        return;
    }
    bufs[0] = &h.state;
    bufs[1] = &h.prog;
    for (int which = 0; which < 2; which++) {
        const uint64_t *w = which ? far_prog : ok_prog;
        uint32_t prog[PROG_HEADER + 4] = { 2, 0, UINT32_MAX, 0, 0, 0, 0, 0,
                                          (uint32_t)w[0], (uint32_t)(w[0] >> 32), (uint32_t)w[1], (uint32_t)(w[1] >> 32) };
        g_autofree USSEProgram *p = g_new0(USSEProgram, 1);
        USSEState st;

        rng_state = 12345;
        for (uint32_t l = 0; l < LANES; l++) {
            fill_lane(&in[l * STRIDE]);
        }
        g_assert_true(sgx_vk_upload(h.vk, &h.prog, 0, prog, sizeof(prog), err, sizeof(err)));
        g_assert_true(sgx_vk_upload(h.vk, &h.state, 0, in, sizeof(in), err, sizeof(err)));
        g_assert_true(sgx_vk_dispatch(h.vk, &h.pipe[0], bufs, NULL, LANES / 64, 1, 1, err, sizeof(err)));
        g_assert_true(sgx_vk_download(h.vk, &h.state, 0, gpu, sizeof(gpu), err, sizeof(err)));
        g_assert_true(sgx_vk_flush(h.vk, err, sizeof(err)));
        memcpy(p->insn, w, sizeof(ok_prog));
        p->count = 2;
        p->phase1 = UINT32_MAX;
        load_c(&st, in);
        g_assert_cmpint(usse_run(&st, p), ==, USSE_OK);
        if (which == 0) {
            g_assert_cmpuint(gpu[OFF_STATUS], ==, USSE_OK);
            g_assert_cmphex(gpu[3], ==, st.r[3]);
        } else {
            g_assert_cmpuint(gpu[OFF_STATUS], ==, 6);  /* USSE_ERR_VARIANT */
        }
    }
    harness_free(&h);
}

/*
 * the same random programs as specialised shaders (sgx_usse_program_source, one compile per program, the
 * runtime path): the per program code must give what the interpreter and the c version give. the program
 * runs in the variant sgx_usse_program_variant picks, and again in the full one when it reports
 * USSE_ERR_VARIANT, as the pixel stage does
 */
static void run_specialised(bool quad, uint32_t programs, uint64_t seed)
{
    Harness h;
    Tally t = { 0 };
    uint64_t words[MAX_PROG];
    char err[1024];
    g_auto(GStrv) halves = g_strsplit(harness_suffix, "usse_run();", -1);
    /* the harness's main with the program's own run in place of the interpreter's */
    g_autofree char *suffix = g_strjoinv("usse_run_program();", halves);

    if (!harness_init(&h, 128, 64)) {
        return;
    }
    if (quad && !h.have_quad) {
        g_test_skip("the device has no subgroup quad operations in compute shaders");
        harness_free(&h);
        return;
    }
    rng_state = seed;
    for (uint32_t i = 0; i < programs; i++) {
        uint32_t n = gen_program(words, quad, false);
        g_autofree USSEProgram *p = g_new0(USSEProgram, 1);
        SGXUsseVariant v;
        uint32_t *spv;
        size_t nwords;
        SGXVkPipeline pipe;
        Tally before = t;

        memcpy(p->insn, words, n * sizeof(words[0]));
        p->count = n;
        p->phase1 = UINT32_MAX;
        sgx_usse_program_variant(p, quad, &v);
        for (int attempt = 0; attempt < 2; attempt++) {
            g_autofree char *body = sgx_usse_program_source(p);
            g_autofree char *full = NULL;
            g_autofree char *src = NULL;

            g_assert_nonnull(body);
            full = g_strconcat(body, suffix, NULL);
            src = sgx_usse_shader_source(&v, harness_prefix, full);
            g_assert_nonnull(src);
            if (!sgx_vk_compile_opt(h.vk, "usse-specialised", src, false, &spv, &nwords, err, sizeof(err))) {
                g_error("%s", err);
            }
            g_assert_true(sgx_vk_pipeline_init(h.vk, &pipe, spv, nwords, 2, 0, err, sizeof(err)));
            g_free(spv);
            t = before;
            run_case(&h, &pipe, words, n, quad, false, &t);
            sgx_vk_pipeline_destroy(h.vk, &pipe);
            /* the variant was too small for this program: the mismatch it reported is the variant error */
            if (t.mismatches == before.mismatches || v.file == 128) {
                break;
            }
            v.file = 128;
        }
    }
    g_test_message("specialised %s: %u runs, %u ran to the end, %u ended in an error on both sides, %u mismatches",
                   quad ? "quad" : "lone", t.runs, t.ok, t.errors, t.mismatches);
    g_assert_cmpuint(t.ok, >, t.runs / 4);
    g_assert_cmpuint(t.mismatches, ==, 0);
    harness_free(&h);
}

/*
 * a program the driver moved inside its code heap (same code base, new address) is the same shader when no
 * instruction names an absolute target, and a different one when a ba does: the moved ba resolves elsewhere
 */
static void test_moved_program_source(void)
{
    /* fmad r3, r1, r2, r0 then the end; then a ba to code base + 8 ahead of the same end */
    const uint64_t plain[2] = { (uint64_t)0x00001000u << 32 | 0x00600082u, (uint64_t)0xfb275000u << 32 | 0xa0200000u };
    const uint64_t branch[2] = { (uint64_t)0xf8000000u << 32 | 0x00000001u,
                                 (uint64_t)0xfb275000u << 32 | 0xa0200000u };

    for (int which = 0; which < 2; which++) {
        const uint64_t *w = which ? branch : plain;
        g_autofree USSEProgram *a = g_new0(USSEProgram, 1);
        g_autofree USSEProgram *b = g_new0(USSEProgram, 1);
        g_autofree char *sa = NULL, *sb = NULL;

        for (USSEProgram *p = a; p; p = p == a ? b : NULL) {
            memcpy(p->insn, w, sizeof(plain));
            p->count = 2;
            p->phase1 = UINT32_MAX;
            p->code_base = 0x10000;
            p->base_va = p == a ? 0x10400 : 0x12a00;
        }
        g_assert_cmpint(usse_program_uses_code_base(a), ==, which);
        sa = sgx_usse_program_source(a);
        sb = sgx_usse_program_source(b);
        g_assert_nonnull(sa);
        g_assert_nonnull(sb);
        if (which) {
            g_assert_cmpstr(sa, !=, sb);
        } else {
            g_assert_cmpstr(sa, ==, sb);
            g_assert_cmpuint(sgx_usse_relative_code_base(a), ==, 0);
        }
    }
}

static void test_specialised_lone(void)
{
    run_specialised(false, 40, 0x2545f4914f6cdd1dull);
}

static void test_specialised_quad(void)
{
    run_specialised(true, 30, 0x9e3779b97f4a7c15ull);
}

int main(int argc, char **argv)
{
    g_test_init(&argc, &argv, NULL);
    g_test_add_func("/sgx/usse-glsl/lone-exact", test_lone_exact);
    g_test_add_func("/sgx/usse-glsl/quad-exact", test_quad_exact);
    g_test_add_func("/sgx/usse-glsl/lone-tolerant", test_lone_tolerant);
    g_test_add_func("/sgx/usse-glsl/small-variant", test_small_variant);
    g_test_add_func("/sgx/usse-glsl/specialised-lone", test_specialised_lone);
    g_test_add_func("/sgx/usse-glsl/specialised-quad", test_specialised_quad);
    g_test_add_func("/sgx/usse-glsl/moved-program-source", test_moved_program_source);
    return g_test_run();
}
