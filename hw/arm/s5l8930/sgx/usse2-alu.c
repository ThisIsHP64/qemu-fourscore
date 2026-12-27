/*
 * usse2 vector arithmetic (hw 00 to 06), see usse2-internal.h
 */
#include "usse2-internal.h"

/* a write to a unified register names whole 64 bit halves: x or y for f32, x (xy) or z (zw) for f16 */
static uint32_t unified_mask(const VecOperand *dst, uint32_t mask)
{
    if (dst->internal) {
        return mask;
    }
    if (dst->fmt == VF_F16) {
        return (mask & 1 ? 3u : 0u) | (mask & 4 ? 0xcu : 0u);
    }
    return mask & 3;
}

static void set_mod(VecOperand *op, uint32_t mod)
{
    op->neg = mod & 1;
    op->abs = mod >> 1 & 1;
}

/* hw 00: s0 * s1 + s2 per channel */
USSEStatus usse2_exec_vmad2(USSEState *st, uint64_t w)
{
    static const Swizzle swz0[8] = { SWZ(X, X, X, X), SWZ(Y, Y, Y, Y), SWZ(Z, Z, Z, Z), SWZ(W, W, W, W),
                                     SWZ(X, Y, Z, W), SWZ(Y, Z, X, W), SWZ(X, Y, W, W), SWZ(Z, W, X, Y) };
    static const Swizzle swz1[8] = { SWZ(X, X, X, X), SWZ(Y, Y, Y, Y), SWZ(Z, Z, Z, Z), SWZ(W, W, W, W),
                                     SWZ(X, Y, Z, W), SWZ(X, Y, Y, Z), SWZ(Y, Y, W, W), SWZ(W, Y, Z, W) };
    static const Swizzle swz2[8] = { SWZ(X, X, X, X), SWZ(Y, Y, Y, Y), SWZ(Z, Z, Z, Z), SWZ(W, W, W, W),
                                     SWZ(X, Y, Z, W), SWZ(X, Z, W, W), SWZ(X, X, Y, Z), SWZ(X, Y, Z, Z) };
    VecFormat fmt = BITS(w, 58, 58) ? VF_F16 : VF_F32;
    VecOperand dst = usse2_dst(LO(w, 22, 27), HI(w, 0, 1), false, true, 7, fmt);
    VecOperand s0 = usse2_src0(LO(w, 12, 17), BITS(w, 34, 34), false, true, 7, fmt);
    VecOperand s1 = usse2_src12(LO(w, 6, 11), LO(w, 30, 31), BITS(w, 49, 49), true, 7, fmt);
    VecOperand s2 = usse2_src12(LO(w, 0, 5), LO(w, 28, 29), BITS(w, 48, 48), true, 7, fmt);
    uint32_t mask = unified_mask(&dst, BITS(w, 39, 42));
    float a[4], b[4], c[4];

    if (!usse_pred2(st, BITS(w, 56, 57))) {
        return USSE_OK;
    }
    s0.swz = swz0[LO(w, 18, 19) | BITS(w, 53, 53) << 2];
    s1.swz = swz1[LO(w, 20, 21) | BITS(w, 44, 44) << 2];
    s2.swz = swz2[BITS(w, 45, 47)];
    s0.abs = BITS(w, 50, 50);
    set_mod(&s1, BITS(w, 37, 38));
    set_mod(&s2, BITS(w, 35, 36));
    if (!usse2_read(st, &s0, 0, mask, a) || !usse2_read(st, &s1, 0, mask, b) || !usse2_read(st, &s2, 0, mask, c)) {
        return USSE_ERR_REGISTER;
    }
    for (int i = 0; i < 4; i++) {
        if (mask >> i & 1) {
            a[i] = a[i] * b[i] + c[i];
        }
    }
    return usse2_write(st, &dst, 0, mask, a) ? USSE_OK : USSE_ERR_REGISTER;
}

typedef struct Nmad {
    VecOperand dst, s1, s2;
    uint32_t mask, op;
} Nmad;

static Nmad decode_nmad(uint64_t w)
{
    static const uint8_t chans[8] = { CH_X, CH_Y, CH_Z, CH_W, CH_0, CH_1, CH_2, CH_H };
    VecFormat fmt = HI(w, 27, 31) == 1 ? VF_F32 : VF_F16;
    uint32_t swz1 = LO(w, 15, 21) | BITS(w, 34, 35) << 7 | BITS(w, 50, 50) << 9 | BITS(w, 53, 54) << 10;
    Nmad n = {
        .dst = usse2_dst(LO(w, 22, 27), HI(w, 0, 1), BITS(w, 51, 51), true, 7, fmt),
        .s1 = usse2_src12(LO(w, 6, 11), LO(w, 30, 31), BITS(w, 49, 49), true, 7, fmt),
        .s2 = usse2_src12(LO(w, 0, 5), LO(w, 28, 29), BITS(w, 48, 48), true, 7, fmt),
        .mask = BITS(w, 39, 42),
        .op = LO(w, 12, 14),
    };

    n.s1.swz = 0;
    for (int i = 0; i < 4; i++) {
        n.s1.swz |= (Swizzle)(chans[swz1 >> (3 * i) & 7] << (4 * i));
    }
    n.s2.swz = usse2_swizzle4(BITS(w, 44, 47), false);
    set_mod(&n.s1, BITS(w, 37, 38));
    n.s2.abs = BITS(w, 36, 36);
    return n;
}

/* hw 01 (f32) and 02 (f16): the two operand forms, except the derivatives */
USSEStatus usse2_exec_vnmad(USSEState *st, uint64_t w)
{
    Nmad n = decode_nmad(w);
    uint32_t src_mask = n.op == 7 ? 0xf : n.mask;
    float a[4] = { 0 }, b[4] = { 0 };
    bool run;

    if (!usse2_pred_vec(st, BITS(w, 56, 58), &run)) {
        return USSE_ERR_UNSUPPORTED;
    }
    if (!run) {
        return USSE_OK;
    }
    if (!usse2_read(st, &n.s1, 0, src_mask, a) || !usse2_read(st, &n.s2, 0, src_mask, b)) {
        return USSE_ERR_REGISTER;
    }
    if (n.op == 7) {
        a[0] = a[1] = a[2] = a[3] = a[0] * b[0] + a[1] * b[1] + a[2] * b[2] + a[3] * b[3];
    }
    for (int i = 0; i < 4; i++) {
        switch (n.op) {
        case 0:
            a[i] *= b[i];
            break;
        case 1:
            a[i] += b[i];
            break;
        case 2:
            a[i] -= floorf(b[i]);
            break;
        case 5:
            a[i] = fminf(a[i], b[i]);
            break;
        case 6:
            a[i] = fmaxf(a[i], b[i]);
            break;
        default:
            break;
        }
    }
    return usse2_write(st, &n.dst, 0, n.mask, a) ? USSE_OK : USSE_ERR_REGISTER;
}

/* the derivative forms: the right (lower) lane's value minus the left (upper) lane's. a lone instance has no
 * neighbours and gets 0 */
USSEStatus usse2_exec_deriv(USSEState **lanes, uint32_t nlanes, uint64_t w)
{
    Nmad n = decode_nmad(w);
    bool dy = n.op == 4;
    float res[USSE_QUAD][4] = { { 0 } };
    bool run[USSE_QUAD];

    for (uint32_t l = 0; l < nlanes; l++) {
        USSEState *st = lanes[l];
        USSEState *a = st->quad[st->lane & (dy ? 1u : 2u)];
        USSEState *b = st->quad[(st->lane & (dy ? 1u : 2u)) | (dy ? 2u : 1u)];
        float va[4] = { 0 }, vb[4] = { 0 };

        if (!usse2_pred_vec(st, BITS(w, 56, 58), &run[l])) {
            return USSE_ERR_UNSUPPORTED;
        }
        if (!run[l] || !a || !b) {
            continue;
        }
        if (!usse2_read(a, &n.s1, 0, n.mask, va) || !usse2_read(b, &n.s1, 0, n.mask, vb)) {
            return USSE_ERR_REGISTER;
        }
        for (int i = 0; i < 4; i++) {
            res[l][i] = vb[i] - va[i];
        }
    }
    for (uint32_t l = 0; l < nlanes; l++) {
        if (run[l] && !usse2_write(lanes[l], &n.dst, 0, n.mask, res[l])) {
            return USSE_ERR_REGISTER;
        }
    }
    return USSE_OK;
}

/* how an operand of vmad and vdp steps: mode 0 moves the unified registers a vector at a time, 1 the internal
 * ones, 2 both, 3 follows smlsi. the internal register sources only step in modes 1 and 2 */
static int32_t gpi_repeat_offset(const USSEState *st, const VecOperand *op, bool gpi, uint32_t mode, int slot,
                                 uint32_t n)
{
    if (op->internal && (mode == 1 || mode == 2)) {
        return (int32_t)n;
    }
    if (gpi || op->bank > BANK_SA) {
        return 0;
    }
    if (mode == 3) {
        return usse2_repeat_offset(st, op, slot, n, 2);
    }
    return op->internal || mode == 1 ? 0 : 4 * (int32_t)n;
}

/* hw 03 with bit 53 clear: a three or four component dot product of an operand and an internal register. each
 * repeat writes the next channel of the same destination */
static USSEStatus exec_vdp(USSEState *st, uint64_t w)
{
    static const uint8_t chans[8] = { CH_X, CH_Y, CH_Z, CH_W, CH_0, CH_1, CH_2, CH_H };
    bool vec4 = BITS(w, 52, 52);
    VecOperand dst = usse2_dst(LO(w, 22, 27), HI(w, 0, 1), BITS(w, 51, 51), true, 7, VF_F32);
    VecOperand s1 = usse2_src12(LO(w, 0, 5), LO(w, 30, 31), BITS(w, 49, 49), true, 7, VF_F32);
    VecOperand g = usse2_internal(LO(w, 28, 29));
    uint32_t mode = BITS(w, 47, 48), count = BITS(w, 44, 45) + 1, mask = BITS(w, 39, 42);
    uint32_t src_mask = vec4 ? 0xf : 7;

    if (BITS(w, 54, 54)) {
        /* the result also feeds a clip plane */
        return USSE_ERR_UNSUPPORTED;
    }
    s1.swz = (Swizzle)(chans[LO(w, 6, 8)] | chans[LO(w, 9, 11)] << 4 | chans[LO(w, 12, 14)] << 8 |
                       chans[LO(w, 15, 17)] << 12);
    s1.neg = BITS(w, 38, 38);
    s1.abs = BITS(w, 37, 37);
    g.swz = vec4 ? usse2_swizzle4(LO(w, 18, 21), false) : usse2_swizzle3(LO(w, 18, 21), false);
    g.abs = BITS(w, 46, 46);
    for (uint32_t n = 0; n < count; n++) {
        float a[4] = { 0 }, b[4] = { 0 }, d;

        if (!usse2_read(st, &s1, gpi_repeat_offset(st, &s1, false, mode, 2, n), src_mask, a) ||
            !usse2_read(st, &g, gpi_repeat_offset(st, &g, true, mode, 3, n), src_mask, b)) {
            return USSE_ERR_REGISTER;
        }
        d = a[0] * b[0] + a[1] * b[1] + a[2] * b[2] + a[3] * b[3];
        a[0] = a[1] = a[2] = a[3] = d;
        if (!usse2_write(st, &dst, 0, mask, a)) {
            return USSE_ERR_REGISTER;
        }
        mask = (mask << 1 | mask >> 3) & 0xf;
    }
    return USSE_OK;
}

/* hw 03: vmad, g0 * s1 + g1 with g0 and g1 internal registers, or vdp */
USSEStatus usse2_exec_vmad(USSEState *st, uint64_t w)
{
    bool vec4 = BITS(w, 52, 52), run;
    VecOperand dst = usse2_dst(LO(w, 22, 27), HI(w, 0, 1), BITS(w, 51, 51), true, 7, VF_F32);
    VecOperand s1 = usse2_src12(LO(w, 0, 5), LO(w, 30, 31), BITS(w, 49, 49), true, 7, VF_F32);
    VecOperand g0 = usse2_internal(LO(w, 28, 29)), g1 = usse2_internal(LO(w, 12, 13));
    uint32_t mode = BITS(w, 47, 48), count = BITS(w, 44, 45) + 1, mask = BITS(w, 39, 42);
    Swizzle (*swz)(uint32_t, bool) = vec4 ? usse2_swizzle4 : usse2_swizzle3;

    if (!usse2_pred_vec(st, BITS(w, 56, 58), &run)) {
        return USSE_ERR_UNSUPPORTED;
    }
    if (!run) {
        return USSE_OK;
    }
    if (!BITS(w, 53, 53)) {
        return exec_vdp(st, w);
    }
    s1.swz = swz(LO(w, 6, 9), LO(w, 10, 10));
    s1.neg = BITS(w, 38, 38);
    s1.abs = BITS(w, 37, 37);
    g0.swz = swz(LO(w, 18, 21), BITS(w, 34, 34));
    g0.neg = LO(w, 11, 11);
    g0.abs = BITS(w, 46, 46);
    g1.swz = swz(LO(w, 14, 17), BITS(w, 54, 54));
    g1.neg = BITS(w, 36, 36);
    g1.abs = BITS(w, 35, 35);
    for (uint32_t n = 0; n < count; n++) {
        float a[4], b[4], c[4];

        if (!usse2_read(st, &g0, gpi_repeat_offset(st, &g0, true, mode, 1, n), mask, a) ||
            !usse2_read(st, &s1, gpi_repeat_offset(st, &s1, false, mode, 2, n), mask, b) ||
            !usse2_read(st, &g1, gpi_repeat_offset(st, &g1, true, mode, 3, n), mask, c)) {
            return USSE_ERR_REGISTER;
        }
        for (int i = 0; i < 4; i++) {
            if (mask >> i & 1) {
                a[i] = a[i] * b[i] + c[i];
            }
        }
        if (!usse2_write(st, &dst, gpi_repeat_offset(st, &dst, false, mode, 0, n), mask, a)) {
            return USSE_ERR_REGISTER;
        }
    }
    return USSE_OK;
}

/* the operations of vdual. sources: how many; vec_in, vec_out: whole vectors or a single channel */
enum { DU_NONE, DU_MAD, DU_DP, DU_SSQ, DU_MUL, DU_ADD, DU_MOV, DU_RSQ, DU_RCP, DU_SUBFLR, DU_EXP, DU_LOG };

typedef struct DualOp {
    uint8_t kind, sources;
    bool vec_in, vec_out;
} DualOp;

static const DualOp dual_ops[16] = {
    { DU_MAD, 3, true, true }, { DU_DP, 2, true, false }, { DU_SSQ, 1, true, false }, { DU_MUL, 2, true, true },
    { DU_ADD, 2, true, true }, { DU_MOV, 1, true, true }, { DU_RSQ, 1, false, false }, { DU_RCP, 1, false, false },
    { DU_MAD, 3, false, false }, { DU_ADD, 2, false, false }, { DU_MUL, 2, false, false },
    { DU_SUBFLR, 2, false, false }, { DU_EXP, 1, false, false }, { DU_LOG, 1, false, false },
};

/* where each source of the two operations comes from: the unified operand or an internal register field */
enum { DS_NONE, DS_U, DS_G0, DS_G1, DS_G2 };

/* by the first operation's source count, then the source configuration */
static const uint8_t dual_src1[3][4][3] = {
    { { DS_U }, { DS_G0 }, { DS_G1 }, { DS_G2 } },
    { { DS_U, DS_G1 }, { DS_G0, DS_U }, { DS_G0, DS_G1 }, { DS_NONE } },
    { { DS_U, DS_G1, DS_G2 }, { DS_G0, DS_U, DS_G2 }, { DS_G0, DS_G1, DS_U }, { DS_G0, DS_G1, DS_G2 } },
};

/* by both source counts, then the source configuration. the counts add up to four at most */
static const uint8_t dual_src2[3][3][4][3] = {
    { { { DS_G0 }, { DS_U }, { DS_U }, { DS_U } },
      { { DS_G0, DS_G1 }, { DS_U, DS_G1 }, { DS_G0, DS_U }, { DS_G1, DS_U } },
      { { DS_G0, DS_G1, DS_G2 }, { DS_U, DS_G1, DS_G2 }, { DS_G0, DS_U, DS_G2 }, { DS_G0, DS_U, DS_G1 } } },
    { { { DS_G0 }, { DS_G1 }, { DS_U }, { DS_NONE } },
      { { DS_G0, DS_G2 }, { DS_G1, DS_G2 }, { DS_G2, DS_U }, { DS_NONE } } },
    { { { DS_G0 }, { DS_G1 }, { DS_G2 }, { DS_U } } },
};

static Swizzle dual_swizzle(uint32_t sel, bool ext, bool vec4)
{
    static const Swizzle table[2][2][16] = {
        { { SWZ(X, X, X, X), SWZ(Y, Y, Y, X), SWZ(Z, Z, Z, X), SWZ(W, W, W, X), SWZ(X, Y, Z, X), SWZ(Y, Z, W, X),
            SWZ(X, X, Y, X), SWZ(X, Y, X, X), SWZ(Y, Y, X, X), SWZ(Y, Y, Z, X), SWZ(Z, X, Y, X), SWZ(X, Z, Y, X),
            SWZ(0, 0, 0, X), SWZ(H, H, H, X), SWZ(1, 1, 1, X), SWZ(2, 2, 2, X) },
          { SWZ(X, Y, Y, X), SWZ(Y, X, Y, X), SWZ(X, X, Z, X), SWZ(Y, X, X, X), SWZ(X, Y, 0, X), SWZ(X, 1, 0, X),
            SWZ(X, Z, Y, X), SWZ(Y, Z, X, X), SWZ(Z, Y, X, X), SWZ(Z, Z, Y, X), SWZ(X, Y, 1, X),
            SWZ_BAD, SWZ_BAD, SWZ_BAD, SWZ_BAD, SWZ_BAD } },
        { { SWZ(X, X, X, X), SWZ(Y, Y, Y, Y), SWZ(Z, Z, Z, Z), SWZ(W, W, W, W), SWZ(X, Y, Z, W), SWZ(Y, Z, W, W),
            SWZ(X, Y, Z, Z), SWZ(X, X, Y, Z), SWZ(X, Y, X, Y), SWZ(X, Y, W, Z), SWZ(Z, X, Y, W), SWZ(Z, W, Z, W),
            SWZ(0, 0, 0, 0), SWZ(H, H, H, H), SWZ(1, 1, 1, 1), SWZ(2, 2, 2, 2) },
          { SWZ(Y, Z, X, W), SWZ(Z, W, X, Y), SWZ(X, Z, W, Y), SWZ(Y, Y, W, W), SWZ(W, Y, Z, W), SWZ(W, Z, W, Z),
            SWZ(X, Y, Z, X), SWZ(Z, Z, W, W), SWZ(X, W, Z, X), SWZ(Y, Y, Y, X), SWZ(Y, Y, Y, Z), SWZ(Z, W, Z, W),
            SWZ(Y, Z, X, Z), SWZ(X, X, Y, Y), SWZ(X, Z, W, W), SWZ(X, Y, Z, 1) } },
    };

    return table[vec4][ext][sel & 15];
}

static bool dual_source(uint64_t w, uint32_t id, const DualOp *op, uint32_t first_sources, VecFormat fmt,
                        VecOperand *out)
{
    bool vec4 = BITS(w, 59, 59);

    switch (id) {
    case DS_U:
        *out = usse2_src12(LO(w, 0, 6), LO(w, 30, 31), false, op->vec_in, op->vec_in ? 8 : 7, fmt);
        out->swz = dual_swizzle(BITS(w, 48, 51), first_sources < 2 && LO(w, 15, 15), vec4);
        out->abs = first_sources < 2 && LO(w, 14, 14);
        out->neg = BITS(w, 47, 47);
        return true;
    case DS_G0:
        *out = usse2_internal(LO(w, 10, 11));
        out->swz = dual_swizzle(BITS(w, 38, 41), false, vec4);
        return true;
    case DS_G1:
        *out = usse2_internal(LO(w, 12, 13));
        out->swz = dual_swizzle(BITS(w, 34, 37), BITS(w, 52, 52), vec4);
        out->neg = BITS(w, 58, 58);
        return true;
    case DS_G2:
        *out = usse2_internal(first_sources >= 2 ? LO(w, 14, 15) : 2);
        return true;
    default:
        return false;
    }
}

static float dot_of(const float a[4], const float b[4], bool vec4)
{
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2] + (vec4 ? a[3] * b[3] : 0.0f);
}

static USSEStatus dual_run(USSEState *st, uint64_t w, const DualOp *op, const uint8_t src[3], uint32_t first_sources,
                           VecFormat fmt, uint32_t mask, float out[4])
{
    bool vec4 = BITS(w, 59, 59), dot = op->kind == DU_DP || op->kind == DU_SSQ;
    uint32_t src_mask = !op->vec_in ? 1 : (dot ? (vec4 ? 0xf : 7) : mask);
    float s[3][4] = { { 0 } };

    for (uint32_t i = 0; i < op->sources; i++) {
        VecOperand v;

        if (!dual_source(w, src[i], op, first_sources, fmt, &v)) {
            return USSE_ERR_UNSUPPORTED;
        }
        if (!usse2_read(st, &v, 0, src_mask, s[i])) {
            return USSE_ERR_REGISTER;
        }
    }
    for (int i = 0; i < 4; i++) {
        switch (op->kind) {
        case DU_MAD:
            out[i] = s[0][i] * s[1][i] + s[2][i];
            break;
        case DU_MUL:
            out[i] = s[0][i] * s[1][i];
            break;
        case DU_ADD:
            out[i] = s[0][i] + s[1][i];
            break;
        case DU_MOV:
            out[i] = s[0][i];
            break;
        case DU_SUBFLR:
            out[i] = s[0][i] - floorf(s[1][i]);
            break;
        case DU_DP:
            out[i] = dot_of(s[0], s[1], vec4);
            break;
        case DU_SSQ:
            out[i] = dot_of(s[0], s[0], vec4);
            break;
        case DU_RCP:
            out[i] = usse_scalar_op(0, s[0][0]);
            break;
        case DU_RSQ:
            out[i] = usse_scalar_op(1, s[0][0]);
            break;
        case DU_LOG:
            out[i] = usse_scalar_op(2, s[0][0]);
            break;
        default:
            out[i] = usse_scalar_op(3, s[0][0]);
            break;
        }
    }
    if (!op->vec_in) {
        out[1] = out[2] = out[3] = out[0];
    }
    return USSE_OK;
}

/* the mask of the operation that writes the unified destination has no field: it follows from its type */
static uint32_t dual_unified_mask(const DualOp *op, const VecOperand *dst, bool vec4)
{
    if (dst->internal) {
        return vec4 ? 0xf : 7;
    }
    if (op->vec_out) {
        return dst->fmt == VF_F16 ? 0xf : 3;
    }
    return dst->fmt == VF_F16 ? 3 : 1;
}

/* hw 04 and 05: two operations issued together. one writes a unified register and the other an internal one,
 * and both read their sources before either writes */
USSEStatus usse2_exec_vdual(USSEState *st, uint64_t w)
{
    bool vec4 = BITS(w, 59, 59), first_unified = BITS(w, 42, 42);
    VecFormat fmt = BITS(w, 53, 53) ? VF_F16 : VF_F32;
    uint32_t sel1 = BITS(w, 44, 46) | (uint32_t)(!vec4 && BITS(w, 54, 54)) << 3;
    uint32_t sel2 = LO(w, 18, 20) | BITS(w, 43, 43) << 3, cfg = LO(w, 16, 17);
    uint32_t field_mask = LO(w, 7, 9) | (uint32_t)(vec4 && BITS(w, 54, 54)) << 3, mask1, mask2;
    const DualOp *op1 = &dual_ops[sel1], *op2 = &dual_ops[sel2], *unified = first_unified ? op1 : op2;
    VecOperand u = usse2_dst(LO(w, 21, 27), HI(w, 0, 1), false, unified->vec_out, unified->vec_out ? 8 : 7, fmt);
    VecOperand g = usse2_internal(LO(w, 28, 29));
    float r1[4], r2[4];
    USSEStatus status;

    if (!usse_pred2(st, BITS(w, 56, 57))) {
        return USSE_OK;
    }
    if (!op1->sources || !op2->sources || !sel2 || op1->sources + op2->sources > 4) {
        return USSE_ERR_UNSUPPORTED;
    }
    mask1 = first_unified ? dual_unified_mask(op1, &u, vec4) : field_mask;
    mask2 = first_unified ? field_mask : dual_unified_mask(op2, &u, vec4);
    status = dual_run(st, w, op1, dual_src1[op1->sources - 1][cfg], op1->sources, fmt, mask1, r1);
    if (status == USSE_OK) {
        status = dual_run(st, w, op2, dual_src2[op1->sources - 1][op2->sources - 1][cfg], op1->sources, fmt, mask2,
                          r2);
    }
    if (status != USSE_OK) {
        return status;
    }
    if (!usse2_write(st, first_unified ? &u : &g, 0, mask1, r1) ||
        !usse2_write(st, first_unified ? &g : &u, 0, mask2, r2)) {
        return USSE_ERR_REGISTER;
    }
    return USSE_OK;
}

/* hw 06: reciprocal, inverse square root, log2 and exp2 of one channel, into every channel of the mask */
USSEStatus usse2_exec_vcomp(USSEState *st, uint64_t w)
{
    static const VecFormat formats[4] = { VF_F32, VF_F16, VF_C10, VF_O8 };
    uint32_t dfmt = BITS(w, 53, 54), sfmt = BITS(w, 39, 40), count = BITS(w, 44, 47) + 1;
    VecOperand dst = usse2_dst(LO(w, 21, 27), HI(w, 0, 1), BITS(w, 51, 51), true, 8, formats[dfmt]);
    VecOperand src = usse2_src12(LO(w, 7, 13), LO(w, 30, 31), BITS(w, 49, 49), true, 8, formats[sfmt]);
    uint32_t chan = BITS(w, 35, 36);

    if (dfmt == 3 || sfmt == 3) {
        return USSE_ERR_UNSUPPORTED;
    }
    if (!usse_pred3(st, BITS(w, 56, 58))) {
        return USSE_OK;
    }
    set_mod(&src, BITS(w, 37, 38));
    for (uint32_t n = 0; n < count; n++) {
        float v[4];

        if (!usse2_read(st, &src, usse2_repeat_offset(st, &src, 2, n, 2), 1u << chan, v)) {
            return USSE_ERR_REGISTER;
        }
        v[0] = v[1] = v[2] = v[3] = usse_scalar_op(BITS(w, 41, 42), v[chan]);
        if (!usse2_write(st, &dst, usse2_repeat_offset(st, &dst, 0, n, 2), LO(w, 0, 3), v)) {
            return USSE_ERR_REGISTER;
        }
    }
    return USSE_OK;
}
