/*
 * usse2 moves, format packs and tests (hw 07, 08, 09, 0f), see usse2-internal.h
 */
#include "usse2-internal.h"

static bool is_real(VecFormat f)
{
    return f == VF_F16 || f == VF_F32 || f == VF_C10;
}

/* the value a test sees: a float, or a signed integer for the integer formats */
static bool compare_zero(uint32_t method, float v)
{
    switch (method) {
    case 0:
        return v == 0.0f;
    case 1:
        return v != 0.0f;
    case 2:
        return v < 0.0f;
    default:
        return v <= 0.0f;
    }
}

/* hw 07: vmov, and vmovc which picks s1 or s2 per channel by comparing s0 with zero */
USSEStatus usse2_exec_vmov(USSEState *st, uint64_t w)
{
    /* i32 moves whole registers, which f32's 32 bit channels also describe */
    static const VecFormat formats[8] = { VF_S8, VF_S16, VF_F32, VF_C10, VF_F16, VF_F32, VF_O8, VF_O8 };
    uint32_t type = BITS(w, 40, 42), kind = BITS(w, 46, 47), count = BITS(w, 44, 45) + 1;
    uint32_t method = BITS(w, 54, 54) << 1 | BITS(w, 39, 39), mask = LO(w, 24, 27);
    bool vector = type >= 3, i32 = type == 2;
    uint32_t bits = vector ? 7 : 6;
    int32_t mult = type >= 4 ? 2 : 1;
    VecFormat fmt = formats[type];
    VecOperand dst = usse2_dst(LO(w, 18, 23), HI(w, 0, 1), BITS(w, 51, 51), vector, bits, fmt);
    VecOperand s1 = usse2_src12(LO(w, 6, 11), LO(w, 30, 31), BITS(w, 49, 49), vector, bits, fmt);
    /* a conditional move has no end flag: the bit extends s0's bank */
    VecOperand s0 = usse2_src0(LO(w, 12, 17), BITS(w, 34, 34), kind && BITS(w, 50, 50), vector, bits,
                               kind == 2 ? VF_U8 : fmt);
    VecOperand s2 = usse2_src12(LO(w, 0, 5), LO(w, 28, 29), BITS(w, 48, 48), vector, bits, fmt);

    if (type > 5 || kind == 3) {
        return USSE_ERR_UNSUPPORTED;
    }
    if (!usse_pred3(st, BITS(w, 56, 58))) {
        return USSE_OK;
    }
    if (vector) {
        s1.swz = usse2_swizzle4(BITS(w, 35, 38), false);
        s2.swz = s1.swz;
        s0.swz = BITS(w, 53, 53) ? s1.swz : SWZ_XYZW;
        if (type != 3 && !dst.internal) {
            mask = type == 4 ? (mask & 1 ? 3u : 0u) | (mask & 4 ? 0xcu : 0u) : mask & 3;
        }
    } else {
        mask = 1;
    }
    for (uint32_t n = 0; n < count; n++) {
        uint32_t v[4] = { 0 };

        /* every channel is read before any is written: a vector may overlap itself */
        for (uint32_t i = 0; i < 4; i++) {
            const VecOperand *src = &s1;
            int slot = 2;
            uint32_t chan;

            if (!(mask >> i & 1)) {
                continue;
            }
            if (kind) {
                float t[4];

                if (i32 && kind == 1) {
                    uint32_t raw;

                    if (!usse2_read_bits(st, &s0, usse2_repeat_offset(st, &s0, 1, n, mult), 0, &raw)) {
                        return USSE_ERR_REGISTER;
                    }
                    /* only the sign and zeroness count, which a float keeps for every 32 bit integer */
                    t[i] = (float)(int32_t)raw;
                } else if (!usse2_read(st, &s0, usse2_repeat_offset(st, &s0, 1, n, mult), 1u << i, t)) {
                    return USSE_ERR_REGISTER;
                }
                if (!compare_zero(method, t[i])) {
                    src = &s2;
                    slot = 3;
                }
            }
            chan = swz_chan(src->swz, i);
            if (chan > CH_W) {
                float c[4];

                if (chan == CH_BAD || !usse2_read(st, src, 0, 1u << i, c)) {
                    return USSE_ERR_REGISTER;
                }
                v[i] = fmt == VF_F32 || (fmt == VF_F16 && dst.internal) ? as_bits(c[i]) :
                       (fmt == VF_F16 ? usse_f32_to_f16(c[i], true) : (uint32_t)(int32_t)(c[i] * 255.0f) & 0x3ff);
                continue;
            }
            if (!usse2_read_bits(st, src, usse2_repeat_offset(st, src, slot, n, mult), chan, &v[i])) {
                return USSE_ERR_REGISTER;
            }
            if (fmt == VF_F16 && src->internal != dst.internal) {
                /* internal registers hold a f16 channel as f32 */
                v[i] = dst.internal ? as_bits(usse_f16_to_f32((uint16_t)v[i])) :
                                      usse_f32_to_f16(as_float(v[i]), true);
            }
        }
        for (uint32_t i = 0; i < 4; i++) {
            if (mask >> i & 1 && !usse2_write_bits(st, &dst, usse2_repeat_offset(st, &dst, 0, n, mult), i, v[i])) {
                return USSE_ERR_REGISTER;
            }
        }
    }
    return USSE_OK;
}

/* what 1.0 is in a normalized integer format */
static float format_unit(VecFormat f)
{
    switch (f) {
    case VF_U8:
        return 255.0f;
    case VF_S8:
        return 127.0f;
    case VF_U16:
        return 65535.0f;
    default:
        return 32767.0f;
    }
}

static uint32_t to_integer(float v, VecFormat fmt, bool scale)
{
    float unit = format_unit(fmt), lo, hi;
    bool sgn = fmt == VF_S8 || fmt == VF_S16;

    if (scale) {
        v = nearbyintf(fminf(fmaxf(v, sgn ? -1.0f : 0.0f), 1.0f) * unit);
    }
    /* out of range values saturate, nan becomes the lower bound */
    lo = sgn ? -unit - 1.0f : 0.0f;
    hi = unit;
    v = fminf(fmaxf(v, lo), hi);
    return (uint32_t)(int32_t)v;
}

/* hw 08: vpck, up to four channels from one format to another. a f32 source is the vector s1.xy, s2.xy, any
 * other comes from s1 alone */
USSEStatus usse2_exec_vpck(USSEState *st, uint64_t w)
{
    VecFormat sfmt = (VecFormat)BITS(w, 41, 43), dfmt = (VecFormat)BITS(w, 38, 40);
    uint32_t mask = BITS(w, 34, 37), count = BITS(w, 44, 47) + 1;
    bool sreal = is_real(sfmt), dreal = is_real(dfmt), scale = LO(w, 18, 18);
    uint32_t c0 = LO(w, 0, 0) | (sfmt == VF_F32 ? LO(w, 7, 7) : LO(w, 1, 1)) << 1;
    uint32_t sel[4] = { c0, LO(w, 16, 17), LO(w, 14, 15), LO(w, 19, 20) };
    int32_t mult = sreal ? 2 : 1;
    VecOperand dst = usse2_dst(LO(w, 21, 27), HI(w, 0, 1), BITS(w, 51, 51), false, 7, dfmt);
    VecOperand s1 = usse2_src12(sreal ? LO(w, 8, 13) : LO(w, 7, 13), LO(w, 30, 31), BITS(w, 49, 49), sreal, 7, sfmt);
    VecOperand s2 = usse2_src12(LO(w, 1, 6), LO(w, 28, 29), BITS(w, 48, 48), true, 7, sfmt);
    bool two = sfmt == VF_F32 && s2.bank != BANK_IMM && !s1.internal;

    if (sfmt == VF_O8 || dfmt == VF_O8 || (dfmt == VF_C10 && !sreal) || (sfmt == VF_C10 && !dreal)) {
        return USSE_ERR_UNSUPPORTED;
    }
    if (!usse_pred3(st, BITS(w, 56, 58))) {
        return USSE_OK;
    }
    if (two && s1.bank == s2.bank && s1.num == s2.num && s1.idx == s2.idx && !(mask & (mask + 1))) {
        /* the same register twice with a plain swizzle is one four channel vector */
        bool plain = true;

        for (uint32_t i = 0; i < 4; i++) {
            plain &= !(mask >> i & 1) || sel[i] == i;
        }
        two = !plain;
    }
    if ((!(sreal && dreal) && !(scale && (sfmt == VF_U8 || dfmt == VF_U8))) || (sfmt == VF_C10 && dfmt == VF_C10)) {
        /* the selects then name the enabled channels in order, not by position */
        uint32_t in[4] = { sel[0], sel[1], sel[2], sel[3] }, taken = 0;
        bool pairs = (sfmt == VF_U8 || dfmt == VF_U8) && mask == 0xf;

        for (uint32_t i = 0; i < 4; i++) {
            if (mask >> i & 1) {
                sel[i] = in[pairs ? i % 2 : taken++];
            }
        }
    }
    for (uint32_t n = 0; n < count; n++) {
        int32_t off1 = usse2_repeat_offset(st, &s1, 2, n, mult), off2 = usse2_repeat_offset(st, &s2, 3, n, mult);
        int32_t off0 = usse2_repeat_offset(st, &dst, 0, n, 1);
        float v[4] = { 0 };

        for (uint32_t i = 0; i < 4; i++) {
            const VecOperand *src = two && sel[i] >= 2 ? &s2 : &s1;
            VecOperand one = *src;
            float c[4];

            if (!(mask >> i & 1)) {
                continue;
            }
            one.swz = (Swizzle)(two ? sel[i] & 1 : sel[i]);
            if (!usse2_read(st, &one, src == &s2 ? off2 : off1, 1, c)) {
                return USSE_ERR_REGISTER;
            }
            v[i] = c[0];
            if (!sreal && dreal && scale) {
                v[i] = fmaxf(v[i] / format_unit(sfmt), -1.0f);
            }
        }
        if (dreal) {
            if (!usse2_write(st, &dst, off0, mask, v)) {
                return USSE_ERR_REGISTER;
            }
            continue;
        }
        for (uint32_t i = 0; i < 4; i++) {
            /* integers narrow by dropping bits, floats saturate */
            uint32_t bits = sreal ? to_integer(v[i], dfmt, scale) : (uint32_t)(int32_t)v[i];

            if (mask >> i & 1 && !usse2_write_bits(st, &dst, off0, i, bits)) {
                return USSE_ERR_REGISTER;
            }
        }
    }
    return USSE_OK;
}

/* the float alu of a test on the channels of mask. false for an operation it does not have */
static bool test_float(uint32_t op, const float a[4], const float b[4], uint32_t mask, float r[4])
{
    for (int i = 0; i < 4; i++) {
        if (!(mask >> i & 1)) {
            continue;
        }
        switch (op) {
        case 2:
            r[i] = a[i] + b[i];
            break;
        case 3:
            r[i] = a[i] - floorf(b[i]);
            break;
        case 4 ... 7:
            r[i] = usse_scalar_op(op - 4, a[i]);
            break;
        case 8:
            r[i] = a[0] * b[0] + a[1] * b[1] + a[2] * b[2] + a[3] * b[3];
            break;
        case 9:
            r[i] = fminf(a[i], b[i]);
            break;
        case 10:
            r[i] = fmaxf(a[i], b[i]);
            break;
        case 13:
            r[i] = a[i] * b[i];
            break;
        case 14:
            r[i] = a[i] - b[i];
            break;
        default:
            return false;  /* 11 and 12 are derivatives, which would need the quad */
        }
    }
    return true;
}

/* hw 09: vtst compares an alu result with zero into a predicate. hw 0f: vtstmsk writes 1.0 or 0.0 (all ones or
 * zeros for a bitwise test) to a register instead */
USSEStatus usse2_exec_vtst(USSEState *st, uint64_t w, bool mask_form)
{
    uint32_t group = LO(w, 18, 19), op = LO(w, 14, 17), chan = BITS(w, 36, 38);
    bool wben = LO(w, 20, 20), neg1 = BITS(w, 50, 50), as_f32 = BITS(w, 47, 47);
    float r[4] = { 0 };

    if (BITS(w, 44, 45) || wben != mask_form) {
        return USSE_ERR_UNSUPPORTED;  /* repeats, and a test that keeps its alu result (or a mask it drops) */
    }
    if (!usse_pred3(st, BITS(w, 56, 58))) {
        return USSE_OK;
    }
    if (group == 0) {
        VecFormat fmt = as_f32 ? VF_F32 : VF_F16;
        VecOperand s1 = usse2_src12(LO(w, 7, 13), LO(w, 30, 31), BITS(w, 49, 49), true, 8, fmt);
        VecOperand s2 = usse2_src12(LO(w, 0, 6), LO(w, 28, 29), BITS(w, 48, 48), true, 8, fmt);
        VecOperand dst = usse2_dst(LO(w, 21, 27), HI(w, 0, 1), BITS(w, 51, 51), true, 8, fmt);
        uint32_t mask = mask_form ? (BITS(w, 36, 37) == 2 ? 0xf : 1) : 1u << (chan & 3);
        uint32_t src_mask = op == 8 ? 0xf : mask;
        bool needs2 = op < 4 || op > 7;
        float a[4] = { 0 }, b[4] = { 0 };

        if (mask_form ? BITS(w, 36, 37) == 3 : chan > 3) {
            return USSE_ERR_UNSUPPORTED;
        }
        s1.neg = neg1;
        s2.swz = BITS(w, 46, 46) ? SWZ(X, X, X, X) : SWZ_XYZW;
        if (!usse2_read(st, &s1, 0, src_mask, a) || (needs2 && !usse2_read(st, &s2, 0, src_mask, b))) {
            return USSE_ERR_REGISTER;
        }
        if (!test_float(op, a, b, mask, r)) {
            return USSE_ERR_UNSUPPORTED;
        }
        if (!mask_form) {
            st->p[BITS(w, 34, 35)] = usse_test_cond(w, r[chan]);
            return USSE_OK;
        }
        for (int i = 0; i < 4; i++) {
            r[i] = usse_test_cond(w, r[i]) ? 1.0f : 0.0f;
        }
        return usse2_write(st, &dst, 0, mask, r) ? USSE_OK : USSE_ERR_REGISTER;
    }
    {
        Operand a = usse_operand_src(st, w, 1, true), b = usse_operand_src(st, w, 2, true);
        uint32_t bits = 0;
        int chans = 1;
        bool pass;

        if (neg1) {
            return USSE_ERR_UNSUPPORTED;
        }
        if (group == 1 && op >= 14) {
            /* 32 bit subtracts: a compare, so the result must not wrap */
            uint32_t x, y;
            int64_t d;

            if (!usse_read(st, a, 0, &x) || !usse_read(st, b, 0, &y)) {
                return USSE_ERR_REGISTER;
            }
            d = op == 14 ? (int64_t)(int32_t)x - (int32_t)y : (int64_t)x - (int64_t)y;
            r[0] = d < 0 ? -1.0f : (d > 0 ? 1.0f : 0.0f);
        } else if (!usse_test_alu(st, group << 4 | op, a, b, 0, 0, &bits, r, &chans)) {
            return USSE_ERR_UNSUPPORTED;
        }
        if (!mask_form) {
            if (chan > 3 || (int)chan >= chans) {
                return USSE_ERR_UNSUPPORTED;
            }
            st->p[BITS(w, 34, 35)] = usse_test_cond(w, r[chan]);
            return USSE_OK;
        }
        if (group != 3) {
            return USSE_ERR_UNSUPPORTED;
        }
        pass = usse_test_cond(w, r[0]);
        return usse_write(st, usse_operand_dst(st, w, true), 0, pass ? UINT32_MAX : 0) ? USSE_OK
                                                                                        : USSE_ERR_REGISTER;
    }
}
