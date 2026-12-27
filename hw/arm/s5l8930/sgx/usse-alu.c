/*
 * usse float, move, dual issue, pack, test and bitwise classes (hw 00-06, 08-0f, 1b), see usse-internal.h.
 * semantics are ISA.md's hardware facts where it has them (fadm, fmsa, fminmax, the pck rounding rules,
 * movc per byte / half / channel, the test conditions); the rest is marked where it is a reading of the
 * field names
 */
#include "usse-internal.h"

static float apply_mods(float v, bool neg, bool abs)
{
    if (abs) {
        v = fabsf(v);
    }
    return neg ? -v : v;
}

/* the result of a float class op, the product rounded before the add (fmad is not fused) */
static float mad(float a, float b, float c)
{
    volatile float p = a * b;

    return p + c;
}

float usse_scalar_op(uint32_t op, float x)
{
    switch (op) {
    case 0:
        return 1.0f / x;
    case 1:
        return 1.0f / sqrtf(x);
    case 2:
        return log2f(x);
    case 3:
        return exp2f(x);
    case 4:
        return sqrtf(x);
    case 5:
        return sinf(x * (float)M_PI_2);  /* the argument is in quarter turns */
    case 6:
        return cosf(x * (float)M_PI_2);
    default:
        return NAN;
    }
}

/* hw 0 (fmad fadm fmsa fsubflr), hw 2 (fdp fdpc fddp fddpc) and hw 3 (fmaxmin fminmax) */
USSEStatus usse_exec_float(USSEState *st, uint64_t w, uint32_t op)
{
    uint32_t sub = HI(w, 9, 10);
    bool fmt = H1(w, 22);
    /* h7 modifies src0: a negate in the mads, abs in fddp */
    bool neg1 = H1(w, 5), abs1 = H1(w, 6), neg2 = H1(w, 3), abs2 = H1(w, 4), mod0 = H1(w, 7);
    bool has_src0, fddp = op == 0x02 && (sub == 1 || sub == 2);
    Repeat rep;
    Operand dst, s0 = { .bank = BANK_BAD }, s1, s2;

    if (!usse_pred3(st, HI(w, 24, 26))) {
        return USSE_OK;
    }
    if (op == 0x02 && sub == 3) {
        return USSE_ERR_UNSUPPORTED;
    }
    if (op == 0x03) {
        sub = H1(w, 9);
    }
    has_src0 = (op == 0x00 && sub != 3) || fddp;
    rep = usse_float_repeat(w);
    dst = usse_decode_dst(w, !fddp);
    s1 = usse_decode_src(w, 1, true);
    s2 = usse_decode_src(w, 2, true);
    if (has_src0) {
        s0 = usse_decode_src0(w, -1);
    }
    if (fmt) {
        s0 = usse_format_f16(s0);
        s1 = usse_format_f16(s1);
        s2 = usse_format_f16(s2);
    }
    if (op == 0x02 && sub == 2) {
        /* fddpc has no source modifiers: h3-8 are its clip plane fields */
        neg1 = abs1 = neg2 = abs2 = mod0 = false;
    }
    if (dst.bank == BANK_BAD || s1.bank == BANK_BAD || s2.bank == BANK_BAD) {
        return USSE_ERR_UNSUPPORTED;
    }

    if (op == 0x02) {
        float acc0 = 0.0f, acc1 = 0.0f;
        uint32_t last = 0;

        for (uint32_t n = 0; n < rep.count; n++) {
            float a = 0.0f, b, c;

            if (!(rep.mask >> n & 1)) {
                continue;
            }
            last = n;
            if (!usse_read_float(st, s1, usse_repeat_offset(st, &rep, 2, n), &b) ||
                !usse_read_float(st, s2, usse_repeat_offset(st, &rep, 3, n), &c) ||
                (fddp && !usse_read_float(st, s0, usse_repeat_offset(st, &rep, 1, n), &a))) {
                return USSE_ERR_REGISTER;
            }
            b = apply_mods(b, neg1, abs1);
            c = apply_mods(c, neg2, abs2);
            if (fddp) {
                a = apply_mods(a, false, mod0);
                acc0 = mad(a, b, acc0);
                acc1 = mad(a, c, acc1);
            } else {
                acc0 = mad(b, c, acc0);
            }
        }
        /* one result, in the last run iteration's destination (hwt_p7 fdp_rpt, `[rpt=n moe]` on an sgx545) */
        if (!usse_write(st, dst, usse_repeat_offset(st, &rep, 0, last), write_f32(acc0))) {
            return USSE_ERR_REGISTER;
        }
        if (fddp) {
            st->r[INTERNAL_BASE + H1(w, 19)] = write_f32(acc1);
            if (sub == 2) {
                st->clip[HI(w, 3, 5)] = write_f32(acc0);
                st->clip[HI(w, 6, 8)] = write_f32(acc1);
            }
        } else if (L1(w, 14)) {
            st->clip[LO(w, 15, 17)] = write_f32(acc0);  /* fdpc's clip plane result */
        }
        return USSE_OK;
    }

    for (uint32_t n = 0; n < rep.count; n++) {
        float x = 0.0f, y, z, res;

        if (!(rep.mask >> n & 1)) {
            continue;
        }
        if ((has_src0 && !usse_read_float(st, s0, usse_repeat_offset(st, &rep, 1, n), &x)) ||
            !usse_read_float(st, s1, usse_repeat_offset(st, &rep, 2, n), &y) ||
            !usse_read_float(st, s2, usse_repeat_offset(st, &rep, 3, n), &z)) {
            return USSE_ERR_REGISTER;
        }
        /* h7 negates src0 on the 535: a lowp secondary's `1.0 - b` is `fmad pa13, pa5 [h7], c52, c52` */
        x = apply_mods(x, mod0, false);
        y = apply_mods(y, neg1, abs1);
        z = apply_mods(z, neg2, abs2);
        if (op == 0x03) {
            /*
             * the 535's hw 3 is a two source min / max, not the 545's three source clamp: h9 clear is min, set
             * is max, and src0 (always r0 in the compiler's code) is not read. glprobe case 38's
             * clamp(v, u.x, u.y) is `fminmax r0, r0, sa5, v` (max with u.x) then `fmaxmin r0, r0, sa7, r0` (min
             * with u.y), and case 21's point size constant is `fmaxmin pa7, r0, 511, 8` = 8
             */
            res = sub ? fmaxf(y, z) : fminf(y, z);
        } else {
            switch (sub) {
            case 0:
                res = mad(x, y, z);
                break;
            case 1:
                res = (x + y) * z;
                break;
            case 2:
                res = mad(y, z, 0.0f) + x * x;
                break;
            default:
                res = y - floorf(z);
                break;
            }
        }
        if (!usse_write(st, dst, usse_repeat_offset(st, &rep, 0, n), write_f32(res))) {
            return USSE_ERR_REGISTER;
        }
    }
    return USSE_OK;
}

/* reads a c10 channel as a float: a signed 10 bit value over 255, clamped to [-2, 2]; channel 3 of a 32 bit
 * register is the unsigned 2 bit field in bits 30-31 */
static float c10_channel(uint32_t v, uint32_t chan)
{
    float f;

    if (chan == 3) {
        return (float)(v >> 30) / 255.0f;
    }
    f = (float)sign_extend_bits(v >> (10 * chan) & 0x3ff, 10) / 255.0f;
    return f < -2.0f ? -2.0f : (f > 2.0f ? 2.0f : f);
}

/* hw 1: frcp frsq flog2 fexp2 fsqrt fsin fcos; the single source is in the src1 slot */
USSEStatus usse_exec_scalar(USSEState *st, uint64_t w)
{
    uint32_t op = HI(w, 9, 10) | H1(w, 16) << 2;
    bool f16_src = H1(w, 7), c10_src = H1(w, 8), f16_dst = H1(w, 2);
    uint32_t chan = HI(w, 3, 4);
    Operand dst = usse_decode_dst(w, true), src = usse_decode_src(w, 1, true);
    Repeat rep = usse_mask_repeat(w);

    if (!usse_pred3(st, HI(w, 24, 26))) {
        return USSE_OK;
    }
    if (op > 6 || dst.bank == BANK_BAD || src.bank == BANK_BAD) {
        return USSE_ERR_UNSUPPORTED;
    }
    for (uint32_t n = 0; n < rep.count; n++) {
        uint32_t v;
        float x, res;

        if (!(rep.mask >> n & 1)) {
            continue;
        }
        if (!usse_read(st, src, usse_repeat_offset(st, &rep, 2, n), &v)) {
            return USSE_ERR_REGISTER;
        }
        if (f16_src) {
            x = usse_f16_to_f32((uint16_t)(v >> (16 * (chan & 1))));
        } else if (c10_src) {
            x = c10_channel(v, chan);
        } else {
            x = read_f32(v);
        }
        x = apply_mods(x, H1(w, 5), H1(w, 6));
        res = usse_scalar_op(op, x);
        if (f16_dst && f16_src) {
            /* the f16 result goes into the half the source half selects, the other half is zeroed */
            v = (uint32_t)usse_f32_to_f16(res, true) << (16 * (chan & 1));
        } else {
            v = write_f32(res);
        }
        if (!usse_write(st, dst, usse_repeat_offset(st, &rep, 0, n), v)) {
            return USSE_ERR_REGISTER;
        }
    }
    return USSE_OK;
}

/* the two lanes an fmad16 source swizzle gives: 0 lo hi, 1 lo lo, 2 hi hi, 3 the register as f32 */
static void f16_swizzle(uint32_t v, uint32_t swz, float out[2])
{
    float lo = usse_f16_to_f32((uint16_t)v), hi = usse_f16_to_f32((uint16_t)(v >> 16));

    switch (swz) {
    case 0:
        out[0] = lo;
        out[1] = hi;
        break;
    case 1:
        out[0] = out[1] = lo;
        break;
    case 2:
        out[0] = out[1] = hi;
        break;
    default:
        out[0] = out[1] = usse_f16_to_f32(usse_f32_to_f16(read_f32(v), true));
        break;
    }
}

/*
 * hw 6: fmad16, both f16 lanes of whole registers, rounded to nearest. the 535 repeats it like the float
 * classes (rcnt in h21, count or mask in h12-15, operands stepping through the moe state): a vec4 mediump
 * `v * b + c` is one fmad16 with h21 and h12 (two registers), while a vec4 split over two fmad16s sets only
 * h12 on each (mask 1, one register). the 545's src1 and src2 swizzles (h13 + h18, h21-22) overlap that
 * repeat and the 535 compiler never swizzles an fmad16 (it moves operands with smlsi and uses fmad), so only
 * src0's h9-10 select is kept
 */
USSEStatus usse_exec_fmad16(USSEState *st, uint64_t w)
{
    uint32_t swz[3] = { HI(w, 9, 10), 0, 0 };
    Operand dst = usse_decode_dst(w, true), s[3] = { usse_decode_src0(w, -1), usse_decode_src(w, 1, true),
                                                    usse_decode_src(w, 2, true) };
    Repeat rep = usse_float_repeat(w);

    if (!usse_pred3(st, HI(w, 24, 26))) {
        return USSE_OK;
    }
    if (dst.bank == BANK_BAD || s[1].bank == BANK_BAD || s[2].bank == BANK_BAD) {
        return USSE_ERR_UNSUPPORTED;
    }
    for (uint32_t n = 0; n < rep.count; n++) {
        float v[3][2];
        uint32_t out = 0;

        if (!(rep.mask >> n & 1)) {
            continue;
        }
        for (int i = 0; i < 3; i++) {
            uint32_t raw;

            if (!usse_read(st, s[i], usse_repeat_offset(st, &rep, i + 1, n), &raw)) {
                return USSE_ERR_REGISTER;
            }
            f16_swizzle(raw, swz[i], v[i]);
        }
        for (int lane = 0; lane < 2; lane++) {
            /* h7 negates src0: the compiler's `-v * b + c` is fmad16 with h7 over unnegated b and c */
            float a = apply_mods(v[0][lane], H1(w, 7), false);
            float b = apply_mods(v[1][lane], H1(w, 5), H1(w, 6));
            float c = apply_mods(v[2][lane], H1(w, 3), H1(w, 4));

            out |= (uint32_t)usse_f32_to_f16(a * b + c, true) << (16 * lane);
        }
        if (!usse_write(st, dst, usse_repeat_offset(st, &rep, 0, n), out)) {
            return USSE_ERR_REGISTER;
        }
    }
    return USSE_OK;
}

/* movc's condition on one signed element */
static bool movc_cond(uint32_t cond, int32_t v)
{
    switch (cond) {
    case 0:
        return v == 0;
    case 1:
        return v != 0;
    case 2:
        return v < 0;
    default:
        return v >= 0;
    }
}

static bool movc_cond_f32(uint32_t cond, uint32_t v)
{
    bool nan = (v >> 23 & 0xff) == 0xff && (v & 0x7fffff);
    bool zero = !(v >> 23 & 0xff);  /* zero and denormals */

    switch (cond) {
    case 0:
        return zero;
    case 1:
        return !zero;
    case 2:
        return !nan && !zero && (v >> 31);
    default:
        return !nan && (zero || !(v >> 31));
    }
}

/* movc: d = test(s0) ? s1 : s2 per element of the type (u8 bytes, i16 halves, c10 channels) */
static uint32_t movc_select(uint32_t type, uint32_t cond, uint32_t t, uint32_t a, uint32_t b)
{
    uint32_t out = 0;

    switch (type) {
    case 1:
        for (int i = 0; i < 4; i++) {
            uint32_t m = 0xffu << (8 * i);

            out |= (movc_cond(cond, (int8_t)(t >> (8 * i))) ? a : b) & m;
        }
        return out;
    case 2:
        for (int i = 0; i < 2; i++) {
            uint32_t m = 0xffffu << (16 * i);

            out |= (movc_cond(cond, (int16_t)(t >> (16 * i))) ? a : b) & m;
        }
        return out;
    case 3:
        return movc_cond(cond, (int32_t)t) ? a : b;
    case 4:
        return movc_cond_f32(cond, t) ? a : b;
    default:
        for (int i = 0; i < 3; i++) {
            uint32_t m = 0x3ffu << (10 * i);

            out |= (movc_cond(cond, sign_extend_bits(t >> (10 * i) & 0x3ff, 10)) ? a : b) & m;
        }
        /* bits 30-31 hold an unsigned alpha: zero or not */
        out |= (movc_cond(cond, (int32_t)(t >> 30)) ? a : b) & 0xc0000000u;
        return out;
    }
}

/* hw 5: mov and movc */
USSEStatus usse_exec_move(USSEState *st, uint64_t w)
{
    uint32_t form = HI(w, 8, 10);
    Operand dst = usse_decode_dst(w, true);
    Operand s0 = usse_decode_src0(w, -1), s1 = usse_decode_src(w, 1, true), s2 = usse_decode_src(w, 2, true);
    Repeat rep = usse_mask_repeat(w);

    if (!usse_pred3(st, HI(w, 24, 26))) {
        return USSE_OK;
    }
    if (form > 5 || dst.bank == BANK_BAD || s1.bank == BANK_BAD) {
        return USSE_ERR_UNSUPPORTED;  /* op0xf3 (6, 7) is never emitted and its effect is unknown */
    }
    for (uint32_t n = 0; n < rep.count; n++) {
        uint32_t v, t, b;

        if (!(rep.mask >> n & 1)) {
            continue;
        }
        if (form == 0) {
            /* constants and immediates do not step: the clip program fills o2 and o3 with c3 in one repeat */
            int32_t off = s1.bank == BANK_C || s1.bank == BANK_IMM ? 0 : usse_repeat_offset(st, &rep, 2, n);

            if (!usse_read(st, s1, off, &v)) {
                return USSE_ERR_REGISTER;
            }
        } else {
            if (!usse_read(st, s0, usse_repeat_offset(st, &rep, 1, n), &t) ||
                !usse_read(st, s1, usse_repeat_offset(st, &rep, 2, n), &v) ||
                !usse_read(st, s2, usse_repeat_offset(st, &rep, 3, n), &b)) {
                return USSE_ERR_REGISTER;
            }
            v = movc_select(form, H1(w, 7) | H1(w, 22) << 1, t, v, b);
        }
        if (!usse_write(st, dst, usse_repeat_offset(st, &rep, 0, n), v)) {
            return USSE_ERR_REGISTER;
        }
    }
    return USSE_OK;
}

/* hw 1b: a primary op and a secondary op into an internal register in one word (ISA.md "fdual for a
 * compiler", hwt_p12). the secondary reads the internal registers before the primary writes */
USSEStatus usse_exec_fdual(USSEState *st, uint64_t w)
{
    uint32_t pri = H1(w, 18) | H1(w, 19) << 1 | H1(w, 26) << 2, sec = HI(w, 6, 9);
    uint32_t sd = H1(w, 5) | H1(w, 13) << 1, sb = HI(w, 14, 15), sc = H1(w, 10) | H1(w, 21) << 1;
    uint32_t msrc = H1(w, 14) | H1(w, 15) << 1 | H1(w, 21) << 2;
    bool fmt = H1(w, 22);
    Operand dst = usse_decode_dst(w, false);
    Operand s0 = usse_decode_src0(w, -1), s1 = usse_decode_src(w, 1, true), s2 = usse_decode_src(w, 2, true);
    uint32_t count = H1(w, 12) + 1;
    float i[3], secv = 0.0f;
    float sv[3];

    if (!usse_pred2(st, HI(w, 24, 25))) {
        return USSE_OK;
    }
    if (fmt) {
        s0 = usse_format_f16(s0);
        s1 = usse_format_f16(s1);
        s2 = usse_format_f16(s2);
    }
    if (dst.bank == BANK_BAD || s1.bank == BANK_BAD || s2.bank == BANK_BAD || sec == 1 || sec == 14 ||
        pri == 6) {
        return USSE_ERR_UNSUPPORTED;  /* the f16 and integer pairings were not interpreted on hardware */
    }
    for (int k = 0; k < 3; k++) {
        i[k] = read_f32(st->r[INTERNAL_BASE + k]);
    }
    if (!usse_read_float(st, s0, 0, &sv[0]) || !usse_read_float(st, s1, 0, &sv[1]) ||
        !usse_read_float(st, s2, 0, &sv[2])) {
        return USSE_ERR_REGISTER;
    }
    /* secondary, once, from the values before this word */
    {
        float a = sd == 3 ? sv[0] : i[sd], b = sb == 3 ? sv[1] : i[sb], c = sc == 3 ? sv[2] : i[sc];

        switch (sec) {
        case 0:
            secv = mad(a, b, c);
            break;
        case 2:
            secv = a * a + b * c;
            break;
        case 3:
            secv = b - floorf(c);
            break;
        case 4:
            secv = fminf(fmaxf(a, b), c);
            break;
        case 5 ... 10: {
            static const uint32_t map[6] = { 0, 1, 3, 2, 5, 6 };  /* frcp frsq fexp2 flog2 fsin fcos */

            secv = usse_scalar_op(map[sec - 5], b);
            break;
        }
        case 11:
            secv = b + c;
            break;
        case 12:
            secv = b - c;
            break;
        case 13:
            secv = b * c;
            break;
        default:
            secv = msrc < 3 ? i[msrc] : (msrc >= 4 && msrc <= 6 ? sv[msrc - 4] : 0.0f);
            break;
        }
    }
    for (uint32_t n = 0; n < count; n++) {
        float a, b, c, res;

        if (!usse_read_float(st, s0, (int32_t)n, &a) || !usse_read_float(st, s1, (int32_t)n, &b) ||
            !usse_read_float(st, s2, (int32_t)n, &c)) {
            return USSE_ERR_REGISTER;
        }
        b = H1(w, 4) ? -b : b;
        c = H1(w, 3) ? -c : c;
        switch (pri) {
        case 0:
            res = mad(a, b, c);
            break;
        case 1:
            res = b;
            break;
        case 2:
            res = (a + b) * c;
            break;
        case 3:
            res = a * a + b * c;
            break;
        case 4:
            res = a * b;
            st->r[INTERNAL_BASE] = write_f32(a * c);
            break;
        case 5:
            res = fminf(fmaxf(a, b), c);
            break;
        default:
            res = b * b + c * c;
            break;
        }
        if (!usse_write(st, dst, (int32_t)n, write_f32(res))) {
            return USSE_ERR_REGISTER;
        }
    }
    st->r[INTERNAL_BASE + (sd == 3 ? 0 : sd)] = write_f32(secv);
    return USSE_OK;
}

/* pck formats */
enum { FMT_U8, FMT_S8, FMT_O8, FMT_U16, FMT_S16, FMT_F16, FMT_F32, FMT_C10 };

static bool fmt_is_float(uint32_t f)
{
    return f == FMT_F16 || f == FMT_F32;
}

/* one source element of a pck, as a real value in the format's own units (integers for the integer
 * formats, 255 = 1.0 for c10) */
static double pck_extract(uint32_t v, uint32_t fmt, uint32_t lane)
{
    switch (fmt) {
    case FMT_U8:
        return (double)(v >> (8 * lane) & 0xff);
    case FMT_S8:
        return (double)(int8_t)(v >> (8 * lane));
    case FMT_O8:
        return (double)(v >> (8 * lane) & 0xff) - 128.0;  /* offset 8 bit: a reading of the name */
    case FMT_U16:
        return (double)(v >> (16 * (lane >> 1)) & 0xffff);
    case FMT_S16:
        return (double)(int16_t)(v >> (16 * (lane >> 1)));
    case FMT_F16:
        return (double)usse_f16_to_f32((uint16_t)(v >> (16 * (lane >> 1))));
    case FMT_F32:
        return (double)read_f32(v);
    default:
        if (lane == 3) {
            return (double)(v >> 30);
        }
        return (double)sign_extend_bits(v >> (10 * lane) & 0x3ff, 10);
    }
}

/* what one unit of the format is worth in normalized terms (the scale of a fixed point format) */
static double pck_unit(uint32_t fmt)
{
    switch (fmt) {
    case FMT_U8:
    case FMT_C10:
        return 255.0;
    case FMT_S8:
    case FMT_O8:
        return 127.0;
    case FMT_U16:
        return 65535.0;
    case FMT_S16:
        return 32767.0;
    default:
        return 1.0;
    }
}

static double round_mode(double x, uint32_t rnd)
{
    switch (rnd) {
    case 1:
        return floor(x);
    case 2:
        return ceil(x);
    case 3:
        return trunc(x);
    default:
        return nearbyint(x);
    }
}

static double clampd(double x, double lo, double hi)
{
    return x < lo ? lo : (x > hi ? hi : x);
}

/* converts one element and returns its bits in the destination format (width per format) */
static uint32_t pck_convert(double x, uint32_t sfmt, uint32_t dfmt, bool scale, uint32_t rnd)
{
    bool sfloat = fmt_is_float(sfmt), dfloat = fmt_is_float(dfmt);

    if (sfloat && !dfloat) {
        /* float to fixed: normalized with scale (u8 always rounds to nearest), c10 is always normalized */
        if (scale || dfmt == FMT_C10) {
            x *= pck_unit(dfmt);
        }
        x = nearbyint(x);
    } else if (!sfloat && dfloat) {
        if (scale || sfmt == FMT_C10) {
            x /= pck_unit(sfmt);
        }
    } else if (sfloat && dfloat) {
        if (scale) {
            x = round_mode(x, rnd);  /* rint */
        }
    } else if (sfmt == FMT_C10 && dfmt != FMT_C10 && dfmt != FMT_U8) {
        x = x / 255.0 * pck_unit(dfmt);  /* c10 to a wider integer keeps its value as a fraction */
    }
    switch (dfmt) {
    case FMT_U8:
        return (uint32_t)clampd(x, 0, 255);
    case FMT_S8:
        return (uint32_t)(int32_t)clampd(x, -128, 127) & 0xff;
    case FMT_O8:
        return (uint32_t)clampd(x + 128.0, 0, 255);
    case FMT_U16:
        return (uint32_t)clampd(x, 0, 65535);
    case FMT_S16:
        return (uint32_t)(int32_t)clampd(x, -32768, 32767) & 0xffff;
    case FMT_F16:
        return usse_f32_to_f16((float)x, false);  /* f32 to f16 truncates whatever rnd says */
    case FMT_F32:
        return write_f32((float)x);
    default:
        return (uint32_t)(int32_t)clampd(x, -512, 511) & 0x3ff;
    }
}

/* hw 8: pck. the enabled destination elements, from low to high, take src1, src2, src1, src2; elements are
 * bytes for the 8 bit formats, halves for the 16 bit ones, channels for c10 and the whole register for f32 */
USSEStatus usse_exec_pck(USSEState *st, uint64_t w)
{
    uint32_t sfmt = HI(w, 9, 11), dfmt = HI(w, 6, 8), dmask = HI(w, 2, 5);
    uint32_t lane[2] = { LO(w, 16, 17), LO(w, 14, 15) };
    bool scale = L1(w, 18);
    uint32_t rnd = LO(w, 19, 20);
    Operand dst = usse_decode_dst(w, true), src[2] = { usse_decode_src(w, 1, true), usse_decode_src(w, 2, true) };
    Repeat rep = usse_mask_repeat(w);

    if (!usse_pred3(st, HI(w, 24, 26))) {
        return USSE_OK;
    }
    if (dst.bank == BANK_BAD || src[0].bank == BANK_BAD || src[1].bank == BANK_BAD) {
        return USSE_ERR_UNSUPPORTED;
    }
    if (!H1(w, 21) && !rep.mask) {
        rep.mask = 1;
    }
    for (uint32_t n = 0; n < rep.count; n++) {
        uint32_t raw[2], out, taken = 0;
        int nelem, width;
        /* a whole c10 colour: with all four channels selected and the scale bit set a c10 to c10 pack is a
         * vector move, the es2 compiler's `pck.c10.c10 i1, sa8, sa7` (c's rgb in sa8, its alpha in sa7) and ca's
         * `pck.c10.c10 i0, pa0, pa1` before a sop3 on i0. without scale it stays a per channel pack: a lowp
         * secondary broadcasts c.a with `pck.c10.c10 pa7, pa5, pa5` (glprobe case 39) */
        bool colour = sfmt == FMT_C10 && dfmt == FMT_C10 && dmask == 0xf && scale;
        const int16_t *src2_alpha;

        if (!(rep.mask >> n & 1)) {
            continue;
        }
        src2_alpha = colour ? usse_c10_alpha(st, src[1], usse_repeat_offset(st, &rep, 3, n)) : NULL;
        if (!usse_read(st, src[0], usse_repeat_offset(st, &rep, 2, n), &raw[0]) ||
            !usse_read(st, src[1], usse_repeat_offset(st, &rep, 3, n), &raw[1]) ||
            !usse_read(st, dst, usse_repeat_offset(st, &rep, 0, n), &out)) {
            return USSE_ERR_REGISTER;
        }
        switch (dfmt) {
        case FMT_U8:
        case FMT_S8:
        case FMT_O8:
            nelem = 4;
            width = 8;
            break;
        case FMT_U16:
        case FMT_S16:
        case FMT_F16:
            nelem = 2;
            width = 16;
            break;
        case FMT_F32:
            nelem = 1;
            width = 32;
            break;
        default:
            nelem = 4;
            width = 10;
            break;
        }
        for (int e = 0; e < nelem; e++) {
            uint32_t enabled, shift, field_mask, bits;

            if (nelem == 4) {
                enabled = dmask >> e & 1;
            } else if (nelem == 2) {
                enabled = (dmask >> (2 * e) & 3) != 0;
            } else {
                enabled = dmask != 0;
            }
            if (!enabled) {
                continue;
            }
            uint32_t which = taken++ & 1, chan = lane[which];
            double x;

            if (colour) {
                /* rgb from src1's three channels, alpha from src2's (channel 0 of a 32 bit register) */
                which = e == 3;
                chan = e == 3 ? lane[1] : (uint32_t)e;
            }
            x = colour && e == 3 && src2_alpha ? (double)*src2_alpha : pck_extract(raw[which], sfmt, chan);
            bits = pck_convert(x, sfmt, dfmt, scale, rnd);
            if (dfmt == FMT_C10 && e == 3) {
                /* the 32 bit register keeps a 2 bit alpha, an internal register all 10 */
                int16_t *alpha = usse_c10_alpha(st, dst, usse_repeat_offset(st, &rep, 0, n));

                if (alpha) {
                    *alpha = (int16_t)sign_extend_bits(bits & 0x3ff, 10);
                }
                shift = 30;
                field_mask = 3;
                bits = bits >> 8 & 3;
            } else {
                shift = (uint32_t)(e * width);
                field_mask = width == 32 ? 0xffffffffu : (1u << width) - 1;
            }
            out = (out & ~(field_mask << shift)) | (bits & field_mask) << shift;
        }
        if (!usse_write(st, dst, usse_repeat_offset(st, &rep, 0, n), out)) {
            return USSE_ERR_REGISTER;
        }
    }
    return USSE_OK;
}

/* the alu of a test: per channel results of one of the groups of l14-19. chans is the number of channels the
 * result has (1 for the 32 bit groups) */
bool usse_test_alu(USSEState *st, uint32_t alu, Operand a, Operand b, int32_t off_a, int32_t off_b,
                   uint32_t *bits, float res[4], int *chans)
{
    uint32_t group = alu >> 4 & 3, sub = alu & 0xf;
    uint32_t va, vb;

    if (!usse_read(st, a, off_a, &va) || !usse_read(st, b, off_b, &vb)) {
        return false;
    }
    *chans = 1;
    switch (group) {
    case 0: {
        float x, y, r;

        if (!usse_read_float(st, a, off_a, &x) || !usse_read_float(st, b, off_b, &y)) {
            return false;
        }
        switch (sub) {
        case 0:
            r = x + y;
            break;
        case 3:
            r = x - floorf(y);
            break;
        case 4 ... 7:
            r = usse_scalar_op(sub - 4, x);
            break;
        case 8:
        case 13:
            r = x * y;
            break;
        case 9:
            r = fminf(x, y);
            break;
        case 10:
            r = fmaxf(x, y);
            break;
        case 11:
        case 12:
            r = 0.0f;  /* a derivative inside a test: no neighbours here */
            break;
        case 14:
            r = x - y;
            break;
        default:
            return false;
        }
        res[0] = r;
        *bits = write_f32(r);
        return true;
    }
    case 1: {
        int64_t r;

        switch (sub) {
        case 6:
            r = (int64_t)(int16_t)va + (int16_t)vb;
            break;
        case 7:
            r = (int64_t)(int16_t)va - (int16_t)vb;
            break;
        case 8:
            r = (int64_t)(int16_t)va * (int16_t)vb;
            break;
        case 9:
            r = (int64_t)(uint16_t)va + (uint16_t)vb;
            break;
        case 10:
            r = (int64_t)(uint16_t)va - (uint16_t)vb;
            break;
        case 11:
            r = (int64_t)(uint16_t)va * (uint16_t)vb;
            break;
        case 12:
            r = (int64_t)(int32_t)va + (int32_t)vb;
            break;
        case 13:
            r = (int64_t)va + vb;
            break;
        default:
            return false;
        }
        res[0] = (float)(int32_t)r;
        *bits = (uint32_t)r;
        return true;
    }
    case 2: {
        /* per channel 8 bit or c10 arithmetic: fpadd8 (7) and fpsub8 (8) are add and subtract, and the
         * i8op forms 0 to 3 the same pair as ima8 encodes them (add, then subtract) */
        bool c10 = a.c10 || b.c10;
        int n = c10 ? 3 : 4;

        *bits = 0;
        for (int c = 0; c < n; c++) {
            int32_t x = c10 ? sign_extend_bits(va >> (10 * c) & 0x3ff, 10) : (int32_t)(va >> (8 * c) & 0xff);
            int32_t y = c10 ? sign_extend_bits(vb >> (10 * c) & 0x3ff, 10) : (int32_t)(vb >> (8 * c) & 0xff);
            int32_t r;

            switch (sub) {
            case 0:
            case 2:
            case 7:
                r = x + y;
                break;
            case 1:
            case 3:
            case 8:
                r = x - y;
                break;
            default:
                return false;
            }
            res[c] = (float)r;
            *bits |= c10 ? ((uint32_t)r & 0x3ff) << (10 * c) : ((uint32_t)r & 0xff) << (8 * c);
        }
        *chans = n;
        return true;
    }
    default: {
        uint32_t r;

        switch (sub) {
        case 0:
            r = va & vb;
            break;
        case 1:
            r = va | vb;
            break;
        case 2:
            r = va ^ vb;
            break;
        case 3:
            r = vb >= 32 ? 0 : va << vb;
            break;
        case 4:
            r = vb >= 32 ? 0 : va >> vb;
            break;
        case 5:
            r = vb & 31 ? va << (vb & 31) | va >> (32 - (vb & 31)) : va;
            break;
        case 7:
            r = (uint32_t)((int32_t)va >> (vb >= 32 ? 31 : vb));
            break;
        default:
            return false;
        }
        res[0] = (float)(int32_t)r;
        *bits = r;
        return true;
    }
    }
}

/* the condition of a test on one channel's result: sign h10-11 (1 set, 2 clear), zero h8-9 (1 zero,
 * 2 nonzero), h7 combines them with and (1) or or (0); a missing part passes under and */
bool usse_test_cond(uint64_t w, float r)
{
    uint32_t sign = HI(w, 10, 11), zero = HI(w, 8, 9);
    bool and_ = H1(w, 7);
    bool is_neg = signbit(r) && r != 0.0f, is_zero = r == 0.0f;
    bool s = sign == 1 ? is_neg : (sign == 2 ? !is_neg : and_);
    bool z = zero == 1 ? is_zero : (zero == 2 ? !is_zero : and_);

    if (!sign && !zero) {
        return true;
    }
    if (!sign) {
        return z;
    }
    if (!zero) {
        return s;
    }
    return and_ ? s && z : s || z;
}

static bool test_chan(uint64_t w, const float res[4], int chans, uint32_t chan)
{
    if (chans == 1) {
        return (chan == 0 || chan == 5 || chan == 7) && usse_test_cond(w, res[0]);
    }
    switch (chan) {
    case 0 ... 3:
        return (int)chan < chans && usse_test_cond(w, res[chan]);
    case 5:
        return usse_test_cond(w, res[0]) || usse_test_cond(w, res[1]) || usse_test_cond(w, res[2]);
    case 6:
        return usse_test_cond(w, res[0]) && usse_test_cond(w, res[1]) && usse_test_cond(w, res[2]);
    case 7:
        return usse_test_cond(w, res[0]) || usse_test_cond(w, res[2]);
    default:
        return false;
    }
}

/* hw 9 test (writes predicates) and hw 0f testmask (writes a mask of the given width) */
USSEStatus usse_exec_test(USSEState *st, uint64_t w, bool mask_form)
{
    uint32_t alu = LO(w, 14, 19), mask = HI(w, 12, 15);
    bool fmt = H1(w, 18), has_dst = L1(w, 20);
    Operand dst = usse_decode_dst(w, true), a = usse_decode_src(w, 1, true), b = usse_decode_src(w, 2, true);
    Repeat rep = { .count = 4, .moe = true };

    if (!usse_pred3(st, HI(w, 24, 26))) {
        return USSE_OK;
    }
    if (fmt) {
        if ((alu >> 4 & 3) == 0) {
            a = usse_format_f16(a);
            b = usse_format_f16(b);
            dst = usse_format_f16(dst);
        } else {
            a = usse_format_c10_always(a);
            b = usse_format_c10_always(b);
            dst = usse_format_c10_always(dst);
        }
    }
    if (a.bank == BANK_BAD || b.bank == BANK_BAD || ((has_dst || mask_form) && dst.bank == BANK_BAD)) {
        return USSE_ERR_UNSUPPORTED;
    }
    mask = mask ? mask : 1;
    rep.mask = mask;
    for (uint32_t n = 0; n < rep.count; n++) {
        uint32_t bits;
        float res[4] = { 0 };
        int chans;

        if (!(mask >> n & 1)) {
            continue;
        }
        if (!usse_test_alu(st, alu, a, b, usse_repeat_offset(st, &rep, 2, n), usse_repeat_offset(st, &rep, 3, n),
                           &bits, res, &chans)) {
            return USSE_ERR_UNSUPPORTED;
        }
        if (mask_form) {
            static const uint32_t width[4] = { 0xff, 0xffff, 0xffffffff, 0xffffffff };
            uint32_t type = HI(w, 4, 5), out = 0;

            if (chans > 1 && type == 0) {
                for (int c = 0; c < chans; c++) {
                    out |= usse_test_cond(w, res[c]) ? 0xffu << (8 * c) : 0;
                }
            } else {
                out = test_chan(w, res, chans, 0) ? width[type] : 0;
            }
            if (!usse_write(st, dst, usse_repeat_offset(st, &rep, 0, n), out)) {
                return USSE_ERR_REGISTER;
            }
            continue;
        }
        if (has_dst && !usse_write(st, dst, usse_repeat_offset(st, &rep, 0, n), bits)) {
            return USSE_ERR_REGISTER;
        }
        /* one predicate per enabled iteration from p0 when the mask has more than one bit */
        uint32_t pdst = mask > 1 ? n : HI(w, 2, 3);

        st->p[pdst & 3] = test_chan(w, res, chans, mask > 1 ? 0 : HI(w, 4, 6));
    }
    return USSE_OK;
}

/* hw 0a-0e: and or xor shl rol shr asr rlp */
USSEStatus usse_exec_bitwise(USSEState *st, uint64_t w, uint32_t op)
{
    Operand dst = usse_operand_dst(st, w, true), a = usse_operand_src(st, w, 1, true);
    Operand b = usse_operand_src(st, w, 2, true);
    bool inv = H1(w, 11), imm = LO(w, 28, 29) == 2 && H1(w, 16);
    uint32_t rot = HI(w, 6, 10), sub = H1(w, 3);
    Repeat rep = usse_mask_repeat(w);

    if (!usse_pred3(st, HI(w, 24, 26))) {
        return USSE_OK;
    }
    if (dst.bank == BANK_BAD || a.bank == BANK_BAD || (!imm && op != 0x0e && b.bank == BANK_BAD)) {
        return USSE_ERR_UNSUPPORTED;
    }
    if (st->usse2) {
        if (H1(w, 2) || op == 0x0e) {
            return USSE_ERR_UNSUPPORTED;  /* 16 bit operands */
        }
        /* a count whatever h21 says: ca copies x, y and z with 2 here and sets w on its own */
        rep = (Repeat){ .moe = true, .count = HI(w, 12, 15) + 1, .mask = 0xffff };
    } else if (!H1(w, 21) && !rep.mask) {
        rep.mask = 1;
    }
    for (uint32_t n = 0; n < rep.count; n++) {
        uint32_t x, y = 0, r;

        if (!(rep.mask >> n & 1)) {
            continue;
        }
        if (!usse_read(st, a, usse_repeat_offset(st, &rep, 2, n), &x)) {
            return USSE_ERR_REGISTER;
        }
        if (op != 0x0e) {
            if (imm) {
                y = LO(w, 0, 6) | LO(w, 14, 20) << 7 | HI(w, 4, 5) << 14;
                y = rot ? y << rot | y >> (32 - rot) : y;
            } else if (!usse_read(st, b, usse_repeat_offset(st, &rep, 3, n), &y)) {
                return USSE_ERR_REGISTER;
            }
            y = inv ? ~y : y;
        }
        switch (op) {
        case 0x0a:
            r = sub ? x | y : x & y;
            break;
        case 0x0b:
            r = x ^ y;
            break;
        case 0x0c:
            if (sub) {
                r = y & 31 ? x << (y & 31) | x >> (32 - (y & 31)) : x;
            } else {
                r = y >= 32 ? 0 : x << y;
            }
            break;
        case 0x0d:
            if (sub) {
                r = (uint32_t)((int32_t)x >> (y >= 32 ? 31 : y));
            } else {
                r = y >= 32 ? 0 : x >> y;
            }
            break;
        default: {
            /* rlp: rotate left through the predicate l14-15 (a reading of the name) */
            uint32_t p = LO(w, 14, 15);

            r = x << 1 | (uint32_t)st->p[p];
            st->p[p] = x >> 31;
            break;
        }
        }
        if (!usse_write(st, dst, usse_repeat_offset(st, &rep, 0, n), r)) {
            return USSE_ERR_REGISTER;
        }
    }
    return USSE_OK;
}
