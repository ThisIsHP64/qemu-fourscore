/*
 * usse float, move, dual issue, pack, test and bitwise classes for the gpu interpreter: a port of
 * usse-alu.c. every float result goes through a precise variable so the compiler never fuses a product
 * into an add (the usse rounds each step, and the c build on x86-64 does too). min and max follow the
 * host's fminf / fmaxf: a nan operand gives the other one, otherwise the plain compare picks
 */

float apply_mods(float v, bool neg, bool abs_)
{
    if (abs_) {
        v = abs(v);
    }
    return neg ? -v : v;
}

float usse_mad(float a, float b, float c)
{
    precise float p = a * b;
    precise float s = p + c;

    return s;
}

/*
 * glibc's fminf / fmaxf on the host: a signalling nan operand gives the first nan quietened (x + y), a quiet
 * nan gives the other operand, and a tie (+0 against -0) gives the second operand, as x86's minss / maxss
 * do (ieee leaves the zero's sign open, the tests compare it loosely)
 */
float usse_minmax_nan(float x, float y, out bool handled)
{
    uint xb = floatBitsToUint(x), yb = floatBitsToUint(y);
    bool xn = isnan(x), yn = isnan(y);
    bool xs = xn && (xb & 0x400000u) == 0u, ys = yn && (yb & 0x400000u) == 0u;

    handled = true;
    if (xs || ys) {
        return uintBitsToFloat((xn ? xb : yb) | 0x400000u);
    }
    if (xn) {
        return y;
    }
    if (yn) {
        return x;
    }
    handled = false;
    return 0.0;
}

float usse_fmin(float x, float y)
{
    bool handled;
    float r = usse_minmax_nan(x, y, handled);

    /* the tie test keeps the compiler from turning this into a hardware min, whose zero tie differs */
    return handled ? r : (x == y ? y : (x < y ? x : y));
}

float usse_fmax(float x, float y)
{
    bool handled;
    float r = usse_minmax_nan(x, y, handled);

    return handled ? r : (x == y ? y : (x > y ? x : y));
}

const float USSE_PI_2 = 1.57079632679489661923;
const double USSE_2PI = 6.283185307179586476925LF;

/* sin / cos of the f32 argument the c version passes to libm: the gpu's own reduction is only good near
 * zero, so the argument is first brought into [-pi, pi] in double precision */
float usse_trig(float p, bool sine)
{
    double d = double(p);
    double k = floor(d / USSE_2PI + 0.5LF);
    precise double kd = k * USSE_2PI;
    precise double rd = d - kd;
    float r = float(rd);

    return sine ? sin(r) : cos(r);
}

float usse_scalar_op(uint op, float x)
{
    precise float r;
    precise float q = x * USSE_PI_2;

    switch (op) {
    case 0u: r = usse_div(1.0, x); break;
    case 1u: r = usse_div(1.0, sqrt(x)); break;
    case 2u: r = log2(x); break;
    case 3u: r = exp2(x); break;
    case 4u: r = sqrt(x); break;
    case 5u: r = usse_trig(q, true); break;
    case 6u: r = usse_trig(q, false); break;
    default: r = uintBitsToFloat(0x7fc00000u); break;
    }
    return r;
}

//@535
/* hw 0 (fmad fadm fmsa fsubflr), hw 2 (fdp fdpc fddp fddpc) and hw 3 (fmaxmin fminmax) */
void usse_exec_float(uvec2 w, uint op)
{
    uint sub = hi_bits(w, 9, 10);
    bool fmt = h1(w, 22);
    bool neg1 = h1(w, 5), abs1 = h1(w, 6), neg2 = h1(w, 3), abs2 = h1(w, 4), mod0 = h1(w, 7);
    bool has_src0, fddp = op == 0x02u && (sub == 1u || sub == 2u);
    Repeat rep;
    Operand dst, s0 = usse_bad_operand(), s1, s2;

    if (!usse_pred3(hi_bits(w, 24, 26))) {
        return;
    }
    if (op == 0x02u && sub == 3u) {
        usse_fail(USSE_ERR_UNSUPPORTED);
        return;
    }
    if (op == 0x03u) {
        sub = hi_bits(w, 9, 9);
    }
    has_src0 = (op == 0x00u && sub != 3u) || fddp;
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
    if (op == 0x02u && sub == 2u) {
        neg1 = abs1 = neg2 = abs2 = mod0 = false;
    }
    if (dst.bank == BANK_BAD || s1.bank == BANK_BAD || s2.bank == BANK_BAD) {
        usse_fail(USSE_ERR_UNSUPPORTED);
        return;
    }

    if (op == 0x02u) {
        float acc0 = 0.0, acc1 = 0.0;
        uint last = 0u;
        bool go = true;

        for (uint n = 0u; n < rep.count; n++) {
            float a = 0.0, b, c;

            if (go && (rep.mask >> n & 1u) != 0u) {
                last = n;
                if (!usse_read_float(s1, usse_repeat_offset(rep, 2, n), b) ||
                    !usse_read_float(s2, usse_repeat_offset(rep, 3, n), c) ||
                    (fddp && !usse_read_float(s0, usse_repeat_offset(rep, 1, n), a))) {
                    usse_fail(USSE_ERR_REGISTER);
                    go = false;
                } else {
                    b = apply_mods(b, neg1, abs1);
                    c = apply_mods(c, neg2, abs2);
                    if (fddp) {
                        a = apply_mods(a, false, mod0);
                        acc0 = usse_mad(a, b, acc0);
                        acc1 = usse_mad(a, c, acc1);
                    } else {
                        acc0 = usse_mad(b, c, acc0);
                    }
                }
            }
        }
        if (!go) {
            return;
        }
        if (!usse_write(dst, usse_repeat_offset(rep, 0, last), write_f32(acc0))) {
            usse_fail(USSE_ERR_REGISTER);
            return;
        }
        if (fddp) {
            usse_regs[USSE_I + hi_bits(w, 19, 19)] = write_f32(acc1);
            if (sub == 2u) {
                usse_clip[hi_bits(w, 3, 5)] = write_f32(acc0);
                usse_clip[hi_bits(w, 6, 8)] = write_f32(acc1);
            }
        } else if (l1(w, 14)) {
            usse_clip[lo_bits(w, 15, 17)] = write_f32(acc0);
        }
        return;
    }

    bool go = true;

    for (uint n = 0u; n < rep.count; n++) {
        float x = 0.0, y, z;
        precise float res;

        if (go && (rep.mask >> n & 1u) != 0u) {
            if ((has_src0 && !usse_read_float(s0, usse_repeat_offset(rep, 1, n), x)) ||
                !usse_read_float(s1, usse_repeat_offset(rep, 2, n), y) ||
                !usse_read_float(s2, usse_repeat_offset(rep, 3, n), z)) {
                usse_fail(USSE_ERR_REGISTER);
                go = false;
            } else {
                x = apply_mods(x, mod0, false);
                y = apply_mods(y, neg1, abs1);
                z = apply_mods(z, neg2, abs2);
                if (op == 0x03u) {
                    res = sub != 0u ? usse_fmax(y, z) : usse_fmin(y, z);
                } else {
                    switch (sub) {
                    case 0u:
                        res = usse_mad(x, y, z);
                        break;
                    case 1u: {
                        precise float s = x + y;
                        res = s * z;
                        break;
                    }
                    case 2u: {
                        precise float xx = x * x;
                        res = usse_mad(y, z, 0.0) + xx;
                        break;
                    }
                    default:
                        res = y - floor(z);
                        break;
                    }
                }
                if (!usse_write(dst, usse_repeat_offset(rep, 0, n), write_f32(res))) {
                    usse_fail(USSE_ERR_REGISTER);
                    go = false;
                }
            }
        }
    }
}

float c10_channel(uint v, uint chan)
{
    precise float f;

    if (chan == 3u) {
        f = usse_c10_unit(int(v >> 30));
        return f;
    }
    f = usse_c10_unit(sign_extend_bits(v >> (10u * chan) & 0x3ffu, 10));
    return f < -2.0 ? -2.0 : (f > 2.0 ? 2.0 : f);
}

/* hw 1: frcp frsq flog2 fexp2 fsqrt fsin fcos; the single source is in the src1 slot */
void usse_exec_scalar(uvec2 w)
{
    uint op = hi_bits(w, 9, 10) | hi_bits(w, 16, 16) << 2;
    bool f16_src = h1(w, 7), c10_src = h1(w, 8), f16_dst = h1(w, 2);
    uint chan = hi_bits(w, 3, 4);
    Operand dst = usse_decode_dst(w, true), src = usse_decode_src(w, 1, true);
    Repeat rep = usse_mask_repeat(w);

    if (!usse_pred3(hi_bits(w, 24, 26))) {
        return;
    }
    if (op > 6u || dst.bank == BANK_BAD || src.bank == BANK_BAD) {
        usse_fail(USSE_ERR_UNSUPPORTED);
        return;
    }
    bool go = true;

    for (uint n = 0u; n < rep.count; n++) {
        uint v;
        float x, res;

        if (go && (rep.mask >> n & 1u) != 0u) {
            if (!usse_read(src, usse_repeat_offset(rep, 2, n), v)) {
                usse_fail(USSE_ERR_REGISTER);
                go = false;
            } else {
                if (f16_src) {
                    x = usse_f16_to_f32(v >> (16u * (chan & 1u)) & 0xffffu);
                } else if (c10_src) {
                    x = c10_channel(v, chan);
                } else {
                    x = read_f32(v);
                }
                x = apply_mods(x, h1(w, 5), h1(w, 6));
                res = usse_scalar_op(op, x);
                if (f16_dst && f16_src) {
                    v = usse_f32_to_f16(res, true) << (16u * (chan & 1u));
                } else {
                    v = write_f32(res);
                }
                if (!usse_write(dst, usse_repeat_offset(rep, 0, n), v)) {
                    usse_fail(USSE_ERR_REGISTER);
                    go = false;
                }
            }
        }
    }
}

/* the two lanes an fmad16 source swizzle gives: 0 lo hi, 1 lo lo, 2 hi hi, 3 the register as f32 */
vec2 f16_swizzle(uint v, uint swz)
{
    float lo = usse_f16_to_f32(v & 0xffffu), hi = usse_f16_to_f32(v >> 16);

    switch (swz) {
    case 0u: return vec2(lo, hi);
    case 1u: return vec2(lo, lo);
    case 2u: return vec2(hi, hi);
    default: {
        float f = usse_f16_to_f32(usse_f32_to_f16(read_f32(v), true));
        return vec2(f, f);
    }
    }
}

/* hw 6: fmad16 over both f16 lanes of whole registers, rounded to nearest */
void usse_exec_fmad16(uvec2 w)
{
    uint swz0 = hi_bits(w, 9, 10);
    Operand dst = usse_decode_dst(w, true);
    Operand s[3] = Operand[3](usse_decode_src0(w, -1), usse_decode_src(w, 1, true), usse_decode_src(w, 2, true));
    Repeat rep = usse_float_repeat(w);

    if (!usse_pred3(hi_bits(w, 24, 26))) {
        return;
    }
    if (dst.bank == BANK_BAD || s[1].bank == BANK_BAD || s[2].bank == BANK_BAD) {
        usse_fail(USSE_ERR_UNSUPPORTED);
        return;
    }
    bool go = true;

    for (uint n = 0u; n < rep.count; n++) {
        vec2 v[3];
        uint res = 0u;

        if (go && (rep.mask >> n & 1u) != 0u) {
            for (int i = 0; i < 3; i++) {
                uint raw = 0u;

                if (go && !usse_read(s[i], usse_repeat_offset(rep, i + 1, n), raw)) {
                    usse_fail(USSE_ERR_REGISTER);
                    go = false;
                }
                v[i] = f16_swizzle(raw, i == 0 ? swz0 : 0u);
            }
            if (go) {
                for (int lane = 0; lane < 2; lane++) {
                    float a = apply_mods(v[0][lane], h1(w, 7), false);
                    float b = apply_mods(v[1][lane], h1(w, 5), h1(w, 6));
                    float c = apply_mods(v[2][lane], h1(w, 3), h1(w, 4));

                    res |= usse_f32_to_f16(usse_mad(a, b, c), true) << (16 * lane);
                }
                if (!usse_write(dst, usse_repeat_offset(rep, 0, n), res)) {
                    usse_fail(USSE_ERR_REGISTER);
                    go = false;
                }
            }
        }
    }
}

bool movc_cond(uint cond, int v)
{
    switch (cond) {
    case 0u: return v == 0;
    case 1u: return v != 0;
    case 2u: return v < 0;
    default: return v >= 0;
    }
}

bool movc_cond_f32(uint cond, uint v)
{
    bool nan_ = (v >> 23 & 0xffu) == 0xffu && (v & 0x7fffffu) != 0u;
    bool zero = (v >> 23 & 0xffu) == 0u;

    switch (cond) {
    case 0u: return zero;
    case 1u: return !zero;
    case 2u: return !nan_ && !zero && (v >> 31) != 0u;
    default: return !nan_ && (zero || (v >> 31) == 0u);
    }
}

uint movc_select(uint type, uint cond, uint t, uint a, uint b)
{
    uint res = 0u;

    switch (type) {
    case 1u:
        for (uint i = 0u; i < 4u; i++) {
            uint m = 0xffu << (8u * i);

            res |= (movc_cond(cond, sign_extend_bits(t >> (8u * i) & 0xffu, 8)) ? a : b) & m;
        }
        return res;
    case 2u:
        for (uint i = 0u; i < 2u; i++) {
            uint m = 0xffffu << (16u * i);

            res |= (movc_cond(cond, sign_extend_bits(t >> (16u * i) & 0xffffu, 16)) ? a : b) & m;
        }
        return res;
    case 3u:
        return movc_cond(cond, int(t)) ? a : b;
    case 4u:
        return movc_cond_f32(cond, t) ? a : b;
    default:
        for (uint i = 0u; i < 3u; i++) {
            uint m = 0x3ffu << (10u * i);

            res |= (movc_cond(cond, sign_extend_bits(t >> (10u * i) & 0x3ffu, 10)) ? a : b) & m;
        }
        res |= (movc_cond(cond, int(t >> 30)) ? a : b) & 0xc0000000u;
        return res;
    }
}

/* hw 5: mov and movc */
void usse_exec_move(uvec2 w)
{
    uint form = hi_bits(w, 8, 10);
    Operand dst = usse_decode_dst(w, true);
    Operand s0 = usse_decode_src0(w, -1), s1 = usse_decode_src(w, 1, true), s2 = usse_decode_src(w, 2, true);
    Repeat rep = usse_mask_repeat(w);

    if (!usse_pred3(hi_bits(w, 24, 26))) {
        return;
    }
    if (form > 5u || dst.bank == BANK_BAD || s1.bank == BANK_BAD) {
        usse_fail(USSE_ERR_UNSUPPORTED);
        return;
    }
    bool go = true;

    for (uint n = 0u; n < rep.count; n++) {
        uint v, t, b;
        bool ok;

        if (go && (rep.mask >> n & 1u) != 0u) {
            if (form == 0u) {
                int off = s1.bank == BANK_C || s1.bank == BANK_IMM ? 0 : usse_repeat_offset(rep, 2, n);

                ok = usse_read(s1, off, v);
            } else {
                ok = usse_read(s0, usse_repeat_offset(rep, 1, n), t) &&
                     usse_read(s1, usse_repeat_offset(rep, 2, n), v) &&
                     usse_read(s2, usse_repeat_offset(rep, 3, n), b);
                if (ok) {
                    v = movc_select(form, hi_bits(w, 7, 7) | hi_bits(w, 22, 22) << 1, t, v, b);
                }
            }
            if (!ok || !usse_write(dst, usse_repeat_offset(rep, 0, n), v)) {
                usse_fail(USSE_ERR_REGISTER);
                go = false;
            }
        }
    }
}

/* hw 1b: a primary op and a secondary op into an internal register in one word; the secondary reads the
 * internal registers before the primary writes */
void usse_exec_fdual(uvec2 w)
{
    uint pri = hi_bits(w, 18, 18) | hi_bits(w, 19, 19) << 1 | hi_bits(w, 26, 26) << 2, sec = hi_bits(w, 6, 9);
    uint sd = hi_bits(w, 5, 5) | hi_bits(w, 13, 13) << 1, sb = hi_bits(w, 14, 15),
         sc = hi_bits(w, 10, 10) | hi_bits(w, 21, 21) << 1;
    uint msrc = hi_bits(w, 14, 14) | hi_bits(w, 15, 15) << 1 | hi_bits(w, 21, 21) << 2;
    bool fmt = h1(w, 22);
    Operand dst = usse_decode_dst(w, false);
    Operand s0 = usse_decode_src0(w, -1), s1 = usse_decode_src(w, 1, true), s2 = usse_decode_src(w, 2, true);
    uint count = hi_bits(w, 12, 12) + 1u;
    float iv[3], sv[3];
    precise float secv = 0.0;

    if (!usse_pred2(hi_bits(w, 24, 25))) {
        return;
    }
    if (fmt) {
        s0 = usse_format_f16(s0);
        s1 = usse_format_f16(s1);
        s2 = usse_format_f16(s2);
    }
    if (dst.bank == BANK_BAD || s1.bank == BANK_BAD || s2.bank == BANK_BAD || sec == 1u || sec == 14u ||
        pri == 6u) {
        usse_fail(USSE_ERR_UNSUPPORTED);
        return;
    }
    for (uint k = 0u; k < 3u; k++) {
        iv[k] = read_f32(usse_regs[USSE_I + k]);
    }
    if (!usse_read_float(s0, 0, sv[0]) || !usse_read_float(s1, 0, sv[1]) || !usse_read_float(s2, 0, sv[2])) {
        usse_fail(USSE_ERR_REGISTER);
        return;
    }
    {
        float a = sd == 3u ? sv[0] : iv[sd], b = sb == 3u ? sv[1] : iv[sb], c = sc == 3u ? sv[2] : iv[sc];

        switch (sec) {
        case 0u:
            secv = usse_mad(a, b, c);
            break;
        case 2u: {
            precise float aa = a * a;
            precise float bc = b * c;
            secv = aa + bc;
            break;
        }
        case 3u:
            secv = b - floor(c);
            break;
        case 4u:
            secv = usse_fmin(usse_fmax(a, b), c);
            break;
        case 5u: secv = usse_scalar_op(0u, b); break;
        case 6u: secv = usse_scalar_op(1u, b); break;
        case 7u: secv = usse_scalar_op(3u, b); break;
        case 8u: secv = usse_scalar_op(2u, b); break;
        case 9u: secv = usse_scalar_op(5u, b); break;
        case 10u: secv = usse_scalar_op(6u, b); break;
        case 11u:
            secv = b + c;
            break;
        case 12u:
            secv = b - c;
            break;
        case 13u:
            secv = b * c;
            break;
        default:
            secv = msrc < 3u ? iv[msrc] : (msrc >= 4u && msrc <= 6u ? sv[msrc - 4u] : 0.0);
            break;
        }
    }
    bool go = true;

    for (uint n = 0u; n < count; n++) {
        float a, b, c;
        precise float res;

        if (go) {
            if (!usse_read_float(s0, int(n), a) || !usse_read_float(s1, int(n), b) ||
                !usse_read_float(s2, int(n), c)) {
                usse_fail(USSE_ERR_REGISTER);
                go = false;
            } else {
                b = h1(w, 4) ? -b : b;
                c = h1(w, 3) ? -c : c;
                switch (pri) {
                case 0u:
                    res = usse_mad(a, b, c);
                    break;
                case 1u:
                    res = b;
                    break;
                case 2u: {
                    precise float s = a + b;
                    res = s * c;
                    break;
                }
                case 3u: {
                    precise float aa = a * a;
                    precise float bc = b * c;
                    res = aa + bc;
                    break;
                }
                case 4u: {
                    precise float ac = a * c;
                    res = a * b;
                    usse_regs[USSE_I + 0] = write_f32(ac);
                    break;
                }
                case 5u:
                    res = usse_fmin(usse_fmax(a, b), c);
                    break;
                default: {
                    precise float bb = b * b;
                    precise float cc = c * c;
                    res = bb + cc;
                    break;
                }
                }
                if (!usse_write(dst, int(n), write_f32(res))) {
                    usse_fail(USSE_ERR_REGISTER);
                    go = false;
                }
            }
        }
    }
    if (!go) {
        return;
    }
    usse_regs[USSE_I + (sd == 3u ? 0u : sd)] = write_f32(secv);
}

const uint FMT_U8 = 0u, FMT_S8 = 1u, FMT_O8 = 2u, FMT_U16 = 3u, FMT_S16 = 4u, FMT_F16 = 5u, FMT_F32 = 6u,
           FMT_C10 = 7u;

bool fmt_is_float(uint f)
{
    return f == FMT_F16 || f == FMT_F32;
}

double pck_extract(uint v, uint fmt, uint lane)
{
    switch (fmt) {
    case FMT_U8: return double(v >> (8u * lane) & 0xffu);
    case FMT_S8: return double(sign_extend_bits(v >> (8u * lane) & 0xffu, 8));
    case FMT_O8: return double(v >> (8u * lane) & 0xffu) - 128.0LF;
    case FMT_U16: return double(v >> (16u * (lane >> 1)) & 0xffffu);
    case FMT_S16: return double(sign_extend_bits(v >> (16u * (lane >> 1)) & 0xffffu, 16));
    case FMT_F16: return double(usse_f16_to_f32(v >> (16u * (lane >> 1)) & 0xffffu));
    case FMT_F32: return double(read_f32(v));
    default:
        if (lane == 3u) {
            return double(v >> 30);
        }
        return double(sign_extend_bits(v >> (10u * lane) & 0x3ffu, 10));
    }
}

double pck_unit(uint fmt)
{
    switch (fmt) {
    case FMT_U8: case FMT_C10: return 255.0LF;
    case FMT_S8: case FMT_O8: return 127.0LF;
    case FMT_U16: return 65535.0LF;
    case FMT_S16: return 32767.0LF;
    default: return 1.0LF;
    }
}

/*
 * the host's nearbyint: to nearest, ties to even, a zero result keeping the sign of x. built from floor, since
 * lavapipe's roundEven on doubles rounds some ties the wrong way once a shader is large. x - floor(x) is
 * exact, and an integer f is even when half of it is an integer too
 */
double usse_round_even(double x)
{
    double f = floor(x), r;
    precise double d = x - f;
    precise double half_f = f * 0.5LF;

    if (d > 0.5LF) {
        r = f + 1.0LF;
    } else if (d < 0.5LF) {
        r = f;
    } else {
        r = half_f == floor(half_f) ? f : f + 1.0LF;
    }
    if (r == 0.0LF) {
        return x < 0.0LF ? packDouble2x32(uvec2(0u, 0x80000000u)) : (x == 0.0LF ? x : 0.0LF);
    }
    return r;
}

double round_mode(double x, uint rnd)
{
    switch (rnd) {
    case 1u: return floor(x);
    case 2u: return ceil(x);
    case 3u: return trunc(x);
    default: return usse_round_even(x);
    }
}

double clampd(double x, double lo, double hi)
{
    return x < lo ? lo : (x > hi ? hi : x);
}

/* the c casts truncate toward zero after the clamp; a nan clamps to nothing and casts to an unspecified
 * value on both sides, so programs that pack a nan are not compared */
uint pck_convert(double x, uint sfmt, uint dfmt, bool scale, uint rnd)
{
    bool sfloat = fmt_is_float(sfmt), dfloat = fmt_is_float(dfmt);
    precise double y = x;

    if (sfloat && !dfloat) {
        if (scale || dfmt == FMT_C10) {
            y *= pck_unit(dfmt);
        }
        y = usse_round_even(y);
    } else if (!sfloat && dfloat) {
        if (scale || sfmt == FMT_C10) {
            y /= pck_unit(sfmt);
        }
    } else if (sfloat && dfloat) {
        if (scale) {
            y = round_mode(y, rnd);
        }
    } else if (sfmt == FMT_C10 && dfmt != FMT_C10 && dfmt != FMT_U8) {
        precise double f = y / 255.0LF;
        y = f * pck_unit(dfmt);
    }
    switch (dfmt) {
    case FMT_U8: return uint(clampd(y, 0.0LF, 255.0LF));
    case FMT_S8: return uint(int(clampd(y, -128.0LF, 127.0LF))) & 0xffu;
    case FMT_O8: return uint(clampd(y + 128.0LF, 0.0LF, 255.0LF));
    case FMT_U16: return uint(clampd(y, 0.0LF, 65535.0LF));
    case FMT_S16: return uint(int(clampd(y, -32768.0LF, 32767.0LF))) & 0xffffu;
    case FMT_F16: return usse_f32_to_f16(float(y), false);
    case FMT_F32: return write_f32(float(y));
    default: return uint(int(clampd(y, -512.0LF, 511.0LF))) & 0x3ffu;
    }
}

/* hw 8: pck */
void usse_exec_pck(uvec2 w)
{
    uint sfmt = hi_bits(w, 9, 11), dfmt = hi_bits(w, 6, 8), dmask = hi_bits(w, 2, 5);
    uint lane[2] = uint[2](lo_bits(w, 16, 17), lo_bits(w, 14, 15));
    bool scale = l1(w, 18);
    uint rnd = lo_bits(w, 19, 20);
    Operand dst = usse_decode_dst(w, true);
    Operand src[2] = Operand[2](usse_decode_src(w, 1, true), usse_decode_src(w, 2, true));
    Repeat rep = usse_mask_repeat(w);

    if (!usse_pred3(hi_bits(w, 24, 26))) {
        return;
    }
    if (dst.bank == BANK_BAD || src[0].bank == BANK_BAD || src[1].bank == BANK_BAD) {
        usse_fail(USSE_ERR_UNSUPPORTED);
        return;
    }
    if (!h1(w, 21) && rep.mask == 0u) {
        rep.mask = 1u;
    }
    bool go = true;

    for (uint n = 0u; n < rep.count; n++) {
        uint raw[2], res, taken = 0u;
        int nelem, width;
        bool colour = sfmt == FMT_C10 && dfmt == FMT_C10 && dmask == 0xfu && scale;
        int src2_alpha_slot = -1;

        if (go && (rep.mask >> n & 1u) != 0u) {
            if (colour) {
                src2_alpha_slot = usse_c10_alpha_slot(src[1], usse_repeat_offset(rep, 3, n));
            }
            if (!usse_read(src[0], usse_repeat_offset(rep, 2, n), raw[0]) ||
                !usse_read(src[1], usse_repeat_offset(rep, 3, n), raw[1]) ||
                !usse_read(dst, usse_repeat_offset(rep, 0, n), res)) {
                usse_fail(USSE_ERR_REGISTER);
                go = false;
            } else {
                switch (dfmt) {
                case FMT_U8: case FMT_S8: case FMT_O8:
                    nelem = 4;
                    width = 8;
                    break;
                case FMT_U16: case FMT_S16: case FMT_F16:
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
                    uint enabled, shift, field_mask, bits;

                    if (nelem == 4) {
                        enabled = dmask >> e & 1u;
                    } else if (nelem == 2) {
                        enabled = (dmask >> (2 * e) & 3u) != 0u ? 1u : 0u;
                    } else {
                        enabled = dmask != 0u ? 1u : 0u;
                    }
                    if (enabled != 0u) {
                        uint which = taken & 1u, chan;
                        double x;

                        taken++;
                        chan = lane[which];
                        if (colour) {
                            which = e == 3 ? 1u : 0u;
                            chan = e == 3 ? lane[1] : uint(e);
                        }
                        x = colour && e == 3 && src2_alpha_slot >= 0 ? double(usse_c10_alpha[src2_alpha_slot])
                                                                     : pck_extract(raw[which], sfmt, chan);
                        bits = pck_convert(x, sfmt, dfmt, scale, rnd);
                        if (dfmt == FMT_C10 && e == 3) {
                            int slot = usse_c10_alpha_slot(dst, usse_repeat_offset(rep, 0, n));

                            if (slot >= 0) {
                                usse_c10_alpha[slot] = sign_extend_bits(bits & 0x3ffu, 10);
                            }
                            shift = 30u;
                            field_mask = 3u;
                            bits = bits >> 8 & 3u;
                        } else {
                            shift = uint(e * width);
                            field_mask = width == 32 ? 0xffffffffu : (1u << width) - 1u;
                        }
                        res = (res & ~(field_mask << shift)) | (bits & field_mask) << shift;
                    }
                }
                if (!usse_write(dst, usse_repeat_offset(rep, 0, n), res)) {
                    usse_fail(USSE_ERR_REGISTER);
                    go = false;
                }
            }
        }
    }
}

//@end
/* the alu of a test: per channel results of one of the groups of l14-19; chans is the number of channels */
bool test_alu(uint alu, Operand a, Operand b, int off_a, int off_b, out uint bits, out float res[4],
              out int chans)
{
    uint group = alu >> 4 & 3u, sub = alu & 0xfu;
    uint va, vb;

    bits = 0u;
    res = float[4](0.0, 0.0, 0.0, 0.0);
    chans = 1;
    if (!usse_read(a, off_a, va) || !usse_read(b, off_b, vb)) {
        return false;
    }
    switch (group) {
    case 0u: {
        float x, y;
        precise float r;

        if (!usse_read_float(a, off_a, x) || !usse_read_float(b, off_b, y)) {
            return false;
        }
        switch (sub) {
        case 0u: r = x + y; break;
        case 3u: r = x - floor(y); break;
        case 4u: case 5u: case 6u: case 7u: r = usse_scalar_op(sub - 4u, x); break;
        case 8u: case 13u: r = x * y; break;
        case 9u: r = usse_fmin(x, y); break;
        case 10u: r = usse_fmax(x, y); break;
        case 11u: case 12u: r = 0.0; break;
        case 14u: r = x - y; break;
        default: return false;
        }
        res[0] = r;
        bits = write_f32(r);
        return true;
    }
    case 1u: {
        /* 32 bit wrapping arithmetic gives the c version's int64 result truncated to 32 bits */
        int ia = sign_extend_bits(va & 0xffffu, 16), ib = sign_extend_bits(vb & 0xffffu, 16);
        uint ua = va & 0xffffu, ub = vb & 0xffffu;
        uint r;

        switch (sub) {
        case 6u: r = uint(ia + ib); break;
        case 7u: r = uint(ia - ib); break;
        case 8u: r = uint(ia * ib); break;
        case 9u: r = ua + ub; break;
        case 10u: r = ua - ub; break;
        case 11u: r = ua * ub; break;
        case 12u: r = uint(int(va) + int(vb)); break;
        case 13u: r = va + vb; break;
        default: return false;
        }
        res[0] = float(int(r));
        bits = r;
        return true;
    }
    case 2u: {
        bool c10 = a.c10 || b.c10;
        int nch = c10 ? 3 : 4;

        for (int c = 0; c < nch; c++) {
            int x = c10 ? sign_extend_bits(va >> (10 * c) & 0x3ffu, 10) : int(va >> (8 * c) & 0xffu);
            int y = c10 ? sign_extend_bits(vb >> (10 * c) & 0x3ffu, 10) : int(vb >> (8 * c) & 0xffu);
            int r;

            switch (sub) {
            case 0u: case 2u: case 7u: r = x + y; break;
            case 1u: case 3u: case 8u: r = x - y; break;
            default: return false;
            }
            res[c] = float(r);
            bits |= c10 ? (uint(r) & 0x3ffu) << (10 * c) : (uint(r) & 0xffu) << (8 * c);
        }
        chans = nch;
        return true;
    }
    default: {
        uint r;

        switch (sub) {
        case 0u: r = va & vb; break;
        case 1u: r = va | vb; break;
        case 2u: r = va ^ vb; break;
        case 3u: r = vb >= 32u ? 0u : va << vb; break;
        case 4u: r = vb >= 32u ? 0u : va >> vb; break;
        case 5u: r = (vb & 31u) != 0u ? va << (vb & 31u) | va >> (32u - (vb & 31u)) : va; break;
        case 7u: r = uint(int(va) >> (vb >= 32u ? 31u : vb)); break;
        default: return false;
        }
        res[0] = float(int(r));
        bits = r;
        return true;
    }
    }
}

bool test_cond(uvec2 w, float r)
{
    uint sign = hi_bits(w, 10, 11), zero = hi_bits(w, 8, 9);
    bool and_ = h1(w, 7);
    bool is_neg = (floatBitsToUint(r) >> 31) != 0u && r != 0.0, is_zero = r == 0.0;
    bool s = sign == 1u ? is_neg : (sign == 2u ? !is_neg : and_);
    bool z = zero == 1u ? is_zero : (zero == 2u ? !is_zero : and_);

    if (sign == 0u && zero == 0u) {
        return true;
    }
    if (sign == 0u) {
        return z;
    }
    if (zero == 0u) {
        return s;
    }
    return and_ ? s && z : s || z;
}

//@535
bool test_chan(uvec2 w, float res[4], int chans, uint chan)
{
    if (chans == 1) {
        return (chan == 0u || chan == 5u || chan == 7u) && test_cond(w, res[0]);
    }
    switch (chan) {
    case 0u: case 1u: case 2u: case 3u:
        return int(chan) < chans && test_cond(w, res[chan]);
    case 5u:
        return test_cond(w, res[0]) || test_cond(w, res[1]) || test_cond(w, res[2]);
    case 6u:
        return test_cond(w, res[0]) && test_cond(w, res[1]) && test_cond(w, res[2]);
    case 7u:
        return test_cond(w, res[0]) || test_cond(w, res[2]);
    default:
        return false;
    }
}

/* hw 9 test (writes predicates) and hw 0f testmask (writes a mask of the given width) */
void usse_exec_test(uvec2 w, bool mask_form)
{
    uint alu = lo_bits(w, 14, 19), mask = hi_bits(w, 12, 15);
    bool fmt = h1(w, 18), has_dst = l1(w, 20);
    Operand dst = usse_decode_dst(w, true), a = usse_decode_src(w, 1, true), b = usse_decode_src(w, 2, true);
    Repeat rep = Repeat(4u, 0u, true, int[4](0, 0, 0, 0));

    if (!usse_pred3(hi_bits(w, 24, 26))) {
        return;
    }
    if (fmt) {
        if ((alu >> 4 & 3u) == 0u) {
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
        usse_fail(USSE_ERR_UNSUPPORTED);
        return;
    }
    mask = mask != 0u ? mask : 1u;
    rep.mask = mask;
    bool go = true;

    for (uint n = 0u; n < rep.count; n++) {
        uint bits;
        float res[4];
        int chans;

        if (go && (mask >> n & 1u) != 0u) {
            if (!test_alu(alu, a, b, usse_repeat_offset(rep, 2, n), usse_repeat_offset(rep, 3, n), bits, res,
                          chans)) {
                usse_fail(USSE_ERR_UNSUPPORTED);
                go = false;
            } else if (mask_form) {
                uint type = hi_bits(w, 4, 5), res_bits = 0u;
                uint width = type == 0u ? 0xffu : (type == 1u ? 0xffffu : 0xffffffffu);

                if (chans > 1 && type == 0u) {
                    for (int c = 0; c < chans; c++) {
                        res_bits |= test_cond(w, res[c]) ? 0xffu << (8 * c) : 0u;
                    }
                } else {
                    res_bits = test_chan(w, res, chans, 0u) ? width : 0u;
                }
                if (!usse_write(dst, usse_repeat_offset(rep, 0, n), res_bits)) {
                    usse_fail(USSE_ERR_REGISTER);
                    go = false;
                }
            } else if (has_dst && !usse_write(dst, usse_repeat_offset(rep, 0, n), bits)) {
                usse_fail(USSE_ERR_REGISTER);
                go = false;
            } else {
                uint pdst = mask > 1u ? n : hi_bits(w, 2, 3);

                usse_p[pdst & 3u] = test_chan(w, res, chans, mask > 1u ? 0u : hi_bits(w, 4, 6));
            }
        }
    }
}

//@end
/* hw 0a-0e: and or xor shl rol shr asr rlp */
void usse_exec_bitwise(uvec2 w, uint op)
{
    Operand dst = usse_decode_dst(w, true), a = usse_decode_src(w, 1, true), b = usse_decode_src(w, 2, true);
    bool inv = h1(w, 11), imm = lo_bits(w, 28, 29) == 2u && h1(w, 16);
    uint rot = hi_bits(w, 6, 10), sub = hi_bits(w, 3, 3);
    Repeat rep = usse_mask_repeat(w);

    if (!usse_pred3(hi_bits(w, 24, 26))) {
        return;
    }
    if (dst.bank == BANK_BAD || a.bank == BANK_BAD || (!imm && op != 0x0eu && b.bank == BANK_BAD)) {
        usse_fail(USSE_ERR_UNSUPPORTED);
        return;
    }
//@535
    if (!h1(w, 21) && rep.mask == 0u) {
        rep.mask = 1u;
    }
//@543
    if (h1(w, 2) || op == 0x0eu) {
        usse_fail(USSE_ERR_UNSUPPORTED);  /* 16 bit operands */
        return;
    }
    rep = Repeat(hi_bits(w, 12, 15) + 1u, 0xffffu, true, int[4](0, 0, 0, 0));
//@end
    bool go = true;

    for (uint n = 0u; n < rep.count; n++) {
        uint x, y = 0u, r;
        bool ok;

        if (go && (rep.mask >> n & 1u) != 0u) {
            ok = usse_read(a, usse_repeat_offset(rep, 2, n), x);
            if (ok && op != 0x0eu) {
                if (imm) {
                    y = lo_bits(w, 0, 6) | lo_bits(w, 14, 20) << 7 | hi_bits(w, 4, 5) << 14;
                    y = rot != 0u ? y << rot | y >> (32u - rot) : y;
                } else {
                    ok = usse_read(b, usse_repeat_offset(rep, 3, n), y);
                }
                y = inv ? ~y : y;
            }
            if (ok) {
                switch (op) {
                case 0x0au:
                    r = sub != 0u ? x | y : x & y;
                    break;
                case 0x0bu:
                    r = x ^ y;
                    break;
                case 0x0cu:
                    if (sub != 0u) {
                        r = (y & 31u) != 0u ? x << (y & 31u) | x >> (32u - (y & 31u)) : x;
                    } else {
                        r = y >= 32u ? 0u : x << y;
                    }
                    break;
                case 0x0du:
                    if (sub != 0u) {
                        r = uint(int(x) >> (y >= 32u ? 31u : y));
                    } else {
                        r = y >= 32u ? 0u : x >> y;
                    }
                    break;
                default: {
                    uint p = lo_bits(w, 14, 15);

                    r = x << 1 | (usse_p[p] ? 1u : 0u);
                    usse_p[p] = (x >> 31) != 0u;
                    break;
                }
                }
                ok = usse_write(dst, usse_repeat_offset(rep, 0, n), r);
            }
            if (!ok) {
                usse_fail(USSE_ERR_REGISTER);
                go = false;
            }
        }
    }
}
