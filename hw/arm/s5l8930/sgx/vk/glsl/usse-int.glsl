/*
 * usse integer, fixed point and multi unit classes for the gpu interpreter: a port of usse-int.c. fixed point
 * channels are in units where 255 is 1.0; signed division truncates toward zero like c (OpSDiv). the 64 bit
 * forms need int64 (shaderInt64): ima32's c version uses 128 bits, but every result it keeps is in the low
 * 64 bits, which wrapping 64 bit arithmetic gives exactly
 */

int clampi(int v, int lo, int hi)
{
    return v < lo ? lo : (v > hi ? hi : v);
}

int mul255(int a, int b)
{
    return a * b / 255;
}

bool fetch_color(Operand op, int offset, out int c[4])
{
    uint v;

    c = int[4](0, 0, 0, 0);
    if (!usse_read(op, offset, v)) {
        return false;
    }
    if (op.c10) {
        int slot = usse_c10_alpha_slot(op, offset);

        for (int i = 0; i < 3; i++) {
            c[i] = sign_extend_bits(v >> (10 * i) & 0x3ffu, 10);
        }
//@535
        c[3] = slot >= 0 ? usse_c10_alpha[slot] : c[0];
//@543
        if (slot >= 0) {
            c[3] = usse_c10_alpha[slot];
        } else {
            /* registers are 64 bits wide: the four channels are 40 bits on end */
            uint next;

            if (!usse_read(op, offset + 1, next)) {
                return false;
            }
            c[3] = sign_extend_bits(v >> 30 | (next & 0xffu) << 2, 10);
        }
//@end
    } else {
        for (int i = 0; i < 4; i++) {
            c[i] = int(v >> (8 * i) & 0xffu);
        }
    }
    return true;
}

bool store_color(Operand dst, int offset, int c[4], uint mask)
{
    uint old = 0u, res = 0u;

    if (mask != 0xfu && !usse_read(dst, offset, old)) {
        return false;
    }
    if (dst.c10) {
        int slot = usse_c10_alpha_slot(dst, offset);

        for (int i = 0; i < 3; i++) {
            uint ch = uint(clampi(c[i], -512, 511)) & 0x3ffu;

            res |= ((mask >> i & 1u) != 0u ? ch : (old >> (10 * i) & 0x3ffu)) << (10 * i);
        }
        if (slot >= 0 && (mask >> 3 & 1u) != 0u) {
            usse_c10_alpha[slot] = clampi(c[3], -512, 511);
//@535
        } else if (slot < 0 && (mask & 9u) == 8u) {
            res = (res & ~0x3ffu) | (uint(clampi(c[3], -512, 511)) & 0x3ffu);
        }
//@543
        } else if (slot < 0) {
            uint ch = uint(clampi(c[3], -512, 511)) & 0x3ffu, next;

            if ((mask >> 3 & 1u) == 0u) {
                res |= old & 0xc0000000u;
            } else {
                res |= ch << 30;
                if (!usse_read(dst, offset + 1, next) || !usse_write(dst, offset + 1, (next & ~0xffu) | ch >> 2)) {
                    return false;
                }
            }
        }
//@end
    } else {
        for (int i = 0; i < 4; i++) {
            uint ch = uint(clampi(c[i], 0, 255));

            res |= ((mask >> i & 1u) != 0u ? ch : (old >> (8 * i) & 0xffu)) << (8 * i);
        }
    }
    return usse_write(dst, offset, res);
}

int sop_apply(uint op, int a, int fa, int b, int fb)
{
    switch (op) {
    case 0u: return mul255(a, fa) + mul255(b, fb);
    case 1u: return mul255(a, fa) - mul255(b, fb);
    case 2u: return a < b ? a : b;
    default: return a > b ? a : b;
    }
}

bool sop2_factor(uint sel, bool comp, int s1c, int s2c, int s1a, int s2a, out int res)
{
    int f;

    res = 0;
    switch (sel) {
    case 0u: case 6u: f = 0; break;
    case 1u: f = s1c; break;
    case 2u: f = s2c; break;
    case 3u: f = s1a; break;
    case 4u: f = s2a; break;
    case 5u: f = s1a < 255 - s2a ? s1a : 255 - s2a; break;
    default: return false;
    }
    res = comp ? 255 - f : f;
    return true;
}

/* the c1 / c2 colour selects shared by the sop classes: bits 38-40 + 56 and 35-37 + 47 of the word */
uint sop_c1(uvec2 w)
{
    return hi_bits(w, 6, 8) | hi_bits(w, 24, 24) << 3;
}

uint sop_c2(uvec2 w)
{
    return hi_bits(w, 3, 5) | hi_bits(w, 15, 15) << 3;
}

/* hw 10: sop2 */
void usse_exec_sop2(uvec2 w)
{
    Operand dst = usse_format_c10(usse_decode_dst(w, true));
    Operand src1 = usse_format_c10(usse_decode_src(w, 1, true));
    Operand src2 = usse_format_c10(usse_decode_src(w, 2, true));
    uint c1 = sop_c1(w), c2 = sop_c2(w);
    uint a1 = hi_bits(w, 20, 21) | hi_bits(w, 11, 11) << 2;
    uint a2 = hi_bits(w, 9, 10) | hi_bits(w, 2, 2) << 2;
    uint cop = lo_bits(w, 18, 19), aop = lo_bits(w, 16, 17);
    Repeat rep = Repeat(hi_bits(w, 12, 14) + 1u, 0xffffu, true, int[4](0, 0, 0, 0));
    const uint amap[4] = uint[4](0u, 3u, 4u, 6u);

    if (!usse_pred2(hi_bits(w, 25, 26))) {
        return;
    }
    if (dst.bank == BANK_BAD || src1.bank == BANK_BAD || src2.bank == BANK_BAD) {
        usse_fail(USSE_ERR_UNSUPPORTED);
        return;
    }
    bool go = true;

    for (uint n = 0u; n < rep.count; n++) {
        int s1[4], s2[4], res[4];

        if (go) {
            if (!fetch_color(src1, usse_repeat_offset(rep, 2, n), s1) ||
                !fetch_color(src2, usse_repeat_offset(rep, 3, n), s2)) {
                usse_fail(USSE_ERR_REGISTER);
                go = false;
            }
        }
        if (go) {
            if (l1(w, 20)) {
                for (int i = 0; i < 3; i++) {
                    s1[i] = 255 - s1[i];
                }
            }
            if (l1(w, 15)) {
                s1[3] = 255 - s1[3];
            }
            for (int i = 0; i < 3; i++) {
                int f1 = 0, f2 = 0;

                if (go && (!sop2_factor(c1 & 7u, (c1 >> 3) != 0u, s1[i], s2[i], s1[3], s2[3], f1) ||
                           !sop2_factor(c2 & 7u, (c2 >> 3) != 0u, s1[i], s2[i], s1[3], s2[3], f2))) {
                    usse_fail(USSE_ERR_UNSUPPORTED);
                    go = false;
                }
                res[i] = sop_apply(cop, s1[i], f1, s2[i], f2);
            }
        }
        if (go) {
            int f1, f2;

            sop2_factor(amap[a1 & 3u], (a1 >> 2) != 0u, 0, 0, s1[3], s2[3], f1);
            sop2_factor(amap[a2 & 3u], (a2 >> 2) != 0u, 0, 0, s1[3], s2[3], f2);
            res[3] = sop_apply(aop, s1[3], f1, s2[3], f2);
            if (l1(w, 14)) {
                res[3] = -res[3];
            }
            if (!store_color(dst, usse_repeat_offset(rep, 0, n), res, 0xfu)) {
                usse_fail(USSE_ERR_REGISTER);
                go = false;
            }
        }
    }
}

/* hw 12: sopwm */
void usse_exec_sopwm(uvec2 w)
{
    const uint map[8] = uint[8](0u, 5u, 1u, 3u, 8u, 8u, 2u, 4u);
    Operand dst = usse_format_c10(usse_decode_dst(w, true));
    Operand src1 = usse_format_c10(usse_decode_src(w, 1, true));
    Operand src2 = usse_format_c10(usse_decode_src(w, 2, true));
    uint c1 = sop_c1(w), c2 = sop_c2(w);
    uint cop = hi_bits(w, 20, 21), aop = hi_bits(w, 9, 10);
    uint mask = hi_bits(w, 12, 12) | hi_bits(w, 13, 13) << 1 | hi_bits(w, 14, 14) << 2 | hi_bits(w, 11, 11) << 3;
    int s1[4], s2[4], res[4];

    if (!usse_pred2(hi_bits(w, 25, 26))) {
        return;
    }
    if (dst.bank == BANK_BAD || src1.bank == BANK_BAD || src2.bank == BANK_BAD || map[c1 & 7u] == 8u ||
        map[c2 & 7u] == 8u) {
        usse_fail(USSE_ERR_UNSUPPORTED);
        return;
    }
    if (!fetch_color(src1, 0, s1) || !fetch_color(src2, 0, s2)) {
        usse_fail(USSE_ERR_REGISTER);
        return;
    }
    for (int i = 0; i < 4; i++) {
        int f1, f2;

        sop2_factor(map[c1 & 7u], (c1 >> 3) != 0u, s1[i], s2[i], s1[3], s2[3], f1);
        sop2_factor(map[c2 & 7u], (c2 >> 3) != 0u, s1[i], s2[i], s1[3], s2[3], f2);
        res[i] = sop_apply(i < 3 ? cop : aop, s1[i], f1, s2[i], f2);
    }
    if (!store_color(dst, 0, res, mask)) {
        usse_fail(USSE_ERR_REGISTER);
    }
}

int sop3_factor(uint sel, bool comp, int s0[4], int s1[4], int s2[4], int ch)
{
    int f;

    switch (sel) {
    case 1u: f = s1[3] < 255 - s2[3] ? s1[3] : 255 - s2[3]; break;
    case 2u: f = s1[ch]; break;
    case 3u: f = s1[3]; break;
    case 4u: f = s0[ch]; break;
    case 5u: f = s0[3]; break;
    case 6u: f = s2[ch]; break;
    case 7u: f = s2[3]; break;
    default: f = 0; break;
    }
    return comp ? 255 - f : f;
}

/* hw 11: the sop3 family (sop3, sop3l, lrp1, sop3x), picked by h21 and h10 */
void usse_exec_sop3(uvec2 w)
{
    Operand dst = usse_format_c10(usse_decode_dst(w, true));
    Operand src0 = usse_format_c10(usse_decode_src0(w, -1));
    Operand src1 = usse_format_c10(usse_decode_src(w, 1, true));
    Operand src2 = usse_format_c10(usse_decode_src(w, 2, true));
    uint c1 = sop_c1(w), c2 = sop_c2(w);
    uint form = hi_bits(w, 21, 21) << 1 | hi_bits(w, 10, 10);
    int s0[4], s1[4], s2[4], res[4];

    if (!usse_pred2(hi_bits(w, 25, 26))) {
        return;
    }
    if (dst.bank == BANK_BAD || src0.bank == BANK_BAD || src1.bank == BANK_BAD || src2.bank == BANK_BAD) {
        usse_fail(USSE_ERR_UNSUPPORTED);
        return;
    }
    if (!fetch_color(src0, 0, s0) || !fetch_color(src1, 0, s1) || !fetch_color(src2, 0, s2)) {
        usse_fail(USSE_ERR_REGISTER);
        return;
    }
    for (int i = 0; i < 3; i++) {
        int f1 = sop3_factor(c1 & 7u, (c1 >> 3) != 0u, s0, s1, s2, i);
        int f2 = sop3_factor(c2 & 7u, (c2 >> 3) != 0u, s0, s1, s2, i);

        switch (form) {
        case 0u:
        case 1u:
            res[i] = sop_apply(hi_bits(w, 20, 20), s1[i], f1, s2[i], f2);
            if (form == 1u && h1(w, 11)) {
                res[i] = -res[i];
            }
            break;
        case 2u: {
            int la = h1(w, 13) ? s1[i] : 0, lb = h1(w, 12) ? s2[i] : 0, t = h1(w, 11) ? s0[3] : s0[i];

            la = h1(w, 20) ? 255 - la : la;
            lb = h1(w, 14) ? 255 - lb : lb;
            res[i] = mul255(la, 255 - t) + mul255(lb, t);
            break;
        }
        default: {
            uint p = hi_bits(w, 11, 11) | hi_bits(w, 20, 20) << 1;
            int a = p == 2u ? 255 : (p == 3u ? 255 - s1[i] : s1[i]);
            int b = p == 1u ? 255 - s2[i] : s2[i];

            res[i] = mul255(a, f1) + mul255(b, f2);
            break;
        }
        }
    }
    if (form == 0u || form == 2u) {
        int fa, fb = sop3_factor(c2 & 7u, (c2 >> 3) != 0u, s0, s1, s2, 3);
        uint aop = hi_bits(w, 9, 9);

        if (form == 0u) {
            uint sel = hi_bits(w, 12, 13);

            fa = sel == 0u ? 0 : (sel == 1u ? s0[3] : (sel == 2u ? s1[3] : s2[3]));
            fa = h1(w, 14) ? 255 - fa : fa;
        } else {
            fa = sop3_factor(c1 & 7u, (c1 >> 3) != 0u, s0, s1, s2, 3);
        }
        if (form == 0u && h1(w, 11)) {
            res[3] = sop_apply(aop, s2[3], fb, s1[3], fa);
        } else {
            res[3] = sop_apply(aop, s1[3], fa, s2[3], fb);
        }
    } else {
        int t1 = h1(w, 13) ? s1[3] : 0, t2 = h1(w, 12) ? s2[3] : 0;

        t1 = h1(w, 9) ? 255 - t1 : t1;
        t2 = h1(w, 14) ? 255 - t2 : t2;
        res[3] = mul255(s0[3], t2) + mul255(255 - s0[3], t1);
    }
    if (!store_color(dst, 0, res, 0xfu)) {
        usse_fail(USSE_ERR_REGISTER);
    }
}

bool fetch_ima8(Operand op, int offset, out int c[4])
{
    if (op.bank == BANK_IMM) {
        c = int[4](int(op.num), int(op.num), int(op.num), int(op.num));
        return true;
    }
    return fetch_color(op, offset, c);
}

/* hw 13 ima8 and hw 19 fpma (the c version also logs unverified ima8 forms; that diagnostic stays on the cpu) */
void usse_exec_ima8(uvec2 w)
{
    Operand dst = usse_format_c10(usse_decode_dst(w, true));
    Operand src0 = usse_format_c10(usse_decode_src0(w, -1));
    Operand src1 = usse_format_c10(usse_decode_src(w, 1, true));
    Operand src2 = usse_format_c10(usse_decode_src(w, 2, true));
    Repeat rep = Repeat(hi_bits(w, 12, 14) + 1u, 0xffffu, true, int[4](0, 0, 0, 0));
    bool fpma = hi_bits(w, 27, 31) == 0x19u;

    if (!usse_pred2(hi_bits(w, 25, 26))) {
        return;
    }
    if (dst.bank == BANK_BAD || src0.bank == BANK_BAD || src1.bank == BANK_BAD || src2.bank == BANK_BAD) {
        usse_fail(USSE_ERR_UNSUPPORTED);
        return;
    }
    bool go = true;

    for (uint n = 0u; n < rep.count; n++) {
        int s0[4], s1[4], s2[4], res[4];

        if (go) {
            if (!fetch_ima8(src0, usse_repeat_offset(rep, 1, n), s0) ||
                !fetch_ima8(src1, usse_repeat_offset(rep, 2, n), s1) ||
                !fetch_ima8(src2, usse_repeat_offset(rep, 3, n), s2)) {
                usse_fail(USSE_ERR_REGISTER);
                go = false;
            } else {
                if (h1(w, 3)) {
                    for (int i = 0; i < 4; i++) {
                        s0[i] = -s0[i];
                    }
                }
                for (int i = 0; i < 3; i++) {
                    uint c0sel = hi_bits(w, 20, 21);
                    int c0 = c0sel == 0u ? s0[i] : (c0sel == 1u ? s1[i] : (c0sel == 2u ? s0[3] : s1[3]));
                    int c1 = h1(w, 5) ? s1[3] : s1[i], c2 = h1(w, 4) ? s2[3] : s2[i];

                    c0 = h1(w, 10) ? 255 - c0 : c0;
                    c1 = h1(w, 24) ? 255 - c1 : c1;
                    c2 = h1(w, 15) ? 255 - c2 : c2;
                    res[i] = fpma ? mul255(c1, c2) + c0 : c0 * c1 + c2;
                }
                {
                    int a0 = h1(w, 9) ? s1[3] : s0[3], a1 = s1[3], a2 = s2[3];

                    a0 = h1(w, 6) ? 255 - a0 : a0;
                    a1 = h1(w, 7) ? 255 - a1 : a1;
                    a2 = h1(w, 8) ? 255 - a2 : a2;
                    res[3] = fpma ? mul255(a1, a2) + a0 : a0 * a1 + a2;
                }
                if (!h1(w, 11) && !dst.c10) {
                    for (int i = 0; i < 4; i++) {
                        res[i] &= 0xff;
                    }
                }
                if (!store_color(dst, usse_repeat_offset(rep, 0, n), res, 0xfu)) {
                    usse_fail(USSE_ERR_REGISTER);
                    go = false;
                }
            }
        }
    }
}

int ima16_value(uint v, uint fmt, bool hi, bool sgn, bool imm)
{
    uint byte_ = hi ? v >> 8 & 0xffu : v & 0xffu;

    if (imm) {
        return fmt == 1u ? int(v & 0x7fu) : sign_extend_bits(v & 0x7fu, 7);
    }
    switch (fmt) {
    case 0u: return sgn ? sign_extend_bits(v & 0xffffu, 16) : int(v & 0xffffu);
    case 1u: return int(byte_);
    case 2u: return sign_extend_bits(byte_, 8);
    default: return int(byte_) - 128;
    }
}

/* hw 14: ima16, dst = src0 * src1 + src2 in 16 bits */
void usse_exec_ima16(uvec2 w)
{
    Operand dst = usse_decode_dst(w, true), src0 = usse_decode_src0(w, -1);
    Operand src1 = usse_decode_src(w, 1, true), src2 = usse_decode_src(w, 2, true);
    bool sgn = h1(w, 11), sat = h1(w, 10);
    Repeat rep = Repeat(hi_bits(w, 12, 14) + 1u, 0xffffu, true, int[4](0, 0, 0, 0));

//@543
    if (h1(w, 24) || hi_bits(w, 3, 4) != 0u) {
        usse_fail(USSE_ERR_UNSUPPORTED);  /* absolute value and or shift forms */
        return;
    }
//@end
    if (!usse_pred2(hi_bits(w, 25, 26))) {
        return;
    }
    if (dst.bank == BANK_BAD || src1.bank == BANK_BAD || src2.bank == BANK_BAD) {
        usse_fail(USSE_ERR_UNSUPPORTED);
        return;
    }
    bool go = true;

    for (uint n = 0u; n < rep.count; n++) {
        uint a, b, c;
        int r;

        if (go) {
            if (!usse_read(src0, usse_repeat_offset(rep, 1, n), a) ||
                !usse_read(src1, usse_repeat_offset(rep, 2, n), b) ||
                !usse_read(src2, usse_repeat_offset(rep, 3, n), c)) {
                usse_fail(USSE_ERR_REGISTER);
                go = false;
            } else {
                int x = sgn ? sign_extend_bits(a & 0xffffu, 16) : int(a & 0xffffu);
                int y = ima16_value(b, hi_bits(w, 6, 7), h1(w, 20), sgn, src1.bank == BANK_IMM);
                int z = ima16_value(c, hi_bits(w, 8, 9), h1(w, 5), sgn, src2.bank == BANK_IMM);

                r = x * y + (h1(w, 21) ? -z : z);
                if (sat) {
                    r = sgn ? clampi(r, -32768, 32767) : clampi(r, 0, 65535);
                }
                r = sgn ? sign_extend_bits(uint(r) & 0xffffu, 16) : (r & 0xffff);
                if (!usse_write(dst, usse_repeat_offset(rep, 0, n), uint(r))) {
                    usse_fail(USSE_ERR_REGISTER);
                    go = false;
                }
            }
        }
    }
}

/* hw 15: imae, 16 bit multiplicands, a 16 or 32 bit addend, carry in and out through an internal register */
void usse_exec_imae(uvec2 w)
{
    Operand dst = usse_decode_dst(w, true), src0 = usse_decode_src0(w, -1);
    Operand src1 = usse_decode_src(w, 1, true), src2 = usse_decode_src(w, 2, true);
    bool sgn = h1(w, 11), sat = h1(w, 10);
    uint t2 = hi_bits(w, 6, 7), ci = hi_bits(w, 15, 15);
    Repeat rep = Repeat(hi_bits(w, 12, 14) + 1u, 0xffffu, true, int[4](0, 0, 0, 0));

    if (!usse_pred2(hi_bits(w, 25, 26))) {
        return;
    }
    if (dst.bank == BANK_BAD || src1.bank == BANK_BAD || src2.bank == BANK_BAD) {
        usse_fail(USSE_ERR_UNSUPPORTED);
        return;
    }
    bool go = true;

    for (uint n = 0u; n < rep.count; n++) {
        uint a, b, c;
        int64_t x, y, z, r;

        if (go) {
            if (!usse_read(src0, usse_repeat_offset(rep, 1, n), a) ||
                !usse_read(src1, usse_repeat_offset(rep, 2, n), b) ||
                !usse_read(src2, usse_repeat_offset(rep, 3, n), c)) {
                usse_fail(USSE_ERR_REGISTER);
                go = false;
            } else {
                a = h1(w, 24) ? a >> 16 : a & 0xffffu;
                x = sgn ? int64_t(sign_extend_bits(a, 16)) : int64_t(a);
                if (src1.bank == BANK_IMM) {
                    y = sgn ? int64_t(sign_extend_bits(b & 0x7fu, 7)) : int64_t(b & 0x7fu);
                } else {
                    b = h1(w, 21) ? b >> 16 : b & 0xffffu;
                    y = sgn ? int64_t(sign_extend_bits(b, 16)) : int64_t(b);
                }
                if (src2.bank == BANK_IMM) {
                    z = t2 != 0u ? int64_t(sign_extend_bits(c & 0x7fu, 7)) : int64_t(c & 0x7fu);
                } else if (t2 == 2u) {
                    z = sgn ? int64_t(int(c)) : int64_t(c);
                } else {
                    c = h1(w, 20) ? c >> 16 : c & 0xffffu;
                    z = t2 == 1u ? int64_t(sign_extend_bits(c, 16)) : int64_t(c);
                }
                r = x * y + z + (h1(w, 9) ? int64_t(usse_regs[USSE_I + ci] & 1u) : int64_t(0));
                if (h1(w, 8)) {
                    usse_regs[USSE_I + ci] = uint(uint64_t(r) >> 32) & 1u;
                }
                if (sat) {
                    if (sgn) {
                        r = r < int64_t(-2147483648l) ? int64_t(-2147483648l) : (r > int64_t(2147483647l) ? int64_t(2147483647l) : r);
                    } else {
                        r = r < int64_t(0) ? int64_t(0) : (r > int64_t(4294967295l) ? int64_t(4294967295l) : r);
                    }
                }
                if (!usse_write(dst, usse_repeat_offset(rep, 0, n), uint(uint64_t(r)))) {
                    usse_fail(USSE_ERR_REGISTER);
                    go = false;
                }
            }
        }
    }
}

/* hw 18: dot3 / dot4, the lowp dot product scaled by cs into every channel */
void usse_exec_dot(uvec2 w)
{
    Operand dst = usse_format_c10(usse_decode_dst(w, true));
    Operand src1 = usse_format_c10(usse_decode_src(w, 1, true));
    Operand src2 = usse_format_c10(usse_decode_src(w, 2, true));
    bool dot4 = h1(w, 24);
    uint a1 = hi_bits(w, 20, 21), a2 = hi_bits(w, 9, 10);
    Repeat rep = Repeat(hi_bits(w, 12, 14) + 1u, 0xffffu, true, int[4](0, 0, 0, 0));

    if (!usse_pred2(hi_bits(w, 25, 26))) {
        return;
    }
    if (dst.bank == BANK_BAD || src1.bank == BANK_BAD || src2.bank == BANK_BAD) {
        usse_fail(USSE_ERR_UNSUPPORTED);
        return;
    }
    bool go = true;

    for (uint n = 0u; n < rep.count; n++) {
        int s1[4], s2[4], res[4], d = 0;

        if (go) {
            if (!fetch_color(src1, usse_repeat_offset(rep, 2, n), s1) ||
                !fetch_color(src2, usse_repeat_offset(rep, 3, n), s2)) {
                usse_fail(USSE_ERR_REGISTER);
                go = false;
            } else {
                for (int i = 0; i < (dot4 ? 4 : 3); i++) {
                    int x = h1(w, 11) ? 255 - s1[i] : s1[i], y = h1(w, 15) ? 255 - s2[i] : s2[i];

                    d += mul255(x, y);
                }
                d <<= hi_bits(w, 7, 8);
                for (int i = 0; i < 3; i++) {
                    res[i] = d;
                }
                if (dot4 || (a1 == 0u && a2 == 3u)) {
                    res[3] = d;
                } else {
                    int sel[3] = int[3](0, s1[3], s2[3]);
                    int f1 = a1 == 3u ? d : sel[a1], f2 = a2 == 3u ? d : sel[a2];

                    res[3] = mul255(s1[3], f1) + mul255(s2[3], f2);
                }
                if (!store_color(dst, usse_repeat_offset(rep, 0, n), res, 0xfu)) {
                    usse_fail(USSE_ERR_REGISTER);
                    go = false;
                }
            }
        }
    }
}

/* hw 1a ima32: dst = low 32 bits of src0 * src1 + src2; the high word optionally into i0-i2 */
void usse_exec_ima32(uvec2 w)
{
    Operand dst = usse_decode_dst(w, true), src0 = usse_decode_src0(w, 15);
    Operand src1 = usse_decode_src(w, 1, true), src2 = usse_decode_src(w, 2, true);
    bool sgn = h1(w, 9);
    uint hi = hi_bits(w, 4, 6), cin = hi_bits(w, 10, 11);
    Repeat rep = Repeat(hi_bits(w, 12, 14) + 1u, 0xffffu, true, int[4](0, 0, 0, 0));

//@535
    if (h1(w, 20)) {
        usse_fail(USSE_ERR_UNSUPPORTED);
        return;
    }
    if (!usse_pred2(hi_bits(w, 25, 26))) {
        return;
    }
//@543
    if (h1(w, 20) || h1(w, 21)) {
        usse_fail(USSE_ERR_UNSUPPORTED);
        return;
    }
    if (!usse_pred3(hi_bits(w, 24, 26))) {
        return;
    }
//@end
    if (dst.bank == BANK_BAD || src1.bank == BANK_BAD || src2.bank == BANK_BAD) {
        usse_fail(USSE_ERR_UNSUPPORTED);
        return;
    }
    bool go = true;

    for (uint n = 0u; n < rep.count; n++) {
        uint a, b, c;

        if (go) {
            if (!usse_read(src0, usse_repeat_offset(rep, 1, n), a) ||
                !usse_read(src1, usse_repeat_offset(rep, 2, n), b) ||
                !usse_read(src2, usse_repeat_offset(rep, 3, n), c)) {
                usse_fail(USSE_ERR_REGISTER);
                go = false;
            } else {
                if (src1.bank == BANK_IMM && sgn) {
                    b = uint(sign_extend_bits(b & 0x7fu, 7));
                }
                if (src2.bank == BANK_IMM && sgn) {
                    c = uint(sign_extend_bits(c & 0x7fu, 7));
                }
                uint64_t prod = sgn ? uint64_t(int64_t(int(a)) * int64_t(int(b))) : uint64_t(a) * uint64_t(b);

                prod = h1(w, 8) ? uint64_t(0) - prod : prod;
                uint64_t addend = sgn ? uint64_t(int64_t(int(c))) : uint64_t(c);
                uint64_t sum = h1(w, 7) ? prod - addend : prod + addend;

                if (cin != 0u) {
                    sum += uint64_t(usse_regs[USSE_I + cin - 1u] & 1u);
                }
                if (hi >= 4u && hi <= 6u) {
                    usse_regs[USSE_I + hi - 4u] = uint(prod >> 32);
                }
                if (!usse_write(dst, usse_repeat_offset(rep, 0, n), uint(sum))) {
                    usse_fail(USSE_ERR_REGISTER);
                    go = false;
                }
            }
        }
    }
}

//@535
/* an efo source modifier: 1 negates, 2 and 3 abs and -abs (see usse-int.c) */
float efo_modify(float v, uint mod)
{
    float m = (mod & 2u) != 0u ? abs(v) : v;

    return (mod & 1u) != 0u ? -m : m;
}

/* hw 07: efo, the multiplier and adder buses and source modifiers with the 535's layout (see usse-int.c) */
void usse_exec_efo(uvec2 w)
{
    Operand dst = usse_decode_dst(w, false);
    Operand t0 = usse_decode_src0(w, -1);
    Operand t1 = usse_decode_src(w, 1, false);
    Operand t2 = usse_decode_src(w, 2, false);
    uint d_sel = hi_bits(w, 20, 21), i_sel = hi_bits(w, 18, 19), a_sel = hi_bits(w, 16, 17), m_sel = hi_bits(w, 14, 15);
    bool wi0 = h1(w, 10), wi1 = h1(w, 9), rneg = h1(w, 26);
    Repeat rep = Repeat(hi_bits(w, 12, 13) + 1u, 0xffffu, true, int[4](0, 0, 0, 0));

    if (!usse_pred2(hi_bits(w, 24, 25))) {
        return;
    }
    if (usse_fc_efo_f16) {
        dst = usse_format_f16(dst);
        t0 = usse_format_f16(t0);
        t1 = usse_format_f16(t1);
        t2 = usse_format_f16(t2);
    }
    if (dst.bank == BANK_BAD || t1.bank == BANK_BAD || t2.bank == BANK_BAD) {
        usse_fail(USSE_ERR_UNSUPPORTED);
        return;
    }
    bool go = true;

    for (uint n = 0u; n < rep.count; n++) {
        float s0, s1, s2, i0, i1, dv;
        precise float m0, m1, a0, a1;

        if (go) {
            if (!usse_read_float(t0, usse_repeat_offset(rep, 1, n), s2) ||
                !usse_read_float(t1, usse_repeat_offset(rep, 2, n), s0) ||
                !usse_read_float(t2, usse_repeat_offset(rep, 3, n), s1)) {
                usse_fail(USSE_ERR_REGISTER);
                go = false;
            } else {
                s2 = efo_modify(s2, hi_bits(w, 7, 8));
                s0 = efo_modify(s0, hi_bits(w, 5, 6));
                s1 = efo_modify(s1, hi_bits(w, 3, 4));
                i0 = read_f32(usse_regs[USSE_I + 0]);
                i1 = read_f32(usse_regs[USSE_I + 1u]);

                switch (m_sel) {
                case 0u: m0 = s0 * s2; m1 = s1 * s2; break;
                case 1u: m0 = s2 * s1; m1 = s2 * s2; break;
                case 2u: m0 = s1 * s0; m1 = s2 * s2; break;
                default: m0 = s1 * i0; m1 = s2 * i1; break;
                }
                switch (a_sel) {
                case 0u: a0 = m0 + (rneg ? -m1 : m1); a1 = i1 + i0; break;
                case 1u: a0 = m0 + (rneg ? -s0 : s0); a1 = i1 + i0; break;
                case 2u: a0 = m0 + (rneg ? -i0 : i0); a1 = i1 + m1; break;
                default: a0 = s0 + (rneg ? -s2 : s2); a1 = s1 + s2; break;
                }
                switch (d_sel) {
                case 0u: dv = i0; break;
                case 1u: dv = i1; break;
                case 2u: dv = a0; break;
                default: dv = a1; break;
                }
                if (!usse_write(dst, usse_repeat_offset(rep, 0, n), write_f32(dv))) {
                    usse_fail(USSE_ERR_REGISTER);
                    go = false;
                } else {
                    switch (i_sel) {
                    case 0u: i0 = a0; i1 = a1; break;
                    case 1u: i0 = a1; i1 = a0; break;
                    case 2u: i0 = m0; i1 = m1; break;
                    default: i0 = a0; i1 = m1; break;
                    }
                    if (wi0) {
                        usse_regs[USSE_I + 0] = write_f32(i0);
                    }
                    if (wi1) {
                        usse_regs[USSE_I + 1u] = write_f32(i1);
                    }
                }
            }
        }
    }
}
//@end
