/*
 * usse integer, fixed point and multi unit classes (hw 07, 10-15, 18, 19, 1a), see usse-internal.h.
 *
 * fixed point operands are four channels in units where 255 is 1.0: the bytes of a u8 register, or the
 * signed 10 bit channels of a c10 one (whose alpha is channel 0, ISA.md hwt_p7/p8). products truncate,
 * a * b / 255 (the cpu compositor comparison of session 41 and the reference's 0x80 * 0x40 = 0x20), and the
 * result is clamped to the destination: 0 to 255 for u8, -512 to 511 for c10
 */
#include <stdio.h>
#include "usse-internal.h"

static int32_t clampi(int32_t v, int32_t lo, int32_t hi)
{
    return v < lo ? lo : (v > hi ? hi : v);
}

static int32_t mul255(int32_t a, int32_t b)
{
    return a * b / 255;
}

/* reads a fixed point operand as four channels */
static bool fetch_color(USSEState *st, Operand op, int32_t offset, int32_t c[4])
{
    uint32_t v;

    if (!usse_read(st, op, offset, &v)) {
        return false;
    }
    if (op.c10) {
        const int16_t *alpha = usse_c10_alpha(st, op, offset);

        for (int i = 0; i < 3; i++) {
            c[i] = sign_extend_bits(v >> (10 * i) & 0x3ff, 10);
        }
        if (alpha) {
            c[3] = *alpha;
        } else if (st->usse2) {
            /* registers are 64 bits wide, so the four channels are 40 bits on end: ca's crossfade reads all of
             * an iterated c10 colour (pa0 and pa1) as one operand */
            uint32_t next;

            if (!usse_read(st, op, offset + 1, &next)) {
                return false;
            }
            c[3] = sign_extend_bits(usse2_c10_alpha_join(v, next), 10);
        } else {
            c[3] = c[0];  /* a 32 bit register has no room for alpha and reads channel 0 there */
        }
    } else {
        for (int i = 0; i < 4; i++) {
            c[i] = (int32_t)(v >> (8 * i) & 0xff);
        }
    }
    return true;
}

/* writes four channels: bytes, or three c10 channels at bits 0-29 with bits 30-31 zero (the low bits of alpha on
 * usse2); a mask keeps the disabled channels of the old value */
static bool store_color(USSEState *st, Operand dst, int32_t offset, const int32_t c[4], uint32_t mask)
{
    uint32_t old = 0, out = 0;

    if (mask != 0xf && !usse_read(st, dst, offset, &old)) {
        return false;
    }
    if (dst.c10) {
        int16_t *alpha = usse_c10_alpha(st, dst, offset);

        for (int i = 0; i < 3; i++) {
            uint32_t ch = (uint32_t)clampi(c[i], -512, 511) & 0x3ff;

            out |= (mask >> i & 1 ? ch : (old >> (10 * i) & 0x3ff)) << (10 * i);
        }
        if (alpha && mask >> 3 & 1) {
            *alpha = (int16_t)clampi(c[3], -512, 511);
        } else if (!alpha && st->usse2) {
            uint32_t ch = (uint32_t)clampi(c[3], -512, 511) & 0x3ff, next;

            out |= mask >> 3 & 1 ? ch << 30 : old & 0xc0000000u;
            if (mask >> 3 & 1 && (!usse_read(st, dst, offset + 1, &next) ||
                                  !usse_write(st, dst, offset + 1, (next & ~0xffu) | ch >> 2))) {
                return false;
            }
        } else if (!alpha && (mask & 9) == 8) {
            /* a 32 bit register reads its alpha from channel 0, so an alpha only write lands there: lowp
             * `v.a * b.a - c.a` is `sopwm pa0, pa0, sa6 [mask=8]` then a sop3 taking alpha from pa0 */
            out = (out & ~0x3ffu) | ((uint32_t)clampi(c[3], -512, 511) & 0x3ff);
        }
    } else {
        for (int i = 0; i < 4; i++) {
            uint32_t ch = (uint32_t)clampi(c[i], 0, 255);

            out |= (mask >> i & 1 ? ch : (old >> (8 * i) & 0xff)) << (8 * i);
        }
    }
    return usse_write(st, dst, offset, out);
}

/*
 * one channel of a sop: (a * fa) op (b * fb). min and max compare the sources themselves and ignore the
 * factors, as gl's min / max equations do: the driver's colour mask is `sopwm o0, pa0, pa0` with both
 * factors zero and op max, which keeps pa0 on hardware (STATE.md "Blending and the color mask are shader code")
 */
static int32_t sop_apply(uint32_t op, int32_t a, int32_t fa, int32_t b, int32_t fb)
{
    switch (op) {
    case 0:
        return mul255(a, fa) + mul255(b, fb);
    case 1:
        return mul255(a, fa) - mul255(b, fb);
    case 2:
        return a < b ? a : b;
    default:
        return a > b ? a : b;
    }
}

/* the sop2 colour factor: 0 zero, 1 s1, 2 s2, 3 s1a, 4 s2a, 5 alpha saturate, 6 k18 / k19 (read 0: k19 is 0
 * and k18 is state left behind by other tasks, ISA.md "k18/k19 are not a constant") */
static bool sop2_factor(uint32_t sel, bool comp, int32_t s1c, int32_t s2c, int32_t s1a, int32_t s2a,
                        int32_t *out)
{
    int32_t f;

    switch (sel) {
    case 0:
    case 6:
        f = 0;
        break;
    case 1:
        f = s1c;
        break;
    case 2:
        f = s2c;
        break;
    case 3:
        f = s1a;
        break;
    case 4:
        f = s2a;
        break;
    case 5:
        f = s1a < 255 - s2a ? s1a : 255 - s2a;
        break;
    default:
        return false;
    }
    *out = comp ? 255 - f : f;
    return true;
}

/* hw 10: sop2. rgb = (s1 * c1) cop (s2 * c2), alpha = (s1a * a1) aop (s2a * a2) */
USSEStatus usse_exec_sop2(USSEState *st, uint64_t w)
{
    Operand dst = usse_format_c10(st, usse_operand_dst(st, w, true));
    Operand src1 = usse_format_c10(st, usse_operand_src(st, w, 1, true));
    Operand src2 = usse_format_c10(st, usse_operand_src(st, w, 2, true));
    uint32_t c1 = (uint32_t)(BITS(w, 38, 40) | BITS(w, 56, 56) << 3);
    uint32_t c2 = (uint32_t)(BITS(w, 35, 37) | BITS(w, 47, 47) << 3);
    uint32_t a1 = (uint32_t)(BITS(w, 52, 53) | BITS(w, 43, 43) << 2);
    uint32_t a2 = (uint32_t)(BITS(w, 41, 42) | BITS(w, 34, 34) << 2);
    uint32_t cop = LO(w, 18, 19), aop = LO(w, 16, 17);
    Repeat rep = { .count = HI(w, 12, 14) + 1, .mask = 0xffff, .moe = true };

    if (!usse_pred2(st, HI(w, 25, 26))) {
        return USSE_OK;
    }
    if (dst.bank == BANK_BAD || src1.bank == BANK_BAD || src2.bank == BANK_BAD) {
        return USSE_ERR_UNSUPPORTED;
    }
    for (uint32_t n = 0; n < rep.count; n++) {
        int32_t s1[4], s2[4], out[4];

        if (!fetch_color(st, src1, usse_repeat_offset(st, &rep, 2, n), s1) ||
            !fetch_color(st, src2, usse_repeat_offset(st, &rep, 3, n), s2)) {
            return USSE_ERR_REGISTER;
        }
        if (L1(w, 20)) {
            for (int i = 0; i < 3; i++) {
                s1[i] = 255 - s1[i];
            }
        }
        if (L1(w, 15)) {
            s1[3] = 255 - s1[3];
        }
        for (int i = 0; i < 3; i++) {
            int32_t f1 = 0, f2 = 0;

            if (!sop2_factor(c1 & 7, c1 >> 3, s1[i], s2[i], s1[3], s2[3], &f1) ||
                !sop2_factor(c2 & 7, c2 >> 3, s1[i], s2[i], s1[3], s2[3], &f2)) {
                return USSE_ERR_UNSUPPORTED;
            }
            out[i] = sop_apply(cop, s1[i], f1, s2[i], f2);
        }
        {
            /* alpha selects are zero, s1a, s2a, k18 / k19 (read 0) */
            static const uint32_t map[4] = { 0, 3, 4, 6 };
            int32_t f1 = 0, f2 = 0;

            sop2_factor(map[a1 & 3], a1 >> 2, 0, 0, s1[3], s2[3], &f1);
            sop2_factor(map[a2 & 3], a2 >> 2, 0, 0, s1[3], s2[3], &f2);
            out[3] = sop_apply(aop, s1[3], f1, s2[3], f2);
            if (L1(w, 14)) {
                out[3] = -out[3];
            }
        }
        if (!store_color(st, dst, usse_repeat_offset(st, &rep, 0, n), out, 0xf)) {
            return USSE_ERR_REGISTER;
        }
    }
    return USSE_OK;
}

/*
 * hw 12: sopwm. per byte (s1 * c1) cop (s2 * c2) written to the channels the mask names. the selects are 0
 * zero, 1 alpha saturate, 2 s1, 3 s1a, 6 s2, 7 s2a; the alpha channel uses aop and the same selects
 */
USSEStatus usse_exec_sopwm(USSEState *st, uint64_t w)
{
    static const uint32_t map[8] = { 0, 5, 1, 3, 8, 8, 2, 4 };  /* to the sop2_factor numbering */
    /* h19 extends the dst bank as in every fixed point class: glprobe case 41's `sopwm i0, i1, i0` writes i0 */
    Operand dst = usse_format_c10(st, usse_operand_dst(st, w, true));
    Operand src1 = usse_format_c10(st, usse_operand_src(st, w, 1, true));
    Operand src2 = usse_format_c10(st, usse_operand_src(st, w, 2, true));
    uint32_t c1 = (uint32_t)(BITS(w, 38, 40) | BITS(w, 56, 56) << 3);
    uint32_t c2 = (uint32_t)(BITS(w, 35, 37) | BITS(w, 47, 47) << 3);
    uint32_t cop = HI(w, 20, 21), aop = HI(w, 9, 10);
    /* the field is stored rotated on both cores: h11 is w, h12 to h14 are x to z */
    uint32_t mask = H1(w, 12) | H1(w, 13) << 1 | H1(w, 14) << 2 | H1(w, 11) << 3;
    int32_t s1[4], s2[4], out[4];

    if (!usse_pred2(st, HI(w, 25, 26))) {
        return USSE_OK;
    }
    if (dst.bank == BANK_BAD || src1.bank == BANK_BAD || src2.bank == BANK_BAD || map[c1 & 7] == 8 ||
        map[c2 & 7] == 8) {
        return USSE_ERR_UNSUPPORTED;
    }
    if (!fetch_color(st, src1, 0, s1) || !fetch_color(st, src2, 0, s2)) {
        return USSE_ERR_REGISTER;
    }
    for (int i = 0; i < 4; i++) {
        int32_t f1 = 0, f2 = 0;

        sop2_factor(map[c1 & 7], c1 >> 3, s1[i], s2[i], s1[3], s2[3], &f1);
        sop2_factor(map[c2 & 7], c2 >> 3, s1[i], s2[i], s1[3], s2[3], &f2);
        out[i] = sop_apply(i < 3 ? cop : aop, s1[i], f1, s2[i], f2);
    }
    return store_color(st, dst, 0, out, mask) ? USSE_OK : USSE_ERR_REGISTER;
}

/* factor of the sop3 family: 0 zero, 1 alpha saturate, 2 s1, 3 s1a, 4 s0, 5 s0a, 6 s2, 7 s2a */
static int32_t sop3_factor(uint32_t sel, bool comp, const int32_t s0[4], const int32_t s1[4],
                           const int32_t s2[4], int ch)
{
    int32_t f;

    switch (sel) {
    case 1:
        f = s1[3] < 255 - s2[3] ? s1[3] : 255 - s2[3];
        break;
    case 2:
        f = s1[ch];
        break;
    case 3:
        f = s1[3];
        break;
    case 4:
        f = s0[ch];
        break;
    case 5:
        f = s0[3];
        break;
    case 6:
        f = s2[ch];
        break;
    case 7:
        f = s2[3];
        break;
    default:
        f = 0;
        break;
    }
    return comp ? 255 - f : f;
}

/*
 * hw 11: the sop3 family, picked by h21 and h10.
 * - sop3 (0, 0): rgb = (s1 * c1) cop (s2 * c2); alpha = (s1a * a) aop (s2a * c2's alpha), arev swaps the
 *   two terms (the compiler's mod_l, `c1=one c2=s0 a=one aop=sub`, then gives the same formula in both)
 * - sop3l (0, 1): the same rgb; alpha = lerp(s0a, A2, A1) with A1 / A2 zero or s1a / s2a; cneg negates rgb.
 *   the alpha rule reproduces the compiler's lowp multiply (a1 zero, a2 s2a: s0a * s2a)
 * - lrp1 (1, 0): rgb = lerp of l1 and l2 by s0 or s0a; alpha as sop3's asop with the c1 / c2 selects
 * - sop3x (1, 1): rgb = (A * c1) + (B * c2) with the (A, B) pair from h11 / h20; alpha as sop3l
 * lrp1 and sop3x are readings of the field names (no compiler emits them)
 */
USSEStatus usse_exec_sop3(USSEState *st, uint64_t w)
{
    Operand dst = usse_format_c10(st, usse_operand_dst(st, w, true));
    Operand src0 = usse_format_c10(st, usse_decode_src0(w, -1));
    Operand src1 = usse_format_c10(st, usse_operand_src(st, w, 1, true));
    Operand src2 = usse_format_c10(st, usse_operand_src(st, w, 2, true));
    uint32_t c1 = (uint32_t)(BITS(w, 38, 40) | BITS(w, 56, 56) << 3);
    uint32_t c2 = (uint32_t)(BITS(w, 35, 37) | BITS(w, 47, 47) << 3);
    uint32_t form = H1(w, 21) << 1 | H1(w, 10);
    int32_t s0[4], s1[4], s2[4], out[4];

    if (!usse_pred2(st, HI(w, 25, 26))) {
        return USSE_OK;
    }
    if (dst.bank == BANK_BAD || src0.bank == BANK_BAD || src1.bank == BANK_BAD || src2.bank == BANK_BAD) {
        return USSE_ERR_UNSUPPORTED;
    }
    if (!fetch_color(st, src0, 0, s0) || !fetch_color(st, src1, 0, s1) || !fetch_color(st, src2, 0, s2)) {
        return USSE_ERR_REGISTER;
    }
    for (int i = 0; i < 3; i++) {
        int32_t f1 = sop3_factor(c1 & 7, c1 >> 3, s0, s1, s2, i), f2 = sop3_factor(c2 & 7, c2 >> 3, s0, s1, s2, i);

        switch (form) {
        case 0:
        case 1:
            out[i] = sop_apply(H1(w, 20), s1[i], f1, s2[i], f2);
            if (form == 1 && H1(w, 11)) {
                out[i] = -out[i];
            }
            break;
        case 2: {
            int32_t l1 = H1(w, 13) ? s1[i] : 0, l2 = H1(w, 12) ? s2[i] : 0, t = H1(w, 11) ? s0[3] : s0[i];

            l1 = H1(w, 20) ? 255 - l1 : l1;
            l2 = H1(w, 14) ? 255 - l2 : l2;
            out[i] = mul255(l1, 255 - t) + mul255(l2, t);
            break;
        }
        default: {
            uint32_t p = H1(w, 11) | H1(w, 20) << 1;
            int32_t a = p == 2 ? 255 : (p == 3 ? 255 - s1[i] : s1[i]);
            int32_t b = p == 1 ? 255 - s2[i] : s2[i];

            out[i] = mul255(a, f1) + mul255(b, f2);
            break;
        }
        }
    }
    if (form == 0 || form == 2) {
        /* asop: sop3 takes its first alpha factor from the a field, lrp1 from c1 */
        int32_t fa, fb = sop3_factor(c2 & 7, c2 >> 3, s0, s1, s2, 3);
        uint32_t aop = H1(w, 9);

        if (form == 0) {
            static const int32_t idx[4] = { -1, 0, 1, 2 };  /* zero s0a s1a s2a */
            uint32_t sel = HI(w, 12, 13);
            const int32_t *src[3] = { s0, s1, s2 };

            fa = idx[sel] < 0 ? 0 : src[idx[sel]][3];
            fa = H1(w, 14) ? 255 - fa : fa;
        } else {
            fa = sop3_factor(c1 & 7, c1 >> 3, s0, s1, s2, 3);
        }
        if (form == 0 && H1(w, 11)) {
            out[3] = sop_apply(aop, s2[3], fb, s1[3], fa);
        } else {
            out[3] = sop_apply(aop, s1[3], fa, s2[3], fb);
        }
    } else {
        /* alrp: lerp(s0a, A2, A1), the a1 select h13 + complement h9, a2 h12 + complement h14 */
        int32_t t1 = H1(w, 13) ? s1[3] : 0, t2 = H1(w, 12) ? s2[3] : 0;

        t1 = H1(w, 9) ? 255 - t1 : t1;
        t2 = H1(w, 14) ? 255 - t2 : t2;
        out[3] = mul255(s0[3], t2) + mul255(255 - s0[3], t1);
    }
    return store_color(st, dst, 0, out, 0xf) ? USSE_OK : USSE_ERR_REGISTER;
}

/* an ima8 / fpma source: an immediate is one integer for all four channels, a register reads as fetch_color */
static bool fetch_ima8(USSEState *st, Operand op, int32_t offset, int32_t c[4])
{
    if (op.bank == BANK_IMM) {
        for (int i = 0; i < 4; i++) {
            c[i] = (int32_t)op.num;
        }
        return true;
    }
    return fetch_color(st, op, offset, c);
}

/*
 * the driver's assembler only emits ima8 as `x, #1, y` with every select and complement zero, where c0 * c1 + c2
 * and fpma's c1 * c2 + c0 agree. any other ima8 depends on an order nothing on the guest has shown, so the first
 * one is reported (once per process, render bands run on several threads)
 */
static void note_unverified_ima8(uint64_t w, Operand src1)
{
    static int reported;
    const uint64_t selects = 0x3ull << 52 | 1ull << 42 | 1ull << 37 | 1ull << 56 | 1ull << 36 | 1ull << 47 |
                             1ull << 41 | 1ull << 38 | 1ull << 39 | 1ull << 40;

    if ((src1.bank == BANK_IMM && src1.num == 1 && !(w & selects)) ||
        __atomic_exchange_n(&reported, 1, __ATOMIC_RELAXED)) {
        return;
    }
    fprintf(stderr, "sgx usse: ima8 %016llx is not the assembler's add / sub form, its operand order is "
            "unverified (docs/sgx535.md, ima8)\n", (unsigned long long)w);
}

/*
 * hw 13 ima8 and hw 19 fpma: rgb = c0 * c1 + c2 per channel, alpha = a0 * s1a + s2a (fpma: c1 * c2 + c0,
 * see below). selects: c0 h20-21 (s0 s1 s0a s1a) + complement h10, c1 h5 (s1 / s1a) + h24, c2 h4 (s2 / s2a)
 * + h15, a0 h9 (s0a / s1a) + h6, h7 / h8 complement s1a / s2a in the alpha term, h3 negates src0.
 *
 * ima8 multiplies plain integers where fpma's product is fixed point (/ 255): the driver's own assembler
 * (_UseAssembleInstruction, useasm ops 0xeb 0xec 0xf5 0xf6) lowers a per channel 8 bit add to
 * `ima8 d, a, #1, b [c0=s0 c1=s1 c2=s2 a0=s0a]` and a subtract to `ima8 d, -b, #1, a`, with h11 for the
 * saturating pair. that is only a + b when `a * #1` is a and the immediate reaches every channel
 */
USSEStatus usse_exec_ima8(USSEState *st, uint64_t w)
{
    Operand dst = usse_format_c10(st, usse_operand_dst(st, w, true));
    Operand src0 = usse_format_c10(st, usse_decode_src0(w, -1));
    Operand src1 = usse_format_c10(st, usse_operand_src(st, w, 1, true));
    Operand src2 = usse_format_c10(st, usse_operand_src(st, w, 2, true));
    Repeat rep = { .count = HI(w, 12, 14) + 1, .mask = 0xffff, .moe = true };

    /*
     * the 535's fpma multiplies c1 by c2 and adds c0 (alpha: s1a * s2a + a0), with the select fields of the
     * driver's own encoder (_UseAssembleInstruction). glprobe cases 35 and 41: `t * 0.5 + c` is
     * `fpma o0, i1(c), i0(t), i2(0.5)` with every select zero, `t * 0.5 + c.aaaa` sets c0 = s0a (h21) on c, and
     * `t * 0.5 + (1.0 - c)` sets the c0 and a0 complements (h10, h6). no 535 compiler path creates an ima8
     * (_GetLiveChansInIMA8Arg has no caller), so its c0 * c1 + c2 order follows the assembler's src0 * src1 + src2
     * operand roles, as ima16's a * 1 + b does
     */
    bool fpma = HI(w, 27, 31) == 0x19;

    if (!usse_pred2(st, HI(w, 25, 26))) {
        return USSE_OK;
    }
    if (dst.bank == BANK_BAD || src0.bank == BANK_BAD || src1.bank == BANK_BAD || src2.bank == BANK_BAD) {
        return USSE_ERR_UNSUPPORTED;
    }
    if (!fpma) {
        note_unverified_ima8(w, src1);
    }
    for (uint32_t n = 0; n < rep.count; n++) {
        int32_t s0[4], s1[4], s2[4], out[4];

        if (!fetch_ima8(st, src0, usse_repeat_offset(st, &rep, 1, n), s0) ||
            !fetch_ima8(st, src1, usse_repeat_offset(st, &rep, 2, n), s1) ||
            !fetch_ima8(st, src2, usse_repeat_offset(st, &rep, 3, n), s2)) {
            return USSE_ERR_REGISTER;
        }
        if (H1(w, 3)) {
            for (int i = 0; i < 4; i++) {
                s0[i] = -s0[i];
            }
        }
        for (int i = 0; i < 3; i++) {
            const int32_t c0s[4] = { s0[i], s1[i], s0[3], s1[3] };
            int32_t c0 = c0s[HI(w, 20, 21)], c1 = H1(w, 5) ? s1[3] : s1[i], c2 = H1(w, 4) ? s2[3] : s2[i];

            c0 = H1(w, 10) ? 255 - c0 : c0;
            c1 = H1(w, 24) ? 255 - c1 : c1;
            c2 = H1(w, 15) ? 255 - c2 : c2;
            out[i] = fpma ? mul255(c1, c2) + c0 : c0 * c1 + c2;
        }
        {
            int32_t a0 = H1(w, 9) ? s1[3] : s0[3], a1 = s1[3], a2 = s2[3];

            a0 = H1(w, 6) ? 255 - a0 : a0;
            a1 = H1(w, 7) ? 255 - a1 : a1;
            a2 = H1(w, 8) ? 255 - a2 : a2;
            out[3] = fpma ? mul255(a1, a2) + a0 : a0 * a1 + a2;
        }
        if (!H1(w, 11) && !dst.c10) {
            /* without sat a u8 result wraps instead of clamping (a reading of the field name) */
            for (int i = 0; i < 4; i++) {
                out[i] &= 0xff;
            }
        }
        if (!store_color(st, dst, usse_repeat_offset(st, &rep, 0, n), out, 0xf)) {
            return USSE_ERR_REGISTER;
        }
    }
    return USSE_OK;
}

/* a 16 bit or 8 bit integer source of ima16: f 0 16 bit, 1 u8, 2 s8, 3 o8; hi picks the high byte */
static int32_t ima16_value(uint32_t v, uint32_t fmt, bool hi, bool sgn, bool imm)
{
    uint32_t byte = hi ? v >> 8 & 0xff : v & 0xff;

    if (imm) {
        return fmt == 1 ? (int32_t)(v & 0x7f) : sign_extend_bits(v & 0x7f, 7);
    }
    switch (fmt) {
    case 0:
        return sgn ? (int16_t)v : (int32_t)(v & 0xffff);
    case 1:
        return (int32_t)byte;
    case 2:
        return (int8_t)byte;
    default:
        return (int32_t)byte - 128;
    }
}

/* hw 14: ima16, dst = src0 * src1 + src2 in 16 bits */
USSEStatus usse_exec_ima16(USSEState *st, uint64_t w)
{
    Operand dst = usse_operand_dst(st, w, true), src0 = usse_decode_src0(w, -1);
    Operand src1 = usse_operand_src(st, w, 1, true), src2 = usse_operand_src(st, w, 2, true);
    bool sgn = H1(w, 11), sat = H1(w, 10);
    Repeat rep = { .count = HI(w, 12, 14) + 1, .mask = 0xffff, .moe = true };

    if (st->usse2 && (H1(w, 24) || HI(w, 3, 4))) {
        return USSE_ERR_UNSUPPORTED;  /* usse2's absolute value and or shift forms */
    }
    if (!usse_pred2(st, HI(w, 25, 26))) {
        return USSE_OK;
    }
    if (dst.bank == BANK_BAD || src1.bank == BANK_BAD || src2.bank == BANK_BAD) {
        return USSE_ERR_UNSUPPORTED;
    }
    for (uint32_t n = 0; n < rep.count; n++) {
        uint32_t a, b, c;
        int32_t r;

        if (!usse_read(st, src0, usse_repeat_offset(st, &rep, 1, n), &a) ||
            !usse_read(st, src1, usse_repeat_offset(st, &rep, 2, n), &b) ||
            !usse_read(st, src2, usse_repeat_offset(st, &rep, 3, n), &c)) {
            return USSE_ERR_REGISTER;
        }
        int32_t x = sgn ? (int16_t)a : (int32_t)(a & 0xffff);
        int32_t y = ima16_value(b, HI(w, 6, 7), H1(w, 20), sgn, src1.bank == BANK_IMM);
        int32_t z = ima16_value(c, HI(w, 8, 9), H1(w, 5), sgn, src2.bank == BANK_IMM);

        r = x * y + (H1(w, 21) ? -z : z);
        if (sat) {
            r = sgn ? clampi(r, -32768, 32767) : clampi(r, 0, 65535);
        }
        r = sgn ? (int16_t)r : (int32_t)(r & 0xffff);
        if (!usse_write(st, dst, usse_repeat_offset(st, &rep, 0, n), (uint32_t)r)) {
            return USSE_ERR_REGISTER;
        }
    }
    return USSE_OK;
}

/* hw 15: imae, dst = src0 * src1 + src2 with 16 bit multiplicands and a 16 or 32 bit addend, carry in and
 * out through an internal register */
USSEStatus usse_exec_imae(USSEState *st, uint64_t w)
{
    Operand dst = usse_operand_dst(st, w, true), src0 = usse_decode_src0(w, -1);
    Operand src1 = usse_operand_src(st, w, 1, true), src2 = usse_operand_src(st, w, 2, true);
    bool sgn = H1(w, 11), sat = H1(w, 10);
    uint32_t t2 = HI(w, 6, 7), ci = INTERNAL_BASE + H1(w, 15);
    Repeat rep = { .count = HI(w, 12, 14) + 1, .mask = 0xffff, .moe = true };

    if (!usse_pred2(st, HI(w, 25, 26))) {
        return USSE_OK;
    }
    if (dst.bank == BANK_BAD || src1.bank == BANK_BAD || src2.bank == BANK_BAD) {
        return USSE_ERR_UNSUPPORTED;
    }
    for (uint32_t n = 0; n < rep.count; n++) {
        uint32_t a, b, c;
        int64_t x, y, z, r;

        if (!usse_read(st, src0, usse_repeat_offset(st, &rep, 1, n), &a) ||
            !usse_read(st, src1, usse_repeat_offset(st, &rep, 2, n), &b) ||
            !usse_read(st, src2, usse_repeat_offset(st, &rep, 3, n), &c)) {
            return USSE_ERR_REGISTER;
        }
        a = H1(w, 24) ? a >> 16 : a & 0xffff;
        x = sgn ? (int16_t)a : (int64_t)a;
        if (src1.bank == BANK_IMM) {
            y = sgn ? sign_extend_bits(b & 0x7f, 7) : (int64_t)(b & 0x7f);
        } else {
            b = H1(w, 21) ? b >> 16 : b & 0xffff;
            y = sgn ? (int16_t)b : (int64_t)b;
        }
        if (src2.bank == BANK_IMM) {
            z = t2 ? sign_extend_bits(c & 0x7f, 7) : (int64_t)(c & 0x7f);
        } else if (t2 == 2) {
            z = sgn ? (int32_t)c : (int64_t)c;
        } else {
            c = H1(w, 20) ? c >> 16 : c & 0xffff;
            z = t2 == 1 ? (int16_t)c : (int64_t)c;
        }
        r = x * y + z + (H1(w, 9) ? (st->r[ci] & 1) : 0);
        if (H1(w, 8)) {
            st->r[ci] = (uint32_t)((uint64_t)r >> 32 & 1);
        }
        if (sat) {
            r = sgn ? (r < INT32_MIN ? INT32_MIN : (r > INT32_MAX ? INT32_MAX : r))
                    : (r < 0 ? 0 : (r > UINT32_MAX ? UINT32_MAX : r));
        }
        if (!usse_write(st, dst, usse_repeat_offset(st, &rep, 0, n), (uint32_t)r)) {
            return USSE_ERR_REGISTER;
        }
    }
    return USSE_OK;
}

/* hw 18: dot3 / dot4, the lowp dot product: sum of s1 * s2 over three or four channels, scaled by cs (x1 to
 * x8), into every channel; the alpha term of the coissued forms is a1 * s1a + a2 * s2a */
USSEStatus usse_exec_dot(USSEState *st, uint64_t w)
{
    Operand dst = usse_format_c10(st, usse_operand_dst(st, w, true));
    Operand src1 = usse_format_c10(st, usse_operand_src(st, w, 1, true));
    Operand src2 = usse_format_c10(st, usse_operand_src(st, w, 2, true));
    bool dot4 = H1(w, 24);
    uint32_t a1 = HI(w, 20, 21), a2 = HI(w, 9, 10);
    Repeat rep = { .count = HI(w, 12, 14) + 1, .mask = 0xffff, .moe = true };

    if (!usse_pred2(st, HI(w, 25, 26))) {
        return USSE_OK;
    }
    if (dst.bank == BANK_BAD || src1.bank == BANK_BAD || src2.bank == BANK_BAD) {
        return USSE_ERR_UNSUPPORTED;
    }
    for (uint32_t n = 0; n < rep.count; n++) {
        int32_t s1[4], s2[4], out[4], d = 0;

        if (!fetch_color(st, src1, usse_repeat_offset(st, &rep, 2, n), s1) ||
            !fetch_color(st, src2, usse_repeat_offset(st, &rep, 3, n), s2)) {
            return USSE_ERR_REGISTER;
        }
        for (int i = 0; i < (dot4 ? 4 : 3); i++) {
            int32_t x = H1(w, 11) ? 255 - s1[i] : s1[i], y = H1(w, 15) ? 255 - s2[i] : s2[i];

            d += mul255(x, y);
        }
        d <<= HI(w, 7, 8);
        for (int i = 0; i < 3; i++) {
            out[i] = d;
        }
        if (dot4 || (a1 == 0 && a2 == 3)) {
            out[3] = d;  /* the compiler's dot with no alpha op (a1=zero a2=x3) */
        } else {
            const int32_t sel[3] = { 0, s1[3], s2[3] };
            int32_t f1 = a1 == 3 ? d : sel[a1], f2 = a2 == 3 ? d : sel[a2];

            out[3] = mul255(s1[3], f1) + mul255(s2[3], f2);
        }
        if (!store_color(st, dst, usse_repeat_offset(st, &rep, 0, n), out, 0xf)) {
            return USSE_ERR_REGISTER;
        }
    }
    return USSE_OK;
}

/* hw 1a ima32: dst = low 32 bits of src0 * src1 + src2; the high word optionally into i0-i2 */
USSEStatus usse_exec_ima32(USSEState *st, uint64_t w)
{
    Operand dst = usse_operand_dst(st, w, true), src0 = usse_decode_src0(w, 15);
    Operand src1 = usse_operand_src(st, w, 1, true), src2 = usse_operand_src(st, w, 2, true);
    bool sgn = H1(w, 9);
    uint32_t hi = HI(w, 4, 6), cin = HI(w, 10, 11);
    Repeat rep = { .count = HI(w, 12, 14) + 1, .mask = 0xffff, .moe = true };

    if (H1(w, 20) || (st->usse2 && H1(w, 21))) {
        return USSE_ERR_UNSUPPORTED;  /* op1adrc: not emitted for this family, operation unknown */
    }
    if (!(st->usse2 ? usse_pred3(st, HI(w, 24, 26)) : usse_pred2(st, HI(w, 25, 26)))) {
        return USSE_OK;
    }
    if (dst.bank == BANK_BAD || src1.bank == BANK_BAD || src2.bank == BANK_BAD) {
        return USSE_ERR_UNSUPPORTED;
    }
    for (uint32_t n = 0; n < rep.count; n++) {
        uint32_t a, b, c;

        if (!usse_read(st, src0, usse_repeat_offset(st, &rep, 1, n), &a) ||
            !usse_read(st, src1, usse_repeat_offset(st, &rep, 2, n), &b) ||
            !usse_read(st, src2, usse_repeat_offset(st, &rep, 3, n), &c)) {
            return USSE_ERR_REGISTER;
        }
        if (src1.bank == BANK_IMM && sgn) {
            b = (uint32_t)sign_extend_bits(b & 0x7f, 7);
        }
        if (src2.bank == BANK_IMM && sgn) {
            c = (uint32_t)sign_extend_bits(c & 0x7f, 7);
        }
        __int128 prod = sgn ? (__int128)(int32_t)a * (int32_t)b : (__int128)((uint64_t)a * b);

        prod = H1(w, 8) ? -prod : prod;
        __int128 sum = prod + (H1(w, 7) ? -(__int128)(sgn ? (int64_t)(int32_t)c : (int64_t)c)
                                        : (__int128)(sgn ? (int64_t)(int32_t)c : (int64_t)c));

        if (cin) {
            sum += st->r[INTERNAL_BASE + cin - 1] & 1;
        }
        if (hi >= 4 && hi <= 6) {
            st->r[INTERNAL_BASE + hi - 4] = (uint32_t)((uint64_t)prod >> 32);
        }
        if (!usse_write(st, dst, usse_repeat_offset(st, &rep, 0, n), (uint32_t)sum)) {
            return USSE_ERR_REGISTER;
        }
    }
    return USSE_OK;
}

/* an efo source modifier: 1 negates (glprobe case 45); 2 and 3 follow the other usse modifiers, abs and -abs */
static float efo_modify(float v, uint32_t mod)
{
    float m = mod & 2 ? fabsf(v) : v;

    return mod & 1 ? -m : m;
}

/*
 * hw 07: efo. the multiplier and adder buses are numbered s0, s1, s2 in the sgx545 reference, but the 535's
 * vertex programs only compute a sane clip w when the shared multiplicand (the vertex component, text
 * operand src0) is bus s2 and the matrix entries are s0 and s1 (text src1 and src2): the reference itself
 * says earlier cores encode efo differently. so do the source modifiers: the 535 has no bank extensions and
 * keeps one 2 bit modifier per text operand in h7-8 (src0), h5-6 (src1) and h3-4 (src2), where the 545 has
 * negate bits h5 h4 h3 and extensions h6 h7. glprobe case 45's fog, (end - w) * scale, is the 535 form with
 * h7 set. a0rneg negates the adder's right input
 */
USSEStatus usse_exec_efo(USSEState *st, uint64_t w)
{
    Operand dst = usse_decode_dst(w, false);
    Operand t0 = usse_decode_src0(w, -1);
    Operand t1 = usse_decode_src(w, 1, false);
    Operand t2 = usse_decode_src(w, 2, false);
    uint32_t d_sel = HI(w, 20, 21), i_sel = HI(w, 18, 19), a_sel = HI(w, 16, 17), m_sel = HI(w, 14, 15);
    bool wi0 = H1(w, 10), wi1 = H1(w, 9), rneg = H1(w, 26);
    Repeat rep = { .count = HI(w, 12, 13) + 1, .mask = 0xffff, .moe = true };

    if (!usse_pred2(st, HI(w, 24, 25))) {
        return USSE_OK;
    }
    if (st->fc_efo_f16) {
        dst = usse_format_f16(dst);
        t0 = usse_format_f16(t0);
        t1 = usse_format_f16(t1);
        t2 = usse_format_f16(t2);
    }
    if (dst.bank == BANK_BAD || t1.bank == BANK_BAD || t2.bank == BANK_BAD) {
        return USSE_ERR_UNSUPPORTED;
    }
    for (uint32_t n = 0; n < rep.count; n++) {
        float s0, s1, s2, i0, i1, m0, m1, a0, a1, dv;

        if (!usse_read_float(st, t0, usse_repeat_offset(st, &rep, 1, n), &s2) ||
            !usse_read_float(st, t1, usse_repeat_offset(st, &rep, 2, n), &s0) ||
            !usse_read_float(st, t2, usse_repeat_offset(st, &rep, 3, n), &s1)) {
            return USSE_ERR_REGISTER;
        }
        s2 = efo_modify(s2, HI(w, 7, 8));
        s0 = efo_modify(s0, HI(w, 5, 6));
        s1 = efo_modify(s1, HI(w, 3, 4));
        i0 = read_f32(st->r[INTERNAL_BASE]);
        i1 = read_f32(st->r[INTERNAL_BASE + 1]);

        switch (m_sel) {
        case 0:
            m0 = s0 * s2;
            m1 = s1 * s2;
            break;
        case 1:
            m0 = s2 * s1;
            m1 = s2 * s2;
            break;
        case 2:
            m0 = s1 * s0;
            m1 = s2 * s2;
            break;
        default:
            m0 = s1 * i0;
            m1 = s2 * i1;
            break;
        }
        switch (a_sel) {
        case 0:
            a0 = m0 + (rneg ? -m1 : m1);
            a1 = i1 + i0;
            break;
        case 1:
            a0 = m0 + (rneg ? -s0 : s0);
            a1 = i1 + i0;
            break;
        case 2:
            a0 = m0 + (rneg ? -i0 : i0);
            a1 = i1 + m1;
            break;
        default:
            a0 = s0 + (rneg ? -s2 : s2);
            a1 = s1 + s2;
            break;
        }
        switch (d_sel) {
        case 0:
            dv = i0;
            break;
        case 1:
            dv = i1;
            break;
        case 2:
            dv = a0;
            break;
        default:
            dv = a1;
            break;
        }
        if (!usse_write(st, dst, usse_repeat_offset(st, &rep, 0, n), write_f32(dv))) {
            return USSE_ERR_REGISTER;
        }
        switch (i_sel) {
        case 0:
            i0 = a0;
            i1 = a1;
            break;
        case 1:
            i0 = a1;
            i1 = a0;
            break;
        case 2:
            i0 = m0;
            i1 = m1;
            break;
        default:
            i0 = a0;
            i1 = m1;
            break;
        }
        if (wi0) {
            st->r[INTERNAL_BASE] = write_f32(i0);
        }
        if (wi1) {
            st->r[INTERNAL_BASE + 1] = write_f32(i1);
        }
    }
    return USSE_OK;
}
