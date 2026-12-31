/*
 * usse2 operands: decoding, register access and constants, see usse2-internal.h
 */
#include "usse2-internal.h"

/* the 64 bit hardware constants as two halves, from vita3k's usse_constant_table.h (reversed by motoharu). a
 * f32 operand reads y from the high half and every other channel from the low one, a f16 operand the four halves */
static const uint32_t constant_lo[64] = {
    0x00000000, 0x00000000, 0x3f800000, 0x3f800000, 0x40000000, 0x41000000, 0x42000000, 0x43000000,
    0x44000000, 0x45000000, 0x46000000, 0x47000000, 0x3f000000, 0x3e000000, 0x3d000000, 0x3c000000,
    0x3b000000, 0x3a000000, 0x39000000, 0x38000000, 0x402df854, 0x3fb504f3, 0x40490fdb, 0x3f490fdb,
    0x40c90fdb, 0x41c90fdb, 0x37800000, 0x37800080, 0x35d00d01, 0x39888889, 0x3caaaaab, 0x3f000000,
    0x00000000, 0x00000000, 0x3c003c00, 0x44004000, 0x54005000, 0x64006000, 0x74007000, 0x34003800,
    0x24002800, 0x14001800, 0x04000800, 0x35e2416f, 0x39a83da8, 0x3e484248, 0x4a484648, 0x00000000,
    0x00000000, 0x30002555, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000,
    0xffffffff, 0xffffffff, 0xffffffff, 0xffffffff, 0x7fff7fff, 0x7fff7fff, 0x7fff7fff, 0x7fff7fff,
};
static const uint32_t constant_hi[64] = {
    0x00000000, 0x3f800000, 0x00000000, 0x3f800000, 0x40800000, 0x41800000, 0x42800000, 0x43800000,
    0x44800000, 0x45800000, 0x46800000, 0x47800000, 0x3e800000, 0x3d800000, 0x3c800000, 0x3b800000,
    0x3a800000, 0x39800000, 0x38800000, 0x37800000, 0x3ebc5ab2, 0x3f3504f3, 0x3fc90fdb, 0x3ec90fdb,
    0x41490fdb, 0x00000000, 0x38000000, 0x38000100, 0x37b60b61, 0x3b2aaaab, 0x3e000000, 0x3f800000,
    0x3c000000, 0x00000000, 0x3c003c00, 0x4c004800, 0x5c005800, 0x6c006800, 0x00007800, 0x2c003000,
    0x1c002000, 0x0c001000, 0x00000000, 0x00000000, 0x00000000, 0x36483a48, 0x00004e48, 0x00000000,
    0x19550c44, 0x3c003800,
};

uint32_t usse2_constant(uint32_t n)
{
    return constant_lo[n & 63];
}

Swizzle usse2_swizzle4(uint32_t sel, bool ext)
{
    static const Swizzle table[2][16] = {
        { SWZ(X, X, X, X), SWZ(Y, Y, Y, Y), SWZ(Z, Z, Z, Z), SWZ(W, W, W, W), SWZ(X, Y, Z, W), SWZ(Y, Z, W, W),
          SWZ(X, Y, Z, Z), SWZ(X, X, Y, Z), SWZ(X, Y, X, Y), SWZ(X, Y, W, Z), SWZ(Z, X, Y, W), SWZ(Z, W, Z, W),
          SWZ(Y, Z, X, Z), SWZ(X, X, Y, Y), SWZ(X, Z, W, W), SWZ(X, Y, Z, 1) },
        { SWZ(Y, Z, X, W), SWZ(Z, W, X, Y), SWZ(X, Z, W, Y), SWZ(Y, Y, W, W), SWZ(W, Y, Z, W), SWZ(W, Z, W, Z),
          SWZ(X, Y, Z, X), SWZ(Z, Z, W, W), SWZ(X, W, Z, X), SWZ(Y, Y, Y, X), SWZ(Y, Y, Y, Z), SWZ(X, Z, Y, W),
          SWZ(X, X, X, Y), SWZ(Z, Y, X, W), SWZ(Y, Y, Z, Z), SWZ(Z, Z, Z, Y) },
    };

    return table[ext][sel & 15];
}

/* the w of a three component swizzle is never read */
Swizzle usse2_swizzle3(uint32_t sel, bool ext)
{
    static const Swizzle table[2][16] = {
        { SWZ(X, X, X, X), SWZ(Y, Y, Y, X), SWZ(Z, Z, Z, X), SWZ(W, W, W, X), SWZ(X, Y, Z, X), SWZ(Y, Z, W, X),
          SWZ(X, X, Y, X), SWZ(X, Y, X, X), SWZ(Y, Y, X, X), SWZ(Y, Y, Z, X), SWZ(Z, X, Y, X), SWZ(X, Z, Y, X),
          SWZ(Y, Z, X, X), SWZ(Z, Y, X, X), SWZ(Z, Z, Y, X), SWZ(X, Y, 1, X) },
        { SWZ(X, Y, Y, X), SWZ(Y, X, Y, X), SWZ(X, X, Z, X), SWZ(Y, X, X, X), SWZ(X, Y, 0, X), SWZ(X, 1, 0, X),
          SWZ(0, 0, 0, X), SWZ(1, 1, 1, X), SWZ(H, H, H, X), SWZ(2, 2, 2, X), SWZ(X, 0, 0, X),
          SWZ_BAD, SWZ_BAD, SWZ_BAD, SWZ_BAD, SWZ_BAD },
    };

    return table[ext][sel & 15];
}

static VecOperand vec_operand(Bank bank, uint32_t idx, uint32_t num, bool doubled, uint32_t bits, VecFormat fmt)
{
    VecOperand op = { .bank = bank, .fmt = fmt, .swz = SWZ_XYZW };

    if (bank == BANK_C) {
        op.bank = num & 0x40 ? BANK_G : BANK_C;
        op.num = num & 0x3f;
        return op;
    }
    if (bank == BANK_IMM || bank == BANK_IDX || bank == BANK_BAD) {
        op.num = num;
        return op;
    }
    num = doubled ? num << 1 : num;
    if (idx) {
        static const Bank banks[4] = { BANK_R, BANK_O, BANK_PA, BANK_SA };

        if (bits != 7) {
            op.bank = BANK_BAD;  /* only the 7 bit layout of an indexed number is known */
            return op;
        }
        op.bank = banks[num >> 5 & 3];
        op.num = num & 0x1f;
        op.idx = (uint8_t)idx;
        return op;
    }
    if (bank == BANK_R) {
        uint32_t first = (1u << bits) - (doubled ? 8 : 4);

        /* the top temporaries are the internal registers */
        if (num >= first) {
            op.internal = true;
            op.num = doubled ? (num - first) >> 1 : num - first;
            return op;
        }
    }
    op.num = num;
    return op;
}

VecOperand usse2_dst(uint32_t num, uint32_t bank, bool ext, bool doubled, uint32_t bits, VecFormat fmt)
{
    static const Bank banks[8] = { BANK_R, BANK_O, BANK_PA, BANK_R, BANK_SA, BANK_C, BANK_IDX, BANK_R };
    uint32_t sel = bank | (uint32_t)ext << 2;

    return vec_operand(banks[sel], sel == 3 ? 1 : (sel == 7 ? 2 : 0), num, doubled, bits, fmt);
}

VecOperand usse2_src0(uint32_t num, uint32_t bank, bool ext, bool doubled, uint32_t bits, VecFormat fmt)
{
    static const Bank banks[4] = { BANK_R, BANK_PA, BANK_O, BANK_SA };

    return vec_operand(banks[bank | (uint32_t)ext << 1], 0, num, doubled, bits, fmt);
}

VecOperand usse2_src12(uint32_t num, uint32_t bank, bool ext, bool doubled, uint32_t bits, VecFormat fmt)
{
    static const Bank banks[8] = { BANK_R, BANK_O, BANK_PA, BANK_SA, BANK_R, BANK_C, BANK_IMM, BANK_R };
    uint32_t sel = bank | (uint32_t)ext << 2;

    return vec_operand(banks[sel], sel == 4 ? 1 : (sel == 7 ? 2 : 0), num, doubled, bits, fmt);
}

VecOperand usse2_internal(uint32_t n)
{
    return (VecOperand){ .bank = BANK_R, .internal = true, .num = n, .fmt = VF_F32, .swz = SWZ_XYZW };
}

/* the same operands for the classes shared with usse, whose fields are 7 bits and never doubled: an internal
 * register is r124 to r127 there, its first 32 bits */
static Operand scalar_operand(VecOperand v)
{
    Operand op = { .bank = v.bank, .num = v.internal ? INTERNAL_BASE + v.num : v.num, .idx = v.idx };

    if (v.bank == BANK_IDX) {
        op.num = v.num - 1;
        op.bank = v.num >= 1 && v.num <= 2 ? BANK_IDX : BANK_BAD;
    }
    return op;
}

Operand usse_operand_dst(const USSEState *st, uint64_t w, bool ext_allowed)
{
    if (!st->usse2) {
        return usse_decode_dst(w, ext_allowed);
    }
    return scalar_operand(usse2_dst(LO(w, 21, 27), HI(w, 0, 1), ext_allowed && H1(w, 19), false, 7, VF_F32));
}

Operand usse_operand_src(const USSEState *st, uint64_t w, int slot, bool ext_allowed)
{
    if (!st->usse2) {
        return usse_decode_src(w, slot, ext_allowed);
    }
    if (slot == 1) {
        return scalar_operand(usse2_src12(LO(w, 7, 13), LO(w, 30, 31), ext_allowed && H1(w, 17), false, 7, VF_F32));
    }
    return scalar_operand(usse2_src12(LO(w, 0, 6), LO(w, 28, 29), ext_allowed && H1(w, 16), false, 7, VF_F32));
}

bool usse2_pred_vec(const USSEState *st, uint32_t sel, bool *run)
{
    if (sel == 7) {
        return false;
    }
    *run = !sel || (sel <= 3 ? st->p[sel - 1] : !st->p[sel - 4]);
    return true;
}

int32_t usse2_repeat_offset(const USSEState *st, const VecOperand *op, int slot, uint32_t n, int32_t mult)
{
    static const Repeat moe = { .moe = true };

    if (op->bank > BANK_SA) {
        return 0;
    }
    return usse_repeat_offset(st, &moe, slot, n) * (op->internal ? 1 : mult);
}

/* the register and bit position of a channel: 16 bit formats hold two to a register, bytes four, and c10 three
 * with the fourth across the end of the register, see split_alpha */
static void channel_place(VecFormat fmt, uint32_t chan, uint32_t *reg, uint32_t *shift, uint32_t *width)
{
    switch (fmt) {
    case VF_U8:
    case VF_S8:
    case VF_O8:
        *reg = 0;
        *shift = 8 * chan;
        *width = 8;
        break;
    case VF_U16:
    case VF_S16:
    case VF_F16:
        *reg = chan >> 1;
        *shift = 16 * (chan & 1);
        *width = 16;
        break;
    case VF_C10:
        *reg = 0;
        *shift = 10 * chan;
        *width = 10;
        break;
    default:
        *reg = chan;
        *shift = 0;
        *width = 32;
        break;
    }
}

/* where a channel of an internal register lives. they are 128 bits wide: floats and 16 bit values take 32 bits
 * a channel there, bytes and c10 stay packed in the first 32 bits, which is what the colour classes read */
static uint32_t *internal_word(USSEState *st, uint32_t n, uint32_t word)
{
    return word ? &st->internal_hi[n][word - 1] : &st->r[INTERNAL_BASE + n];
}

static bool packed_internal(VecFormat fmt)
{
    return fmt <= VF_O8 || fmt == VF_C10;
}

/* the alpha of a c10 vector is bits 30-39 of its register pair. internal registers keep it apart */
static bool split_alpha(const VecOperand *op, uint32_t chan)
{
    return op->fmt == VF_C10 && chan == CH_W && !op->internal;
}

static uint32_t *reg_word(USSEState *st, const VecOperand *op, int32_t offset, uint32_t word)
{
    int64_t n = (int64_t)op->num + offset;
    uint32_t *file;

    if (op->internal) {
        return n < 0 || n > 3 || word > 3 ? NULL : internal_word(st, (uint32_t)n, word);
    }
    switch (op->bank) {
    case BANK_R:
        file = st->r;
        break;
    case BANK_O:
        file = st->o;
        break;
    case BANK_PA:
        file = st->pa;
        break;
    case BANK_SA:
        file = st->sa;
        break;
    default:
        return NULL;
    }
    n += word + (op->idx ? 2 * (int64_t)st->idx[op->idx - 1] : 0);
    /* a temporary vector never runs into the internal registers above it */
    return n < 0 || n >= (op->bank == BANK_R ? INTERNAL_BASE : USSE_REGS) ? NULL : &file[n];
}

bool usse2_read_bits(USSEState *st, const VecOperand *op, int32_t offset, uint32_t chan, uint32_t *out)
{
    uint32_t reg, shift, width;
    const uint32_t *p;

    if (op->bank == BANK_C && op->fmt == VF_F32) {
        *out = chan == CH_Y ? constant_hi[op->num] : constant_lo[op->num];
        return true;
    }
    channel_place(op->fmt, chan, &reg, &shift, &width);
    if (op->bank == BANK_C) {
        *out = (reg ? constant_hi : constant_lo)[op->num] >> shift & ((1u << width) - 1);
        return op->fmt != VF_C10 && op->fmt != VF_O8;
    }
    if (op->bank == BANK_IMM) {
        *out = op->num;
        return op->fmt != VF_F16 && op->fmt != VF_F32 && op->fmt != VF_C10;
    }
    if (op->bank == BANK_IDX) {
        *out = st->idx[op->num == 2];
        return chan == CH_X && op->num >= 1 && op->num <= 2;
    }
    if (op->internal) {
        if (!packed_internal(op->fmt)) {
            p = reg_word(st, op, offset, chan);
            if (p) {
                *out = *p;
            }
            return p != NULL;
        }
        if (op->fmt == VF_C10 && chan == CH_W) {
            if ((int64_t)op->num + offset < 0 || (int64_t)op->num + offset > 3) {
                return false;
            }
            *out = (uint32_t)st->c10_alpha[op->num + (uint32_t)offset] & 0x3ff;
            return true;
        }
    }
    p = reg_word(st, op, offset, reg);
    if (!p) {
        return false;
    }
    if (split_alpha(op, chan)) {
        const uint32_t *next = reg_word(st, op, offset, 1);

        if (!next) {
            return false;
        }
        *out = usse2_c10_alpha_join(*p, *next);
        return true;
    }
    *out = width == 32 ? *p : *p >> shift & ((1u << width) - 1);
    return true;
}

static float channel_value(const VecOperand *op, uint32_t bits)
{
    switch (op->fmt) {
    case VF_U8:
        return (float)(bits & 0xff);
    case VF_S8:
        return (float)(int8_t)bits;
    case VF_O8:
        return (float)(bits & 0xff) - 128.0f;
    case VF_U16:
        return (float)(bits & 0xffff);
    case VF_S16:
        return (float)(int16_t)bits;
    case VF_F16:
        return op->internal ? read_f32(bits) : usse_f16_to_f32((uint16_t)bits);
    case VF_F32:
        return read_f32(bits);
    default:
        return (float)sign_extend_bits(bits, 10) / 255.0f;
    }
}

bool usse2_read(USSEState *st, const VecOperand *op, int32_t offset, uint32_t mask, float out[4])
{
    static const float fixed[4] = { 0.0f, 1.0f, 2.0f, 0.5f };

    for (uint32_t i = 0; i < 4; i++) {
        uint32_t chan = swz_chan(op->swz, i), bits;
        float v;

        if (!(mask >> i & 1)) {
            continue;
        }
        if (chan >= CH_BAD) {
            return false;
        }
        if (chan >= CH_0) {
            v = fixed[chan - CH_0];
        } else if (!usse2_read_bits(st, op, offset, chan, &bits)) {
            return false;
        } else {
            v = channel_value(op, bits);
        }
        v = op->abs ? fabsf(v) : v;
        out[i] = op->neg ? -v : v;
    }
    return true;
}

bool usse2_write_bits(USSEState *st, const VecOperand *op, int32_t offset, uint32_t chan, uint32_t bits)
{
    uint32_t reg, shift, width;
    uint32_t *p;

    if (op->bank == BANK_IDX) {
        if (chan != CH_X || op->num < 1 || op->num > 2) {
            return false;
        }
        st->idx[op->num - 1] = bits;
        return true;
    }
    channel_place(op->fmt, chan, &reg, &shift, &width);
    if (op->internal) {
        if (!packed_internal(op->fmt)) {
            reg = chan;
            shift = 0;
            width = 32;
        } else if (op->fmt == VF_C10 && chan == CH_W) {
            if ((int64_t)op->num + offset < 0 || (int64_t)op->num + offset > 3) {
                return false;
            }
            st->c10_alpha[op->num + (uint32_t)offset] = (int16_t)sign_extend_bits(bits & 0x3ff, 10);
            return true;
        }
    }
    p = reg_word(st, op, offset, reg);
    if (!p) {
        return false;
    }
    if (split_alpha(op, chan)) {
        uint32_t *next = reg_word(st, op, offset, 1);

        if (!next) {
            return false;
        }
        *p = (*p & 0x3fffffffu) | bits << 30;
        *next = (*next & ~0xffu) | (bits >> 2 & 0xff);
        return true;
    }
    if (width == 32) {
        *p = bits;
    } else {
        uint32_t mask = ((1u << width) - 1) << shift;

        *p = (*p & ~mask) | (bits << shift & mask);
    }
    return true;
}

bool usse2_write(USSEState *st, const VecOperand *op, int32_t offset, uint32_t mask, const float v[4])
{
    for (uint32_t i = 0; i < 4; i++) {
        uint32_t bits;

        if (!(mask >> i & 1)) {
            continue;
        }
        if (op->fmt == VF_F16 && !op->internal) {
            bits = usse_f32_to_f16(v[i], true);
        } else if (op->fmt == VF_C10) {
            float c = v[i] * 255.0f;

            /* nan compares false both ways and lands on 0 */
            bits = (uint32_t)(int32_t)(c >= 511.0f ? 511.0f : (c > -512.0f ? nearbyintf(c) :
                                       (c <= -512.0f ? -512.0f : 0.0f))) & 0x3ff;
        } else if (op->fmt == VF_F16 || op->fmt == VF_F32) {
            bits = write_f32(v[i]);
        } else {
            return false;
        }
        if (!usse2_write_bits(st, op, offset, i, bits)) {
            return false;
        }
    }
    return true;
}
