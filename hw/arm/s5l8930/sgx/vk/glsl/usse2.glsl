//@543
/*
 * the vector classes of usse2, the instruction set of the sgx543: a function by function port of usse2-decode.c,
 * usse2-alu.c and usse2-data.c. derivatives and samples are in usse-flow.glsl, next to the quad helpers. the rules
 * of usse-core.glsl hold here too: a precise variable for every float result, one exit for a loop that reaches a
 * register
 */

const uint VF_U8 = 0u, VF_S8 = 1u, VF_O8 = 2u, VF_U16 = 3u, VF_S16 = 4u, VF_F16 = 5u, VF_F32 = 6u, VF_C10 = 7u;

/* a swizzle is four channels of 4 bits, x lowest: 0 to 3 are x to w, 4 to 7 the constants 0, 1, 2, and 0.5 */
const uint SWZ_XYZW = 0x3210u;
const uint CH_BAD = 8u;

struct VecOp {
    uint bank;  /* BANK_R with gpi set names one of the four 128 bit internal registers */
    bool gpi;
    uint idx;   /* 1 or 2 when indexed */
    bool neg;
    bool abs_;
    uint num;
    uint fmt;
    uint swz;
};

/* vmad2: eight for each of its three sources */
const uint USSE2_SWZ_MAD2[24] = uint[24](
    0x0000u, 0x1111u, 0x2222u, 0x3333u, 0x3210u, 0x3021u, 0x3310u, 0x1032u,
    0x0000u, 0x1111u, 0x2222u, 0x3333u, 0x3210u, 0x2110u, 0x3311u, 0x3213u,
    0x0000u, 0x1111u, 0x2222u, 0x3333u, 0x3210u, 0x3320u, 0x2100u, 0x2210u);
/* three component operands, then four component ones, each plain and extended */
const uint USSE2_SWZ_VEC[64] = uint[64](
    0x0000u, 0x0111u, 0x0222u, 0x0333u, 0x0210u, 0x0321u, 0x0100u, 0x0010u,
    0x0011u, 0x0211u, 0x0102u, 0x0120u, 0x0021u, 0x0012u, 0x0122u, 0x0510u,
    0x0110u, 0x0101u, 0x0200u, 0x0001u, 0x0410u, 0x0450u, 0x0444u, 0x0555u,
    0x0777u, 0x0666u, 0x0440u, 0x8888u, 0x8888u, 0x8888u, 0x8888u, 0x8888u,
    0x0000u, 0x1111u, 0x2222u, 0x3333u, 0x3210u, 0x3321u, 0x2210u, 0x2100u,
    0x1010u, 0x2310u, 0x3102u, 0x3232u, 0x2021u, 0x1100u, 0x3320u, 0x5210u,
    0x3021u, 0x1032u, 0x1320u, 0x3311u, 0x3213u, 0x2323u, 0x0210u, 0x3322u,
    0x0230u, 0x0111u, 0x2111u, 0x3120u, 0x1000u, 0x3012u, 0x2211u, 0x1222u);
/* the same for vdual */
const uint USSE2_SWZ_DUAL[64] = uint[64](
    0x0000u, 0x0111u, 0x0222u, 0x0333u, 0x0210u, 0x0321u, 0x0100u, 0x0010u,
    0x0011u, 0x0211u, 0x0102u, 0x0120u, 0x0444u, 0x0777u, 0x0555u, 0x0666u,
    0x0110u, 0x0101u, 0x0200u, 0x0001u, 0x0410u, 0x0450u, 0x0120u, 0x0021u,
    0x0012u, 0x0122u, 0x0510u, 0x8888u, 0x8888u, 0x8888u, 0x8888u, 0x8888u,
    0x0000u, 0x1111u, 0x2222u, 0x3333u, 0x3210u, 0x3321u, 0x2210u, 0x2100u,
    0x1010u, 0x2310u, 0x3102u, 0x3232u, 0x4444u, 0x7777u, 0x5555u, 0x6666u,
    0x3021u, 0x1032u, 0x1320u, 0x3311u, 0x3213u, 0x2323u, 0x0210u, 0x3322u,
    0x0230u, 0x0111u, 0x2111u, 0x3232u, 0x2021u, 0x1100u, 0x3320u, 0x5210u);
/* the operations of vdual: the kind, l4-7 the source count, l8 reads and l9 writes whole vectors */
const uint USSE2_DUAL_OPS[16] = uint[16](
    0x0331u, 0x0122u, 0x0113u, 0x0324u, 0x0325u, 0x0316u, 0x0017u, 0x0018u,
    0x0031u, 0x0025u, 0x0024u, 0x0029u, 0x001au, 0x001bu, 0x0000u, 0x0000u);
/* where the sources of the first operation come from, 4 bits each (USSE2_DS_*), by its source count and the
 * source configuration */
const uint USSE2_DUAL_SRC1[12] = uint[12](
    0x0001u, 0x0002u, 0x0003u, 0x0004u, 0x0031u, 0x0012u, 0x0032u, 0x0000u,
    0x0431u, 0x0412u, 0x0132u, 0x0432u);
/* the same for the second operation, by both source counts */
const uint USSE2_DUAL_SRC2[36] = uint[36](
    0x0002u, 0x0001u, 0x0001u, 0x0001u, 0x0032u, 0x0031u, 0x0012u, 0x0013u,
    0x0432u, 0x0431u, 0x0412u, 0x0312u, 0x0002u, 0x0003u, 0x0001u, 0x0000u,
    0x0042u, 0x0043u, 0x0014u, 0x0000u, 0x0000u, 0x0000u, 0x0000u, 0x0000u,
    0x0002u, 0x0003u, 0x0004u, 0x0001u, 0x0000u, 0x0000u, 0x0000u, 0x0000u,
    0x0000u, 0x0000u, 0x0000u, 0x0000u);

const uint USSE2_DU_MAD = 1u, USSE2_DU_DP = 2u, USSE2_DU_SSQ = 3u, USSE2_DU_MUL = 4u, USSE2_DU_ADD = 5u,
           USSE2_DU_MOV = 6u, USSE2_DU_RSQ = 7u, USSE2_DU_RCP = 8u, USSE2_DU_SUBFLR = 9u, USSE2_DU_EXP = 10u,
           USSE2_DU_LOG = 11u;
const uint USSE2_DS_U = 1u, USSE2_DS_G0 = 2u, USSE2_DS_G1 = 3u, USSE2_DS_G2 = 4u;

uint swz_chan(uint swz, uint i)
{
    return swz >> (4u * i) & 0xfu;
}

uint usse2_swizzle(bool vec4_, uint sel, bool ext)
{
    return USSE2_SWZ_VEC[(vec4_ ? 32u : 0u) + (ext ? 16u : 0u) + (sel & 15u)];
}

VecOp vec_operand(uint bank, uint idx, uint num, bool doubled, uint bits, uint fmt)
{
    VecOp op = VecOp(bank, false, 0u, false, false, num, fmt, SWZ_XYZW);

    if (bank == BANK_C) {
        op.bank = (num & 0x40u) != 0u ? BANK_G : BANK_C;
        op.num = num & 0x3fu;
        return op;
    }
    if (bank == BANK_IMM || bank == BANK_IDX || bank == BANK_BAD) {
        return op;
    }
    if (doubled) {
        num <<= 1;
    }
    op.num = num;
    if (idx != 0u) {
        if (bits != 7u) {
            op.bank = BANK_BAD;  /* only the 7 bit layout of an indexed number is known */
            return op;
        }
        op.bank = num >> 5 & 3u;
        op.num = num & 0x1fu;
        op.idx = idx;
        return op;
    }
    if (bank == BANK_R) {
        uint first = (1u << bits) - (doubled ? 8u : 4u);

        /* the top temporaries are the internal registers */
        if (num >= first) {
            op.gpi = true;
            op.num = doubled ? (num - first) >> 1 : num - first;
        }
    }
    return op;
}

VecOp usse2_dst(uint num, uint bank, bool ext, bool doubled, uint bits, uint fmt)
{
    const uint banks[8] = uint[8](BANK_R, BANK_O, BANK_PA, BANK_R, BANK_SA, BANK_C, BANK_IDX, BANK_R);
    uint sel = bank | (ext ? 4u : 0u);

    return vec_operand(banks[sel], sel == 3u ? 1u : (sel == 7u ? 2u : 0u), num, doubled, bits, fmt);
}

VecOp usse2_src0(uint num, uint bank, bool ext, bool doubled, uint bits, uint fmt)
{
    const uint banks[4] = uint[4](BANK_R, BANK_PA, BANK_O, BANK_SA);

    return vec_operand(banks[bank | (ext ? 2u : 0u)], 0u, num, doubled, bits, fmt);
}

VecOp usse2_src12(uint num, uint bank, bool ext, bool doubled, uint bits, uint fmt)
{
    const uint banks[8] = uint[8](BANK_R, BANK_O, BANK_PA, BANK_SA, BANK_R, BANK_C, BANK_IMM, BANK_R);
    uint sel = bank | (ext ? 4u : 0u);

    return vec_operand(banks[sel], sel == 4u ? 1u : (sel == 7u ? 2u : 0u), num, doubled, bits, fmt);
}

VecOp usse2_internal(uint n)
{
    return VecOp(BANK_R, true, 0u, false, false, n, VF_F32, SWZ_XYZW);
}

/* false for the per channel form, which is not modelled */
bool usse2_pred_vec(uint sel, out bool run)
{
    run = false;
    if (sel == 7u) {
        return false;
    }
    run = sel == 0u || (sel <= 3u ? usse_p[(sel - 1u) & 3u] : !usse_p[(sel - 4u) & 3u]);
    return true;
}

/* the repeat offset of a slot whose registers step in units of mult (constants and immediates stay put) */
int usse2_repeat_offset(VecOp op, int slot, uint n, int mult)
{
    if (op.bank > BANK_SA) {
        return 0;
    }
    return usse_repeat_offset(Repeat(0u, 0u, true, int[4](0, 0, 0, 0)), slot, n) * (op.gpi ? 1 : mult);
}

/* the register, bit position and width of a channel: 16 bit formats hold two to a register, bytes four, and c10
 * three with the fourth across the end of the register, see split_alpha */
uvec3 channel_place(uint fmt, uint chan)
{
    switch (fmt) {
    case VF_U8: case VF_S8: case VF_O8:
        return uvec3(0u, 8u * chan, 8u);
    case VF_U16: case VF_S16: case VF_F16:
        return uvec3(chan >> 1, 16u * (chan & 1u), 16u);
    case VF_C10:
        return uvec3(0u, 10u * chan, 10u);
    default:
        return uvec3(chan, 0u, 32u);
    }
}

/* floats and 16 bit values take 32 bits a channel in an internal register, bytes and c10 stay packed */
bool packed_internal(uint fmt)
{
    return fmt <= VF_O8 || fmt == VF_C10;
}

/* the alpha of a c10 vector is bits 30-39 of its register pair. internal registers keep it apart */
bool split_alpha(VecOp op, uint chan)
{
    return op.fmt == VF_C10 && chan == 3u && !op.gpi;
}

/* the slot in usse_regs of a word of an operand, -1 when it has none (or lies beyond the variant) */
int vec_slot(VecOp op, int offset, uint word)
{
    int n = int(op.num) + offset;

    if (op.gpi) {
        if (n < 0 || n > 3 || word > 3u) {
            return -1;
        }
        return word == 0u ? int(USSE_I) + n : int(USSE_I) + 3 + 3 * n + int(word);
    }
    if (op.bank > BANK_SA) {
        return -1;
    }
    n += int(word);
    if (op.idx != 0u) {
        uint idx = usse_idx[(op.idx - 1u) & 1u];

        /* the c version adds in 64 bits, see register_index */
        if (idx >= 0x20000000u) {
            return -1;
        }
        n += 2 * int(idx);
    }
    /* a temporary vector never runs into the internal registers above it */
    if (n < 0 || n >= int(op.bank == BANK_R ? INTERNAL_BASE : USSE_REGS)) {
        return -1;
    }
    return file_slot(op.bank, n);
}

/* the slot of usse_c10_alpha of an internal register, -1 out of range */
int vec_alpha_slot(VecOp op, int offset)
{
    int n = int(op.num) + offset;

    return n < 0 || n > 3 ? -1 : n;
}

bool usse2_read_bits(VecOp op, int offset, uint chan, out uint res)
{
    uvec3 place = channel_place(op.fmt, chan);
    int slot;

    res = 0u;
    if (op.bank == BANK_C) {
        if (op.fmt == VF_F32) {
            res = chan == 1u ? USSE2_CONSTANT_HI[op.num & 63u] : USSE2_CONSTANT_LO[op.num & 63u];
            return true;
        }
        res = bitfieldExtract(place.x != 0u ? USSE2_CONSTANT_HI[op.num & 63u] : USSE2_CONSTANT_LO[op.num & 63u],
                              int(place.y), int(place.z));
        return op.fmt != VF_C10 && op.fmt != VF_O8;
    }
    if (op.bank == BANK_IMM) {
        res = op.num;
        return op.fmt != VF_F16 && op.fmt != VF_F32 && op.fmt != VF_C10;
    }
    if (op.bank == BANK_IDX) {
        res = usse_idx[op.num == 2u ? 1 : 0];
        return chan == 0u && op.num >= 1u && op.num <= 2u;
    }
    if (op.gpi) {
        if (!packed_internal(op.fmt)) {
            place = uvec3(chan, 0u, 32u);
        } else if (op.fmt == VF_C10 && chan == 3u) {
            slot = vec_alpha_slot(op, offset);
            if (slot < 0) {
                return false;
            }
            res = uint(usse_c10_alpha[slot]) & 0x3ffu;
            return true;
        }
    }
    slot = vec_slot(op, offset, place.x);
    if (slot < 0) {
        return false;
    }
    if (split_alpha(op, chan)) {
        int next = vec_slot(op, offset, 1u);

        if (next < 0) {
            return false;
        }
        res = usse_regs[slot] >> 30 | (usse_regs[next] & 0xffu) << 2;
        return true;
    }
    res = place.z == 32u ? usse_regs[slot] : bitfieldExtract(usse_regs[slot], int(place.y), int(place.z));
    return true;
}

float channel_value(VecOp op, uint bits)
{
    switch (op.fmt) {
    case VF_U8: return float(bits & 0xffu);
    case VF_S8: return float(sign_extend_bits(bits & 0xffu, 8));
    case VF_O8: return float(int(bits & 0xffu) - 128);
    case VF_U16: return float(bits & 0xffffu);
    case VF_S16: return float(sign_extend_bits(bits & 0xffffu, 16));
    case VF_F16: return op.gpi ? read_f32(bits) : usse_f16_to_f32(bits & 0xffffu);
    case VF_F32: return read_f32(bits);
    default: return usse_c10_unit(sign_extend_bits(bits & 0x3ffu, 10));
    }
}

/* the channels mask names as floats with the modifiers applied. integer formats give their integer value, c10 is
 * normalized (255 is 1.0). the other channels come out as 0 */
bool usse2_read(VecOp op, int offset, uint mask, out float res[4])
{
    const float constants[4] = float[4](0.0, 1.0, 2.0, 0.5);
    bool ok = true;

    for (uint i = 0u; i < 4u; i++) {
        uint chan = swz_chan(op.swz, i), bits = 0u;
        float v = 0.0;

        res[i] = 0.0;
        if ((mask >> i & 1u) != 0u) {
            if (chan >= CH_BAD) {
                ok = false;
            } else if (chan >= 4u) {
                v = constants[chan & 3u];
            } else if (!usse2_read_bits(op, offset, chan, bits)) {
                ok = false;
            } else {
                v = channel_value(op, bits);
            }
            v = op.abs_ ? abs(v) : v;
            res[i] = op.neg ? -v : v;
        }
    }
    return ok;
}

bool usse2_write_bits(VecOp op, int offset, uint chan, uint bits)
{
    uvec3 place = channel_place(op.fmt, chan);
    int slot;

    if (op.bank == BANK_IDX) {
        if (chan != 0u || op.num < 1u || op.num > 2u) {
            return false;
        }
        usse_idx[(op.num - 1u) & 1u] = bits;
        return true;
    }
    if (op.gpi) {
        if (!packed_internal(op.fmt)) {
            place = uvec3(chan, 0u, 32u);
        } else if (op.fmt == VF_C10 && chan == 3u) {
            slot = vec_alpha_slot(op, offset);
            if (slot < 0) {
                return false;
            }
            usse_c10_alpha[slot] = sign_extend_bits(bits & 0x3ffu, 10);
            return true;
        }
    }
    slot = vec_slot(op, offset, place.x);
    if (slot < 0) {
        return false;
    }
    if (split_alpha(op, chan)) {
        int next = vec_slot(op, offset, 1u);

        if (next < 0) {
            return false;
        }
        usse_regs[slot] = bitfieldInsert(usse_regs[slot], bits, 30, 2);
        usse_regs[next] = bitfieldInsert(usse_regs[next], bits >> 2, 0, 8);
        return true;
    }
    usse_regs[slot] = place.z == 32u ? bits : bitfieldInsert(usse_regs[slot], bits, int(place.y), int(place.z));
    return true;
}

/* nearbyintf for values below 2^23: to nearest, ties to even. floor and compares only, since what roundEven does
 * with a tie depends on the driver (see usse_round_even) */
float usse2_round_even(float x)
{
    float f = floor(x);
    precise float d = x - f;
    precise float up = f + 1.0;
    precise float half_f = f * 0.5;

    return d > 0.5 || (d == 0.5 && half_f != floor(half_f)) ? up : f;
}

uint usse2_f32_to_c10(float v)
{
    precise float c = v * 255.0;

    /* nan compares false both ways and lands on 0 */
    if (c >= 511.0) {
        return 511u;
    }
    if (c <= -512.0) {
        return 0x200u;
    }
    return c > -512.0 ? uint(int(usse2_round_even(c))) & 0x3ffu : 0u;
}

/* one channel of a float result, to a f16, f32 or c10 operand */
bool usse2_write_chan(VecOp op, int offset, uint chan, float v)
{
    uint bits;

    if (op.fmt == VF_F16 && !op.gpi) {
        bits = usse_f32_to_f16(v, true);
    } else if (op.fmt == VF_C10) {
        bits = usse2_f32_to_c10(v);
    } else if (op.fmt == VF_F16 || op.fmt == VF_F32) {
        bits = write_f32(v);
    } else {
        return false;
    }
    return usse2_write_bits(op, offset, chan, bits);
}

bool usse2_write(VecOp op, int offset, uint mask, float v[4])
{
    bool ok = true;

    for (uint i = 0u; i < 4u; i++) {
        if (ok && (mask >> i & 1u) != 0u) {
            ok = usse2_write_chan(op, offset, i, v[i]);
        }
    }
    return ok;
}

/* a write to a unified register names whole 64 bit halves: x or y for f32, x (xy) or z (zw) for f16 */
uint unified_mask(VecOp dst, uint mask)
{
    if (dst.gpi) {
        return mask;
    }
    if (dst.fmt == VF_F16) {
        return ((mask & 1u) != 0u ? 3u : 0u) | ((mask & 4u) != 0u ? 0xcu : 0u);
    }
    return mask & 3u;
}

/* the fourth product counts for three components as well: it is 0 there, and turns a sum of -0 into +0 */
float usse2_dot(float a[4], float b[4])
{
    precise float p0 = a[0] * b[0];
    precise float p1 = a[1] * b[1];
    precise float p2 = a[2] * b[2];
    precise float p3 = a[3] * b[3];
    precise float s = p0 + p1;
    precise float t = s + p2;
    precise float u = t + p3;

    return u;
}

/* hw 00: s0 * s1 + s2 per channel */
void usse2_exec_vmad2(uvec2 w)
{
    uint fmt = h1(w, 26) ? VF_F16 : VF_F32;
    VecOp dst = usse2_dst(lo_bits(w, 22, 27), hi_bits(w, 0, 1), false, true, 7u, fmt);
    VecOp s0 = usse2_src0(lo_bits(w, 12, 17), hi_bits(w, 2, 2), false, true, 7u, fmt);
    VecOp s1 = usse2_src12(lo_bits(w, 6, 11), lo_bits(w, 30, 31), h1(w, 17), true, 7u, fmt);
    VecOp s2 = usse2_src12(lo_bits(w, 0, 5), lo_bits(w, 28, 29), h1(w, 16), true, 7u, fmt);
    uint mask = unified_mask(dst, hi_bits(w, 7, 10));
    float a[4], b[4], c[4];

    if (!usse_pred2(hi_bits(w, 24, 25))) {
        return;
    }
    s0.swz = USSE2_SWZ_MAD2[lo_bits(w, 18, 19) | hi_bits(w, 21, 21) << 2];
    s1.swz = USSE2_SWZ_MAD2[8u + (lo_bits(w, 20, 21) | hi_bits(w, 12, 12) << 2)];
    s2.swz = USSE2_SWZ_MAD2[16u + hi_bits(w, 13, 15)];
    s0.abs_ = h1(w, 18);
    s1.neg = h1(w, 5);
    s1.abs_ = h1(w, 6);
    s2.neg = h1(w, 3);
    s2.abs_ = h1(w, 4);
    if (!usse2_read(s0, 0, mask, a) || !usse2_read(s1, 0, mask, b) || !usse2_read(s2, 0, mask, c)) {
        usse_fail(USSE_ERR_REGISTER);
        return;
    }
    for (int i = 0; i < 4; i++) {
        a[i] = usse_mad(a[i], b[i], c[i]);
    }
    if (!usse2_write(dst, 0, mask, a)) {
        usse_fail(USSE_ERR_REGISTER);
    }
}

/* the operands of vnmad, which its derivative forms share */
void usse2_decode_nmad(uvec2 w, out VecOp dst, out VecOp s1, out VecOp s2)
{
    uint fmt = hi_bits(w, 27, 31) == 1u ? VF_F32 : VF_F16;
    uint swz1 = lo_bits(w, 15, 21) | hi_bits(w, 2, 3) << 7 | hi_bits(w, 18, 18) << 9 | hi_bits(w, 21, 22) << 10;

    dst = usse2_dst(lo_bits(w, 22, 27), hi_bits(w, 0, 1), h1(w, 19), true, 7u, fmt);
    s1 = usse2_src12(lo_bits(w, 6, 11), lo_bits(w, 30, 31), h1(w, 17), true, 7u, fmt);
    s2 = usse2_src12(lo_bits(w, 0, 5), lo_bits(w, 28, 29), h1(w, 16), true, 7u, fmt);
    /* any channel or constant per component */
    s1.swz = (swz1 & 7u) | (swz1 >> 3 & 7u) << 4 | (swz1 >> 6 & 7u) << 8 | (swz1 >> 9 & 7u) << 12;
    s2.swz = usse2_swizzle(true, hi_bits(w, 12, 15), false);
    s1.neg = h1(w, 5);
    s1.abs_ = h1(w, 6);
    s2.abs_ = h1(w, 4);
}

/* true for the derivative forms of vnmad, which read the other lanes of the quad */
bool usse2_is_deriv(uvec2 w)
{
    uint op = hi_bits(w, 27, 31), sub = lo_bits(w, 12, 14);

    return (op == 1u || op == 2u) && (sub == 3u || sub == 4u);
}

/* hw 01 (f32) and 02 (f16): the two operand forms, except the derivatives */
void usse2_exec_vnmad(uvec2 w)
{
    uint op = lo_bits(w, 12, 14), mask = hi_bits(w, 7, 10), src_mask = op == 7u ? 0xfu : mask;
    VecOp dst, s1, s2;
    float a[4], b[4];
    bool run;

    usse2_decode_nmad(w, dst, s1, s2);
    if (!usse2_pred_vec(hi_bits(w, 24, 26), run)) {
        usse_fail(USSE_ERR_UNSUPPORTED);
        return;
    }
    if (!run) {
        return;
    }
    if (!usse2_read(s1, 0, src_mask, a) || !usse2_read(s2, 0, src_mask, b)) {
        usse_fail(USSE_ERR_REGISTER);
        return;
    }
    if (op == 7u) {
        float d = usse2_dot(a, b);

        a = float[4](d, d, d, d);
    }
    for (int i = 0; i < 4; i++) {
        precise float r = a[i];

        switch (op) {
        case 0u: r = a[i] * b[i]; break;
        case 1u: r = a[i] + b[i]; break;
        case 2u: r = a[i] - floor(b[i]); break;
        case 5u: r = usse_fmin(a[i], b[i]); break;
        case 6u: r = usse_fmax(a[i], b[i]); break;
        default: break;
        }
        a[i] = r;
    }
    if (!usse2_write(dst, 0, mask, a)) {
        usse_fail(USSE_ERR_REGISTER);
    }
}

/* how an operand of vmad and vdp steps: mode 0 moves the unified registers a vector at a time, 1 the internal
 * ones, 2 both, 3 follows smlsi. the internal register sources (src) only step in modes 1 and 2 */
int gpi_repeat_offset(VecOp op, bool src, uint mode, int slot, uint n)
{
    if (op.gpi && (mode == 1u || mode == 2u)) {
        return int(n);
    }
    if (src || op.bank > BANK_SA) {
        return 0;
    }
    if (mode == 3u) {
        return usse2_repeat_offset(op, slot, n, 2);
    }
    return op.gpi || mode == 1u ? 0 : 4 * int(n);
}

/* hw 03 with h21 clear: a three or four component dot product of an operand and an internal register. each repeat
 * writes the next channel of the same destination */
void usse2_exec_vdp(uvec2 w)
{
    bool vec4_ = h1(w, 20), go = true;
    VecOp dst = usse2_dst(lo_bits(w, 22, 27), hi_bits(w, 0, 1), h1(w, 19), true, 7u, VF_F32);
    VecOp s1 = usse2_src12(lo_bits(w, 0, 5), lo_bits(w, 30, 31), h1(w, 17), true, 7u, VF_F32);
    VecOp g = usse2_internal(lo_bits(w, 28, 29));
    uint mode = hi_bits(w, 15, 16), count = hi_bits(w, 12, 13) + 1u, mask = hi_bits(w, 7, 10);
    uint src_mask = vec4_ ? 0xfu : 7u;

    if (h1(w, 22)) {
        usse_fail(USSE_ERR_UNSUPPORTED);  /* the result also feeds a clip plane */
        return;
    }
    s1.swz = lo_bits(w, 6, 8) | lo_bits(w, 9, 11) << 4 | lo_bits(w, 12, 14) << 8 | lo_bits(w, 15, 17) << 12;
    s1.neg = h1(w, 6);
    s1.abs_ = h1(w, 5);
    g.swz = usse2_swizzle(vec4_, lo_bits(w, 18, 21), false);
    g.abs_ = h1(w, 14);
    for (uint n = 0u; n < count; n++) {
        if (go) {
            float a[4], b[4];

            go = usse2_read(s1, gpi_repeat_offset(s1, false, mode, 2, n), src_mask, a) &&
                 usse2_read(g, gpi_repeat_offset(g, true, mode, 3, n), src_mask, b);
            if (go) {
                float d = usse2_dot(a, b);

                go = usse2_write(dst, 0, (mask << n | mask >> (4u - n)) & 0xfu, float[4](d, d, d, d));
            }
            if (!go) {
                usse_fail(USSE_ERR_REGISTER);
            }
        }
    }
}

/* hw 03: vmad, g0 * s1 + g1 with g0 and g1 internal registers, or vdp */
void usse2_exec_vmad(uvec2 w)
{
    bool vec4_ = h1(w, 20), run, go = true;
    VecOp dst = usse2_dst(lo_bits(w, 22, 27), hi_bits(w, 0, 1), h1(w, 19), true, 7u, VF_F32);
    VecOp s1 = usse2_src12(lo_bits(w, 0, 5), lo_bits(w, 30, 31), h1(w, 17), true, 7u, VF_F32);
    VecOp g0 = usse2_internal(lo_bits(w, 28, 29)), g1 = usse2_internal(lo_bits(w, 12, 13));
    uint mode = hi_bits(w, 15, 16), count = hi_bits(w, 12, 13) + 1u, mask = hi_bits(w, 7, 10);

    if (!usse2_pred_vec(hi_bits(w, 24, 26), run)) {
        usse_fail(USSE_ERR_UNSUPPORTED);
        return;
    }
    if (!run) {
        return;
    }
    if (!h1(w, 21)) {
        usse2_exec_vdp(w);
        return;
    }
    s1.swz = usse2_swizzle(vec4_, lo_bits(w, 6, 9), l1(w, 10));
    s1.neg = h1(w, 6);
    s1.abs_ = h1(w, 5);
    g0.swz = usse2_swizzle(vec4_, lo_bits(w, 18, 21), h1(w, 2));
    g0.neg = l1(w, 11);
    g0.abs_ = h1(w, 14);
    g1.swz = usse2_swizzle(vec4_, lo_bits(w, 14, 17), h1(w, 22));
    g1.neg = h1(w, 4);
    g1.abs_ = h1(w, 3);
    for (uint n = 0u; n < count; n++) {
        if (go) {
            float a[4], b[4], c[4];

            go = usse2_read(g0, gpi_repeat_offset(g0, true, mode, 1, n), mask, a) &&
                 usse2_read(s1, gpi_repeat_offset(s1, false, mode, 2, n), mask, b) &&
                 usse2_read(g1, gpi_repeat_offset(g1, true, mode, 3, n), mask, c);
            if (go) {
                for (int i = 0; i < 4; i++) {
                    a[i] = usse_mad(a[i], b[i], c[i]);
                }
                go = usse2_write(dst, gpi_repeat_offset(dst, false, mode, 0, n), mask, a);
            }
            if (!go) {
                usse_fail(USSE_ERR_REGISTER);
            }
        }
    }
}

uint dual_kind(uint op) { return op & 0xfu; }
uint dual_sources(uint op) { return op >> 4 & 0xfu; }
bool dual_vec_in(uint op) { return (op & 0x100u) != 0u; }
bool dual_vec_out(uint op) { return (op & 0x200u) != 0u; }

bool dual_source(uvec2 w, uint id, uint op, uint first_sources, uint fmt, out VecOp v)
{
    uint vec4_ = h1(w, 27) ? 32u : 0u;

    v = usse2_internal(0u);
    switch (id) {
    case USSE2_DS_U:
        v = usse2_src12(lo_bits(w, 0, 6), lo_bits(w, 30, 31), false, dual_vec_in(op), dual_vec_in(op) ? 8u : 7u, fmt);
        v.swz = USSE2_SWZ_DUAL[vec4_ + (first_sources < 2u && l1(w, 15) ? 16u : 0u) + hi_bits(w, 16, 19)];
        v.abs_ = first_sources < 2u && l1(w, 14);
        v.neg = h1(w, 15);
        return true;
    case USSE2_DS_G0:
        v = usse2_internal(lo_bits(w, 10, 11));
        v.swz = USSE2_SWZ_DUAL[vec4_ + hi_bits(w, 6, 9)];
        return true;
    case USSE2_DS_G1:
        v = usse2_internal(lo_bits(w, 12, 13));
        v.swz = USSE2_SWZ_DUAL[vec4_ + (h1(w, 20) ? 16u : 0u) + hi_bits(w, 2, 5)];
        v.neg = h1(w, 26);
        return true;
    case USSE2_DS_G2:
        v = usse2_internal(first_sources >= 2u ? lo_bits(w, 14, 15) : 2u);
        return true;
    default:
        return false;
    }
}

/* one of the two operations; false after an error */
bool dual_run(uvec2 w, uint op, uint src, uint first_sources, uint fmt, uint mask, out float res[4])
{
    bool vec4_ = h1(w, 27);
    uint kind = dual_kind(op);
    bool dot_ = kind == USSE2_DU_DP || kind == USSE2_DU_SSQ, go = true;
    uint src_mask = !dual_vec_in(op) ? 1u : (dot_ ? (vec4_ ? 0xfu : 7u) : mask);
    float s0[4] = float[4](0.0, 0.0, 0.0, 0.0), s1[4] = s0, s2[4] = s0;

    res = s0;
    for (uint i = 0u; i < 3u; i++) {
        if (go && i < dual_sources(op)) {
            VecOp v;
            float s[4];

            if (!dual_source(w, src >> (4u * i) & 0xfu, op, first_sources, fmt, v)) {
                usse_fail(USSE_ERR_UNSUPPORTED);
                go = false;
            } else if (!usse2_read(v, 0, src_mask, s)) {
                usse_fail(USSE_ERR_REGISTER);
                go = false;
            } else if (i == 0u) {
                s0 = s;
            } else if (i == 1u) {
                s1 = s;
            } else {
                s2 = s;
            }
        }
    }
    if (!go) {
        return false;
    }
    if (dot_) {
        float d = kind == USSE2_DU_DP ? usse2_dot(s0, s1) : usse2_dot(s0, s0);

        res = float[4](d, d, d, d);
        return true;
    }
    if (kind == USSE2_DU_RCP || kind == USSE2_DU_RSQ || kind == USSE2_DU_LOG || kind == USSE2_DU_EXP) {
        float r = usse_scalar_op(kind == USSE2_DU_RCP ? 0u : (kind == USSE2_DU_RSQ ? 1u :
                                 (kind == USSE2_DU_LOG ? 2u : 3u)), s0[0]);

        res = float[4](r, r, r, r);
        return true;
    }
    for (int i = 0; i < 4; i++) {
        precise float r = s0[i];

        switch (kind) {
        case USSE2_DU_MAD: r = usse_mad(s0[i], s1[i], s2[i]); break;
        case USSE2_DU_MUL: r = s0[i] * s1[i]; break;
        case USSE2_DU_ADD: r = s0[i] + s1[i]; break;
        case USSE2_DU_SUBFLR: r = s0[i] - floor(s1[i]); break;
        default: break;
        }
        res[i] = r;
    }
    if (!dual_vec_in(op)) {
        res[1] = res[2] = res[3] = res[0];
    }
    return true;
}

/* the mask of the operation that writes the unified destination has no field: it follows from its type */
uint dual_unified_mask(uint op, VecOp dst, bool vec4_)
{
    if (dst.gpi) {
        return vec4_ ? 0xfu : 7u;
    }
    if (dual_vec_out(op)) {
        return dst.fmt == VF_F16 ? 0xfu : 3u;
    }
    return dst.fmt == VF_F16 ? 3u : 1u;
}

/* hw 04 and 05: two operations issued together. one writes a unified register and the other an internal one, and
 * both read their sources before either writes */
void usse2_exec_vdual(uvec2 w)
{
    bool vec4_ = h1(w, 27), first_unified = h1(w, 10);
    uint fmt = h1(w, 21) ? VF_F16 : VF_F32;
    uint sel1 = hi_bits(w, 12, 14) | (!vec4_ && h1(w, 22) ? 8u : 0u);
    uint sel2 = lo_bits(w, 18, 20) | hi_bits(w, 11, 11) << 3, cfg = lo_bits(w, 16, 17);
    uint field_mask = lo_bits(w, 7, 9) | (vec4_ && h1(w, 22) ? 8u : 0u);
    uint op1 = USSE2_DUAL_OPS[sel1], op2 = USSE2_DUAL_OPS[sel2], unified = first_unified ? op1 : op2;
    uint n1 = dual_sources(op1), n2 = dual_sources(op2);
    VecOp u = usse2_dst(lo_bits(w, 21, 27), hi_bits(w, 0, 1), false, dual_vec_out(unified),
                        dual_vec_out(unified) ? 8u : 7u, fmt);
    VecOp g = usse2_internal(lo_bits(w, 28, 29));
    uint unified_ = dual_unified_mask(unified, u, vec4_);
    uint mask1 = first_unified ? unified_ : field_mask, mask2 = first_unified ? field_mask : unified_;
    float r1[4], r2[4];

    if (!usse_pred2(hi_bits(w, 24, 25))) {
        return;
    }
    if (n1 == 0u || n2 == 0u || sel2 == 0u || n1 + n2 > 4u) {
        usse_fail(USSE_ERR_UNSUPPORTED);
        return;
    }
    if (!dual_run(w, op1, USSE2_DUAL_SRC1[(n1 - 1u) * 4u + cfg], n1, fmt, mask1, r1) ||
        !dual_run(w, op2, USSE2_DUAL_SRC2[((n1 - 1u) * 3u + n2 - 1u) * 4u + cfg], n1, fmt, mask2, r2)) {
        return;
    }
    if (first_unified ? !usse2_write(u, 0, mask1, r1) || !usse2_write(g, 0, mask2, r2)
                      : !usse2_write(g, 0, mask1, r1) || !usse2_write(u, 0, mask2, r2)) {
        usse_fail(USSE_ERR_REGISTER);
    }
}

/* hw 06: reciprocal, inverse square root, log2 and exp2 of one channel, into every channel of the mask */
void usse2_exec_vcomp(uvec2 w)
{
    const uint formats[4] = uint[4](VF_F32, VF_F16, VF_C10, VF_O8);
    uint dfmt = hi_bits(w, 21, 22), sfmt = hi_bits(w, 7, 8), count = hi_bits(w, 12, 15) + 1u;
    VecOp dst = usse2_dst(lo_bits(w, 21, 27), hi_bits(w, 0, 1), h1(w, 19), true, 8u, formats[dfmt]);
    VecOp src = usse2_src12(lo_bits(w, 7, 13), lo_bits(w, 30, 31), h1(w, 17), true, 8u, formats[sfmt]);
    uint chan = hi_bits(w, 3, 4);
    bool go = true;

    if (dfmt == 3u || sfmt == 3u) {
        usse_fail(USSE_ERR_UNSUPPORTED);
        return;
    }
    if (!usse_pred3(hi_bits(w, 24, 26))) {
        return;
    }
    src.neg = h1(w, 5);
    src.abs_ = h1(w, 6);
    for (uint n = 0u; n < count; n++) {
        if (go) {
            float v[4];

            go = usse2_read(src, usse2_repeat_offset(src, 2, n, 2), 1u << chan, v);
            if (go) {
                float r = usse_scalar_op(hi_bits(w, 9, 10), v[chan]);

                go = usse2_write(dst, usse2_repeat_offset(dst, 0, n, 2), lo_bits(w, 0, 3), float[4](r, r, r, r));
            }
            if (!go) {
                usse_fail(USSE_ERR_REGISTER);
            }
        }
    }
}

bool usse2_is_real(uint f)
{
    return f == VF_F16 || f == VF_F32 || f == VF_C10;
}

bool compare_zero(uint method, float v)
{
    switch (method) {
    case 0u: return v == 0.0;
    case 1u: return !(v == 0.0);
    case 2u: return v < 0.0;
    default: return v <= 0.0;
    }
}

/* one channel of a move: false when an operand cannot be read */
bool vmov_chan(VecOp dst, VecOp s0, VecOp s1, VecOp s2, uint kind, bool i32, uint method, uint n, int mult, uint i,
               out uint v)
{
    VecOp src = s1;
    int slot = 2;
    uint chan;

    v = 0u;
    if (kind != 0u) {
        int off0 = usse2_repeat_offset(s0, 1, n, mult);
        float t[4];

        if (i32 && kind == 1u) {
            uint raw;

            if (!usse2_read_bits(s0, off0, 0u, raw)) {
                return false;
            }
            /* only the sign and zeroness count */
            t[i] = raw == 0u ? 0.0 : (int(raw) < 0 ? -1.0 : 1.0);
        } else if (!usse2_read(s0, off0, 1u << i, t)) {
            return false;
        }
        if (!compare_zero(method, t[i])) {
            src = s2;
            slot = 3;
        }
    }
    chan = swz_chan(src.swz, i);
    if (chan > 3u) {
        float c[4];

        if (chan == CH_BAD || !usse2_read(src, 0, 1u << i, c)) {
            return false;
        }
        v = dst.fmt == VF_F32 || (dst.fmt == VF_F16 && dst.gpi) ? as_bits(c[i]) :
            (dst.fmt == VF_F16 ? usse_f32_to_f16(c[i], true) : uint(int(c[i] * 255.0)) & 0x3ffu);
        return true;
    }
    if (!usse2_read_bits(src, usse2_repeat_offset(src, slot, n, mult), chan, v)) {
        return false;
    }
    if (dst.fmt == VF_F16 && src.gpi != dst.gpi) {
        /* internal registers hold a f16 channel as f32 */
        v = dst.gpi ? as_bits(usse_f16_to_f32(v & 0xffffu)) : usse_f32_to_f16(as_float(v), true);
    }
    return true;
}

/* hw 07: vmov, and vmovc which picks s1 or s2 per channel by comparing s0 with zero */
void usse2_exec_vmov(uvec2 w)
{
    /* i32 moves whole registers, which f32's 32 bit channels also describe */
    const uint formats[8] = uint[8](VF_S8, VF_S16, VF_F32, VF_C10, VF_F16, VF_F32, VF_O8, VF_O8);
    uint type = hi_bits(w, 8, 10), kind = hi_bits(w, 14, 15), count = hi_bits(w, 12, 13) + 1u;
    uint method = hi_bits(w, 22, 22) << 1 | hi_bits(w, 7, 7), mask = lo_bits(w, 24, 27);
    bool vector = type >= 3u, i32 = type == 2u, go = true;
    uint bits = vector ? 7u : 6u, fmt = formats[type];
    int mult = type >= 4u ? 2 : 1;
    VecOp dst = usse2_dst(lo_bits(w, 18, 23), hi_bits(w, 0, 1), h1(w, 19), vector, bits, fmt);
    VecOp s1 = usse2_src12(lo_bits(w, 6, 11), lo_bits(w, 30, 31), h1(w, 17), vector, bits, fmt);
    /* a conditional move has no end flag: the bit extends s0's bank */
    VecOp s0 = usse2_src0(lo_bits(w, 12, 17), hi_bits(w, 2, 2), kind != 0u && h1(w, 18), vector, bits,
                          kind == 2u ? VF_U8 : fmt);
    VecOp s2 = usse2_src12(lo_bits(w, 0, 5), lo_bits(w, 28, 29), h1(w, 16), vector, bits, fmt);

    if (type > 5u || kind == 3u) {
        usse_fail(USSE_ERR_UNSUPPORTED);
        return;
    }
    if (!usse_pred3(hi_bits(w, 24, 26))) {
        return;
    }
    if (vector) {
        s1.swz = usse2_swizzle(true, hi_bits(w, 3, 6), false);
        s2.swz = s1.swz;
        s0.swz = h1(w, 21) ? s1.swz : SWZ_XYZW;
        if (type != 3u) {
            mask = unified_mask(dst, mask);
        }
    } else {
        mask = 1u;
    }
    for (uint n = 0u; n < count; n++) {
        uint v[4] = uint[4](0u, 0u, 0u, 0u);

        /* every channel is read before any is written: a vector may overlap itself */
        for (uint i = 0u; i < 4u; i++) {
            if (go && (mask >> i & 1u) != 0u && !vmov_chan(dst, s0, s1, s2, kind, i32, method, n, mult, i, v[i])) {
                usse_fail(USSE_ERR_REGISTER);
                go = false;
            }
        }
        for (uint i = 0u; i < 4u; i++) {
            if (go && (mask >> i & 1u) != 0u &&
                !usse2_write_bits(dst, usse2_repeat_offset(dst, 0, n, mult), i, v[i])) {
                usse_fail(USSE_ERR_REGISTER);
                go = false;
            }
        }
    }
}

/* what 1.0 is in a normalized integer format */
float usse2_format_unit(uint f)
{
    switch (f) {
    case VF_U8: return 255.0;
    case VF_S8: return 127.0;
    case VF_U16: return 65535.0;
    default: return 32767.0;
    }
}

uint usse2_to_integer(float v, uint fmt, bool scale)
{
    float unit = usse2_format_unit(fmt);
    bool sgn = fmt == VF_S8 || fmt == VF_S16;

    if (scale) {
        precise float s = usse_fmin(usse_fmax(v, sgn ? -1.0 : 0.0), 1.0) * unit;

        v = usse2_round_even(s);
    }
    /* out of range values saturate, nan becomes the lower bound */
    v = usse_fmin(usse_fmax(v, sgn ? -unit - 1.0 : 0.0), unit);
    return uint(int(v));
}

/* hw 08: vpck, up to four channels from one format to another. a f32 source is the vector s1.xy, s2.xy, any other
 * comes from s1 alone */
void usse2_exec_vpck(uvec2 w)
{
    uint sfmt = hi_bits(w, 9, 11), dfmt = hi_bits(w, 6, 8), mask = hi_bits(w, 2, 5), count = hi_bits(w, 12, 15) + 1u;
    bool sreal = usse2_is_real(sfmt), dreal = usse2_is_real(dfmt), scale = l1(w, 18), go = true;
    uint c0 = lo_bits(w, 0, 0) | (sfmt == VF_F32 ? lo_bits(w, 7, 7) : lo_bits(w, 1, 1)) << 1;
    uint sel[4] = uint[4](c0, lo_bits(w, 16, 17), lo_bits(w, 14, 15), lo_bits(w, 19, 20));
    int mult = sreal ? 2 : 1;
    VecOp dst = usse2_dst(lo_bits(w, 21, 27), hi_bits(w, 0, 1), h1(w, 19), false, 7u, dfmt);
    VecOp s1 = usse2_src12(sreal ? lo_bits(w, 8, 13) : lo_bits(w, 7, 13), lo_bits(w, 30, 31), h1(w, 17), sreal, 7u,
                           sfmt);
    VecOp s2 = usse2_src12(lo_bits(w, 1, 6), lo_bits(w, 28, 29), h1(w, 16), true, 7u, sfmt);
    bool two = sfmt == VF_F32 && s2.bank != BANK_IMM && !s1.gpi;

    if (sfmt == VF_O8 || dfmt == VF_O8 || (dfmt == VF_C10 && !sreal) || (sfmt == VF_C10 && !dreal)) {
        usse_fail(USSE_ERR_UNSUPPORTED);
        return;
    }
    if (!usse_pred3(hi_bits(w, 24, 26))) {
        return;
    }
    if (two && s1.bank == s2.bank && s1.num == s2.num && s1.idx == s2.idx && (mask & (mask + 1u)) == 0u) {
        /* the same register twice with a plain swizzle is one four channel vector */
        bool plain = true;

        for (uint i = 0u; i < 4u; i++) {
            plain = plain && ((mask >> i & 1u) == 0u || sel[i] == i);
        }
        two = !plain;
    }
    if ((!(sreal && dreal) && !(scale && (sfmt == VF_U8 || dfmt == VF_U8))) || (sfmt == VF_C10 && dfmt == VF_C10)) {
        /* the selects then name the enabled channels in order, not by position */
        uint named[4] = sel, taken = 0u;
        bool pairs = (sfmt == VF_U8 || dfmt == VF_U8) && mask == 0xfu;

        for (uint i = 0u; i < 4u; i++) {
            if ((mask >> i & 1u) != 0u) {
                sel[i] = named[pairs ? i & 1u : taken];
                taken++;
            }
        }
    }
    for (uint n = 0u; n < count; n++) {
        int off1 = usse2_repeat_offset(s1, 2, n, mult), off2 = usse2_repeat_offset(s2, 3, n, mult);
        int off0 = usse2_repeat_offset(dst, 0, n, 1);
        float v[4] = float[4](0.0, 0.0, 0.0, 0.0);

        for (uint i = 0u; i < 4u; i++) {
            if (go && (mask >> i & 1u) != 0u) {
                bool second = two && sel[i] >= 2u;
                VecOp one = second ? s2 : s1;
                float c[4];

                one.swz = two ? sel[i] & 1u : sel[i];
                if (!usse2_read(one, second ? off2 : off1, 1u, c)) {
                    usse_fail(USSE_ERR_REGISTER);
                    go = false;
                }
                v[i] = c[0];
                if (!sreal && dreal && scale) {
                    v[i] = usse_fmax(usse_div(v[i], usse2_format_unit(sfmt)), -1.0);
                }
            }
        }
        for (uint i = 0u; i < 4u; i++) {
            if (go && (mask >> i & 1u) != 0u) {
                /* integers narrow by dropping bits, floats saturate */
                bool ok = dreal ? usse2_write_chan(dst, off0, i, v[i])
                                : usse2_write_bits(dst, off0, i, sreal ? usse2_to_integer(v[i], dfmt, scale)
                                                                       : uint(int(v[i])));

                if (!ok) {
                    usse_fail(USSE_ERR_REGISTER);
                    go = false;
                }
            }
        }
    }
}

/* the float alu of a test, per channel. false for an operation it does not have */
bool test_float(uint op, float a[4], float b[4], out float r[4])
{
    float d = op == 8u ? usse2_dot(a, b) : 0.0;

    for (int i = 0; i < 4; i++) {
        precise float v = 0.0;

        switch (op) {
        case 2u: v = a[i] + b[i]; break;
        case 3u: v = a[i] - floor(b[i]); break;
        case 4u: case 5u: case 6u: case 7u: v = usse_scalar_op(op - 4u, a[i]); break;
        case 8u: v = d; break;
        case 9u: v = usse_fmin(a[i], b[i]); break;
        case 10u: v = usse_fmax(a[i], b[i]); break;
        case 13u: v = a[i] * b[i]; break;
        case 14u: v = a[i] - b[i]; break;
        default: break;
        }
        r[i] = v;
    }
    /* 11 and 12 are derivatives, which would need the quad */
    return (op >= 2u && op <= 10u) || op == 13u || op == 14u;
}

/* the float group of vtst and vtstmsk */
void usse2_test_vector(uvec2 w, bool mask_form)
{
    uint op = lo_bits(w, 14, 17), chan = hi_bits(w, 4, 6), fmt = h1(w, 15) ? VF_F32 : VF_F16;
    VecOp s1 = usse2_src12(lo_bits(w, 7, 13), lo_bits(w, 30, 31), h1(w, 17), true, 8u, fmt);
    VecOp s2 = usse2_src12(lo_bits(w, 0, 6), lo_bits(w, 28, 29), h1(w, 16), true, 8u, fmt);
    VecOp dst = usse2_dst(lo_bits(w, 21, 27), hi_bits(w, 0, 1), h1(w, 19), true, 8u, fmt);
    uint mask = mask_form ? (hi_bits(w, 4, 5) == 2u ? 0xfu : 1u) : 1u << (chan & 3u);
    uint src_mask = op == 8u ? 0xfu : mask;
    bool needs2 = op < 4u || op > 7u;
    float a[4], b[4] = float[4](0.0, 0.0, 0.0, 0.0), r[4];

    if (mask_form ? hi_bits(w, 4, 5) == 3u : chan > 3u) {
        usse_fail(USSE_ERR_UNSUPPORTED);
        return;
    }
    s1.neg = h1(w, 18);
    s2.swz = h1(w, 14) ? 0u : SWZ_XYZW;
    if (!usse2_read(s1, 0, src_mask, a) || (needs2 && !usse2_read(s2, 0, src_mask, b))) {
        usse_fail(USSE_ERR_REGISTER);
        return;
    }
    if (!test_float(op, a, b, r)) {
        usse_fail(USSE_ERR_UNSUPPORTED);
        return;
    }
    if (!mask_form) {
        usse_p[hi_bits(w, 2, 3)] = test_cond(w, r[chan & 3u]);
        return;
    }
    for (int i = 0; i < 4; i++) {
        r[i] = test_cond(w, r[i]) ? 1.0 : 0.0;
    }
    if (!usse2_write(dst, 0, mask, r)) {
        usse_fail(USSE_ERR_REGISTER);
    }
}

/* hw 09: vtst compares an alu result with zero into a predicate. hw 0f: vtstmsk writes 1.0 or 0.0 (all ones or
 * zeros for a bitwise test) to a register instead */
void usse2_exec_vtst(uvec2 w, bool mask_form)
{
    uint group = lo_bits(w, 18, 19), op = lo_bits(w, 14, 17), chan = hi_bits(w, 4, 6), bits;
    float r[4];
    int chans = 1;

    if (hi_bits(w, 12, 13) != 0u || l1(w, 20) != mask_form) {
        usse_fail(USSE_ERR_UNSUPPORTED);  /* repeats, and a test that keeps its alu result (or a mask it drops) */
        return;
    }
    if (!usse_pred3(hi_bits(w, 24, 26))) {
        return;
    }
    if (group == 0u) {
        usse2_test_vector(w, mask_form);
        return;
    }
    if (h1(w, 18)) {
        usse_fail(USSE_ERR_UNSUPPORTED);
        return;
    }
    if (group == 1u && op >= 14u) {
        /* 32 bit subtracts: a compare, so the result must not wrap */
        uint x, y;
        bool less;

        if (!usse_read(usse_decode_src(w, 1, true), 0, x) || !usse_read(usse_decode_src(w, 2, true), 0, y)) {
            usse_fail(USSE_ERR_REGISTER);
            return;
        }
        less = op == 14u ? int(x) < int(y) : x < y;
        r[0] = x == y ? 0.0 : (less ? -1.0 : 1.0);
    } else if (!test_alu(group << 4 | op, usse_decode_src(w, 1, true), usse_decode_src(w, 2, true), 0, 0, bits, r,
                         chans)) {
        usse_fail(USSE_ERR_UNSUPPORTED);
        return;
    }
    if (!mask_form) {
        if (int(chan) >= chans) {
            usse_fail(USSE_ERR_UNSUPPORTED);
            return;
        }
        usse_p[hi_bits(w, 2, 3)] = test_cond(w, r[chan & 3u]);
        return;
    }
    if (group != 3u) {
        usse_fail(USSE_ERR_UNSUPPORTED);
        return;
    }
    if (!usse_write(usse_decode_dst(w, true), 0, test_cond(w, r[0]) ? 0xffffffffu : 0u)) {
        usse_fail(USSE_ERR_REGISTER);
    }
}

/* an emit to the tile buffer sends three 64 bit operands. the pixel stage takes its colour from the output
 * registers, so only what the c version refuses matters here */
void usse2_emit(uvec2 w)
{
    VecOp src[3] = VecOp[3](
        usse2_src0(lo_bits(w, 14, 20), hi_bits(w, 2, 2), h1(w, 19), true, 8u, VF_F32),
        usse2_src12(lo_bits(w, 7, 13), lo_bits(w, 30, 31), h1(w, 17), true, 8u, VF_F32),
        usse2_src12(lo_bits(w, 0, 6), lo_bits(w, 28, 29), h1(w, 16), true, 8u, VF_F32));
    bool ok = true;

    for (uint i = 0u; i < 6u; i++) {
        uint v;

        if (ok && src[i >> 1].bank != BANK_IMM) {
            ok = usse2_read_bits(src[i >> 1], 0, i & 1u, v);
        }
    }
    if (!ok) {
        usse_fail(USSE_ERR_REGISTER);
    }
}
//@end
