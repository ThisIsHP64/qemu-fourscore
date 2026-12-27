/*
 * usse state, operand decoding and register access for the gpu translation of sgx535 programs: a line by
 * line port of usse-decode.c. a translated program is a list of exec calls with constant instruction words,
 * so the compiler folds all of the decoding below away. errors do not stop the program: the first one is
 * kept in usse_status and the host treats the result as void
 *
 * a loop whose index reaches a register number has no break, continue or return: an error clears a go flag
 * that skips the remaining iterations instead. the compiler only unrolls loops with a single exit, and one
 * register index it cannot resolve to a constant moves every register file to scratch memory
 */

const uint USSE_REGS = 128u;
const uint INTERNAL_BASE = 124u;

/*
 * the registers a variant keeps per file: the includer defines USSE_FILE (at most 128) from the highest
 * register its programs reach, which keeps the files in gpu registers instead of scratch memory. r124 to
 * r127 (the internal registers i0 to i3) live in usse_i whatever the size (o, pa and sa have plain
 * registers there). an access beyond the variant is not an error of the program: it reports
 * USSE_ERR_VARIANT so the host runs it in a larger variant
 */
#ifndef USSE_FILE
#define USSE_FILE 128
#endif
const uint USSE_ERR_VARIANT = 6u;

const uint USSE_OK = 0u;
const uint USSE_ERR_FETCH = 1u;
const uint USSE_ERR_UNSUPPORTED = 2u;
const uint USSE_ERR_REGISTER = 3u;
const uint USSE_ERR_LIMIT = 4u;
const uint USSE_ERR_SAMPLE = 5u;

const uint BANK_R = 0u, BANK_O = 1u, BANK_PA = 2u, BANK_SA = 3u, BANK_C = 4u, BANK_G = 5u, BANK_IMM = 6u,
           BANK_IDX = 7u, BANK_BAD = 8u;

struct Operand {
    uint bank;
    uint num;
    bool c10;
    bool f16;
    uint idx;
};

struct Repeat {
    uint count;
    uint mask;
    bool moe;
    int step[4];
};

/*
 * the four register files and the internal registers in one array: r at 0, o at USSE_FILE, pa at 2 *
 * USSE_FILE, sa at 3 * USSE_FILE and i0 to i3 at USSE_I. one array keeps every register access an index
 * and a single load, which matters because the compiler inlines every access site of the interpreter
 */
const uint USSE_I = 4u * uint(USSE_FILE);
//@535
uint usse_regs[4 * USSE_FILE + 4];
//@543
/* x of i0 to i3 at USSE_I as on the other core, then y, z and w of each: they are 128 bits wide here */
uint usse_regs[4 * USSE_FILE + 16];
//@end
int usse_c10_alpha[4];
bool usse_p[4];
uint usse_idx[2];
int usse_moe_inc[4];
bool usse_moe_swizzle[4];
uint usse_moe_swz[4];
uint usse_moe_base[4];
bool usse_fc_c10;
bool usse_fc_efo_f16;
uint usse_clip[8];
uint usse_facing;
bool usse_killed;
uint usse_status;

/* bits a to b of the low and high instruction words */
uint lo_bits(uvec2 w, int a, int b)
{
    return bitfieldExtract(w.x, a, b - a + 1);
}

uint hi_bits(uvec2 w, int a, int b)
{
    return bitfieldExtract(w.y, a, b - a + 1);
}

bool l1(uvec2 w, int a)
{
    return bitfieldExtract(w.x, a, 1) != 0u;
}

bool h1(uvec2 w, int a)
{
    return bitfieldExtract(w.y, a, 1) != 0u;
}

void usse_fail(uint status)
{
    if (usse_status == USSE_OK) {
        usse_status = status;
    }
}

void usse_state_init()
{
#ifdef USSE_REGS_ZERO
    usse_regs = USSE_REGS_ZERO;
#else
//@535
    for (uint i = 0u; i < USSE_I + 4u; i++) {
//@543
    for (uint i = 0u; i < USSE_I + 16u; i++) {
//@end
        usse_regs[i] = 0u;
    }
#endif
    for (int i = 0; i < 4; i++) {
        usse_c10_alpha[i] = 0;
        usse_p[i] = false;
        usse_moe_inc[i] = 1;
        usse_moe_swizzle[i] = false;
        usse_moe_swz[i] = 0u;
        usse_moe_base[i] = 0u;
    }
    for (int i = 0; i < 8; i++) {
        usse_clip[i] = 0u;
    }
    usse_idx[0] = 0u;
    usse_idx[1] = 0u;
    usse_fc_c10 = true;
    usse_fc_efo_f16 = false;
    usse_facing = 0u;
    usse_killed = false;
    usse_status = USSE_OK;
}

float as_float(uint v)
{
    return uintBitsToFloat(v);
}

uint as_bits(float f)
{
    return floatBitsToUint(f);
}

//@535
/*
 * a / b rounded correctly, as the host's division is: gpu division may be off by a few ulp (vulkan allows
 * 2.5). one fused correction step on the reciprocal's quotient gives the correctly rounded result whenever
 * nothing overflows or goes denormal on the way
 */
float usse_div(float a, float b)
{
    precise float y = 1.0 / b;
    precise float q = a * y;
    precise float r = fma(-q, b, a);
    precise float q1 = fma(r, y, q);

    if (isinf(y) || y == 0.0 || isnan(q1) || isinf(q1)) {
        precise float plain = a / b;
        return plain;
    }
    return q1;
}
//@543
/*
 * a / b rounded correctly, as the host's division is: gpu division may be off by a few ulp (vulkan allows 2.5),
 * and a driver may split fma() into two rounded steps, so the remainder is taken in integers. it stays within a
 * few divisors of zero, so 32 wrapping bits hold it. a tie cannot happen: a quotient of two 24 bit
 * numbers never ends exactly at its 25th bit. operands and results that are not normal numbers keep the plain division
 */
float usse_div(float a, float b)
{
    uint ua = floatBitsToUint(a), ub = floatBitsToUint(b);
    int ea = int(ua >> 23 & 255u), eb = int(ub >> 23 & 255u);
    uint ma = (ua & 0x7fffffu) | 0x800000u, mb = (ub & 0x7fffffu) | 0x800000u;
    int shift = ma >= mb ? 23 : 24, e = ea - eb + 150 - shift;
    precise float plain = a / b;

    if (ea == 0 || ea == 255 || eb == 0 || eb == 255 || e < 1 || e > 254) {
        return plain;
    }
    precise float guess = float(ma) / float(mb) * float(1 << shift);
    uint q = uint(guess);
    int d = int(mb), rem = int((ma << uint(shift)) - q * mb);
    precise float off = floor(float(rem) / float(d));

    q += uint(int(off));
    rem -= int(off) * d;
    if (rem < 0) {
        q--;
        rem += d;
    } else if (rem >= d) {
        q++;
        rem -= d;
    }
    q += 2 * rem > d ? 1u : 0u;
    /* a quotient that rounds up to the next power of two carries into the exponent */
    return uintBitsToFloat(((ua ^ ub) & 0x80000000u) | ((uint(e - 1) << 23) + q));
}
//@end

/* a c10 channel value (-512 to 511) over 255, rounded as the host rounds it: the includer's table */
float usse_c10_unit(int c)
{
    return uintBitsToFloat(usse_c10_over_255[clamp(c, -512, 511) + 512]);
}

int sign_extend_bits(uint v, int bits)
{
    return int(v << uint(32 - bits)) >> (32 - bits);
}

/* f32 the way the alu reads it: denormals are zero */
float read_f32(uint v)
{
    if (bitfieldExtract(v, 23, 8) == 0u) {
        v &= 0x80000000u;
    }
    return uintBitsToFloat(v);
}

uint write_f32(float f)
{
    uint v = floatBitsToUint(f);

    if (bitfieldExtract(v, 23, 8) == 0u) {
        v &= 0x80000000u;
    }
    return v;
}

//@535
/* the hardware constants c0 to c63 (usse-decode.c hw_constant_bits) */
uint hw_constant(uint n)
{
    if (n >= 4u && n <= 13u) {
        return as_bits(float(1u << (n - 3u)));
    }
    if (n >= 14u && n <= 27u) {
        return as_bits(1.0 / float(1u << (n - 13u)));
    }
    switch (n & 63u) {
    case 3u: return 0x3f800000u;
    case 28u: return 0x402df854u;
    case 29u: return 0x3ebc5ab2u;
    case 30u: return 0x3fb504f3u;
    case 31u: return 0x3f3504f3u;
    case 32u: return 0x3f490fdbu;
    case 33u: return 0x3fc90fdbu;
    case 34u: return 0x40490fdbu;
    case 35u: return 0x3ea2f983u;
    case 36u: return 0x3f22f983u;
    case 37u: return 0x3fa2f983u;
    case 38u: return 0x40c90fdbu;
    case 39u: return 0x37800000u;
    case 40u: return 0x35d00d01u;
    case 41u: return 0x37b60a63u;
    case 42u: return 0x398850acu;
    case 43u: return 0x3b2a6564u;
    case 44u: return 0x3caaaaabu;
    case 45u: case 46u: case 47u: return 0x3c003c00u;
    case 52u: case 53u: case 54u: case 55u: return 0x3f800000u;
    case 56u: case 57u: case 58u: case 59u: return 0xffffffffu;
    case 60u: case 61u: case 62u: case 63u: return 0x7fff7fffu;
    default: return 0u;
    }
}

//@543
/* the halves of the 64 bit constants (usse2-decode.c constant_lo and constant_hi) */
const uint USSE2_CONSTANT_LO[64] = uint[64](
    0x00000000u, 0x00000000u, 0x3f800000u, 0x3f800000u, 0x40000000u, 0x41000000u, 0x42000000u, 0x43000000u,
    0x44000000u, 0x45000000u, 0x46000000u, 0x47000000u, 0x3f000000u, 0x3e000000u, 0x3d000000u, 0x3c000000u,
    0x3b000000u, 0x3a000000u, 0x39000000u, 0x38000000u, 0x402df854u, 0x3fb504f3u, 0x40490fdbu, 0x3f490fdbu,
    0x40c90fdbu, 0x41c90fdbu, 0x37800000u, 0x37800080u, 0x35d00d01u, 0x39888889u, 0x3caaaaabu, 0x3f000000u,
    0x00000000u, 0x00000000u, 0x3c003c00u, 0x44004000u, 0x54005000u, 0x64006000u, 0x74007000u, 0x34003800u,
    0x24002800u, 0x14001800u, 0x04000800u, 0x35e2416fu, 0x39a83da8u, 0x3e484248u, 0x4a484648u, 0x00000000u,
    0x00000000u, 0x30002555u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u,
    0xffffffffu, 0xffffffffu, 0xffffffffu, 0xffffffffu, 0x7fff7fffu, 0x7fff7fffu, 0x7fff7fffu, 0x7fff7fffu);
const uint USSE2_CONSTANT_HI[64] = uint[64](
    0x00000000u, 0x3f800000u, 0x00000000u, 0x3f800000u, 0x40800000u, 0x41800000u, 0x42800000u, 0x43800000u,
    0x44800000u, 0x45800000u, 0x46800000u, 0x47800000u, 0x3e800000u, 0x3d800000u, 0x3c800000u, 0x3b800000u,
    0x3a800000u, 0x39800000u, 0x38800000u, 0x37800000u, 0x3ebc5ab2u, 0x3f3504f3u, 0x3fc90fdbu, 0x3ec90fdbu,
    0x41490fdbu, 0x00000000u, 0x38000000u, 0x38000100u, 0x37b60b61u, 0x3b2aaaabu, 0x3e000000u, 0x3f800000u,
    0x3c000000u, 0x00000000u, 0x3c003c00u, 0x4c004800u, 0x5c005800u, 0x6c006800u, 0x00007800u, 0x2c003000u,
    0x1c002000u, 0x0c001000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x36483a48u, 0x00004e48u, 0x00000000u,
    0x19550c44u, 0x3c003800u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u,
    0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u);

uint hw_constant(uint n)
{
    return USSE2_CONSTANT_LO[n & 63u];
}

//@end
float usse_f16_to_f32(uint h)
{
    uint sign = (h >> 15 & 1u) << 31, e = h >> 10 & 0x1fu, man = h & 0x3ffu;

    if (e == 0u) {
        float v = ldexp(float(man), -24);

        return sign != 0u ? -v : v;
    }
    if (e == 31u) {
        return uintBitsToFloat(sign | 0x7f800000u | man << 13);
    }
    return uintBitsToFloat(sign | (e + 112u) << 23 | man << 13);
}

uint usse_f32_to_f16(float f, bool round_nearest)
{
    uint v = floatBitsToUint(f), sign = v >> 16 & 0x8000u;
    int e = int(v >> 23 & 0xffu) - 127 + 15;
    uint man = v & 0x7fffffu;

    if ((v >> 23 & 0xffu) == 0xffu) {
        return sign | 0x7c00u | (man != 0u ? 0x200u : 0u);
    }
    if (e >= 31) {
        return sign | (round_nearest ? 0x7c00u : 0x7bffu);
    }
    if (e <= 0) {
        if (e < -10) {
            return sign;
        }
        man |= 0x800000u;
        uint shift = uint(14 - e);
        uint half_ = man >> shift;

        if (round_nearest) {
            uint rem = man & ((1u << shift) - 1u), mid = 1u << (shift - 1u);

            if (rem > mid || (rem == mid && (half_ & 1u) != 0u)) {
                half_++;
            }
        }
        return sign | half_;
    }
    uint res = sign | uint(e) << 10 | man >> 13;

    if (round_nearest) {
        uint rem = man & 0x1fffu;

        if (rem > 0x1000u || (rem == 0x1000u && (res & 1u) != 0u)) {
            res++;
        }
    }
    return res & 0xffffu;
}

Operand usse_bad_operand()
{
    return Operand(BANK_BAD, 0u, false, false, 0u);
}

Operand usse_reg(uint bank, uint num)
{
    return Operand(bank, num, false, false, 0u);
}

//@535
Operand indexed_operand(uint num)
{
    uint b = num >> 5 & 3u;

    return Operand(b == 0u ? BANK_R : b == 1u ? BANK_O : b == 2u ? BANK_PA : BANK_SA, num & 0xfu, false, false,
                   (num >> 4 & 1u) + 1u);
}

Operand internal_operand(uint n)
{
    return usse_reg(BANK_R, INTERNAL_BASE + (n & 3u));
}

Operand usse_decode_dst(uvec2 w, bool ext_allowed)
{
    uint num = lo_bits(w, 21, 27);
    uint bank = hi_bits(w, 0, 1);
    uint ext = ext_allowed ? hi_bits(w, 19, 19) : 0u;

    switch (bank | ext << 2) {
    case 0u: return usse_reg(BANK_R, num);
    case 1u: return usse_reg(BANK_O, num);
    case 2u: return usse_reg(BANK_PA, num);
    case 3u: return indexed_operand(num);
    case 4u: return usse_reg(BANK_SA, num);
    case 5u: return num >= 0x40u ? usse_reg(BANK_G, num - 0x40u) : usse_bad_operand();
    case 6u: return num >= 1u && num <= 2u ? usse_reg(BANK_IDX, num - 1u) : usse_bad_operand();
    default: return internal_operand(num);
    }
}

Operand usse_decode_src(uvec2 w, int slot, bool ext_allowed)
{
    uint num, bank, ext;

    if (slot == 1) {
        num = lo_bits(w, 7, 13);
        bank = lo_bits(w, 30, 31);
        ext = ext_allowed ? hi_bits(w, 17, 17) : 0u;
    } else {
        num = lo_bits(w, 0, 6);
        bank = lo_bits(w, 28, 29);
        ext = ext_allowed ? hi_bits(w, 16, 16) : 0u;
    }
    switch (bank | ext << 2) {
    case 0u: return usse_reg(BANK_R, num);
    case 1u: return usse_reg(BANK_O, num);
    case 2u: return usse_reg(BANK_PA, num);
    case 3u: return usse_reg(BANK_SA, num);
    case 4u: return indexed_operand(num);
    case 5u: return num < 64u ? usse_reg(BANK_C, num) : usse_reg(BANK_G, num - 64u);
    case 6u: return usse_reg(BANK_IMM, num);
    default: return internal_operand(num);
    }
}

//@543
Operand internal_operand(uint n)
{
    return usse_reg(BANK_R, INTERNAL_BASE + (n & 3u));
}

/* the operands of the classes that kept their usse layout. they are never doubled, and an internal register is
 * r124 to r127 there: its first 32 bits. idx counts from 1 as in Operand */
Operand usse2_scalar(uint bank, uint num, uint idx)
{
    if (bank == BANK_C) {
        return usse_reg((num & 0x40u) != 0u ? BANK_G : BANK_C, num & 0x3fu);
    }
    if (bank == BANK_IDX) {
        return num >= 1u && num <= 2u ? usse_reg(BANK_IDX, num - 1u) : usse_bad_operand();
    }
    if (idx != 0u) {
        return Operand(num >> 5 & 3u, num & 0x1fu, false, false, idx);
    }
    return usse_reg(bank, num);
}

Operand usse_decode_dst(uvec2 w, bool ext_allowed)
{
    const uint banks[8] = uint[8](BANK_R, BANK_O, BANK_PA, BANK_R, BANK_SA, BANK_C, BANK_IDX, BANK_R);
    uint sel = hi_bits(w, 0, 1) | (ext_allowed ? hi_bits(w, 19, 19) << 2 : 0u);

    return usse2_scalar(banks[sel], lo_bits(w, 21, 27), sel == 3u ? 1u : (sel == 7u ? 2u : 0u));
}

Operand usse_decode_src(uvec2 w, int slot, bool ext_allowed)
{
    const uint banks[8] = uint[8](BANK_R, BANK_O, BANK_PA, BANK_SA, BANK_R, BANK_C, BANK_IMM, BANK_R);
    uint num = slot == 1 ? lo_bits(w, 7, 13) : lo_bits(w, 0, 6);
    uint bank = slot == 1 ? lo_bits(w, 30, 31) : lo_bits(w, 28, 29);
    uint sel = bank | (ext_allowed ? (slot == 1 ? hi_bits(w, 17, 17) : hi_bits(w, 16, 16)) << 2 : 0u);

    return usse2_scalar(banks[sel], num, sel == 4u ? 1u : (sel == 7u ? 2u : 0u));
}

//@end
Operand usse_decode_src0(uvec2 w, int ext_bit)
{
    uint num = lo_bits(w, 14, 20);
    uint bank = hi_bits(w, 2, 2);
    uint ext = ext_bit >= 0 ? bitfieldExtract(w.y, ext_bit, 1) : 0u;

    switch (bank | ext << 1) {
    case 0u: return usse_reg(BANK_R, num);
    case 1u: return usse_reg(BANK_PA, num);
    case 2u: return usse_reg(BANK_O, num);
    default: return usse_reg(BANK_SA, num);
    }
}

Operand usse_format_f16(Operand op)
{
    if (op.bank <= BANK_SA && op.idx == 0u && op.num < INTERNAL_BASE) {
        op.f16 = (op.num >> 6 & 1u) != 0u;
        op.num &= 0x3fu;
    } else if (op.bank <= BANK_SA && op.num >= INTERNAL_BASE) {
        op.f16 = false;
    }
    return op;
}

Operand usse_format_c10_always(Operand op)
{
    if (op.bank <= BANK_SA && op.idx == 0u) {
        op.c10 = (op.num >> 6 & 1u) != 0u;
        if (op.num < INTERNAL_BASE) {
            op.num &= 0x3fu;
        }
    }
    return op;
}

Operand usse_format_c10(Operand op)
{
    return usse_fc_c10 ? usse_format_c10_always(op) : op;
}

/* the c version adds in 64 bits: an index register of 2^31 or more is far out of range there, never a
 * negative step back into the file, so it maps to a number every range check rejects */
int register_index(Operand op, int offset)
{
    uint idx = op.idx != 0u ? usse_idx[op.idx - 1u] : 0u;

//@535
    if (idx >= 0x40000000u) {
        return 0x40000000;
    }
    return int(op.num) + offset + int(idx);
//@543
    if (idx >= 0x20000000u) {
        return 0x40000000;
    }
    return int(op.num) + offset + 2 * int(idx);  /* an index counts 64 bit registers */
//@end
}

/* the slot of usse_c10_alpha (the fourth c10 channel an internal register keeps), -1 for any other operand */
int usse_c10_alpha_slot(Operand op, int offset)
{
    int n = register_index(op, offset);

    if (op.bank != BANK_R || op.f16 || n < int(INTERNAL_BASE) || n >= int(USSE_REGS)) {
        return -1;
    }
    return n - int(INTERNAL_BASE);
}

/* the register files are separate arrays, so every access picks its file with a branch the compiler folds */
/* n is already range checked against the full 128 register file */
/* the slot of register n of a file (bank r, o, pa or sa), or -1 beyond the variant */
int file_slot(uint bank, int n)
{
    if (bank == BANK_R && n >= int(INTERNAL_BASE)) {
        return int(USSE_I) + n - int(INTERNAL_BASE);
    }
    if (n >= int(USSE_FILE)) {
        usse_fail(USSE_ERR_VARIANT);
        return -1;
    }
    return int(bank) * int(USSE_FILE) + n;
}

uint file_load(uint bank, int n)
{
    int slot = file_slot(bank, n);

    return slot < 0 ? 0u : usse_regs[slot];
}

void file_store(uint bank, int n, uint v)
{
    int slot = file_slot(bank, n);

    if (slot >= 0) {
        usse_regs[slot] = v;
    }
}

bool usse_read(Operand op, int offset, out uint res)
{
    int n = register_index(op, offset);

    res = 0u;
    switch (op.bank) {
    case BANK_C:
//@535
        if (n < 0 || n >= 64) {
            return false;
        }
        res = hw_constant(uint(n));
        return true;
    case BANK_G:
//@543
        res = hw_constant(op.num);  /* a constant stays put under a repeat */
        return true;
    case BANK_G:
        if (n != 16) {
            return false;
        }
//@end
        res = n == 16 ? usse_facing : 0u;
        return true;
    case BANK_IMM:
        res = op.num;
        return true;
    case BANK_IDX:
        res = usse_idx[op.num & 1u];
        return true;
    case BANK_BAD:
        return false;
    default:
        if (op.f16) {
            if (n < 0 || n >= 2 * int(USSE_REGS)) {
                return false;
            }
            res = file_load(op.bank, n >> 1) >> (16 * (n & 1)) & 0xffffu;
            return true;
        }
        if (n < 0 || n >= int(USSE_REGS)) {
            return false;
        }
        res = file_load(op.bank, n);
        return true;
    }
}

bool usse_write(Operand op, int offset, uint value)
{
    int n = register_index(op, offset);

    if (op.bank == BANK_IDX) {
        usse_idx[op.num & 1u] = value;
        return true;
    }
    if (op.bank == BANK_G) {
        return true;
    }
    if (op.bank > BANK_SA) {
        return false;
    }
    if (op.f16) {
        if (n < 0 || n >= 2 * int(USSE_REGS)) {
            return false;
        }
        uint shift = 16u * uint(n & 1);

        file_store(op.bank, n >> 1, (file_load(op.bank, n >> 1) & ~(0xffffu << shift)) | (value & 0xffffu) << shift);
        return true;
    }
    if (n < 0 || n >= int(USSE_REGS)) {
        return false;
    }
    file_store(op.bank, n, value);
    return true;
}

bool usse_read_float(Operand op, int offset, out float res)
{
    uint v;

    res = 0.0;
    if (!usse_read(op, offset, v)) {
        return false;
    }
    res = op.f16 ? usse_f16_to_f32(v & 0xffffu) : read_f32(v);
    return true;
}

bool usse_pred3(uint sel)
{
    switch (sel) {
    case 0u: return true;
    case 1u: case 2u: case 3u: case 4u: return usse_p[sel - 1u];
    case 5u: case 6u: return !usse_p[sel - 5u];
    default: return usse_p[0];
    }
}

bool usse_pred2(uint sel)
{
    switch (sel) {
    case 0u: return true;
    case 1u: case 2u: return usse_p[sel - 1u];
    default: return !usse_p[0];
    }
}

int usse_repeat_offset(Repeat rep, int slot, uint n)
{
    if (!rep.moe) {
        return rep.step[slot] * int(n);
    }
    if (usse_moe_swizzle[slot]) {
        return int(usse_moe_swz[slot] >> (2u * (n & 3u)) & 3u) + int(usse_moe_base[slot]);
    }
    return usse_moe_inc[slot] * int(n) + int(usse_moe_base[slot]);
}

Repeat usse_mask_repeat(uvec2 w)
{
    Repeat r = Repeat(0u, 0u, true, int[4](0, 0, 0, 0));
    uint value = hi_bits(w, 12, 15);

    if (h1(w, 21)) {
        r.count = value + 1u;
        r.mask = 0xffffu;
    } else {
        r.count = 4u;
        r.mask = value;
    }
    return r;
}

Repeat usse_float_repeat(uvec2 w)
{
    Repeat r = usse_mask_repeat(w);

    if (r.mask == 0u) {
        r.mask = 1u;
    }
    return r;
}
