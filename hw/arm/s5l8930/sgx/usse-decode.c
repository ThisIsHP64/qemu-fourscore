/*
 * usse operand decoding, register access, predicates and repeats, see usse-internal.h
 */
#include <stddef.h>
#include "usse-internal.h"

/* the hardware constants c0 to c63 (ISA.md "Hardware constants", read back on an sgx545); 4 to 27 are
 * powers of two and filled in by hw_constant. c40 to c43 are the sin/cos series coefficients, of which the
 * table only gives three significant digits */
static const uint32_t hw_constant_bits[64] = {
    [3] = 0x3f800000,
    [28] = 0x402df854, [29] = 0x3ebc5ab2, [30] = 0x3fb504f3, [31] = 0x3f3504f3,
    [32] = 0x3f490fdb, [33] = 0x3fc90fdb, [34] = 0x40490fdb, [35] = 0x3ea2f983,
    [36] = 0x3f22f983, [37] = 0x3fa2f983, [38] = 0x40c90fdb, [39] = 0x37800000,
    [40] = 0x35d00d01, [41] = 0x37b60a63, [42] = 0x398850ac, [43] = 0x3b2a6564, [44] = 0x3caaaaab,
    [45] = 0x3c003c00, [46] = 0x3c003c00, [47] = 0x3c003c00,
    [52] = 0x3f800000, [53] = 0x3f800000, [54] = 0x3f800000, [55] = 0x3f800000,
    [56] = 0xffffffff, [57] = 0xffffffff, [58] = 0xffffffff, [59] = 0xffffffff,
    [60] = 0x7fff7fff, [61] = 0x7fff7fff, [62] = 0x7fff7fff, [63] = 0x7fff7fff,
};

static uint32_t hw_constant(uint32_t n)
{
    if (n >= 4 && n <= 13) {
        return as_bits((float)(1u << (n - 3)));
    }
    if (n >= 14 && n <= 27) {
        return as_bits(1.0f / (float)(1u << (n - 13)));
    }
    return hw_constant_bits[n & 63];
}

void usse_state_init(USSEState *st)
{
    memset(st, 0, offsetof(USSEState, scratch_addr));
    for (int i = 0; i < 4; i++) {
        st->moe_inc[i] = 1;
    }
    st->fc_c10 = true;
}

const char *usse_status_name(USSEStatus status)
{
    switch (status) {
    case USSE_OK:
        return "ok";
    case USSE_ERR_FETCH:
        return "code fetch";
    case USSE_ERR_UNSUPPORTED:
        return "unsupported instruction";
    case USSE_ERR_REGISTER:
        return "register out of range";
    case USSE_ERR_LIMIT:
        return "step limit";
    case USSE_ERR_SAMPLE:
        return "texture sample failed";
    }
    return "unknown";
}

float usse_f16_to_f32(uint16_t h)
{
    uint32_t sign = (uint32_t)(h >> 15) << 31, exp = h >> 10 & 0x1f, man = h & 0x3ff;

    if (exp == 0) {
        float v = ldexpf((float)man, -24);

        return sign ? -v : v;
    }
    if (exp == 31) {
        return as_float(sign | 0x7f800000u | man << 13);
    }
    return as_float(sign | (exp + 112) << 23 | man << 13);
}

uint16_t usse_f32_to_f16(float f, bool round_nearest)
{
    uint32_t v = as_bits(f), sign = v >> 16 & 0x8000;
    int32_t exp = (int32_t)(v >> 23 & 0xff) - 127 + 15;
    uint32_t man = v & 0x7fffff;

    if ((v >> 23 & 0xff) == 0xff) {
        return (uint16_t)(sign | 0x7c00 | (man ? 0x200 : 0));
    }
    if (exp >= 31) {
        return (uint16_t)(sign | (round_nearest ? 0x7c00 : 0x7bff));
    }
    if (exp <= 0) {
        /* f16 denormals: shift the implicit one in */
        if (exp < -10) {
            return (uint16_t)sign;
        }
        man |= 0x800000;
        uint32_t shift = (uint32_t)(14 - exp);
        uint32_t half = man >> shift;

        if (round_nearest) {
            uint32_t rem = man & ((1u << shift) - 1), mid = 1u << (shift - 1);

            if (rem > mid || (rem == mid && (half & 1))) {
                half++;
            }
        }
        return (uint16_t)(sign | half);
    }
    uint32_t out = sign | (uint32_t)exp << 10 | man >> 13;

    if (round_nearest) {
        uint32_t rem = man & 0x1fff;

        if (rem > 0x1000 || (rem == 0x1000 && (out & 1))) {
            out++;  /* a carry into the exponent is the correct rounding */
        }
    }
    return (uint16_t)out;
}

Operand usse_bad_operand(void)
{
    return (Operand){ .bank = BANK_BAD };
}

/* an indexed operand: number = bank (2 bits) | index register (1 bit) | offset (4 bits) */
static Operand indexed_operand(uint32_t num)
{
    static const Bank banks[4] = { BANK_R, BANK_O, BANK_PA, BANK_SA };

    return (Operand){ .bank = banks[num >> 5 & 3], .num = num & 0xf, .idx = (uint8_t)((num >> 4 & 1) + 1) };
}

static Operand internal_operand(uint32_t n)
{
    return (Operand){ .bank = BANK_R, .num = INTERNAL_BASE + (n & 3) };
}

static Operand reg(Bank bank, uint32_t num)
{
    return (Operand){ .bank = bank, .num = num };
}

Operand usse_decode_dst(uint64_t w, bool ext_allowed)
{
    uint32_t num = LO(w, 21, 27);
    uint32_t bank = HI(w, 0, 1);
    uint32_t ext = ext_allowed ? H1(w, 19) : 0;

    switch (bank | ext << 2) {
    case 0:
        return reg(BANK_R, num);
    case 1:
        return reg(BANK_O, num);
    case 2:
        return reg(BANK_PA, num);
    case 3:
        return indexed_operand(num);
    case 4:
        return reg(BANK_SA, num);
    case 5:
        return num >= 0x40 ? reg(BANK_G, num - 0x40) : usse_bad_operand();
    case 6:
        return num >= 1 && num <= 2 ? reg(BANK_IDX, num - 1) : usse_bad_operand();
    default:
        return internal_operand(num);
    }
}

Operand usse_decode_src(uint64_t w, int slot, bool ext_allowed)
{
    uint32_t num, bank, ext;

    if (slot == 1) {
        num = LO(w, 7, 13);
        bank = LO(w, 30, 31);
        ext = ext_allowed ? H1(w, 17) : 0;
    } else {
        num = LO(w, 0, 6);
        bank = LO(w, 28, 29);
        ext = ext_allowed ? H1(w, 16) : 0;
    }
    switch (bank | ext << 2) {
    case 0:
        return reg(BANK_R, num);
    case 1:
        return reg(BANK_O, num);
    case 2:
        return reg(BANK_PA, num);
    case 3:
        return reg(BANK_SA, num);
    case 4:
        return indexed_operand(num);
    case 5:
        return num < 64 ? reg(BANK_C, num) : reg(BANK_G, num - 64);
    case 6:
        return reg(BANK_IMM, num);
    default:
        return internal_operand(num);
    }
}

Operand usse_decode_src0(uint64_t w, int ext_bit)
{
    uint32_t num = LO(w, 14, 20);
    uint32_t bank = H1(w, 2);
    uint32_t ext = ext_bit >= 0 ? H1(w, ext_bit) : 0;

    switch (bank | ext << 1) {
    case 0:
        return reg(BANK_R, num);
    case 1:
        return reg(BANK_PA, num);
    case 2:
        return reg(BANK_O, num);
    default:
        return reg(BANK_SA, num);
    }
}

/* format select: register operands get a 6 bit number and bit 6 as the f16 flag; an f16 register's number
 * then counts 16 bit halves. indexed, constant, immediate and internal operands keep their field */
Operand usse_format_f16(Operand op)
{
    if (op.bank <= BANK_SA && !op.idx && op.num < INTERNAL_BASE) {
        op.f16 = op.num >> 6 & 1;
        op.num &= 0x3f;
    } else if (op.bank <= BANK_SA && op.num >= INTERNAL_BASE) {
        op.f16 = false;  /* internal registers: the flag only, no halves */
    }
    return op;
}

/* format control of the fixed point classes: while the c10 enable is on, register operands carry a 6 bit
 * number and a c10 flag in bit 6; the internal registers r124 to r127 keep their whole field and read as
 * c10 (the compiler emits a c10 internal register that way) */
Operand usse_format_c10(const USSEState *st, Operand op)
{
    if (!st->fc_c10) {
        return op;
    }
    /* on usse2 only the temporaries have internal registers on top: 124 to 127 of another bank are flagged */
    if (st->usse2 && op.bank != BANK_R && op.bank <= BANK_SA && !op.idx && op.num >= INTERNAL_BASE) {
        op.c10 = true;
        op.num &= 0x3f;
        return op;
    }
    return usse_format_c10_always(op);
}

Operand usse_format_c10_always(Operand op)
{
    if (op.bank <= BANK_SA && !op.idx) {
        op.c10 = op.num >> 6 & 1;
        if (op.num < INTERNAL_BASE) {
            op.num &= 0x3f;
        }
    }
    return op;
}

static uint32_t *reg_file(USSEState *st, Bank bank)
{
    switch (bank) {
    case BANK_R:
        return st->r;
    case BANK_O:
        return st->o;
    case BANK_PA:
        return st->pa;
    case BANK_SA:
        return st->sa;
    default:
        return NULL;
    }
}

/* special registers: g16 b0 is set for a primitive counter clockwise in memory (gl_FrontFacing is
 * `test.and.ne p0, g16, #1` then a sign from sa5, +1 for a framebuffer object, saying which is front). g17 is the per instance
 * stride of local memory, which this model keeps private per instance (usse_exec_ld), so it reads 0 like
 * the others it does not model */
#define SPECIAL_FACING 16

static uint32_t special_register(const USSEState *st, uint32_t n)
{
    return n == SPECIAL_FACING ? st->facing : 0;
}

static int64_t register_index(const USSEState *st, Operand op, int32_t offset)
{
    /* an usse2 index counts 64 bit registers */
    return (int64_t)op.num + offset + (op.idx ? (int64_t)st->idx[op.idx - 1] << st->usse2 : 0);
}

int16_t *usse_c10_alpha(USSEState *st, Operand op, int32_t offset)
{
    int64_t n = register_index(st, op, offset);

    if (op.bank != BANK_R || op.f16 || n < INTERNAL_BASE || n >= USSE_REGS) {
        return NULL;
    }
    return &st->c10_alpha[n - INTERNAL_BASE];
}

bool usse_read(USSEState *st, Operand op, int32_t offset, uint32_t *out)
{
    int64_t n = register_index(st, op, offset);
    uint32_t *file;

    switch (op.bank) {
    case BANK_C:
        if (st->usse2) {
            *out = usse2_constant(op.num);  /* a constant stays put under a repeat */
            return true;
        }
        if (n < 0 || n >= 64) {
            return false;
        }
        *out = hw_constant((uint32_t)n);
        return true;
    case BANK_G:
        if (st->usse2 && n != SPECIAL_FACING) {
            return false;  /* what the other special registers of the sgx543 hold is not known */
        }
        *out = special_register(st, (uint32_t)n);
        return true;
    case BANK_IMM:
        *out = op.num;
        return true;
    case BANK_IDX:
        *out = st->idx[op.num & 1];
        return true;
    case BANK_BAD:
        return false;
    default:
        file = reg_file(st, op.bank);
        if (op.f16) {
            if (n < 0 || n >= 2 * USSE_REGS) {
                return false;
            }
            *out = file[n >> 1] >> (16 * (n & 1)) & 0xffff;
            return true;
        }
        if (n < 0 || n >= USSE_REGS) {
            return false;
        }
        *out = file[n];
        return true;
    }
}

bool usse_write(USSEState *st, Operand op, int32_t offset, uint32_t value)
{
    int64_t n = register_index(st, op, offset);
    uint32_t *file;

    if (op.bank == BANK_IDX) {
        st->idx[op.num & 1] = value;
        return true;
    }
    if (op.bank == BANK_G) {
        return true;  /* special registers ignore writes in this model */
    }
    file = reg_file(st, op.bank);
    if (!file) {
        return false;
    }
    if (op.f16) {
        if (n < 0 || n >= 2 * USSE_REGS) {
            return false;
        }
        uint32_t shift = 16 * (uint32_t)(n & 1);

        file[n >> 1] = (file[n >> 1] & ~(0xffffu << shift)) | (value & 0xffff) << shift;
        return true;
    }
    if (n < 0 || n >= USSE_REGS) {
        return false;
    }
    file[n] = value;
    return true;
}

bool usse_read_float(USSEState *st, Operand op, int32_t offset, float *out)
{
    uint32_t v;

    if (!usse_read(st, op, offset, &v)) {
        return false;
    }
    if (op.f16 && op.bank <= BANK_SA) {
        *out = usse_f16_to_f32((uint16_t)v);
    } else if (op.f16) {
        /* an f16 constant or immediate reads its low half */
        *out = usse_f16_to_f32((uint16_t)v);
    } else {
        *out = read_f32(v);
    }
    return true;
}

bool usse_pred3(const USSEState *st, uint32_t sel)
{
    switch (sel) {
    case 0:
        return true;
    case 1 ... 4:
        return st->p[sel - 1];
    case 5:
    case 6:
        return !st->p[sel - 5];
    default:
        /* pn, the per instance predicate: p0 is what the compiler leaves in it */
        return st->p[0];
    }
}

bool usse_pred2(const USSEState *st, uint32_t sel)
{
    switch (sel) {
    case 0:
        return true;
    case 1 ... 2:
        return st->p[sel - 1];
    default:
        return !st->p[0];
    }
}

int32_t usse_repeat_offset(const USSEState *st, const Repeat *rep, int slot, uint32_t n)
{
    if (!rep->moe) {
        return rep->step[slot] * (int32_t)n;
    }
    if (st->moe_swizzle[slot]) {
        return (int32_t)(st->moe_swz[slot] >> (2 * (n & 3)) & 3) + (int32_t)st->moe_base[slot];
    }
    return st->moe_inc[slot] * (int32_t)n + (int32_t)st->moe_base[slot];
}

/*
 * hw 0/2/3/4 on the 535 use the rcnt encoding of every other class, not the 545's h12-13 count with
 * h15/h14/h8 increments: the driver's compiler sets h12 on every single float op (mask 1), and
 * gl_FrontFacing's `(p0) fdp r0, -c52, c52` only gives the -1 the program tests for, and gl_FragCoord's
 * `fmad pa1, pa1, sa6.f16.lo, sa6.f16.hi` only leaves z in pa2, when they run once. a mask of 0 runs once
 * like the other classes' default
 */
Repeat usse_float_repeat(uint64_t w)
{
    Repeat r = usse_mask_repeat(w);

    if (!r.mask) {
        r.mask = 1;
    }
    return r;
}

/* rcnt classes: h21 set gives a count in h12-15, clear a mask over four iterations (bit n runs
 * iteration n); operands step through the moe state */
Repeat usse_mask_repeat(uint64_t w)
{
    Repeat r = { .moe = true };
    uint32_t value = HI(w, 12, 15);

    if (H1(w, 21)) {
        r.count = value + 1;
        r.mask = 0xffff;
    } else {
        r.count = 4;
        r.mask = value;
    }
    return r;
}
