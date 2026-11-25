/*
 * usse shader interpreter for the sgx535, see usse-exec.h
 */
#include <math.h>
#include <string.h>
#include "usse-exec.h"

#define BITS(w, lo, hi) ((uint32_t)(((w) >> (lo)) & ((1ull << ((hi) - (lo) + 1)) - 1)))
#define LO(w, a, b) BITS(w, a, b)
#define HI(w, a, b) BITS(w, 32 + (a), 32 + (b))
#define H1(w, a) HI(w, a, a)
#define L1(w, a) LO(w, a, a)

#define INTERNAL_BASE 124
#define MAX_REPEAT 16

typedef enum Bank { BANK_R, BANK_O, BANK_PA, BANK_SA, BANK_C, BANK_IMM, BANK_BAD } Bank;

typedef struct Operand {
    Bank bank;
    uint32_t num;
    bool c10;  /* per operand format flag of the fixed point classes */
    uint8_t idx;  /* 1 or 2 when the operand is bank[idxN + num], 0 otherwise */
} Operand;

static const uint32_t hw_constant_bits[64] = {
    [3] = 0x3f800000,
    [28] = 0x402df854, [29] = 0x3ebc5ab2, [30] = 0x3fb504f3, [31] = 0x3f3504f3,
    [32] = 0x3f490fdb, [33] = 0x3fc90fdb, [34] = 0x40490fdb, [35] = 0x3ea2f983,
    [36] = 0x3f22f983, [37] = 0x3fa2f983, [38] = 0x40c90fdb, [39] = 0x37800000,
    [40] = 0x35d00d01, [44] = 0x3caaaaab,
    [45] = 0x3c003c00, [46] = 0x3c003c00, [47] = 0x3c003c00,
    [52] = 0x3f800000, [53] = 0x3f800000, [54] = 0x3f800000, [55] = 0x3f800000,
    [56] = 0xffffffff, [57] = 0xffffffff, [58] = 0xffffffff, [59] = 0xffffffff,
    [60] = 0x7fff7fff, [61] = 0x7fff7fff, [62] = 0x7fff7fff, [63] = 0x7fff7fff,
};

static inline float as_float(uint32_t v)
{
    float f;
    memcpy(&f, &v, sizeof(f));
    return f;
}

static inline uint32_t as_bits(float f)
{
    uint32_t v;
    memcpy(&v, &f, sizeof(v));
    return v;
}

static inline int32_t sign_extend_bits(uint32_t v, int bits)
{
    return (int32_t)(v << (32 - bits)) >> (32 - bits);
}

static uint32_t hw_constant(uint32_t n, bool *ok)
{
    /* constants 4 to 27 are powers of two, the rest come from the table */
    if (n >= 4 && n <= 13) {
        return as_bits((float)(1u << (n - 3)));
    }
    if (n >= 14 && n <= 27) {
        return as_bits(1.0f / (float)(1u << (n - 13)));
    }
    if (n >= 40 && n <= 43) {
        *ok = false;  /* sin/cos series coefficients, only two are known exactly */
        return 0;
    }
    return hw_constant_bits[n];
}

void usse_state_init(USSEState *st)
{
    memset(st, 0, sizeof(*st));
    for (int i = 0; i < 4; i++) {
        st->moe_inc[i] = 1;
    }
}

bool usse_insn_is_end(uint64_t w)
{
    uint32_t op = HI(w, 27, 31);

    switch (op) {
    case 0x1b:  /* fdual has no end bit, h18 is part of its primary op */
    case 0x07:  /* efo has none either */
    case 0x08:  /* a pck with h18 set runs on into the vertex shader that follows it in the capture */
        return false;
    case 0x1f: {
        uint32_t group = HI(w, 20, 22);

        if (group == 0) {
            return HI(w, 6, 8) == 5 && H1(w, 18);
        }
        if (group == 1) {
            return false;
        }
        if ((group & 3) == 2) {
            uint32_t sub = HI(w, 24, 26);

            return (sub == 3 || sub == 4) && H1(w, 18);
        }
        if ((group & 3) == 3) {
            return H1(w, 18);
        }
        return HI(w, 24, 26) == 2 && H1(w, 18) == 0 && H1(w, 19);  /* phas end */
    }
    case 0x09:
    case 0x0f:
        return false;
    default:
        return H1(w, 18);
    }
}

USSEStatus usse_program_load(USSEProgram *prog, const SGXMem *mem, uint32_t code_va)
{
    prog->count = 0;
    while (prog->count < USSE_MAX_INSNS) {
        uint64_t w;

        if (!sgx_mem_read(mem, code_va + prog->count * 8, &w, sizeof(w))) {
            return USSE_ERR_FETCH;
        }
        prog->insn[prog->count++] = w;
        if (usse_insn_is_end(w)) {
            return USSE_OK;
        }
    }
    return USSE_ERR_FETCH;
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
    }
    return "unknown";
}

/* operand decoding; the numbering follows tools/fourscore_tools/usse.py */

static Operand bad_operand(void)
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

static Operand decode_dst(uint64_t w, bool ext_allowed)
{
    uint32_t num = LO(w, 21, 27);
    uint32_t bank = HI(w, 0, 1);
    uint32_t ext = ext_allowed ? H1(w, 19) : 0;

    switch (bank | ext << 2) {
    case 0:
        return (Operand){ BANK_R, num, false, 0 };
    case 1:
        return (Operand){ BANK_O, num, false, 0 };
    case 2:
        return (Operand){ BANK_PA, num, false, 0 };
    case 3:
        return indexed_operand(num);
    case 4:
        return (Operand){ BANK_SA, num, false, 0 };
    case 7:
        return internal_operand(num);
    default:
        return bad_operand();  /* special and index register destinations */
    }
}

static Operand decode_src(uint64_t w, int slot, bool ext_allowed)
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
        return (Operand){ BANK_R, num, false, 0 };
    case 1:
        return (Operand){ BANK_O, num, false, 0 };
    case 2:
        return (Operand){ BANK_PA, num, false, 0 };
    case 3:
        return (Operand){ BANK_SA, num, false, 0 };
    case 4:
        return indexed_operand(num);
    case 5:
        return num < 64 ? (Operand){ BANK_C, num, false, 0 } : bad_operand();
    case 6:
        return (Operand){ BANK_IMM, num, false, 0 };
    case 7:
        return internal_operand(num);
    default:
        return bad_operand();
    }
}

static Operand decode_src0(uint64_t w, int ext_bit)
{
    uint32_t num = LO(w, 14, 20);
    uint32_t bank = H1(w, 2);
    uint32_t ext = ext_bit >= 0 ? H1(w, ext_bit) : 0;

    switch (bank | ext << 1) {
    case 0:
        return (Operand){ BANK_R, num, false, 0 };
    case 1:
        return (Operand){ BANK_PA, num, false, 0 };
    case 2:
        return (Operand){ BANK_O, num, false, 0 };
    default:
        return (Operand){ BANK_SA, num, false, 0 };
    }
}

/* fixed point classes carry a 6 bit number and a c10 flag in bit 6 of register operands; the internal
 * registers r124 to r127 keep their whole field and read as c10 */
static Operand fixed_point(Operand op)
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

static bool read_operand(USSEState *st, Operand op, int32_t offset, uint32_t *out)
{
    int64_t n = (int64_t)op.num + offset + (op.idx ? st->idx[op.idx - 1] : 0);
    uint32_t *file;
    bool ok = true;

    switch (op.bank) {
    case BANK_C:
        if (n < 0 || n >= 64) {
            return false;
        }
        *out = hw_constant((uint32_t)n, &ok);
        return ok;
    case BANK_IMM:
        *out = (uint32_t)op.num;
        return true;
    case BANK_BAD:
        return false;
    default:
        file = reg_file(st, op.bank);
        if (n < 0 || n >= USSE_REGS) {
            return false;
        }
        *out = file[n];
        return true;
    }
}

static bool write_operand(USSEState *st, Operand op, int32_t offset, uint32_t value)
{
    int64_t n = (int64_t)op.num + offset + (op.idx ? st->idx[op.idx - 1] : 0);
    uint32_t *file = reg_file(st, op.bank);

    if (!file || n < 0 || n >= USSE_REGS) {
        return false;
    }
    file[n] = value;
    return true;
}

static bool pred3_ok(const USSEState *st, uint32_t sel)
{
    switch (sel) {
    case 0:
    case 7:
        return true;
    case 1 ... 4:
        return st->p[sel - 1];
    default:
        return !st->p[sel - 5];
    }
}

static bool pred2_ok(const USSEState *st, uint32_t sel)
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

static float apply_mods(uint32_t bits, bool neg, bool abs)
{
    float v = as_float(bits);

    if (abs) {
        v = fabsf(v);
    }
    return neg ? -v : v;
}

typedef struct Repeat {
    uint32_t count;
    int32_t step[4];  /* dst, src0, src1, src2 per iteration */
} Repeat;

/* the repeat of the float classes: moe steps every operand by the smlsi increments, otherwise the
 * inc bits step a source by one; the destination steps on every iteration */
static Repeat float_repeat(const USSEState *st, uint64_t w)
{
    Repeat r = { .count = HI(w, 12, 13) + 1 };

    if (H1(w, 21)) {
        for (int i = 0; i < 4; i++) {
            r.step[i] = st->moe_inc[i];
        }
    } else {
        r.step[0] = 1;
        r.step[1] = H1(w, 15);
        r.step[2] = H1(w, 14);
        r.step[3] = H1(w, 8);
    }
    return r;
}

static USSEStatus exec_float(USSEState *st, uint64_t w, uint32_t op)
{
    uint32_t sub = HI(w, 9, 10);
    Repeat rep;
    Operand dst, s0 = { .bank = BANK_BAD }, s1, s2;
    bool neg1 = H1(w, 5), abs1 = H1(w, 6), neg2 = H1(w, 3), abs2 = H1(w, 4), abs0 = H1(w, 7);
    uint32_t internal = 0;

    if (!pred3_ok(st, HI(w, 24, 26))) {
        return USSE_OK;
    }
    if (H1(w, 22)) {
        return USSE_ERR_UNSUPPORTED;  /* f16 operands */
    }
    if (op == 0x02 && sub == 0 && L1(w, 14)) {
        return USSE_ERR_UNSUPPORTED;  /* fdpc */
    }
    if (op == 0x02 && sub > 1) {
        return USSE_ERR_UNSUPPORTED;
    }
    if (op == 0x03 || op == 0x04) {
        return USSE_ERR_UNSUPPORTED;  /* min/max and derivatives */
    }
    rep = float_repeat(st, w);
    dst = decode_dst(w, !(op == 0x02 && sub == 1));
    s1 = decode_src(w, 1, true);
    s2 = decode_src(w, 2, true);
    if (op == 0x00 && sub != 3) {
        s0 = decode_src0(w, -1);
    } else if (op == 0x02 && sub == 1) {
        s0 = decode_src0(w, -1);
        internal = H1(w, 19);
    }
    if (dst.bank == BANK_BAD || s1.bank == BANK_BAD || s2.bank == BANK_BAD) {
        return USSE_ERR_UNSUPPORTED;
    }

    if (op == 0x02) {
        float acc0 = 0.0f, acc1 = 0.0f;

        for (uint32_t n = 0; n < rep.count; n++) {
            uint32_t a, b, c = 0;

            if (sub == 1) {
                if (!read_operand(st, s0, rep.step[1] * n, &a)) {
                    return USSE_ERR_REGISTER;
                }
                if (!read_operand(st, s1, rep.step[2] * n, &b) ||
                    !read_operand(st, s2, rep.step[3] * n, &c)) {
                    return USSE_ERR_REGISTER;
                }
                float x = apply_mods(a, false, abs0);
                float p0 = x * apply_mods(b, neg1, abs1);
                float p1 = x * apply_mods(c, neg2, abs2);
                acc0 += p0;
                acc1 += p1;
            } else {
                if (!read_operand(st, s1, rep.step[2] * n, &a) ||
                    !read_operand(st, s2, rep.step[3] * n, &b)) {
                    return USSE_ERR_REGISTER;
                }
                float p0 = apply_mods(a, neg1, abs1) * apply_mods(b, neg2, abs2);
                acc0 += p0;
            }
        }
        if (!write_operand(st, dst, rep.step[0] * (rep.count - 1), as_bits(acc0))) {
            return USSE_ERR_REGISTER;
        }
        if (sub == 1) {
            st->r[INTERNAL_BASE + internal] = as_bits(acc1);
        }
        return USSE_OK;
    }

    for (uint32_t n = 0; n < rep.count; n++) {
        uint32_t a = 0, b, c;
        float x = 0.0f, y, z, res;

        if (op == 0x00 && sub != 3 && !read_operand(st, s0, rep.step[1] * n, &a)) {
            return USSE_ERR_REGISTER;
        }
        if (!read_operand(st, s1, rep.step[2] * n, &b) || !read_operand(st, s2, rep.step[3] * n, &c)) {
            return USSE_ERR_REGISTER;
        }
        x = apply_mods(a, false, abs0);
        y = apply_mods(b, neg1, abs1);
        z = apply_mods(c, neg2, abs2);
        switch (sub) {
        case 0: {  /* fmad: the product is rounded before the add */
            volatile float p = x * y;
            res = p + z;
            break;
        }
        case 1:  /* fadm */
            res = (x + y) * z;
            break;
        case 2: {  /* fmsa */
            volatile float p = y * z;
            res = x * x + p;
            break;
        }
        default:  /* fsubflr: src1 - floor(src2) */
            res = y - floorf(z);
            break;
        }
        if (!write_operand(st, dst, rep.step[0] * n, as_bits(res))) {
            return USSE_ERR_REGISTER;
        }
    }
    return USSE_OK;
}

/* repeat of the move and pack classes: rcnt gives a count, otherwise a mask over four iterations */
static USSEStatus iterate_mask(USSEState *st, uint64_t w, uint32_t *count, uint32_t *mask)
{
    uint32_t value = HI(w, 12, 15);

    if (H1(w, 21)) {
        *count = value + 1;
        *mask = 0xffff;
    } else {
        *count = 4;
        *mask = value;
    }
    (void)st;
    return USSE_OK;
}

static USSEStatus exec_move(USSEState *st, uint64_t w)
{
    Operand dst, src;
    uint32_t count, mask;

    if (!pred3_ok(st, HI(w, 24, 26))) {
        return USSE_OK;
    }
    if (HI(w, 8, 10) != 0) {
        return USSE_ERR_UNSUPPORTED;  /* movc and op0xf3 */
    }
    dst = decode_dst(w, true);
    src = decode_src(w, 1, true);
    if (dst.bank == BANK_BAD || src.bank == BANK_BAD) {
        return USSE_ERR_UNSUPPORTED;
    }
    iterate_mask(st, w, &count, &mask);
    for (uint32_t n = 0; n < count; n++) {
        uint32_t v;

        if (!(mask >> n & 1)) {
            continue;
        }
        /* constants and immediates do not step: the clip program fills o2 and o3 with c3 in one repeat */
        int32_t src_step = src.bank == BANK_C || src.bank == BANK_IMM ? 0 : st->moe_inc[2];

        if (!read_operand(st, src, src_step * (int32_t)n, &v) ||
            !write_operand(st, dst, st->moe_inc[0] * (int32_t)n, v)) {
            return USSE_ERR_REGISTER;
        }
    }
    return USSE_OK;
}

/*
 * pck.u8.u8: byte shuffle. the enabled destination bytes, from low to high, take src1, src2, src1, src2
 * (each its own byte lane) and the disabled bytes keep their old value; the text label shader builds
 * luminance, luminance, luminance, alpha out of a two channel texel with two of these
 */
static USSEStatus exec_pck_u8(USSEState *st, uint64_t w)
{
    uint32_t dmask = HI(w, 2, 5), lane[2] = { LO(w, 16, 17), LO(w, 14, 15) };
    Operand dst = decode_dst(w, true), src[2] = { decode_src(w, 1, true), decode_src(w, 2, true) };
    uint32_t val[2], out;
    uint32_t taken = 0;

    if (H1(w, 21) || L1(w, 18) || LO(w, 19, 20) != 0 || dst.bank == BANK_BAD || src[0].bank == BANK_BAD ||
        src[1].bank == BANK_BAD) {
        return USSE_ERR_UNSUPPORTED;
    }
    if (!read_operand(st, src[0], 0, &val[0]) || !read_operand(st, src[1], 0, &val[1]) ||
        !read_operand(st, dst, 0, &out)) {
        return USSE_ERR_REGISTER;
    }
    for (uint32_t byte = 0; byte < 4; byte++) {
        uint32_t which = taken & 1, v = val[which] >> (8 * lane[which]) & 0xff;

        if (!(dmask >> byte & 1)) {
            continue;
        }
        out = (out & ~(0xffu << (8 * byte))) | v << (8 * byte);
        taken++;
    }
    return write_operand(st, dst, 0, out) ? USSE_OK : USSE_ERR_REGISTER;
}

static USSEStatus exec_pck(USSEState *st, uint64_t w)
{
    uint32_t src_fmt = HI(w, 9, 11), dst_fmt = HI(w, 6, 8);
    uint32_t lane = LO(w, 16, 17);
    bool scale = L1(w, 18);
    Operand dst, src;
    uint32_t count, mask;

    if (!pred3_ok(st, HI(w, 24, 26))) {
        return USSE_OK;
    }
    if (src_fmt == 0 && dst_fmt == 0) {
        return exec_pck_u8(st, w);
    }
    if (src_fmt != 0 || dst_fmt != 6 || HI(w, 2, 5) != 15 || LO(w, 19, 20) != 0) {
        return USSE_ERR_UNSUPPORTED;  /* only u8 to f32 is modelled */
    }
    dst = decode_dst(w, true);
    src = decode_src(w, 1, true);
    if (dst.bank == BANK_BAD || src.bank == BANK_BAD) {
        return USSE_ERR_UNSUPPORTED;
    }
    iterate_mask(st, w, &count, &mask);
    if (!H1(w, 21)) {
        /* the pack default is a single iteration */
        count = mask ? 4 : 1;
        mask = mask ? mask : 1;
    }
    for (uint32_t n = 0; n < count; n++) {
        uint32_t v;
        float f;

        if (!(mask >> n & 1)) {
            continue;
        }
        if (!read_operand(st, src, st->moe_inc[2] * (int32_t)n, &v)) {
            return USSE_ERR_REGISTER;
        }
        f = (float)(v >> (8 * lane) & 0xff);
        if (scale) {
            f /= 255.0f;
        }
        if (!write_operand(st, dst, st->moe_inc[0] * (int32_t)n, as_bits(f))) {
            return USSE_ERR_REGISTER;
        }
    }
    return USSE_OK;
}

/*
 * efo. the multiplier and adder buses are numbered s0, s1, s2 in the reference, but the vertex
 * programs of the capture only compute a sane clip w when the shared multiplicand (the vertex
 * component, text operand src0) is bus s2 and the matrix entries are s0 and s1 (text src1 and src2)
 */
static USSEStatus exec_efo(USSEState *st, uint64_t w)
{
    Operand dst = decode_dst(w, false);
    Operand t0 = decode_src0(w, 6);
    Operand t1 = decode_src(w, 1, false);
    Operand t2 = decode_src(w, 2, false);
    uint32_t a, b, c, d_sel, i_sel, a_sel, m_sel;
    float s0, s1, s2, i0, i1, m0, m1, a0, a1, dv = 0.0f;
    bool wi0 = H1(w, 10), wi1 = H1(w, 9);

    if (!pred2_ok(st, HI(w, 24, 25))) {
        return USSE_OK;
    }
    if (HI(w, 12, 13) != 0 || H1(w, 8)) {
        return USSE_ERR_UNSUPPORTED;
    }
    if (H1(w, 7)) {
        t2 = decode_src(w, 2, true);
    }
    if (dst.bank == BANK_BAD || t1.bank == BANK_BAD || t2.bank == BANK_BAD) {
        return USSE_ERR_UNSUPPORTED;
    }
    if (!read_operand(st, t0, 0, &a) || !read_operand(st, t1, 0, &b) || !read_operand(st, t2, 0, &c)) {
        return USSE_ERR_REGISTER;
    }
    s2 = apply_mods(a, H1(w, 5), false);
    s0 = apply_mods(b, H1(w, 4), false);
    s1 = apply_mods(c, H1(w, 3), false);
    i0 = as_float(st->r[INTERNAL_BASE]);
    i1 = as_float(st->r[INTERNAL_BASE + 1]);
    d_sel = HI(w, 20, 21);
    i_sel = HI(w, 18, 19);
    a_sel = HI(w, 16, 17);
    m_sel = HI(w, 14, 15);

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
        a0 = m0 + m1;
        a1 = i1 + i0;
        break;
    case 1:
        a0 = m0 + s0;
        a1 = i1 + i0;
        break;
    case 2:
        a0 = m0 + i0;
        a1 = i1 + m1;
        break;
    default:
        a0 = s0 + (H1(w, 26) ? -s2 : s2);
        a1 = s1 + s2;
        break;
    }
    if (a_sel != 3 && H1(w, 26)) {
        return USSE_ERR_UNSUPPORTED;  /* a0rneg is only known for the s0 + s2 adder */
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
    if (!write_operand(st, dst, 0, as_bits(dv))) {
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
        st->r[INTERNAL_BASE] = as_bits(i0);
    }
    if (wi1) {
        st->r[INTERNAL_BASE + 1] = as_bits(i1);
    }
    return USSE_OK;
}

/* sop2 on u8x4 operands: rgb in bytes 0 to 2, alpha in byte 3 */

/* truncating a * b / 255: it matches the cpu compositor's output of the lock screen best (97 to 99 percent of
 * pixels exact, the rest one level off) and the reference's 0x80 * 0x40 = 0x20; the hardware rule is not settled */
static uint32_t mul255(uint32_t a, uint32_t b)
{
    return a * b / 255;
}

static uint32_t sop_combine(uint32_t op, uint32_t a, uint32_t b)
{
    switch (op) {
    case 0:
        return a + b > 255 ? 255 : a + b;
    case 1:
        return a > b ? a - b : 0;
    case 2:
        return a < b ? a : b;
    default:
        return a > b ? a : b;
    }
}

/* factor for a colour channel: sel 0 zero, 1 s1, 2 s2, 3 s1a, 4 s2a, 5 alpha saturate */
static bool sop2_factor(uint32_t sel, bool comp, uint32_t s1c, uint32_t s2c, uint32_t s1a, uint32_t s2a,
                        uint32_t *out)
{
    uint32_t f;

    switch (sel) {
    case 0:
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

/* reads a fixed point operand as four channels 0 to 255: bytes for u8, signed 10 bit channels
 * (255 is 1.0) clamped to a byte for c10, whose alpha is channel 0 */
static bool fetch_color(USSEState *st, Operand op, uint32_t c[4])
{
    uint32_t v;

    if (!read_operand(st, op, 0, &v)) {
        return false;
    }
    if (op.c10) {
        for (int i = 0; i < 3; i++) {
            int32_t ch = sign_extend_bits(v >> (10 * i) & 0x3ff, 10);

            c[i] = ch < 0 ? 0 : (ch > 255 ? 255 : (uint32_t)ch);
        }
        c[3] = c[0];
    } else {
        for (int i = 0; i < 4; i++) {
            c[i] = v >> (8 * i) & 0xff;
        }
    }
    return true;
}

static uint32_t pack_u8(const uint32_t c[4])
{
    return c[0] | c[1] << 8 | c[2] << 16 | c[3] << 24;
}

static USSEStatus exec_sop2(USSEState *st, uint64_t w)
{
    Operand dst = fixed_point(decode_dst(w, true));
    Operand src1 = fixed_point(decode_src(w, 1, true));
    Operand src2 = fixed_point(decode_src(w, 2, true));
    uint32_t c1 = (uint32_t)(BITS(w, 38, 40) | BITS(w, 56, 56) << 3);
    uint32_t c2 = (uint32_t)(BITS(w, 35, 37) | BITS(w, 47, 47) << 3);
    uint32_t a1 = (uint32_t)(BITS(w, 52, 53) | BITS(w, 43, 43) << 2);
    uint32_t a2 = (uint32_t)(BITS(w, 41, 42) | BITS(w, 34, 34) << 2);
    uint32_t cop = LO(w, 18, 19), aop = LO(w, 16, 17);
    uint32_t s1[4], s2[4], out[4];

    if (!pred2_ok(st, HI(w, 25, 26))) {
        return USSE_OK;
    }
    if (HI(w, 12, 14) != 0 || L1(w, 14) || dst.bank == BANK_BAD || src1.bank == BANK_BAD ||
        src2.bank == BANK_BAD || dst.c10) {
        return USSE_ERR_UNSUPPORTED;  /* repeats, alpha negate and c10 destinations */
    }
    if (!fetch_color(st, src1, s1) || !fetch_color(st, src2, s2)) {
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
    for (int i = 0; i < 4; i++) {
        uint32_t f1, f2;

        if (i < 3) {
            if (!sop2_factor(c1 & 7, c1 >> 3, s1[i], s2[i], s1[3], s2[3], &f1) ||
                !sop2_factor(c2 & 7, c2 >> 3, s1[i], s2[i], s1[3], s2[3], &f2)) {
                return USSE_ERR_UNSUPPORTED;
            }
            out[i] = sop_combine(cop, mul255(s1[i], f1), mul255(s2[i], f2));
        } else {
            /* alpha selects are zero, s1a, s2a, k18 / k19 (not modelled) */
            static const uint32_t map[4] = { 0, 3, 4, 8 };
            uint32_t m1 = map[a1 & 3], m2 = map[a2 & 3];

            if (m1 == 8 || m2 == 8 ||
                !sop2_factor(m1, a1 >> 2, 0, 0, s1[3], s2[3], &f1) ||
                !sop2_factor(m2, a2 >> 2, 0, 0, s1[3], s2[3], &f2)) {
                return USSE_ERR_UNSUPPORTED;
            }
            out[3] = sop_combine(aop, mul255(s1[3], f1), mul255(s2[3], f2));
        }
    }
    return write_operand(st, dst, 0, pack_u8(out)) ? USSE_OK : USSE_ERR_REGISTER;
}

/*
 * sopwm: per byte (s1 * c1) cop (s2 * c2) written to the bytes the mask names, the other bytes of the
 * destination stay. the selects are 0 zero, 1 alpha saturate, 2 s1, 3 s1a, 6 s2, 7 s2a; the alpha byte uses
 * aop and the same selects
 */
static USSEStatus exec_sopwm(USSEState *st, uint64_t w)
{
    static const uint32_t map[8] = { 0, 5, 1, 3, 8, 8, 2, 4 };  /* to the sop2_factor numbering */
    Operand dst = fixed_point(decode_dst(w, false));
    Operand src1 = fixed_point(decode_src(w, 1, true));
    Operand src2 = fixed_point(decode_src(w, 2, true));
    uint32_t c1 = (uint32_t)(BITS(w, 38, 40) | BITS(w, 56, 56) << 3);
    uint32_t c2 = (uint32_t)(BITS(w, 35, 37) | BITS(w, 47, 47) << 3);
    uint32_t cop = HI(w, 20, 21), aop = HI(w, 9, 10);
    uint32_t mask = H1(w, 12) | H1(w, 13) << 1 | H1(w, 14) << 2 | H1(w, 11) << 3;
    uint32_t s1[4], s2[4], out[4], old = 0;

    if (!pred2_ok(st, HI(w, 25, 26))) {
        return USSE_OK;
    }
    if (dst.bank == BANK_BAD || src1.bank == BANK_BAD || src2.bank == BANK_BAD || dst.c10 || dst.idx ||
        map[c1 & 7] == 8 || map[c2 & 7] == 8) {
        return USSE_ERR_UNSUPPORTED;
    }
    if (!fetch_color(st, src1, s1) || !fetch_color(st, src2, s2) || !read_operand(st, dst, 0, &old)) {
        return USSE_ERR_REGISTER;
    }
    for (int i = 0; i < 4; i++) {
        uint32_t f1, f2;

        if (!sop2_factor(map[c1 & 7], c1 >> 3, s1[i], s2[i], s1[3], s2[3], &f1) ||
            !sop2_factor(map[c2 & 7], c2 >> 3, s1[i], s2[i], s1[3], s2[3], &f2)) {
            return USSE_ERR_UNSUPPORTED;
        }
        out[i] = mask >> i & 1 ? sop_combine(i < 3 ? cop : aop, mul255(s1[i], f1), mul255(s2[i], f2))
                               : (old >> (8 * i) & 0xff);
    }
    return write_operand(st, dst, 0, pack_u8(out)) ? USSE_OK : USSE_ERR_REGISTER;
}

/* factor of the sop3 family: 0 zero, 1 alpha saturate, 2 s1, 3 s1a, 4 s0, 5 s0a, 6 s2, 7 s2a */
static bool sop3_factor(uint32_t sel, bool comp, const uint32_t s0[4], const uint32_t s1[4],
                        const uint32_t s2[4], int ch, uint32_t *out)
{
    uint32_t f;

    switch (sel) {
    case 0:
        f = 0;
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
        return false;
    }
    *out = comp ? 255 - f : f;
    return true;
}

/*
 * sop3l (h21 = 0, h10 = 1): rgb = s1 * c1 + s2 * c2 (cop add or sub), alpha = lerp(s0a, A2, A1) with A1 and
 * A2 the zero or s1a / s2a terms. the alpha rule is a guess from the name that reproduces a plain
 * modulate (a1 zero, a2 s2a: s0a * s2a); the other three forms are not modelled
 */
static USSEStatus exec_sop3(USSEState *st, uint64_t w)
{
    Operand dst = fixed_point(decode_dst(w, true));
    Operand src0 = fixed_point(decode_src0(w, -1));
    Operand src1 = fixed_point(decode_src(w, 1, true));
    Operand src2 = fixed_point(decode_src(w, 2, true));
    uint32_t c1 = (uint32_t)(BITS(w, 38, 40) | BITS(w, 56, 56) << 3);
    uint32_t c2 = (uint32_t)(BITS(w, 35, 37) | BITS(w, 47, 47) << 3);
    uint32_t s0[4], s1[4], s2[4], out[4];
    uint32_t a1_sel = H1(w, 13), a1_comp = H1(w, 9), a2_sel = H1(w, 12), a2_comp = H1(w, 14);
    bool sub = H1(w, 20);

    if (!pred2_ok(st, HI(w, 25, 26))) {
        return USSE_OK;
    }
    if (H1(w, 21) || !H1(w, 10) || H1(w, 11) || dst.bank == BANK_BAD || src0.bank == BANK_BAD ||
        src1.bank == BANK_BAD || src2.bank == BANK_BAD || dst.c10) {
        return USSE_ERR_UNSUPPORTED;
    }
    if (!fetch_color(st, src0, s0) || !fetch_color(st, src1, s1) || !fetch_color(st, src2, s2)) {
        return USSE_ERR_REGISTER;
    }
    for (int i = 0; i < 3; i++) {
        uint32_t f1, f2, a, b;

        if (!sop3_factor(c1 & 7, c1 >> 3, s0, s1, s2, i, &f1) ||
            !sop3_factor(c2 & 7, c2 >> 3, s0, s1, s2, i, &f2)) {
            return USSE_ERR_UNSUPPORTED;
        }
        a = mul255(s1[i], f1);
        b = mul255(s2[i], f2);
        out[i] = sop_combine(sub ? 1 : 0, a, b);
    }
    {
        uint32_t t1 = a1_sel ? s1[3] : 0, t2 = a2_sel ? s2[3] : 0;

        t1 = a1_comp ? 255 - t1 : t1;
        t2 = a2_comp ? 255 - t2 : t2;
        out[3] = mul255(s0[3], t2) + mul255(255 - s0[3], t1);
        out[3] = out[3] > 255 ? 255 : out[3];
    }
    return write_operand(st, dst, 0, pack_u8(out)) ? USSE_OK : USSE_ERR_REGISTER;
}

static USSEStatus exec_special(USSEState *st, uint64_t w)
{
    uint32_t group = HI(w, 20, 22);

    if (group == 0) {
        if (HI(w, 6, 8) == 5 && HI(w, 24, 26) == 0) {
            return USSE_OK;  /* nop */
        }
        return USSE_ERR_UNSUPPORTED;  /* branches, calls and link register moves */
    }
    if (group == 1) {
        if (HI(w, 24, 26) == 2 && !H1(w, 19)) {  /* smlsi */
            static const int shift[4] = { 24, 16, 8, 0 };
            static const int flag[4] = { 3, 2, 1, 0 };

            for (int i = 0; i < 4; i++) {
                uint32_t value = LO(w, shift[i], shift[i] + 7);

                if (H1(w, flag[i])) {
                    st->moe_swizzle[i] = true;
                } else {
                    st->moe_swizzle[i] = false;
                    st->moe_inc[i] = sign_extend_bits(value, 8);
                }
            }
            return USSE_OK;
        }
        return USSE_ERR_UNSUPPORTED;
    }
    if ((group & 3) == 2) {
        uint32_t sub = HI(w, 24, 26);

        switch (sub) {
        case 0:  /* idf */
        case 1:  /* wdf, loads complete instantly here */
            return USSE_OK;
        case 3:  /* emit: the caller reads the outputs after the run */
            st->emits++;
            st->last_emit_target = HI(w, 14, 15);
            if (st->last_emit_target == 0 && st->emit_word_count + 2 <= USSE_EMIT_LOG) {
                uint32_t v0, v1;

                if (!read_operand(st, decode_src0(w, 19), 0, &v0) ||
                    !read_operand(st, decode_src(w, 1, true), 0, &v1)) {
                    return USSE_ERR_REGISTER;
                }
                st->emit_words[st->emit_word_count++] = v0;
                st->emit_words[st->emit_word_count++] = v1;
            }
            return USSE_OK;
        case 4: {  /* limm */
            Operand dst = decode_dst(w, true);
            uint32_t imm = LO(w, 0, 20) | HI(w, 4, 8) << 21 | HI(w, 12, 17) << 26;

            if (!pred3_ok(st, HI(w, 9, 11))) {
                return USSE_OK;
            }
            if (dst.bank == BANK_BAD) {
                return USSE_ERR_UNSUPPORTED;
            }
            return write_operand(st, dst, 0, imm) ? USSE_OK : USSE_ERR_REGISTER;
        }
        default:
            return USSE_ERR_UNSUPPORTED;
        }
    }
    if ((group & 3) == 3) {
        if (HI(w, 24, 26) == 0 && H1(w, 15)) {
            return USSE_OK;  /* ptoff */
        }
        return USSE_ERR_UNSUPPORTED;
    }
    return USSE_ERR_UNSUPPORTED;  /* phase instructions */
}

#define STEP_LIMIT 65536

USSEStatus usse_run(USSEState *st, const USSEProgram *prog)
{
    uint32_t pc = 0;

    st->steps = 0;
    while (pc < prog->count) {
        uint64_t w = prog->insn[pc];
        uint32_t op = HI(w, 27, 31);
        USSEStatus status;

        if (++st->steps > STEP_LIMIT) {
            st->fault_pc = pc;
            st->fault_word = w;
            return USSE_ERR_LIMIT;
        }
        switch (op) {
        case 0x00 ... 0x04:
            status = exec_float(st, w, op);
            break;
        case 0x05:
            status = exec_move(st, w);
            break;
        case 0x07:
            status = exec_efo(st, w);
            break;
        case 0x08:
            status = exec_pck(st, w);
            break;
        case 0x10:
            status = exec_sop2(st, w);
            break;
        case 0x11:
            status = exec_sop3(st, w);
            break;
        case 0x12:
            status = exec_sopwm(st, w);
            break;
        case 0x1f:
            status = exec_special(st, w);
            break;
        default:
            status = USSE_ERR_UNSUPPORTED;
            break;
        }
        if (status != USSE_OK) {
            st->fault_pc = pc;
            st->fault_word = w;
            return status;
        }
        if (usse_insn_is_end(w)) {
            return USSE_OK;
        }
        pc++;
    }
    return USSE_ERR_FETCH;
}
