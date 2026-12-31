/*
 * shared decode helpers of the usse interpreter (usse-decode.c) and the per class executors
 * (usse-alu.c, usse-int.c, usse-flow.c). bit names follow ISA.md: l<n> is bit n of the low word,
 * h<n> bit n of the high word
 */
#ifndef HW_ARM_S5L8930_SGX_USSE_INTERNAL_H
#define HW_ARM_S5L8930_SGX_USSE_INTERNAL_H

#include <math.h>
#include <string.h>
#include "usse-exec.h"

#define BITS(w, lo, hi) ((uint32_t)(((w) >> (lo)) & ((1ull << ((hi) - (lo) + 1)) - 1)))
#define LO(w, a, b) BITS(w, a, b)
#define HI(w, a, b) BITS(w, 32 + (a), 32 + (b))
#define H1(w, a) HI(w, a, a)
#define L1(w, a) LO(w, a, a)

#define INTERNAL_BASE 124

typedef enum Bank { BANK_R, BANK_O, BANK_PA, BANK_SA, BANK_C, BANK_G, BANK_IMM, BANK_IDX, BANK_BAD } Bank;

typedef struct Operand {
    Bank bank;
    uint32_t num;  /* register number; for an f16 register operand the number of a 16 bit half */
    bool c10;      /* per operand c10 flag of the fixed point classes */
    bool f16;      /* per operand f16 flag (format select or efo format control) */
    uint8_t idx;   /* 1 or 2 when the operand is bank[idxN + num], 0 otherwise */
} Operand;

/* how an instruction's operands step over its iterations */
typedef struct Repeat {
    uint32_t count;
    uint32_t mask;      /* iteration n runs when bit n is set */
    bool moe;           /* steps come from the moe state (increments or swizzles) */
    int32_t step[4];    /* dst, src0, src1, src2 per iteration when !moe */
} Repeat;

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

/* alpha of a c10 colour in a usse2 register pair: its two low bits end the first register, the rest is in the next */
static inline uint32_t usse2_c10_alpha_join(uint32_t rgb, uint32_t next)
{
    return rgb >> 30 | (next & 0xff) << 2;
}

/* f32 the way the alu reads it: denormals are zero (ISA.md movc, f32) */
static inline float read_f32(uint32_t v)
{
    if (!(v >> 23 & 0xff)) {
        v &= 0x80000000u;
    }
    return as_float(v);
}

/* f32 results flush denormals to zero too */
static inline uint32_t write_f32(float f)
{
    uint32_t v = as_bits(f);

    if (!(v >> 23 & 0xff)) {
        v &= 0x80000000u;
    }
    return v;
}

/* operand decoding (usse-decode.c) */
Operand usse_bad_operand(void);
Operand usse_decode_dst(uint64_t w, bool ext_allowed);
Operand usse_decode_src(uint64_t w, int slot, bool ext_allowed);
Operand usse_decode_src0(uint64_t w, int ext_bit);
/* the same operands as the core running the program numbers them: usse, or usse2's indexed and internal ones
 * (usse2-decode.c). src0 is the same on both */
Operand usse_operand_dst(const USSEState *st, uint64_t w, bool ext_allowed);
Operand usse_operand_src(const USSEState *st, uint64_t w, int slot, bool ext_allowed);
uint32_t usse2_constant(uint32_t n);
/* format select / format control: a 6 bit number and bit 6 as the format flag */
Operand usse_format_f16(Operand op);
Operand usse_format_c10(const USSEState *st, Operand op);
/* the c10 format of test's format select, whatever format control says */
Operand usse_format_c10_always(Operand op);

/* register access: offset is in registers (in halves for an f16 operand) */
bool usse_read(USSEState *st, Operand op, int32_t offset, uint32_t *out);
/* the fourth c10 channel an internal register keeps beyond its 32 bits, null for any other operand */
int16_t *usse_c10_alpha(USSEState *st, Operand op, int32_t offset);
bool usse_write(USSEState *st, Operand op, int32_t offset, uint32_t value);
/* reads a float source: f32 bits, or the f16 half an f16 operand names */
bool usse_read_float(USSEState *st, Operand op, int32_t offset, float *out);

bool usse_pred3(const USSEState *st, uint32_t sel);
bool usse_pred2(const USSEState *st, uint32_t sel);

/* the offset of operand slot (0 dst, 1 src0, 2 src1, 3 src2) in iteration n */
int32_t usse_repeat_offset(const USSEState *st, const Repeat *rep, int slot, uint32_t n);
/* the repeat of the float classes (hw 0, 2, 3, 4): the rcnt encoding, a mask of 0 runs once */
Repeat usse_float_repeat(uint64_t w);
/* rcnt (h21) and h12-15: a count, or a mask over four iterations with the class default when 0 bits */
Repeat usse_mask_repeat(uint64_t w);

/* per class executors */
USSEStatus usse_exec_float(USSEState *st, uint64_t w, uint32_t op);
USSEStatus usse_exec_scalar(USSEState *st, uint64_t w);
USSEStatus usse_exec_fmad16(USSEState *st, uint64_t w);
USSEStatus usse_exec_move(USSEState *st, uint64_t w);
USSEStatus usse_exec_fdual(USSEState *st, uint64_t w);
USSEStatus usse_exec_pck(USSEState *st, uint64_t w);
USSEStatus usse_exec_test(USSEState *st, uint64_t w, bool mask_form);
USSEStatus usse_exec_bitwise(USSEState *st, uint64_t w, uint32_t op);
USSEStatus usse_exec_efo(USSEState *st, uint64_t w);
USSEStatus usse_exec_sop2(USSEState *st, uint64_t w);
USSEStatus usse_exec_sop3(USSEState *st, uint64_t w);
USSEStatus usse_exec_sopwm(USSEState *st, uint64_t w);
USSEStatus usse_exec_ima8(USSEState *st, uint64_t w);
USSEStatus usse_exec_ima16(USSEState *st, uint64_t w);
USSEStatus usse_exec_imae(USSEState *st, uint64_t w);
USSEStatus usse_exec_dot(USSEState *st, uint64_t w);
USSEStatus usse_exec_ima32(USSEState *st, uint64_t w);
USSEStatus usse_exec_ld(USSEState *st, uint64_t w);
USSEStatus usse_exec_st(USSEState *st, uint64_t w);

/* the alu and the condition of a test, shared with usse2 */
bool usse_test_alu(USSEState *st, uint32_t alu, Operand a, Operand b, int32_t off_a, int32_t off_b,
                   uint32_t *bits, float res[4], int *chans);
bool usse_test_cond(uint64_t w, float r);

/* scalar float functions shared by hw 1, test and fdual */
float usse_scalar_op(uint32_t op, float x);

/* quad aware forms: derivatives and samples read the other lanes of the quad (usse-flow.c) */
USSEStatus usse_exec_deriv(USSEState **lanes, uint32_t nlanes, uint64_t w);
USSEStatus usse_exec_smp(USSEState **lanes, uint32_t nlanes, uint64_t w);

#endif
