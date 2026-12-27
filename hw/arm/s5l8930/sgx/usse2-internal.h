/*
 * vector operands of usse2, the shader instruction set of the sgx543 (iphone 5). encodings and semantics follow
 * vita3k (vita3k/shader, gpl-2.0-or-later), which documents the same core in the ps vita, and are checked against
 * shaders captured from ios 7. the classes that kept their usse layout (sop, ima, bitwise, flow, ld, st) run in
 * the usse files through the operand decoders below
 */
#ifndef HW_ARM_S5L8930_SGX_USSE2_INTERNAL_H
#define HW_ARM_S5L8930_SGX_USSE2_INTERNAL_H

#include "usse-internal.h"

/* swizzle channels: x to w, then constants */
enum { CH_X, CH_Y, CH_Z, CH_W, CH_0, CH_1, CH_2, CH_H, CH_BAD };

/* four channels, 4 bits each, x lowest */
typedef uint16_t Swizzle;
#define SWZ(x, y, z, w) ((Swizzle)(CH_##x | CH_##y << 4 | CH_##z << 8 | CH_##w << 12))
#define SWZ_XYZW SWZ(X, Y, Z, W)
#define SWZ_BAD SWZ(BAD, BAD, BAD, BAD)

static inline uint32_t swz_chan(Swizzle s, uint32_t i)
{
    return s >> (4 * i) & 0xf;
}

/* the order of vpck's format fields */
typedef enum VecFormat { VF_U8, VF_S8, VF_O8, VF_U16, VF_S16, VF_F16, VF_F32, VF_C10 } VecFormat;

typedef struct VecOperand {
    Bank bank;      /* BANK_R with internal set names one of the four 128 bit internal registers */
    bool internal;
    uint8_t idx;    /* 1 or 2 when indexed */
    bool neg, abs;
    uint32_t num;
    VecFormat fmt;
    Swizzle swz;
} VecOperand;

/* operands of the vector classes: num is the raw field, bits its width once doubled (6, 7 or 8) */
VecOperand usse2_dst(uint32_t num, uint32_t bank, bool ext, bool doubled, uint32_t bits, VecFormat fmt);
VecOperand usse2_src0(uint32_t num, uint32_t bank, bool ext, bool doubled, uint32_t bits, VecFormat fmt);
VecOperand usse2_src12(uint32_t num, uint32_t bank, bool ext, bool doubled, uint32_t bits, VecFormat fmt);
VecOperand usse2_internal(uint32_t n);

/* swizzle tables of the three and four component operands */
Swizzle usse2_swizzle4(uint32_t sel, bool ext);
Swizzle usse2_swizzle3(uint32_t sel, bool ext);

/* reads the channels mask names as floats with the modifiers applied. integer formats give
 * their integer value, c10 is normalized (255 is 1.0) */
bool usse2_read(USSEState *st, const VecOperand *op, int32_t offset, uint32_t mask, float out[4]);
/* one channel as stored, before swizzle and modifiers */
bool usse2_read_bits(USSEState *st, const VecOperand *op, int32_t offset, uint32_t chan, uint32_t *out);
/* writes floats to a f16, f32 or c10 operand */
bool usse2_write(USSEState *st, const VecOperand *op, int32_t offset, uint32_t mask, const float v[4]);
bool usse2_write_bits(USSEState *st, const VecOperand *op, int32_t offset, uint32_t chan, uint32_t bits);

/* vector predicate: 1 to 3 p0 to p2, 4 to 6 their inverses. false for the per channel form, which is not modelled */
bool usse2_pred_vec(const USSEState *st, uint32_t sel, bool *run);

/* the repeat offset of a slot whose registers step in units of mult (constants and immediates stay put) */
int32_t usse2_repeat_offset(const USSEState *st, const VecOperand *op, int slot, uint32_t n, int32_t mult);

/* per class executors */
USSEStatus usse2_exec_vmad2(USSEState *st, uint64_t w);
USSEStatus usse2_exec_vnmad(USSEState *st, uint64_t w);
USSEStatus usse2_exec_vmad(USSEState *st, uint64_t w);
USSEStatus usse2_exec_vdual(USSEState *st, uint64_t w);
USSEStatus usse2_exec_vcomp(USSEState *st, uint64_t w);
USSEStatus usse2_exec_vmov(USSEState *st, uint64_t w);
USSEStatus usse2_exec_vpck(USSEState *st, uint64_t w);
USSEStatus usse2_exec_vtst(USSEState *st, uint64_t w, bool mask_form);
USSEStatus usse2_exec_deriv(USSEState **lanes, uint32_t nlanes, uint64_t w);

/* true for the derivative forms of vnmad, which read the other lanes of the quad */
static inline bool usse2_is_deriv(uint64_t w)
{
    uint32_t op = HI(w, 27, 31), sub = LO(w, 12, 14);

    return (op == 1 || op == 2) && (sub == 3 || sub == 4);
}

#endif
