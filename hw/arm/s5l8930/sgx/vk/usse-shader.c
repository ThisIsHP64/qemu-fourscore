/*
 * glsl sources of the gpu usse interpreter, see usse-shader.h
 */
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "usse-shader.h"
#include "../usse2-internal.h"
#include "hw/arm/s5l8930/sgx-glsl.h"

#define HI_BITS(w, a, b) ((uint32_t)((w) >> (32 + (a))) & ((1u << ((b) - (a) + 1)) - 1))
#define LO_BITS(w, a, b) ((uint32_t)((w) >> (a)) & ((1u << ((b) - (a) + 1)) - 1))

/* raises top to cover an operand's registers over span repeats; an indexed operand makes the files dynamic */
static void cover(Operand op, uint32_t span, uint32_t *top, bool *dynamic)
{
    if (op.bank > BANK_SA) {
        return;
    }
    if (op.idx) {
        *dynamic = true;
        return;
    }
    if (op.num < INTERNAL_BASE && op.num + span > *top) {
        *top = op.num + span;
    }
}

/*
 * an operand as its class reads its number: bit 6 is the c10 flag of the fixed point classes (fc_c10 is on
 * from the start, and a program that turns it off with setfc is dynamic anyway) and the f16 flag of the
 * float classes with the format bit, whose register numbers then count halves
 */
static Operand formatted(uint32_t op, uint64_t w, Operand o)
{
    switch (op) {
    case 0x10:
    case 0x11:
    case 0x12:
    case 0x13:
    case 0x18:
    case 0x19:
        return usse_format_c10_always(o);
    case 0x00:
    case 0x02:
    case 0x03:
    case 0x04:
    case 0x1b:
        if (H1(w, 22)) {
            o = usse_format_f16(o);
            if (o.f16) {
                o.num >>= 1;
            }
        }
        return o;
    case 0x09:
    case 0x0f:
        if (H1(w, 18)) {
            if ((LO_BITS(w, 14, 19) >> 4 & 3) == 0) {
                o = usse_format_f16(o);
                if (o.f16) {
                    o.num >>= 1;
                }
                return o;
            }
            return usse_format_c10_always(o);
        }
        return o;
    default:
        return o;
    }
}

/* cover for usse2: only the temporaries have the internal registers on top, r124 of any other bank is a plain one */
static void cover_scalar2(Operand op, uint32_t span, uint32_t *top, bool *dynamic)
{
    if (op.bank > BANK_SA || op.bank == BANK_R || op.idx || op.num < INTERNAL_BASE) {
        cover(op, span, top, dynamic);
    } else {
        *top = USSE_REGS;
    }
}

/* the same for an operand of a vector class */
static void cover2(VecOperand op, uint32_t span, uint32_t *top, bool *dynamic)
{
    if (!op.internal) {
        cover_scalar2((Operand){ .bank = op.bank, .num = op.num, .idx = op.idx }, span, top, dynamic);
    }
}

/* the operand fields of vdual. a number counts whole vectors or single registers by the operation it goes with */
static void cover_vdual(uint64_t w, uint32_t *top, bool *dynamic)
{
    uint32_t sel1 = HI_BITS(w, 12, 14) | (uint32_t)(!H1(w, 27) && H1(w, 22)) << 3;
    uint32_t sel2 = LO_BITS(w, 18, 20) | HI_BITS(w, 11, 11) << 3, unified = H1(w, 10) ? sel1 : sel2;
    bool vec_in = sel1 < 6 || sel2 < 6, vec_out = unified == 0 || (unified >= 3 && unified <= 5);

    cover2(usse2_dst(LO_BITS(w, 21, 27), HI_BITS(w, 0, 1), false, vec_out, vec_out ? 8 : 7, VF_F32), 4, top, dynamic);
    cover2(usse2_src12(LO_BITS(w, 0, 6), LO_BITS(w, 30, 31), false, vec_in, vec_in ? 8 : 7, VF_F32), 4, top, dynamic);
}

/* covers one usse2 instruction, whose vector classes each have their own fields. a vector reaches four registers,
 * and a repeat moves it by two (or a whole one in vmad) unless moe setup says otherwise */
static void cover_insn2(uint64_t w, uint32_t *top, bool *dynamic, bool *memory)
{
    static const USSEState usse2 = { .usse2 = true };
    uint32_t op = HI_BITS(w, 27, 31), rep4 = HI_BITS(w, 12, 13), rep16 = HI_BITS(w, 12, 15);
    bool dext = H1(w, 19), ext1 = H1(w, 17), ext2 = H1(w, 16);
    uint32_t dbank = HI_BITS(w, 0, 1), bank1 = LO_BITS(w, 30, 31), bank2 = LO_BITS(w, 28, 29);
    Operand dst = usse_operand_dst(&usse2, w, true), src1 = usse_operand_src(&usse2, w, 1, true);
    Operand src2 = usse_operand_src(&usse2, w, 2, true);

    switch (op) {
    case 0x00:
        cover2(usse2_dst(LO_BITS(w, 22, 27), dbank, false, true, 7, VF_F32), 4, top, dynamic);
        cover2(usse2_src0(LO_BITS(w, 12, 17), H1(w, 2), false, true, 7, VF_F32), 4, top, dynamic);
        cover2(usse2_src12(LO_BITS(w, 6, 11), bank1, ext1, true, 7, VF_F32), 4, top, dynamic);
        cover2(usse2_src12(LO_BITS(w, 0, 5), bank2, ext2, true, 7, VF_F32), 4, top, dynamic);
        return;
    case 0x01:
    case 0x02:
        cover2(usse2_dst(LO_BITS(w, 22, 27), dbank, dext, true, 7, VF_F32), 4, top, dynamic);
        cover2(usse2_src12(LO_BITS(w, 6, 11), bank1, ext1, true, 7, VF_F32), 4, top, dynamic);
        cover2(usse2_src12(LO_BITS(w, 0, 5), bank2, ext2, true, 7, VF_F32), 4, top, dynamic);
        return;
    case 0x03:
        cover2(usse2_dst(LO_BITS(w, 22, 27), dbank, dext, true, 7, VF_F32), 4 + 4 * rep4, top, dynamic);
        cover2(usse2_src12(LO_BITS(w, 0, 5), bank1, ext1, true, 7, VF_F32), 4 + 4 * rep4, top, dynamic);
        return;
    case 0x04:
    case 0x05:
        cover_vdual(w, top, dynamic);
        return;
    case 0x06:
        cover2(usse2_dst(LO_BITS(w, 21, 27), dbank, dext, true, 8, VF_F32), 4 + 2 * rep16, top, dynamic);
        cover2(usse2_src12(LO_BITS(w, 7, 13), bank1, ext1, true, 8, VF_F32), 4 + 2 * rep16, top, dynamic);
        return;
    case 0x07: {
        bool vector = HI_BITS(w, 8, 10) >= 3;
        uint32_t bits = vector ? 7 : 6, span = 4 + 2 * rep4;

        cover2(usse2_dst(LO_BITS(w, 18, 23), dbank, dext, vector, bits, VF_F32), span, top, dynamic);
        cover2(usse2_src12(LO_BITS(w, 6, 11), bank1, ext1, vector, bits, VF_F32), span, top, dynamic);
        if (HI_BITS(w, 14, 15)) {
            cover2(usse2_src0(LO_BITS(w, 12, 17), H1(w, 2), H1(w, 18), vector, bits, VF_F32), span, top, dynamic);
            cover2(usse2_src12(LO_BITS(w, 0, 5), bank2, ext2, vector, bits, VF_F32), span, top, dynamic);
        }
        return;
    }
    case 0x08: {
        bool real = HI_BITS(w, 9, 11) >= VF_F16;

        cover_scalar2(dst, 4 + rep16, top, dynamic);
        cover2(usse2_src12(real ? LO_BITS(w, 8, 13) : LO_BITS(w, 7, 13), bank1, ext1, real, 7, VF_F32), 4 + 2 * rep16,
               top, dynamic);
        if (HI_BITS(w, 9, 11) == VF_F32) {
            cover2(usse2_src12(LO_BITS(w, 1, 6), bank2, ext2, true, 7, VF_F32), 4 + 2 * rep16, top, dynamic);
        }
        return;
    }
    case 0x09:
    case 0x0f:
        if (!LO_BITS(w, 18, 19)) {
            if (op == 0x0f) {
                cover2(usse2_dst(LO_BITS(w, 21, 27), dbank, dext, true, 8, VF_F32), 4, top, dynamic);
            }
            cover2(usse2_src12(LO_BITS(w, 7, 13), bank1, ext1, true, 8, VF_F32), 4, top, dynamic);
            cover2(usse2_src12(LO_BITS(w, 0, 6), bank2, ext2, true, 8, VF_F32), 4, top, dynamic);
            return;
        }
        break;
    case 0x1c:
        cover2(usse2_dst(LO_BITS(w, 21, 27), H1(w, 7) ? 2 : 0, false, false, 7, VF_F32), 4, top, dynamic);
        cover2(usse2_src0(LO_BITS(w, 14, 20), H1(w, 2), H1(w, 18), true, 8, VF_F32), 4, top, dynamic);
        cover2(usse2_src12(LO_BITS(w, 7, 13), bank1, ext1, true, 8, VF_F32), 4, top, dynamic);
        if (HI_BITS(w, 8, 9)) {
            cover2(usse2_src12(LO_BITS(w, 0, 6), bank2, ext2, true, 8, VF_F32), 4, top, dynamic);
        }
        return;
    case 0x1d:
    case 0x1e:
        cover_scalar2((Operand){ .bank = BANK_R, .num = LO_BITS(w, 21, 27) }, rep16 + 1, top, dynamic);
        cover_scalar2((Operand){ .bank = BANK_SA, .num = LO_BITS(w, 14, 20) }, 1, top, dynamic);
        cover_scalar2(src1, 1, top, dynamic);
        cover_scalar2(src2, rep16 + 1, top, dynamic);
        *memory = true;
        return;
    case 0x1f: {
        uint32_t group = HI_BITS(w, 20, 22), sub = HI_BITS(w, 24, 26);

        /* moe setup (smlsi, smbo, imo) makes register numbers run time values */
        *dynamic |= group == 1;
        if (group == 0 || ((group & 3) == 2 && sub == 4)) {
            cover_scalar2(dst, 1, top, dynamic);  /* the link register moves, limm */
            cover_scalar2(src1, 1, top, dynamic);
        } else if ((group & 3) == 2 && sub == 3) {
            cover2(usse2_src0(LO_BITS(w, 14, 20), H1(w, 2), dext, true, 8, VF_F32), 2, top, dynamic);
            cover2(usse2_src12(LO_BITS(w, 7, 13), bank1, ext1, true, 8, VF_F32), 2, top, dynamic);
            cover2(usse2_src12(LO_BITS(w, 0, 6), bank2, ext2, true, 8, VF_F32), 2, top, dynamic);
        } else if ((group & 3) == 3) {
            cover_scalar2(dst, 1, top, dynamic);  /* atst8 */
            cover_scalar2(src1, 1, top, dynamic);
            cover_scalar2(usse_decode_src0(w, -1), 1, top, dynamic);
        }
        return;
    }
    default:
        break;
    }
    /* the classes that kept their usse layout. a c10 operand keeps its alpha in the register after it */
    {
        uint32_t span = 2 + (rep16 < 3 ? 3 : rep16);

        cover_scalar2(formatted(op, w, dst), span, top, dynamic);
        cover_scalar2(formatted(op, w, src1), span, top, dynamic);
        cover_scalar2(formatted(op, w, src2), span, top, dynamic);
        if (op >= 0x10) {
            cover_scalar2(formatted(op, w, usse_decode_src0(w, -1)), span, top, dynamic);
        }
    }
}

void sgx_usse_program_variant(const USSEProgram *prog, bool quad, SGXUsseVariant *v)
{
    uint32_t top = 0;
    bool dynamic = false, memory = false;

    /*
     * the operands as the c decoder reads them, each over the most iterations its repeat field allows. the
     * classes decode their fields alike enough for an upper bound; one that still reaches further reports
     * USSE_ERR_VARIANT at run time
     */
    for (uint32_t i = 0; i < prog->count; i++) {
        uint64_t w = prog->insn[i];
        uint32_t op = HI_BITS(w, 27, 31), span = H1(w, 21) ? HI_BITS(w, 12, 15) + 1 : 4;

        if (prog->usse2) {
            cover_insn2(w, &top, &dynamic, &memory);
            continue;
        }
        if (op == 0x1f) {
            uint32_t group = HI_BITS(w, 20, 22);

            /* moe setup (smlsi, smbo, imo) makes register numbers run time values */
            dynamic |= group == 1;
            if ((group & 3) == 2 && HI_BITS(w, 24, 26) == 4) {
                cover(usse_decode_dst(w, true), 1, &top, &dynamic);  /* limm */
            } else if ((group & 3) == 3 || ((group & 3) == 2 && HI_BITS(w, 24, 26) == 3)) {
                cover(usse_decode_dst(w, false), 1, &top, &dynamic);  /* atst8, emit */
                cover(usse_decode_src0(w, 19), 1, &top, &dynamic);
                cover(usse_decode_src(w, 1, true), 1, &top, &dynamic);
                cover(usse_decode_src(w, 2, true), 1, &top, &dynamic);
            }
            continue;
        }
        if (op == 0x1c || op == 0x1d || op == 0x1e) {
            /* smp, ld, st: up to 16 results or data registers, the coordinate or base in the src0 field with
             * its own bank bits (any of the four files) */
            Operand base = { .bank = BANK_SA, .num = LO_BITS(w, 14, 20) };

            cover((Operand){ .bank = BANK_R, .num = LO_BITS(w, 21, 27) }, 16, &top, &dynamic);
            cover(base, 4, &top, &dynamic);
            cover(usse_decode_src(w, 1, true), 4, &top, &dynamic);
            cover(usse_decode_src(w, 2, true), 16, &top, &dynamic);
            memory |= op != 0x1c;
            continue;
        }
        cover(formatted(op, w, usse_decode_dst(w, true)), span, &top, &dynamic);
        cover(formatted(op, w, usse_decode_src0(w, -1)), span, &top, &dynamic);
        cover(formatted(op, w, usse_decode_src0(w, 6)), span, &top, &dynamic);
        cover(formatted(op, w, usse_decode_src0(w, 15)), span, &top, &dynamic);
        cover(formatted(op, w, usse_decode_src(w, 1, true)), span, &top, &dynamic);
        cover(formatted(op, w, usse_decode_src(w, 2, true)), span, &top, &dynamic);
    }
    v->file = dynamic ? 128 : ((top + 15) & ~15u);
    v->file = v->file < 16 ? 16 : v->file;
    v->file = v->file > 128 ? 128 : v->file;
    v->scratch = memory ? USSE_SCRATCH : 0;
    v->quad = quad;
    v->interpreter = false;
    v->usse2 = prog->usse2;
}

bool sgx_usse_sample_state(bool usse2, uint64_t w, uint32_t *reg)
{
    if (usse2) {
        VecOperand op = usse2_src12(LO(w, 7, 13), LO(w, 30, 31), H1(w, 17), true, 8, VF_F32);

        *reg = op.num;
        return op.bank == BANK_SA && !op.idx && op.num + 4 <= USSE_REGS;
    }
    /* source 1 (usse_decode_src): bank bits 30-31 with the extension bit 49, a plain sa register is bank 3
     * without it */
    *reg = LO(w, 7, 13);
    return LO(w, 30, 31) == 3 && !H1(w, 17) && *reg + 4 <= USSE_REGS;
}

/* derivatives and samples, which every lane of the quad runs together */
static bool is_quad_op(bool usse2, uint64_t w)
{
    uint32_t op = HI_BITS(w, 27, 31);

    return op == 0x1c || (usse2 ? usse2_is_deriv(w) : op == 0x04);
}

/* the executor call of one instruction word; w is its glsl constant, next the variable a branch sets */
static const char *class_call(bool usse2, uint32_t op, char *buf, size_t len, const char *w)
{
    /* the classes the two instruction sets encode differently, and those only the first one has */
    static const char *const vector[] = { "vmad2", "vnmad", "vnmad", "vmad", "vdual", "vdual", "vcomp", "vmov", "vpck" };

    if (usse2) {
        if (op <= 0x08) {
            snprintf(buf, len, "usse2_exec_%s(%s);", vector[op], w);
            return buf;
        }
        if (op == 0x09 || op == 0x0f) {
            snprintf(buf, len, "usse2_exec_vtst(%s, %s);", w, op == 0x0f ? "true" : "false");
            return buf;
        }
        if (op == 0x0e || op == 0x1b) {
            snprintf(buf, len, "usse_fail(USSE_ERR_UNSUPPORTED);");
            return buf;
        }
    }
    switch (op) {
    case 0x00:
    case 0x02:
    case 0x03:
        snprintf(buf, len, "usse_exec_float(%s, %uu);", w, op);
        break;
    case 0x01: snprintf(buf, len, "usse_exec_scalar(%s);", w); break;
    case 0x05: snprintf(buf, len, "usse_exec_move(%s);", w); break;
    case 0x06: snprintf(buf, len, "usse_exec_fmad16(%s);", w); break;
    case 0x07: snprintf(buf, len, "usse_exec_efo(%s);", w); break;
    case 0x08: snprintf(buf, len, "usse_exec_pck(%s);", w); break;
    case 0x09: snprintf(buf, len, "usse_exec_test(%s, false);", w); break;
    case 0x0f: snprintf(buf, len, "usse_exec_test(%s, true);", w); break;
    case 0x0a:
    case 0x0b:
    case 0x0c:
    case 0x0d:
    case 0x0e:
        snprintf(buf, len, "usse_exec_bitwise(%s, %uu);", w, op);
        break;
    case 0x10: snprintf(buf, len, "usse_exec_sop2(%s);", w); break;
    case 0x11: snprintf(buf, len, "usse_exec_sop3(%s);", w); break;
    case 0x12: snprintf(buf, len, "usse_exec_sopwm(%s);", w); break;
    case 0x13:
    case 0x19:
        snprintf(buf, len, "usse_exec_ima8(%s);", w);
        break;
    case 0x14: snprintf(buf, len, "usse_exec_ima16(%s);", w); break;
    case 0x15: snprintf(buf, len, "usse_exec_imae(%s);", w); break;
    case 0x18: snprintf(buf, len, "usse_exec_dot(%s);", w); break;
    case 0x1a: snprintf(buf, len, "usse_exec_ima32(%s);", w); break;
    case 0x1b: snprintf(buf, len, "usse_exec_fdual(%s);", w); break;
    case 0x1d: snprintf(buf, len, "usse_exec_ld(%s);", w); break;
    case 0x1e: snprintf(buf, len, "usse_exec_st(%s);", w); break;
    case 0x1f: snprintf(buf, len, "usse_exec_special(%s, next);", w); break;
    default: snprintf(buf, len, "usse_fail(USSE_ERR_UNSUPPORTED);"); break;
    }
    return buf;
}

/*
 * the target of a phas.i as an instruction index, which names the program's second phase. false for any other word.
 * an index outside the program comes out as its count, as in the c interpreter
 */
static bool phase_target(const USSEProgram *prog, uint64_t w, uint32_t *target)
{
    uint32_t addr;

    if (HI_BITS(w, 27, 31) != 0x1f || HI_BITS(w, 20, 22) != 4 || HI_BITS(w, 24, 26) != 2 || !H1(w, 18) ||
        !LO_BITS(w, 0, 17)) {
        return false;
    }
    addr = prog->code_base + LO_BITS(w, 0, 17) * 8;
    *target = addr < prog->base_va || (addr - prog->base_va) / 8 >= prog->count ? prog->count
                                                                                : (addr - prog->base_va) / 8;
    return true;
}

static bool insn_ends(const USSEProgram *prog, uint64_t w)
{
    return prog->usse2 ? usse2_insn_is_end(w) : usse_insn_is_end(w);
}

/*
 * true when the program runs from its entry to its end and then its later phases, in an order known from the words:
 * no branch, call or return, and every phas.i names a phase further on, so no chain of phases can come back round
 */
bool sgx_usse_program_straight(const USSEProgram *prog)
{
    uint32_t pc = prog->entry, next = prog->phase1;

    for (uint32_t i = 0; i < prog->count; i++) {
        uint64_t w = prog->insn[i];

        if (HI_BITS(w, 27, 31) == 0x1f && HI_BITS(w, 20, 22) == 0) {
            uint32_t flow = HI_BITS(w, 6, 8);

            if (!(flow == 5 || (flow == 0 && H1(w, 19)))) {
                return false;
            }
        }
    }
    /* the walk the source is written from, to its end */
    for (uint32_t steps = 0; steps <= 2 * prog->count; steps++) {
        uint32_t target;
        uint64_t w;

        if (pc >= prog->count) {
            return true;  /* the fetch error the c interpreter reports */
        }
        w = prog->insn[pc];
        if (phase_target(prog, w, &target)) {
            uint32_t end = pc;

            while (end < prog->count && !insn_ends(prog, prog->insn[end])) {
                end++;
            }
            if (target <= end || target >= prog->count) {
                return false;
            }
            next = target;
        }
        if (!insn_ends(prog, w)) {
            pc++;
        } else if (next != UINT32_MAX) {
            pc = next;
            next = UINT32_MAX;
        } else {
            return true;
        }
    }
    return false;
}

uint64_t sgx_usse_portable_word(const USSEProgram *prog, uint64_t w)
{
    uint32_t target;

    return phase_target(prog, w, &target) ? (w & ~0x3ffffull) | target : w;
}

/* appends to a growing source buffer */
static bool append(char **src, size_t *cap, size_t *at, const char *fmt, ...) __attribute__((format(printf, 4, 5)));

static bool append(char **src, size_t *cap, size_t *at, const char *fmt, ...)
{
    for (;;) {
        va_list ap;
        int n;

        va_start(ap, fmt);
        n = vsnprintf(*src + *at, *cap - *at, fmt, ap);
        va_end(ap);
        if (n < 0) {
            return false;
        }
        if ((size_t)n < *cap - *at) {
            *at += (size_t)n;
            return true;
        }
        char *more = realloc(*src, *cap * 2 + (size_t)n);

        if (!more) {
            return false;
        }
        *src = more;
        *cap = *cap * 2 + (size_t)n;
    }
}

/*
 * a branch free program as straight code: each instruction runs on the lanes still going, in the order the
 * c run loop takes them, and derivatives and samples on every lane. no pc and no loop, so there is nothing
 * for the quad to agree on between instructions
 */
/*
 * the program's addresses only ever meet as code_base + offset - base_va, so the shader gets code_base
 * relative to instruction 0 and a base of 0: the same code loaded elsewhere in a later boot is the same shader
 * and hits the compile caches. a program with no absolute target never reads it, so it gets 0: drivers move
 * code inside a heap whose base stays put, and the offset would otherwise make each move a new shader
 */
uint32_t sgx_usse_relative_code_base(const USSEProgram *prog)
{
    return usse_program_uses_code_base(prog) ? prog->code_base - prog->base_va : 0;
}

static char *straight_source(const USSEProgram *prog)
{
    size_t cap = 4096, at = 0;
    char *src = malloc(cap);
    char w[48], call[128];
    uint32_t pc = prog->entry, next = prog->phase1, steps = 0, target;
    bool ok;

    if (!src) {
        return NULL;
    }
    ok = append(&src, &cap, &at,
                "void usse_run_program()\n"
                "{\n"
                "    usse_prog_count = %uu;\n"
                "    usse_prog_entry = %uu;\n"
                "    usse_prog_phase1 = %uu;\n"
                "    usse_prog_code_base = %uu;\n"
                "    usse_prog_base_va = %uu;\n"
                "    usse_run_begin();\n",
                prog->count, prog->entry, prog->phase1, 0u, 0u);
    while (ok && steps++ <= 2 * prog->count) {
        uint64_t word;
        uint32_t op;

        if (pc >= prog->count) {
            ok = append(&src, &cap, &at, "    if (!usse_done && usse_status == USSE_OK) {\n"
                                         "        usse_fail(USSE_ERR_FETCH);\n"
                                         "    }\n");
            break;
        }
        word = prog->insn[pc];
        op = HI_BITS(word, 27, 31);
        if (phase_target(prog, word, &target)) {
            /* the target is written as the index it stands for, so the same code loaded elsewhere is one shader */
            next = target;
            snprintf(w, sizeof(w), "uvec2(0x%08xu, 0x%08xu)", (uint32_t)sgx_usse_portable_word(prog, word),
                     (uint32_t)(word >> 32));
            ok = append(&src, &cap, &at,
                        "    if (!usse_done && usse_status == USSE_OK) {\n"
                        "        usse_next_phase = %uu;\n"
                        "        usse_has_next_phase = true;\n"
                        "        usse_advance(%s, USSE_NONE);\n"
                        "    }\n",
                        target, w);
        } else if (is_quad_op(prog->usse2, word)) {
            snprintf(w, sizeof(w), "uvec2(0x%08xu, 0x%08xu)", (uint32_t)word, (uint32_t)(word >> 32));
            ok = append(&src, &cap, &at,
                        "    {\n"
                        "        bool act = !usse_done && usse_status == USSE_OK;\n"
                        "\n"
                        "        usse_exec_%s(%s, act);\n"
                        "        if (act && usse_status == USSE_OK) {\n"
                        "            usse_advance(%s, USSE_NONE);\n"
                        "        }\n"
                        "    }\n",
                        op == 0x1c ? "smp" : "deriv", w, w);
        } else {
            snprintf(w, sizeof(w), "uvec2(0x%08xu, 0x%08xu)", (uint32_t)word, (uint32_t)(word >> 32));
            ok = append(&src, &cap, &at,
                        "    if (!usse_done && usse_status == USSE_OK) {\n"
                        "        uint next = USSE_NONE;\n"
                        "\n"
                        "        %s\n"
                        "        if (usse_status == USSE_OK) {\n"
                        "            usse_advance(%s, next);\n"
                        "        }\n"
                        "    }\n",
                        class_call(prog->usse2, op, call, sizeof(call), w), w);
        }
        if (!insn_ends(prog, word)) {
            pc++;
        } else if (next != UINT32_MAX) {
            pc = next;
            next = UINT32_MAX;
        } else {
            break;
        }
    }
    if (!ok || !append(&src, &cap, &at, "}\n")) {
        free(src);
        return NULL;
    }
    return src;
}

char *sgx_usse_program_source(const USSEProgram *prog)
{
    if (sgx_usse_program_straight(prog)) {
        return straight_source(prog);
    }
    size_t cap = 1024 + (size_t)prog->count * 256, at = 0;
    char *src = malloc(cap);
    char w[48], call[128];

    if (!src) {
        return NULL;
    }
    at += (size_t)snprintf(src + at, cap - at,
                           "void usse_run_program()\n"
                           "{\n"
                           "    uint steps = 0u;\n"
                           "\n"
                           "    usse_prog_count = %uu;\n"
                           "    usse_prog_entry = %uu;\n"
                           "    usse_prog_phase1 = %uu;\n"
                           "    usse_prog_code_base = %uu;\n"
                           "    usse_prog_base_va = %uu;\n"
                           "    usse_run_begin();\n"
                           "    for (;;) {\n"
                           "        bool stop;\n"
                           "        uint qpc = usse_next_pc(stop);\n"
                           "        bool act;\n"
                           "\n"
                           "        if (stop) {\n"
                           "            return;\n"
                           "        }\n"
                           "        act = !usse_done && usse_pc == qpc;\n"
                           "        if (++steps > STEP_LIMIT) {\n"
                           "            if (act) {\n"
                           "                usse_fail(USSE_ERR_LIMIT);\n"
                           "            }\n"
                           "            return;\n"
                           "        }\n"
                           "        switch (qpc) {\n",
                           prog->count, prog->entry, prog->phase1, sgx_usse_relative_code_base(prog), 0u);
    for (uint32_t i = 0; i < prog->count; i++) {
        uint64_t word = prog->insn[i];
        uint32_t op = HI_BITS(word, 27, 31);

        snprintf(w, sizeof(w), "uvec2(0x%08xu, 0x%08xu)", (uint32_t)word, (uint32_t)(word >> 32));
        if (is_quad_op(prog->usse2, word)) {
            /* derivatives and samples run on every lane of the quad, which hand their registers over */
            at += (size_t)snprintf(src + at, cap - at,
                                   "        case %uu:\n"
                                   "            usse_exec_%s(%s, act);\n"
                                   "            if (act && usse_status == USSE_OK) {\n"
                                   "                usse_advance(%s, USSE_NONE);\n"
                                   "            }\n"
                                   "            break;\n",
                                   i, op == 0x1c ? "smp" : "deriv", w, w);
        } else {
            at += (size_t)snprintf(src + at, cap - at,
                                   "        case %uu:\n"
                                   "            if (act) {\n"
                                   "                uint next = USSE_NONE;\n"
                                   "\n"
                                   "                %s\n"
                                   "                if (usse_status == USSE_OK) {\n"
                                   "                    usse_advance(%s, next);\n"
                                   "                }\n"
                                   "            }\n"
                                   "            break;\n",
                                   i, class_call(prog->usse2, op, call, sizeof(call), w), w);
        }
        if (cap - at < 512) {
            char *more = realloc(src, cap * 2);

            if (!more) {
                free(src);
                return NULL;
            }
            src = more;
            cap *= 2;
        }
    }
    snprintf(src + at, cap - at,
             "        default:\n"
             "            if (act) {\n"
             "                usse_fail(USSE_ERR_FETCH);\n"
             "            }\n"
             "            return;\n"
             "        }\n"
             "    }\n"
             "}\n");
    return src;
}

/*
 * c10 channel values over 255 as the host's float division rounds them, for -512 to 511 at index + 512: a
 * table keeps the gpu's inexact division out of the c10 reads (usse-core.glsl usse_c10_unit)
 */
static char *c10_table(void)
{
    size_t cap = 1024 * 14 + 128, at = 0;
    char *t = malloc(cap);

    if (!t) {
        return NULL;
    }
    at += (size_t)snprintf(t + at, cap - at, "const uint usse_c10_over_255[1024] = uint[1024](");
    for (int i = 0; i < 1024; i++) {
        float f = (float)(i - 512) / 255.0f;
        uint32_t u;

        memcpy(&u, &f, sizeof(u));
        at += (size_t)snprintf(t + at, cap - at, "%s0x%08xu", i ? "," : "", u);
    }
    snprintf(t + at, cap - at, ");\n");
    return t;
}

/*
 * the register array as one constant (USSE_REGS_ZERO), so usse_state_init clears it without a loop. the
 * compiler does not unroll a loop of more than a few dozen iterations, and an array a loop indexes lives in
 * scratch memory instead of registers
 */
static char *zero_regs(uint32_t file, bool usse2)
{
    uint32_t count = 4 * file + (usse2 ? 16 : 4);  /* the internal registers, see usse-core.glsl */
    size_t cap = 64 + (size_t)count * 4, at;
    char *z = malloc(cap);

    if (!z) {
        return NULL;
    }
    at = (size_t)snprintf(z, cap, "#define USSE_REGS_ZERO uint[%u](", count);
    for (uint32_t i = 0; i < count; i++) {
        at += (size_t)snprintf(z + at, cap - at, i ? ",0u" : "0u");
    }
    snprintf(z + at, cap - at, ")\n");
    return z;
}

char *sgx_usse_shader_source(const SGXUsseVariant *v, const char *prefix, const char *suffix)
{
    static const char *const parts_of[2][5] = {
        { sgx_glsl_usse_core, sgx_glsl_usse_alu, sgx_glsl_usse_int, sgx_glsl_usse_flow },
        { sgx_glsl2_usse_core, sgx_glsl2_usse_alu, sgx_glsl2_usse_int, sgx_glsl2_usse2, sgx_glsl2_usse_flow },
    };
    const char *const *parts = parts_of[v->usse2];
    size_t nparts = v->usse2 ? 5 : 4;
    uint32_t file = v->file < 1 ? 1 : (v->file > 128 ? 128 : v->file);
    char head[512];
    size_t len, at;
    char *src, *table = c10_table(), *zero = zero_regs(file, v->usse2);
    int n;

    if (!table || !zero) {
        free(table);
        free(zero);
        return NULL;
    }

    n = snprintf(head, sizeof(head),
                 "#version 450\n"
                 "#extension GL_KHR_shader_subgroup_basic : require\n"
                 "#extension GL_KHR_shader_subgroup_quad : require\n"
                 "#extension GL_KHR_shader_subgroup_arithmetic : require\n"
                 "#extension GL_EXT_shader_explicit_arithmetic_types_int64 : require\n"
                 "#define USSE_FILE %u\n"
                 "#define USSE_SCRATCH_N %u\n"
                 "%s%s",
                 file, v->scratch, v->quad ? "#define USSE_QUAD_MODE 1\n" : "",
                 v->interpreter ? "" : "#define USSE_NO_INTERPRETER 1\n");
    if (n < 0 || (size_t)n >= sizeof(head)) {
        free(table);
        free(zero);
        return NULL;
    }
    len = (size_t)n + strlen(zero) + strlen(table) + strlen(prefix) + strlen(suffix) + 3;
    for (size_t i = 0; i < nparts; i++) {
        len += strlen(parts[i]) + 1;
    }
    src = malloc(len);
    if (!src) {
        free(table);
        free(zero);
        return NULL;
    }
    at = 0;
    memcpy(src + at, head, (size_t)n);
    at += (size_t)n;
    at += (size_t)sprintf(src + at, "%s", zero);
    at += (size_t)sprintf(src + at, "%s", table);
    at += (size_t)sprintf(src + at, "%s\n", prefix);
    for (size_t i = 0; i < nparts; i++) {
        at += (size_t)sprintf(src + at, "%s\n", parts[i]);
    }
    sprintf(src + at, "%s\n", suffix);
    free(table);
    free(zero);
    return src;
}
