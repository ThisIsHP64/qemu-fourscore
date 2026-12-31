/*
 * usse control flow, memory, texture sampling and the run loops, see usse-exec.h
 */
#include <stdlib.h>
#include "usse2-internal.h"
#if defined(__SSE__)
#include <xmmintrin.h>
#endif

#define STEP_LIMIT 65536
/* a table that holds nearly every program, and one for the largest that fits */
#define VISIT_SMALL 512
#define VISIT_SLOTS 8192

bool usse_insn_is_end(uint64_t w)
{
    uint32_t op = HI(w, 27, 31);

    switch (op) {
    case 0x07:  /* efo: h18-19 are its internal write select */
    case 0x09:  /* test and testmask take no end */
    case 0x0f:
    case 0x1b:  /* fdual: h18 is part of its primary op */
    case 0x1c:  /* smp, ld, st: h18 is a source bank bit */
    case 0x1d:
    case 0x1e:
        return false;
    case 0x08:
        /* h18 ends a pck in both repeat forms: the es2 compiler's one instruction pixel secondary
         * `pck.f16.f16 pa5, pa5.l2, pa5 [rcnt rpt=2 end]` is followed by stale code. ca's colour vertex task
         * also ends on its fourth pck; the shader after it runs as the doutu's second phase */
        return H1(w, 18);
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
        return group == 4 && HI(w, 24, 26) == 2 && H1(w, 19);  /* phas / phas.i end */
    }
    default:
        return H1(w, 18);
    }
}

/* usse2 moved the vector classes, whose bit 50 is an operand field in most of them */
bool usse2_insn_is_end(uint64_t w)
{
    switch (HI(w, 27, 31)) {
    case 0x00:
    case 0x01:
    case 0x02:
    case 0x04:
    case 0x05:
        return false;
    case 0x03:
    case 0x06:
        return H1(w, 18);
    case 0x07:
        return H1(w, 18) && !HI(w, 14, 15);  /* a conditional move extends a bank with it */
    default:
        return usse_insn_is_end(w);
    }
}

static bool insn_is_end(bool usse2, uint64_t w)
{
    return usse2 ? usse2_insn_is_end(w) : usse_insn_is_end(w);
}

/* the absolute instruction index a ba or phas.i names, counted from the task's code base */
static uint32_t absolute_target(uint32_t code_base, uint64_t w)
{
    return code_base + LO(w, 0, 17) * 8;
}

typedef struct VisitSlot {
    uint64_t word;
    uint32_t addr;
    bool used;
} VisitSlot;

typedef struct Visit {
    uint32_t count, limit, slots;
    VisitSlot slot[];
} Visit;

static bool visit_add(Visit *v, uint32_t addr, uint64_t word, bool *was_new)
{
    uint32_t h = (addr >> 3) * 2654435761u % v->slots;

    for (uint32_t i = 0; i < v->slots; i++, h = (h + 1) % v->slots) {
        VisitSlot *slot = &v->slot[h];

        if (!slot->used) {
            if (v->count >= v->limit) {
                return false;
            }
            *slot = (VisitSlot){ .word = word, .addr = addr, .used = true };
            v->count++;
            *was_new = true;
            return true;
        }
        if (slot->addr == addr) {
            *was_new = false;
            return true;
        }
    }
    return false;
}

/*
 * follows the control flow from the entry: branches (ba, br, both arms of a predicated one, the return
 * point of a call), later phases (phas.i) and the straight line code up to each end. the program is the
 * window between the lowest and highest reachable instruction, unreachable slots hold zero
 */
/* derivatives (hw 04, usse2's hw 01 and 02) and smp (hw 1c) read the other lanes of the quad */
static bool quad_aware(bool usse2, uint64_t w)
{
    uint32_t op = HI(w, 27, 31);

    return op == 0x1c || (usse2 ? usse2_is_deriv(w) : op == 0x04);
}

static USSEStatus program_walk(USSEProgram *prog, const SGXMem *mem, bool usse2, uint32_t code_base,
                               uint32_t entry_va, uint32_t phase_va, uint32_t slots, bool *full)
{
    Visit *v = calloc(1, sizeof(*v) + slots * sizeof(v->slot[0]));
    uint32_t *work = malloc(USSE_MAX_INSNS * sizeof(uint32_t)), nwork = 0;
    uint32_t lo = entry_va, hi = entry_va;
    USSEStatus status = USSE_OK;

    prog->usse2 = usse2;
    prog->count = 0;
    if (!v || !work) {
        free(v);
        free(work);
        return USSE_ERR_FETCH;
    }
    v->slots = slots;
    v->limit = slots / 2;
    work[nwork++] = entry_va;
    if (phase_va) {
        work[nwork++] = phase_va;
    }
    while (nwork) {
        uint32_t addr = work[--nwork];

        for (;;) {
            uint64_t w;
            bool fresh;

            if (!sgx_mem_read(mem, addr, &w, sizeof(w))) {
                status = USSE_ERR_FETCH;
                goto out;
            }
            if (!visit_add(v, addr, w, &fresh)) {
                *full = true;
                status = USSE_ERR_FETCH;
                goto out;
            }
            if (!fresh) {
                break;
            }
            lo = addr < lo ? addr : lo;
            hi = addr > hi ? addr : hi;

            uint32_t op = HI(w, 27, 31), group = HI(w, 20, 22);
            bool fall = !insn_is_end(usse2, w);

            if (op == 0x1f && group == 0) {
                uint32_t flow = HI(w, 6, 8);
                bool pred = HI(w, 24, 26) != 0, link = H1(w, 9);
                uint32_t target = 0;
                bool has_target = false;

                if (flow == 0 && !H1(w, 19)) {
                    target = absolute_target(code_base, w);
                    has_target = true;
                } else if (flow == 1) {
                    target = addr + (uint32_t)(sign_extend_bits(LO(w, 0, 17), 18) * 8);
                    has_target = true;
                }
                if (has_target) {
                    if (nwork < USSE_MAX_INSNS) {
                        work[nwork++] = target;
                    }
                    fall = pred || link;
                } else if (flow == 2) {
                    fall = pred;  /* lapc returns to the caller's link */
                }
            } else if (op == 0x1f && group == 4 && HI(w, 24, 26) == 2 && H1(w, 18) && LO(w, 0, 17)) {
                if (nwork < USSE_MAX_INSNS) {
                    work[nwork++] = absolute_target(code_base, w);
                }
            }
            if (!fall) {
                break;
            }
            addr += 8;
        }
    }
    if ((hi - lo) / 8 + 1 > USSE_MAX_INSNS) {
        status = USSE_ERR_FETCH;
        goto out;
    }
    prog->base_va = lo;
    prog->code_base = code_base;
    prog->entry = (entry_va - lo) / 8;
    prog->phase1 = phase_va ? (phase_va - lo) / 8 : UINT32_MAX;
    prog->count = (hi - lo) / 8 + 1;
    memset(prog->insn, 0, prog->count * sizeof(prog->insn[0]));
    prog->quad_ops = false;
    prog->mem_stores = false;
    for (uint32_t i = 0; i < slots; i++) {
        const VisitSlot *slot = &v->slot[i];

        if (slot->used) {
            prog->insn[(slot->addr - lo) / 8] = slot->word;
            prog->quad_ops |= quad_aware(usse2, slot->word);
            prog->mem_stores |= (slot->word >> 59) == 0x1e;
        }
    }
out:
    free(v);
    free(work);
    return status;
}

USSEStatus usse_program_load(USSEProgram *prog, const SGXMem *mem, bool usse2, uint32_t code_base,
                             uint32_t entry_va, uint32_t phase_va)
{
    bool full = false;
    USSEStatus status = program_walk(prog, mem, usse2, code_base, entry_va, phase_va, VISIT_SMALL, &full);

    return full ? program_walk(prog, mem, usse2, code_base, entry_va, phase_va, VISIT_SLOTS, &full) : status;
}

bool usse_program_uses_code_base(const USSEProgram *prog)
{
    for (uint32_t i = 0; i < prog->count; i++) {
        uint64_t w = prog->insn[i];

        if (HI(w, 27, 31) != 0x1f) {
            continue;
        }
        /* the same tests exec_special makes before it resolves a target */
        if (HI(w, 20, 22) == 0 && HI(w, 6, 8) == 0 && !H1(w, 19)) {
            return true;
        }
        if (HI(w, 20, 22) == 4 && HI(w, 24, 26) == 2 && H1(w, 18) && LO(w, 0, 17)) {
            return true;
        }
    }
    return false;
}

/* the index of an absolute target inside the program, or count when outside it */
static uint32_t target_index(const USSEProgram *prog, uint32_t addr)
{
    if (addr < prog->base_va || (addr - prog->base_va) / 8 >= prog->count) {
        return prog->count;
    }
    return (addr - prog->base_va) / 8;
}

/* atst8's alpha test: func is GL's - 0x200 */
static bool alpha_test(uint32_t func, uint32_t a, uint32_t ref)
{
    switch (func & 7) {
    case 0:
        return false;
    case 1:
        return a < ref;
    case 2:
        return a == ref;
    case 3:
        return a <= ref;
    case 4:
        return a > ref;
    case 5:
        return a != ref;
    case 6:
        return a >= ref;
    default:
        return true;
    }
}

/* usse2's emit.t0 sends three 64 bit operands, so an end of tile program hands over six words at once */
static USSEStatus log_emit2(USSEState *st, uint64_t w)
{
    VecOperand src[3] = {
        usse2_src0(LO(w, 14, 20), H1(w, 2), H1(w, 19), true, 8, VF_F32),
        usse2_src12(LO(w, 7, 13), LO(w, 30, 31), H1(w, 17), true, 8, VF_F32),
        usse2_src12(LO(w, 0, 6), LO(w, 28, 29), H1(w, 16), true, 8, VF_F32),
    };

    if (st->emit_word_count + 6 > USSE_EMIT_LOG) {
        return USSE_OK;
    }
    for (uint32_t i = 0; i < 6; i++) {
        uint32_t *out = &st->emit_words[st->emit_word_count + i];

        if (src[i / 2].bank == BANK_IMM) {
            *out = i & 1 ? 0 : src[i / 2].num;
        } else if (!usse2_read_bits(st, &src[i / 2], 0, i & 1, out)) {
            return USSE_ERR_REGISTER;
        }
    }
    st->emit_word_count += 6;
    return USSE_OK;
}

/* hw 1f: the special class. next is the index of the instruction to run after this one */
static USSEStatus exec_special(USSEState *st, const USSEProgram *prog, uint64_t w, uint32_t *next)
{
    uint32_t group = HI(w, 20, 22), op = HI(w, 24, 26);

    if (group == 0) {
        uint32_t flow = HI(w, 6, 8);

        if (flow == 5 || (flow == 0 && H1(w, 19))) {
            return USSE_OK;  /* nop, op0x98 */
        }
        if (st->usse2 && flow <= 1 && LO(w, 20, 21)) {
            return USSE_ERR_UNSUPPORTED;  /* branches on any or all lanes of the quad */
        }
        if (!usse_pred3(st, op)) {
            return USSE_OK;
        }
        switch (flow) {
        case 0:
        case 1: {
            uint32_t target = flow == 0 ? target_index(prog, absolute_target(prog->code_base, w))
                                        : st->pc + (uint32_t)sign_extend_bits(LO(w, 0, 17), 18);

            if (H1(w, 9)) {
                st->link = st->pc + 1;
            }
            *next = target;
            return USSE_OK;
        }
        case 2:
            *next = st->link;
            return USSE_OK;
        case 3: {
            uint32_t v;

            if (!usse_read(st, usse_operand_src(st, w, 1, true), 0, &v)) {
                return USSE_ERR_REGISTER;
            }
            st->link = v;
            return USSE_OK;
        }
        case 4:
            return usse_write(st, usse_operand_dst(st, w, false), 0, st->link) ? USSE_OK : USSE_ERR_REGISTER;
        default:
            return USSE_ERR_UNSUPPORTED;
        }
    }
    if (group == 1) {
        if (H1(w, 19) && op <= 3) {
            return USSE_ERR_UNSUPPORTED;  /* register forms of the moe setup */
        }
        switch (op) {
        case 2: {  /* smlsi: per operand an increment, or a swizzle when its flag is set */
            static const int shift[4] = { 24, 16, 8, 0 };
            static const int flag[4] = { 3, 2, 1, 0 };

            for (int i = 0; i < 4; i++) {
                uint32_t value = LO(w, shift[i], shift[i] + 7);

                st->moe_swizzle[i] = H1(w, flag[i]);
                if (st->moe_swizzle[i]) {
                    st->moe_swz[i] = (uint8_t)value;
                } else {
                    st->moe_inc[i] = sign_extend_bits(value, 8);
                }
            }
            return USSE_OK;
        }
        case 3:
        case 4: {  /* smbo sets the moe base offsets, imo adds to them */
            uint32_t v[4] = { HI(w, 4, 15), LO(w, 24, 31) | HI(w, 0, 3) << 8, LO(w, 12, 23), LO(w, 0, 11) };

            for (int i = 0; i < 4; i++) {
                if (op == 3) {
                    st->moe_base[i] = v[i];
                } else {
                    st->moe_base[i] += (uint32_t)sign_extend_bits(v[i], 12);
                }
            }
            return USSE_OK;
        }
        case 5:  /* setfc #efo_f16, #c10 */
            st->fc_efo_f16 = L1(w, 0);
            st->fc_c10 = L1(w, 8);
            return USSE_OK;
        default:
            return USSE_ERR_UNSUPPORTED;  /* smoa, smr, op0xfd: their effect is unknown */
        }
    }
    if ((group & 3) == 2) {
        switch (op) {
        case 0:  /* idf */
        case 1:  /* wdf: loads and samples complete at once here */
        case 2:  /* op0xd7 */
        case 5:  /* lock / release: one instance runs at a time per quad */
            return USSE_OK;
        case 3:  /* emit: the caller reads the outputs after the run */
            st->emits++;
            st->last_emit_target = HI(w, 14, 15);
            if (st->usse2) {
                return st->last_emit_target == 0 ? log_emit2(st, w) : USSE_OK;
            }
            if (st->last_emit_target == 0 && st->emit_word_count + 2 <= USSE_EMIT_LOG) {
                uint32_t v0, v1;

                if (!usse_read(st, usse_decode_src0(w, 19), 0, &v0) ||
                    !usse_read(st, usse_operand_src(st, w, 1, true), 0, &v1)) {
                    return USSE_ERR_REGISTER;
                }
                st->emit_words[st->emit_word_count++] = v0;
                st->emit_words[st->emit_word_count++] = v1;
            }
            return USSE_OK;
        case 4: {  /* limm */
            Operand dst = usse_operand_dst(st, w, true);
            uint32_t imm = LO(w, 0, 20) | HI(w, 4, 8) << 21 | HI(w, 12, 17) << 26;

            if (!usse_pred3(st, HI(w, 9, 11))) {
                return USSE_OK;
            }
            if (dst.bank == BANK_BAD) {
                return USSE_ERR_UNSUPPORTED;
            }
            return usse_write(st, dst, 0, imm) ? USSE_OK : USSE_ERR_REGISTER;
        }
        default:
            return USSE_ERR_UNSUPPORTED;  /* ldr / str and op0xd6 */
        }
    }
    if ((group & 3) == 3 && st->usse2) {
        /* kill: the one form of usse's atst8 slot vita3k knows. depthf is not modelled */
        if (op == 1 && !HI(w, 11, 19) && HI(w, 2, 8) == 0 && LO(w, 28, 31) == 0xf) {
            st->killed = usse_pred2(st, HI(w, 9, 10));
            return USSE_OK;
        }
        /* gl's discard: usse's atst8 with the alpha test word in src1 and none in src2 (h5) */
        if (op == 1 && HI(w, 3, 8) == 4 && !HI(w, 11, 17) && !H1(w, 19)) {
            uint32_t colour, alpha_word;

            if (!usse_read(st, usse_decode_src0(w, -1), 0, &colour) ||
                !usse_read(st, usse_operand_src(st, w, 1, false), 0, &alpha_word) ||
                !usse_write(st, usse_operand_dst(st, w, false), 0, colour)) {
                return USSE_ERR_REGISTER;
            }
            if (!usse_pred2(st, HI(w, 9, 10)) || !alpha_test(alpha_word >> 13, colour >> 24, alpha_word >> 24)) {
                st->killed = true;
            }
            return USSE_OK;
        }
        return USSE_ERR_UNSUPPORTED;
    }
    if ((group & 3) == 3) {
        switch (op) {
        case 0:
            return USSE_OK;  /* pcoeff / ptoff: the isp takes the triangle's own depth here */
        case 1: {
            /* atst8: the colour moves to dst; the pixel survives when the PRED2 predicate h9-10 holds and its
             * alpha passes the es1 alpha test packed in src2 (ref8 << 24 | func << 13); h6 writes the
             * result to the predicate in h7-8 */
            Operand dst = usse_operand_dst(st, w, false), src = usse_decode_src0(w, 19);
            uint32_t colour, alpha_word;
            bool pass;

            if (!usse_read(st, src, 0, &colour) || !usse_read(st, usse_operand_src(st, w, 2, true), 0, &alpha_word)) {
                return USSE_ERR_REGISTER;
            }
            pass = usse_pred2(st, HI(w, 9, 10)) && alpha_test(alpha_word >> 13, colour >> 24, alpha_word >> 24);
            if (!usse_write(st, dst, 0, colour)) {
                return USSE_ERR_REGISTER;
            }
            if (H1(w, 6)) {
                st->p[HI(w, 7, 8)] = pass;
            }
            if (!pass) {
                st->killed = true;
            }
            return USSE_OK;
        }
        case 3:  /* depthf: a false predicate kills the pixel */
            if (!usse_pred2(st, HI(w, 9, 10))) {
                st->killed = true;
            }
            return USSE_OK;
        default:
            return USSE_ERR_UNSUPPORTED;
        }
    }
    if (group == 4 && op == 2) {
        if (H1(w, 18) && LO(w, 0, 17)) {
            /* phas.i: the next phase starts at pc once this phase ends */
            st->next_phase = target_index(prog, absolute_target(prog->code_base, w));
            st->has_next_phase = true;
        }
        return USSE_OK;
    }
    return USSE_ERR_UNSUPPORTED;
}

/* the bytes of a load or store unit: d, w, b */
static uint32_t ldst_unit(uint32_t size)
{
    return size == 1 ? 2 : (size == 2 ? 1 : 4);
}

/* local memory (am 1: spills and temporary arrays) is private to the instance in this model, so instances
 * never share it and run on any thread. a small associative store keyed by the dword address */
static uint32_t *scratch_slot(USSEState *st, uint32_t addr, bool create)
{
    for (uint32_t i = 0; i < st->scratch_count; i++) {
        if (st->scratch_addr[i] == addr) {
            return &st->scratch_val[i];
        }
    }
    if (!create || st->scratch_count >= USSE_SCRATCH) {
        return NULL;
    }
    st->scratch_addr[st->scratch_count] = addr;
    st->scratch_val[st->scratch_count] = 0;
    return &st->scratch_val[st->scratch_count++];
}

static bool mem_load(USSEState *st, uint32_t am, uint32_t addr, uint32_t unit, uint32_t *out)
{
    uint32_t dword, shift = (addr & 3) * 8;

    if (am == 1) {
        uint32_t *slot = scratch_slot(st, addr & ~3u, false);

        dword = slot ? *slot : 0;
    } else if (!st->env || !st->env->mem || !sgx_mem_read32(st->env->mem, addr & ~3u, &dword)) {
        return false;
    }
    *out = unit == 4 ? dword : (dword >> shift) & (unit == 2 ? 0xffffu : 0xffu);
    return true;
}

static bool mem_store(USSEState *st, uint32_t am, uint32_t addr, uint32_t unit, uint32_t value)
{
    uint32_t shift = (addr & 3) * 8, mask = unit == 4 ? 0xffffffffu : (unit == 2 ? 0xffffu : 0xffu) << shift;
    uint32_t dword;

    if (am == 1) {
        uint32_t *slot = scratch_slot(st, addr & ~3u, true);

        if (!slot) {
            return false;
        }
        *slot = (*slot & ~mask) | (value << shift & mask);
        return true;
    }
    if (st->helper) {
        return true;  /* helper instances never store */
    }
    if (!st->env || !st->env->mem || !sgx_mem_read32(st->env->mem, addr & ~3u, &dword)) {
        return false;
    }
    dword = (dword & ~mask) | (value << shift & mask);
    return sgx_mem_write(st->env->mem, addr & ~3u, &dword, 4);
}

/* the base operand of ld / st: src0 slot with banks h2 (pa) and h18 (o), both for sa */
static Operand ldst_base(uint64_t w)
{
    static const Bank banks[4] = { BANK_R, BANK_PA, BANK_O, BANK_SA };

    return (Operand){ .bank = banks[H1(w, 2) | H1(w, 18) << 1], .num = LO(w, 14, 20) };
}

/* hw 1d ld: the address of offset i is base + unit * (i + 1) (ISA.md "Address") */
USSEStatus usse_exec_ld(USSEState *st, uint64_t w)
{
    Operand dst = { .bank = H1(w, 7) ? BANK_PA : BANK_R, .num = LO(w, 21, 27) };
    Operand off = usse_operand_src(st, w, 1, true);
    uint32_t am = HI(w, 10, 11), unit = ldst_unit(HI(w, 4, 5)), count = HI(w, 12, 15) + 1, base, o;

    if (H1(w, 22)) {
        return USSE_ERR_UNSUPPORTED;  /* eld */
    }
    if (!usse_pred3(st, HI(w, 24, 26))) {
        return USSE_OK;
    }
    if (HI(w, 4, 5) == 3 || off.bank == BANK_BAD) {
        return USSE_ERR_UNSUPPORTED;
    }
    if (!usse_read(st, ldst_base(w), 0, &base) || !usse_read(st, off, 0, &o)) {
        return USSE_ERR_REGISTER;
    }
    if (H1(w, 8)) {
        o++;  /* preinc */
    }
    for (uint32_t n = 0; n < count; n++) {
        uint32_t v;

        if (!mem_load(st, am, base + unit * (o + n + 1), unit, &v)) {
            return USSE_ERR_FETCH;
        }
        if (!usse_write(st, dst, (int32_t)n, v)) {
            return USSE_ERR_REGISTER;
        }
    }
    return USSE_OK;
}

/* hw 1e st: base, offset, data (src2) */
USSEStatus usse_exec_st(USSEState *st, uint64_t w)
{
    Operand off = usse_operand_src(st, w, 1, true), data = usse_operand_src(st, w, 2, true);
    uint32_t am = HI(w, 10, 11), unit = ldst_unit(HI(w, 4, 5)), count = HI(w, 12, 15) + 1, base, o;

    if (!usse_pred3(st, HI(w, 24, 26))) {
        return USSE_OK;
    }
    if (HI(w, 4, 5) == 3 || off.bank == BANK_BAD || data.bank == BANK_BAD) {
        return USSE_ERR_UNSUPPORTED;
    }
    if (!usse_read(st, ldst_base(w), 0, &base) || !usse_read(st, off, 0, &o)) {
        return USSE_ERR_REGISTER;
    }
    if (H1(w, 8)) {
        o++;
    }
    for (uint32_t n = 0; n < count; n++) {
        uint32_t v;

        if (!usse_read(st, data, (int32_t)n, &v)) {
            return USSE_ERR_REGISTER;
        }
        if (!mem_store(st, am, base + unit * (o + n + 1), unit, v)) {
            return USSE_ERR_FETCH;
        }
    }
    return USSE_OK;
}

/* hw 4: fdsx / fdsy over the quad. the derivative of src1 is the right (lower) lane's value minus the left
 * (upper) lane's in each pair; a lone instance has no neighbours and gets 0 */
USSEStatus usse_exec_deriv(USSEState **lanes, uint32_t nlanes, uint64_t w)
{
    bool fmt = H1(w, 22), dy = H1(w, 9);
    Operand dst = usse_decode_dst(w, true), src = usse_decode_src(w, 1, true);
    Repeat rep = usse_float_repeat(w);
    float res[USSE_QUAD][4];

    if (fmt) {
        src = usse_format_f16(src);
    }
    if (dst.bank == BANK_BAD || src.bank == BANK_BAD || rep.count > 4) {
        return USSE_ERR_UNSUPPORTED;
    }
    for (uint32_t l = 0; l < nlanes; l++) {
        USSEState *st = lanes[l];

        if (!usse_pred3(st, HI(w, 24, 26))) {
            continue;
        }
        for (uint32_t n = 0; n < rep.count; n++) {
            USSEState *a = st->quad[st->lane & (dy ? 1u : 2u)];
            USSEState *b = st->quad[(st->lane & (dy ? 1u : 2u)) | (dy ? 2u : 1u)];
            int32_t off = usse_repeat_offset(st, &rep, 2, n);
            float va = 0.0f, vb = 0.0f;

            if (!(rep.mask >> n & 1)) {
                continue;
            }
            if (a && b && (!usse_read_float(a, src, off, &va) || !usse_read_float(b, src, off, &vb))) {
                return USSE_ERR_REGISTER;
            }
            va = H1(w, 6) ? fabsf(va) : va;
            vb = H1(w, 6) ? fabsf(vb) : vb;
            res[l][n] = a && b ? (H1(w, 5) ? -(vb - va) : vb - va) : 0.0f;
        }
    }
    for (uint32_t l = 0; l < nlanes; l++) {
        USSEState *st = lanes[l];

        if (!usse_pred3(st, HI(w, 24, 26))) {
            continue;
        }
        for (uint32_t n = 0; n < rep.count; n++) {
            if (!(rep.mask >> n & 1)) {
                continue;
            }
            if (!usse_write(st, dst, usse_repeat_offset(st, &rep, 0, n), write_f32(res[l][n]))) {
                return USSE_ERR_REGISTER;
            }
        }
    }
    return USSE_OK;
}

/* the coordinate components of an smp: f32 registers, f16 halves, or c10 channels */
static bool smp_coord(USSEState *st, uint64_t w, uint32_t ncomp, float out[3])
{
    static const Bank banks[4] = { BANK_R, BANK_PA, BANK_O, BANK_SA };
    Operand op = { .bank = banks[H1(w, 2) | H1(w, 18) << 1], .num = LO(w, 14, 20) };

    for (uint32_t i = 0; i < ncomp; i++) {
        uint32_t v;

        if (H1(w, 3)) {
            if (!usse_read(st, op, (int32_t)(i / 2), &v)) {
                return false;
            }
            out[i] = usse_f16_to_f32((uint16_t)(v >> (16 * (i & 1))));
        } else if (H1(w, 4)) {
            if (!usse_read(st, op, 0, &v)) {
                return false;
            }
            out[i] = (float)sign_extend_bits(v >> (10 * i) & 0x3ff, 10) / 255.0f;
        } else {
            if (!usse_read(st, op, (int32_t)i, &v)) {
                return false;
            }
            out[i] = read_f32(v);
        }
    }
    return true;
}

/*
 * hw 1c: smp. the coordinate is src0 (dim + 1 components), the four texture words start at src1, src2
 * holds the bias, the level or the gradients. with no lod source the level comes from the quad's
 * coordinates (the right minus the left lane, the lower minus the upper); a lone instance samples level 0
 */
USSEStatus usse_exec_smp(USSEState **lanes, uint32_t nlanes, uint64_t w)
{
    uint32_t dim = HI(w, 10, 11) + 1, lod_mode = HI(w, 8, 9), ret = HI(w, 14, 15);
    uint32_t ncomp = dim > 3 ? 3 : dim;
    Operand dst = { .bank = H1(w, 7) ? BANK_PA : BANK_R, .num = LO(w, 21, 27) };
    Operand state = usse_decode_src(w, 1, true), lod = usse_decode_src(w, 2, true);
    float coord[USSE_QUAD][3] = { { 0 } };
    bool have[USSE_QUAD] = { false };

    if (dim > 3 || ret == 2 || state.bank == BANK_BAD || (lod_mode && lod.bank == BANK_BAD)) {
        return USSE_ERR_UNSUPPORTED;
    }
    for (uint32_t l = 0; l < nlanes; l++) {
        if (!smp_coord(lanes[l], w, ncomp, coord[lanes[l]->lane & 3])) {
            return USSE_ERR_REGISTER;
        }
        have[lanes[l]->lane & 3] = true;
    }
    /* lanes of the quad outside this group (they took another branch) still give their coordinates */
    for (uint32_t q = 0; q < USSE_QUAD && nlanes; q++) {
        USSEState *other = lanes[0]->quad[q];

        if (!have[q] && other && smp_coord(other, w, ncomp, coord[q])) {
            have[q] = true;
        }
    }
    for (uint32_t l = 0; l < nlanes; l++) {
        USSEState *st = lanes[l];
        USSESampleRequest req = { .dim = dim, .lod_mode = (int)lod_mode, .raw = ret == 1 };
        uint32_t out[4] = { 0 }, count = 0, lane = st->lane & 3;

        if (!usse_pred3(st, HI(w, 24, 26))) {
            continue;
        }
        for (int i = 0; i < 4; i++) {
            if (!usse_read(st, state, i, &req.state[i])) {
                return USSE_ERR_REGISTER;
            }
        }
        memcpy(req.coord, coord[lane], sizeof(req.coord));
        if (lod_mode == 1 || lod_mode == 2) {
            if (!usse_read_float(st, lod, 0, &req.lod)) {
                return USSE_ERR_REGISTER;
            }
        } else if (lod_mode == 3) {
            float g[6] = { 0 };

            /* ds/dx, ds/dy, dt/dx, dt/dy (and dr/dx, dr/dy): the level takes the longer vector, so the
             * order of x and y inside a pair does not matter */
            for (uint32_t i = 0; i < 2 * ncomp; i++) {
                if (!usse_read_float(st, lod, (int32_t)i, &g[i])) {
                    return USSE_ERR_REGISTER;
                }
            }
            for (uint32_t c = 0; c < ncomp; c++) {
                req.grad[c] = g[2 * c];
                req.grad[3 + c] = g[2 * c + 1];
            }
            req.has_grad = true;
        } else {
            uint32_t x0 = lane & 2u, x1 = x0 | 1u, y0 = lane & 1u, y1 = y0 | 2u;

            if (have[x0] && have[x1] && have[y0] && have[y1]) {
                for (uint32_t c = 0; c < ncomp; c++) {
                    req.grad[c] = coord[x1][c] - coord[x0][c];
                    req.grad[3 + c] = coord[y1][c] - coord[y0][c];
                }
                req.has_grad = true;
            }
        }
        if (!st->env || !st->env->sample || !st->env->sample(st->env->opaque, &req, out, &count)) {
            return USSE_ERR_SAMPLE;
        }
        for (uint32_t i = 0; i < count; i++) {
            if (!usse_write(st, dst, (int32_t)i, out[i])) {
                return USSE_ERR_REGISTER;
            }
        }
    }
    return USSE_OK;
}

/*
 * usse2's hw 1c: the same fields, with 64 bit register numbers for the coordinate, the texture words and the lod
 * source, and gradients as two vectors. the result is the texel's own format, or one float per channel
 */
static USSEStatus usse2_exec_smp(USSEState **lanes, uint32_t nlanes, uint64_t w)
{
    static const VecFormat coord_format[4] = { VF_F32, VF_F16, VF_C10, VF_O8 };
    uint32_t dim = HI(w, 10, 11) + 1, lod_mode = HI(w, 8, 9), conv = HI(w, 14, 15), cfmt = HI(w, 3, 4);
    uint32_t ncomp = dim > 3 ? 3 : dim, cmask = (1u << ncomp) - 1;
    VecOperand src = usse2_src0(LO(w, 14, 20), H1(w, 2), H1(w, 18), true, 8, coord_format[cfmt]);
    VecOperand state = usse2_src12(LO(w, 7, 13), LO(w, 30, 31), H1(w, 17), true, 8, VF_F32);
    VecOperand lod = usse2_src12(LO(w, 0, 6), LO(w, 28, 29), H1(w, 16), true, 8, coord_format[cfmt]);
    VecOperand dst = usse2_dst(LO(w, 21, 27), H1(w, 7) ? 2 : 0, false, false, 7, conv == 2 ? VF_F16 : VF_F32);
    float coord[USSE_QUAD][4] = { { 0 } };
    bool have[USSE_QUAD] = { false };

    /* gather and level queries (h5-6), and the conversion nothing is known to use */
    if (dim > 3 || conv == 1 || cfmt == 3 || HI(w, 5, 6) || state.bank > BANK_SA || state.internal) {
        return USSE_ERR_UNSUPPORTED;
    }
    for (uint32_t l = 0; l < nlanes; l++) {
        if (!usse2_read(lanes[l], &src, 0, cmask, coord[lanes[l]->lane & 3])) {
            return USSE_ERR_REGISTER;
        }
        have[lanes[l]->lane & 3] = true;
    }
    /* lanes of the quad outside this group (they took another branch) still give their coordinates */
    for (uint32_t q = 0; q < USSE_QUAD && nlanes; q++) {
        USSEState *other = lanes[0]->quad[q];

        if (!have[q] && other && usse2_read(other, &src, 0, cmask, coord[q])) {
            have[q] = true;
        }
    }
    for (uint32_t l = 0; l < nlanes; l++) {
        USSEState *st = lanes[l];
        USSESampleRequest req = { .dim = dim, .lod_mode = (int)lod_mode, .channels = conv != 0 };
        uint32_t out[4] = { 0 }, count = 0, lane = st->lane & 3;

        if (!usse_pred3(st, HI(w, 24, 26))) {
            continue;
        }
        for (uint32_t i = 0; i < 4; i++) {
            if (!usse2_read_bits(st, &state, 0, i, &req.state[i])) {
                return USSE_ERR_REGISTER;
            }
        }
        memcpy(req.coord, coord[lane], sizeof(req.coord));
        if (lod_mode == 1 || lod_mode == 2) {
            float v[4];

            if (!usse2_read(st, &lod, 0, 1, v)) {
                return USSE_ERR_REGISTER;
            }
            req.lod = v[0];
        } else if (lod_mode == 3) {
            float g[4] = { 0 };

            if (ncomp != 2) {
                return USSE_ERR_UNSUPPORTED;
            }
            if (!usse2_read(st, &lod, 0, 0xf, g)) {
                return USSE_ERR_REGISTER;
            }
            req.grad[0] = g[0];
            req.grad[1] = g[1];
            req.grad[3] = g[2];
            req.grad[4] = g[3];
            req.has_grad = true;
        } else {
            uint32_t x0 = lane & 2u, x1 = x0 | 1u, y0 = lane & 1u, y1 = y0 | 2u;

            if (have[x0] && have[x1] && have[y0] && have[y1]) {
                for (uint32_t c = 0; c < ncomp; c++) {
                    req.grad[c] = coord[x1][c] - coord[x0][c];
                    req.grad[3 + c] = coord[y1][c] - coord[y0][c];
                }
                req.has_grad = true;
            }
        }
        if (!st->env || !st->env->sample || !st->env->sample(st->env->opaque, &req, out, &count) || count > 4) {
            return USSE_ERR_SAMPLE;
        }
        if (conv) {
            float v[4];

            memcpy(v, out, sizeof(v));
            if (!usse2_write(st, &dst, 0, (1u << count) - 1, v)) {
                return USSE_ERR_REGISTER;
            }
            continue;
        }
        for (uint32_t i = 0; i < count; i++) {
            if (!usse2_write_bits(st, &dst, 0, i, out[i])) {
                return USSE_ERR_REGISTER;
            }
        }
    }
    return USSE_OK;
}

/* the quad aware classes */
static USSEStatus exec_quad(USSEState **lanes, uint32_t nlanes, uint64_t w)
{
    if (HI(w, 27, 31) == 0x1c) {
        return lanes[0]->usse2 ? usse2_exec_smp(lanes, nlanes, w) : usse_exec_smp(lanes, nlanes, w);
    }
    return lanes[0]->usse2 ? usse2_exec_deriv(lanes, nlanes, w) : usse_exec_deriv(lanes, nlanes, w);
}

/* the classes usse2 encodes its own way, and those it does not have */
static USSEStatus exec_one2(USSEState *st, const USSEProgram *prog, uint64_t w, uint32_t *next)
{
    uint32_t op = HI(w, 27, 31);

    switch (op) {
    case 0x00:
        return usse2_exec_vmad2(st, w);
    case 0x01:
    case 0x02:
        return usse2_exec_vnmad(st, w);
    case 0x03:
        return usse2_exec_vmad(st, w);
    case 0x04:
    case 0x05:
        return usse2_exec_vdual(st, w);
    case 0x06:
        return usse2_exec_vcomp(st, w);
    case 0x07:
        return usse2_exec_vmov(st, w);
    case 0x08:
        return usse2_exec_vpck(st, w);
    case 0x09:
        return usse2_exec_vtst(st, w, false);
    case 0x0f:
        return usse2_exec_vtst(st, w, true);
    case 0x0a ... 0x0d:
        return usse_exec_bitwise(st, w, op);
    case 0x10:
        return usse_exec_sop2(st, w);
    case 0x11:
        return usse_exec_sop3(st, w);
    case 0x12:
        return usse_exec_sopwm(st, w);
    case 0x13:
        return usse_exec_ima8(st, w);
    case 0x14:
        return usse_exec_ima16(st, w);
    case 0x15:
        return usse_exec_imae(st, w);
    case 0x18:
        return usse_exec_dot(st, w);
    case 0x19:  /* fpma, which shares its executor with ima8 */
        return usse_exec_ima8(st, w);
    case 0x1a:
        return usse_exec_ima32(st, w);
    case 0x1d:
        return usse_exec_ld(st, w);
    case 0x1e:
        return usse_exec_st(st, w);
    case 0x1f:
        return exec_special(st, prog, w, next);
    default:
        return USSE_ERR_UNSUPPORTED;
    }
}

/* one instruction of one instance, except the quad aware classes */
static USSEStatus exec_one(USSEState *st, const USSEProgram *prog, uint64_t w, uint32_t *next)
{
    uint32_t op = HI(w, 27, 31);

    if (prog->usse2) {
        return exec_one2(st, prog, w, next);
    }
    switch (op) {
    case 0x00:
    case 0x02:
    case 0x03:
        return usse_exec_float(st, w, op);
    case 0x01:
        return usse_exec_scalar(st, w);
    case 0x05:
        return usse_exec_move(st, w);
    case 0x06:
        return usse_exec_fmad16(st, w);
    case 0x07:
        return usse_exec_efo(st, w);
    case 0x08:
        return usse_exec_pck(st, w);
    case 0x09:
        return usse_exec_test(st, w, false);
    case 0x0f:
        return usse_exec_test(st, w, true);
    case 0x0a ... 0x0e:
        return usse_exec_bitwise(st, w, op);
    case 0x10:
        return usse_exec_sop2(st, w);
    case 0x11:
        return usse_exec_sop3(st, w);
    case 0x12:
        return usse_exec_sopwm(st, w);
    case 0x13:
    case 0x19:
        return usse_exec_ima8(st, w);
    case 0x14:
        return usse_exec_ima16(st, w);
    case 0x15:
        return usse_exec_imae(st, w);
    case 0x18:
        return usse_exec_dot(st, w);
    case 0x1a:
        return usse_exec_ima32(st, w);
    case 0x1b:
        return usse_exec_fdual(st, w);
    case 0x1d:
        return usse_exec_ld(st, w);
    case 0x1e:
        return usse_exec_st(st, w);
    case 0x1f:
        return exec_special(st, prog, w, next);
    default:
        return USSE_ERR_UNSUPPORTED;  /* hw 16 and 17: no compiler for this family emits them */
    }
}

/* moves an instance on after its instruction: to the branch target, the next phase at an end, or done */
static void advance(USSEState *st, uint64_t w, uint32_t next)
{
    if (st->killed) {
        st->done = true;
        return;
    }
    if (next != UINT32_MAX) {
        st->pc = next;
        return;
    }
    if (insn_is_end(st->usse2, w)) {
        if (st->has_next_phase) {
            st->pc = st->next_phase;
            st->has_next_phase = false;
            return;
        }
        st->done = true;
        return;
    }
    st->pc++;
}

static USSEStatus fail(USSEState *st, USSEStatus status, uint64_t w)
{
    st->fault_pc = st->pc;
    st->fault_word = w;
    return status;
}

/* a task starts at its entry with the second phase its doutu named, if any, queued */
static void start_task(USSEState *st, const USSEProgram *prog)
{
    st->usse2 = prog->usse2;
    st->steps = 0;
    st->pc = prog->entry;
    st->done = false;
    st->has_next_phase = prog->phase1 != UINT32_MAX;
    st->next_phase = st->has_next_phase ? prog->phase1 : 0;
}

/*
 * the alu reads and writes f32 denormals as zero, and the gpu path asks its driver to flush denormal
 * intermediates too (vk-context.c), so a program runs with the host fpu flushing them: a product or sum
 * inside one instruction then rounds the same on both paths. the caller's mode comes back afterwards, since
 * the same thread may run tcg, whose hardfloat paths rely on ieee denormals
 */
#if defined(__SSE__)
#define FTZ_DAZ (_MM_FLUSH_ZERO_ON | 0x0040u)   /* 0x0040 is denormals are zero */
typedef unsigned int HostFpMode;

static inline HostFpMode host_fp_flush(void)
{
    HostFpMode old = _mm_getcsr();

    if ((old & FTZ_DAZ) != FTZ_DAZ) {
        _mm_setcsr(old | FTZ_DAZ);
    }
    return old;
}

static inline void host_fp_restore(HostFpMode old)
{
    if ((old & FTZ_DAZ) != FTZ_DAZ) {
        _mm_setcsr(old);
    }
}
#elif defined(__aarch64__)
#define FPCR_FZ (1ull << 24)
typedef uint64_t HostFpMode;

static inline HostFpMode host_fp_flush(void)
{
    HostFpMode old;

    __asm__ volatile("mrs %0, fpcr" : "=r"(old));
    if (!(old & FPCR_FZ)) {
        __asm__ volatile("msr fpcr, %0" : : "r"(old | FPCR_FZ));
    }
    return old;
}

static inline void host_fp_restore(HostFpMode old)
{
    if (!(old & FPCR_FZ)) {
        __asm__ volatile("msr fpcr, %0" : : "r"(old));
    }
}
#else
/* other hosts keep ieee denormals: only intermediates that go denormal can then differ from the gpu path */
typedef int HostFpMode;

static inline HostFpMode host_fp_flush(void)
{
    return 0;
}

static inline void host_fp_restore(HostFpMode old)
{
    (void)old;
}
#endif

static USSEStatus run_lone(USSEState *st, const USSEProgram *prog)
{
    start_task(st, prog);
    while (!st->done) {
        uint64_t w;
        uint32_t next = UINT32_MAX;
        USSEStatus status;

        if (st->pc >= prog->count) {
            return fail(st, USSE_ERR_FETCH, 0);
        }
        w = prog->insn[st->pc];
        if (++st->steps > STEP_LIMIT) {
            return fail(st, USSE_ERR_LIMIT, w);
        }
        if (quad_aware(prog->usse2, w)) {
            USSEState *one = st;

            status = exec_quad(&one, 1, w);
        } else {
            status = exec_one(st, prog, w, &next);
        }
        if (status != USSE_OK) {
            return fail(st, status, w);
        }
        advance(st, w, next);
    }
    return USSE_OK;
}

static USSEStatus run_quad(USSEState *lanes[USSE_QUAD], const USSEProgram *prog, uint32_t *fault_lane)
{
    *fault_lane = 0;
    for (uint32_t l = 0; l < USSE_QUAD; l++) {
        if (lanes[l]) {
            start_task(lanes[l], prog);
        }
    }
    for (;;) {
        USSEState *group[USSE_QUAD];
        uint32_t n = 0, pc = UINT32_MAX;
        uint64_t w;

        /* the lowest pc among the running lanes goes next, so lanes that branched apart meet again */
        for (uint32_t l = 0; l < USSE_QUAD; l++) {
            if (lanes[l] && !lanes[l]->done && lanes[l]->pc < pc) {
                pc = lanes[l]->pc;
            }
        }
        if (pc == UINT32_MAX) {
            return USSE_OK;
        }
        for (uint32_t l = 0; l < USSE_QUAD; l++) {
            if (lanes[l] && !lanes[l]->done && lanes[l]->pc == pc) {
                group[n++] = lanes[l];
            }
        }
        if (pc >= prog->count) {
            *fault_lane = group[0]->lane;
            return fail(group[0], USSE_ERR_FETCH, 0);
        }
        w = prog->insn[pc];
        if (++group[0]->steps > STEP_LIMIT) {
            *fault_lane = group[0]->lane;
            return fail(group[0], USSE_ERR_LIMIT, w);
        }
        if (quad_aware(prog->usse2, w)) {
            USSEStatus status = exec_quad(group, n, w);

            if (status != USSE_OK) {
                *fault_lane = group[0]->lane;
                return fail(group[0], status, w);
            }
            for (uint32_t i = 0; i < n; i++) {
                advance(group[i], w, UINT32_MAX);
            }
            continue;
        }
        for (uint32_t i = 0; i < n; i++) {
            uint32_t next = UINT32_MAX;
            USSEStatus status = exec_one(group[i], prog, w, &next);

            if (status != USSE_OK) {
                *fault_lane = group[i]->lane;
                return fail(group[i], status, w);
            }
            advance(group[i], w, next);
        }
    }
}

USSEStatus usse_run(USSEState *st, const USSEProgram *prog)
{
    HostFpMode mode = host_fp_flush();
    USSEStatus status = run_lone(st, prog);

    host_fp_restore(mode);
    return status;
}

USSEStatus usse_run_quad(USSEState *lanes[USSE_QUAD], const USSEProgram *prog, uint32_t *fault_lane)
{
    HostFpMode mode = host_fp_flush();
    USSEStatus status = run_quad(lanes, prog, fault_lane);

    host_fp_restore(mode);
    return status;
}
