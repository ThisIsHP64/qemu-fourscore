/*
 * usse shader interpreter for the sgx535
 *
 * runs one shader instance at a time on the register files of the usse. the
 * encoding follows reference/powervr_sgx-docs/ISA.md and tools/fourscore_tools/usse.py.
 * only the instruction forms the guest's programs use are implemented; every
 * other form ends the run with USSE_ERR_UNSUPPORTED and the word that caused
 * it, so a render fails cleanly instead of drawing garbage.
 */
#ifndef HW_ARM_S5L8930_SGX_USSE_EXEC_H
#define HW_ARM_S5L8930_SGX_USSE_EXEC_H

#include "sgx-mem.h"

#define USSE_REGS 128
#define USSE_MAX_INSNS 4096
#define USSE_EMIT_LOG 16

typedef enum USSEStatus {
    USSE_OK = 0,
    USSE_ERR_FETCH,        /* code is not mapped, or has no end instruction */
    USSE_ERR_UNSUPPORTED,  /* an instruction form the interpreter does not model */
    USSE_ERR_REGISTER,     /* an operand names a register outside its file */
    USSE_ERR_LIMIT,        /* the program ran past the step limit */
} USSEStatus;

typedef struct USSEProgram {
    uint64_t insn[USSE_MAX_INSNS];
    uint32_t count;
} USSEProgram;

typedef struct USSEState {
    uint32_t r[USSE_REGS];   /* temporaries; r124 to r127 are the internal registers i0 to i3 */
    uint32_t pa[USSE_REGS];  /* primary attributes */
    uint32_t sa[USSE_REGS];  /* secondary attributes */
    uint32_t o[USSE_REGS];   /* outputs */
    bool p[4];               /* predicates */
    uint32_t idx[2];         /* index registers idx1 and idx2, zero at the start of a program */
    int32_t moe_inc[4];      /* repeat increments of dst, src0, src1, src2 (smlsi) */
    bool moe_swizzle[4];     /* an smlsi installed a swizzle for the operand (not modelled) */
    uint32_t emits;          /* emit instructions executed */
    uint32_t last_emit_target;
    /* the first two source operands of every emit.t0, which is how an end of tile program hands its
     * state words to the pixel back end; the log stops when it is full */
    uint32_t emit_words[USSE_EMIT_LOG];
    uint32_t emit_word_count;
    uint32_t steps;
    uint32_t fault_pc;       /* instruction index of the last error */
    uint64_t fault_word;
} USSEState;

void usse_state_init(USSEState *st);

/* reads the code at code_va up to and including its first end instruction */
USSEStatus usse_program_load(USSEProgram *prog, const SGXMem *mem, uint32_t code_va);

/* true when the instruction word carries an end flag */
bool usse_insn_is_end(uint64_t word);

USSEStatus usse_run(USSEState *st, const USSEProgram *prog);

const char *usse_status_name(USSEStatus status);

#endif
