/*
 * usse shader interpreter for the sgx535
 *
 * runs shader instances on the register files of the usse: one instance for vertex and state tasks, a 2x2
 * quad in lock step for pixel tasks (derivatives and implicit texture lod need the neighbours). the encoding
 * follows reference/powervr_sgx/docs/ISA.md (an sgx545 description) where the 535's own captures and driver
 * agree, and the captures where they differ (efo bus order, see usse-int.c). a form nothing describes ends the
 * run with USSE_ERR_UNSUPPORTED and the word that caused it, so a draw fails cleanly instead of drawing garbage.
 *
 * a program with usse2 set runs the sgx543's instruction set instead (usse2-internal.h).
 */
#ifndef HW_ARM_S5L8930_SGX_USSE_EXEC_H
#define HW_ARM_S5L8930_SGX_USSE_EXEC_H

#include "sgx-mem.h"

#define USSE_REGS 128
#define USSE_MAX_INSNS 4096
#define USSE_EMIT_LOG 16
#define USSE_QUAD 4
#define USSE_SCRATCH 64

typedef enum USSEStatus {
    USSE_OK = 0,
    USSE_ERR_FETCH,        /* code is not mapped, or has no end instruction */
    USSE_ERR_UNSUPPORTED,  /* an instruction form the interpreter does not model */
    USSE_ERR_REGISTER,     /* an operand names a register outside its file */
    USSE_ERR_LIMIT,        /* the program ran past the step limit */
    USSE_ERR_SAMPLE,       /* a texture sample the texture unit could not serve */
} USSEStatus;

/*
 * the code a task can reach: a window of instructions starting at base_va. branch targets, called
 * functions and later phases are found by following the control flow from the entry when the program is
 * loaded, so the run itself never touches guest memory for code (pixel threads share one program)
 */
typedef struct USSEProgram {
    bool usse2;          /* the sgx543's instruction set */
    uint32_t base_va;    /* device address of insn[0] */
    uint32_t code_base;  /* the task's USE code base: origin of ba and phas.i targets */
    uint32_t entry;      /* index of the first instruction */
    uint32_t phase1;     /* index where a second phase starts once the first ends, or UINT32_MAX */
    uint32_t count;
    bool quad_ops;       /* derivatives or smp: the quad's helper lanes must run for their neighbours */
    bool mem_stores;     /* an hw 1e store: instances must run in order on one thread */
    uint64_t insn[USSE_MAX_INSNS];
} USSEProgram;

/* what an smp asks of the texture unit */
typedef struct USSESampleRequest {
    uint32_t state[4];  /* the texture control words, as a doutt would send them */
    uint32_t dim;       /* 1, 2 or 3 (3 is a cube map direction) */
    float coord[3];
    int lod_mode;       /* 0 from the gradients, 1 bias, 2 replace, 3 explicit gradients */
    float lod;          /* bias or level for modes 1 and 2 */
    float grad[6];      /* d/dx of s, t, r then d/dy of s, t, r */
    bool has_grad;      /* false when no neighbour could give gradients (a single instance): level 0 */
    bool raw;           /* .rdata: the texel as stored, no filtering */
    bool channels;      /* usse2: return each channel as f32 bits, not the texel's own packed format */
} USSESampleRequest;

typedef struct USSEEnv {
    void *opaque;
    /* samples one texel; writes up to four result registers and their count */
    bool (*sample)(void *opaque, const USSESampleRequest *req, uint32_t out[4], uint32_t *count);
    const SGXMem *mem;  /* ld and st, null when the task has no memory access */
} USSEEnv;

typedef struct USSEState {
    uint32_t r[USSE_REGS];   /* temporaries; r124 to r127 are the internal registers i0 to i3 */
    bool usse2;              /* set from the program */
    uint32_t internal_hi[4][3];  /* usse2: y, z and w of the 128 bit internal registers, x is in r124 to r127 */
    int16_t c10_alpha[4];    /* the 40 bit internal registers' fourth c10 channel, beside r124 to r127 */
    uint32_t pa[USSE_REGS];  /* primary attributes */
    uint32_t sa[USSE_REGS];  /* secondary attributes */
    uint32_t o[USSE_REGS];   /* outputs */
    bool p[4];               /* predicates */
    uint32_t idx[2];         /* index registers idx1 and idx2, zero at the start of a program */
    int32_t moe_inc[4];      /* repeat increments of dst, src0, src1, src2 (smlsi) */
    bool moe_swizzle[4];     /* the operand steps through moe_swz instead of by its increment */
    uint8_t moe_swz[4];      /* four 2 bit offsets per operand, iteration n uses bits 2n-2n+1 */
    uint32_t moe_base[4];    /* smbo base offsets */
    bool fc_c10;             /* setfc: the fixed point classes read bit 6 as a c10 flag (on at start) */
    bool fc_efo_f16;         /* setfc: efo reads bit 6 as an f16 flag (off at start) */
    uint32_t link;           /* return address of br [link], an instruction index */
    uint32_t next_phase;     /* index of the next phase's first instruction, 0 for none */
    bool has_next_phase;
    bool killed;             /* a visibility test failed: the pixel writes nothing */
    uint32_t clip[8];        /* clip plane distances written by fdpc / fddpc (as f32 bits) */
    uint32_t scratch_count;  /* entries of scratch_addr / scratch_val in use */
    uint32_t emits;          /* emit instructions executed */
    uint32_t last_emit_target;
    uint32_t emit_word_count;
    uint32_t steps;
    uint32_t fault_pc;       /* instruction index of the last error */
    uint64_t fault_word;
    /* run context, set by the caller or the quad runner */
    const USSEEnv *env;
    struct USSEState *quad[USSE_QUAD];  /* the quad this instance belongs to, null entries outside one */
    uint32_t lane;           /* 0 top left, 1 top right, 2 bottom left, 3 bottom right */
    bool helper;             /* runs only to give its neighbours derivatives: never stores */
    uint32_t facing;         /* special register g16: bit 0 set for a primitive clockwise in memory */
    uint32_t pc;             /* index into the program of the next instruction */
    bool done;
    /* the logs below are only read up to their counts, so usse_state_init leaves their contents alone */
    /* local memory (ld / st mode l) of this instance, keyed by dword address */
    uint32_t scratch_addr[USSE_SCRATCH];
    uint32_t scratch_val[USSE_SCRATCH];
    /* the first two source operands of every emit.t0, which is how an end of tile program hands its
     * state words to the pixel back end; the log stops when it is full */
    uint32_t emit_words[USSE_EMIT_LOG];
} USSEState;

void usse_state_init(USSEState *st);

/*
 * loads the code a task starting at entry_va can reach (code_base is the task's USE code base). phase_va,
 * when not 0, is where the task's second phase starts: the 535's discard programs end their first phase at
 * the visibility test and name the second (the colour write) in the doutu, not with a phas instruction
 */
USSEStatus usse_program_load(USSEProgram *prog, const SGXMem *mem, bool usse2, uint32_t code_base,
                             uint32_t entry_va, uint32_t phase_va);

/* true when some instruction names an absolute target (ba, phas.i): only then does the code base matter */
bool usse_program_uses_code_base(const USSEProgram *prog);

/* true when the instruction word carries an end flag */
bool usse_insn_is_end(uint64_t word);
bool usse2_insn_is_end(uint64_t word);

/* runs one instance from the program's entry */
USSEStatus usse_run(USSEState *st, const USSEProgram *prog);

/* runs a 2x2 quad in lock step; lanes may be helpers. stops at the first lane error and reports it in that
 * lane's fault fields; the returned index is the failing lane (or 0) */
USSEStatus usse_run_quad(USSEState *lanes[USSE_QUAD], const USSEProgram *prog, uint32_t *fault_lane);

const char *usse_status_name(USSEStatus status);

/* f16 helpers shared with the texture unit */
float usse_f16_to_f32(uint16_t h);
uint16_t usse_f32_to_f16(float f, bool round_nearest);

#endif
