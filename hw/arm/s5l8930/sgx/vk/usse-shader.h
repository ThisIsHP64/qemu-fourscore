/*
 * glsl sources of the gpu usse interpreter (glsl/usse-*.glsl, a port of the c interpreter) put together
 * into one compute shader around a caller's own declarations and main
 */
#ifndef HW_ARM_S5L8930_SGX_VK_USSE_SHADER_H
#define HW_ARM_S5L8930_SGX_VK_USSE_SHADER_H

#include <stdbool.h>
#include <stdint.h>

typedef struct SGXUsseVariant {
    uint32_t file;      /* registers kept per file, 1 to 128 (see usse-core.glsl USSE_FILE) */
    uint32_t scratch;   /* local memory dwords, 0 when the programs never use ld / st on it */
    bool quad;          /* pixels as lanes of 2x2 quads with derivatives and implicit lod */
    bool interpreter;   /* usse_run() reads the words through usse_fetch(); false for a specialised
                         * program, whose usse_run_program() comes with the suffix */
    bool usse2;         /* the sgx543's instruction set: a shader only holds one core's */
} SGXUsseVariant;

/*
 * the full shader: version, extensions and the variant's defines, then prefix (the caller's buffers,
 * usse_fetch() and usse_texture_sample(), which the interpreter calls), the interpreter, then suffix (main).
 * malloc'd, NULL when out of memory
 */
char *sgx_usse_shader_source(const SGXUsseVariant *v, const char *prefix, const char *suffix);

struct USSEProgram;

/* true when the program's instructions run in an order known before it runs, so that its source has no loop */
bool sgx_usse_program_straight(const struct USSEProgram *prog);

/* the word without the absolute address of a phas.i, its target's instruction index in its place: a straight
 * program's words in this form decide its source wherever the code sits */
uint64_t sgx_usse_portable_word(const struct USSEProgram *prog, uint64_t word);

/*
 * the smallest variant a program fits: register files up to the highest register number its words name
 * plus room for 16 repeats, all 128 when it can index or offset registers at run time (index registers,
 * moe base and increments); local memory when it loads or stores. a program that still reaches past its
 * variant reports USSE_ERR_VARIANT, and the caller compiles it again with 128 registers
 */
void sgx_usse_program_variant(const struct USSEProgram *prog, bool quad, SGXUsseVariant *v);

/* the sa register the four texture words of an smp start at, false when its state operand is anything else */
bool sgx_usse_sample_state(bool usse2, uint64_t w, uint32_t *reg);

/* the code base the shader and pipeline key see: relative to instruction 0, or 0 when no target uses it */
uint32_t sgx_usse_relative_code_base(const struct USSEProgram *prog);

/*
 * glsl of `void usse_run_program()`: the run loop of usse-flow.glsl with the program's words as constants,
 * one switch case per instruction calling its class's executor directly, so the shader holds only the
 * classes the program uses and the compiler folds their decoding away. malloc'd, NULL when out of memory;
 * the shader around it must define USSE_NO_INTERPRETER
 */
char *sgx_usse_program_source(const struct USSEProgram *prog);

#endif
