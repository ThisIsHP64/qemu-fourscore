/*
 * gpu vertex stage of the sgx535 and sgx543 renderer: the vertex usse programs of a render's draws as compute
 * shaders. the cpu fetches each vertex's primary attributes and does everything after the program (vertex.c)
 */
#ifndef HW_ARM_S5L8930_SGX_VK_VERTEX_H
#define HW_ARM_S5L8930_SGX_VK_VERTEX_H

#include "../usse-exec.h"
#include "vk-pixel.h"

/* output words of a vertex past its output registers: the clip plane distances */
#define SGX_VK_VERTEX_CLIPS 8u

/* what a program's shader reads and writes for one draw */
typedef struct SGXVkVertexShape {
    uint32_t file;  /* registers per file, and so the draw's secondary attribute words */
    uint32_t pa;    /* primary attribute words a vertex */
    uint32_t o;     /* output registers a vertex, followed by SGX_VK_VERTEX_CLIPS words */
} SGXVkVertexShape;

/* one draw of a batch: n vertices whose inputs are in the batch's words at sa_at and pa_at */
typedef struct SGXVkVertexDraw {
    const SGXVkPipeline *pipe;
    SGXVkVertexShape shape;
    uint32_t n, sa_at, pa_at, out_at;
} SGXVkVertexDraw;

/*
 * the pipeline of a vertex program whose fetch fills pa registers 0 to pa_top - 1 and whose output registers are
 * read up to o_top - 1, and in shape what its shader reads and writes. NULL while it compiles, or when the gpu does not take the program: it branches, stores to
 * memory, loads from beyond local memory, or samples
 */
const SGXVkPipeline *sgx_vk_vertex_pipeline(SGXVkPixel *px, const USSEProgram *prog, uint32_t pa_top,
                                            uint32_t o_top, SGXVkVertexShape *shape);

/*
 * shades the draws in one batch and waits for it. *out is the draws' out_words results, valid until the next
 * vulkan command, and status[k] is nonzero when draw k failed and its results are void. false, with why in err,
 * when the device failed, which voids them all
 */
bool sgx_vk_vertex_run(SGXVkVertexLane *lane, const SGXVkVertexDraw *draws, uint32_t ndraws, const uint32_t *in,
                       size_t in_words, size_t out_words, const uint32_t **out, uint32_t *status, char *err,
                       size_t errlen);

#endif
