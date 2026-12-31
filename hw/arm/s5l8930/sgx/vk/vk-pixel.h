/*
 * gpu pixel stage of the sgx535 renderer: owns the vulkan context, the buffers that stay on the device
 * between renders and the pipelines of the pixel programs, which worker threads compile in the background
 * (vk-stage.c drives a render through them)
 */
#ifndef HW_ARM_S5L8930_SGX_VK_PIXEL_H
#define HW_ARM_S5L8930_SGX_VK_PIXEL_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "tex-arena.h"
#include "vk-context.h"

typedef struct SGXVkPixel SGXVkPixel;
typedef struct SGXVkProgCache SGXVkProgCache;

/* the device buffers of a render, see vk/glsl/raster-head.glsl for their layouts */
enum { PX_FRAME, PX_DEPTH, PX_ISP, PX_PRIMS, PX_VERTS, PX_DRAWS, PX_BINS, PX_TEX, PX_NBUFFERS };

/*
 * where the vertex stage (vk-vertex.h) runs its batches. a render on its own uses vk, whose queue is the faster one. while
 * an earlier render's pixels own that, it uses a second lane, whose batches run beside them
 */
typedef struct SGXVkVertexLane {
    SGXVk *vk;
    SGXVkBuffer vin, vout, vstatus;
} SGXVkVertexLane;

struct SGXVkPixel {
    SGXVk *vk;
    SGXVkPipeline copy;
    SGXVkBuffer frame, scratch;
    SGXVkBuffer buf[PX_NBUFFERS];
    SGXVkVertexLane vertex[2];  /* by SGXRenderJob.beside */
    uint32_t vertex_min;  /* a draw with fewer vertices to shade stays on the cpu */
    SGXVkProgCache *progs;
    SGXVkTexArena tex;   /* the textures PX_TEX holds between renders, set up by the first render */
    bool wait;           /* lookups wait for a compile instead of leaving the draw to the cpu */
    uint32_t test_flags; /* SGX_VK_TEST_x, for the unit tests of the stage's cpu paths */
};

/* a smaller draw costs more to hand over than to shade */
#define SGX_VK_VERTEX_MIN 64u

/* every gpu stage counts as failed and is drawn again on the cpu */
#define SGX_VK_TEST_RERUN 1u
/* draws with an odd index run on the cpu, so frame state moves between the sides inside one render */
#define SGX_VK_TEST_ODD_DRAWS_CPU 2u
/* every draw the gpu shaded the vertices of counts as failed and is shaded again on the cpu */
#define SGX_VK_TEST_VERTEX_RERUN 4u
/* the vertex queue holds only a few vertices, so it empties in the middle of a render */
#define SGX_VK_TEST_SMALL_QUEUE 8u

/* opens the device (see sgx_vk_new for device and cache_path) and builds the fixed pipelines. with a
 * cache_path, compiled spir-v is also kept in the directory cache_path + "-spv" */
SGXVkPixel *sgx_vk_pixel_new(const char *device, const char *cache_path, char *err, size_t errlen);
void sgx_vk_pixel_free(SGXVkPixel *px);
const char *sgx_vk_pixel_device(const SGXVkPixel *px);

/* true makes every pipeline lookup wait for its compile (offline replay); false leaves pending ones out */
void sgx_vk_pixel_set_wait(SGXVkPixel *px, bool wait);

/*
 * the pipeline of a key (bytes that fully decide the shader), or NULL when it is not ready: a new key is
 * queued for the compile workers with the source make_source(ctx) builds (malloc'd glsl, NULL when it cannot
 * be built), and a key whose compile failed stays NULL. with wait set the call returns only once the compile
 * has ended
 */
const SGXVkPipeline *sgx_vk_pixel_pipeline(SGXVkPixel *px, const void *key, size_t keylen,
                                           char *(*make_source)(void *ctx), void *ctx);

/* the same for a shader with its own layout: nbuffers storage buffers and push_size bytes of push constants. key
 * spaces of different shaders must not overlap */
const SGXVkPipeline *sgx_vk_program_pipeline(SGXVkPixel *px, const void *key, size_t keylen, uint32_t nbuffers,
                                             uint32_t push_size, char *(*make_source)(void *ctx), void *ctx);

/* pipelines compiled, failed and still queued since the stage opened */
void sgx_vk_pixel_compile_counts(SGXVkPixel *px, uint32_t *ready, uint32_t *failed, uint32_t *pending);

/*
 * sends rows y0 to y1 of a frame through the gpu and back (upload, copy shader, download): proves the
 * buffers, the batch and the compiler on a device before the stage draws anything
 */
bool sgx_vk_pixel_roundtrip(SGXVkPixel *px, uint32_t *pixels, uint32_t width, uint32_t y0, uint32_t y1,
                            char *err, size_t errlen);

#endif
