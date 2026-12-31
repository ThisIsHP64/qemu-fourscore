/*
 * fourscore powervr sgx rendering on the host: the pixel stage's back end, the decoded textures kept between
 * renders, and the counters of both, shared by the sgx535 and the sgx543
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_ARM_S5L8930_SGX_HOST_H
#define HW_ARM_S5L8930_SGX_HOST_H

#include "hw/core/qdev-properties.h"
#include "qom/object.h"

struct SGXRenderJob;
struct SGXRenderStats;

typedef struct SGXHost {
    /*
     * pixel stage back end: "cpu" or "vulkan" (sgx/vk/), the vulkan device ("auto", "cpu" or part of a name)
     * and the file that keeps compiled pipelines between runs. a device that does not open leaves the cpu
     */
    char *renderer;
    char *render_device;
    char *render_cache;
    struct SGXVkPixel *gpu;
    /* decoded textures kept between renders (sgx/tex.c), so an unchanged texture is not decoded every frame */
    struct SGXTexStore *texstore;
    uint64_t gpu_us;
    /* microseconds of the renders' front end (stream walk, vertex programs, texture lookup) and target, depth
     * and stencil loads and stores */
    uint64_t front_us, io_us;
    /* draws the gpu pixel stage drew, left to the cpu (and of those, ones it cannot take at all), and stages it
     * drew again on the cpu after an error */
    uint32_t gpu_draws, cpu_fallback_draws, cpu_unsupported_draws, gpu_reruns;
    /* the vertex stage's share of front_us, the vertices the gpu shaded, the draws large enough for it that the cpu
     * shaded, and the gpu draws shaded again on the cpu after an error */
    uint64_t vertex_us, gpu_vertices;
    uint32_t cpu_vertex_draws, vertex_reruns;
} SGXHost;

/* draws whose pipeline is still compiling are left to the cpu, which is the default back end */
#define DEFINE_SGX_HOST_PROPERTIES(state, field) \
    DEFINE_PROP_STRING("renderer", state, field.renderer), \
    DEFINE_PROP_STRING("render-device", state, field.render_device), \
    DEFINE_PROP_STRING("render-cache", state, field.render_cache)

/* the counters as read only properties of obj, which h is part of */
void sgx_host_add_counters(SGXHost *h, Object *obj);

/* opens the back end the properties ask for. name starts the messages. false with errp set for a bad property */
bool sgx_host_open(SGXHost *h, const char *name, Error **errp);
void sgx_host_close(SGXHost *h);

/* makes job use the back end and the kept textures */
void sgx_host_attach(const SGXHost *h, struct SGXRenderJob *job);

/* adds a finished render to the counters */
void sgx_host_count(SGXHost *h, const struct SGXRenderStats *stats);
void sgx_host_reset_counters(SGXHost *h);

/*
 * logs a render that held the worker long enough for the driver to call the core hung, with where its time went, so
 * a stall can be traced to the stage (and the device) that caused it. *logged counts them, as only the first few
 * are worth a line
 */
void sgx_host_note_slow(const char *name, uint32_t render, const struct SGXRenderJob *job,
                        const struct SGXRenderStats *stats, int64_t us, uint32_t *logged);

#endif
