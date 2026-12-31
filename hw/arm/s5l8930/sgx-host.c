/*
 * fourscore powervr sgx rendering on the host, see sgx-host.h
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/error-report.h"
#include "qapi/error.h"
#include "qapi/visitor.h"
#include "hw/arm/s5l8930/sgx-host.h"
#include "sgx/job.h"
#include "sgx/tex.h"
#ifdef CONFIG_SGX_VULKAN
#include "sgx/vk/vk-pixel.h"
#endif

/* a render this long (microseconds) is logged with its time split, since longer ones make the kext call the core hung */
#define SGX_SLOW_RENDER_US      100000
#define SGX_SLOW_RENDER_LOGS    8
/* decoded texture bytes kept between renders: a few screens of full size layers */
#define SGX_TEX_STORE_LIMIT     (256u << 20)

/* the gpu's fragment program pipelines as ready/failed/pending, empty without a gpu pixel stage */
static void sgx_get_gpu_programs(Object *obj, Visitor *v, const char *name, void *opaque, Error **errp)
{
    g_autofree char *text = NULL;

#ifdef CONFIG_SGX_VULKAN
    SGXHost *h = opaque;

    if (h->gpu) {
        uint32_t ready, failed, pending;

        sgx_vk_pixel_compile_counts(h->gpu, &ready, &failed, &pending);
        text = g_strdup_printf("%u/%u/%u", ready, failed, pending);
    }
#endif
    if (!text) {
        text = g_strdup("");
    }
    visit_type_str(v, name, &text, errp);
}

/* texture decodes the store saved and decodes it made, as hits/misses */
static void sgx_get_texture_decodes(Object *obj, Visitor *v, const char *name, void *opaque, Error **errp)
{
    SGXHost *h = opaque;
    uint64_t hits = 0, misses = 0;
    g_autofree char *text = NULL;

    if (h->texstore) {
        sgx_tex_store_counts(h->texstore, &hits, &misses);
    }
    text = g_strdup_printf("%" PRIu64 "/%" PRIu64, hits, misses);
    visit_type_str(v, name, &text, errp);
}

void sgx_host_add_counters(SGXHost *h, Object *obj)
{
    object_property_add_uint64_ptr(obj, "gpu-us", &h->gpu_us, OBJ_PROP_FLAG_READ);
    object_property_add_uint64_ptr(obj, "front-us", &h->front_us, OBJ_PROP_FLAG_READ);
    object_property_add_uint64_ptr(obj, "io-us", &h->io_us, OBJ_PROP_FLAG_READ);
    object_property_add_uint32_ptr(obj, "gpu-draws", &h->gpu_draws, OBJ_PROP_FLAG_READ);
    object_property_add_uint32_ptr(obj, "cpu-fallback-draws", &h->cpu_fallback_draws, OBJ_PROP_FLAG_READ);
    object_property_add_uint32_ptr(obj, "cpu-unsupported-draws", &h->cpu_unsupported_draws, OBJ_PROP_FLAG_READ);
    object_property_add_uint32_ptr(obj, "gpu-reruns", &h->gpu_reruns, OBJ_PROP_FLAG_READ);
    object_property_add_uint64_ptr(obj, "vertex-us", &h->vertex_us, OBJ_PROP_FLAG_READ);
    object_property_add_uint64_ptr(obj, "gpu-vertices", &h->gpu_vertices, OBJ_PROP_FLAG_READ);
    object_property_add_uint32_ptr(obj, "cpu-vertex-draws", &h->cpu_vertex_draws, OBJ_PROP_FLAG_READ);
    object_property_add_uint32_ptr(obj, "vertex-reruns", &h->vertex_reruns, OBJ_PROP_FLAG_READ);
    object_property_add(obj, "gpu-programs", "string", sgx_get_gpu_programs, NULL, NULL, h);
    object_property_add(obj, "texture-decodes", "string", sgx_get_texture_decodes, NULL, NULL, h);
}

bool sgx_host_open(SGXHost *h, const char *name, Error **errp)
{
    bool vulkan = h->renderer && strcmp(h->renderer, "vulkan") == 0;

    if (h->renderer && !vulkan && strcmp(h->renderer, "cpu") != 0) {
        error_setg(errp, "%s: renderer must be cpu or vulkan, not \"%s\"", name, h->renderer);
        return false;
    }
    h->texstore = sgx_tex_store_new(SGX_TEX_STORE_LIMIT);
    if (!h->texstore) {
        error_setg(errp, "%s: out of memory", name);
        return false;
    }
    if (!vulkan) {
        return true;
    }
#ifdef CONFIG_SGX_VULKAN
    char err[256];

    h->gpu = sgx_vk_pixel_new(h->render_device, h->render_cache, err, sizeof(err));
    if (h->gpu) {
        info_report("%s: gpu pixel stage on %s", name, sgx_vk_pixel_device(h->gpu));
    } else {
        warn_report("%s: no gpu pixel stage (%s), rendering on the cpu", name, err);
    }
#else
    warn_report("%s: built without vulkan and shaderc, rendering on the cpu", name);
#endif
    return true;
}

void sgx_host_close(SGXHost *h)
{
    sgx_tex_store_free(h->texstore);
    h->texstore = NULL;
#ifdef CONFIG_SGX_VULKAN
    sgx_vk_pixel_free(h->gpu);
#endif
    h->gpu = NULL;
}

void sgx_host_attach(const SGXHost *h, SGXRenderJob *job)
{
    job->gpu = h->gpu;
    job->texstore = h->texstore;
}

void sgx_host_count(SGXHost *h, const SGXRenderStats *stats)
{
    h->gpu_us += stats->gpu_us;
    h->front_us += stats->front_us;
    h->io_us += stats->io_us;
    h->gpu_draws += stats->gpu_draws;
    h->cpu_fallback_draws += stats->cpu_fallback_draws;
    h->cpu_unsupported_draws += stats->cpu_unsupported_draws;
    h->gpu_reruns += stats->gpu_reruns;
    h->vertex_us += stats->vertex_us;
    h->gpu_vertices += stats->gpu_vertices;
    h->cpu_vertex_draws += stats->cpu_vertex_draws;
    h->vertex_reruns += stats->vertex_reruns;
}

void sgx_host_reset_counters(SGXHost *h)
{
    h->gpu_us = 0;
    h->front_us = 0;
    h->io_us = 0;
    h->gpu_draws = 0;
    h->cpu_fallback_draws = 0;
    h->cpu_unsupported_draws = 0;
    h->gpu_reruns = 0;
    h->vertex_us = 0;
    h->gpu_vertices = 0;
    h->cpu_vertex_draws = 0;
    h->vertex_reruns = 0;
}

void sgx_host_note_slow(const char *name, uint32_t render, const SGXRenderJob *job, const SGXRenderStats *st, int64_t us,
                        uint32_t *logged)
{
    if (us < SGX_SLOW_RENDER_US || (*logged)++ >= SGX_SLOW_RENDER_LOGS) {
        return;
    }
    info_report("%s: render %u took %" PRId64 " ms on a %ux%u target: front %" PRIu64 " (vertex %" PRIu64 ")"
                " pixel %" PRIu64 " (gpu %" PRIu64 ": plan %" PRIu64 " save %" PRIu64 " copy %" PRIu64
                " wait %" PRIu64 ") io %" PRIu64 " ms; %u draws, %u on the gpu, %u fallback, %u reruns, "
                "%u gpu vertices, %u pixels",
                name, render, us / 1000, sgx_job_frame_width(job), sgx_job_frame_height(job),
                st->front_us / 1000, st->vertex_us / 1000, st->pixel_us / 1000, st->gpu_us / 1000,
                st->plan_us / 1000, st->save_us / 1000, st->copy_us / 1000, st->wait_us / 1000, st->io_us / 1000,
                st->draws, st->gpu_draws, st->cpu_fallback_draws, st->gpu_reruns, st->gpu_vertices, st->pixels);
}
