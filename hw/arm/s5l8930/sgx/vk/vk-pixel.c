/*
 * gpu pixel stage of the sgx535 renderer, see vk-pixel.h
 */
#include <stdio.h>
#include <stdlib.h>
#include "vk-context.h"
#include "vk-pixel.h"

#define COPY_GROUP 256u
/* x groups per row of the grid: a dispatch dimension is only guaranteed to reach 65535 */
#define COPY_GRID_X 4096u

static const char copy_glsl[] =
    "#version 450\n"
    "layout(local_size_x = 256) in;\n"
    "layout(std430, binding = 0) readonly buffer Src { uint src[]; };\n"
    "layout(std430, binding = 1) writeonly buffer Dst { uint dst[]; };\n"
    "layout(push_constant) uniform P { uint count; } pc;\n"
    "void main()\n"
    "{\n"
    "    uint i = (gl_WorkGroupID.y * gl_NumWorkGroups.x + gl_WorkGroupID.x) * 256u + gl_LocalInvocationID.x;\n"
    "    if (i < pc.count) {\n"
    "        dst[i] = src[i];\n"
    "    }\n"
    "}\n";

struct SGXVkPixel {
    SGXVk *vk;
    SGXVkPipeline copy;
    SGXVkBuffer frame, scratch;
};

static bool build_pipeline(SGXVk *vk, SGXVkPipeline *p, const char *name, const char *glsl, uint32_t nbuffers,
                           uint32_t push_size, char *err, size_t errlen)
{
    uint32_t *spv;
    size_t nwords;
    bool ok;

    if (!sgx_vk_compile(vk, name, glsl, &spv, &nwords, err, errlen)) {
        return false;
    }
    ok = sgx_vk_pipeline_init(vk, p, spv, nwords, nbuffers, push_size, err, errlen);
    free(spv);
    return ok;
}

SGXVkPixel *sgx_vk_pixel_new(const char *device, const char *cache_path, char *err, size_t errlen)
{
    SGXVkPixel *px = calloc(1, sizeof(*px));

    if (!px) {
        snprintf(err, errlen, "out of memory");
        return NULL;
    }
    px->vk = sgx_vk_new(device, cache_path, err, errlen);
    if (!px->vk || !build_pipeline(px->vk, &px->copy, "copy", copy_glsl, 2, sizeof(uint32_t), err, errlen)) {
        sgx_vk_pixel_free(px);
        return NULL;
    }
    return px;
}

void sgx_vk_pixel_free(SGXVkPixel *px)
{
    if (!px) {
        return;
    }
    if (px->vk) {
        sgx_vk_flush(px->vk, NULL, 0);
        sgx_vk_buffer_destroy(px->vk, &px->frame);
        sgx_vk_buffer_destroy(px->vk, &px->scratch);
        if (px->copy.pipe) {
            sgx_vk_pipeline_destroy(px->vk, &px->copy);
        }
        sgx_vk_free(px->vk);
    }
    free(px);
}

const char *sgx_vk_pixel_device(const SGXVkPixel *px)
{
    return sgx_vk_info(px->vk)->name;
}

bool sgx_vk_pixel_roundtrip(SGXVkPixel *px, uint32_t *pixels, uint32_t width, uint32_t y0, uint32_t y1,
                            char *err, size_t errlen)
{
    uint32_t count = width * (y1 - y0), groups = (count + COPY_GROUP - 1) / COPY_GROUP;
    size_t bytes = (size_t)count * sizeof(uint32_t);
    uint32_t *rows = pixels + (size_t)y0 * width;
    SGXVkBuffer *bufs[2] = { &px->frame, &px->scratch };
    uint32_t gx = groups < COPY_GRID_X ? groups : COPY_GRID_X, gy = (groups + COPY_GRID_X - 1) / COPY_GRID_X;

    if (y1 <= y0 || width == 0) {
        return true;
    }
    return sgx_vk_buffer_reserve(px->vk, &px->frame, bytes, err, errlen) &&
           sgx_vk_buffer_reserve(px->vk, &px->scratch, bytes, err, errlen) &&
           sgx_vk_upload(px->vk, &px->frame, 0, rows, bytes, err, errlen) &&
           sgx_vk_dispatch(px->vk, &px->copy, bufs, &count, gx, gy, 1, err, errlen) &&
           sgx_vk_download(px->vk, &px->scratch, 0, rows, bytes, err, errlen) &&
           sgx_vk_flush(px->vk, err, errlen);
}
