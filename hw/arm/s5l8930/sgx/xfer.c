/*
 * transfer objects of the sgx535 software renderer: a transfer (kind 2 packet) has no ta geometry, only a
 * background object and the objects of an isp 2d control stream. each is a rectangle in window space with a
 * texture coordinate per corner and a pds triple whose pixel program samples the source; they go through the
 * same tsp and isp stages as the draws of a render.
 *
 * layouts, from the guest driver (_SetupTransferBackgroundObjectState, _sgxMSAA4ResolveTextureTransfer,
 * _SetupTransferFastISP2DControlStream) and the probe's msaa resolve capture (docs/sgx535.md, session 51):
 *   background block: [0-2] pds secondary, middle, primary; [3-8] (u, v) of three corners; [9-10] 2, 0;
 *                     [11-16] the corners as (position, depth): top left, top right, bottom left
 *   2d stream:        words 0x08000000 | (object + 0x2c - base) >> 2, ended by c0000000 (the leading
 *                     4660xxxx word is a stream header)
 *   stream object:    [0-2] pds triple; [3-10] (u, v) of four corners; [11] ispa; [12-14] tsp and count words;
 *                     [15-22] the corners (position, depth) in the order top left, bottom left, bottom right,
 *                     top right
 * a position word holds 0x4000 + 32 * x in its high half and the same of y in its low half, in pixels of the
 * destination; a downscaling transfer's frame is twice that size. on the sgx543 it is 0x4000 + 16 * x, in pixels of the
 * frame, so the corners tell whether a transfer downscales (job.c).
 */
#include <stdio.h>
#include "render-internal.h"

#define COORD_BIAS 0x4000
#define COORD_STEP 32.0f
#define COORD_STEP_543 16.0f
#define STREAM_MAX_WORDS 64
#define STREAM_END 0xc0000000u
#define STREAM_OBJECT 0x08000000u
#define OBJECT_LINK_OFFSET 0x2c
#define BG_WORDS 17
#define OBJECT_WORDS 23
/* an object's own ispa is the background's: depth always, no depth write, opaque */
#define BG_ISPA 0x01d00000u
/* one output set of two components: the texture coordinate the pixel program samples with set 0 */
#define OBJECT_OUTPUT_SELECT (6u << 24)
#define OBJECT_TSP0 1u
#define SCREEN_SPACE_MTE (1u << 16)

typedef struct Corner {
    float x, y, z, u, v;
} Corner;

static float word_float(uint32_t w)
{
    return as_float(w);
}

static Corner corner(const Renderer *r, uint32_t pos, uint32_t depth, uint32_t u, uint32_t v)
{
    float step = r->job->core == SGX_CORE_543 ? COORD_STEP_543 : COORD_STEP / (float)sgx_job_downscale(r->job);
    Corner c = {
        .x = ((float)(pos >> 16) - COORD_BIAS) / step,
        .y = ((float)(pos & 0xffff) - COORD_BIAS) / step,
        .z = word_float(depth),
        .u = word_float(u),
        .v = word_float(v),
    };

    if (!(c.z >= 0.0f && c.z <= 1.0f)) {
        c.z = r->job->xfer_depth;
    }
    return c;
}

static uint32_t add_corner(Renderer *r, const Corner *c)
{
    Vertex v;

    memset(&v, 0, sizeof(v));
    v.x = c->x;
    v.y = c->y;
    v.z = c->z;
    v.w = 1.0f;
    v.clip[0] = c->x;
    v.clip[1] = c->y;
    v.clip[2] = c->z;
    v.clip[3] = 1.0f;
    v.var[0] = c->u;
    v.var[1] = c->v;
    v.psize = 1.0f;
    return vertex_add(r, &v);
}

/* one object: the ta state its pds triple and ispa make, then two triangles over its corners in fan order */
static bool add_object(Renderer *r, const uint32_t pds[3], uint32_t ispa, const Corner *c, uint32_t n)
{
    uint32_t id, idx[4];

    memset(&r->ta, 0, sizeof(r->ta));
    r->ta.isp[0][0] = r->ta.isp[1][0] = ispa;
    memcpy(r->ta.pds, pds, sizeof(r->ta.pds));
    r->ta.output_select = OBJECT_OUTPUT_SELECT;
    r->ta.tsp[0] = OBJECT_TSP0;
    r->ta.mte = SCREEN_SPACE_MTE;
    r->ta.wclamp = 1e-5f;
    id = draw_begin(r);
    if (id == UINT32_MAX || r->draws[id].pix.failed) {
        return false;
    }
    for (uint32_t i = 0; i < n; i++) {
        idx[i] = add_corner(r, &c[i]);
        if (idx[i] == UINT32_MAX) {
            note_error(r, "out of memory for transfer object corners");
            return false;
        }
    }
    if (!prim_add(r, idx[0], idx[1], idx[2], idx[0], id, true) ||
        !prim_add(r, idx[0], idx[2], idx[3], idx[0], id, true)) {
        note_error(r, "out of memory for transfer object primitives");
        return false;
    }
    return true;
}

/* the background object: three corners of a rectangle, the fourth completes the parallelogram */
static bool background_object(Renderer *r)
{
    uint32_t w[BG_WORDS];
    Corner c[4];

    if (!sgx_mem_read(r->mem, r->job->xfer_bg, w, sizeof(w))) {
        note_error(r, "transfer background block %#x unreadable", r->job->xfer_bg);
        return false;
    }
    for (int i = 0; i < 3; i++) {
        c[i] = corner(r, w[11 + 2 * i], w[12 + 2 * i], w[3 + 2 * i], w[4 + 2 * i]);
    }
    /* fan order: top left, top right, bottom right, bottom left */
    c[3] = c[2];
    c[2] = (Corner){ .x = c[1].x + c[3].x - c[0].x, .y = c[1].y + c[3].y - c[0].y, .z = c[1].z,
                     .u = c[1].u + c[3].u - c[0].u, .v = c[1].v + c[3].v - c[0].v };
    return add_object(r, w, BG_ISPA, c, 4);
}

static bool stream_object(Renderer *r, uint32_t addr)
{
    uint32_t w[OBJECT_WORDS];
    Corner c[4];

    if (!sgx_mem_read(r->mem, addr, w, sizeof(w))) {
        note_error(r, "transfer object %#x unreadable", addr);
        return false;
    }
    for (int i = 0; i < 4; i++) {
        c[i] = corner(r, w[15 + 2 * i], w[16 + 2 * i], w[3 + 2 * i], w[4 + 2 * i]);
    }
    return add_object(r, w, w[11], c, 4);
}

bool xfer_objects(Renderer *r)
{
    const SGXRenderJob *job = r->job;
    uint32_t base = job->xfer_stream & 0xfff00000u;
    bool ok = true;

    if (job->xfer_bg && !background_object(r)) {
        ok = false;
    }
    if (!job->xfer_stream) {
        return ok;
    }
    for (uint32_t i = 0; i < STREAM_MAX_WORDS; i++) {
        uint32_t word;

        if (!sgx_mem_read32(r->mem, job->xfer_stream + 4 * i, &word)) {
            note_error(r, "transfer control stream %#x unreadable", job->xfer_stream);
            return false;
        }
        if (word == STREAM_END) {
            return ok;
        }
        if ((word & 0xf8000000u) == STREAM_OBJECT &&
            !stream_object(r, base + ((word & 0x00ffffffu) << 2) - OBJECT_LINK_OFFSET)) {
            ok = false;
        }
    }
    note_error(r, "transfer control stream %#x has no end", job->xfer_stream);
    return false;
}
