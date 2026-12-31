/*
 * isp stage of the sgx535 software renderer: rasterises a triangle in 2x2 quads, runs the visibility,
 * stencil and depth tests, the fragment program and the colour write
 *
 * the isp words follow STATE.md section 3 (sgx545): ispa b0-7 stencil reference, b8 stencil on, b11 two
 * sided, b20 no depth write, b21 no colour write, b22-24 depth compare, b25-27 pass type; ispb b4-7 colour
 * mask (r 8, g 4, b 2, a 1); ispc b0-7 write mask, b8-15 compare mask, b16-18 zpass, b19-21 zfail, b22-24
 * sfail, b25-27 compare. the 535's own driver (`_sgxSetupRenderState`) puts the line width - 1 in ispa
 * b28-31 and the depth bias in ispb: b15-19 glPolygonOffset units, b20-24 its factor, each rounded away
 * from zero and clamped to a signed 5 bit field. the 535 captures agree on every field they use (ispa 01d00300, 03d00300, 07e00100,
 * ispb 000000f0, ispc 0e000000, the pass 3 set and reset values); the stencil and depth fields beyond always
 * and keep are the 545's
 */
#include <math.h>
#include "render-internal.h"

enum { CMP_NEVER, CMP_LESS, CMP_EQUAL, CMP_LEQUAL, CMP_GREATER, CMP_NOTEQUAL, CMP_GEQUAL, CMP_ALWAYS };

static bool compare(uint32_t func, float a, float b)
{
    switch (func) {
    case CMP_NEVER:
        return false;
    case CMP_LESS:
        return a < b;
    case CMP_EQUAL:
        return a == b;
    case CMP_LEQUAL:
        return a <= b;
    case CMP_GREATER:
        return a > b;
    case CMP_NOTEQUAL:
        return a != b;
    case CMP_GEQUAL:
        return a >= b;
    default:
        return true;
    }
}

static void stencil_op(uint8_t *s, uint32_t op, uint32_t ref, uint32_t write_mask)
{
    uint32_t v = *s;

    switch (op) {
    case 1:
        v = 0;
        break;
    case 2:
        v = ref;
        break;
    case 3:
        v = v < 255 ? v + 1 : 255;
        break;
    case 4:
        v = v > 0 ? v - 1 : 0;
        break;
    case 5:
        v = ~v;
        break;
    case 6:
        v = v + 1;
        break;
    case 7:
        v = v - 1;
        break;
    default:
        return;
    }
    *s = (uint8_t)((*s & ~write_mask) | (v & write_mask));
}

/* the bytes ispb's colour mask lets through, and half the bits of a pixel of half floats: the field is at b4 on the
 * sgx535 and b12 on the sgx543 */
static uint32_t colour_mask(uint32_t core, uint32_t ispa, uint32_t ispb, uint32_t half[2])
{
    uint32_t m = ispb >> (core == SGX_CORE_543 ? 12 : 4) & 0xf;

    if (!m && !(ispa >> 21 & 1)) {
        m = 0xf;  /* a mask of 0 always comes with ispa b21; without it the state never set ispb */
    }
    half[0] = (m & 2 ? 0xffffu : 0) | (m & 4 ? 0xffff0000u : 0);
    half[1] = (m & 8 ? 0xffffu : 0) | (m & 1 ? 0xffff0000u : 0);
    return (m & 2 ? 0xffu : 0) | (m & 4 ? 0xff00u : 0) | (m & 8 ? 0xff0000u : 0) | (m & 1 ? 0xff000000u : 0);
}

/* one depth unit of the bias; the driver passes gl's units unscaled whatever the depth format, so the step
 * of a 16 bit buffer is a guess that keeps coplanar layers apart without bleeding through nearby surfaces */
#define DEPTH_BIAS_UNIT (1.0 / 65536.0)

static int sext5(uint32_t v)
{
    return (int)(v & 0x1f) - (int)(v & 0x10) * 2;
}

/* gl's polygon offset for a triangle: factor times the larger depth slope plus units of the depth step. the
 * edge coefficients count 1/256 pixel steps, so the slope per pixel is SUBPIXEL times theirs. the fields are one
 * bit higher on the sgx543 */
static float depth_bias(uint32_t core, uint32_t ispb, const int32_t ea[3], const int32_t eb[3], const double z[3], int64_t area)
{
    int at = core == SGX_CORE_543 ? 16 : 15, units = sext5(ispb >> at), factor = sext5(ispb >> (at + 5));
    double dzdx, dzdy;

    if (!units && !factor) {
        return 0.0f;
    }
    dzdx = (ea[0] * z[0] + ea[1] * z[1] + ea[2] * z[2]) * SUBPIXEL / (double)area;
    dzdy = (eb[0] * z[0] + eb[1] * z[1] + eb[2] * z[2]) * SUBPIXEL / (double)area;
    return (float)(factor * fmax(fabs(dzdx), fabs(dzdy)) + units * DEPTH_BIAS_UNIT);
}

/* the largest snapped coordinate: twice the guard band (vertex.c), so lines and points widened past it still
 * fit; edge values then stay far inside int64 */
#define SNAP_LIMIT (32768 * SUBPIXEL)

/* a window coordinate in 1/256 pixel, rounded to nearest even; a coordinate that never went through the
 * guard band (window space objects) is clamped */
static int32_t snap(float v)
{
    float s = nearbyintf(v * (float)SUBPIXEL);

    if (!(s == s)) {
        return 0;
    }
    return s > (float)SNAP_LIMIT ? SNAP_LIMIT : (s < -(float)SNAP_LIMIT ? -SNAP_LIMIT : (int32_t)s);
}

static void fail_draw(Renderer *r, DrawState *ds)
{
    if (!__atomic_exchange_n(&ds->pix.failed, true, __ATOMIC_RELAXED)) {
        __atomic_fetch_add(&r->stats->skipped_draws, 1, __ATOMIC_RELAXED);
    }
}

__attribute__((optimize("fp-contract=off")))
bool isp_setup(const Renderer *r, const Prim *prim, PrimSetup *ps)
{
    const DrawState *ds = &r->draws[prim->draw];
    const Vertex *v0 = &r->verts[prim->v[0]], *v1 = &r->verts[prim->v[1]], *v2 = &r->verts[prim->v[2]];
    int64_t sx[3] = { snap(v0->x), snap(v1->x), snap(v2->x) }, sy[3] = { snap(v0->y), snap(v1->y), snap(v2->y) };
    int64_t area = (sx[1] - sx[0]) * (sy[2] - sy[0]) - (sx[2] - sx[0]) * (sy[1] - sy[0]);
    int x0, x1, y0, y1;

    if (area == 0) {
        return false;
    }
    ps->v[0] = prim->v[0];
    ps->v[1] = prim->v[1];
    ps->v[2] = prim->v[2];
    ps->provoking = prim->provoking;
    ps->draw = prim->draw;
    ps->always_front = prim->always_front;
    ps->point = prim->point;
    ps->facing = area < 0;  /* g16 b0: counter clockwise in memory, the driver's sa5 says which is front */
    ps->group = 0;
    /* a positive area is clockwise as the target sits in memory (y down) */
    if (!prim->always_front) {
        if ((ds->cull == 1 && area > 0) || (ds->cull == 2 && area < 0)) {
            return false;
        }
        /* the first group holds the faces wound counter clockwise in memory */
        ps->group = ds->two_sided && area > 0 ? 1 : 0;
    }
    if (area < 0) {
        int64_t t;

        ps->v[1] = prim->v[2];
        ps->v[2] = prim->v[1];
        v1 = &r->verts[ps->v[1]];
        v2 = &r->verts[ps->v[2]];
        t = sx[1], sx[1] = sx[2], sx[2] = t;
        t = sy[1], sy[1] = sy[2], sy[2] = t;
        area = -area;
    }
    x0 = (int)floorf(fminf(v0->x, fminf(v1->x, v2->x)));
    x1 = (int)ceilf(fmaxf(v0->x, fmaxf(v1->x, v2->x)));
    y0 = (int)floorf(fminf(v0->y, fminf(v1->y, v2->y)));
    y1 = (int)ceilf(fmaxf(v0->y, fmaxf(v1->y, v2->y)));
    ps->x0 = x0 > ds->clip[0] ? x0 : ds->clip[0];
    ps->y0 = y0 > ds->clip[1] ? y0 : ds->clip[1];
    ps->x1 = x1 < ds->clip[2] ? x1 : ds->clip[2];
    ps->y1 = y1 < ds->clip[3] ? y1 : ds->clip[3];
    if (ps->y0 >= ps->y1 || ps->x0 >= ps->x1) {
        return false;
    }

    /* edge function e_i >= 0 inside; top-left edges include their boundary */
    const Vertex *vs[3] = { v0, v1, v2 };

    ps->area = area;
    ps->inv_area = 1.0f / (float)area;
    for (int i = 0; i < 3; i++) {
        int a = (i + 1) % 3, b = (i + 2) % 3;

        ps->ea[i] = (int32_t)(sy[a] - sy[b]);
        ps->eb[i] = (int32_t)(sx[b] - sx[a]);
        ps->ec[i] = sx[a] * sy[b] - sy[a] * sx[b];
        ps->top_left[i] = ps->ea[i] > 0 || (ps->ea[i] == 0 && ps->eb[i] > 0);
        ps->rw[i] = 1.0f / vs[i]->w;
    }
    ps->flat_z = v0->z == v1->z && v1->z == v2->z;
    ps->affine = v0->w == v1->w && v1->w == v2->w;
    ps->bias = 0.0f;
    if (!prim->always_front) {
        /* polygon offset applies to filled triangles only, not to expanded lines and points */
        const double zs[3] = { v0->z, v1->z, v2->z };

        ps->bias = depth_bias(r->job->core, ds->isp[ps->group][1], ps->ea, ps->eb, zs, area);
    }
    return true;
}

void isp_raster(Renderer *r, const Prim *prim, int row0, int row1, uint32_t *pixels)
{
    PrimSetup ps;

    if (isp_setup(r, prim, &ps)) {
        isp_raster_setup(r, &ps, row0, row1, pixels);
    }
}

__attribute__((optimize("fp-contract=off")))
void isp_raster_setup(Renderer *r, const PrimSetup *ps, int row0, int row1, uint32_t *pixels)
{
    DrawState *ds = &r->draws[ps->draw];
    const Prim p = { .v = { ps->v[0], ps->v[1], ps->v[2] }, .provoking = ps->provoking, .draw = ps->draw,
                     .always_front = ps->always_front, .point = ps->point };
    const Vertex *v0 = &r->verts[p.v[0]], *v1 = &r->verts[p.v[1]], *v2 = &r->verts[p.v[2]];
    const int32_t *ea = ps->ea, *eb = ps->eb;
    const int64_t *ec = ps->ec;
    const bool *top_left = ps->top_left;
    float inv_area = ps->inv_area, bias = ps->bias;
    uint32_t width = r->fb->width, facing = ps->facing;
    int x0 = ps->x0, x1 = ps->x1, y0 = ps->y0 > row0 ? ps->y0 : row0, y1 = ps->y1 < row1 ? ps->y1 : row1;
    uint32_t ispa = ds->isp[ps->group][0], ispb = ds->isp[ps->group][1], ispc = ds->isp[ps->group][2];
    bool stencil_on = ispa >> 8 & 1, depth_write = !(ispa >> 20 & 1);
    uint32_t depth_func = ispa >> 22 & 7, ref = ispa & 0xff;
    uint32_t s_wmask = ispc & 0xff, s_cmask = ispc >> 8 & 0xff, s_func = ispc >> 25 & 7;
    bool can_kill = ds->pass == PASS_DISCARD || ds->pass == PASS_PUNCH || ds->pass == PASS_DEPTH_ONLY;
    bool colour = ds->pass != PASS_DEPTH_ONLY && !(ispa >> 21 & 1);
    uint32_t words = r->fb->words == 2 ? 2 : 1, hmask[2], wmask = colour_mask(r->job->core, ispa, ispb, hmask);
    bool shade = ds->pass != PASS_VIEWPORT && (colour || can_kill);

    if (y0 >= y1) {
        return;
    }
    for (int qy = y0 & ~1; qy < y1; qy += 2) {
        for (int qx = x0 & ~1; qx < x1; qx += 2) {
            float bary[USSE_QUAD][3];
            bool live[USSE_QUAD] = { false };
            float z[USSE_QUAD];
            uint32_t nlive = 0;

            for (uint32_t l = 0; l < USSE_QUAD; l++) {
                int x = qx + (int)(l & 1), y = qy + (int)(l >> 1);
                /* the pixel centre in 1/256 pixel */
                int64_t px = (int64_t)x * SUBPIXEL + SUBPIXEL / 2, py = (int64_t)y * SUBPIXEL + SUBPIXEL / 2;
                bool inside = x >= x0 && x < x1 && y >= y0 && y < y1;

                for (int i = 0; i < 3; i++) {
                    int64_t e = ea[i] * px + eb[i] * py + ec[i];

                    if (e < 0 || (e == 0 && !top_left[i])) {
                        inside = false;
                    }
                    bary[l][i] = (float)e * inv_area;
                }
                if (!inside) {
                    continue;
                }
                size_t pix = (size_t)y * width + (size_t)x;

                if (ds->pass == PASS_VIEWPORT) {
                    /* ispc b25-27: 1 sets the visible bit under the object, 0 resets it */
                    r->mask[pix] = (ispc >> 25 & 7) == 1;
                    continue;
                }
                if (!r->mask[pix]) {
                    continue;
                }
                float zz = ps->flat_z ? v0->z + bias
                                      : bary[l][0] * v0->z + bary[l][1] * v1->z + bary[l][2] * v2->z + bias;

                z[l] = zz < 0.0f ? 0.0f : (zz > 1.0f ? 1.0f : zz);
                if (stencil_on && !compare(s_func, ref & s_cmask, r->stencil[pix] & s_cmask)) {
                    stencil_op(&r->stencil[pix], ispc >> 22 & 7, ref, s_wmask);
                    continue;
                }
                if (!compare(depth_func, z[l], r->depth[pix])) {
                    if (stencil_on) {
                        stencil_op(&r->stencil[pix], ispc >> 19 & 7, ref, s_wmask);
                    }
                    continue;
                }
                live[l] = true;
                nlive++;
            }
            if (!nlive) {
                continue;
            }
            USSEState st[USSE_QUAD], *lanes[USSE_QUAD];

            if (shade) {
                /* helper lanes only matter to a program that reads its neighbours */
                bool helpers = ds->pix.code->quad_ops;

                for (uint32_t l = 0; l < USSE_QUAD; l++) {
                    int x = qx + (int)(l & 1), y = qy + (int)(l >> 1);

                    if (!live[l] && !helpers) {
                        lanes[l] = NULL;
                        continue;
                    }
                    lanes[l] = &st[l];
                    usse_state_init(&st[l]);
                    st[l].env = &r->env;
                    st[l].lane = l;
                    st[l].helper = !live[l];
                    st[l].facing = facing;
                    if (ds->pix.has_sa) {
                        memcpy(st[l].sa, ds->pix.sa, sizeof(st[l].sa));
                    }
                    if (x < (int)width && y < (int)r->fb->height) {
                        memcpy(st[l].o, &r->fb->pixels[((size_t)y * width + (size_t)x) * words],
                               words * sizeof(st[l].o[0]));
                    }
                }
                for (uint32_t l = 0; l < USSE_QUAD; l++) {
                    if (lanes[l]) {
                        memcpy(st[l].quad, lanes, sizeof(st[l].quad));
                    }
                }
                if (!tsp_fill_quad(r, ds, &p, ps, (const float (*)[3])bary, lanes)) {
                    fail_draw(r, ds);
                    return;
                }
                uint32_t fault_lane;
                USSEStatus s = usse_run_quad(lanes, ds->pix.code, &fault_lane);

                if (s != USSE_OK) {
                    note_error(r, "fragment usse: %s (insn %u word %016llx)", usse_status_name(s),
                               st[fault_lane].fault_pc, (unsigned long long)st[fault_lane].fault_word);
                    fail_draw(r, ds);
                    return;
                }
            }
            for (uint32_t l = 0; l < USSE_QUAD; l++) {
                size_t pix = (size_t)(qy + (int)(l >> 1)) * width + (size_t)(qx + (int)(l & 1));

                if (!live[l] || (shade && can_kill && st[l].killed)) {
                    continue;
                }
                if (stencil_on) {
                    stencil_op(&r->stencil[pix], ispc >> 16 & 7, ref, s_wmask);
                }
                if (depth_write) {
                    r->depth[pix] = z[l];
                }
                if (colour) {
                    uint32_t *dst = &r->fb->pixels[pix * words];

                    if (words == 2) {
                        dst[0] = (dst[0] & ~hmask[0]) | (st[l].o[0] & hmask[0]);
                        dst[1] = (dst[1] & ~hmask[1]) | (st[l].o[1] & hmask[1]);
                    } else {
                        *dst = (*dst & ~wmask) | (st[l].o[0] & wmask);
                    }
                    (*pixels)++;
                }
            }
        }
    }
}
