/*
 * vertex stage of the sgx535 software renderer: runs the vertex pds program and usse tasks per index,
 * clips in homogeneous space, maps to the viewport and assembles every primitive type into triangles
 */
#include <math.h>
#include <pthread.h>
#include <stdio.h>
#include <stdlib.h>
#include <unistd.h>
#include "pds-exec.h"
#include "render-internal.h"

#define MAX_POINT_SIZE 511.0f
/*
 * the guard band: clipped primitives stay within GUARD_PX window pixels of the origin on both axes, which
 * keeps the snapped edge functions of isp.c in their integers. it is far beyond any target, so it only cuts
 * triangles that come near the w clamp or reach far past a viewport
 */
#define GUARD_PX 16384.0f
/* clip planes: w above the w clamp, near, far, the user planes, then the guard band's x max, x min, y max
 * and y min */
enum {
    PLANE_W = 0, PLANE_NEAR = 1, PLANE_FAR = 2, PLANE_USER = 3, PLANE_GUARD = PLANE_USER + MAX_CLIP_PLANES,
    NPLANES = PLANE_GUARD + 4
};
#define GUARD_PLANES (0xfu << PLANE_GUARD)
#define MAX_POLY (3 + NPLANES)

/* the signed distance of v to a plane, inside when >= 0 */
static float plane_dist(const Renderer *r, const Vertex *v, int plane)
{
    const float *vp = r->ta.viewport;
    /* window x is clip x / w times sx plus ox, so each guard side is a plane through the clip space origin */
    float sx = vp[1] * r->scale, ox = vp[0] * r->scale, sy = vp[3] * r->scale, oy = vp[2] * r->scale;

    switch (plane) {
    case PLANE_W:
        /* the ta's w clamp word (1e-5 in every capture) keeps the divide finite */
        return v->clip[3] - (r->ta.wclamp > 0.0f ? r->ta.wclamp : 1e-5f);
    case PLANE_NEAR:
        return v->clip[2] + v->clip[3];
    case PLANE_FAR:
        return v->clip[3] - v->clip[2];
    case PLANE_GUARD:
        return (GUARD_PX - ox) * v->clip[3] - sx * v->clip[0];
    case PLANE_GUARD + 1:
        return (GUARD_PX + ox) * v->clip[3] + sx * v->clip[0];
    case PLANE_GUARD + 2:
        return (GUARD_PX - oy) * v->clip[3] - sy * v->clip[1];
    case PLANE_GUARD + 3:
        return (GUARD_PX + oy) * v->clip[3] + sy * v->clip[1];
    default:
        return v->dist[plane - PLANE_USER];
    }
}

static uint32_t enabled_planes(const DrawState *ds)
{
    return 7u | ds->layout.clip_planes << PLANE_USER | GUARD_PLANES;
}

static void compute_outside(const Renderer *r, const DrawState *ds, Vertex *v)
{
    uint32_t planes = enabled_planes(ds);

    v->outside = 0;
    if (ds->screen_space) {
        return;
    }
    for (int p = 0; p < NPLANES; p++) {
        if ((planes >> p & 1) && !(plane_dist(r, v, p) >= 0.0f)) {
            v->outside |= 1u << p;
        }
    }
    /* behind the w clamp the guard distances flip sign, so they could reject a triangle that reaches the
     * screen; clip_planes adds the guard band to any primitive the w plane cuts instead */
    if (v->outside >> PLANE_W & 1) {
        v->outside &= ~GUARD_PLANES;
    }
}

/* the planes a primitive whose vertices are outside of planes is clipped against: the w plane's new vertices
 * can lie anywhere, so the guard band comes with it */
static uint32_t clip_planes(uint32_t planes)
{
    return planes >> PLANE_W & 1 ? planes | GUARD_PLANES : planes;
}

/* window position from the clip position; vertices outside the w plane are never drawn unclipped */
static void project(const Renderer *r, const DrawState *ds, Vertex *v)
{
    const float *vp = r->ta.viewport;
    float w = v->clip[3];

    if (ds->screen_space) {
        /* the driver's clear and pass type 3 objects give window coordinates and the depth itself */
        v->w = 1.0f;
        v->x = v->clip[0] * r->scale;
        v->y = v->clip[1] * r->scale;
        v->z = v->clip[2];
        return;
    }
    if (w == 0.0f) {
        w = 1e-30f;
    }
    v->w = w;
    v->x = (v->clip[0] / w * vp[1] + vp[0]) * r->scale;
    v->y = (v->clip[1] / w * vp[3] + vp[2]) * r->scale;
    v->z = v->clip[2] / w * vp[5] + vp[4];
}

uint32_t vertex_add(Renderer *r, const Vertex *v)
{
    if (r->nverts == r->cap_verts) {
        uint32_t cap = r->cap_verts ? r->cap_verts * 2 : 1024;
        Vertex *n = realloc(r->verts, (size_t)cap * sizeof(*n));

        if (!n) {
            return UINT32_MAX;
        }
        r->verts = n;
        r->cap_verts = cap;
    }
    r->verts[r->nverts] = *v;
    return r->nverts++;
}

bool prim_add(Renderer *r, uint32_t a, uint32_t b, uint32_t c, uint32_t provoking, uint32_t draw,
              bool always_front)
{
    if (r->nprims == r->cap_prims) {
        uint32_t cap = r->cap_prims ? r->cap_prims * 2 : 256;
        Prim *n = realloc(r->prims, (size_t)cap * sizeof(*n));

        if (!n) {
            return false;
        }
        r->prims = n;
        r->cap_prims = cap;
    }
    r->prims[r->nprims] = (Prim){ .v = { a, b, c }, .provoking = provoking, .draw = draw,
                                  .always_front = always_front };
    r->nprims++;
    return true;
}

/*
 * one vertex through the vertex pds program and its usse tasks. with serial_only set (the worker pool) a task
 * that stores to memory is not run: it sets the flag and fails, before any store, so the caller can shade the
 * whole draw again in order on one thread
 */
static bool run_vertex(Renderer *r, const DrawState *ds, uint32_t vpds, uint32_t data_words, uint32_t index,
                       Vertex *out, bool *serial_only)
{
    PDSResult res;
    USSEState st;
    uint32_t tasks[PDS_MAX_EVENTS][2], ntasks = 0;

    if (!pds_run(r->mem, r->job->core, vpds, data_words, index, 0, &res)) {
        note_error(r, "vertex program %#x did not run", vpds);
        return false;
    }
    usse_state_init(&st);
    st.env = &r->env;
    memcpy(st.sa, r->sa, sizeof(st.sa));
    for (uint32_t i = 0; i < res.count; i++) {
        const PDSEvent *e = &res.ev[i];

        if (e->dest == PDS_DOUTD) {
            uint32_t n = (e->w[1] & 0xff) + 1, reg = e->w[1] >> 8 & DOUTD_REG_MASK;
            uint32_t addr = e->w[0] + (e->x2 ? e->w[2] : 0);

            if (reg + n > USSE_REGS || !sgx_mem_read(r->mem, addr, &st.pa[reg], n * 4)) {
                note_error(r, "vertex fetch at %#x failed", addr);
                return false;
            }
        } else if (e->dest == PDS_DOUTU) {
            tasks[ntasks][0] = e->w[0];
            tasks[ntasks++][1] = e->w[1];
        }
    }
    for (uint32_t i = 0; i < ntasks; i++) {
        const USSEProgram *code = load_program(r, tasks[i][0], tasks[i][1]);
        USSEStatus s;

        if (!code) {
            note_error(r, "vertex code %#x unreadable", usse_task_address(r->job, tasks[i][0]));
            return false;
        }
        if (serial_only && code->mem_stores) {
            *serial_only = true;
            return false;
        }
        s = usse_run(&st, code);
        if (s != USSE_OK) {
            note_error(r, "vertex usse %#x: %s (insn %u word %016llx)", usse_task_address(r->job, tasks[i][0]),
                       usse_status_name(s), st.fault_pc, (unsigned long long)st.fault_word);
            return false;
        }
    }
    memset(out, 0, sizeof(*out));
    for (int k = 0; k < 4; k++) {
        out->clip[k] = as_float(st.o[k]);
    }
    for (int i = 0; i < MAX_VARYINGS; i++) {
        out->var[i] = as_float(st.o[4 + i]);
    }
    for (int k = 0; k < MAX_CLIP_PLANES; k++) {
        out->dist[k] = as_float(st.clip[k]);
    }
    /* the point size output is f32: glprobe case 21's `mov o6, sa7` moves a constant its vdm constants task
     * has already clamped and widened from f16 (`fmaxmin pa7, r0, pa8.f16.lo, pa7.f16.lo [fmt]`) */
    out->psize = ds->layout.psize >= 0 ? as_float(st.o[ds->layout.psize]) : 1.0f;
    compute_outside(r, ds, out);
    project(r, ds, out);
    return true;
}

/*
 * the vertex worker pool: started once per process and kept, since a frame has tens of draws and a thread
 * start per draw would cost more than the shading it splits. one draw at a time uses it; a second caller
 * (another renderer in a test or the replay tool) finds it busy and shades on its own thread
 */
#define VERTEX_MAX_THREADS 32
#define VERTEX_CHUNK 16          /* vertices a worker takes at once: few atomics, still even at the end */
#define VERTEX_PARALLEL_MIN 64   /* fewer unique vertices than this are shaded on the calling thread */

typedef struct VertexBatch {
    Renderer *r;
    const DrawState *ds;
    uint32_t vpds, data_words;
    const uint32_t *idx;
    Vertex *out;
    uint32_t n;
    uint32_t next;               /* atomic: first vertex not yet taken */
    bool failed;                 /* atomic: a vertex failed, the others stop */
    bool serial_only;            /* atomic: a task stores to memory */
} VertexBatch;

typedef struct VertexPool {
    pthread_mutex_t use;         /* held by the draw that owns the workers */
    pthread_mutex_t lock;
    pthread_cond_t work, done;
    VertexBatch *batch;
    uint64_t gen;                /* bumped per batch, so a worker joins each batch once */
    uint32_t wanted;             /* workers asked to join the current batch */
    uint32_t joined, running;
    uint32_t nthreads;
    bool started;
} VertexPool;

static VertexPool vpool = {
    .use = PTHREAD_MUTEX_INITIALIZER,
    .lock = PTHREAD_MUTEX_INITIALIZER,
    .work = PTHREAD_COND_INITIALIZER,
    .done = PTHREAD_COND_INITIALIZER,
};
static pthread_once_t vpool_once = PTHREAD_ONCE_INIT;

static void shade_batch(VertexBatch *b)
{
    for (;;) {
        uint32_t first = __atomic_fetch_add(&b->next, VERTEX_CHUNK, __ATOMIC_RELAXED);
        uint32_t end = first + VERTEX_CHUNK < b->n ? first + VERTEX_CHUNK : b->n;

        if (first >= b->n) {
            return;
        }
        for (uint32_t i = first; i < end; i++) {
            bool serial = false;

            if (__atomic_load_n(&b->failed, __ATOMIC_RELAXED)) {
                return;
            }
            if (!run_vertex(b->r, b->ds, b->vpds, b->data_words, b->idx[i], &b->out[i], &serial)) {
                if (serial) {
                    __atomic_store_n(&b->serial_only, true, __ATOMIC_RELAXED);
                }
                __atomic_store_n(&b->failed, true, __ATOMIC_RELAXED);
                return;
            }
        }
    }
}

static void *vpool_main(void *arg)
{
    uint64_t seen = 0;

    (void)arg;
    pthread_mutex_lock(&vpool.lock);
    for (;;) {
        VertexBatch *b;

        while (vpool.gen == seen || vpool.joined >= vpool.wanted) {
            if (vpool.gen != seen) {
                seen = vpool.gen;  /* enough workers already took this batch */
            }
            pthread_cond_wait(&vpool.work, &vpool.lock);
        }
        seen = vpool.gen;
        b = vpool.batch;
        vpool.joined++;
        vpool.running++;
        pthread_mutex_unlock(&vpool.lock);
        shade_batch(b);
        pthread_mutex_lock(&vpool.lock);
        if (--vpool.running == 0) {
            pthread_cond_signal(&vpool.done);
        }
    }
    return NULL;
}

static void vpool_start(void)
{
    long n = sysconf(_SC_NPROCESSORS_ONLN);
    uint32_t want = n > 1 ? (uint32_t)n - 1 : 0;  /* the caller is one more */
    pthread_attr_t attr;

    want = want > VERTEX_MAX_THREADS ? VERTEX_MAX_THREADS : want;
    pthread_attr_init(&attr);
    pthread_attr_setdetachstate(&attr, PTHREAD_CREATE_DETACHED);
    for (uint32_t i = 0; i < want; i++) {
        pthread_t t;

        if (pthread_create(&t, &attr, vpool_main, NULL) != 0) {
            break;
        }
        vpool.nthreads++;
    }
    pthread_attr_destroy(&attr);
    vpool.started = true;
}

/* host threads a draw may use besides the caller: the job's thread count (0 = every cpu) less one */
static uint32_t vertex_helpers(const Renderer *r)
{
    uint32_t want = r->job->threads ? r->job->threads - 1 : UINT32_MAX;

    return want < vpool.nthreads ? want : vpool.nthreads;
}

/*
 * shades idx[0..n) into out with the pool. false with *serial_only when a task stores to memory (nothing
 * stored yet), false on its own when a vertex failed (its error is noted), true when every vertex shaded
 */
static bool shade_parallel(Renderer *r, const DrawState *ds, uint32_t vpds, uint32_t data_words,
                           const uint32_t *idx, uint32_t n, Vertex *out, bool *serial_only)
{
    VertexBatch b = { .r = r, .ds = ds, .vpds = vpds, .data_words = data_words, .idx = idx, .out = out, .n = n };
    uint32_t helpers;

    *serial_only = false;
    pthread_once(&vpool_once, vpool_start);
    helpers = vertex_helpers(r);
    if (helpers == 0 || pthread_mutex_trylock(&vpool.use) != 0) {
        *serial_only = true;
        return false;
    }
    pthread_mutex_lock(&vpool.lock);
    vpool.batch = &b;
    vpool.wanted = helpers < (n + VERTEX_CHUNK - 1) / VERTEX_CHUNK ? helpers : (n + VERTEX_CHUNK - 1) / VERTEX_CHUNK;
    vpool.joined = 0;
    vpool.gen++;
    pthread_cond_broadcast(&vpool.work);
    pthread_mutex_unlock(&vpool.lock);
    shade_batch(&b);
    /* the batch lives on this stack: wait until every worker that joined has left it, and stop late joiners */
    pthread_mutex_lock(&vpool.lock);
    vpool.wanted = 0;
    while (vpool.running) {
        pthread_cond_wait(&vpool.done, &vpool.lock);
    }
    vpool.batch = NULL;
    pthread_mutex_unlock(&vpool.lock);
    pthread_mutex_unlock(&vpool.use);
    *serial_only = b.serial_only;
    return !b.failed;
}

/*
 * runs the draw's vertices not yet in the cache and gives each index its pool slot. vertices are added to
 * the pool in first use order whichever thread shaded them, so the primitives match a serial run exactly
 */
static bool shade_draw(Renderer *r, const DrawState *ds, uint32_t draw_id, uint32_t vpds, uint32_t data_words,
                       const uint32_t *indices, uint32_t count)
{
    uint32_t *fresh = malloc((size_t)count * sizeof(*fresh)), n = 0;
    Vertex *out = NULL;
    bool ok = true, serial = true;

    if (!fresh) {
        note_error(r, "out of memory shading draw %u", draw_id);
        return false;
    }
    for (uint32_t i = 0; i < count; i++) {
        uint32_t idx = indices[i];

        if (r->vcache_stamp[idx] != draw_id + 1) {
            r->vcache_stamp[idx] = draw_id + 1;
            fresh[n++] = idx;
        }
    }
    if (n >= VERTEX_PARALLEL_MIN && !getenv("SGX_VERTEX_SERIAL")) {
        out = malloc((size_t)n * sizeof(*out));
        if (out) {
            bool serial_only;

            ok = shade_parallel(r, ds, vpds, data_words, fresh, n, out, &serial_only);
            serial = !ok && serial_only;
            if (ok) {
                r->stats->parallel_vertices += n;
            }
            ok = ok || serial;
        }
    }
    for (uint32_t i = 0; ok && i < n; i++) {
        Vertex v;
        uint32_t slot;

        if (serial && !run_vertex(r, ds, vpds, data_words, fresh[i], &v, NULL)) {
            ok = false;
        } else if ((slot = vertex_add(r, serial ? &v : &out[i])) == UINT32_MAX) {
            ok = false;
        } else {
            r->vcache_slot[fresh[i]] = slot;
        }
    }
    if (!ok) {
        /* a draw that stops part way leaves no index claiming a slot it never got */
        for (uint32_t i = 0; i < n; i++) {
            r->vcache_stamp[fresh[i]] = 0;
        }
    }
    free(out);
    free(fresh);
    return ok;
}

static void lerp_vertex(const Vertex *a, const Vertex *b, float t, Vertex *out)
{
    for (int k = 0; k < 4; k++) {
        out->clip[k] = a->clip[k] + (b->clip[k] - a->clip[k]) * t;
    }
    for (int i = 0; i < MAX_VARYINGS; i++) {
        out->var[i] = a->var[i] + (b->var[i] - a->var[i]) * t;
    }
    for (int k = 0; k < MAX_CLIP_PLANES; k++) {
        out->dist[k] = a->dist[k] + (b->dist[k] - a->dist[k]) * t;
    }
    out->pc[0] = a->pc[0] + (b->pc[0] - a->pc[0]) * t;
    out->pc[1] = a->pc[1] + (b->pc[1] - a->pc[1]) * t;
    out->psize = a->psize + (b->psize - a->psize) * t;
}

/* sutherland hodgman against every plane some vertex is outside of; the polygon's vertices are pool
 * indices, new ones are appended to the pool */
static uint32_t clip_polygon(Renderer *r, const DrawState *ds, uint32_t planes, uint32_t *poly, uint32_t n)
{
    uint32_t tmp[MAX_POLY];

    for (int p = 0; p < NPLANES && n; p++) {
        uint32_t m = 0;

        if (!(planes >> p & 1)) {
            continue;
        }
        for (uint32_t i = 0; i < n; i++) {
            uint32_t ia = poly[i], ib = poly[(i + 1) % n];
            float da = plane_dist(r, &r->verts[ia], p), db = plane_dist(r, &r->verts[ib], p);

            if (da >= 0.0f) {
                tmp[m++] = ia;
            }
            if ((da >= 0.0f) != (db >= 0.0f) && m < MAX_POLY) {
                Vertex v;
                uint32_t idx;

                lerp_vertex(&r->verts[ia], &r->verts[ib], da / (da - db), &v);
                project(r, ds, &v);
                idx = vertex_add(r, &v);
                if (idx == UINT32_MAX) {
                    return 0;
                }
                tmp[m++] = idx;
            }
            if (m >= MAX_POLY) {
                break;
            }
        }
        memcpy(poly, tmp, m * sizeof(*poly));
        n = m;
    }
    return n;
}

static bool emit_triangle(Renderer *r, uint32_t draw, uint32_t a, uint32_t b, uint32_t c)
{
    uint32_t oa = r->verts[a].outside, ob = r->verts[b].outside, oc = r->verts[c].outside;
    uint32_t poly[MAX_POLY] = { a, b, c }, n;

    if (oa & ob & oc) {
        return true;  /* wholly outside one plane */
    }
    if (!(oa | ob | oc)) {
        return prim_add(r, a, b, c, c, draw, false);
    }
    n = clip_polygon(r, &r->draws[draw], clip_planes(oa | ob | oc), poly, 3);
    for (uint32_t i = 1; i + 1 < n; i++) {
        /* the last vertex of the original triangle keeps providing flat inputs */
        if (!prim_add(r, poly[0], poly[i], poly[i + 1], c, draw, false)) {
            return false;
        }
    }
    return true;
}

/* a vertex copy moved in window space, for the corners of lines and points */
static uint32_t corner(Renderer *r, uint32_t src, float x, float y, float pcx, float pcy)
{
    Vertex v = r->verts[src];

    v.x = x;
    v.y = y;
    v.pc[0] = pcx;
    v.pc[1] = pcy;
    v.outside = 0;
    return vertex_add(r, &v);
}

static bool emit_quad(Renderer *r, uint32_t draw, const uint32_t c[4], uint32_t provoking)
{
    for (int i = 0; i < 4; i++) {
        if (c[i] == UINT32_MAX) {
            return false;
        }
    }
    return prim_add(r, c[0], c[1], c[3], provoking, draw, true) &&
           prim_add(r, c[0], c[3], c[2], provoking, draw, true);
}

/* a line as the rectangle of its width around the segment, offset along the minor axis (gl's non
 * antialiased wide line); the hardware's diamond exit rule for width 1 is approximated by it */
static bool emit_line(Renderer *r, const DrawState *ds, uint32_t draw, uint32_t a, uint32_t b)
{
    uint32_t poly[MAX_POLY] = { a, b }, n = 2, planes = r->verts[a].outside | r->verts[b].outside;
    /* the 535 driver writes the line width - 1 to ispa b28-31, a whole number of pixels from 1 to 16 */
    float width = (float)((ds->isp[0][0] >> 28) + 1) * r->scale;

    if (r->verts[a].outside & r->verts[b].outside) {
        return true;
    }
    if (planes) {
        /* a segment is a two vertex polygon whose closing edge clips the same points */
        n = clip_polygon(r, ds, clip_planes(planes), poly, 2);
        if (n < 2) {
            return true;
        }
    }
    const Vertex *va = &r->verts[poly[0]], *vb = &r->verts[poly[1]];
    float dx = vb->x - va->x, dy = vb->y - va->y, ox = 0.0f, oy = 0.0f;
    float ax = va->x, ay = va->y, bx = vb->x, by = vb->y;
    uint32_t ia = poly[0], ib = poly[1], c[4];

    if (fabsf(dx) >= fabsf(dy)) {
        oy = width / 2.0f;
    } else {
        ox = width / 2.0f;
    }
    c[0] = corner(r, ia, ax - ox, ay - oy, 0, 0);
    c[1] = corner(r, ia, ax + ox, ay + oy, 0, 0);
    c[2] = corner(r, ib, bx - ox, by - oy, 0, 0);
    c[3] = corner(r, ib, bx + ox, by + oy, 0, 0);
    return emit_quad(r, draw, c, b);
}

/*
 * a point as the square [c - size/2, c + size/2). its sprite coordinate s runs 0 to 1 with x and t from the
 * highest memory row down: ios renders only to framebuffer objects, whose memory rows are gl's (row 0 at the
 * bottom), and the driver's gl_PointCoord program applies no flip, so t = 0 must be gl's top (glprobe case 21)
 */
static bool emit_point(Renderer *r, uint32_t draw, uint32_t v)
{
    const Vertex *p = &r->verts[v];
    float size = p->psize, h, x, y;
    uint32_t c[4];

    if (p->outside) {
        return true;
    }
    size = (!(size >= 1.0f) ? 1.0f : (size > MAX_POINT_SIZE ? MAX_POINT_SIZE : size)) * r->scale;
    h = size / 2.0f;
    x = p->x;
    y = p->y;
    c[0] = corner(r, v, x - h, y - h, 0, 1);
    c[1] = corner(r, v, x + h, y - h, 1, 1);
    c[2] = corner(r, v, x - h, y + h, 0, 0);
    c[3] = corner(r, v, x + h, y + h, 1, 0);
    if (!emit_quad(r, draw, c, v)) {
        return false;
    }
    r->prims[r->nprims - 1].point = true;
    r->prims[r->nprims - 2].point = true;
    return true;
}

static bool read_indices(Renderer *r, const uint32_t w[6], uint32_t count, uint32_t *indices)
{
    uint32_t isize = w[2] >> 24 & 1 ? 4 : 2;
    /* a list may start at any index, so 16 bit indices are only 2 byte aligned */
    uint32_t addr = w[1] & ~(isize - 1);
    uint8_t *raw = malloc((size_t)count * isize);

    if (!raw || !sgx_mem_read(r->mem, addr, raw, (size_t)count * isize)) {
        note_error(r, "index buffer at %#x unreadable", addr);
        free(raw);
        return false;
    }
    for (uint32_t i = 0; i < count; i++) {
        if (isize == 2) {
            uint16_t v;

            memcpy(&v, raw + 2 * i, 2);
            indices[i] = v;
        } else {
            memcpy(&indices[i], raw + 4 * i, 4);
        }
        if (indices[i] >= MAX_INDEX) {
            note_error(r, "index %u out of range", indices[i]);
            free(raw);
            return false;
        }
    }
    free(raw);
    return true;
}

bool vertex_assemble(Renderer *r, uint32_t draw_id, const uint32_t w[6])
{
    const DrawState *ds = &r->draws[draw_id];
    uint32_t prim = w[0] >> 26 & 3, count = w[0] & 0x3fffff, vpds = (w[4] & 0x0fffffffu) << 4;
    bool fan = prim == PRIM_LIST && (w[0] >> 28 & 1);
    uint32_t min_count = prim == PRIM_POINTS ? 1 : (prim == PRIM_LINES ? 2 : 3);
    uint32_t *indices, *slots;
    bool ok = true;

    if (count < min_count) {
        return true;  /* nothing to draw */
    }
    if (count > MAX_INDEX * 4) {
        note_error(r, "draw of %u indices is too large", count);
        return false;
    }
    indices = malloc((size_t)count * sizeof(*indices));
    slots = malloc((size_t)count * sizeof(*slots));
    if (!indices || !slots || !read_indices(r, w, count, indices)) {
        free(indices);
        free(slots);
        return false;
    }
    if (!shade_draw(r, ds, draw_id, vpds, vdm_vertex_data_words(w[5]), indices, count)) {
        free(indices);
        free(slots);
        return false;
    }
    for (uint32_t i = 0; i < count; i++) {
        slots[i] = r->vcache_slot[indices[i]];
    }
    if (getenv("SGX_RENDER_VERBOSE")) {
        /* a one line summary per draw: enough to see where a draw lands */
        const Vertex *v0 = &r->verts[slots[0]], *v1 = &r->verts[slots[count > 2 ? 2 : 0]];

        fprintf(stderr, "sgx render: draw %u pds %#x prim %u count %u ispa %08x outsel %08x tsp %08x v0 (%.1f %.1f "
                "%.2f w %.2f) v2 (%.1f %.1f) var0 %.3f %.3f %.3f %.3f\n", draw_id, vpds, prim, count, ds->isp[0][0],
                r->ta.output_select, r->ta.tsp[0], v0->x, v0->y, v0->z, v0->w, v1->x, v1->y, v0->var[0], v0->var[1],
                v0->var[2], v0->var[3]);
    }
    switch (prim) {
    case PRIM_LIST:
        if (fan) {
            for (uint32_t i = 1; ok && i + 1 < count; i++) {
                ok = emit_triangle(r, draw_id, slots[0], slots[i], slots[i + 1]);
            }
        } else {
            for (uint32_t i = 0; ok && i + 2 < count; i += 3) {
                ok = emit_triangle(r, draw_id, slots[i], slots[i + 1], slots[i + 2]);
            }
        }
        break;
    case PRIM_STRIP:
        /* odd triangles swap their first two vertices so every triangle keeps the strip's winding */
        for (uint32_t i = 0; ok && i + 2 < count; i++) {
            ok = i & 1 ? emit_triangle(r, draw_id, slots[i + 1], slots[i], slots[i + 2])
                       : emit_triangle(r, draw_id, slots[i], slots[i + 1], slots[i + 2]);
        }
        break;
    case PRIM_LINES:
        for (uint32_t i = 0; ok && i + 1 < count; i += 2) {
            ok = emit_line(r, ds, draw_id, slots[i], slots[i + 1]);
        }
        break;
    case PRIM_POINTS:
        for (uint32_t i = 0; ok && i < count; i++) {
            ok = emit_point(r, draw_id, slots[i]);
        }
        break;
    }
    if (!ok) {
        note_error(r, "out of memory assembling draw %u", draw_id);
    }
    free(indices);
    free(slots);
    return ok;
}
