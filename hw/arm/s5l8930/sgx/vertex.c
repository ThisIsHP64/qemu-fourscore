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
#ifdef CONFIG_SGX_VULKAN
#include "vk/vk-vertex.h"
#endif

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
static float plane_dist(const Renderer *r, const DrawState *ds, const Vertex *v, int plane)
{
    const float *vp = ds->viewport;
    /* window x is clip x / w times sx plus ox, so each guard side is a plane through the clip space origin */
    float sx = vp[1] * r->scale, ox = vp[0] * r->scale, sy = vp[3] * r->scale, oy = vp[2] * r->scale;

    switch (plane) {
    case PLANE_W:
        /* the ta's w clamp word (1e-5 in every capture) keeps the divide finite */
        return v->clip[3] - (ds->wclamp > 0.0f ? ds->wclamp : 1e-5f);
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
        if ((planes >> p & 1) && !(plane_dist(r, ds, v, p) >= 0.0f)) {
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
    const float *vp = ds->viewport;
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
 * the vertex worker pool: started once per process and kept, since a frame has tens of draws and a thread
 * start per draw would cost more than the work it splits. one draw at a time uses it; a second caller
 * (another renderer in a test or the replay tool) finds it busy and works on its own thread
 */
#define VERTEX_MAX_THREADS 32
#define VERTEX_CHUNK 16          /* vertices a worker takes at once: few atomics, still even at the end */
#define VERTEX_PARALLEL_MIN 64   /* fewer unique vertices than this are done on the calling thread */

typedef struct VertexBatch {
    bool (*item)(void *ctx, uint32_t i);  /* false stops the batch */
    void *ctx;
    uint32_t n;
    uint32_t next;               /* atomic: first item not yet taken */
    bool failed;                 /* atomic: an item failed, the others stop */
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

static void take_items(VertexBatch *b)
{
    for (;;) {
        uint32_t first = __atomic_fetch_add(&b->next, VERTEX_CHUNK, __ATOMIC_RELAXED);
        uint32_t end = first + VERTEX_CHUNK < b->n ? first + VERTEX_CHUNK : b->n;

        if (first >= b->n) {
            return;
        }
        for (uint32_t i = first; i < end; i++) {
            if (__atomic_load_n(&b->failed, __ATOMIC_RELAXED)) {
                return;
            }
            if (!b->item(b->ctx, i)) {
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
        take_items(b);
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

/* runs item over 0 to n-1 on the pool. false, with nothing run, when there is no pool for this caller */
static bool pool_run(const Renderer *r, bool (*item)(void *, uint32_t), void *ctx, uint32_t n, bool *ok)
{
    VertexBatch b = { .item = item, .ctx = ctx, .n = n };
    uint32_t helpers;

    if (n < VERTEX_PARALLEL_MIN || getenv("SGX_VERTEX_SERIAL")) {
        return false;
    }
    pthread_once(&vpool_once, vpool_start);
    helpers = vertex_helpers(r);
    if (helpers == 0 || pthread_mutex_trylock(&vpool.use) != 0) {
        return false;
    }
    pthread_mutex_lock(&vpool.lock);
    vpool.batch = &b;
    vpool.wanted = helpers < (n + VERTEX_CHUNK - 1) / VERTEX_CHUNK ? helpers : (n + VERTEX_CHUNK - 1) / VERTEX_CHUNK;
    vpool.joined = 0;
    vpool.gen++;
    pthread_cond_broadcast(&vpool.work);
    pthread_mutex_unlock(&vpool.lock);
    take_items(&b);
    /* the batch lives on this stack: wait until every worker that joined has left it, and stop late joiners */
    pthread_mutex_lock(&vpool.lock);
    vpool.wanted = 0;
    while (vpool.running) {
        pthread_cond_wait(&vpool.done, &vpool.lock);
    }
    vpool.batch = NULL;
    pthread_mutex_unlock(&vpool.lock);
    pthread_mutex_unlock(&vpool.use);
    *ok = !b.failed;
    return true;
}

#ifdef CONFIG_SGX_VULKAN
bool vertex_run_items(const Renderer *r, bool (*item)(void *, uint32_t), void *ctx, uint32_t n)
{
    bool ok = true;

    if (pool_run(r, item, ctx, n, &ok)) {
        return ok;
    }
    for (uint32_t i = 0; ok && i < n; i++) {
        ok = item(ctx, i);
    }
    return ok;
}
#endif

/* one draw's vertex fetch, and the program that shades what it fetched */
typedef struct DrawShader {
    Renderer *r;
    const DrawState *ds;
    PDSProgram pds;
    uint32_t vpds;
    const uint32_t *idx;     /* the unique indices */
} DrawShader;

/* registers the program's dma fills and its tasks, for one index */
typedef struct Fetch {
    uint32_t tasks[PDS_MAX_EVENTS][2];
    uint32_t ntasks;
    uint32_t pa_top;         /* one past the highest register filled */
} Fetch;

/* the fetch of one index into pa, which holds cap registers, all zero */
static bool fetch_vertex(const DrawShader *s, uint32_t index, uint32_t *pa, uint32_t cap, Fetch *f)
{
    Renderer *r = s->r;
    PDSResult res;

    f->ntasks = 0;
    f->pa_top = 0;
    if (!pds_execute(&s->pds, index, 0, &res)) {
        note_error(r, "vertex program %#x did not run", s->vpds);
        return false;
    }
    for (uint32_t i = 0; i < res.count; i++) {
        const PDSEvent *e = &res.ev[i];

        if (e->dest == PDS_DOUTD) {
            uint32_t n = (e->w[1] & 0xff) + 1, reg = e->w[1] >> 8 & DOUTD_REG_MASK;
            uint32_t addr = e->w[0] + (e->x2 ? e->w[2] : 0);

            if (reg + n > cap || !sgx_mem_read(r->mem, addr, &pa[reg], n * 4)) {
                note_error(r, "vertex fetch at %#x failed", addr);
                return false;
            }
            f->pa_top = reg + n > f->pa_top ? reg + n : f->pa_top;
        } else if (e->dest == PDS_DOUTU) {
            f->tasks[f->ntasks][0] = e->w[0];
            f->tasks[f->ntasks++][1] = e->w[1];
        }
    }
    return true;
}

/* the vertex of a program's output registers and clip distances */
static void vertex_from_outputs(const Renderer *r, const DrawState *ds, const uint32_t *o, uint32_t no,
                                const uint32_t *clip, Vertex *out)
{
    memset(out, 0, sizeof(*out));
    for (uint32_t k = 0; k < 4; k++) {
        out->clip[k] = as_float(k < no ? o[k] : 0);
    }
    for (uint32_t i = 0; i < MAX_VARYINGS && 4 + i < no; i++) {
        out->var[i] = as_float(o[4 + i]);
    }
    for (int k = 0; k < MAX_CLIP_PLANES; k++) {
        out->dist[k] = as_float(clip[k]);
    }
    /* the point size output is f32: glprobe case 21's `mov o6, sa7` moves a constant its vdm constants task
     * has already clamped and widened from f16 (`fmaxmin pa7, r0, pa8.f16.lo, pa7.f16.lo [fmt]`) */
    out->psize = ds->layout.psize < 0 ? 1.0f : as_float((uint32_t)ds->layout.psize < no ? o[ds->layout.psize] : 0);
    compute_outside(r, ds, out);
    project(r, ds, out);
}

/*
 * one vertex through the vertex pds program and its usse tasks. with serial_only set (the worker pool) a task
 * that stores to memory is not run: it sets the flag and fails, before any store, so the caller can shade the
 * whole draw again in order on one thread
 */
static bool run_vertex(const DrawShader *s, uint32_t index, Vertex *out, bool *serial_only)
{
    Renderer *r = s->r;
    USSEState st;
    Fetch f;

    usse_state_init(&st);
    st.env = &r->env;
    memcpy(st.sa, r->sa, sizeof(st.sa));
    if (!fetch_vertex(s, index, st.pa, USSE_REGS, &f)) {
        return false;
    }
    for (uint32_t i = 0; i < f.ntasks; i++) {
        const USSEProgram *code = load_program(r, f.tasks[i][0], f.tasks[i][1]);
        USSEStatus status;

        if (!code) {
            note_error(r, "vertex code %#x unreadable", usse_task_address(r->job, f.tasks[i][0]));
            return false;
        }
        if (serial_only && code->mem_stores) {
            *serial_only = true;
            return false;
        }
        status = usse_run(&st, code);
        if (status != USSE_OK) {
            note_error(r, "vertex usse %#x: %s (insn %u word %016llx)", usse_task_address(r->job, f.tasks[i][0]),
                       usse_status_name(status), st.fault_pc, (unsigned long long)st.fault_word);
            return false;
        }
    }
    vertex_from_outputs(r, s->ds, st.o, USSE_REGS, st.clip, out);
    return true;
}

typedef struct ShadeItems {
    const DrawShader *s;
    Vertex *out;
    bool serial_only;        /* atomic: a task stores to memory */
} ShadeItems;

static bool shade_item(void *ctx, uint32_t i)
{
    ShadeItems *c = ctx;
    bool serial = false;

    if (run_vertex(c->s, c->s->idx[i], &c->out[i], &serial)) {
        return true;
    }
    if (serial) {
        __atomic_store_n(&c->serial_only, true, __ATOMIC_RELAXED);
    }
    return false;
}

/*
 * shades the draw's n unique vertices on the cpu into out, which is in first use order whichever thread
 * shaded them, so the primitives match a serial run exactly
 */
static bool shade_cpu(const DrawShader *s, uint32_t n, Vertex *out)
{
    ShadeItems c = { .s = s, .out = out };
    bool ok = true;

    if (pool_run(s->r, shade_item, &c, n, &ok)) {
        if (ok) {
            s->r->stats->parallel_vertices += n;
            return true;
        }
        if (!c.serial_only) {
            return false;
        }
    }
    for (uint32_t i = 0; i < n; i++) {
        if (!run_vertex(s, s->idx[i], &out[i], NULL)) {
            return false;
        }
    }
    return true;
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
            float da = plane_dist(r, ds, &r->verts[ia], p), db = plane_dist(r, ds, &r->verts[ib], p);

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

/* a draw between its shading and its assembly */
typedef struct Pending {
    uint32_t draw, prim, count;
    bool fan;
    uint32_t vpds, data_words;
    uint32_t output_select, tsp0;  /* the ta's, for the verbose draw summary */
    uint32_t *ord;           /* count words: each index's place among the draw's unique vertices */
    uint32_t n;              /* unique vertices */
    uint32_t *fresh;         /* their indices */
    Vertex *out;             /* the n vertices as the cpu shaded them, NULL for a gpu draw */
#ifdef CONFIG_SGX_VULKAN
    SGXVkVertexDraw gpu;
    uint32_t sa[USSE_REGS];  /* the constants at the draw, for shading it again on the cpu */
#endif
} Pending;

static void pending_free(Pending *p)
{
    free(p->ord);
    free(p->fresh);
    free(p->out);
}

/* reserves n vertices at the end of the pool, UINT32_MAX when out of memory */
static uint32_t vertex_reserve(Renderer *r, uint32_t n)
{
    uint32_t base = r->nverts;

    if (n > r->cap_verts - base) {
        uint32_t cap = r->cap_verts ? r->cap_verts : 1024;
        Vertex *v;

        while (n > cap - base) {
            cap *= 2;
        }
        v = realloc(r->verts, (size_t)cap * sizeof(*v));
        if (!v) {
            return UINT32_MAX;
        }
        r->verts = v;
        r->cap_verts = cap;
    }
    r->nverts += n;
    return base;
}

/* emits the primitives of a draw whose unique vertices sit in the pool from base on */
static bool assemble(Renderer *r, const Pending *p, uint32_t base)
{
    const DrawState *ds = &r->draws[p->draw];
    uint32_t count = p->count, draw_id = p->draw;
    uint32_t *slots = malloc((size_t)count * sizeof(*slots));
    bool ok = slots != NULL;

    for (uint32_t i = 0; ok && i < count; i++) {
        slots[i] = base + p->ord[i];
    }
    if (ok && getenv("SGX_RENDER_VERBOSE")) {
        /* a one line summary per draw: enough to see where a draw lands */
        const Vertex *v0 = &r->verts[slots[0]], *v1 = &r->verts[slots[count > 2 ? 2 : 0]];

        fprintf(stderr, "sgx render: draw %u pds %#x prim %u count %u ispa %08x outsel %08x tsp %08x v0 (%.1f %.1f "
                "%.2f w %.2f) v2 (%.1f %.1f) var0 %.3f %.3f %.3f %.3f\n", draw_id, p->vpds, p->prim, count,
                ds->isp[0][0], p->output_select, p->tsp0, v0->x, v0->y, v0->z, v0->w, v1->x, v1->y, v0->var[0],
                v0->var[1], v0->var[2], v0->var[3]);
    }
    switch (ok ? p->prim : UINT32_MAX) {
    case PRIM_LIST:
        if (p->fan) {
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
    free(slots);
    return ok;
}

/* puts the cpu shaded vertices of a draw in the pool and assembles it */
static bool assemble_cpu(Renderer *r, const Pending *p)
{
    uint32_t base = vertex_reserve(r, p->n);

    if (base == UINT32_MAX) {
        note_error(r, "out of memory for the vertices of draw %u", p->draw);
        return false;
    }
    memcpy(&r->verts[base], p->out, (size_t)p->n * sizeof(*p->out));
    return assemble(r, p, base);
}

#ifdef CONFIG_SGX_VULKAN
/*
 * the gpu path. the walk fetches each draw's primary attributes and queues the draw; vertex_flush runs the
 * programs of every queued draw in one batch and assembles them in walk order. a cpu shaded draw that comes
 * while the queue holds any waits in it too, so primitives keep their order
 */
#define QUEUE_WORDS (1u << 23)     /* the most input, and output, words one batch holds */
#define QUEUE_VERTICES (1u << 18)  /* the most vertices the queue holds, cpu shaded ones included */

typedef struct VertexQueue {
    Pending *ent;
    uint32_t count, cap;
    uint32_t ngpu;
    uint32_t vertices;           /* n summed over the entries */
    uint32_t *in;                /* the gpu draws' inputs */
    size_t in_words, in_cap, out_words;
} VertexQueue;

static uint32_t queue_vertices(const Renderer *r)
{
    return r->job->gpu->test_flags & SGX_VK_TEST_SMALL_QUEUE ? 8 : QUEUE_VERTICES;
}

/* takes p over, false (p untouched) when out of memory */
static bool queue_push(VertexQueue *q, const Pending *p)
{
    if (q->count == q->cap) {
        uint32_t cap = q->cap ? q->cap * 2 : 64;
        Pending *ent = realloc(q->ent, cap * sizeof(*ent));

        if (!ent) {
            return false;
        }
        q->ent = ent;
        q->cap = cap;
    }
    q->ent[q->count++] = *p;
    q->vertices += p->n;
    return true;
}

typedef struct FetchItems {
    const DrawShader *s;
    const Fetch *first;      /* what the draw's first vertex filled and started */
    uint32_t *pa;            /* stride words a vertex */
    uint32_t stride;
    bool differs;            /* atomic: a vertex's program did something else, which the gpu cannot take */
} FetchItems;

static bool fetch_item(void *ctx, uint32_t i)
{
    FetchItems *c = ctx;
    uint32_t pa[USSE_REGS] = { 0 };
    Fetch f;

    if (!fetch_vertex(c->s, c->s->idx[i], pa, USSE_REGS, &f)) {
        return false;
    }
    if (f.pa_top > c->stride || f.ntasks != 1 || memcmp(f.tasks[0], c->first->tasks[0], sizeof(f.tasks[0]))) {
        __atomic_store_n(&c->differs, true, __ATOMIC_RELAXED);
        return false;
    }
    memcpy(c->pa + (size_t)i * c->stride, pa, c->stride * sizeof(*pa));
    return true;
}

typedef enum GpuDraw {
    GPU_QUEUED,  /* the draw is in the queue, which owns p's arrays */
    GPU_NOT,     /* the cpu shades it */
    GPU_FAILED,  /* a vertex could not be fetched */
} GpuDraw;

static GpuDraw queue_gpu(Renderer *r, const DrawShader *s, const Fetch *first, const USSEProgram *code, Pending *p)
{
    SGXVkPixel *px = r->job->gpu;
    SGXVkVertexShape shape;
    const SGXVkPipeline *pipe = NULL;
    VertexQueue *q;
    size_t need, out;

    if (!px || p->n < px->vertex_min || !p->n) {
        return GPU_NOT;
    }
    if (first->ntasks == 1) {
        pipe = sgx_vk_vertex_pipeline(px, code, first->pa_top, tsp_outputs_read(&s->ds->layout), &shape);
    }
    need = pipe ? shape.file + (size_t)p->n * shape.pa : 0;
    out = pipe ? (size_t)p->n * (shape.o + SGX_VK_VERTEX_CLIPS) : 0;
    if (!pipe || need > QUEUE_WORDS || out > QUEUE_WORDS) {
        r->stats->cpu_vertex_draws++;
        return GPU_NOT;
    }
    if (!r->queue && !(r->queue = calloc(1, sizeof(*r->queue)))) {
        return GPU_NOT;
    }
    q = r->queue;
    if (q->in_words + need > QUEUE_WORDS || q->out_words + out > QUEUE_WORDS ||
        q->vertices + p->n > queue_vertices(r)) {
        vertex_flush(r);
    }
    if (q->in_words + need > q->in_cap) {
        size_t cap = q->in_cap ? q->in_cap : 1u << 16;
        uint32_t *in;

        while (cap < q->in_words + need) {
            cap *= 2;
        }
        in = realloc(q->in, cap * sizeof(*in));
        if (!in) {
            return GPU_NOT;
        }
        q->in = in;
        q->in_cap = cap;
    }
    p->gpu = (SGXVkVertexDraw){ .pipe = pipe, .shape = shape, .n = p->n, .sa_at = (uint32_t)q->in_words,
                                .pa_at = (uint32_t)q->in_words + shape.file, .out_at = (uint32_t)q->out_words };
    memcpy(p->sa, r->sa, sizeof(p->sa));
    memcpy(q->in + p->gpu.sa_at, r->sa, shape.file * sizeof(*q->in));

    FetchItems items = { .s = s, .first = first, .pa = q->in + p->gpu.pa_at, .stride = shape.pa };

    if (!vertex_run_items(r, fetch_item, &items, p->n)) {
        if (items.differs) {
            r->stats->cpu_vertex_draws++;
            return GPU_NOT;
        }
        return GPU_FAILED;
    }
    if (!queue_push(q, p)) {
        return GPU_NOT;
    }
    q->ngpu++;
    q->in_words += need;
    q->out_words += out;
    return GPU_QUEUED;
}

typedef struct ConvertItems {
    const Renderer *r;
    const DrawState *ds;
    const uint32_t *words;   /* a vertex is o registers and then the clip distances */
    uint32_t o;
    Vertex *out;
} ConvertItems;

static bool convert_item(void *ctx, uint32_t i)
{
    ConvertItems *c = ctx;
    const uint32_t *w = c->words + (size_t)i * (c->o + SGX_VK_VERTEX_CLIPS);

    vertex_from_outputs(c->r, c->ds, w, c->o, w + c->o, &c->out[i]);
    return true;
}

/* shades a gpu draw on the cpu after all, with the constants it had, into the pool from base on */
static bool shade_again(Renderer *r, const Pending *p, uint32_t base)
{
    DrawShader s = { .r = r, .ds = &r->draws[p->draw], .vpds = p->vpds, .idx = p->fresh };
    uint32_t sa[USSE_REGS];
    bool ok;

    if (!pds_prepare(r->mem, r->job->core, p->vpds, p->data_words, &s.pds)) {
        note_error(r, "vertex program %#x did not run", p->vpds);
        return false;
    }
    /* the walk may be at a later draw's constants */
    memcpy(sa, r->sa, sizeof(sa));
    memcpy(r->sa, p->sa, sizeof(r->sa));
    ok = shade_cpu(&s, p->n, &r->verts[base]);
    memcpy(r->sa, sa, sizeof(r->sa));
    return ok;
}

void vertex_flush(Renderer *r)
{
    VertexQueue *q = r->queue;
    const uint32_t *words = NULL;
    SGXVkVertexDraw *draws = NULL;
    uint32_t *status = NULL, k = 0;
    bool ran = false;
    char err[128];

    if (!q || !q->count) {
        return;
    }
    if (q->ngpu) {
        draws = malloc(q->ngpu * sizeof(*draws));
        status = malloc(q->ngpu * sizeof(*status));
    }
    if (draws && status) {
        for (uint32_t i = 0; i < q->count; i++) {
            if (!q->ent[i].out) {
                draws[k++] = q->ent[i].gpu;
            }
        }
        ran = sgx_vk_vertex_run(&r->job->gpu->vertex[r->job->beside], draws, k, q->in, q->in_words, q->out_words, &words, status, err,
                                sizeof(err));
        if (!ran) {
            note_error(r, "gpu: %s", err);
        }
    }
    k = 0;
    for (uint32_t i = 0; i < q->count; i++) {
        Pending *p = &q->ent[i];
        bool ok;

        if (p->out) {
            ok = assemble_cpu(r, p);
        } else {
            uint32_t base = vertex_reserve(r, p->n);
            bool good = ran && !status[k] && !(r->job->gpu->test_flags & SGX_VK_TEST_VERTEX_RERUN);

            if (base == UINT32_MAX) {
                note_error(r, "out of memory for the vertices of draw %u", p->draw);
                ok = false;
            } else if (good) {
                ConvertItems c = { .r = r, .ds = &r->draws[p->draw], .words = words + p->gpu.out_at,
                                   .o = p->gpu.shape.o, .out = &r->verts[base] };

                vertex_run_items(r, convert_item, &c, p->n);
                r->stats->gpu_vertices += p->n;
                ok = assemble(r, p, base);
            } else {
                r->stats->vertex_reruns++;
                ok = shade_again(r, p, base) && assemble(r, p, base);
            }
            k++;
        }
        if (!ok) {
            r->stats->skipped_draws++;
            r->draws[p->draw].pix.failed = true;
        }
        pending_free(p);
    }
    q->count = q->ngpu = q->vertices = 0;
    q->in_words = q->out_words = 0;
    free(draws);
    free(status);
}

void vertex_free(Renderer *r)
{
    VertexQueue *q = r->queue;

    if (!q) {
        return;
    }
    for (uint32_t i = 0; i < q->count; i++) {
        pending_free(&q->ent[i]);
    }
    free(q->ent);
    free(q->in);
    free(q);
    r->queue = NULL;
}
#else
void vertex_flush(Renderer *r)
{
    (void)r;
}

void vertex_free(Renderer *r)
{
    (void)r;
}
#endif

/* shades a parsed draw and assembles it, now or once the gpu has its vertices. takes p's arrays over */
static bool shade_and_assemble(Renderer *r, Pending *p)
{
    DrawShader s = { .r = r, .ds = &r->draws[p->draw], .vpds = p->vpds, .idx = p->fresh };
    bool ok;

    if (!pds_prepare(r->mem, r->job->core, p->vpds, p->data_words, &s.pds)) {
        note_error(r, "vertex program %#x did not run", p->vpds);
        pending_free(p);
        return false;
    }
#ifdef CONFIG_SGX_VULKAN
    if (r->job->gpu) {
        uint32_t pa[USSE_REGS] = { 0 };
        const USSEProgram *code = NULL;
        bool stores = false;
        Fetch first;

        if (!fetch_vertex(&s, p->fresh[0], pa, USSE_REGS, &first)) {
            pending_free(p);
            return false;
        }
        for (uint32_t i = 0; i < first.ntasks; i++) {
            code = load_program(r, first.tasks[i][0], first.tasks[i][1]);
            stores |= code && code->mem_stores;
        }
        if (stores) {
            /* what this draw writes must not reach the draws before it, should one of them be shaded again */
            vertex_flush(r);
            s.ds = &r->draws[p->draw];
        } else if (code) {
            switch (queue_gpu(r, &s, &first, code, p)) {
            case GPU_QUEUED:
                return true;
            case GPU_FAILED:
                pending_free(p);
                return false;
            case GPU_NOT:
                break;
            }
        }
    }
#endif
    p->out = malloc((size_t)p->n * sizeof(*p->out));
    ok = p->out && shade_cpu(&s, p->n, p->out);
    if (!ok) {
        pending_free(p);
        return false;
    }
#ifdef CONFIG_SGX_VULKAN
    if (r->queue && r->queue->count) {
        if (r->queue->vertices + p->n <= queue_vertices(r) && queue_push(r->queue, p)) {
            return true;
        }
        vertex_flush(r);
    }
#endif
    ok = assemble_cpu(r, p);
    pending_free(p);
    return ok;
}

bool vertex_assemble(Renderer *r, uint32_t draw_id, const uint32_t w[6])
{
    uint32_t prim = w[0] >> 26 & 3, count = w[0] & 0x3fffff, vpds = (w[4] & 0x0fffffffu) << 4;
    bool fan = prim == PRIM_LIST && (w[0] >> 28 & 1);
    uint32_t min_count = prim == PRIM_POINTS ? 1 : (prim == PRIM_LINES ? 2 : 3);
    Pending p = { .draw = draw_id, .prim = prim, .count = count, .fan = fan, .vpds = vpds,
                  .data_words = vdm_vertex_data_words(w[5]), .output_select = r->ta.output_select,
                  .tsp0 = r->ta.tsp[0] };
    uint64_t start;
    bool ok;

    if (count < min_count) {
        return true;  /* nothing to draw */
    }
    if (count > MAX_INDEX * 4) {
        note_error(r, "draw of %u indices is too large", count);
        return false;
    }
    start = render_now_us();
    p.ord = malloc((size_t)count * sizeof(*p.ord));
    p.fresh = malloc((size_t)count * sizeof(*p.fresh));
    if (!p.ord || !p.fresh || !read_indices(r, w, count, p.ord)) {
        pending_free(&p);
        return false;
    }
    /* each index becomes its place among the draw's unique ones, in first use order */
    for (uint32_t i = 0; i < count; i++) {
        uint32_t idx = p.ord[i];

        if (r->vcache_stamp[idx] != draw_id + 1) {
            r->vcache_stamp[idx] = draw_id + 1;
            r->vcache_slot[idx] = p.n;
            p.fresh[p.n++] = idx;
        }
        p.ord[i] = r->vcache_slot[idx];
    }
    ok = shade_and_assemble(r, &p);
    r->stats->vertex_us += render_now_us() - start;
    return ok;
}
