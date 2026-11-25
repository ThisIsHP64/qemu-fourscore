/*
 * software renderer of the sgx535, see render.h; the stages live in vdm.c, vertex.c, tsp.c, isp.c and tex.c
 */
#include <math.h>
#include <pthread.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include "render-internal.h"

static pthread_mutex_t error_lock = PTHREAD_MUTEX_INITIALIZER;

void note_error(Renderer *r, const char *fmt, ...)
{
    va_list ap;

    pthread_mutex_lock(&error_lock);
    r->stats->errors++;
    va_start(ap, fmt);
    vsnprintf(r->stats->last_error, sizeof(r->stats->last_error), fmt, ap);
    va_end(ap);
    if (getenv("SGX_RENDER_VERBOSE")) {
        fprintf(stderr, "sgx render: %s\n", r->stats->last_error);
    }
    pthread_mutex_unlock(&error_lock);
}

/* runs every segment of the primitive list on one band of rows. pass type 3 objects edit the visible
 * bits in submission order; between them every draw runs in submission order whatever its pass type: the
 * guest draws all its layers with depth always and no depth write, and it submits an opaque text layer after
 * the translucent cell background it sits on, which is visible on the device only when the order is the
 * submission order. with depth testing on, submission order with a per pixel depth test gives the deferred
 * hardware's result */
static void run_band(Renderer *r, int row0, int row1, uint32_t *pixels)
{
    uint32_t seg = 0;

    for (uint32_t i = 0; i <= r->nprims; i++) {
        bool is_mask = i < r->nprims && r->draws[r->prims[i].draw].pass == PASS_VIEWPORT;

        if (i < r->nprims && !is_mask) {
            continue;
        }
        for (uint32_t j = seg; j < i; j++) {
            DrawState *ds = &r->draws[r->prims[j].draw];

            if (!__atomic_load_n(&ds->pix.failed, __ATOMIC_RELAXED)) {
                isp_raster(r, &r->prims[j], row0, row1, pixels);
            }
        }
        if (is_mask && !__atomic_load_n(&r->draws[r->prims[i].draw].pix.failed, __ATOMIC_RELAXED)) {
            isp_raster(r, &r->prims[i], row0, row1, pixels);
        }
        seg = i + 1;
    }
}

typedef struct Worker {
    Renderer *r;
    uint32_t *next_band;
    uint32_t first_band, bands;
    uint32_t pixels;
} Worker;

static void *worker_main(void *arg)
{
    Worker *w = arg;

    for (;;) {
        uint32_t b = __atomic_fetch_add(w->next_band, 1, __ATOMIC_RELAXED);

        if (b >= w->bands) {
            return NULL;
        }
        int row0 = (int)((w->first_band + b) * SGX_TILE_ROWS);

        run_band(w->r, row0, row0 + (int)SGX_TILE_ROWS, &w->pixels);
    }
}

#define MAX_THREADS 64

static void run_pixel_stage(Renderer *r)
{
    SGXFrame *fb = r->fb;
    uint32_t y0 = fb->height, y1 = 0, threads = r->job->threads;
    uint32_t next = 0;
    Worker workers[MAX_THREADS];
    pthread_t tid[MAX_THREADS];
    bool started[MAX_THREADS] = { false };

    for (uint32_t i = 0; i < r->nprims; i++) {
        const DrawState *ds = &r->draws[r->prims[i].draw];

        if (ds->pix.failed) {
            continue;
        }
        y0 = (uint32_t)ds->clip[1] < y0 ? (uint32_t)ds->clip[1] : y0;
        y1 = (uint32_t)ds->clip[3] > y1 ? (uint32_t)ds->clip[3] : y1;
    }
    if (y0 >= y1) {
        fb->dirty_y0 = fb->dirty_y1 = 0;
        return;
    }
    y0 &= ~(SGX_TILE_ROWS - 1);
    y1 = (y1 + SGX_TILE_ROWS - 1) & ~(SGX_TILE_ROWS - 1);
    y1 = y1 > fb->height ? fb->height : y1;
    fb->dirty_y0 = y0;
    fb->dirty_y1 = y1;

    if (threads == 0) {
        long n = sysconf(_SC_NPROCESSORS_ONLN);

        threads = n > 0 ? (uint32_t)n : 1;
    }
    for (uint32_t i = 0; i < r->ndraws; i++) {
        if (!r->draws[i].pix.failed && r->draws[i].pix.stores) {
            threads = 1;  /* fragment stores to memory keep their order only on one thread */
        }
    }
    threads = threads > MAX_THREADS ? MAX_THREADS : threads;
    for (uint32_t t = 0; t < threads; t++) {
        workers[t] = (Worker){ .r = r, .next_band = &next, .first_band = y0 / SGX_TILE_ROWS,
                               .bands = (y1 - y0) / SGX_TILE_ROWS };
    }
    for (uint32_t t = 1; t < threads; t++) {
        started[t] = pthread_create(&tid[t], NULL, worker_main, &workers[t]) == 0;
    }
    worker_main(&workers[0]);
    for (uint32_t t = 1; t < threads; t++) {
        if (started[t]) {
            pthread_join(tid[t], NULL);
        }
    }
    for (uint32_t t = 0; t < threads; t++) {
        r->stats->pixels += workers[t].pixels;
    }
}

static void free_renderer(Renderer *r)
{
    for (uint32_t i = 0; i < r->programs.count; i++) {
        free(r->programs.ent[i].prog);
    }
    free(r->programs.ent);
    sgx_tex_cache_free(&r->tex);
    free(r->vcache_slot);
    free(r->vcache_stamp);
    free(r->mask);
    free(r->depth);
    free(r->stencil);
    free(r->draws);
    free(r->verts);
    free(r->prims);
}

bool sgx_render_run(const SGXRenderJob *job, const SGXMem *mem, SGXFrame *fb, SGXRenderStats *stats)
{
    Renderer *r = calloc(1, sizeof(*r));
    size_t npix = (size_t)fb->width * fb->height;
    bool ended;

    memset(stats, 0, sizeof(*stats));
    if (!r) {
        return false;
    }
    r->job = job;
    r->mem = mem;
    r->fb = fb;
    r->stats = stats;
    r->ta.wclamp = 1e-5f;
    r->env = (USSEEnv){ .opaque = r, .sample = tsp_sample, .mem = mem };
    sgx_tex_cache_init(&r->tex, mem);
    r->vcache_slot = malloc(MAX_INDEX * sizeof(*r->vcache_slot));
    r->vcache_stamp = calloc(MAX_INDEX, sizeof(*r->vcache_stamp));
    r->mask = malloc(npix);
    r->depth = malloc(npix * sizeof(*r->depth));
    r->stencil = calloc(npix, 1);
    if (!r->vcache_slot || !r->vcache_stamp || !r->mask || !r->depth || !r->stencil) {
        free_renderer(r);
        free(r);
        return false;
    }
    memset(r->mask, 1, npix);
    /* the depth and stencil buffers start cleared; the 535's depth load and store packets are not known */
    for (size_t i = 0; i < npix; i++) {
        r->depth[i] = 1.0f;
    }
    ended = vdm_walk(r);
    stats->prims = r->nprims;
    run_pixel_stage(r);
    free_renderer(r);
    free(r);
    return ended;
}
