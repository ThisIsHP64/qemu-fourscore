/*
 * software renderer of the sgx535, see render.h; the stages live in vdm.c, vertex.c, tsp.c, isp.c and tex.c
 */
#include <math.h>
#include <pthread.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>
#include "render-internal.h"
#ifdef CONFIG_SGX_VULKAN
#include "vk/vk-stage.h"
#endif

static pthread_mutex_t error_lock = PTHREAD_MUTEX_INITIALIZER;

uint64_t render_now_us(void)
{
    struct timespec ts;

    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000000u + (uint64_t)ts.tv_nsec / 1000u;
}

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
    const PrimSetup *setups;  /* the primitives to draw, NULL for all of the render's */
    uint32_t nsetups;
} Worker;

/* the gpu stage's cpu fallback: set up primitives in order, already free of failed draws */
static void run_setups(Renderer *r, const PrimSetup *ps, uint32_t n, int row0, int row1, uint32_t *pixels)
{
    for (uint32_t i = 0; i < n; i++) {
        if (!__atomic_load_n(&r->draws[ps[i].draw].pix.failed, __ATOMIC_RELAXED)) {
            isp_raster_setup(r, &ps[i], row0, row1, pixels);
        }
    }
}

static void *worker_main(void *arg)
{
    Worker *w = arg;

    for (;;) {
        uint32_t b = __atomic_fetch_add(w->next_band, 1, __ATOMIC_RELAXED);

        if (b >= w->bands) {
            return NULL;
        }
        int row0 = (int)((w->first_band + b) * SGX_TILE_ROWS), row1 = row0 + (int)SGX_TILE_ROWS;

        row1 = row1 < (int)w->r->fb->height ? row1 : (int)w->r->fb->height;
        if (w->setups) {
            run_setups(w->r, w->setups, w->nsetups, row0, row1, &w->pixels);
        } else {
            run_band(w->r, row0, row1, &w->pixels);
        }
    }
}

#define MAX_THREADS 64

/* host threads for the cpu pixel stage: one when any fragment program stores to memory */
static uint32_t pixel_threads(const Renderer *r)
{
    uint32_t threads = r->job->threads;

    if (threads == 0) {
        long n = sysconf(_SC_NPROCESSORS_ONLN);

        threads = n > 0 ? (uint32_t)n : 1;
    }
    for (uint32_t i = 0; i < r->ndraws; i++) {
        if (!r->draws[i].pix.failed && r->draws[i].pix.stores) {
            threads = 1;  /* fragment stores to memory keep their order only on one thread */
        }
    }
    return threads > MAX_THREADS ? MAX_THREADS : threads;
}

bool render_frame_pixels(Renderer *r)
{
    SGXFrame *fb = r->fb;

    if (fb->pixels) {
        return true;
    }
    fb->pixels = malloc((size_t)fb->width * fb->height * (fb->words == 2 ? 2 : 1) * sizeof(*fb->pixels));
    if (!fb->pixels) {
        fb->load_error = "out of memory";
    } else {
        fb->load_error = fb->load(fb->opaque, fb->pixels, fb->dirty_y0, fb->dirty_y1);
    }
    if (fb->load_error) {
        free(fb->pixels);
        fb->pixels = NULL;
        return false;
    }
    return true;
}

bool render_isp_state(Renderer *r)
{
    size_t npix = (size_t)r->fb->width * r->fb->height;

    if (r->depth) {
        return true;
    }
    r->mask = malloc(npix);
    r->stencil = calloc(npix, 1);
    r->depth = malloc(npix * sizeof(*r->depth));
    if (!r->mask || !r->stencil || !r->depth) {
        free(r->mask);
        free(r->stencil);
        free(r->depth);
        r->mask = r->stencil = NULL;
        r->depth = NULL;
        note_error(r, "out of memory for the depth and stencil state");
        return false;
    }
    /* every tile starts at the background depth and stencil 0 unless the zls loads what a render stored */
    memset(r->mask, 1, npix);
    for (size_t i = 0; i < npix; i++) {
        r->depth[i] = r->job->zls.bg_depth;
    }
    return true;
}

/* draws rows y0 to y1 (whole bands) on the cpu threads: setups when given, else every primitive */
static void cpu_pixel_stage(Renderer *r, const PrimSetup *setups, uint32_t nsetups, uint32_t y0, uint32_t y1)
{
    uint32_t threads = pixel_threads(r), next = 0;
    Worker workers[MAX_THREADS];
    pthread_t tid[MAX_THREADS];
    bool started[MAX_THREADS] = { false };

    if (!render_frame_pixels(r) || !render_isp_state(r)) {
        return;
    }
    for (uint32_t t = 0; t < threads; t++) {
        /* a frame whose height is no multiple of the band keeps its last, partial band */
        workers[t] = (Worker){ .r = r, .next_band = &next, .first_band = y0 / SGX_TILE_ROWS,
                               .bands = (y1 - y0 + SGX_TILE_ROWS - 1) / SGX_TILE_ROWS, .setups = setups,
                               .nsetups = nsetups };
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

void render_cpu_setups(Renderer *r, const PrimSetup *setups, uint32_t n, uint32_t y0, uint32_t y1)
{
    if (!setups || n) {
        cpu_pixel_stage(r, setups, n, y0, y1);
    }
}

static void run_pixel_stage(Renderer *r)
{
    SGXFrame *fb = r->fb;
    uint32_t y0 = fb->height, y1 = 0;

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
#ifdef CONFIG_SGX_VULKAN
    /* the gpu's frame has one word per pixel, and games rarely draw to half floats */
    if (r->job->gpu && fb->words != 2) {
        sgx_vk_stage_run(r, y0, y1);
        return;
    }
#endif
    cpu_pixel_stage(r, NULL, 0, y0, y1);
}

static uint32_t zls_padded_pixels(uint32_t width, uint32_t height)
{
    return ((width + 31) & ~31u) * ((height + 15) & ~15u);
}

/* reads the stored depth and stencil back into the isp buffers when the zls control asks for it */
static void zls_load(Renderer *r)
{
    const SGXZls *z = &r->job->zls;
    uint32_t w = r->fb->width, h = r->fb->height, n = zls_padded_pixels(w, h);

    if (!(z->ctl & (SGX_ZLS_DEPTH_LOAD | SGX_ZLS_STENCIL_LOAD)) || !render_isp_state(r)) {
        return;
    }
    if (z->depth && (z->ctl & SGX_ZLS_DEPTH_LOAD)) {
        float *buf = malloc((size_t)n * sizeof(*buf));

        if (!buf || !sgx_mem_read(r->mem, z->depth, buf, (size_t)n * sizeof(*buf))) {
            note_error(r, "zls depth at %#x unreadable", z->depth);
        } else {
            sgx_zls_untile_f32(buf, r->depth, w, h);
        }
        free(buf);
    }
    if (z->stencil && (z->ctl & SGX_ZLS_STENCIL_LOAD)) {
        uint8_t *buf = malloc(n);

        if (!buf || !sgx_mem_read(r->mem, z->stencil, buf, n)) {
            note_error(r, "zls stencil at %#x unreadable", z->stencil);
        } else {
            sgx_zls_untile_u8(buf, r->stencil, w, h);
        }
        free(buf);
    }
}

/* every render with a zls control word stores its depth unless it is dropped, and its stencil with its store bit; the
 * padding is written too (the 545's stores fill it with the cleared depth) */
static void zls_store(Renderer *r)
{
    const SGXZls *z = &r->job->zls;
    uint32_t w = r->fb->width, h = r->fb->height, n = zls_padded_pixels(w, h);

    bool stencil = z->stencil && (z->ctl & SGX_ZLS_STENCIL_STORE);

    if (!z->ctl || !z->depth || (z->depth_dropped && !stencil) || !render_isp_state(r)) {
        return;
    }
    float *buf = malloc((size_t)n * sizeof(*buf));

    if (!buf) {
        note_error(r, "out of memory for the zls store");
        return;
    }
    if (!z->depth_dropped) {
        sgx_zls_tile_f32(r->depth, buf, w, h, z->bg_depth);
        if (!sgx_mem_write(r->mem, z->depth, buf, (size_t)n * sizeof(*buf))) {
            note_error(r, "zls depth at %#x not writable", z->depth);
        }
    }
    if (stencil) {
        uint8_t *sb = (uint8_t *)buf;

        sgx_zls_tile_u8(r->stencil, sb, w, h, 0);
        if (!sgx_mem_write(r->mem, z->stencil, sb, n)) {
            note_error(r, "zls stencil at %#x not writable", z->stencil);
        }
    }
    free(buf);
}

static void free_renderer(Renderer *r)
{
    for (uint32_t i = 0; i < r->programs.count; i++) {
        free(r->programs.ent[i].prog);
    }
    free(r->programs.ent);
    pthread_mutex_destroy(&r->programs.lock);
    sgx_tex_cache_free(&r->tex);
    vertex_free(r);
    free(r->vcache_slot);
    free(r->vcache_stamp);
    free(r->mask);
    free(r->depth);
    free(r->stencil);
    free(r->draws);
    free(r->verts);
    free(r->prims);
}

static void renderer_free(Renderer *r)
{
    if (r) {
        free_renderer(r);
        free(r);
    }
}

static Renderer *renderer_new(const SGXRenderJob *job, const SGXMem *mem, SGXFrame *fb, SGXRenderStats *stats)
{
    Renderer *r = calloc(1, sizeof(*r));

    if (!r) {
        return NULL;
    }
    pthread_mutex_init(&r->programs.lock, NULL);
    r->job = job;
    r->mem = mem;
    r->fb = fb;
    r->stats = stats;
    r->ta.wclamp = 1e-5f;
    r->scale = job->scale > 1 ? (float)job->scale : 1.0f;
    r->env = (USSEEnv){ .opaque = r, .sample = tsp_sample, .mem = mem };
    sgx_tex_cache_init(&r->tex, mem, job->core, job->texstore);
    r->vcache_slot = malloc(MAX_INDEX * sizeof(*r->vcache_slot));
    r->vcache_stamp = calloc(MAX_INDEX, sizeof(*r->vcache_stamp));
    if (!r->vcache_slot || !r->vcache_stamp) {
        renderer_free(r);
        return NULL;
    }
    return r;
}

/* the front of a render: the stream walk, the vertices, and the textures. it must not read what the render before it
 * stores, which may not be in memory yet, so every load of a target, depth, or stencil belongs to render_back */
static bool render_front(Renderer *r)
{
    uint64_t start = render_now_us(), flush;
    bool ended = r->job->kind == SGX_JOB_TRANSFER ? xfer_objects(r) : vdm_walk(r);

    flush = render_now_us();
    vertex_flush(r);
    r->stats->vertex_us += render_now_us() - flush;
    r->stats->prims = r->nprims;
    r->stats->front_us += render_now_us() - start;
    return ended;
}

static void render_back(Renderer *r)
{
    uint64_t t0 = render_now_us(), t1, t2;

    zls_load(r);
    t1 = render_now_us();
    run_pixel_stage(r);
    t2 = render_now_us();
    zls_store(r);
    r->stats->io_us += t1 - t0 + render_now_us() - t2;
    r->stats->pixel_us += t2 - t1;
}

bool sgx_render_run(const SGXRenderJob *job, const SGXMem *mem, SGXFrame *fb, SGXRenderStats *stats)
{
    Renderer *r;
    bool ended;

    memset(stats, 0, sizeof(*stats));
    r = renderer_new(job, mem, fb, stats);
    if (!r) {
        return false;
    }
    ended = render_front(r);
    render_back(r);
    renderer_free(r);
    return ended;
}

/* every 2 x 2 pixels of the frame to one of the target: the 535's pbe downscale, a box filter rounding to
 * nearest (its exact rounding is not known) */
static void downscale_rows(const SGXFrame *fb, uint32_t *out, uint32_t w, uint32_t y0, uint32_t y1)
{
    for (uint32_t y = y0; y < y1; y++) {
        const uint32_t *a = fb->pixels + (size_t)(2 * y) * fb->width, *b = a + fb->width;

        for (uint32_t x = 0; x < w; x++) {
            uint32_t p[4] = { a[2 * x], a[2 * x + 1], b[2 * x], b[2 * x + 1] }, v = 0;

            for (int c = 0; c < 32; c += 8) {
                uint32_t sum = (p[0] >> c & 0xff) + (p[1] >> c & 0xff) + (p[2] >> c & 0xff) + (p[3] >> c & 0xff);

                v |= ((sum + 2) / 4) << c;
            }
            out[(size_t)y * w + x] = v;
        }
    }
}

typedef struct TargetLoad {
    const SGXRenderJob *job;
    const SGXMem *mem;
    uint32_t width, height;
    uint64_t us;
} TargetLoad;

static const char *load_target(void *opaque, uint32_t *pixels, uint32_t y0, uint32_t y1)
{
    TargetLoad *l = opaque;
    uint64_t start = render_now_us();
    const char *why;

    sgx_pbe_surface_load(l->mem, l->job->pbe, l->width, l->height, y0, y1, pixels, &why);
    l->us += render_now_us() - start;
    return why;
}

struct SGXRenderTask {
    SGXRenderJob job;
    SGXBifMem bif;
    const SGXMem *mem;       /* the caller's memory through the bif, which tiles the swap chain's range */
    SGXFrame fb;
    TargetLoad load;
    Renderer *r;             /* NULL when err is set */
    SGXRenderStats stats;
    bool ended;
    const char *err;
};

SGXRenderTask *sgx_job_begin(const SGXRenderJob *job, const SGXMem *mem)
{
    SGXRenderTask *t = calloc(1, sizeof(*t));
    SGXPbeTarget layout;

    if (!t) {
        return NULL;
    }
    t->job = *job;
    job = &t->job;
    t->mem = sgx_bif_mem_init(&t->bif, mem, job->bif);
    t->load = (TargetLoad){ .job = job, .mem = t->mem, .width = sgx_job_width(job), .height = sgx_job_height(job) };
    t->fb = (SGXFrame){ .width = sgx_job_frame_width(job), .height = sgx_job_frame_height(job), .load = load_target,
                        .opaque = &t->load, .words = sgx_pbe_pixel_words(job->pbe[2]) };
    t->err = sgx_pbe_decode(job->pbe, &layout);
    if (!t->err && sgx_job_downscale(job) > 1 && t->fb.words == 2) {
        t->err = "half float target smaller than its frame";
    }
    if (t->err) {
        return t;
    }
    t->r = renderer_new(job, t->mem, &t->fb, &t->stats);
    if (!t->r) {
        t->err = "out of memory";
        return t;
    }
    t->ended = render_front(t->r);
    return t;
}

const SGXRenderJob *sgx_task_job(const SGXRenderTask *task)
{
    return &task->job;
}

bool sgx_task_stores(const SGXRenderTask *task)
{
    const Renderer *r = task->r;

    for (uint32_t i = 0; r && i < r->ndraws; i++) {
        if (r->draws[i].pix.stores) {
            return true;
        }
    }
    return false;
}

/* a downscaled target's previous contents, every pixel twice across and down, as the frame a render starts from */
static const char *load_upscaled(SGXRenderTask *t, uint32_t *target)
{
    uint32_t tw = t->load.width, down = sgx_job_downscale(&t->job);
    SGXFrame *fb = &t->fb;
    const char *err;

    fb->pixels = malloc((size_t)fb->width * fb->height * sizeof(uint32_t));
    if (!fb->pixels || !target) {
        return "out of memory";
    }
    err = load_target(&t->load, target, 0, t->load.height);
    if (err) {
        return err;
    }
    for (uint32_t y = 0; y < fb->height; y++) {
        for (uint32_t x = 0; x < fb->width; x++) {
            fb->pixels[(size_t)y * fb->width + x] = target[(size_t)(y / down) * tw + x / down];
        }
    }
    return NULL;
}

/* draws the pixels of a task whose front ran and stores them, false with the reason in *why */
static bool draw_and_store(SGXRenderTask *t, uint32_t *target, const char **why)
{
    uint32_t tw = t->load.width, th = t->load.height, down = sgx_job_downscale(&t->job), y0, y1;
    const uint32_t *rows;
    SGXFrame *fb = &t->fb;
    uint64_t start;
    bool ok;

    /* the tiles start as the target's previous contents, which partial draws rely on */
    if (down > 1) {
        *why = load_upscaled(t, target);
        if (*why) {
            return false;
        }
    }
    render_back(t->r);
    if (down == 1) {
        /* the load ran inside the pixel stage */
        t->stats.pixel_us -= t->load.us;
        t->stats.gpu_us -= t->stats.gpu_us ? t->load.us : 0;
    }
    *why = fb->load_error;
    if (!*why && !fb->pixels && !fb->drawn) {
        /* nothing was drawn, so nothing was loaded, but a target that is not there is still worth a report */
        uint32_t *row = malloc((size_t)tw * fb->words * sizeof(*row));

        fb->dirty_y0 = fb->dirty_y1 = 0;
        *why = row ? load_target(&t->load, row, 0, 1) : "out of memory";
        free(row);
    }
    if (*why) {
        return false;
    }
    if (fb->dirty_y1 <= fb->dirty_y0) {
        return true;
    }
    y0 = fb->dirty_y0 / down;
    y1 = (fb->dirty_y1 + down - 1) / down;
    y1 = y1 < th ? y1 : th;
    rows = down > 1 ? target : (fb->drawn ? fb->drawn : fb->pixels);
    if (down > 1) {
        downscale_rows(fb, target, tw, y0, y1);
    }
    start = render_now_us();
    ok = sgx_pbe_surface_store(t->mem, t->job.pbe, tw, th, y0, y1, rows, why);
    t->load.us += render_now_us() - start;
    return ok;
}

bool sgx_job_finish(SGXRenderTask *t, SGXRenderStats *stats, bool *ended, const char **why)
{
    const char *err = t->err;
    bool ok = false;

    if (!err) {
        uint32_t *target = NULL;

        if (sgx_job_downscale(&t->job) > 1) {
            target = malloc((size_t)t->load.width * t->load.height * sizeof(*target));
        }
        ok = draw_and_store(t, target, &err);
        free(target);
    }
    t->stats.io_us += t->load.us;
    *stats = t->stats;
    *ended = t->ended;
    if (why) {
        *why = err;
    }
    renderer_free(t->r);
    free(t->fb.pixels);
    free(t);
    return ok;
}

bool sgx_job_execute(const SGXRenderJob *job, const SGXMem *mem, SGXRenderStats *stats, bool *ended,
                     const char **why)
{
    SGXRenderTask *t = sgx_job_begin(job, mem);

    if (!t) {
        memset(stats, 0, sizeof(*stats));
        *ended = false;
        if (why) {
            *why = "out of memory";
        }
        return false;
    }
    return sgx_job_finish(t, stats, ended, why);
}
