/*
 * gpu pixel stage of the sgx535 renderer, see vk-pixel.h
 */
#include <errno.h>
#include <inttypes.h>
#include <pthread.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <unistd.h>
#include "vk-context.h"
#include "vk-pixel.h"

#define COPY_GROUP 256u
/* x groups per row of the grid: a dispatch dimension is only guaranteed to reach 65535 */
#define COPY_GRID_X 4096u

/* the raster pipelines' push constants: draw, first tile word, width, height, scale */
#define RASTER_PUSH 24u

#define BUCKETS 1024u
#define MAX_WORKERS 4u
#define SPV_MAGIC 0x53565053u  /* "SPVS" */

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

typedef enum { PROG_PENDING, PROG_READY, PROG_FAILED } ProgState;

typedef struct Prog {
    struct Prog *next;   /* hash chain */
    struct Prog *qnext;  /* compile queue */
    uint64_t hash;
    size_t keylen;
    uint8_t *key;
    uint32_t nbuffers, push_size;  /* the pipeline's layout */
    char *src;           /* until the compile ends */
    ProgState state;
    SGXVkPipeline pipe;
} Prog;

struct SGXVkProgCache {
    SGXVk *vk;
    pthread_mutex_t lock;
    pthread_cond_t work, done;
    Prog *bucket[BUCKETS];
    Prog *qhead, *qtail;
    pthread_t threads[MAX_WORKERS];
    uint32_t nthreads;
    bool stop;
    char *spv_dir;       /* NULL keeps compiled spir-v in memory only */
    uint64_t device_salt;
    uint32_t ready, failed, pending;
};

static uint64_t fnv1a(const void *data, size_t len, uint64_t h)
{
    const uint8_t *p = data;

    for (size_t i = 0; i < len; i++) {
        h = (h ^ p[i]) * 0x100000001b3ull;
    }
    return h;
}

#define FNV_SEED 0xcbf29ce484222325ull

/* the spir-v file of a source: its hash is salted with the device, whose float controls patch the module */
static char *spv_path(const SGXVkProgCache *c, uint64_t hash)
{
    size_t len = strlen(c->spv_dir) + 32;
    char *path = malloc(len);

    if (path) {
        snprintf(path, len, "%s/%016" PRIx64 ".spv", c->spv_dir, hash);
    }
    return path;
}

/* a cached module: magic, the source length, a second hash of the source, the word count, the words */
static bool spv_load(const SGXVkProgCache *c, const char *src, uint32_t **spv, size_t *nwords)
{
    uint64_t hash = fnv1a(src, strlen(src), c->device_salt), check = fnv1a(src, strlen(src), ~FNV_SEED);
    char *path = c->spv_dir ? spv_path(c, hash) : NULL;
    uint32_t head[2];
    uint64_t meta[2];
    FILE *f;
    bool ok = false;

    if (!path) {
        return false;
    }
    f = fopen(path, "rb");
    free(path);
    if (!f) {
        return false;
    }
    if (fread(head, sizeof(head), 1, f) == 1 && fread(meta, sizeof(meta), 1, f) == 1 && head[0] == SPV_MAGIC &&
        meta[0] == strlen(src) && meta[1] == check && head[1] > 0 && head[1] < (64u << 20)) {
        *spv = malloc((size_t)head[1] * 4);
        if (*spv && fread(*spv, 4, head[1], f) == head[1]) {
            *nwords = head[1];
            ok = true;
        } else {
            free(*spv);
            *spv = NULL;
        }
    }
    fclose(f);
    return ok;
}

/* written to a temporary name and renamed, so a reader never sees half a file */
static void spv_store(const SGXVkProgCache *c, const char *src, const uint32_t *spv, size_t nwords)
{
    uint64_t hash = fnv1a(src, strlen(src), c->device_salt);
    uint32_t head[2] = { SPV_MAGIC, (uint32_t)nwords };
    uint64_t meta[2] = { strlen(src), fnv1a(src, strlen(src), ~FNV_SEED) };
    char *path = c->spv_dir ? spv_path(c, hash) : NULL;
    char *tmp;
    FILE *f;
    bool ok;

    if (!path) {
        return;
    }
    tmp = malloc(strlen(path) + 32);
    if (!tmp) {
        free(path);
        return;
    }
    sprintf(tmp, "%s.%ld.tmp", path, (long)getpid());
    f = fopen(tmp, "wb");
    ok = f && fwrite(head, sizeof(head), 1, f) == 1 && fwrite(meta, sizeof(meta), 1, f) == 1 &&
         fwrite(spv, 4, nwords, f) == nwords;
    if (f && fclose(f) != 0) {
        ok = false;
    }
    if (!ok || rename(tmp, path) != 0) {
        unlink(tmp);
    }
    free(tmp);
    free(path);
}

static bool compile_prog(SGXVkProgCache *c, Prog *p, char *err, size_t errlen)
{
    uint32_t *spv = NULL;
    size_t nwords = 0;
    char name[32];
    bool ok;

    snprintf(name, sizeof(name), "raster-%016" PRIx64, p->hash);
    if (!spv_load(c, p->src, &spv, &nwords)) {
        /* shaderc's optimiser takes seconds on the inlined interpreter and the driver repeats its work */
        if (!sgx_vk_compile_opt(c->vk, name, p->src, false, &spv, &nwords, err, errlen)) {
            return false;
        }
        spv_store(c, p->src, spv, nwords);
    }
    ok = sgx_vk_pipeline_init(c->vk, &p->pipe, spv, nwords, p->nbuffers, p->push_size, err, errlen);
    free(spv);
    return ok;
}

/*
 * builds the pipeline at once when its spir-v is on disk and the driver holds its compiled form, so the draw
 * asking for it can use it in this render instead of falling back to the cpu. a pipeline the driver would have
 * to compile goes to the compile threads like an uncached one: on a render it holds the guest's job past the
 * kext's hang check. false when nothing was settled here, *ok tells whether the pipeline was built
 */
static bool build_cached(SGXVkProgCache *c, Prog *p, bool *ok)
{
    uint32_t *spv = NULL;
    size_t nwords = 0;
    char err[512] = "";
    SGXVkCachedBuild r;

    if (!spv_load(c, p->src, &spv, &nwords)) {
        return false;
    }
    r = sgx_vk_pipeline_init_cached(c->vk, &p->pipe, spv, nwords, p->nbuffers, p->push_size, err, sizeof(err));
    free(spv);
    if (r == SGX_VK_PIPE_NEEDS_COMPILE) {
        return false;
    }
    *ok = r == SGX_VK_PIPE_BUILT;
    if (!*ok) {
        fprintf(stderr, "sgx gpu: pipeline %016" PRIx64 " failed: %s\n", p->hash, err);
    }
    return true;
}

static void *compile_worker(void *arg)
{
    SGXVkProgCache *c = arg;

    pthread_mutex_lock(&c->lock);
    for (;;) {
        Prog *p;
        char err[512];
        bool ok;

        while (!c->stop && !c->qhead) {
            pthread_cond_wait(&c->work, &c->lock);
        }
        if (c->stop) {
            break;
        }
        p = c->qhead;
        c->qhead = p->qnext;
        if (!c->qhead) {
            c->qtail = NULL;
        }
        pthread_mutex_unlock(&c->lock);
        ok = compile_prog(c, p, err, sizeof(err));
        if (!ok) {
            /* a shader the translator wrote that does not compile is a bug of the translator */
            fprintf(stderr, "sgx gpu: pipeline %016" PRIx64 " failed: %s\n", p->hash, err);
        }
        pthread_mutex_lock(&c->lock);
        free(p->src);
        p->src = NULL;
        p->state = ok ? PROG_READY : PROG_FAILED;
        c->pending--;
        if (ok) {
            c->ready++;
        } else {
            c->failed++;
        }
        pthread_cond_broadcast(&c->done);
    }
    pthread_mutex_unlock(&c->lock);
    return NULL;
}

static void prog_cache_free(SGXVkProgCache *c)
{
    if (!c) {
        return;
    }
    pthread_mutex_lock(&c->lock);
    c->stop = true;
    pthread_cond_broadcast(&c->work);
    pthread_mutex_unlock(&c->lock);
    for (uint32_t i = 0; i < c->nthreads; i++) {
        pthread_join(c->threads[i], NULL);
    }
    for (uint32_t b = 0; b < BUCKETS; b++) {
        Prog *p = c->bucket[b];

        while (p) {
            Prog *next = p->next;

            if (p->state == PROG_READY) {
                sgx_vk_pipeline_destroy(c->vk, &p->pipe);
            }
            free(p->src);
            free(p->key);
            free(p);
            p = next;
        }
    }
    pthread_cond_destroy(&c->work);
    pthread_cond_destroy(&c->done);
    pthread_mutex_destroy(&c->lock);
    free(c->spv_dir);
    free(c);
}

static SGXVkProgCache *prog_cache_new(SGXVk *vk, const char *cache_path, char *err, size_t errlen)
{
    SGXVkProgCache *c = calloc(1, sizeof(*c));
    const SGXVkInfo *info = sgx_vk_info(vk);
    long cpus = sysconf(_SC_NPROCESSORS_ONLN);
    uint32_t workers = cpus >= 16 ? MAX_WORKERS : (cpus >= 8 ? 2 : 1);
    /* the last byte names the f32 denormal mode the float controls patch asks for */
    uint8_t flags[4] = { info->preserve32, info->preserve64, info->ftz32, 'z' };

    if (!c) {
        snprintf(err, errlen, "out of memory");
        return NULL;
    }
    c->vk = vk;
    pthread_mutex_init(&c->lock, NULL);
    pthread_cond_init(&c->work, NULL);
    pthread_cond_init(&c->done, NULL);
    c->device_salt = fnv1a(flags, sizeof(flags), fnv1a(info->name, strlen(info->name), FNV_SEED));
    if (cache_path && *cache_path) {
        c->spv_dir = malloc(strlen(cache_path) + 8);
        if (c->spv_dir) {
            sprintf(c->spv_dir, "%s-spv", cache_path);
            if (mkdir(c->spv_dir, 0755) != 0 && errno != EEXIST) {
                free(c->spv_dir);
                c->spv_dir = NULL;
            }
        }
    }
    for (uint32_t i = 0; i < workers; i++) {
        if (pthread_create(&c->threads[c->nthreads], NULL, compile_worker, c) == 0) {
            c->nthreads++;
        }
    }
    if (!c->nthreads) {
        snprintf(err, errlen, "no compile thread could start");
        prog_cache_free(c);
        return NULL;
    }
    return c;
}

const SGXVkPipeline *sgx_vk_pixel_pipeline(SGXVkPixel *px, const void *key, size_t keylen,
                                           char *(*make_source)(void *ctx), void *ctx)
{
    return sgx_vk_program_pipeline(px, key, keylen, PX_NBUFFERS, RASTER_PUSH, make_source, ctx);
}

const SGXVkPipeline *sgx_vk_program_pipeline(SGXVkPixel *px, const void *key, size_t keylen, uint32_t nbuffers,
                                             uint32_t push_size, char *(*make_source)(void *ctx), void *ctx)
{
    SGXVkProgCache *c = px->progs;
    uint64_t hash = fnv1a(key, keylen, FNV_SEED);
    uint32_t b = (uint32_t)(hash % BUCKETS);
    const SGXVkPipeline *pipe = NULL;
    Prog *p;

    pthread_mutex_lock(&c->lock);
    for (p = c->bucket[b]; p; p = p->next) {
        if (p->hash == hash && p->keylen == keylen && memcmp(p->key, key, keylen) == 0) {
            break;
        }
    }
    pthread_mutex_unlock(&c->lock);
    if (!p) {
        /* the source is built outside the lock; a render on another thread may add the key meanwhile */
        Prog *other;
        bool built = false, built_ok = false;

        p = calloc(1, sizeof(*p));
        if (!p) {
            return NULL;
        }
        p->key = malloc(keylen);
        p->src = p->key ? make_source(ctx) : NULL;
        if (!p->src) {
            free(p->key);
            free(p);
            return NULL;
        }
        memcpy(p->key, key, keylen);
        p->keylen = keylen;
        p->hash = hash;
        p->nbuffers = nbuffers;
        p->push_size = push_size;
        p->state = PROG_PENDING;
        built = build_cached(c, p, &built_ok);
        if (built) {
            free(p->src);
            p->src = NULL;
            p->state = built_ok ? PROG_READY : PROG_FAILED;
        }
        pthread_mutex_lock(&c->lock);
        for (other = c->bucket[b]; other; other = other->next) {
            if (other->hash == hash && other->keylen == keylen && memcmp(other->key, key, keylen) == 0) {
                break;
            }
        }
        if (other) {
            pthread_mutex_unlock(&c->lock);
            if (built_ok) {
                sgx_vk_pipeline_destroy(c->vk, &p->pipe);
            }
            free(p->src);
            free(p->key);
            free(p);
            p = other;
            goto ready;
        }
        p->next = c->bucket[b];
        c->bucket[b] = p;
        if (built) {
            c->ready += built_ok;
            c->failed += !built_ok;
        } else {
            if (c->qtail) {
                c->qtail->qnext = p;
            } else {
                c->qhead = p;
            }
            c->qtail = p;
            c->pending++;
            pthread_cond_signal(&c->work);
        }
        pthread_mutex_unlock(&c->lock);
    }
ready:
    pthread_mutex_lock(&c->lock);
    while (px->wait && p->state == PROG_PENDING) {
        pthread_cond_wait(&c->done, &c->lock);
    }
    if (p->state == PROG_READY) {
        pipe = &p->pipe;
    }
    pthread_mutex_unlock(&c->lock);
    return pipe;
}

void sgx_vk_pixel_compile_counts(SGXVkPixel *px, uint32_t *ready, uint32_t *failed, uint32_t *pending)
{
    pthread_mutex_lock(&px->progs->lock);
    *ready = px->progs->ready;
    *failed = px->progs->failed;
    *pending = px->progs->pending;
    pthread_mutex_unlock(&px->progs->lock);
}

void sgx_vk_pixel_set_wait(SGXVkPixel *px, bool wait)
{
    px->wait = wait;
}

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
    if (!sgx_vk_info(px->vk)->float64 || !sgx_vk_info(px->vk)->quad_compute) {
        snprintf(err, errlen, "%s lacks shaderFloat64 or quad operations in compute shaders",
                 sgx_vk_info(px->vk)->name);
        sgx_vk_pixel_free(px);
        return NULL;
    }
    px->vertex[0].vk = px->vk;
    px->vertex[1].vk = sgx_vk_lane_new(px->vk, err, errlen);
    if (!px->vertex[1].vk) {
        sgx_vk_pixel_free(px);
        return NULL;
    }
    px->vertex_min = SGX_VK_VERTEX_MIN;
    px->progs = prog_cache_new(px->vk, cache_path, err, errlen);
    if (!px->progs) {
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
        prog_cache_free(px->progs);
        for (int i = 0; i < 2 && px->vertex[i].vk; i++) {
            SGXVkVertexLane *l = &px->vertex[i];

            sgx_vk_flush(l->vk, NULL, 0);
            sgx_vk_buffer_destroy(l->vk, &l->vin);
            sgx_vk_buffer_destroy(l->vk, &l->vout);
            sgx_vk_buffer_destroy(l->vk, &l->vstatus);
        }
        sgx_vk_lane_free(px->vertex[1].vk);
        sgx_vk_buffer_destroy(px->vk, &px->frame);
        sgx_vk_buffer_destroy(px->vk, &px->scratch);
        for (int i = 0; i < PX_NBUFFERS; i++) {
            sgx_vk_buffer_destroy(px->vk, &px->buf[i]);
        }
        if (px->copy.pipe) {
            sgx_vk_pipeline_destroy(px->vk, &px->copy);
        }
        sgx_vk_free(px->vk);
    }
    sgx_vk_tex_arena_destroy(&px->tex);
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
