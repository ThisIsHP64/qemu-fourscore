/*
 * gpu pixel stage of the sgx535 and sgx543 renderer, see vk-stage.h.
 *
 * the cpu sets every primitive up (isp_setup, shared with the cpu stage) and bins it into the 16 x 16 tiles
 * its box touches. the primitives then run in submission order as segments of one draw each: a segment whose
 * draw has a ready pipeline is one dispatch over its tiles, any other runs on the cpu threads. the frame,
 * depth and isp state move between the host and the device only when the side changes, so a render whose
 * draws all have pipelines uploads once and reads back once, and one with none never touches the device.
 *
 * a draw's pipeline is its fragment program and tsp inputs compiled into raster-*.glsl (vk-pixel.c compiles
 * them in the background); the draw state that does not change the code (isp words, output layout, texture
 * slots, sa) is data in the draws buffer
 */
#include <stddef.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include "../pds-exec.h"
#include "../render-internal.h"
#include "usse-shader.h"
#include "vk-pixel.h"
#include "vk-stage.h"
#include "hw/arm/s5l8930/sgx-glsl.h"

/* the layouts of raster-head.glsl */
#define V_VAR 6u
#define DSTRIDE 256u
#define DR_ISP 0u
#define DR_FLAGS 6u
#define DR_SETOFF 8u
#define DR_SETSIZE 16u
#define DR_COLOUR0 24u
#define DR_NSMP 25u
#define DR_TEXSLOT 32u
#define DR_SMP 48u
#define DR_SA 128u
#define MAX_SMP 16u
#define TEXD 88u
#define GRID_X 4096u
/* the PX_TEX buffer: the render's texture descriptors from word 0, then the texels of resident textures */
#define TEX_DESC_WORDS ((uint64_t)TEX_CACHE_MAX * TEXD)
/* the least size of PX_TEX, so renders that keep bringing new textures do not regrow it every time */
#define TEX_ARENA_MIN ((uint64_t)64 << 20)
/* slots of the residency table; it starts again when three quarters are taken */
#define TEX_RES_CAP 4096u

typedef struct GpuPrim {
    int64_t ec[3];
    int32_t ea[3], eb[3];
    float inv_area, bias, rw[3];
    int32_t x0, y0, x1, y1;
    uint32_t v[3], provoking;
    uint32_t flags;  /* b0-2 top left edges, b3 group, b4 facing, b5 always front, b6 point, b7 flat depth,
                      * b8 affine */
    uint32_t draw;
    uint32_t pad;
} GpuPrim;

/* std430: the int64 array first, every other member 4 byte aligned, the size a multiple of 8 */
_Static_assert(sizeof(GpuPrim) == 112, "GpuPrim must match raster-head.glsl PrimRec");
_Static_assert(offsetof(GpuPrim, ea) == 24 && offsetof(GpuPrim, inv_area) == 48 && offsetof(GpuPrim, rw) == 56 &&
               offsetof(GpuPrim, x0) == 68 && offsetof(GpuPrim, v) == 84 && offsetof(GpuPrim, flags) == 100,
               "GpuPrim must match raster-head.glsl PrimRec");

typedef struct RasterPush {
    uint32_t draw, tiles, width, height;
    float scale;
    uint32_t vstride;  /* words of a vertex */
} RasterPush;

/* one tsp input as the pipeline's code depends on it */
typedef struct KeyEntry {
    uint32_t sample, src, comps, fmt, flat, sprite, coord_set, ccomps, projected, dim, reg;
    uint32_t sample_format, sample_regs;  /* PDS_SAMPLE_x, tsp_sample_regs */
} KeyEntry;

/* the bytes that decide a draw's shader; the program's words follow it */
typedef struct KeyHead {
    uint32_t core;  /* SGXCore: the same words are another program on the other one */
    uint32_t shade, file, scratch, nent;
    uint32_t entry, phase1, count, code_base, base_va;
    KeyEntry ent[MAX_TSP_ENTRIES];
} KeyHead;

typedef struct SourceCtx {
    const KeyHead *key;
    const USSEProgram *prog;
} SourceCtx;

/* a growing host array of words */
typedef struct Words {
    uint32_t *w;
    size_t n, cap;
} Words;

typedef struct Segment {
    uint32_t first, count;  /* setups */
    uint32_t draw;
    const SGXVkPipeline *pipe;  /* NULL runs on the cpu */
    uint32_t tiles;             /* word of the first tile in bins */
    uint32_t ntiles;
    uint32_t level;             /* gpu segments of one level share no tile, see schedule */
    uint32_t gx, gy;
} Segment;

typedef struct Stage {
    Renderer *r;
    SGXVkPixel *px;
    uint32_t y0, y1, width, height;
    uint32_t vstride;  /* words of a vertex: as far as any draw of this render reads */
    PrimSetup *setups;
    uint32_t nsetups;
    Segment *segs;
    uint32_t nsegs;
    uint32_t *order;                  /* the segments as run, a level after the other */
    const SGXVkPipeline **draw_pipe;  /* per draw, NULL for the cpu */
    bool *draw_unsup;                 /* per draw, the gpu path cannot take it */
    Words draws, bins;
    const SGXTexture **slots;
    uint32_t nslots;
    uint32_t *tile_count, *tile_at;   /* per tile of the frame while binning a segment */
    uint32_t *touched;
    bool pristine;      /* depth, stencil and visible bits still hold the values every render starts with */
    bool final_held;    /* the last download waits in the readback ring for commit_views */
    size_t view_frame, view_depth, view_isp;
    bool view_has_depth, view_has_isp;
    char err[256];
} Stage;

static uint64_t now_us(void)
{
    struct timespec ts;

    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000000u + (uint64_t)ts.tv_nsec / 1000u;
}

static bool words_reserve(Words *w, size_t n)
{
    if (n <= w->cap) {
        return true;
    }
    size_t cap = w->cap ? w->cap : 1024;

    while (cap < n) {
        cap *= 2;
    }
    uint32_t *more = realloc(w->w, cap * sizeof(uint32_t));

    if (!more) {
        return false;
    }
    w->w = more;
    w->cap = cap;
    return true;
}

/* n zeroed words at the end, their index in *at */
static bool words_grow(Words *w, size_t n, size_t *at)
{
    if (!words_reserve(w, w->n + n)) {
        return false;
    }
    memset(w->w + w->n, 0, n * sizeof(uint32_t));
    *at = w->n;
    w->n += n;
    return true;
}

static uint32_t round16(uint32_t v)
{
    return (v + 15) & ~15u;
}

/* the draw runs its fragment program for some primitive: it can write colour or kill */
static bool draw_shades(const DrawState *ds)
{
    bool can_kill = ds->pass == PASS_DISCARD || ds->pass == PASS_PUNCH || ds->pass == PASS_DEPTH_ONLY;

    if (ds->pass == PASS_VIEWPORT) {
        return false;
    }
    if (can_kill) {
        return true;
    }
    if (ds->pass != PASS_DEPTH_ONLY && !(ds->isp[0][0] >> 21 & 1)) {
        return true;
    }
    return ds->two_sided && ds->pass != PASS_DEPTH_ONLY && !(ds->isp[1][0] >> 21 & 1);
}

/* the texture slot of a decoded texture, added on first use */
static bool texture_slot(Stage *s, const SGXTexture *t, uint32_t *slot)
{
    for (uint32_t i = 0; i < s->nslots; i++) {
        if (s->slots[i] == t) {
            *slot = i;
            return true;
        }
    }
    if (s->nslots == TEX_CACHE_MAX) {
        return false;
    }
    s->slots[s->nslots] = t;
    *slot = s->nslots++;
    return true;
}

/*
 * the smp table of a draw: every texture its program's samples name through sa words the secondary program
 * left. false when a sample takes its words from anywhere else (the gpu could not know them beforehand), or
 * the program stores to memory or loads from it beyond local memory
 */
static bool program_samples(Stage *s, const DrawState *ds, uint32_t *rec)
{
    const USSEProgram *prog = ds->pix.code;
    /* word 3 only decides the image on the sgx543, whose channel order is in it (tex.c same_image) */
    uint32_t n = 0, order = s->r->job->core == SGX_CORE_543 ? 0x70000000u : 0;

    for (uint32_t i = 0; i < prog->count; i++) {
        uint64_t w = prog->insn[i];
        uint32_t op = (uint32_t)(w >> 59);

        if (op == 0x1e || (op == 0x1d && (uint32_t)(w >> 42 & 3) != 1)) {
            return false;
        }
        if (op != 0x1c) {
            continue;
        }
        uint32_t words[4] = { 0 }, slot, num;
        const SGXTexture *t;
        char err[96];
        bool seen = false;

        if (!sgx_usse_sample_state(prog->usse2, w, &num)) {
            return false;
        }
        if (ds->pix.has_sa) {
            memcpy(words, &ds->pix.sa[num], sizeof(words));
        }
        for (uint32_t k = 0; k < n; k++) {
            seen |= rec[DR_SMP + 4 * k] == words[0] && rec[DR_SMP + 4 * k + 1] == words[1] &&
                    rec[DR_SMP + 4 * k + 2] == words[2] && !((rec[DR_SMP + 4 * k + 3] ^ words[3]) & order);
        }
        if (seen) {
            continue;
        }
        t = sgx_tex_get(&s->r->tex, words, err, sizeof(err));
        if (!t || n == MAX_SMP || !texture_slot(s, t, &slot)) {
            return false;
        }
        rec[DR_SMP + 4 * n] = words[0];
        rec[DR_SMP + 4 * n + 1] = words[1];
        rec[DR_SMP + 4 * n + 2] = words[2];
        rec[DR_SMP + 4 * n + 3] = slot | (words[3] & order);
        n++;
    }
    rec[DR_NSMP] = n;
    return true;
}

/* the key of a shading draw's pipeline and its texture slots; false when the gpu cannot draw it */
static bool shade_key(Stage *s, const DrawState *ds, KeyHead *k, uint32_t *rec)
{
    const PixelProgram *pix = &ds->pix;
    SGXUsseVariant v;
    uint32_t reg = 0;

    if (!pix->code || pix->stores || !program_samples(s, ds, rec)) {
        return false;
    }
    for (uint32_t i = 0; i < pix->nent; i++) {
        const TspEntry *e = &pix->ent[i];
        KeyEntry *ke = &k->ent[i];
        uint32_t n;

        ke->sample = e->sample;
        ke->reg = reg;
        if (e->sample) {
            uint32_t slot;

            if (!e->tex || e->coord_set >= MAX_SETS || !texture_slot(s, e->tex, &slot)) {
                return false;
            }
            rec[DR_TEXSLOT + i] = slot;
            ke->coord_set = e->coord_set;
            ke->ccomps = ds->layout.set_size[e->coord_set];
            ke->projected = e->projected;
            ke->dim = e->tex->layout == TEXLAYOUT_CUBE ? 3 : 2;
            ke->sample_format = e->sample_format;
            n = ke->sample_regs = tsp_sample_regs(e, s->r->job->core);
            if (!n) {
                return false;  /* the cpu reports that this has no known result */
            }
        } else {
            ke->src = e->src;
            ke->comps = e->comps;
            ke->fmt = e->fmt;
            ke->flat = e->flat;
            ke->sprite = e->sprite;
            if (e->src == 0xd || e->src == 0xe || e->fmt == ITER_F32) {
                n = e->comps;
            } else if (e->fmt == ITER_U8) {
                n = 1;
            } else if (e->fmt == ITER_C10) {
                n = e->comps < 4 ? 1 : 2;
            } else {
                n = (e->comps + 1) / 2;
            }
        }
        if (reg + n > USSE_REGS) {
            return false;  /* the cpu reports the overflow */
        }
        reg += n;
    }
    sgx_usse_program_variant(pix->code, true, &v);
    v.file = v.file > round16(reg) ? v.file : round16(reg);
    k->shade = 1;
    k->file = v.file > USSE_REGS ? USSE_REGS : v.file;
    k->scratch = v.scratch;
    k->nent = pix->nent;
    k->entry = pix->code->entry;
    k->phase1 = pix->code->phase1;
    k->count = pix->code->count;
    /* relative, like the shader source (usse-shader.c), so the key does not change with where the code sits */
    k->code_base = sgx_usse_relative_code_base(pix->code);
    k->base_va = 0;
    return true;
}

static bool append(char **buf, size_t *cap, size_t *at, const char *text)
{
    size_t len = strlen(text);

    if (*at + len + 1 > *cap) {
        size_t ncap = (*cap + len + 1) * 2;
        char *more = realloc(*buf, ncap);

        if (!more) {
            return false;
        }
        *buf = more;
        *cap = ncap;
    }
    memcpy(*buf + *at, text, len + 1);
    *at += len;
    return true;
}

/* tsp_fill(): the draw's inputs in pa order with their register numbers as constants */
static char *tsp_fill_source(const KeyHead *k)
{
    size_t cap = 1024, at = 0;
    char *src = malloc(cap), line[256];
    bool ok = src && append(&src, &cap, &at, "void tsp_fill()\n{\n");

    for (uint32_t i = 0; ok && i < k->nent; i++) {
        const KeyEntry *e = &k->ent[i];

        if (e->sample && k->core == SGX_CORE_543) {
            snprintf(line, sizeof(line), "    tsp_sample_entry(%uu, %uu, %uu, %s, %uu, %uu, %uu, %uu);\n", i,
                     e->coord_set, e->ccomps, e->projected ? "true" : "false", e->dim, e->sample_format, e->sample_regs,
                     e->reg);
        } else if (e->sample) {
            snprintf(line, sizeof(line), "    tsp_sample_entry(%uu, %uu, %uu, %s, %uu, %uu);\n", i, e->coord_set,
                     e->ccomps, e->projected ? "true" : "false", e->dim, e->reg);
        } else {
            snprintf(line, sizeof(line), "    tsp_iterate(%uu, %uu, %uu, %s, %s, %uu);\n", e->src, e->comps,
                     e->fmt, e->flat ? "true" : "false",
                     e->sprite ? "true" : (e->src == 0 ? "tsp_sprite_set0" : "false"), e->reg);
        }
        ok = append(&src, &cap, &at, line);
    }
    if (!ok || !append(&src, &cap, &at, "}\n")) {
        free(src);
        return NULL;
    }
    return src;
}

static char *make_source(void *opaque)
{
    const SourceCtx *c = opaque;
    const KeyHead *k = c->key;
    SGXUsseVariant v = { .file = k->shade ? k->file : 16, .scratch = k->scratch, .quad = true,
                          .usse2 = k->core == SGX_CORE_543 };
    /* head, tsp, main */
    static const char *const raster[2][3] = {
        { sgx_glsl_raster_head, sgx_glsl_raster_tsp, sgx_glsl_raster_main },
        { sgx_glsl2_raster_head, sgx_glsl2_raster_tsp, sgx_glsl2_raster_main },
    };
    char *fill = k->shade ? tsp_fill_source(k) : NULL;
    char *prog = k->shade ? sgx_usse_program_source(c->prog) : NULL;
    size_t cap = 4096, at = 0;
    char *prefix = malloc(cap), *suffix = NULL, *full = NULL;
    size_t scap = 4096, sat = 0;

    if (k->shade && (!fill || !prog)) {
        goto out;
    }
    if (!prefix || !append(&prefix, &cap, &at, k->shade ? "#define RASTER_SHADE 1\n" : "#define RASTER_SHADE 0\n") ||
        !append(&prefix, &cap, &at, raster[v.usse2][0])) {
        goto out;
    }
    suffix = malloc(scap);
    if (!suffix || !append(&suffix, &scap, &sat, raster[v.usse2][1]) ||
        (k->shade && (!append(&suffix, &scap, &sat, fill) || !append(&suffix, &scap, &sat, prog))) ||
        !append(&suffix, &scap, &sat, raster[v.usse2][2])) {
        goto out;
    }
    full = sgx_usse_shader_source(&v, prefix, suffix);
out:
    free(fill);
    free(prog);
    free(prefix);
    free(suffix);
    return full;
}

/* the pipeline of a draw, NULL when it is not ready or the gpu cannot draw it; fills the draw's record */
static const SGXVkPipeline *draw_pipeline(Stage *s, uint32_t d)
{
    bool *unsup = &s->draw_unsup[d];
    const DrawState *ds = &s->r->draws[d];
    uint32_t *rec = s->draws.w + (size_t)d * DSTRIDE;
    KeyHead *k;
    size_t keylen;
    const SGXVkPipeline *pipe = NULL;

    rec[DR_ISP] = ds->isp[0][0];
    rec[DR_ISP + 1] = ds->isp[0][1];
    rec[DR_ISP + 2] = ds->isp[0][2];
    rec[DR_ISP + 3] = ds->isp[1][0];
    rec[DR_ISP + 4] = ds->isp[1][1];
    rec[DR_ISP + 5] = ds->isp[1][2];
    rec[DR_FLAGS] = (uint32_t)ds->pass | (ds->pix.has_sa ? 8u : 0) | (ds->layout.psize >= 0 ? 16u : 0);
    for (uint32_t i = 0; i < MAX_SETS; i++) {
        rec[DR_SETOFF + i] = ds->layout.set_off[i];
        rec[DR_SETSIZE + i] = ds->layout.set_size[i];
    }
    rec[DR_COLOUR0] = (uint32_t)ds->layout.colour0;
    if (ds->pix.has_sa) {
        memcpy(rec + DR_SA, ds->pix.sa, sizeof(ds->pix.sa));
    }

    keylen = sizeof(KeyHead) + (draw_shades(ds) && ds->pix.code ? ds->pix.code->count * sizeof(uint64_t) : 0);
    k = calloc(1, keylen);
    if (!k) {
        return NULL;
    }
    k->core = s->r->job->core;
    if (draw_shades(ds)) {
        if (shade_key(s, ds, k, rec)) {
            SourceCtx ctx = { .key = k, .prog = ds->pix.code };

            memcpy(k + 1, ds->pix.code->insn, ds->pix.code->count * sizeof(uint64_t));
            pipe = sgx_vk_pixel_pipeline(s->px, k, keylen, make_source, &ctx);
        } else {
            *unsup = true;
        }
    } else {
        SourceCtx ctx = { .key = k };

        pipe = sgx_vk_pixel_pipeline(s->px, k, keylen, make_source, &ctx);
    }
    free(k);
    return pipe;
}

static void pack_prim(const PrimSetup *ps, GpuPrim *g)
{
    memset(g, 0, sizeof(*g));
    for (int i = 0; i < 3; i++) {
        g->ea[i] = ps->ea[i];
        g->eb[i] = ps->eb[i];
        g->ec[i] = ps->ec[i];
        g->rw[i] = ps->rw[i];
        g->v[i] = ps->v[i];
        g->flags |= ps->top_left[i] ? 1u << i : 0;
    }
    g->inv_area = ps->inv_area;
    g->bias = ps->bias;
    g->flags |= (ps->flat_z ? 1u << 7 : 0) | (ps->affine ? 1u << 8 : 0);
    g->x0 = ps->x0;
    g->y0 = ps->y0;
    g->x1 = ps->x1;
    g->y1 = ps->y1;
    g->provoking = ps->provoking;
    g->flags |= ps->group << 3 | ps->facing << 4 | (ps->always_front ? 1u << 5 : 0) | (ps->point ? 1u << 6 : 0);
    g->draw = ps->draw;
}

/* texel words of every face and level of a texture */
static uint64_t texture_words(const SGXTexture *t)
{
    uint64_t n = 0;

    for (uint32_t f = 0; f < t->faces && f < TEX_MAX_FACES; f++) {
        for (uint32_t l = 0; l < t->levels && l < TEX_MAX_LEVELS; l++) {
            uint64_t w = t->width >> l ? t->width >> l : 1, h = t->height >> l ? t->height >> l : 1;

            n += w * h * sgx_tex_texel_words(t);
        }
    }
    return n;
}

/*
 * the slots' descriptors, and the texels of every slot texture the device does not hold yet (tex-arena.h).
 * a texture becomes resident only once its upload is recorded, and any failure forgets them all
 */
static bool upload_textures(Stage *s)
{
    SGXVkPixel *px = s->px;
    SGXVk *vk = px->vk;
    SGXVkBuffer *b = &px->buf[PX_TEX];
    uint64_t serials[TEX_CACHE_MAX], words[TEX_CACHE_MAX], end;
    uint32_t base[TEX_CACHE_MAX], *desc;
    bool fresh[TEX_CACHE_MAX], ok = true;

    if (!px->tex.res && !sgx_vk_tex_arena_init(&px->tex, TEX_DESC_WORDS, TEX_RES_CAP)) {
        snprintf(s->err, sizeof(s->err), "out of memory");
        return false;
    }
    for (uint32_t i = 0; i < s->nslots; i++) {
        serials[i] = s->slots[i]->serial;
        words[i] = texture_words(s->slots[i]);
    }
    if (sgx_vk_tex_arena_place(&px->tex, s->nslots, serials, words, b->size / 4, base, fresh, &end)) {
        /* nothing is resident any more, so a larger buffer loses nothing */
        uint64_t bytes = end * 4 > TEX_ARENA_MIN ? end * 4 : TEX_ARENA_MIN;

        ok = sgx_vk_buffer_reserve(vk, b, bytes, s->err, sizeof(s->err));
    }
    if (ok && end > UINT32_MAX) {
        snprintf(s->err, sizeof(s->err), "textures of %llu words do not fit the texel offsets",
                 (unsigned long long)end);
        ok = false;
    }
    desc = ok ? calloc((size_t)(s->nslots ? s->nslots : 1) * TEXD, sizeof(uint32_t)) : NULL;
    if (ok && !desc) {
        snprintf(s->err, sizeof(s->err), "out of memory");
        ok = false;
    }
    for (uint32_t i = 0; ok && i < s->nslots; i++) {
        const SGXTexture *t = s->slots[i];
        uint32_t *d = desc + (size_t)i * TEXD, at = base[i];
        uint32_t flags = (t->filterable ? 1u : 0) | (t->min_linear ? 2u : 0) | (t->mag_linear ? 4u : 0) |
                         (t->mip_linear ? 8u : 0) | (t->mipmapped ? 16u : 0) |
                         (t->layout == TEXLAYOUT_CUBE ? 32u : 0) | (t->float_bits ? 64u : 0) |
                         (t->float_bits == 32 ? 128u : 0);

        d[0] = t->width;
        d[1] = t->height;
        d[2] = t->levels;
        d[3] = flags;
        d[4] = t->wrap_s;
        d[5] = t->wrap_t;
        memcpy(&d[6], &t->lod_bias, sizeof(d[6]));
        for (int c = 0; t->float_bits && c < 4; c++) {
            d[7] |= (uint32_t)t->lane[c] << (4 * c);
        }
        d[7] |= (uint32_t)t->chans << 16;
        /* faces and levels in the order texture_words counts them */
        for (uint32_t f = 0; ok && f < t->faces && f < TEX_MAX_FACES; f++) {
            for (uint32_t l = 0; ok && l < t->levels && l < TEX_MAX_LEVELS; l++) {
                uint32_t w = t->width >> l ? t->width >> l : 1, h = t->height >> l ? t->height >> l : 1;

                if (!t->data[f][l]) {
                    snprintf(s->err, sizeof(s->err), "texture level %u of face %u has no texels", l, f);
                    ok = false;
                    break;
                }
                d[8 + f * TEX_MAX_LEVELS + l] = at;
                if (fresh[i]) {
                    ok = sgx_vk_upload(vk, b, (VkDeviceSize)at * 4, t->data[f][l],
                                       (size_t)w * h * sgx_tex_texel_words(t) * 4, s->err, sizeof(s->err));
                }
                at += w * h * sgx_tex_texel_words(t);
            }
        }
        if (ok && fresh[i]) {
            sgx_vk_tex_arena_commit(&px->tex, t->serial, base[i]);
        }
    }
    ok = ok && sgx_vk_upload(vk, b, 0, desc, (size_t)s->nslots * TEXD * 4, s->err, sizeof(s->err));
    free(desc);
    if (!ok) {
        sgx_vk_tex_arena_reset(&px->tex);
    }
    return ok;
}

/* a gpu segment's tiles with their primitive lists, counting sorted from the setups' boxes */
static bool bin_segment(Stage *s, Segment *seg)
{
    uint32_t tw = (s->width + TILE - 1) / TILE, th = (s->height + TILE - 1) / TILE, ntouched = 0, total = 0;
    size_t tiles_at, list_at;

    for (uint32_t i = seg->first; i < seg->first + seg->count; i++) {
        const PrimSetup *ps = &s->setups[i];
        uint32_t tx0 = ps->x0 > 0 ? (uint32_t)ps->x0 / TILE : 0, ty0 = ps->y0 > 0 ? (uint32_t)ps->y0 / TILE : 0;
        uint32_t tx1 = ps->x1 > 0 ? (uint32_t)(ps->x1 - 1) / TILE + 1 : 0;
        uint32_t ty1 = ps->y1 > 0 ? (uint32_t)(ps->y1 - 1) / TILE + 1 : 0;

        tx1 = tx1 < tw ? tx1 : tw;
        ty1 = ty1 < th ? ty1 : th;
        for (uint32_t ty = ty0; ty < ty1; ty++) {
            for (uint32_t tx = tx0; tx < tx1; tx++) {
                uint32_t t = ty * tw + tx;

                if (!s->tile_count[t]++) {
                    s->touched[ntouched++] = t;
                }
                total++;
            }
        }
    }
    seg->gx = ntouched < GRID_X ? ntouched : GRID_X;
    seg->gy = seg->gx ? (ntouched + GRID_X - 1) / GRID_X : 0;
    if (!words_grow(&s->bins, (size_t)seg->gx * seg->gy * 3, &tiles_at) || !words_grow(&s->bins, total, &list_at)) {
        return false;
    }
    seg->tiles = (uint32_t)tiles_at;
    seg->ntiles = ntouched;
    for (uint32_t k = 0, at = (uint32_t)list_at; k < ntouched; k++) {
        uint32_t t = s->touched[k];

        s->bins.w[tiles_at + 3 * k] = (t % tw) | (t / tw) << 16;
        s->bins.w[tiles_at + 3 * k + 1] = at;
        s->bins.w[tiles_at + 3 * k + 2] = s->tile_count[t];
        s->tile_at[t] = at;
        at += s->tile_count[t];
    }
    for (uint32_t i = seg->first; i < seg->first + seg->count; i++) {
        const PrimSetup *ps = &s->setups[i];
        uint32_t tx0 = ps->x0 > 0 ? (uint32_t)ps->x0 / TILE : 0, ty0 = ps->y0 > 0 ? (uint32_t)ps->y0 / TILE : 0;
        uint32_t tx1 = ps->x1 > 0 ? (uint32_t)(ps->x1 - 1) / TILE + 1 : 0;
        uint32_t ty1 = ps->y1 > 0 ? (uint32_t)(ps->y1 - 1) / TILE + 1 : 0;

        tx1 = tx1 < tw ? tx1 : tw;
        ty1 = ty1 < th ? ty1 : th;
        for (uint32_t ty = ty0; ty < ty1; ty++) {
            for (uint32_t tx = tx0; tx < tx1; tx++) {
                s->bins.w[s->tile_at[ty * tw + tx]++] = i;
            }
        }
    }
    for (uint32_t k = 0; k < ntouched; k++) {
        s->tile_count[s->touched[k]] = 0;
    }
    return true;
}

/*
 * a segment writes only pixels of its own tiles, so segments without a common tile may run in any order or at once.
 * each gets the level after the highest one below it, and between cpu segments the levels run in turn: the gpu then
 * waits once per level instead of once per draw, and a screen of icons has tens of draws in a few levels
 */
static bool schedule(Stage *s, uint32_t ntiles)
{
    uint32_t tw = (s->width + TILE - 1) / TILE, n = 0;
    uint32_t *top = s->tile_at;  /* binning is over; the highest level on each tile */

    s->order = malloc((s->nsegs ? s->nsegs : 1) * sizeof(*s->order));
    if (!s->order) {
        return false;
    }
    for (uint32_t i = 0, end; i < s->nsegs; i = end) {
        uint32_t levels = 0;

        if (!s->segs[i].pipe) {
            s->order[n++] = i;
            end = i + 1;
            continue;
        }
        memset(top, 0, ntiles * sizeof(*top));
        for (end = i; end < s->nsegs && s->segs[end].pipe; end++) {
            Segment *seg = &s->segs[end];
            const uint32_t *t = s->bins.w + seg->tiles;

            seg->level = 0;
            for (uint32_t k = 0; k < seg->ntiles; k++) {
                uint32_t below = top[(t[3 * k] >> 16) * tw + (t[3 * k] & 0xffff)];

                seg->level = below > seg->level ? below : seg->level;
            }
            seg->level++;
            levels = seg->level > levels ? seg->level : levels;
            for (uint32_t k = 0; k < seg->ntiles; k++) {
                top[(t[3 * k] >> 16) * tw + (t[3 * k] & 0xffff)] = seg->level;
            }
        }
        for (uint32_t level = 1; level <= levels; level++) {
            for (uint32_t k = i; k < end; k++) {
                if (s->segs[k].level == level) {
                    s->order[n++] = k;
                }
            }
        }
    }
    return true;
}

typedef struct SetupItems {
    const Renderer *r;
    PrimSetup *setups;
    bool *drawn;
} SetupItems;

static bool setup_item(void *ctx, uint32_t i)
{
    SetupItems *c = ctx;
    const Prim *p = &c->r->prims[i];

    c->drawn[i] = !c->r->draws[p->draw].pix.failed && isp_setup(c->r, p, &c->setups[i]);
    return true;
}

/* sets up the primitives, cuts them into segments and fills every buffer but the frame state */
static bool plan(Stage *s)
{
    Renderer *r = s->r;
    uint32_t ntiles = ((s->width + TILE - 1) / TILE) * ((s->height + TILE - 1) / TILE);
    size_t at;

    s->setups = malloc((r->nprims ? r->nprims : 1) * sizeof(*s->setups));
    s->segs = malloc((r->nprims ? r->nprims : 1) * sizeof(*s->segs));
    s->draw_pipe = calloc(r->ndraws ? r->ndraws : 1, sizeof(*s->draw_pipe));
    s->draw_unsup = calloc(r->ndraws ? r->ndraws : 1, sizeof(*s->draw_unsup));
    s->slots = malloc(TEX_CACHE_MAX * sizeof(*s->slots));
    s->tile_count = calloc(ntiles, sizeof(uint32_t));
    s->tile_at = malloc(ntiles * sizeof(uint32_t));
    s->touched = malloc(ntiles * sizeof(uint32_t));
    if (!s->setups || !s->segs || !s->draw_pipe || !s->draw_unsup || !s->slots || !s->tile_count || !s->tile_at || !s->touched ||
        !words_grow(&s->draws, (size_t)(r->ndraws ? r->ndraws : 1) * DSTRIDE, &at) ||
        !words_grow(&s->bins, (size_t)2 * (r->ndraws ? r->ndraws : 1), &at)) {
        return false;
    }
    for (uint32_t d = 0; d < r->ndraws; d++) {
        if (!r->draws[d].pix.failed) {
            s->draw_pipe[d] = draw_pipeline(s, d);
        }
        if ((s->px->test_flags & SGX_VK_TEST_ODD_DRAWS_CPU) && (d & 1)) {
            s->draw_pipe[d] = NULL;
        }
    }
    SetupItems setup = { .r = r, .setups = s->setups, .drawn = malloc((r->nprims ? r->nprims : 1) * sizeof(bool)) };

    if (!setup.drawn) {
        return false;
    }
    vertex_run_items(r, setup_item, &setup, r->nprims);
    for (uint32_t i = 0; i < r->nprims; i++) {
        uint32_t draw = r->prims[i].draw;

        if (!setup.drawn[i]) {
            continue;
        }
        if (i != s->nsetups) {
            s->setups[s->nsetups] = s->setups[i];
        }
        if (!s->nsegs || s->segs[s->nsegs - 1].draw != draw) {
            s->segs[s->nsegs++] = (Segment){ .first = s->nsetups, .draw = draw, .pipe = s->draw_pipe[draw] };
        }
        s->segs[s->nsegs - 1].count++;
        s->nsetups++;
    }
    free(setup.drawn);
    for (uint32_t i = 0; i < s->nsegs; i++) {
        if (s->segs[i].pipe && !bin_segment(s, &s->segs[i])) {
            return false;
        }
    }
    return schedule(s, ntiles);
}

/* a frame whose word first is at rows, as the frame's other users index it */
static uint32_t *frame_at(const void *rows, size_t first)
{
    return (uint32_t *)((uintptr_t)rows - first * sizeof(uint32_t));
}

/* the frame rows, depth and isp state of rows y0 to y1 onto the device */
static bool upload_state(Stage *s)
{
    Renderer *r = s->r;
    SGXVk *vk = s->px->vk;
    size_t first = (size_t)s->y0 * s->width, n = (size_t)(s->y1 - s->y0) * s->width;
    uint32_t *isp, depth_bits;
    bool ok;

    if (r->fb->pixels) {
        if (!sgx_vk_upload(vk, &s->px->buf[PX_FRAME], first * 4, r->fb->pixels + first, n * 4, s->err,
                           sizeof(s->err))) {
            return false;
        }
    } else {
        void *rows = sgx_vk_upload_map(vk, &s->px->buf[PX_FRAME], first * 4, n * 4, s->err, sizeof(s->err));
        const char *why = rows ? r->fb->load(r->fb->opaque, frame_at(rows, first), s->y0, s->y1) : NULL;

        if (why) {
            snprintf(s->err, sizeof(s->err), "%s", why);
        }
        if (!rows || why) {
            return false;
        }
    }
    /* untouched isp state is one value per buffer, which the device writes itself instead of a staged copy */
    if (s->pristine) {
        memcpy(&depth_bits, &r->job->zls.bg_depth, sizeof(depth_bits));
        return sgx_vk_fill(vk, &s->px->buf[PX_DEPTH], first * 4, n * 4, depth_bits, s->err, sizeof(s->err)) &&
               sgx_vk_fill(vk, &s->px->buf[PX_ISP], first * 4, n * 4, 0x100u, s->err, sizeof(s->err));
    }
    isp = malloc(n * sizeof(uint32_t));
    if (!isp) {
        snprintf(s->err, sizeof(s->err), "out of memory");
        return false;
    }
    for (size_t i = 0; i < n; i++) {
        isp[i] = r->stencil[first + i] | (r->mask[first + i] ? 0x100u : 0);
    }
    ok = sgx_vk_upload(vk, &s->px->buf[PX_DEPTH], first * 4, r->depth + first, n * 4, s->err, sizeof(s->err)) &&
         sgx_vk_upload(vk, &s->px->buf[PX_ISP], first * 4, isp, n * 4, s->err, sizeof(s->err));
    free(isp);
    return ok;
}

/* copies the isp words of rows y0 to y1 into the renderer's stencil and visible bits */
static void unpack_isp(Stage *s, const uint32_t *isp)
{
    Renderer *r = s->r;
    size_t first = (size_t)s->y0 * s->width, n = (size_t)(s->y1 - s->y0) * s->width;

    for (size_t i = 0; i < n; i++) {
        r->stencil[first + i] = (uint8_t)isp[i];
        r->mask[first + i] = isp[i] >> 8 & 1;
    }
}

/* moves the downloaded views into the renderer; nothing may be recorded between the download and this */
static void commit_views(Stage *s)
{
    Renderer *r = s->r;
    SGXVk *vk = s->px->vk;
    size_t first = (size_t)s->y0 * s->width, n = (size_t)(s->y1 - s->y0) * s->width;
    uint64_t t0 = now_us();

    if (r->fb->pixels) {
        memcpy(r->fb->pixels + first, sgx_vk_view(vk, s->view_frame), n * 4);
    } else {
        r->fb->drawn = frame_at(sgx_vk_view(vk, s->view_frame), first);
    }
    if (s->view_has_depth) {
        memcpy(r->depth + first, sgx_vk_view(vk, s->view_depth), n * 4);
    }
    if (s->view_has_isp) {
        unpack_isp(s, sgx_vk_view(vk, s->view_isp));
    }
    r->stats->copy_us += now_us() - t0;
}

/*
 * the device's frame state of rows y0 to y1 and the error and pixel words of every draw. a download before a
 * cpu segment lands in the renderer at once; the final one (final set) stays in the readback ring for
 * commit_views, holding only what zls_store reads afterwards, so a rerun can still drop it
 */
static bool download_state(Stage *s, uint32_t *bins_head, bool final)
{
    Renderer *r = s->r;
    SGXVk *vk = s->px->vk;
    const SGXZls *z = &r->job->zls;
    size_t first = (size_t)s->y0 * s->width, n = (size_t)(s->y1 - s->y0) * s->width;
    bool stores_depth = z->ctl && z->depth;
    size_t bins_at;

    s->view_has_depth = !final || stores_depth;
    s->view_has_isp = !final || (stores_depth && z->stencil && (z->ctl & SGX_ZLS_STENCIL_STORE));
    if ((s->view_has_depth || s->view_has_isp) && !render_isp_state(r)) {
        snprintf(s->err, sizeof(s->err), "out of memory");
        return false;
    }
    if (!sgx_vk_readback_room(vk, n * 4 * (1 + s->view_has_depth + s->view_has_isp) + (size_t)2 * r->ndraws * 4, 4,
                              s->err, sizeof(s->err)) ||
        !sgx_vk_download_view(vk, &s->px->buf[PX_FRAME], first * 4, n * 4, &s->view_frame, s->err,
                              sizeof(s->err)) ||
        (s->view_has_depth && !sgx_vk_download_view(vk, &s->px->buf[PX_DEPTH], first * 4, n * 4, &s->view_depth,
                                                    s->err, sizeof(s->err))) ||
        (s->view_has_isp && !sgx_vk_download_view(vk, &s->px->buf[PX_ISP], first * 4, n * 4, &s->view_isp, s->err,
                                                  sizeof(s->err))) ||
        !sgx_vk_download_view(vk, &s->px->buf[PX_BINS], 0, (size_t)2 * r->ndraws * 4, &bins_at, s->err,
                              sizeof(s->err)) ||
        !sgx_vk_flush(vk, s->err, sizeof(s->err))) {
        return false;
    }
    memcpy(bins_head, sgx_vk_view(vk, bins_at), (size_t)2 * r->ndraws * 4);
    s->final_held = final;
    if (!final) {
        commit_views(s);
    }
    return true;
}

typedef struct VertexItems {
    const Vertex *verts;
    float *out;       /* the staging ring, which must not be read */
    uint32_t stride;
} VertexItems;

static bool vertex_item(void *ctx, uint32_t i)
{
    VertexItems *c = ctx;
    const Vertex *v = &c->verts[i];
    const float head[V_VAR] = { v->x, v->y, v->z, v->w, v->pc[0], v->pc[1] };
    float *o = c->out + (size_t)i * c->stride;

    memcpy(o, head, sizeof(head));
    memcpy(o + V_VAR, v->var, (c->stride - V_VAR) * sizeof(float));
    return true;
}

/* the static buffers: primitives, vertices, draws, bins and textures */
static bool upload_static(Stage *s)
{
    Renderer *r = s->r;
    SGXVk *vk = s->px->vk;
    SGXVkBuffer *b = s->px->buf;
    size_t frame_bytes = (size_t)s->width * s->height * 4;
    size_t nprims = s->nsetups ? s->nsetups : 1, nverts = r->nverts ? r->nverts : 1, vbytes;
    uint32_t top = 4;
    GpuPrim *prims;
    float *verts;

    for (uint32_t d = 0; d < r->ndraws; d++) {
        if (s->draw_pipe[d]) {
            uint32_t read = tsp_outputs_read(&r->draws[d].layout);

            top = read > top ? read : top;
        }
    }
    s->vstride = V_VAR + top - 4;
    vbytes = nverts * s->vstride * sizeof(float);
    if (!sgx_vk_buffer_reserve(vk, &b[PX_FRAME], frame_bytes, s->err, sizeof(s->err)) ||
        !sgx_vk_buffer_reserve(vk, &b[PX_DEPTH], frame_bytes, s->err, sizeof(s->err)) ||
        !sgx_vk_buffer_reserve(vk, &b[PX_ISP], frame_bytes, s->err, sizeof(s->err)) ||
        !sgx_vk_buffer_reserve(vk, &b[PX_PRIMS], nprims * sizeof(GpuPrim), s->err, sizeof(s->err)) ||
        !sgx_vk_buffer_reserve(vk, &b[PX_VERTS], vbytes, s->err, sizeof(s->err)) ||
        !sgx_vk_buffer_reserve(vk, &b[PX_DRAWS], s->draws.n * 4, s->err, sizeof(s->err)) ||
        !sgx_vk_buffer_reserve(vk, &b[PX_BINS], s->bins.n * 4, s->err, sizeof(s->err))) {
        return false;
    }
    if (s->nsetups) {
        prims = sgx_vk_upload_map(vk, &b[PX_PRIMS], 0, s->nsetups * sizeof(GpuPrim), s->err, sizeof(s->err));
        if (!prims) {
            return false;
        }
        for (uint32_t i = 0; i < s->nsetups; i++) {
            GpuPrim g;

            pack_prim(&s->setups[i], &g);
            memcpy(&prims[i], &g, sizeof(g));
        }
    }
    if (r->nverts) {
        verts = sgx_vk_upload_map(vk, &b[PX_VERTS], 0, vbytes, s->err, sizeof(s->err));
        if (!verts) {
            return false;
        }
        VertexItems items = { .verts = r->verts, .out = verts, .stride = s->vstride };

        vertex_run_items(r, vertex_item, &items, r->nverts);
    }
    return sgx_vk_upload(vk, &b[PX_DRAWS], 0, s->draws.w, s->draws.n * 4, s->err, sizeof(s->err)) &&
           sgx_vk_upload(vk, &b[PX_BINS], 0, s->bins.w, s->bins.n * 4, s->err, sizeof(s->err)) &&
           upload_textures(s);
}

/* alone: nothing recorded since the last barrier touches the segment's tiles */
static bool dispatch(Stage *s, const Segment *seg, bool alone)
{
    SGXVkBuffer *bufs[PX_NBUFFERS];
    RasterPush push = { .draw = seg->draw, .tiles = seg->tiles, .width = s->width, .height = s->height,
                        .scale = s->r->scale, .vstride = s->vstride };

    if (!seg->gx) {
        return true;
    }
    for (int i = 0; i < PX_NBUFFERS; i++) {
        bufs[i] = &s->px->buf[i];
    }
    if (alone) {
        sgx_vk_no_barrier(s->px->vk);
    }
    return sgx_vk_dispatch(s->px->vk, seg->pipe, bufs, &push, seg->gx, seg->gy, 1, s->err, sizeof(s->err));
}

/* the renderer's frame state of rows y0 to y1, kept so a failed gpu stage can start again on the cpu */
typedef struct Saved {
    uint32_t *pixels;
    float *depth;
    uint8_t *stencil, *mask;
} Saved;

static bool save_state(const Stage *s, Saved *sv)
{
    Renderer *r = s->r;
    size_t first = (size_t)s->y0 * s->width, n = (size_t)(s->y1 - s->y0) * s->width;

    if (!render_frame_pixels(r) || !render_isp_state(r)) {
        return false;
    }
    sv->pixels = malloc(n * 4);
    sv->depth = malloc(n * 4);
    sv->stencil = malloc(n);
    sv->mask = malloc(n);
    if (!sv->pixels || !sv->depth || !sv->stencil || !sv->mask) {
        return false;
    }
    memcpy(sv->pixels, r->fb->pixels + first, n * 4);
    memcpy(sv->depth, r->depth + first, n * 4);
    memcpy(sv->stencil, r->stencil + first, n);
    memcpy(sv->mask, r->mask + first, n);
    return true;
}

static void restore_state(const Stage *s, const Saved *sv)
{
    Renderer *r = s->r;
    size_t first = (size_t)s->y0 * s->width, n = (size_t)(s->y1 - s->y0) * s->width;

    memcpy(r->fb->pixels + first, sv->pixels, n * 4);
    memcpy(r->depth + first, sv->depth, n * 4);
    memcpy(r->stencil + first, sv->stencil, n);
    memcpy(r->mask + first, sv->mask, n);
}

static void free_saved(Saved *sv)
{
    free(sv->pixels);
    free(sv->depth);
    free(sv->stencil);
    free(sv->mask);
}

static void free_stage(Stage *s)
{
    free(s->setups);
    free(s->segs);
    free(s->order);
    free(s->draw_pipe);
    free(s->draw_unsup);
    free(s->draws.w);
    free(s->bins.w);
    free(s->slots);
    free(s->tile_count);
    free(s->tile_at);
    free(s->touched);
}

/* the segments in order, moving the frame state to whichever side draws next; false on a device error */
static bool run_segments(Stage *s, uint32_t *bins_head, bool *gpu_ran)
{
    Renderer *r = s->r;
    bool on_gpu = false, uploaded = false;
    uint32_t level = 0;  /* of the last gpu segment, 0 when the device's last command was none */

    for (uint32_t i = 0; i < s->nsegs; i++) {
        const Segment *seg = &s->segs[s->order[i]];
        bool new_draw = !s->order[i] || seg[-1].draw != seg->draw;

        if (seg->pipe) {
            if (!uploaded) {
                if (!upload_static(s)) {
                    return false;
                }
                uploaded = true;
            }
            if (!on_gpu) {
                if (!upload_state(s)) {
                    return false;
                }
                on_gpu = true;
                level = 0;
            }
            if (!dispatch(s, seg, seg->level == level)) {
                return false;
            }
            level = seg->gx ? seg->level : level;
            *gpu_ran = true;
            r->stats->gpu_draws += new_draw;
            continue;
        }
        if (on_gpu) {
            if (!download_state(s, bins_head, false)) {
                return false;
            }
            on_gpu = false;
        }
        render_cpu_setups(r, s->setups + seg->first, seg->count, s->y0, s->y1);
        s->pristine = false;
        r->stats->cpu_fallback_draws += new_draw;
        r->stats->cpu_unsupported_draws += new_draw && s->draw_unsup[seg->draw];
    }
    return !on_gpu || download_state(s, bins_head, true);
}

void sgx_vk_stage_run(Renderer *r, uint32_t y0, uint32_t y1)
{
    const SGXZls *z = &r->job->zls;
    Stage s = { .r = r, .px = r->job->gpu, .y0 = y0, .y1 = y1, .width = r->fb->width, .height = r->fb->height,
                .pristine = !(z->depth && (z->ctl & SGX_ZLS_DEPTH_LOAD)) &&
                            !(z->stencil && (z->ctl & SGX_ZLS_STENCIL_LOAD)) };
    Saved saved = { 0 };
    uint32_t *bins_head = calloc((size_t)2 * (r->ndraws ? r->ndraws : 1), sizeof(uint32_t));
    uint64_t start = now_us(), t, copy0, wait0, copy1, wait1;
    bool gpu_ran = false, rerun = false, planned;

    sgx_vk_times(s.px->vk, &copy0, &wait0);
    planned = bins_head && plan(&s);
    r->stats->plan_us += now_us() - start;
    if (!planned) {
        note_error(r, "gpu: out of memory planning the pixel stage");
        rerun = true;
    } else {
        bool any_gpu = false, any_cpu = false, mixed;

        for (uint32_t i = 0; i < s.nsegs; i++) {
            any_gpu |= s.segs[i].pipe != NULL;
            any_cpu |= s.segs[i].pipe == NULL;
        }
        /* only cpu segments change the renderer's state before the gpu's result is known to be good: a pure
         * gpu stage commits its final download after the check, so a rerun finds the state untouched */
        mixed = any_gpu && any_cpu;
        t = now_us();
        planned = !mixed || save_state(&s, &saved);
        r->stats->save_us += now_us() - t;
        if (!planned) {
            note_error(r, "gpu: out of memory saving the frame state");
            free_saved(&saved);
            free_stage(&s);
            free(bins_head);
            render_cpu_setups(r, NULL, 0, y0, y1);
            r->stats->gpu_us += now_us() - start;
            return;
        }
        if (!run_segments(&s, bins_head, &gpu_ran)) {
            /* the device failed: the frame state and the resident textures are void, so the cpu draws
             * everything again */
            note_error(r, "gpu: %s", s.err);
            sgx_vk_flush(s.px->vk, NULL, 0);
            sgx_vk_tex_arena_reset(&s.px->tex);
            rerun = true;
        } else if (gpu_ran) {
            for (uint32_t d = 0; d < r->ndraws; d++) {
                r->stats->pixels += bins_head[2 * d + 1];
                if (bins_head[2 * d]) {
                    rerun = true;
                }
            }
            rerun |= (s.px->test_flags & SGX_VK_TEST_RERUN) != 0;
        }
        if (rerun && mixed) {
            restore_state(&s, &saved);
        } else if (!rerun && s.final_held) {
            commit_views(&s);
        }
    }
    r->stats->gpu_us += now_us() - start;
    sgx_vk_times(s.px->vk, &copy1, &wait1);
    r->stats->copy_us += copy1 - copy0;
    r->stats->wait_us += wait1 - wait0;
    if (rerun) {
        r->stats->gpu_reruns++;
        r->stats->pixels = 0;
        r->stats->gpu_draws = 0;
        r->stats->cpu_fallback_draws = 0;
        r->stats->cpu_unsupported_draws = 0;
        render_cpu_setups(r, NULL, 0, y0, y1);
    }
    free_saved(&saved);
    free_stage(&s);
    free(bins_head);
}
