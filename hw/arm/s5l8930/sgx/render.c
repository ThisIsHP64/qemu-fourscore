/*
 * software renderer of the sgx535, see render.h
 */
#include <math.h>
#include <pthread.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include "pbe.h"
#include "pds-exec.h"
#include "render.h"
#include "usse-exec.h"

#define VDM_END 0xc0000000u
#define VDM_MAX_WORDS 0x4000
#define VDM_DATA_WORDS 12
/* the destination register of a doutd control word; bits 21 to 24 are flags (a 16 dword constants block sets all four) */
#define DOUTD_REG_MASK 0x1fffu
#define MAX_VARYINGS 16
#define MAX_VERTICES 65536
#define TILE 16

enum { PASS_OPAQUE = 0, PASS_TRANSLUCENT = 1, PASS_DISCARD = 2, PASS_VIEWPORT = 3, PASS_PUNCH = 4,
       PASS_DEPTH_ONLY = 5 };

enum { LAYOUT_TWIDDLED = 0, LAYOUT_LINEAR = 3, LAYOUT_OFFSCREEN = 4 };
enum { FORMAT_LA88 = 0x07, FORMAT_BGRA8888 = 0x0c, FORMAT_RGBA8888 = 0x0d };

typedef struct Texture {
    uint32_t words[4];
    uint32_t width, height, pitch, format, layout, address;
    bool min_linear, mag_linear;
} Texture;

/* what the pixel pds program of a draw sends, resolved once per draw */
typedef struct PixelProgram {
    bool valid;
    USSEProgram code;
    bool has_code;
    Texture tex;
    bool has_tex;
    bool failed;
    bool colour;  /* a douti iterates the vertex colour (o6 to o9) into pa0 and pa1 as c10 */
} PixelProgram;

/* a draw's pixel state shared by its primitives */
typedef struct DrawState {
    uint32_t ispa, ispb, ispc;
    int pass;
    int clip[4];  /* x0, y0, x1, y1 in pixels, half open */
    PixelProgram pix;
    uint32_t *tex_pixels;  /* the texture loaded into host memory */
} DrawState;

typedef struct Vertex {
    float x, y, z, w;  /* screen position, w is the clip w */
    float var[MAX_VARYINGS];
} Vertex;

typedef struct Prim {
    Vertex v[3];
    uint32_t draw;
} Prim;

typedef struct TaState {
    uint32_t ispa, ispb, ispc;
    uint32_t pds[3];
    uint32_t region[2];
    float viewport[6];
} TaState;

typedef struct Renderer {
    const SGXRenderJob *job;
    const SGXMem *mem;
    SGXFrame *fb;
    SGXRenderStats *stats;
    TaState ta;
    uint32_t sa[USSE_REGS];
    DrawState *draws;
    uint32_t ndraws;
    Prim *prims;
    uint32_t nprims, cap_prims;
    uint8_t *mask;  /* the isp's visible bit per pixel, set and reset by pass type 3 objects */
} Renderer;

static pthread_mutex_t error_lock = PTHREAD_MUTEX_INITIALIZER;

static void note_error(Renderer *r, const char *fmt, ...) __attribute__((format(printf, 2, 3)));
static void note_error(Renderer *r, const char *fmt, ...)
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

static inline float as_float(uint32_t v)
{
    float f;

    memcpy(&f, &v, sizeof(f));
    return f;
}

static uint32_t usse_address(const SGXRenderJob *job, uint32_t w0)
{
    return job->code_base[w0 & 0xf] + (w0 >> 4 & 0x1fff);
}

static bool load_code(Renderer *r, uint32_t w0, USSEProgram *prog)
{
    return usse_program_load(prog, r->mem, usse_address(r->job, w0)) == USSE_OK;
}

/* a state task that emits to the ta carries a ta state block; any other task (a nop) only
 * receives constants for the vertex programs */
static bool program_emits_to_ta(const USSEProgram *prog)
{
    for (uint32_t i = 0; i < prog->count; i++) {
        uint64_t w = prog->insn[i];

        if ((w >> 59) == 0x1f && ((w >> 52) & 3) == 2 && ((w >> 56) & 7) == 3 && ((w >> 46) & 3) == 1) {
            return true;
        }
    }
    return false;
}

static const struct { uint32_t bit; int words; } ta_groups[] = {
    { 0x1, 1 }, { 0x2, 1 }, { 0x4, 1 }, { 0x8, 1 }, { 0x10, 1 }, { 0x20, 1 }, { 0x40, 3 }, { 0x80, 2 },
    { 0x100, 6 }, { 0x200, 1 }, { 0x400, 1 }, { 0x800, 1 }, { 0x1000, 1 }, { 0x4000, 2 },
};

static bool read_ta_state(Renderer *r, uint32_t addr)
{
    uint32_t header, pos = addr + 4;

    if (!sgx_mem_read32(r->mem, addr, &header) || header >> 16) {
        return false;
    }
    for (size_t i = 0; i < sizeof(ta_groups) / sizeof(ta_groups[0]); i++) {
        uint32_t w[6];

        if (!(header & ta_groups[i].bit)) {
            continue;
        }
        if (!sgx_mem_read(r->mem, pos, w, ta_groups[i].words * 4)) {
            return false;
        }
        pos += ta_groups[i].words * 4;
        switch (ta_groups[i].bit) {
        case 0x1:
            r->ta.ispa = w[0];
            break;
        case 0x2:
            r->ta.ispb = w[0];
            break;
        case 0x4:
            r->ta.ispc = w[0];
            break;
        case 0x40:
            memcpy(r->ta.pds, w, sizeof(r->ta.pds));
            break;
        case 0x80:
            memcpy(r->ta.region, w, sizeof(r->ta.region));
            break;
        case 0x100:
            for (int k = 0; k < 6; k++) {
                r->ta.viewport[k] = as_float(w[k]);
            }
            break;
        default:
            break;
        }
    }
    return true;
}

static void handle_state_entry(Renderer *r, uint32_t word)
{
    PDSResult res;
    USSEProgram task;
    uint32_t task_w0 = 0;
    bool have_dma = false, have_task = false;

    if (!pds_run(r->mem, (word & 0x0fffffffu) << 4, VDM_DATA_WORDS, 0, 0, &res)) {
        note_error(r, "state program at %#x did not run", (word & 0x0fffffffu) << 4);
        return;
    }
    for (uint32_t i = 0; i < res.count; i++) {
        if (res.ev[i].dest == PDS_DOUTD) {
            have_dma = true;
        } else if (res.ev[i].dest == PDS_DOUTU) {
            task_w0 = res.ev[i].w[0];
            have_task = true;
        }
    }
    if (!have_dma || !have_task || !load_code(r, task_w0, &task)) {
        return;
    }
    for (uint32_t i = 0; i < res.count; i++) {
        uint32_t dma_addr = res.ev[i].w[0], dma_ctrl = res.ev[i].w[1];

        if (res.ev[i].dest != PDS_DOUTD) {
            continue;
        }
        uint32_t header;

        /* a constants block can end in an emit of its first dwords too, so a ta state also needs a
         * header word whose high half is clear (the constants start with floats) */
        if (program_emits_to_ta(&task) && sgx_mem_read32(r->mem, dma_addr, &header) && !(header >> 16)) {
            /* a ta state entry carries one block */
            if (!read_ta_state(r, dma_addr)) {
                note_error(r, "ta state block at %#x unreadable", dma_addr);
            }
            break;
        } else {
            /* constants entries may carry several blocks, each into the sa register its control word names */
            uint32_t n = (dma_ctrl & 0xff) + 1, reg = dma_ctrl >> 8 & DOUTD_REG_MASK;

            if (reg + n <= USSE_REGS) {
                sgx_mem_read(r->mem, dma_addr, &r->sa[reg], n * 4);
            }
        }
    }
}

static void texture_from_words(Texture *t, const uint32_t w[4])
{
    memcpy(t->words, w, sizeof(t->words));
    t->format = w[1] >> 24 & 0x1f;
    t->layout = w[1] >> 29;
    if (t->layout == LAYOUT_TWIDDLED) {
        /* the guest sizes its power of two textures by log2: the settings pinstripe is 0x0c0a0001, 1024 x 2 */
        t->width = 1u << (w[1] >> 16 & 0xf);
        t->height = 1u << (w[1] & 0xf);
    } else {
        t->width = (w[1] >> 12 & 0xfff) + 1;
        t->height = (w[1] & 0xfff) + 1;
    }
    t->address = w[2];
    t->pitch = (w[0] & 0xff) + ((w[0] >> 8 & 1) << 8) + ((w[0] >> 17 & 0xf) << 8) + 1;
    t->min_linear = w[0] >> 10 & 1;
    t->mag_linear = w[0] >> 12 & 1;
}

/* resolves the pixel pds program the current ta state names */
static void resolve_pixel_program(Renderer *r, DrawState *ds)
{
    PDSResult res;
    uint32_t word = r->ta.pds[2];
    uint32_t addr = SGX_PIXEL_PDS_BASE + ((word & 0x03ffffffu) << 4), rows = word >> 26;
    PixelProgram *p = &ds->pix;

    memset(p, 0, sizeof(*p));
    if (!word || !pds_run(r->mem, addr, rows * 4, 0, 0, &res)) {
        note_error(r, "pixel program %#x did not run", addr);
        p->failed = true;
        return;
    }
    p->valid = true;
    for (uint32_t i = 0; i < res.count; i++) {
        switch (res.ev[i].dest) {
        case PDS_DOUTU:
            p->has_code = load_code(r, res.ev[i].w[0], &p->code);
            break;
        case PDS_DOUTT:
            if (!p->has_tex) {
                texture_from_words(&p->tex, res.ev[i].w);
                p->has_tex = true;
            }
            break;
        case PDS_DOUTI:
            /* sgx535 douti: b24 plain iteration, b22-23 components - 1; four components is the colour */
            if ((res.ev[i].w[0] >> 24 & 1) && (res.ev[i].w[0] >> 22 & 3) == 3) {
                p->colour = true;
            }
            break;
        default:
            break;
        }
    }
    if (!p->has_code) {
        note_error(r, "pixel program %#x starts no usse task", addr);
        p->failed = true;
    }
}

/* index of texel (x, y) in a twiddled texture: square tiles of min(w, h, 16) texels, morton order inside a
 * tile with y in the lowest bit, tiles row by row */
size_t sgx_twiddle_index(uint32_t x, uint32_t y, uint32_t w, uint32_t h)
{
    uint32_t t = w < h ? w : h, m = 0;

    t = t > 16 ? 16 : t;
    for (uint32_t b = 0; (1u << b) < t; b++) {
        m |= (y >> b & 1) << (2 * b) | (x >> b & 1) << (2 * b + 1);
    }
    return m + (size_t)t * t * ((size_t)(y / t) * (w / t) + x / t);
}

static bool load_texture(Renderer *r, DrawState *ds)
{
    const Texture *t = &ds->pix.tex;
    uint32_t *buf;
    bool offscreen = t->format == FORMAT_RGBA8888 && t->layout == LAYOUT_OFFSCREEN;
    bool twiddled = t->format == FORMAT_BGRA8888 && t->layout == LAYOUT_TWIDDLED;
    bool la88 = t->format == FORMAT_LA88 && t->layout == LAYOUT_LINEAR;
    bool bgra = t->format == FORMAT_BGRA8888 && t->layout == LAYOUT_LINEAR;

    if (!ds->pix.has_tex) {
        return true;
    }
    if (!offscreen && !twiddled && !la88 && !bgra) {
        note_error(r, "texture format %#x layout %u is not modelled", t->format, t->layout);
        return false;
    }
    buf = calloc((size_t)t->width * t->height, 4);
    if (!buf) {
        return false;
    }
    if (twiddled) {
        size_t bytes = (size_t)t->width * t->height * 4;
        uint32_t *raw = malloc(bytes);

        if (!raw || !sgx_mem_read(r->mem, t->address, raw, bytes)) {
            note_error(r, "texture at %#x unmapped", t->address);
            free(raw);
            free(buf);
            return false;
        }
        for (uint32_t y = 0; y < t->height; y++) {
            for (uint32_t x = 0; x < t->width; x++) {
                buf[(size_t)y * t->width + x] = raw[sgx_twiddle_index(x, y, t->width, t->height)];
            }
        }
        free(raw);
        ds->tex_pixels = buf;
        return true;
    }
    /* the pitch field counts dwords: texels for the 32 bit formats, pairs of texels for the two channel one.
     * layout 4 (format 0xd) is how the cpu samples the linear offscreen surface it had the gpu render: rows
     * are width texels apart (its pitch field is not the layout 3 one), texels keep the byte order the pixel
     * back end stored them in */
    uint32_t pitch = offscreen ? t->width : t->pitch;
    uint32_t row_bytes = la88 ? t->width * 2 : t->width * 4;
    uint8_t *row = la88 ? malloc(row_bytes) : NULL;

    for (uint32_t y = 0; y < t->height; y++) {
        uint32_t addr = t->address + y * pitch * 4;
        void *dst = la88 ? (void *)row : (void *)(buf + (size_t)y * t->width);

        if (!dst || !sgx_mem_read(r->mem, addr, dst, row_bytes)) {
            note_error(r, "texture row at %#x unmapped", addr);
            free(row);
            free(buf);
            return false;
        }
        if (la88) {
            /* channel 0 is luminance, channel 1 alpha; the shader reads them back out of the low two bytes */
            for (uint32_t x = 0; x < t->width; x++) {
                buf[(size_t)y * t->width + x] = row[2 * x] | (uint32_t)row[2 * x + 1] << 8;
            }
        }
    }
    free(row);
    ds->tex_pixels = buf;
    return true;
}

static uint32_t texel(const DrawState *ds, int x, int y)
{
    const Texture *t = &ds->pix.tex;

    x = x < 0 ? 0 : (x >= (int)t->width ? (int)t->width - 1 : x);
    y = y < 0 ? 0 : (y >= (int)t->height ? (int)t->height - 1 : y);
    return ds->tex_pixels[(size_t)y * t->width + x];
}

static uint32_t sample(const DrawState *ds, float u, float v)
{
    const Texture *t = &ds->pix.tex;
    float fx = u * (float)t->width, fy = v * (float)t->height;

    if (!t->mag_linear && !t->min_linear) {
        return texel(ds, (int)floorf(fx), (int)floorf(fy));
    }
    fx -= 0.5f;
    fy -= 0.5f;
    int x0 = (int)floorf(fx), y0 = (int)floorf(fy);
    float ax = fx - (float)x0, ay = fy - (float)y0;
    uint32_t t00 = texel(ds, x0, y0), t10 = texel(ds, x0 + 1, y0);
    uint32_t t01 = texel(ds, x0, y0 + 1), t11 = texel(ds, x0 + 1, y0 + 1);
    uint32_t out = 0;

    for (int c = 0; c < 4; c++) {
        float a = (float)(t00 >> (8 * c) & 0xff) * (1 - ax) + (float)(t10 >> (8 * c) & 0xff) * ax;
        float b = (float)(t01 >> (8 * c) & 0xff) * (1 - ax) + (float)(t11 >> (8 * c) & 0xff) * ax;

        out |= (uint32_t)(a * (1 - ay) + b * ay + 0.5f) << (8 * c);
    }
    return out;
}

/* vertex stage: one vertex through the vertex pds program and its usse tasks */
static bool run_vertex(Renderer *r, uint32_t vpds, uint32_t index, uint32_t outputs, Vertex *out)
{
    PDSResult res;
    USSEState st;
    uint32_t tasks[PDS_MAX_EVENTS], ntasks = 0;

    if (!pds_run(r->mem, vpds, VDM_DATA_WORDS, index, 0, &res)) {
        note_error(r, "vertex program %#x did not run", vpds);
        return false;
    }
    usse_state_init(&st);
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
            tasks[ntasks++] = e->w[0];
        }
    }
    for (uint32_t i = 0; i < ntasks; i++) {
        USSEProgram code;
        USSEStatus s;

        if (!load_code(r, tasks[i], &code)) {
            note_error(r, "vertex code %#x unreadable", usse_address(r->job, tasks[i]));
            return false;
        }
        s = usse_run(&st, &code);
        if (s != USSE_OK) {
            note_error(r, "vertex usse %#x: %s (insn %u word %016llx)", usse_address(r->job, tasks[i]),
                       usse_status_name(s), st.fault_pc, (unsigned long long)st.fault_word);
            return false;
        }
    }
    float w = as_float(st.o[3]);
    float vp[6];

    memcpy(vp, r->ta.viewport, sizeof(vp));
    if (w == 0.0f) {
        note_error(r, "vertex %u of pds %#x has clip w 0", index, vpds);
        return false;
    }
    out->w = w;
    out->x = as_float(st.o[0]) / w * vp[1] + vp[0];
    out->y = as_float(st.o[1]) / w * vp[3] + vp[2];
    out->z = as_float(st.o[2]) / w * vp[5] + vp[4];
    for (int i = 0; i < MAX_VARYINGS; i++) {
        uint32_t reg = 4 + i;

        out->var[i] = reg < USSE_REGS && reg < outputs ? as_float(st.o[reg]) : 0.0f;
    }
    return true;
}

static bool add_prim(Renderer *r, const Vertex *a, const Vertex *b, const Vertex *c, uint32_t draw)
{
    if (r->nprims == r->cap_prims) {
        uint32_t cap = r->cap_prims ? r->cap_prims * 2 : 256;
        Prim *p = realloc(r->prims, cap * sizeof(*p));

        if (!p) {
            return false;
        }
        r->prims = p;
        r->cap_prims = cap;
    }
    r->prims[r->nprims].v[0] = *a;
    r->prims[r->nprims].v[1] = *b;
    r->prims[r->nprims].v[2] = *c;
    r->prims[r->nprims].draw = draw;
    r->nprims++;
    return true;
}

static void clip_rect(const Renderer *r, int clip[4])
{
    uint32_t r0 = r->ta.region[0], r1 = r->ta.region[1];

    clip[0] = 0;
    clip[1] = 0;
    clip[2] = (int)r->fb->width;
    clip[3] = (int)r->fb->height;
    if (r0 >> 31) {
        int x0 = (int)(r0 >> 16 & 0x7fff) * TILE, x1 = ((int)(r0 & 0x7fff) + 1) * TILE;
        int y0 = (int)(r1 >> 16 & 0x7fff) * TILE, y1 = ((int)(r1 & 0x7fff) + 1) * TILE;

        clip[0] = x0 > clip[0] ? x0 : clip[0];
        clip[1] = y0 > clip[1] ? y0 : clip[1];
        clip[2] = x1 < clip[2] ? x1 : clip[2];
        clip[3] = y1 < clip[3] ? y1 : clip[3];
    }
}

static void handle_draw(Renderer *r, const uint32_t w[6])
{
    uint32_t prim_type = w[0] >> 26 & 3, count = w[0] & 0x3fffff;
    bool fan = prim_type == 0 && (w[0] >> 28 & 1);
    uint32_t isize = w[2] >> 24 & 1 ? 4 : 2, vpds = (w[4] & 0x0fffffffu) << 4;
    uint32_t outputs = (w[5] >> 24) * 4;
    uint32_t *indices;
    DrawState *ds;
    Vertex *cache;
    bool *have;
    uint32_t draw_id;
    uint8_t *raw;

    r->stats->draws++;
    DrawState *nd = realloc(r->draws, (r->ndraws + 1) * sizeof(*nd));

    if (!nd) {
        return;
    }
    r->draws = nd;
    draw_id = r->ndraws++;
    ds = &r->draws[draw_id];
    memset(ds, 0, sizeof(*ds));
    ds->ispa = r->ta.ispa;
    ds->ispb = r->ta.ispb;
    ds->ispc = r->ta.ispc;
    ds->pass = ds->ispa >> 25 & 7;
    clip_rect(r, ds->clip);
    if (ds->pass != PASS_VIEWPORT) {
        resolve_pixel_program(r, ds);
    }

    if (fan || prim_type == 1 || prim_type == 2 || count < 3 || count > MAX_VERTICES) {
        note_error(r, "primitive type %u (fan %d) count %u is not modelled", prim_type, fan, count);
        r->stats->skipped_draws++;
        ds->pix.failed = true;
        return;
    }
    if (ds->pass == PASS_DEPTH_ONLY || (ds->pass != PASS_VIEWPORT && (ds->ispa >> 21 & 1))) {
        r->stats->skipped_draws++;  /* depth only passes write no colour */
        ds->pix.failed = true;
        return;
    }
    if (ds->pass != PASS_VIEWPORT && ((ds->ispa >> 22 & 7) != 7 || !(ds->ispa >> 20 & 1))) {
        note_error(r, "depth state ispa %08x is not modelled", ds->ispa);
        r->stats->skipped_draws++;
        ds->pix.failed = true;
        return;
    }
    if (ds->pix.failed || (ds->pass != PASS_VIEWPORT && !load_texture(r, ds))) {
        r->stats->skipped_draws++;
        ds->pix.failed = true;
        return;
    }

    raw = malloc((size_t)count * isize);
    indices = malloc((size_t)count * sizeof(*indices));
    cache = calloc(65536, sizeof(*cache));
    have = calloc(65536, sizeof(*have));
    if (!raw || !indices || !cache || !have ||
        !sgx_mem_read(r->mem, w[1] & ~3u, raw, (size_t)count * isize)) {
        note_error(r, "index buffer at %#x unreadable", w[1] & ~3u);
        r->stats->skipped_draws++;
        ds->pix.failed = true;
        goto out;
    }
    for (uint32_t i = 0; i < count; i++) {
        if (isize == 2) {
            uint16_t v;

            memcpy(&v, raw + 2 * i, 2);
            indices[i] = v;
        } else {
            memcpy(&indices[i], raw + 4 * i, 4);
        }
        if (indices[i] >= 65536) {
            note_error(r, "index %u out of range", indices[i]);
            r->stats->skipped_draws++;
            ds->pix.failed = true;
            goto out;
        }
    }
    for (uint32_t i = 0; i < count; i++) {
        if (!have[indices[i]]) {
            if (!run_vertex(r, vpds, indices[i], outputs, &cache[indices[i]])) {
                r->stats->skipped_draws++;
                ds->pix.failed = true;
                goto out;
            }
            have[indices[i]] = true;
        }
    }
    if (getenv("SGX_RENDER_VERBOSE")) {
        /* a one line summary per draw: enough to see where a draw lands and what it samples */
        const Vertex *v0 = &cache[indices[0]], *v1 = &cache[indices[count > 2 ? 2 : 0]];

        fprintf(stderr, "sgx render: draw %u pds %#x count %u ispa %08x tex %ux%u v0 (%.1f %.1f %.2f w %.2f) "
                "v2 (%.1f %.1f) var0 %.3f %.3f var2 %.3f %.3f %.3f %.3f\n", draw_id, vpds, count, ds->ispa,
                ds->pix.tex.width, ds->pix.tex.height, v0->x, v0->y, v0->z, v0->w, v1->x, v1->y, v0->var[0],
                v0->var[1], v0->var[2], v0->var[3], v0->var[4], v0->var[5]);
    }
    if (prim_type == 0) {
        for (uint32_t i = 0; i + 2 < count; i += 3) {
            add_prim(r, &cache[indices[i]], &cache[indices[i + 1]], &cache[indices[i + 2]], draw_id);
        }
    } else {
        for (uint32_t i = 0; i + 2 < count; i++) {
            add_prim(r, &cache[indices[i]], &cache[indices[i + 1]], &cache[indices[i + 2]], draw_id);
        }
    }
out:
    free(raw);
    free(indices);
    free(cache);
    free(have);
}

/* draws the part of a primitive that falls on rows row0 to row1; every pixel is independent, so bands
 * of rows can run on separate threads and still match a sequential render */
static void raster_prim(Renderer *r, const Prim *p, int row0, int row1, uint32_t *pixels)
{
    DrawState *ds = &r->draws[p->draw];
    const Vertex *v0 = &p->v[0], *v1 = &p->v[1], *v2 = &p->v[2];
    double area = ((double)v1->x - v0->x) * ((double)v2->y - v0->y) -
                  ((double)v2->x - v0->x) * ((double)v1->y - v0->y);
    float minx, maxx, miny, maxy;
    int x0, x1, y0, y1;

    if (area == 0.0) {
        return;
    }
    if (area < 0.0) {
        const Vertex *t = v1;

        v1 = v2;
        v2 = t;
        area = -area;
    }
    minx = fminf(v0->x, fminf(v1->x, v2->x));
    maxx = fmaxf(v0->x, fmaxf(v1->x, v2->x));
    miny = fminf(v0->y, fminf(v1->y, v2->y));
    maxy = fmaxf(v0->y, fmaxf(v1->y, v2->y));
    x0 = (int)floorf(minx) > ds->clip[0] ? (int)floorf(minx) : ds->clip[0];
    y0 = (int)floorf(miny) > ds->clip[1] ? (int)floorf(miny) : ds->clip[1];
    x1 = (int)ceilf(maxx) < ds->clip[2] ? (int)ceilf(maxx) : ds->clip[2];
    y1 = (int)ceilf(maxy) < ds->clip[3] ? (int)ceilf(maxy) : ds->clip[3];
    y0 = y0 > row0 ? y0 : row0;
    y1 = y1 < row1 ? y1 : row1;
    if (y0 >= y1 || x0 >= x1) {
        return;
    }

    /* edge function e_i(x, y) >= 0 inside; top-left edges include their boundary */
    const Vertex *vs[3] = { v0, v1, v2 };
    double ea[3], eb[3], ec[3];
    bool top_left[3];

    for (int i = 0; i < 3; i++) {
        const Vertex *a = vs[(i + 1) % 3], *b = vs[(i + 2) % 3];

        ea[i] = (double)a->y - b->y;
        eb[i] = (double)b->x - a->x;
        ec[i] = (double)a->x * b->y - (double)a->y * b->x;
        top_left[i] = ea[i] > 0.0 || (ea[i] == 0.0 && eb[i] > 0.0);
    }
    for (int y = y0; y < y1; y++) {
        for (int x = x0; x < x1; x++) {
            double px = x + 0.5, py = y + 0.5, e[3];
            bool inside = true;

            for (int i = 0; i < 3; i++) {
                e[i] = ea[i] * px + eb[i] * py + ec[i];
                if (e[i] < 0.0 || (e[i] == 0.0 && !top_left[i])) {
                    inside = false;
                    break;
                }
            }
            if (!inside) {
                continue;
            }
            if (ds->pass == PASS_VIEWPORT) {
                /* ispc b25-27: 1 sets the visible bit under the object, 0 resets it */
                r->mask[(size_t)y * r->fb->width + x] = (ds->ispc >> 25 & 7) == 1;
                continue;
            }
            if (!r->mask[(size_t)y * r->fb->width + x]) {
                continue;
            }
            double l0 = e[0] / area, l1 = e[1] / area, l2 = e[2] / area;
            double iw = l0 / v0->w + l1 / v1->w + l2 / v2->w;
            float u = 0, v = 0;
            USSEState st;
            USSEStatus s;
            uint32_t *dst = &r->fb->pixels[(size_t)y * r->fb->width + x];
            uint32_t texel_reg = 0;

            if (iw != 0.0) {
                u = (float)((l0 * v0->var[0] / v0->w + l1 * v1->var[0] / v1->w + l2 * v2->var[0] / v2->w) / iw);
                v = (float)((l0 * v0->var[1] / v0->w + l1 * v1->var[1] / v1->w + l2 * v2->var[1] / v2->w) / iw);
            }
            usse_state_init(&st);
            if (ds->pix.colour) {
                uint32_t c[4];
                /* the iterated varyings are packed in order: texture coordinates, when the program samples a
                 * texture, then the colour */
                int base = ds->pix.has_tex ? 2 : 0;

                for (int k = 0; k < 4; k++) {
                    double sum = l0 * v0->var[base + k] / v0->w + l1 * v1->var[base + k] / v1->w +
                                 l2 * v2->var[base + k] / v2->w;
                    double val = iw != 0.0 ? sum / iw * 255.0 + 0.5 : 0.0;

                    c[k] = val < 0.0 ? 0 : (val > 510.0 ? 510 : (uint32_t)val);
                }
                st.pa[0] = c[0] | c[1] << 10 | c[2] << 20;
                st.pa[1] = c[3];
                texel_reg = 2;
            }
            if (ds->tex_pixels) {
                st.pa[texel_reg] = sample(ds, u, v);
            }
            st.o[0] = *dst;
            s = usse_run(&st, &ds->pix.code);
            if (s != USSE_OK) {
                note_error(r, "fragment usse: %s (insn %u word %016llx)", usse_status_name(s), st.fault_pc,
                           (unsigned long long)st.fault_word);
                if (!__atomic_exchange_n(&ds->pix.failed, true, __ATOMIC_RELAXED)) {
                    __atomic_fetch_add(&r->stats->skipped_draws, 1, __ATOMIC_RELAXED);
                }
                return;
            }
            *dst = st.o[0];
            (*pixels)++;
        }
    }
}

/* runs every segment of the primitive list on one band of rows. pass type 3 objects edit the visible
 * bits in submission order; between them every draw runs in submission order whatever its pass type: the
 * guest draws all its layers with depth always and no depth write (nothing for a depth buffer to sort),
 * and it submits an opaque text layer after the translucent cell background it sits on, which is visible
 * on the device only when the order is the submission order */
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
                raster_prim(r, &r->prims[j], row0, row1, pixels);
            }
        }
        if (is_mask && !__atomic_load_n(&r->draws[r->prims[i].draw].pix.failed, __ATOMIC_RELAXED)) {
            raster_prim(r, &r->prims[i], row0, row1, pixels);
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

bool sgx_render_run(const SGXRenderJob *job, const SGXMem *mem, SGXFrame *fb, SGXRenderStats *stats)
{
    Renderer r;
    uint32_t pos = job->vdm_start;
    bool ended = false;

    memset(&r, 0, sizeof(r));
    memset(stats, 0, sizeof(*stats));
    r.job = job;
    r.mem = mem;
    r.fb = fb;
    r.stats = stats;

    while (pos - job->vdm_start < VDM_MAX_WORDS * 4) {
        uint32_t word;

        if (!sgx_mem_read32(mem, pos, &word)) {
            break;
        }
        if (word == VDM_END) {
            ended = true;
            break;
        }
        if (word >> 28 == 4 || word >> 28 == 6) {
            if (word >> 28 == 4) {
                handle_state_entry(&r, word);
            }
            pos += 8;
        } else if (word >> 31) {
            uint32_t w[6];

            if (!sgx_mem_read(mem, pos, w, sizeof(w))) {
                break;
            }
            handle_draw(&r, w);
            pos += 24;
        } else {
            note_error(&r, "unknown vdm word %08x", word);
            break;
        }
    }
    stats->prims = r.nprims;
    r.mask = malloc((size_t)fb->width * fb->height);
    if (!r.mask) {
        return false;
    }
    memset(r.mask, 1, (size_t)fb->width * fb->height);
    run_pixel_stage(&r);
    free(r.mask);
    for (uint32_t i = 0; i < r.ndraws; i++) {
        free(r.draws[i].tex_pixels);
    }
    free(r.draws);
    free(r.prims);
    return ended;
}
