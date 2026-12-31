/*
 * tsp stage of the sgx535 software renderer: resolves a draw's pixel programs (primary and secondary) and
 * fills each fragment's primary attributes the way the 535's douti / doutt words ask
 *
 * douti (one word on the 535, `_sgxSetupIteratorsAndTextureLookups` in the guest's gl driver, docs/sgx535.md
 * phase 7): b0-3 the output set a texture sample takes its coordinate from (0xf none), b8 2d sample, b9
 * projected sample, b11 last sample; b12-15 the iterated source (output sets 0-7, 0xa the colour block,
 * 0xd the fragment's position, 0xe the triangle's depth plane, 0xf none), b16 point sprite coordinate, b22-23 components - 1, b24 iterate, b25 last iterate, b26 smooth
 * (clear is flat), b28 c10 result, b29 f16 result. one word iterates first and samples second, and the
 * results fill pa from pa0 in program order. the n'th sample takes the n'th doutt's texture words
 */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include "pds-exec.h"
#include "render-internal.h"

#define DOUTI_NONE 0xfu
#define SRC_COLOUR0 0xau
/*
 * the depth plane a discarding program hands back to the isp: the driver appends `0d80e00f` (3 components)
 * after the program's own inputs when it links visibility feedback, and the program's `pcoeff` reads it.
 * the renderer's pcoeff is a no-op (the isp keeps the triangle's own depth), so the values only have to be
 * the plane: z = a x + b y + c in window pixels
 */
#define SRC_DEPTH_PLANE 0xeu
/*
 * gl_FragCoord: the driver's iterator kind 3 (`0f80d00f`, 3 components). x and y are the pixel's integer
 * corner in the target's memory order: the compiler's floor(gl_FragCoord.xy) is `fsubflr` then x + |fract x|,
 * which only gives the pixel number for an integer input, and the program flips y itself with a constant
 * (sa6 = 1, 0 for an fbo, whose memory rows are gl's). then the window depth and 1 / w, linear in screen space
 */
#define SRC_POSITION 0xdu

/*
 * the output layout: the position, the colour block when output select b11 is set (the clear objects'
 * `08001800` with iterate source 0xa), then the output sets in order with the component counts of tsp word 0,
 * 3 bits each. captures show 1 for 2 components and 7 for 4 (`00000039`: a texture coordinate then a colour);
 * 0 for 1 and 3 for 3 components follow the same pattern but are not captured. output select b8 (a point
 * size as the last output) and b0-5 (user clip planes) are the sgx545's bits, not seen on the 535
 */
void tsp_layout(const TaState *ta, OutputLayout *o)
{
    uint32_t sel = ta->output_select, off = 4, end;

    memset(o, 0, sizeof(*o));
    o->count = sel >> 24;
    o->count = o->count < 4 ? 4 : (o->count > MAX_OUTPUTS ? MAX_OUTPUTS : o->count);
    o->colour0 = -1;
    o->psize = -1;
    o->clip_planes = sel & 0x3f;
    if (sel >> 11 & 1) {
        o->colour0 = 4;
        off = 8;
    }
    if (sel >> 8 & 1) {
        o->psize = (int)o->count - 1;
    }
    end = o->psize >= 0 ? (uint32_t)o->psize : o->count;
    for (uint32_t k = 0; k < MAX_SETS && off < end; k++) {
        uint32_t code = ta->tsp[0] >> (3 * k) & 7;
        uint32_t size = code == 0 ? 1 : (code == 1 ? 2 : (code == 3 ? 3 : 4));

        o->set_off[k] = off;
        o->set_size[k] = size;
        o->nsets = k + 1;
        off += size;
    }
}

uint32_t tsp_outputs_read(const OutputLayout *l)
{
    uint32_t top = l->count;

    if (l->colour0 >= 0 && (uint32_t)l->colour0 + 4 > top) {
        top = (uint32_t)l->colour0 + 4;
    }
    for (uint32_t k = 0; k < l->nsets; k++) {
        top = l->set_off[k] + l->set_size[k] > top ? l->set_off[k] + l->set_size[k] : top;
    }
    return top > MAX_OUTPUTS ? MAX_OUTPUTS : top;
}

/* a pixel program word of the ta state: a size in rows and an offset from the core's pixel pds base */
static uint32_t pixel_pds(const Renderer *r, uint32_t word, uint32_t *data_words)
{
    bool is543 = r->job->core == SGX_CORE_543;

    *data_words = (word >> 26) * (is543 ? 2 : 4);
    return (is543 ? SGX543_PIXEL_PDS_BASE : SGX_PIXEL_PDS_BASE) + ((word & 0x03ffffffu) << 4);
}

static bool program_stores(const USSEProgram *prog)
{
    for (uint32_t i = 0; i < prog->count; i++) {
        if ((prog->insn[i] >> 59) == 0x1e) {
            return true;
        }
    }
    return false;
}

/* the pixel secondary program: its dmas and its usse task leave the constants every fragment of the draw
 * sees in sa */
static bool run_secondary(Renderer *r, PixelProgram *p)
{
    uint32_t word = r->ta.pds[0], data_words, addr = pixel_pds(r, word, &data_words);
    PDSResult res;
    USSEState st;
    uint32_t sa_loaded[USSE_REGS];

    if (!word) {
        return true;
    }
    if (!pds_run(r->mem, r->job->core, addr, data_words, 0, 0, &res)) {
        note_error(r, "pixel secondary program %#x did not run", addr);
        return false;
    }
    usse_state_init(&st);
    st.env = &r->env;
    for (uint32_t i = 0; i < res.count; i++) {
        const PDSEvent *e = &res.ev[i];

        if (e->dest == PDS_DOUTD) {
            uint32_t n = (e->w[1] & 0xff) + 1, reg = e->w[1] >> 8 & DOUTD_REG_MASK;
            uint32_t src = e->w[0] + (e->x2 ? e->w[2] : 0);

            if (reg + n > USSE_REGS || !sgx_mem_read(r->mem, src, &st.sa[reg], n * 4)) {
                note_error(r, "pixel secondary dma at %#x failed", src);
                return false;
            }
        }
    }
    /* a secondary task's primary attribute bank is the secondary attribute store it fills: the es2 uniform
     * loader converts sa words in place through pa operands (pck.u8.f16 pa5, pa5, ...) */
    memcpy(st.pa, st.sa, sizeof(st.pa));
    memcpy(sa_loaded, st.sa, sizeof(sa_loaded));
    for (uint32_t i = 0; i < res.count; i++) {
        const USSEProgram *code;
        USSEStatus s;

        if (res.ev[i].dest != PDS_DOUTU) {
            continue;
        }
        code = load_program(r, res.ev[i].w[0], res.ev[i].w[1]);
        if (!code) {
            note_error(r, "pixel secondary code %#x unreadable", usse_task_address(r->job, res.ev[i].w[0]));
            return false;
        }
        s = usse_run(&st, code);
        if (s != USSE_OK) {
            note_error(r, "pixel secondary usse: %s (insn %u word %016llx)", usse_status_name(s), st.fault_pc,
                       (unsigned long long)st.fault_word);
            return false;
        }
    }
    /* both names reach one store, so a word written through either bank is the result */
    for (uint32_t i = 0; i < USSE_REGS; i++) {
        p->sa[i] = st.pa[i] != st.sa[i] && st.sa[i] == sa_loaded[i] ? st.pa[i] : st.sa[i];
    }
    p->has_sa = true;
    return true;
}

static bool add_entry(Renderer *r, PixelProgram *p, const TspEntry *e)
{
    if (p->nent == MAX_TSP_ENTRIES) {
        note_error(r, "pixel program has more than %u inputs", MAX_TSP_ENTRIES);
        return false;
    }
    p->ent[p->nent++] = *e;
    return true;
}

static bool decode_douti(Renderer *r, const DrawState *ds, PixelProgram *p, const PDSEvent *ev)
{
    uint32_t w = ev->w[0];
    uint32_t src = w >> 12 & 0xf, coord = w & 0xf;

    if (src != DOUTI_NONE) {
        TspEntry e = { .src = src, .comps = (w >> 22 & 3) + 1, .flat = !(w >> 26 & 1), .sprite = w >> 16 & 1 };

        e.fmt = w >> 28 & 1 ? ITER_C10 : (w >> 29 & 1 ? ITER_F16 : ITER_F32);
        /* the colour block without a precision bit is the fixed function colour: one bgra8 dword, as the
         * driver's clear (douti 03c0a00f, pixel program mov o0, pa0) needs */
        if (src == SRC_COLOUR0 && e.fmt == ITER_F32 && r->job->core == SGX_CORE_535) {
            e.fmt = ITER_U8;
        }
        if (src == SRC_DEPTH_PLANE || src == SRC_POSITION) {
            e.fmt = ITER_F32;
        } else if (src == SRC_COLOUR0 ? ds->layout.colour0 < 0 : src >= ds->layout.nsets && !e.sprite) {
            note_error(r, "douti %08x iterates source %#x the outputs do not hold (output select %08x tsp %08x)",
                       w, src, r->ta.output_select, r->ta.tsp[0]);
            return false;
        }
        if (src > 7 && src != SRC_COLOUR0 && src != SRC_DEPTH_PLANE && src != SRC_POSITION) {
            note_error(r, "douti %08x iterate source %#x is not modelled", w, src);
            return false;
        }
        if (!add_entry(r, p, &e)) {
            return false;
        }
    }
    if (coord != DOUTI_NONE) {
        TspEntry e = { .sample = true, .coord_set = coord, .projected = w >> 9 & 1 };

        if (r->job->core == SGX_CORE_543 && src == DOUTI_NONE && w >> 28 & 3) {
            note_error(r, "douti %08x converts its sample, which is not modelled", w);
            return false;
        }
        if (r->job->core == SGX_CORE_543 && src == DOUTI_NONE) {
            e.regs = ev->format + 1;
        }
        if (coord >= ds->layout.nsets) {
            note_error(r, "douti %08x samples with set %u the outputs do not hold", w, coord);
            return false;
        }
        if (!add_entry(r, p, &e)) {
            return false;
        }
    }
    return true;
}

/*
 * whether any fragment of the draw runs its pixel program: one that writes colour (pass 5 and ispa b21 never
 * do) or whose kill decides visibility (pass 2, 4 and 5). a draw that does neither only writes depth and
 * stencil, and the driver sends its ta state without the pds group (header `d485`, ispa `01e00100`: games
 * clear depth and stencil this way between scenes), so the pixel program it inherits belongs to an earlier
 * draw and its douti need not fit this draw's outputs. the isp's shade test and the gpu stage agree with this
 */
bool tsp_draw_shades(const DrawState *ds)
{
    if (ds->pass == PASS_VIEWPORT) {
        return false;
    }
    if (ds->pass == PASS_DISCARD || ds->pass == PASS_PUNCH || ds->pass == PASS_DEPTH_ONLY) {
        return true;
    }
    return !(ds->isp[0][0] >> 21 & 1) || (ds->two_sided && !(ds->isp[1][0] >> 21 & 1));
}

/*
 * the native format is one packed register, or the floats of a 32 bit texture. half and float take the channels, of a
 * normalized texture (t3 b31) unless it holds floats. a float format leaves out an alpha that the texture does not have.
 * the second plane of a three channel float texture gets a register more than it has channels
 */
uint32_t tsp_sample_regs(const TspEntry *e, SGXCore core)
{
    const SGXTexture *t = e->tex;
    uint32_t chans = t->float_bits ? t->chans : 4, regs;

    if (core == SGX_CORE_535) {
        return 1;
    }
    switch (e->sample_format) {
    case PDS_SAMPLE_NATIVE:
        regs = t->float_bits == 16 ? 0 : (t->float_bits ? chans : 1);
        break;
    case PDS_SAMPLE_F16:
        regs = (chans + 1) / 2;
        break;
    case PDS_SAMPLE_F32:
        regs = e->regs == 3 && chans == 4 && t->lane[3] > 3 ? 3 : chans;
        break;
    default:
        return 0;
    }
    if (e->sample_format != PDS_SAMPLE_NATIVE && !t->float_bits && !(e->tex_words[3] >> 31)) {
        return 0;
    }
    if (t->float_bits == 32 && e->sample_format != PDS_SAMPLE_F16 && regs == 1 && e->regs == 2) {
        return 2;
    }
    return !e->regs || e->regs == regs ? regs : 0;
}

void tsp_resolve(Renderer *r, DrawState *ds)
{
    PDSResult res;
    uint32_t word = r->ta.pds[2], data_words, addr = pixel_pds(r, word, &data_words);
    PixelProgram *p = &ds->pix;
    const PDSEvent *textures[PDS_MAX_EVENTS];
    uint32_t ntex = 0, used = 0;

    memset(p, 0, sizeof(*p));
    if (!word || !pds_run(r->mem, r->job->core, addr, data_words, 0, 0, &res)) {
        note_error(r, "pixel program %#x did not run", addr);
        p->failed = true;
        return;
    }
    p->valid = true;
    for (uint32_t i = 0; i < res.count; i++) {
        switch (res.ev[i].dest) {
        case PDS_DOUTU:
            p->code = load_program(r, res.ev[i].w[0], res.ev[i].w[1]);
            break;
        case PDS_DOUTT:
            textures[ntex++] = &res.ev[i];
            break;
        case PDS_DOUTI:
            if (!decode_douti(r, ds, p, &res.ev[i])) {
                p->failed = true;
                return;
            }
            break;
        default:
            break;
        }
    }
    if (!p->code) {
        note_error(r, "pixel program %#x starts no usse task", addr);
        p->failed = true;
        return;
    }
    for (uint32_t i = 0; i < p->nent; i++) {
        TspEntry *e = &p->ent[i];
        char err[96];

        if (!e->sample) {
            continue;
        }
        if (used == ntex) {
            note_error(r, "pixel program %#x samples more textures than it sends", addr);
            p->failed = true;
            return;
        }
        memcpy(e->tex_words, textures[used]->w, sizeof(e->tex_words));
        e->sample_format = textures[used++]->format;
        e->tex = sgx_tex_get(&r->tex, e->tex_words, err, sizeof(err));
        if (!e->tex) {
            note_error(r, "texture %08x %08x %08x: %s", e->tex_words[0], e->tex_words[1], e->tex_words[2], err);
            p->failed = true;
            return;
        }
        if (!tsp_sample_regs(e, r->job->core)) {
            note_error(r, "sample format %u in %u registers of texture %08x %08x is not modelled", e->sample_format,
                       e->regs, e->tex_words[1], e->tex_words[3]);
            p->failed = true;
            return;
        }
    }
    p->stores = program_stores(p->code);
    if (!run_secondary(r, p)) {
        p->failed = true;
    }
}

/* component k of an entry's source at vertex v */
static float source(const DrawState *ds, const TspEntry *e, const Vertex *v, uint32_t k)
{
    uint32_t off, size;

    if (e->sprite && k < 2) {
        return v->pc[k];
    }
    if (e->src == SRC_COLOUR0) {
        off = (uint32_t)ds->layout.colour0;
        size = 4;
    } else {
        off = ds->layout.set_off[e->src];
        size = ds->layout.set_size[e->src];
    }
    if (k >= size || off + k - 4 >= MAX_VARYINGS) {
        return k == 3 ? 1.0f : 0.0f;
    }
    return v->var[off + k - 4];
}

/*
 * the screen weights of one pixel with what perspective correction needs: iw is the interpolated 1 / w and
 * inv_iw its inverse, both only for a primitive whose w differ. the gpu (raster-tsp.glsl) computes the same
 * values with the same operations
 */
typedef struct Weights {
    float l[3];
    float iw, inv_iw;
} Weights;

__attribute__((optimize("fp-contract=off")))
static void weights(const PrimSetup *ps, const float l[3], Weights *w)
{
    memcpy(w->l, l, sizeof(w->l));
    w->iw = l[0] * ps->rw[0] + l[1] * ps->rw[1] + l[2] * ps->rw[2];
    w->inv_iw = ps->affine || w->iw == 0.0f ? 0.0f : 1.0f / w->iw;
}

/* the value at the pixel: affine when the vertices' w are equal, perspective correct otherwise, or the
 * provoking vertex's for a flat input */
__attribute__((optimize("fp-contract=off")))
static float interp(const DrawState *ds, const TspEntry *e, const Vertex *const v[3], const Vertex *flat,
                    const PrimSetup *ps, const Weights *w, uint32_t k)
{
    const float *l = w->l;
    float a0, a1, a2;

    if (e->flat) {
        return source(ds, e, flat, k);
    }
    a0 = source(ds, e, v[0], k);
    a1 = source(ds, e, v[1], k);
    a2 = source(ds, e, v[2], k);
    if (ps->affine) {
        return l[0] * a0 + l[1] * a1 + l[2] * a2;
    }
    if (w->iw == 0.0f) {
        return 0.0f;
    }
    return (l[0] * (a0 * ps->rw[0]) + l[1] * (a1 * ps->rw[1]) + l[2] * (a2 * ps->rw[2])) * w->inv_iw;
}

__attribute__((optimize("fp-contract=off")))
static uint32_t c10(float v)
{
    float val = v * 255.0f + 0.5f;

    /* 255 is 1.0; the iterator saturates at the top of the 10 bit range's positive half */
    return val < 0.0f ? 0 : (val > 510.0f ? 510 : (uint32_t)val);
}

__attribute__((optimize("fp-contract=off")))
static uint32_t u8(float v)
{
    float val = v * 255.0f + 0.5f;

    return val < 0.0f ? 0 : (val > 255.0f ? 255 : (uint32_t)val);
}

static bool put(USSEState *st, uint32_t *reg, uint32_t value)
{
    if (*reg >= USSE_REGS) {
        return false;
    }
    st->pa[(*reg)++] = value;
    return true;
}

/* the plane through the triangle's window depths: a, b and c of z = a x + b y + c */
__attribute__((optimize("fp-contract=off")))
static void depth_plane(const Vertex *const v[3], float out[4])
{
    float x1 = v[1]->x - v[0]->x, y1 = v[1]->y - v[0]->y, z1 = v[1]->z - v[0]->z;
    float x2 = v[2]->x - v[0]->x, y2 = v[2]->y - v[0]->y, z2 = v[2]->z - v[0]->z;
    float det = x1 * y2 - x2 * y1;

    out[0] = det != 0.0f ? (z1 * y2 - z2 * y1) / det : 0.0f;
    out[1] = det != 0.0f ? (x1 * z2 - x2 * z1) / det : 0.0f;
    out[2] = v[0]->z - out[0] * v[0]->x - out[1] * v[0]->y;
    out[3] = 1.0f;
}

/* the window position at screen weights l (taken at the pixel centre), as the pixel's corner in viewport pixels */
__attribute__((optimize("fp-contract=off")))
static void position(const Vertex *const v[3], const Weights *w, float scale, float out[4])
{
    const float *l = w->l;

    out[0] = floorf((l[0] * v[0]->x + l[1] * v[1]->x + l[2] * v[2]->x) / scale);
    out[1] = floorf((l[0] * v[0]->y + l[1] * v[1]->y + l[2] * v[2]->y) / scale);
    out[2] = l[0] * v[0]->z + l[1] * v[1]->z + l[2] * v[2]->z;
    out[3] = w->iw;
}

static bool iterate(const DrawState *ds, const TspEntry *e, const Vertex *const v[3], const Vertex *flat,
                    const PrimSetup *ps, const Weights *w, const Renderer *r, USSEState *st, uint32_t *reg)
{
    float val[4] = { 0 };

    if (e->src == SRC_DEPTH_PLANE || e->src == SRC_POSITION) {
        if (e->src == SRC_DEPTH_PLANE) {
            depth_plane(v, val);
        } else {
            position(v, w, r->scale, val);
        }
        for (uint32_t k = 0; k < e->comps; k++) {
            if (!put(st, reg, float_bits(val[k]))) {
                return false;
            }
        }
        return true;
    }

    for (uint32_t k = 0; k < e->comps; k++) {
        val[k] = interp(ds, e, v, flat, ps, w, k);
    }
    switch (e->fmt) {
    case ITER_U8:
        /* components r, g, b, a as the pbe takes a pixel: b in the low byte */
        return put(st, reg, u8(val[2]) | u8(val[1]) << 8 | u8(val[0]) << 16 |
                            (e->comps > 3 ? u8(val[3]) : 255u) << 24);
    case ITER_C10:
        /* the c10 colour order is the u8 one: z y x in channels 0 1 2 (the driver uploads lowp uniforms the
         * same way), so a vertex colour's red lands in channel 2 and the pbe stores it in byte 2. the sgx543
         * keeps x y z, and its pbe swaps */
        if (r->job->core == SGX_CORE_543) {
            float x = val[0];

            val[0] = val[2];
            val[2] = x;
            if (e->comps < 3) {
                return put(st, reg, c10(x) | (e->comps > 1 ? c10(val[1]) << 10 : 0));
            }
            if (e->comps > 3) {
                /* 40 bits on end */
                return put(st, reg, c10(val[2]) | c10(val[1]) << 10 | c10(val[0]) << 20 | c10(val[3]) << 30) &&
                       put(st, reg, c10(val[3]) >> 2);
            }
        }
        if (!put(st, reg, (e->comps > 2 ? c10(val[2]) : 0) | (e->comps > 1 ? c10(val[1]) << 10 : 0) |
                          c10(val[0]) << 20)) {
            return false;
        }
        return e->comps < 4 || put(st, reg, c10(val[3]));
    case ITER_F16:
        for (uint32_t k = 0; k < e->comps; k += 2) {
            uint32_t lo = usse_f32_to_f16(val[k], true);
            uint32_t hi = k + 1 < e->comps ? usse_f32_to_f16(val[k + 1], true) : 0;

            if (!put(st, reg, lo | hi << 16)) {
                return false;
            }
        }
        return true;
    default:
        for (uint32_t k = 0; k < e->comps; k++) {
            if (!put(st, reg, float_bits(val[k]))) {
                return false;
            }
        }
        return true;
    }
}

__attribute__((optimize("fp-contract=off")))
bool tsp_fill_quad(Renderer *r, const DrawState *ds, const Prim *p, const PrimSetup *ps,
                   const float bary[USSE_QUAD][3], USSEState *lanes[USSE_QUAD])
{
    const Vertex *v[3] = { &r->verts[p->v[0]], &r->verts[p->v[1]], &r->verts[p->v[2]] };
    const Vertex *flat = &r->verts[p->provoking];
    uint32_t reg[USSE_QUAD] = { 0 };
    Weights w[USSE_QUAD];

    for (uint32_t l = 0; l < USSE_QUAD; l++) {
        weights(ps, bary[l], &w[l]);
    }

    bool sprite_set0 = p->point && ds->layout.psize >= 0;

    for (uint32_t i = 0; i < ds->pix.nent; i++) {
        TspEntry pe = ds->pix.ent[i];
        const TspEntry *e = &pe;

        /*
         * a point whose program writes a point size (output select b8) has its sprite coordinate in output set
         * 0: es2 reserves that set for gl_PointCoord whenever gl_PointSize is written, the program reads it with
         * no sprite bit in the douti (`2f40000f`) and the vertex program never writes the set (glprobe case
         * 21; CLEANROOM-COVERAGE.md "set 0 reserved"). without a point size, set 0 is an ordinary varying
         */
        if (sprite_set0 && !pe.sample && pe.src == 0) {
            pe.sprite = true;
        }
        if (!e->sample) {
            for (uint32_t l = 0; l < USSE_QUAD; l++) {
                if (lanes[l] && !iterate(ds, e, v, flat, ps, &w[l], r, lanes[l], &reg[l])) {
                    note_error(r, "pixel inputs overflow the primary attributes");
                    return false;
                }
            }
            continue;
        }
        /* the coordinate of every lane first: the level of detail comes from the quad's differences */
        TspEntry ce = { .src = e->coord_set, .comps = ds->layout.set_size[e->coord_set],
                        .sprite = sprite_set0 && e->coord_set == 0 };
        float coord[USSE_QUAD][3] = { { 0 } };

        for (uint32_t l = 0; l < USSE_QUAD; l++) {
            float c[4] = { 0, 0, 0, 1 };

            for (uint32_t k = 0; k < ce.comps; k++) {
                c[k] = interp(ds, &ce, v, flat, ps, &w[l], k);
            }
            if (e->projected && ce.comps > 1) {
                float q = c[ce.comps - 1];

                for (uint32_t k = 0; k + 1 < ce.comps; k++) {
                    c[k] = q != 0.0f ? c[k] / q : 0.0f;
                }
            }
            for (uint32_t k = 0; k < 3; k++) {
                coord[l][k] = c[k];
            }
        }
        for (uint32_t l = 0; l < USSE_QUAD; l++) {
            if (!lanes[l]) {
                continue;  /* a helper lane nobody reads; its coordinate still fed the gradients */
            }
            USSESampleRequest req = { .dim = e->tex->layout == TEXLAYOUT_CUBE ? 3 : 2, .has_grad = true,
                                      .channels = e->sample_format != PDS_SAMPLE_NATIVE };
            uint32_t x0 = l & 2u, x1 = x0 | 1u, y0 = l & 1u, y1 = y0 | 2u, out[4] = { 0 }, count = 0;

            memcpy(req.state, e->tex_words, sizeof(req.state));
            memcpy(req.coord, coord[l], sizeof(req.coord));
            /* neighbours are a pixel apart, or a sample (half a pixel) in a 4x render: the level of detail
             * stays the one of the resolved pixel */
            for (uint32_t k = 0; k < 3; k++) {
                req.grad[k] = (coord[x1][k] - coord[x0][k]) * r->scale;
                req.grad[3 + k] = (coord[y1][k] - coord[y0][k]) * r->scale;
            }
            if (!sgx_tex_sample(e->tex, &req, out, &count)) {
                note_error(r, "texture sample failed");
                return false;
            }
            if (e->sample_format == PDS_SAMPLE_F16) {
                float c[4] = { 0 };

                memcpy(c, out, count * sizeof(c[0]));
                out[0] = usse_f32_to_f16(c[0], true) | (uint32_t)usse_f32_to_f16(c[1], true) << 16;
                out[1] = usse_f32_to_f16(c[2], true) | (uint32_t)usse_f32_to_f16(c[3], true) << 16;
            }
            count = tsp_sample_regs(e, r->job->core);
            for (uint32_t k = 0; k < count; k++) {
                if (!put(lanes[l], &reg[l], out[k])) {
                    note_error(r, "pixel inputs overflow the primary attributes");
                    return false;
                }
            }
        }
    }
    return true;
}

bool tsp_sample(void *opaque, const USSESampleRequest *req, uint32_t out[4], uint32_t *count)
{
    Renderer *r = opaque;
    char err[96];
    const SGXTexture *t = sgx_tex_get(&r->tex, req->state, err, sizeof(err));
    USSESampleRequest scaled;

    if (!t) {
        note_error(r, "smp texture %08x %08x %08x: %s", req->state[0], req->state[1], req->state[2], err);
        return false;
    }
    if (req->channels && r->job->core == SGX_CORE_543 && !t->float_bits && !(req->state[3] >> 31)) {
        note_error(r, "smp converts texture %08x, which is not normalized", req->state[3]);
        return false;
    }
    if (req->has_grad && r->scale != 1.0f) {
        /* quad gradients of a 4x render span a sample; the level of detail is the resolved pixel's */
        scaled = *req;
        for (int k = 0; k < 6; k++) {
            scaled.grad[k] *= r->scale;
        }
        req = &scaled;
    }
    return sgx_tex_sample(t, req, out, count);
}
