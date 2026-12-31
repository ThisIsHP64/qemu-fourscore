/*
 * gpu vertex stage of the sgx535 and sgx543 renderer, see vk-vertex.h
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "usse-shader.h"
#include "vk-vertex.h"
#include "hw/arm/s5l8930/sgx-glsl.h"

#define VERTEX_GROUP 64u
#define VERTEX_NBUFFERS 3u
#define VERTEX_PUSH 20u
/* the output registers a vertex can have (render-internal.h MAX_OUTPUTS) */
#define VERTEX_MAX_O 64u
/* the first word of a vertex key, which no pixel key starts with (that is the core) */
#define VERTEX_KEY 0x54524556u

typedef struct VertexPush {
    uint32_t sa_at, pa_at, out_at, count, draw;
} VertexPush;

_Static_assert(sizeof(VertexPush) == VERTEX_PUSH, "VertexPush must match vertex-head.glsl Push");

/* the bytes that decide the shader; the program's portable words follow it */
typedef struct VertexKey {
    uint32_t magic, usse2, file, pa, o, scratch, entry, phase1, count;
} VertexKey;

typedef struct VertexSource {
    const VertexKey *key;
    const USSEProgram *prog;
} VertexSource;

static char *make_source(void *opaque)
{
    const VertexSource *c = opaque;
    const VertexKey *k = c->key;
    SGXUsseVariant v = { .file = k->file, .scratch = k->scratch, .usse2 = k->usse2 };
    const char *head = k->usse2 ? sgx_glsl2_vertex_head : sgx_glsl_vertex_head;
    const char *tail = k->usse2 ? sgx_glsl2_vertex_main : sgx_glsl_vertex_main;
    char *prog = sgx_usse_program_source(c->prog), *suffix = NULL, *full = NULL;
    size_t cap;

    if (!prog) {
        return NULL;
    }
    cap = strlen(prog) + strlen(tail) + 96;
    suffix = malloc(cap);
    if (suffix) {
        snprintf(suffix, cap, "#define VERTEX_PA %u\n#define VERTEX_O %u\n%s\n%s", k->pa, k->o, prog, tail);
        full = sgx_usse_shader_source(&v, head, suffix);
    }
    free(prog);
    free(suffix);
    return full;
}

/* whether the shader can run the program as the c interpreter does, from its words */
static bool eligible(const USSEProgram *prog)
{
    if (prog->mem_stores || prog->quad_ops || !sgx_usse_program_straight(prog)) {
        return false;
    }
    for (uint32_t i = 0; i < prog->count; i++) {
        uint64_t w = prog->insn[i];

        /* a load from memory, which only local memory has on the gpu */
        if (w >> 59 == 0x1d && (w >> 42 & 3) != 1) {
            return false;
        }
    }
    return true;
}

const SGXVkPipeline *sgx_vk_vertex_pipeline(SGXVkPixel *px, const USSEProgram *prog, uint32_t pa_top,
                                            uint32_t o_top, SGXVkVertexShape *shape)
{
    struct {
        VertexKey head;
        uint64_t insn[USSE_MAX_INSNS];
    } *k;
    SGXUsseVariant v;
    const SGXVkPipeline *pipe;
    uint32_t pa = pa_top < 4 ? 4 : (pa_top + 3) & ~3u, file, o;

    if (pa > USSE_REGS || !eligible(prog)) {
        return NULL;
    }
    sgx_usse_program_variant(prog, false, &v);
    file = v.file > pa ? v.file : (pa + 15) & ~15u;
    o = o_top < 4 ? 4 : (o_top + 3) & ~3u;
    o = o > VERTEX_MAX_O ? VERTEX_MAX_O : o;
    o = o > file ? file : o;  /* a register past the file is one the program never writes */
    k = calloc(1, sizeof(*k));
    if (!k) {
        return NULL;
    }
    k->head = (VertexKey){ .magic = VERTEX_KEY, .usse2 = prog->usse2, .file = file, .pa = pa, .o = o,
                           .scratch = v.scratch,
                           .entry = prog->entry, .phase1 = prog->phase1, .count = prog->count };
    for (uint32_t i = 0; i < prog->count; i++) {
        k->insn[i] = sgx_usse_portable_word(prog, prog->insn[i]);
    }
    VertexSource source = { .key = &k->head, .prog = prog };

    pipe = sgx_vk_program_pipeline(px, k, sizeof(k->head) + (size_t)prog->count * sizeof(uint64_t), VERTEX_NBUFFERS,
                                   VERTEX_PUSH, make_source, &source);
    free(k);
    *shape = (SGXVkVertexShape){ .file = file, .pa = pa, .o = o };
    return pipe;
}

bool sgx_vk_vertex_run(SGXVkVertexLane *lane, const SGXVkVertexDraw *draws, uint32_t ndraws, const uint32_t *in,
                       size_t in_words, size_t out_words, const uint32_t **out, uint32_t *status, char *err,
                       size_t errlen)
{
    SGXVk *vk = lane->vk;
    SGXVkBuffer *bufs[VERTEX_NBUFFERS] = { &lane->vin, &lane->vout, &lane->vstatus };
    size_t view;

    if (!sgx_vk_buffer_reserve(vk, &lane->vin, in_words * 4, err, errlen) ||
        !sgx_vk_buffer_reserve(vk, &lane->vout, out_words * 4, err, errlen) ||
        !sgx_vk_buffer_reserve(vk, &lane->vstatus, (size_t)ndraws * 4, err, errlen) ||
        !sgx_vk_upload(vk, &lane->vin, 0, in, in_words * 4, err, errlen) ||
        !sgx_vk_fill(vk, &lane->vstatus, 0, (size_t)ndraws * 4, 0, err, errlen)) {
        return false;
    }
    for (uint32_t k = 0; k < ndraws; k++) {
        const SGXVkVertexDraw *d = &draws[k];
        VertexPush push = { .sa_at = d->sa_at, .pa_at = d->pa_at, .out_at = d->out_at, .count = d->n, .draw = k };

        /* each draw writes words of its own, so only the first waits for what came before */
        if (k) {
            sgx_vk_no_barrier(vk);
        }
        if (!sgx_vk_dispatch(vk, d->pipe, bufs, &push, (d->n + VERTEX_GROUP - 1) / VERTEX_GROUP, 1, 1, err,
                             errlen)) {
            return false;
        }
    }
    if (!sgx_vk_readback_room(vk, (out_words + ndraws) * 4, 2, err, errlen) ||
        !sgx_vk_download_view(vk, &lane->vout, 0, out_words * 4, &view, err, errlen) ||
        !sgx_vk_download(vk, &lane->vstatus, 0, status, (size_t)ndraws * 4, err, errlen) ||
        !sgx_vk_flush(vk, err, errlen)) {
        return false;
    }
    *out = sgx_vk_view(vk, view);
    return true;
}
