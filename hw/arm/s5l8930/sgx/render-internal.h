/*
 * state shared by the stages of the sgx535 software renderer
 *
 * vdm.c walks the control stream and keeps the ta state, vertex.c runs the vertex programs, clips and
 * assembles primitives, tsp.c resolves pixel programs and iterates their inputs, isp.c rasterises with the
 * depth, stencil and visibility tests and runs the fragment programs, render.c drives the stages and the
 * pixel stage threads
 */
#ifndef HW_ARM_S5L8930_SGX_RENDER_INTERNAL_H
#define HW_ARM_S5L8930_SGX_RENDER_INTERNAL_H

#include <pthread.h>
#include <stdint.h>
#include <string.h>
#include "pbe.h"
#include "render.h"
#include "tex.h"
#include "usse-exec.h"

/* pds data segments are sized in 16 byte rows by the vdm info word after the program pointer: bits 0-6 for a
 * vertex fetch (5 rows once a draw has four streams), bits 26-31 for a state program. 3 rows is the common size
 * and stands in for a zero field */
#define VDM_DATA_WORDS 12

static inline uint32_t vdm_vertex_data_words(uint32_t info)
{
    uint32_t rows = info & 0x7f;

    return rows ? rows * 4 : VDM_DATA_WORDS;
}

/* the sgx543's field is one bit higher */
static inline uint32_t vdm_state_data_words(SGXCore core, uint32_t info)
{
    uint32_t rows = info >> (core == SGX_CORE_543 ? 27 : 26);

    return rows ? rows * 4 : VDM_DATA_WORDS;
}
/* the destination register of a doutd control word; bits 21 to 24 are flags (a 16 dword constants block sets all four) */
#define DOUTD_REG_MASK 0x1fffu
#define MAX_OUTPUTS 64                    /* vertex output dwords, position included */
#define MAX_VARYINGS (MAX_OUTPUTS - 4)
#define MAX_SETS 8                        /* iterated output sets of the tsp */
#define MAX_CLIP_PLANES 6
#define MAX_TSP_ENTRIES 16
#define MAX_INDEX 65536                   /* the vertex cache covers 16 bit indices */
#define TILE 16
#define TILE_543 32

enum { PASS_OPAQUE = 0, PASS_TRANSLUCENT = 1, PASS_DISCARD = 2, PASS_VIEWPORT = 3, PASS_PUNCH = 4,
       PASS_DEPTH_ONLY = 5 };

/* vdm primitive types (draw word 0 b26-27) */
enum { PRIM_LIST = 0, PRIM_LINES = 1, PRIM_POINTS = 2, PRIM_STRIP = 3 };

typedef struct TaState {
    uint32_t isp[2][3];      /* ispa, ispb, ispc of the first face group and the second (two sided) */
    uint32_t pds[3];
    uint32_t region[2];
    float viewport[6];
    uint32_t output_select;  /* b24-31 output dwords, b11 a colour after the position */
    float wclamp;
    uint32_t mte;            /* b0-1 cull, b16 screen space object */
    uint32_t tsp[2];         /* 3 bits of component count per output set, reduced precision mask */
} TaState;

/* where the outputs of one vertex sit, from the ta's output select and tsp words */
typedef struct OutputLayout {
    uint32_t count;          /* output dwords, position included */
    int colour0;             /* first output of the colour block (iterate source 0xa), -1 for none */
    uint32_t set_off[MAX_SETS], set_size[MAX_SETS], nsets;
    int psize;               /* the point size output, -1 for none */
    uint32_t clip_planes;    /* enabled user clip planes, bit per plane */
} OutputLayout;

typedef struct Vertex {
    float clip[4];           /* clip space position */
    float x, y, z, w;        /* window position, depth and clip w */
    float var[MAX_VARYINGS]; /* o4 onwards */
    float dist[MAX_CLIP_PLANES];
    float pc[2];             /* point sprite coordinate */
    float psize;
    uint32_t outside;        /* a bit per clip plane the vertex is outside of */
} Vertex;

/* every primitive reaches the rasteriser as a triangle: lines and points are expanded to quads */
typedef struct Prim {
    uint32_t v[3];           /* indices into the vertex pool */
    uint32_t provoking;      /* the vertex flat inputs come from */
    uint32_t draw;
    bool always_front;       /* an expanded line or point: no culling, front face stencil */
    bool point;              /* half of an expanded point: its sprite coordinate can replace output set 0 */
} Prim;

enum { ITER_F32 = 0, ITER_F16 = 1, ITER_C10 = 2, ITER_U8 = 3 };

/* one input of a pixel program: an iterated output set or a texture sample, in pa order */
typedef struct TspEntry {
    bool sample;
    uint32_t src;            /* iterate: output set 0-7, 0xa the colour block */
    uint32_t comps;
    uint32_t fmt;            /* ITER_x */
    bool flat, sprite;
    uint32_t coord_set;      /* sample: the output set of the coordinate */
    bool projected;
    uint32_t tex_words[4];
    uint32_t sample_format;  /* PDS_SAMPLE_x, always native on the sgx535 */
    uint32_t regs;           /* sgx543: the registers its douti says it fills, 0 when it does more than sample */
    const SGXTexture *tex;
} TspEntry;

typedef struct PixelProgram {
    bool valid, failed;
    const USSEProgram *code;
    TspEntry ent[MAX_TSP_ENTRIES];
    uint32_t nent;
    uint32_t sa[USSE_REGS];  /* the secondary program's result */
    bool has_sa;
    bool stores;             /* the fragment code writes memory: the pixel stage runs on one thread */
} PixelProgram;

/* a draw's pixel state shared by its primitives */
typedef struct DrawState {
    uint32_t isp[2][3];
    bool two_sided;
    int pass;
    uint32_t cull;
    bool screen_space;       /* mte b16: positions are window coordinates, no viewport or clipping */
    int clip[4];             /* x0, y0, x1, y1 in pixels, half open */
    float viewport[6];       /* the ta's when the draw was made: a queued draw is assembled after later state */
    float wclamp;
    OutputLayout layout;
    PixelProgram pix;
} DrawState;

/* programs loaded once per render, keyed by their entry; the vertex workers share it under the lock */
typedef struct ProgramCache {
    struct { uint32_t va, code_base, phase_va; USSEProgram *prog; } *ent;
    uint32_t count, cap;
    pthread_mutex_t lock;
} ProgramCache;

typedef struct Renderer {
    const SGXRenderJob *job;
    const SGXMem *mem;
    SGXFrame *fb;
    SGXRenderStats *stats;
    TaState ta;
    float scale;             /* frame pixels per viewport pixel: 2 in a 4x msaa render */
    uint32_t sa[USSE_REGS];  /* vertex constants from state entries */
    DrawState *draws;
    uint32_t ndraws, cap_draws;
    Vertex *verts;
    uint32_t nverts, cap_verts;
    Prim *prims;
    uint32_t nprims, cap_prims;
    uint32_t *vcache_slot, *vcache_stamp;  /* index to vertex pool slot, valid when stamp is draw + 1 */
    ProgramCache programs;
    SGXTexCache tex;
    struct VertexQueue *queue;  /* draws waiting for the gpu's vertices (vertex.c), NULL until one does */
    USSEEnv env;
    /* the isp's per pixel state for the pixel stage, absent until render_isp_state */
    uint8_t *mask;           /* visible bit, set and reset by pass type 3 objects */
    float *depth;
    uint8_t *stencil;
} Renderer;

/*
 * a stage on the cpu needs the frame's pixels and the isp's state in host memory, a stage on the gpu usually neither,
 * so both are made on first use; false (noted) when they cannot be
 */
bool render_frame_pixels(Renderer *r);
bool render_isp_state(Renderer *r);

void note_error(Renderer *r, const char *fmt, ...) __attribute__((format(printf, 2, 3)));
/* the job of a task whose front ran, and whether one of its pixel programs stores to memory */
const SGXRenderJob *sgx_task_job(const SGXRenderTask *task);
bool sgx_task_stores(const SGXRenderTask *task);
/* a monotonic clock in microseconds, for the stats */
uint64_t render_now_us(void);

static inline float as_float(uint32_t v)
{
    float f;

    memcpy(&f, &v, sizeof(f));
    return f;
}

static inline uint32_t float_bits(float f)
{
    uint32_t v;

    memcpy(&v, &f, sizeof(v));
    return v;
}

/* vdm.c */
uint32_t usse_task_address(const SGXRenderJob *job, uint32_t w0);
/* a usse task from its doutu words: w1 may name a second phase (b0 set, b1-12 its offset in 16 byte units),
 * which the pixel discard write and ca's colour vertex tasks (four pcks, then the shader as phase 2) use */
const USSEProgram *load_program(Renderer *r, uint32_t w0, uint32_t w1);
/* a new draw from the current ta state with its pixel program resolved, UINT32_MAX when it cannot be drawn */
uint32_t draw_begin(Renderer *r);
bool vdm_walk(Renderer *r);

/* vertex.c */
bool vertex_assemble(Renderer *r, uint32_t draw_id, const uint32_t w[6]);
/* assembles the draws still waiting for their vertices. the walk ends with this */
void vertex_flush(Renderer *r);
void vertex_free(Renderer *r);
/* runs item over 0 to n-1 on the vertex worker pool, or on the calling thread when the pool is not used. false when
 * an item returned false, which stops the rest. only in builds with the gpu back end */
bool vertex_run_items(const Renderer *r, bool (*item)(void *, uint32_t), void *ctx, uint32_t n);
uint32_t vertex_add(Renderer *r, const Vertex *v);
bool prim_add(Renderer *r, uint32_t a, uint32_t b, uint32_t c, uint32_t provoking, uint32_t draw, bool always_front);

/* xfer.c */
bool xfer_objects(Renderer *r);

/* tsp.c */
void tsp_resolve(Renderer *r, DrawState *ds);
bool tsp_draw_shades(const DrawState *ds);
/* the registers a sample fills, 0 when its format is not modelled. its texture is decoded */
uint32_t tsp_sample_regs(const TspEntry *e, SGXCore core);
void tsp_layout(const TaState *ta, OutputLayout *out);
/* one past the highest output register that clipping, setup, or the pixel stage reads */
uint32_t tsp_outputs_read(const OutputLayout *l);
/*
 * a primitive ready to rasterise: wound clockwise in memory, its edge functions, depth bias and the box of
 * pixels it can cover inside its draw's clip (half open). the cpu and gpu pixel stages share it and compute
 * every pixel from it with the same single precision operations in the same order (no fused multiply adds,
 * divisions correctly rounded), so they agree bit for bit
 *
 * the edge functions are exact integers over window positions snapped to 1/256 pixel (the guard band clip of
 * vertex.c bounds them), and a pixel's screen weights are its edge values times 1 / area
 */
#define SUBPIXEL 256
typedef struct PrimSetup {
    int64_t ec[3];
    int32_t ea[3], eb[3];        /* e_i = ea X + eb Y + ec at X, Y in 1/256 pixel, >= 0 inside */
    int64_t area;                /* e_0 + e_1 + e_2, positive */
    float inv_area;              /* 1 / area */
    float bias;                  /* added to the interpolated depth */
    float rw[3];                 /* 1 / w of each vertex, for perspective correct inputs */
    int x0, y0, x1, y1;
    uint32_t v[3], provoking, draw;
    uint32_t group;              /* isp word group: 1 for the back face of a two sided draw */
    uint32_t facing;             /* g16 b0 */
    bool top_left[3];            /* the edge includes its boundary */
    bool always_front, point;
    bool flat_z;                 /* the three depths are equal: the depth is that one plus the bias */
    bool affine;                 /* the three w are equal: inputs interpolate without the divide */
} PrimSetup;

/* fills the pa registers of a quad's lanes; bary holds each lane's screen weights of the prim's vertices; a
 * null lane is skipped but still feeds the gradients */
bool tsp_fill_quad(Renderer *r, const DrawState *ds, const Prim *p, const PrimSetup *ps,
                   const float bary[USSE_QUAD][3], USSEState *lanes[USSE_QUAD]);
bool tsp_sample(void *opaque, const USSESampleRequest *req, uint32_t out[4], uint32_t *count);

/* isp.c */
/* false when the primitive is culled, has no area or covers no pixel of its clip */
bool isp_setup(const Renderer *r, const Prim *p, PrimSetup *ps);
void isp_raster(Renderer *r, const Prim *p, int row0, int row1, uint32_t *pixels);
void isp_raster_setup(Renderer *r, const PrimSetup *ps, int row0, int row1, uint32_t *pixels);

/* render.c: draws set up primitives in order on rows y0 to y1 (whole bands) with the cpu threads; NULL setups
 * draws every primitive of the render as the cpu pixel stage does */
void render_cpu_setups(Renderer *r, const PrimSetup *setups, uint32_t n, uint32_t y0, uint32_t y1);

#endif
