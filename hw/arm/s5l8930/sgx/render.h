/*
 * software renderer of the sgx535: walks a render's vdm stream, runs the guest's vertex and
 * fragment usse programs and draws into a linear bgra frame
 */
#ifndef HW_ARM_S5L8930_SGX_RENDER_H
#define HW_ARM_S5L8930_SGX_RENDER_H

#include "bif.h"
#include "sgx-core.h"
#include "sgx-mem.h"

/* the gpu pixel stage (vk/vk-pixel.h), only built with vulkan and shaderc */
typedef struct SGXVkPixel SGXVkPixel;

#define SGX_PIXEL_PDS_BASE 0x8c000000u
#define SGX543_PIXEL_PDS_BASE 0x80000000u
#define SGX_CODE_BASES 16

/*
 * byte offset of a doutu task word's usse code from the code base its low nibble picks, in 16 byte units: bits
 * 8-18 hold unit bits 0-10 and bits 4-7 (always clear for a 16 byte aligned offset) hold unit bits 11-14. bit 19 and
 * up are flags (pixel words 0x0018xxxx). safari's code heap outgrows 32 kb, so all of them are real
 */
static inline uint32_t sgx_doutu_offset(uint32_t w0)
{
    return (w0 >> 8 & 0x7ffu) << 4 | (w0 >> 4 & 0xfu) << 15;
}

/* the sgx543's: 18 bits of 8 byte units above the code base. a second phase is named by the code itself */
static inline uint32_t sgx543_doutu_offset(uint32_t w0)
{
    return (w0 >> 4 & 0x3ffffu) << 3;
}

/*
 * byte offset of a task's second phase (doutu w1 b0 set): w1 b1-11 hold its 16 byte unit bits 0-10 and the top
 * bits are the entry's (w0 b4-7), so a phase stays in the same 32 kb stretch as its entry
 */
static inline uint32_t sgx_doutu_phase_offset(uint32_t w0, uint32_t w1)
{
    return (w1 >> 1 & 0x7ffu) << 4 | (w0 >> 4 & 0xfu) << 15;
}

/*
 * words of the render's 3d command block (packet word 0x4c) the renderer reads; they are the sgx545's render
 * details +0x04 to +0x40 shifted down by one word
 */
#define SGX_CMD_ZLS_BASE 0x04     /* bif zls request base: the zls addresses are offsets from it */
#define SGX_CMD_ZLS_CTL 0x28      /* depth / stencil load and store, 0 for a render without depth */
#define SGX_CMD_ZLS_DEPTH 0x2c    /* depth offset (the next word repeats it) */
#define SGX_CMD_ZLS_STENCIL 0x34  /* b31 | stencil offset (the next word repeats it) */
#define SGX_CMD_BG_DEPTH 0x3c     /* float depth every tile starts from when nothing is loaded */
#define SGX_CMD_MSAA 0x10         /* b0: a 4x multisampled render (2 x 2 samples a pixel) */

/*
 * words of a transfer packet (kind 2), the sgx545's transfer command words 0 to 15 (UKERNEL.md): a 3d only
 * render with no ta, whose objects are a background object and the objects of an isp 2d control stream
 */
#define SGX_XFER_BG 0x00          /* 1 << 25 | (background block - base) >> 4 */
#define SGX_XFER_BG_DEPTH 0x08
#define SGX_XFER_STREAM 0x10      /* isp 2d control stream - base, 0 for none */
#define SGX_XFER_BASE 0x18        /* the blocks' base (& 0xfff00000) */
#define SGX_XFER_PIXEL_EVENT 0x24 /* the pixel event pds program and its data rows, as in a 3d command block */
#define SGX_XFER_PIXEL_ROWS 0x28
#define SGX_XFER_BG_CORNERS 0x2c  /* in the background block: top left, top right and bottom left, 8 bytes apart */
#define SGX_XFER_LAST_TILE 0x34   /* x << 16 | y of the last tile (16 pixels, 32 on the sgx543): the frame's size */

enum { SGX_JOB_RENDER = 0, SGX_JOB_TRANSFER = 1 };

/*
 * zls control bits, from the guest gl probe's renders (docs/sgx535.md, session 51): 359 stores a 16 bit depth
 * buffer, 37d loads and stores it, 3d9 and 3ff are the same with packed depth stencil, 759 at 4x msaa
 */
#define SGX_ZLS_ON (1u << 0)
#define SGX_ZLS_STENCIL_LOAD (1u << 1)
#define SGX_ZLS_DEPTH_LOAD (1u << 2)
#define SGX_ZLS_STENCIL_STORE (1u << 7)

typedef struct SGXZls {
    uint32_t ctl;
    uint32_t depth;    /* device address of the depth (float32 per pixel, tiled), 0 for none */
    uint32_t stencil;  /* device address of the stencil (a byte per pixel in the depth's order), 0 for none */
    bool depth_dropped;  /* the depth is not stored: an sgx543 app gave it up. the 535 always stores it */
    float bg_depth;
} SGXZls;

typedef struct SGXRenderJob {
    SGXCore core;
    uint32_t kind;                       /* SGX_JOB_RENDER or SGX_JOB_TRANSFER */
    uint32_t vdm_start;                  /* device address of the vdm control stream (render) */
    uint32_t xfer_bg, xfer_stream;       /* device addresses of a transfer's background block and isp 2d
                                          * control stream (0 for none) */
    float xfer_depth;                    /* the transfer objects' background depth */
    uint32_t frame_w, frame_h;           /* the tile grid the frame covers, 0 for the pbe's clip size */
    uint32_t scale;                      /* geometry scale of the frame: 2 for a 4x msaa render, else 1 */
    uint32_t bif[SGX_BIF_TILES];         /* the bif tiling registers every access of the job goes through */
    SGXZls zls;
    uint32_t code_base[SGX_CODE_BASES];  /* device addresses of the USE_CODE_BASE registers */
    uint32_t pbe[4];                     /* end of tile state: word 1 holds the frame size, word 3 the target. in
                                          * the 535's format, which an sgx543 job's words are converted to */
    uint32_t threads;                    /* worker threads for the pixel stage, 0 picks the cpu count */
    SGXVkPixel *gpu;                     /* gpu pixel stage, NULL draws on the cpu */
    struct SGXTexStore *texstore;        /* decoded textures kept between renders, NULL for none */
    bool beside;                         /* an earlier render may still be finishing while this one begins */
} SGXRenderJob;

typedef struct SGXFrame {
    uint32_t *pixels;  /* bgra, one word per pixel, row 0 first */
    uint32_t words;    /* 2 for a frame of half floats, whose pixels are two words (red and green first). else 0 or 1 */
    uint32_t width;
    uint32_t height;
    uint32_t dirty_y0, dirty_y1;  /* rows the render touched, set by sgx_render_run (half open) */
    /*
     * with load set and pixels NULL the render fetches the target's previous contents itself, once it knows which
     * rows it draws: load fills rows y0 to y1 of a frame that starts at pixels, or returns why it cannot
     */
    const char *(*load)(void *opaque, uint32_t *pixels, uint32_t y0, uint32_t y1);
    void *opaque;
    const char *load_error;  /* what load returned when it failed: the render drew nothing */
    /* the drawn rows when they never came to pixels, indexed like it and valid until the next render */
    const uint32_t *drawn;
} SGXFrame;

typedef struct SGXRenderStats {
    uint32_t draws;
    uint32_t prims;
    uint32_t pixels;
    uint32_t skipped_draws;  /* draws that were not drawn, with the reason in last_error */
    uint32_t errors;
    uint32_t gpu_draws;           /* draws the gpu pixel stage drew */
    uint32_t cpu_fallback_draws;  /* draws it left to the cpu (no pipeline yet, or a form it does not take) */
    uint32_t cpu_unsupported_draws;  /* the share of those it does not take at all, so waiting would not help */
    uint32_t gpu_reruns;          /* gpu pixel stages drawn again on the cpu after a fragment program error */
    uint32_t parallel_vertices;   /* vertices the vertex worker pool shaded */
    uint32_t gpu_vertices;        /* vertices whose program the gpu ran */
    /* draws with enough vertices for the gpu whose program the cpu ran (no pipeline yet, or one it does not
     * take), and gpu draws shaded again on the cpu after an error */
    uint32_t cpu_vertex_draws, vertex_reruns;
    /* microseconds spent: walking the stream and the vertex programs, the pixel stage (the gpu's share of it
     * in gpu_us), and loading and storing the target, depth and stencil */
    uint64_t front_us, pixel_us, gpu_us, io_us;
    uint64_t vertex_us;  /* the share of front_us spent fetching, shading, and assembling vertices */
    /* the gpu stage's share split: planning (setups, bins, textures), the frame state copy for a rerun, host
     * copies into and out of the staging rings, and waiting for the device to finish a batch */
    uint64_t plan_us, save_us, copy_us, wait_us;
    char last_error[160];
} SGXRenderStats;

static inline uint32_t sgx_job_width(const SGXRenderJob *job)
{
    return (job->pbe[1] & 0xfff) + 1;
}

static inline uint32_t sgx_job_height(const SGXRenderJob *job)
{
    return (job->pbe[1] >> 12 & 0xfff) + 1;
}

/* the frame the renderer draws: the pbe's clip size, or a transfer's tile grid that the pbe downscales */
static inline uint32_t sgx_job_frame_width(const SGXRenderJob *job)
{
    return job->frame_w ? job->frame_w : sgx_job_width(job);
}

static inline uint32_t sgx_job_frame_height(const SGXRenderJob *job)
{
    return job->frame_h ? job->frame_h : sgx_job_height(job);
}

/* 2 when the pbe stores every 2 x 2 pixels of the frame as one (the transfer resolving a 4x msaa surface) */
static inline uint32_t sgx_job_downscale(const SGXRenderJob *job)
{
    return sgx_job_frame_width(job) == 2 * sgx_job_width(job) &&
           sgx_job_frame_height(job) == 2 * sgx_job_height(job) ? 2 : 1;
}

/* fills the job's zls words from its 3d command block; a block that cannot be read leaves zls off */
void sgx_job_read_cmd(const SGXMem *mem, uint32_t cmd, SGXRenderJob *job);

/* the index of pixel (x, y) in a zls buffer: 32x16 tiles row major over the width padded to 32, inside a
 * tile the bits y0 x0 y1 x1 y2 x2 y3 x3 x4 from the bottom (two twiddled 16x16 halves) */
uint32_t sgx_zls_index(uint32_t x, uint32_t y, uint32_t width);

/* the zls buffer is 32 x 16 tiles in sgx_zls_index order, padded to whole tiles */
#define SGX_ZLS_TILE_W 32u
#define SGX_ZLS_TILE_H 16u

/* a whole zls buffer to and from a linear width x height one; tiling fills the padding with pad */
void sgx_zls_untile_f32(const float *tiled, float *linear, uint32_t width, uint32_t height);
void sgx_zls_tile_f32(const float *linear, float *tiled, uint32_t width, uint32_t height, float pad);
void sgx_zls_untile_u8(const uint8_t *tiled, uint8_t *linear, uint32_t width, uint32_t height);
void sgx_zls_tile_u8(const uint8_t *linear, uint8_t *tiled, uint32_t width, uint32_t height, uint8_t pad);

/* fills a transfer job from a kind 2 packet: its objects, frame and the pbe words of its pixel event program;
 * false when the packet holds nothing to draw */
bool sgx_job_from_transfer(const SGXMem *mem, uint32_t packet, const uint32_t code_base_regs[SGX_CODE_BASES],
                           SGXRenderJob *job);

/* the pbe words the end of tile program of a pixel event pds program emits; false when none is found */
bool sgx_job_pixel_event(const SGXMem *mem, const uint32_t code_base[SGX_CODE_BASES], uint32_t event,
                         uint32_t rows, uint32_t pbe[4]);

/*
 * runs a whole job against memory: loads the target into a frame, draws, stores the touched rows back
 * (downscaled when the job asks for it). false when the target could not be loaded or stored, with the reason
 * in why; ended and stats as sgx_render_run returns and fills them
 */
bool sgx_job_execute(const SGXRenderJob *job, const SGXMem *mem, SGXRenderStats *stats, bool *ended,
                     const char **why);

/*
 * the two halves of sgx_job_execute, so the front of a render can run while the one before it is finished on another
 * thread. begin copies the job, walks the stream, and shades the vertices. finish loads the target, depth, and
 * stencil, draws, stores, and frees the task. begin is NULL when out of memory; every other failure waits in the task
 * for finish. mem must outlive the task, tasks finish in the order they began, and one begin and one finish may run at
 * a time (job.beside says so to begin). begin reads guest memory, so its caller sees to it that nothing it reads is
 * still to be stored
 */
typedef struct SGXRenderTask SGXRenderTask;
SGXRenderTask *sgx_job_begin(const SGXRenderJob *job, const SGXMem *mem);
bool sgx_job_finish(SGXRenderTask *task, SGXRenderStats *stats, bool *ended, const char **why);

/* draws the job into fb (which the caller fills with the initial tile contents); false when the
 * stream could not be walked to its end, stats say what was skipped */
bool sgx_render_run(const SGXRenderJob *job, const SGXMem *mem, SGXFrame *fb, SGXRenderStats *stats);


#endif
