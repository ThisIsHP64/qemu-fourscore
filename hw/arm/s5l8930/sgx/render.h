/*
 * software renderer of the sgx535: walks a render's vdm stream, runs the guest's vertex and
 * fragment usse programs and draws into a linear bgra frame
 */
#ifndef HW_ARM_S5L8930_SGX_RENDER_H
#define HW_ARM_S5L8930_SGX_RENDER_H

#include "sgx-mem.h"

#define SGX_PIXEL_PDS_BASE 0x8c000000u
#define SGX_CODE_BASES 16

typedef struct SGXRenderJob {
    uint32_t vdm_start;                  /* device address of the vdm control stream */
    uint32_t code_base[SGX_CODE_BASES];  /* device addresses of the USE_CODE_BASE registers */
    uint32_t pbe[4];                     /* end of tile state: word 1 holds the frame size, word 3 the target */
    uint32_t threads;                    /* worker threads for the pixel stage, 0 picks the cpu count */
} SGXRenderJob;

typedef struct SGXFrame {
    uint32_t *pixels;  /* bgra, one word per pixel, row 0 first */
    uint32_t width;
    uint32_t height;
    uint32_t dirty_y0, dirty_y1;  /* rows the render touched, set by sgx_render_run (half open) */
} SGXFrame;

typedef struct SGXRenderStats {
    uint32_t draws;
    uint32_t prims;
    uint32_t pixels;
    uint32_t skipped_draws;  /* draws that were not drawn, with the reason in last_error */
    uint32_t errors;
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

/* draws the job into fb (which the caller fills with the initial tile contents); false when the
 * stream could not be walked to its end, stats say what was skipped */
bool sgx_render_run(const SGXRenderJob *job, const SGXMem *mem, SGXFrame *fb, SGXRenderStats *stats);

/* position of texel (x, y) in a twiddled w x h texture, in texels from its base */
size_t sgx_twiddle_index(uint32_t x, uint32_t y, uint32_t w, uint32_t h);

#endif
