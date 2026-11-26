/*
 * the render's 3d command block words the renderer needs (zls, msaa) and the zls buffer order, shared by
 * the device, the offline replay and the job decoder
 */
#include "render.h"

static float word_float(uint32_t v)
{
    union { uint32_t u; float f; } c = { .u = v };

    return c.f;
}

void sgx_job_read_cmd(const SGXMem *mem, uint32_t cmd, SGXRenderJob *job)
{
    uint32_t base, ctl, depth, stencil, bg;

    uint32_t msaa;

    job->zls = (SGXZls){ .bg_depth = 1.0f };
    job->scale = 1;
    /* a 4x render keeps its pixel sized viewport and region clips; the samples are a frame twice the size */
    if (cmd && sgx_mem_read32(mem, cmd + SGX_CMD_MSAA, &msaa) && (msaa & 1)) {
        job->scale = 2;
    }
    if (!cmd || !sgx_mem_read32(mem, cmd + SGX_CMD_ZLS_BASE, &base) ||
        !sgx_mem_read32(mem, cmd + SGX_CMD_ZLS_CTL, &ctl) || !sgx_mem_read32(mem, cmd + SGX_CMD_ZLS_DEPTH, &depth) ||
        !sgx_mem_read32(mem, cmd + SGX_CMD_ZLS_STENCIL, &stencil) || !sgx_mem_read32(mem, cmd + SGX_CMD_BG_DEPTH, &bg)) {
        return;
    }
    /* a depth outside [0, 1] (or a nan) is not a depth the isp could have been cleared to */
    if (word_float(bg) >= 0.0f && word_float(bg) <= 1.0f) {
        job->zls.bg_depth = word_float(bg);
    }
    if (!ctl || !base) {
        return;
    }
    job->zls.ctl = ctl;
    job->zls.depth = (base & 0xfff00000u) + depth;
    /* b31 marks the stencil words as present */
    job->zls.stencil = stencil >> 31 ? (base & 0xfff00000u) + (stencil & 0x7fffffffu) : 0;
}

uint32_t sgx_zls_index(uint32_t x, uint32_t y, uint32_t width)
{
    uint32_t tiles_across = (width + 31) / 32, tx = x & 31, ty = y & 15, in = 0;

    for (uint32_t b = 0; b < 4; b++) {
        in |= (ty >> b & 1) << (2 * b) | (tx >> b & 1) << (2 * b + 1);
    }
    in |= (tx >> 4 & 1) << 8;
    return ((y / 16) * tiles_across + x / 32) * 512 + in;
}
