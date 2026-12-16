/*
 * the render's 3d command block words the renderer needs (zls, msaa) and the zls buffer order, shared by
 * the device, the offline replay and the job decoder
 */
#include <pthread.h>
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

/*
 * the in tile offset of each pixel of a 32 x 16 tile, from sgx_zls_index, so whole buffers move with one
 * table lookup per pixel instead of the bit interleave
 */
static uint16_t zls_lut[SGX_ZLS_TILE_H * SGX_ZLS_TILE_W];
static pthread_once_t zls_lut_once = PTHREAD_ONCE_INIT;

static void zls_lut_init(void)
{
    for (uint32_t ty = 0; ty < SGX_ZLS_TILE_H; ty++) {
        for (uint32_t tx = 0; tx < SGX_ZLS_TILE_W; tx++) {
            zls_lut[ty * SGX_ZLS_TILE_W + tx] = (uint16_t)sgx_zls_index(tx, ty, SGX_ZLS_TILE_W);
        }
    }
}

/* walks every pixel of the padded buffer as (tiled index ti, x, y), tile by tile */
#define ZLS_FOR_EACH(width, height, body)                                                                   \
    do {                                                                                                     \
        uint32_t across_ = ((width) + SGX_ZLS_TILE_W - 1) / SGX_ZLS_TILE_W;                                  \
        uint32_t down_ = ((height) + SGX_ZLS_TILE_H - 1) / SGX_ZLS_TILE_H;                                   \
        pthread_once(&zls_lut_once, zls_lut_init);                                                           \
        for (uint32_t by_ = 0; by_ < down_; by_++) {                                                         \
            for (uint32_t bx_ = 0; bx_ < across_; bx_++) {                                                   \
                size_t base_ = ((size_t)by_ * across_ + bx_) * SGX_ZLS_TILE_W * SGX_ZLS_TILE_H;              \
                for (uint32_t ty_ = 0; ty_ < SGX_ZLS_TILE_H; ty_++) {                                        \
                    uint32_t y = by_ * SGX_ZLS_TILE_H + ty_;                                                 \
                    const uint16_t *row_ = &zls_lut[ty_ * SGX_ZLS_TILE_W];                                   \
                    for (uint32_t tx_ = 0; tx_ < SGX_ZLS_TILE_W; tx_++) {                                    \
                        uint32_t x = bx_ * SGX_ZLS_TILE_W + tx_;                                             \
                        size_t ti = base_ + row_[tx_];                                                       \
                        body;                                                                                \
                    }                                                                                        \
                }                                                                                            \
            }                                                                                                \
        }                                                                                                    \
    } while (0)

void sgx_zls_untile_f32(const float *tiled, float *linear, uint32_t width, uint32_t height)
{
    ZLS_FOR_EACH(width, height, if (x < width && y < height) { linear[(size_t)y * width + x] = tiled[ti]; });
}

void sgx_zls_tile_f32(const float *linear, float *tiled, uint32_t width, uint32_t height, float pad)
{
    ZLS_FOR_EACH(width, height, tiled[ti] = x < width && y < height ? linear[(size_t)y * width + x] : pad);
}

void sgx_zls_untile_u8(const uint8_t *tiled, uint8_t *linear, uint32_t width, uint32_t height)
{
    ZLS_FOR_EACH(width, height, if (x < width && y < height) { linear[(size_t)y * width + x] = tiled[ti]; });
}

void sgx_zls_tile_u8(const uint8_t *linear, uint8_t *tiled, uint32_t width, uint32_t height, uint8_t pad)
{
    ZLS_FOR_EACH(width, height, tiled[ti] = x < width && y < height ? linear[(size_t)y * width + x] : pad);
}
