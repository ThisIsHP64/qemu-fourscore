/*
 * gpu pixel stage of the sgx535 renderer: draws a render's primitives with the vulkan pipelines of vk-pixel.h,
 * draw by draw in submission order, and leaves a draw the gpu cannot take to the cpu
 */
#ifndef HW_ARM_S5L8930_SGX_VK_STAGE_H
#define HW_ARM_S5L8930_SGX_VK_STAGE_H

#include <stdint.h>

struct Renderer;

/*
 * the pixel stage of rows y0 to y1 (whole bands, covering every draw's clip) on r->job->gpu. the frame,
 * depth, stencil and visible bits end in the renderer's buffers as the cpu stage leaves them; a fragment
 * program that fails on the gpu makes the whole stage run again on the cpu, which reports the error
 */
void sgx_vk_stage_run(struct Renderer *r, uint32_t y0, uint32_t y1);

#endif
