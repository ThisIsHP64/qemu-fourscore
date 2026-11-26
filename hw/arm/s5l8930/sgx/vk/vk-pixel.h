/*
 * gpu pixel stage of the sgx535 renderer: owns the vulkan context, its pipelines and the frame buffers
 * that stay on the device between renders
 */
#ifndef HW_ARM_S5L8930_SGX_VK_PIXEL_H
#define HW_ARM_S5L8930_SGX_VK_PIXEL_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

typedef struct SGXVkPixel SGXVkPixel;

/* opens the device (see sgx_vk_new for device and cache_path) and builds the fixed pipelines */
SGXVkPixel *sgx_vk_pixel_new(const char *device, const char *cache_path, char *err, size_t errlen);
void sgx_vk_pixel_free(SGXVkPixel *px);
const char *sgx_vk_pixel_device(const SGXVkPixel *px);

/*
 * sends rows y0 to y1 of a frame through the gpu and back (upload, copy shader, download): proves the
 * buffers, the batch and the compiler on a device before the stage draws anything
 */
bool sgx_vk_pixel_roundtrip(SGXVkPixel *px, uint32_t *pixels, uint32_t width, uint32_t y0, uint32_t y1,
                            char *err, size_t errlen);

#endif
