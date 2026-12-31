/*
 * vulkan compute context of the sgx535 renderer's gpu back end
 *
 * one device, and for each lane (the context itself, and any sgx_vk_lane_new adds) a compute queue and one
 * command batch that is recorded lazily and submitted by sgx_vk_flush. every upload, dispatch and download goes through the batch in order with a full barrier
 * between commands, so a later upload never races an earlier dispatch (renders are synchronous: the guest
 * sees the result only once the batch has been flushed). glsl is compiled to spir-v at runtime with
 * libshaderc; compiled pipelines go through a vulkan pipeline cache that can persist in a file.
 */
#ifndef HW_ARM_S5L8930_SGX_VK_CONTEXT_H
#define HW_ARM_S5L8930_SGX_VK_CONTEXT_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <vulkan/vulkan.h>

#define SGX_VK_MAX_BINDINGS 8

typedef struct SGXVk SGXVk;

/* a device local storage buffer; the host reaches it only through sgx_vk_upload and sgx_vk_download */
typedef struct SGXVkBuffer {
    VkBuffer buf;
    VkDeviceMemory mem;
    VkDeviceSize size;
} SGXVkBuffer;

/* a compute pipeline whose bindings 0 to nbuffers-1 are storage buffers, with optional push constants */
typedef struct SGXVkPipeline {
    VkPipeline pipe;
    VkPipelineLayout layout;
    VkDescriptorSetLayout set_layout;
    uint32_t nbuffers;
    uint32_t push_size;
} SGXVkPipeline;

typedef struct SGXVkInfo {
    char name[VK_MAX_PHYSICAL_DEVICE_NAME_SIZE];
    bool cpu;            /* a software device (lavapipe) */
    bool float64;        /* shaderFloat64 */
    bool quad_compute;   /* subgroup quad operations in compute shaders */
    uint32_t subgroup;   /* subgroup size */
    bool preserve32;     /* signed zeros, infinities and nans kept in f32 maths on request */
    bool preserve64;
    bool ftz32;          /* f32 denormals flushed to zero on request */
    bool cache_control;  /* pipelines can be built on condition that the driver need not compile them */
} SGXVkInfo;

/*
 * opens a device: device NULL, "" or "auto" picks the first discrete gpu, then integrated, virtual and cpu
 * devices; "cpu" picks a software device; any other string picks the first device whose name contains it
 * (case insensitive). cache_path, when not NULL, holds the pipeline cache between runs. NULL with the reason
 * in err when no usable device opens
 */
SGXVk *sgx_vk_new(const char *device, const char *cache_path, char *err, size_t errlen);
/* waits for the device, writes the pipeline cache file and releases everything */
void sgx_vk_free(SGXVk *vk);
/*
 * a second lane on the same device, for a thread that works while another one uses vk: it has a batch, staging rings, and
 * where the device allows a queue of its own. it takes every call that records or flushes. pipelines are shared, but a
 * buffer belongs to the lane that first used it, and compiling goes through vk alone. free it before vk
 */
SGXVk *sgx_vk_lane_new(SGXVk *vk, char *err, size_t errlen);
void sgx_vk_lane_free(SGXVk *lane);
const SGXVkInfo *sgx_vk_info(const SGXVk *vk);

/* buffer storage is rounded up and never shrinks; reserving more than the current size drops the contents */
bool sgx_vk_buffer_reserve(SGXVk *vk, SGXVkBuffer *b, VkDeviceSize size, char *err, size_t errlen);
void sgx_vk_buffer_destroy(SGXVk *vk, SGXVkBuffer *b);

/* compiles glsl compute source to spir-v (*spv is malloc'd, nwords 32 bit words); name labels errors */
bool sgx_vk_compile(SGXVk *vk, const char *name, const char *glsl, uint32_t **spv, size_t *nwords, char *err,
                    size_t errlen);
/* the same; optimize false skips shaderc's spir-v optimiser, which is slow on large inlined shaders and
 * whose work the driver's own compiler repeats */
bool sgx_vk_compile_opt(SGXVk *vk, const char *name, const char *glsl, bool optimize, uint32_t **spv,
                        size_t *nwords, char *err, size_t errlen);
bool sgx_vk_pipeline_init(SGXVk *vk, SGXVkPipeline *p, const uint32_t *spv, size_t nwords, uint32_t nbuffers,
                          uint32_t push_size, char *err, size_t errlen);

typedef enum SGXVkCachedBuild {
    SGX_VK_PIPE_BUILT,          /* the driver had the compiled pipeline and built it */
    SGX_VK_PIPE_NEEDS_COMPILE,  /* building would compile, or the device cannot tell: nothing was built */
    SGX_VK_PIPE_FAILED,         /* the device refused the pipeline, the reason is in err */
} SGXVkCachedBuild;

/*
 * builds the pipeline only when the driver's caches already hold it, so the caller's thread never waits for
 * a driver compile, which takes seconds for a large shader whenever a driver update has emptied the caches
 */
SGXVkCachedBuild sgx_vk_pipeline_init_cached(SGXVk *vk, SGXVkPipeline *p, const uint32_t *spv, size_t nwords,
                                             uint32_t nbuffers, uint32_t push_size, char *err, size_t errlen);
void sgx_vk_pipeline_destroy(SGXVk *vk, SGXVkPipeline *p);

/*
 * batch commands, run in the order they are recorded. uploads copy data into a staging ring at once, so the
 * caller's memory can change right after the call; downloads land in dst only when sgx_vk_flush returns true
 */
bool sgx_vk_upload(SGXVk *vk, SGXVkBuffer *dst, VkDeviceSize off, const void *data, size_t len, char *err,
                   size_t errlen);
/* sgx_vk_upload whose bytes the caller writes to the returned memory before it records anything else; NULL on an error.
 * the memory may be uncached, so it must not be read */
void *sgx_vk_upload_map(SGXVk *vk, SGXVkBuffer *dst, VkDeviceSize off, size_t len, char *err, size_t errlen);
bool sgx_vk_fill(SGXVk *vk, SGXVkBuffer *dst, VkDeviceSize off, VkDeviceSize len, uint32_t value, char *err,
                 size_t errlen);
bool sgx_vk_dispatch(SGXVk *vk, const SGXVkPipeline *p, SGXVkBuffer *const *bufs, const void *push,
                     uint32_t gx, uint32_t gy, uint32_t gz, char *err, size_t errlen);
/* the next command touches nothing that the ones since the last barrier wrote, so it need not wait for them */
void sgx_vk_no_barrier(SGXVk *vk);
bool sgx_vk_download(SGXVk *vk, SGXVkBuffer *src, VkDeviceSize off, void *dst, size_t len, char *err,
                     size_t errlen);
/*
 * a download left in the readback ring: *at names it for sgx_vk_view once sgx_vk_flush returned true, which saves
 * the copy for data the caller may still decide to drop
 */
bool sgx_vk_download_view(SGXVk *vk, SGXVkBuffer *src, VkDeviceSize off, size_t len, size_t *at, char *err,
                          size_t errlen);
/* makes room for len bytes of downloads in the current batch (flushing or growing the ring now), so views
 * recorded next are not split across batches; count pieces each add up to 16 bytes of alignment */
bool sgx_vk_readback_room(SGXVk *vk, size_t len, size_t count, char *err, size_t errlen);
/* the bytes of a flushed download_view, valid until the next command is recorded */
const void *sgx_vk_view(const SGXVk *vk, size_t at);
/* submits the batch and waits for it; false (with err) when the device failed, the downloads are then void */
bool sgx_vk_flush(SGXVk *vk, char *err, size_t errlen);
/* microseconds spent so far copying through the staging rings and waiting for batches, both growing only */
void sgx_vk_times(const SGXVk *vk, uint64_t *copy_us, uint64_t *wait_us);

#endif
