/*
 * vulkan compute context of the sgx535 renderer's gpu back end, see vk-context.h
 */
#include <pthread.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>
#include <time.h>
#include <shaderc/shaderc.h>
#include <spirv-tools/libspirv.h>
#include "vk-context.h"

#define STAGING_MIN (4u << 20)
#define STAGING_ALIGN 16u
#define BUFFER_ALIGN 256u

typedef struct Staging {
    VkBuffer buf;
    VkDeviceMemory mem;
    uint8_t *map;
    VkDeviceSize size, used;
} Staging;

typedef struct Download {
    void *dst;
    VkDeviceSize off;
    size_t len;
} Download;

struct SGXVk {
    VkInstance instance;
    VkPhysicalDevice phys;
    VkDevice dev;
    VkQueue queue;
    uint32_t queue_family;
    /* the queue of a second lane, which may be the first one's: the lock keeps submissions to it apart */
    VkQueue lane_queue;
    uint32_t lane_family;
    pthread_mutex_t submit;
    SGXVk *owner;        /* the context a lane shares its device with, itself for the one that opened it */
    VkPhysicalDeviceMemoryProperties memprops;
    VkCommandPool pool;
    VkCommandBuffer cmd;
    VkFence fence;
    VkPipelineCache cache;
    char *cache_path;
    PFN_vkCmdPushDescriptorSetKHR push_descriptor;
    shaderc_compiler_t compiler;
    SGXVkInfo info;
    bool recording;      /* the batch has been begun */
    bool barrier;        /* a command was recorded since the last barrier */
    Staging up, down;
    Download *downloads;
    size_t ndownloads, cap_downloads;
    uint64_t copy_us, wait_us;
};

static uint64_t now_us(void)
{
    struct timespec ts;

    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000000u + (uint64_t)ts.tv_nsec / 1000u;
}

void sgx_vk_times(const SGXVk *vk, uint64_t *copy_us, uint64_t *wait_us)
{
    *copy_us = vk->copy_us;
    *wait_us = vk->wait_us;
}

static bool fail(char *err, size_t errlen, const char *fmt, ...) __attribute__((format(printf, 3, 4)));

static bool fail(char *err, size_t errlen, const char *fmt, ...)
{
    va_list ap;

    if (err && errlen) {
        va_start(ap, fmt);
        vsnprintf(err, errlen, fmt, ap);
        va_end(ap);
    }
    return false;
}

const SGXVkInfo *sgx_vk_info(const SGXVk *vk)
{
    return &vk->info;
}

/* the first memory type the mask allows with all of want, or failing that all of need; UINT32_MAX for none */
static uint32_t memory_type(const SGXVk *vk, uint32_t mask, VkMemoryPropertyFlags want, VkMemoryPropertyFlags need)
{
    for (int pass = 0; pass < 2; pass++) {
        VkMemoryPropertyFlags f = pass ? need : want;

        for (uint32_t i = 0; i < vk->memprops.memoryTypeCount; i++) {
            if ((mask & (1u << i)) && (vk->memprops.memoryTypes[i].propertyFlags & f) == f) {
                return i;
            }
        }
    }
    return UINT32_MAX;
}

static bool make_buffer(SGXVk *vk, VkDeviceSize size, VkBufferUsageFlags usage, VkMemoryPropertyFlags want,
                        VkMemoryPropertyFlags need, VkBuffer *buf, VkDeviceMemory *mem, char *err, size_t errlen)
{
    VkBufferCreateInfo bci = {
        .sType = VK_STRUCTURE_TYPE_BUFFER_CREATE_INFO,
        .size = size,
        .usage = usage,
        .sharingMode = VK_SHARING_MODE_EXCLUSIVE,
    };
    VkMemoryRequirements req;
    VkResult res;
    uint32_t type;

    *buf = VK_NULL_HANDLE;
    *mem = VK_NULL_HANDLE;
    res = vkCreateBuffer(vk->dev, &bci, NULL, buf);
    if (res != VK_SUCCESS) {
        return fail(err, errlen, "vkCreateBuffer of %llu bytes: %d", (unsigned long long)size, res);
    }
    vkGetBufferMemoryRequirements(vk->dev, *buf, &req);
    type = memory_type(vk, req.memoryTypeBits, want, need);
    if (type == UINT32_MAX) {
        vkDestroyBuffer(vk->dev, *buf, NULL);
        *buf = VK_NULL_HANDLE;
        return fail(err, errlen, "no memory type for a %llu byte buffer", (unsigned long long)size);
    }
    VkMemoryAllocateInfo mai = {
        .sType = VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO,
        .allocationSize = req.size,
        .memoryTypeIndex = type,
    };
    res = vkAllocateMemory(vk->dev, &mai, NULL, mem);
    if (res == VK_SUCCESS) {
        res = vkBindBufferMemory(vk->dev, *buf, *mem, 0);
    }
    if (res != VK_SUCCESS) {
        vkDestroyBuffer(vk->dev, *buf, NULL);
        vkFreeMemory(vk->dev, *mem, NULL);
        *buf = VK_NULL_HANDLE;
        *mem = VK_NULL_HANDLE;
        return fail(err, errlen, "allocating %llu bytes of gpu memory: %d", (unsigned long long)req.size, res);
    }
    return true;
}

static void staging_destroy(SGXVk *vk, Staging *s)
{
    if (s->map) {
        vkUnmapMemory(vk->dev, s->mem);
    }
    vkDestroyBuffer(vk->dev, s->buf, NULL);
    vkFreeMemory(vk->dev, s->mem, NULL);
    memset(s, 0, sizeof(*s));
}

static bool staging_init(SGXVk *vk, Staging *s, VkDeviceSize size, bool readback, char *err, size_t errlen)
{
    VkMemoryPropertyFlags need = VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT | VK_MEMORY_PROPERTY_HOST_COHERENT_BIT;
    /* reads from uncached memory crawl, so the download ring prefers cached memory */
    VkMemoryPropertyFlags want = need | (readback ? VK_MEMORY_PROPERTY_HOST_CACHED_BIT : 0);
    void *map;

    memset(s, 0, sizeof(*s));
    if (!make_buffer(vk, size, readback ? VK_BUFFER_USAGE_TRANSFER_DST_BIT : VK_BUFFER_USAGE_TRANSFER_SRC_BIT,
                     want, need, &s->buf, &s->mem, err, errlen)) {
        return false;
    }
    if (vkMapMemory(vk->dev, s->mem, 0, VK_WHOLE_SIZE, 0, &map) != VK_SUCCESS) {
        staging_destroy(vk, s);
        return fail(err, errlen, "cannot map a staging buffer");
    }
    s->map = map;
    s->size = size;
    return true;
}

/* room for len more bytes in a ring: a full ring flushes the batch first, a too small one is replaced */
static bool staging_room(SGXVk *vk, Staging *s, bool readback, size_t len, VkDeviceSize *off, char *err,
                         size_t errlen)
{
    VkDeviceSize at = (s->used + STAGING_ALIGN - 1) & ~(VkDeviceSize)(STAGING_ALIGN - 1);

    if (at + len > s->size) {
        if (vk->recording && !sgx_vk_flush(vk, err, errlen)) {
            return false;
        }
        at = 0;
        if (len > s->size) {
            VkDeviceSize size = s->size * 2 > len ? s->size * 2 : len;

            staging_destroy(vk, s);
            if (!staging_init(vk, s, size, readback, err, errlen)) {
                return false;
            }
        }
    }
    *off = at;
    s->used = at + len;
    return true;
}

static bool begin(SGXVk *vk, char *err, size_t errlen)
{
    VkCommandBufferBeginInfo bi = {
        .sType = VK_STRUCTURE_TYPE_COMMAND_BUFFER_BEGIN_INFO,
        .flags = VK_COMMAND_BUFFER_USAGE_ONE_TIME_SUBMIT_BIT,
    };

    if (vk->recording) {
        /* every command may read what the previous one wrote */
        if (vk->barrier) {
            VkMemoryBarrier mb = {
                .sType = VK_STRUCTURE_TYPE_MEMORY_BARRIER,
                .srcAccessMask = VK_ACCESS_MEMORY_WRITE_BIT,
                .dstAccessMask = VK_ACCESS_MEMORY_READ_BIT | VK_ACCESS_MEMORY_WRITE_BIT,
            };

            vkCmdPipelineBarrier(vk->cmd, VK_PIPELINE_STAGE_ALL_COMMANDS_BIT, VK_PIPELINE_STAGE_ALL_COMMANDS_BIT,
                                 0, 1, &mb, 0, NULL, 0, NULL);
        }
        vk->barrier = true;
        return true;
    }
    if (vkResetCommandBuffer(vk->cmd, 0) != VK_SUCCESS || vkBeginCommandBuffer(vk->cmd, &bi) != VK_SUCCESS) {
        return fail(err, errlen, "cannot begin a command buffer");
    }
    vk->recording = true;
    vk->barrier = true;
    return true;
}

void sgx_vk_no_barrier(SGXVk *vk)
{
    vk->barrier = false;
}

bool sgx_vk_buffer_reserve(SGXVk *vk, SGXVkBuffer *b, VkDeviceSize size, char *err, size_t errlen)
{
    if (b->buf && b->size >= size) {
        return true;
    }
    /* a recorded command may still use the old buffer */
    if (b->buf && vk->recording && !sgx_vk_flush(vk, err, errlen)) {
        return false;
    }
    sgx_vk_buffer_destroy(vk, b);
    size = (size + BUFFER_ALIGN - 1) & ~(VkDeviceSize)(BUFFER_ALIGN - 1);
    if (size == 0) {
        size = BUFFER_ALIGN;
    }
    if (!make_buffer(vk, size, VK_BUFFER_USAGE_STORAGE_BUFFER_BIT | VK_BUFFER_USAGE_TRANSFER_SRC_BIT |
                     VK_BUFFER_USAGE_TRANSFER_DST_BIT, VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT, 0, &b->buf, &b->mem,
                     err, errlen)) {
        return false;
    }
    b->size = size;
    return true;
}

void sgx_vk_buffer_destroy(SGXVk *vk, SGXVkBuffer *b)
{
    if (b->buf) {
        vkDestroyBuffer(vk->dev, b->buf, NULL);
        vkFreeMemory(vk->dev, b->mem, NULL);
    }
    memset(b, 0, sizeof(*b));
}

void *sgx_vk_upload_map(SGXVk *vk, SGXVkBuffer *dst, VkDeviceSize off, size_t len, char *err, size_t errlen)
{
    VkDeviceSize at;

    if (off + len > dst->size) {
        fail(err, errlen, "upload of %zu bytes at %llu past a %llu byte buffer", len, (unsigned long long)off,
             (unsigned long long)dst->size);
        return NULL;
    }
    if (!staging_room(vk, &vk->up, false, len, &at, err, errlen) || !begin(vk, err, errlen)) {
        return NULL;
    }
    VkBufferCopy copy = { .srcOffset = at, .dstOffset = off, .size = len };
    vkCmdCopyBuffer(vk->cmd, vk->up.buf, dst->buf, 1, &copy);
    return vk->up.map + at;
}

bool sgx_vk_upload(SGXVk *vk, SGXVkBuffer *dst, VkDeviceSize off, const void *data, size_t len, char *err,
                   size_t errlen)
{
    void *to;
    uint64_t t0;

    if (len == 0) {
        return true;
    }
    to = sgx_vk_upload_map(vk, dst, off, len, err, errlen);
    if (!to) {
        return false;
    }
    t0 = now_us();
    memcpy(to, data, len);
    vk->copy_us += now_us() - t0;
    return true;
}

bool sgx_vk_fill(SGXVk *vk, SGXVkBuffer *dst, VkDeviceSize off, VkDeviceSize len, uint32_t value, char *err,
                 size_t errlen)
{
    if (len == 0) {
        return true;
    }
    if ((off | len) & 3 || off + len > dst->size) {
        return fail(err, errlen, "fill of %llu bytes at %llu: unaligned or past the buffer",
                    (unsigned long long)len, (unsigned long long)off);
    }
    if (!begin(vk, err, errlen)) {
        return false;
    }
    vkCmdFillBuffer(vk->cmd, dst->buf, off, len, value);
    return true;
}

bool sgx_vk_dispatch(SGXVk *vk, const SGXVkPipeline *p, SGXVkBuffer *const *bufs, const void *push,
                     uint32_t gx, uint32_t gy, uint32_t gz, char *err, size_t errlen)
{
    VkDescriptorBufferInfo info[SGX_VK_MAX_BINDINGS];
    VkWriteDescriptorSet writes[SGX_VK_MAX_BINDINGS];

    if (gx == 0 || gy == 0 || gz == 0) {
        return true;
    }
    if (!begin(vk, err, errlen)) {
        return false;
    }
    for (uint32_t i = 0; i < p->nbuffers; i++) {
        info[i] = (VkDescriptorBufferInfo){ .buffer = bufs[i]->buf, .offset = 0, .range = VK_WHOLE_SIZE };
        writes[i] = (VkWriteDescriptorSet){
            .sType = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET,
            .dstBinding = i,
            .descriptorCount = 1,
            .descriptorType = VK_DESCRIPTOR_TYPE_STORAGE_BUFFER,
            .pBufferInfo = &info[i],
        };
    }
    vkCmdBindPipeline(vk->cmd, VK_PIPELINE_BIND_POINT_COMPUTE, p->pipe);
    if (p->nbuffers) {
        vk->push_descriptor(vk->cmd, VK_PIPELINE_BIND_POINT_COMPUTE, p->layout, 0, p->nbuffers, writes);
    }
    if (p->push_size) {
        vkCmdPushConstants(vk->cmd, p->layout, VK_SHADER_STAGE_COMPUTE_BIT, 0, p->push_size, push);
    }
    vkCmdDispatch(vk->cmd, gx, gy, gz);
    return true;
}

/* records a copy of src into the readback ring; dst NULL leaves it there for sgx_vk_view */
static bool download(SGXVk *vk, SGXVkBuffer *src, VkDeviceSize off, void *dst, size_t len, VkDeviceSize *out,
                     char *err, size_t errlen)
{
    VkDeviceSize at;

    if (off + len > src->size) {
        return fail(err, errlen, "download of %zu bytes at %llu past a %llu byte buffer", len,
                    (unsigned long long)off, (unsigned long long)src->size);
    }
    if (vk->ndownloads == vk->cap_downloads) {
        size_t cap = vk->cap_downloads ? vk->cap_downloads * 2 : 16;
        Download *d = realloc(vk->downloads, cap * sizeof(*d));

        if (!d) {
            return fail(err, errlen, "out of memory");
        }
        vk->downloads = d;
        vk->cap_downloads = cap;
    }
    if (!staging_room(vk, &vk->down, true, len, &at, err, errlen) || !begin(vk, err, errlen)) {
        return false;
    }
    VkBufferCopy copy = { .srcOffset = off, .dstOffset = at, .size = len };
    vkCmdCopyBuffer(vk->cmd, src->buf, vk->down.buf, 1, &copy);
    if (dst) {
        vk->downloads[vk->ndownloads++] = (Download){ .dst = dst, .off = at, .len = len };
    }
    *out = at;
    return true;
}

bool sgx_vk_download(SGXVk *vk, SGXVkBuffer *src, VkDeviceSize off, void *dst, size_t len, char *err,
                     size_t errlen)
{
    VkDeviceSize at;

    return len == 0 || download(vk, src, off, dst, len, &at, err, errlen);
}

bool sgx_vk_download_view(SGXVk *vk, SGXVkBuffer *src, VkDeviceSize off, size_t len, size_t *at, char *err,
                          size_t errlen)
{
    VkDeviceSize where = 0;
    bool ok = len == 0 || download(vk, src, off, NULL, len, &where, err, errlen);

    *at = (size_t)where;
    return ok;
}

bool sgx_vk_readback_room(SGXVk *vk, size_t len, size_t count, char *err, size_t errlen)
{
    VkDeviceSize at;

    if (!staging_room(vk, &vk->down, true, len + count * STAGING_ALIGN, &at, err, errlen)) {
        return false;
    }
    vk->down.used = at;
    return true;
}

const void *sgx_vk_view(const SGXVk *vk, size_t at)
{
    return vk->down.map + at;
}

bool sgx_vk_flush(SGXVk *vk, char *err, size_t errlen)
{
    VkSubmitInfo si = {
        .sType = VK_STRUCTURE_TYPE_SUBMIT_INFO,
        .commandBufferCount = 1,
        .pCommandBuffers = &vk->cmd,
    };
    VkResult res;
    bool ok = true;
    uint64_t t0;

    if (!vk->recording) {
        return true;
    }
    vk->recording = false;
    vk->up.used = 0;
    vk->down.used = 0;
    res = vkEndCommandBuffer(vk->cmd);
    t0 = now_us();
    if (res == VK_SUCCESS) {
        res = vkResetFences(vk->dev, 1, &vk->fence);
    }
    if (res == VK_SUCCESS) {
        pthread_mutex_lock(&vk->owner->submit);
        res = vkQueueSubmit(vk->queue, 1, &si, vk->fence);
        pthread_mutex_unlock(&vk->owner->submit);
    }
    if (res == VK_SUCCESS) {
        res = vkWaitForFences(vk->dev, 1, &vk->fence, VK_TRUE, UINT64_MAX);
    }
    vk->wait_us += now_us() - t0;
    t0 = now_us();
    if (res != VK_SUCCESS) {
        ok = fail(err, errlen, "gpu batch failed: %d", res);
    } else {
        for (size_t i = 0; i < vk->ndownloads; i++) {
            memcpy(vk->downloads[i].dst, vk->down.map + vk->downloads[i].off, vk->downloads[i].len);
        }
    }
    vk->copy_us += now_us() - t0;
    vk->ndownloads = 0;
    return ok;
}

/* spir-v float controls: capabilities and execution modes of the same number */
#define SPV_OP_CAPABILITY 17u
#define SPV_OP_ENTRY_POINT 15u
#define SPV_OP_EXECUTION_MODE 16u
#define SPV_DENORM_FLUSH_TO_ZERO 4460u
#define SPV_SIGNED_ZERO_INF_NAN_PRESERVE 4461u

/*
 * asks the driver to keep signed zeros, infinities and nans and (when it can) to flush f32 denormals, the way
 * the c interpreter computes on the host: by default gpu compilers may fold x == y ? x : y to y, drop a -0, and
 * keep or flush denormal intermediates as they like. the alu reads and writes denormals as zero, and drivers
 * do not reliably keep them even when asked (radv on mesa 26.2.4), so both sides flush. glsl has no way to say
 * so, hence the patch: a capability after the header and an execution mode right after the entry point, per
 * float width the device supports
 */
static uint32_t *add_float_controls(const SGXVk *vk, const uint32_t *in, size_t n, size_t *out_n)
{
    uint32_t modes[3][2];
    uint32_t nmodes = 0, entry = 0;
    uint32_t *out;
    size_t at = 0;

    if (vk->info.preserve32) {
        modes[nmodes][0] = SPV_SIGNED_ZERO_INF_NAN_PRESERVE;
        modes[nmodes++][1] = 32;
    }
    if (vk->info.preserve64) {
        modes[nmodes][0] = SPV_SIGNED_ZERO_INF_NAN_PRESERVE;
        modes[nmodes++][1] = 64;
    }
    if (vk->info.ftz32) {
        modes[nmodes][0] = SPV_DENORM_FLUSH_TO_ZERO;
        modes[nmodes++][1] = 32;
    }
    out = malloc((n + 2 * nmodes + 4 * nmodes) * sizeof(uint32_t));
    if (!out || n < 5) {
        free(out);
        return NULL;
    }
    memcpy(out, in, 5 * sizeof(uint32_t));
    at = 5;
    for (uint32_t i = 0; i < nmodes; i++) {
        bool seen = false;

        for (uint32_t j = 0; j < i; j++) {
            seen |= modes[j][0] == modes[i][0];
        }
        if (!seen) {
            out[at++] = 2u << 16 | SPV_OP_CAPABILITY;
            out[at++] = modes[i][0] + 5;  /* the capability numbers follow the modes by five */
        }
    }
    for (size_t i = 5; i < n;) {
        uint32_t len = in[i] >> 16, op = in[i] & 0xffff;

        if (len == 0 || i + len > n) {
            free(out);
            return NULL;
        }
        memcpy(out + at, in + i, len * sizeof(uint32_t));
        at += len;
        if (op == SPV_OP_ENTRY_POINT && len >= 3 && !entry) {
            entry = in[i + 2];
            for (uint32_t k = 0; k < nmodes; k++) {
                out[at++] = 4u << 16 | SPV_OP_EXECUTION_MODE;
                out[at++] = entry;
                out[at++] = modes[k][0];
                out[at++] = modes[k][1];
            }
        }
        i += len;
    }
    *out_n = at;
    return out;
}

bool sgx_vk_compile(SGXVk *vk, const char *name, const char *glsl, uint32_t **spv, size_t *nwords, char *err,
                    size_t errlen)
{
    return sgx_vk_compile_opt(vk, name, glsl, true, spv, nwords, err, errlen);
}

/*
 * without shaderc's optimiser the module still holds every function of the glsl library, which the driver
 * then has to read; dead function elimination alone drops them in a few milliseconds (libshaderc carries
 * spirv-tools and exports its c api). on failure the module stays as it was
 */
static void drop_dead_functions(uint32_t **spv, size_t *nwords)
{
    spv_optimizer_t *opt = spvOptimizerCreate(SPV_ENV_VULKAN_1_2);
    spv_optimizer_options options = spvOptimizerOptionsCreate();
    spv_binary out = NULL;

    if (!opt || !options) {
        spvOptimizerDestroy(opt);
        spvOptimizerOptionsDestroy(options);
        return;
    }
    /* the module comes straight from glslang, so the validator's minutes on a large module buy nothing */
    spvOptimizerOptionsSetRunValidator(options, false);
    if (spvOptimizerRegisterPassFromFlag(opt, "--eliminate-dead-functions") &&
        spvOptimizerRun(opt, *spv, *nwords, &out, options) == SPV_SUCCESS && out) {
        uint32_t *copy = malloc(out->wordCount * sizeof(uint32_t));

        if (copy) {
            memcpy(copy, out->code, out->wordCount * sizeof(uint32_t));
            free(*spv);
            *spv = copy;
            *nwords = out->wordCount;
        }
    }
    spvBinaryDestroy(out);
    spvOptimizerOptionsDestroy(options);
    spvOptimizerDestroy(opt);
}

bool sgx_vk_compile_opt(SGXVk *vk, const char *name, const char *glsl, bool optimize, uint32_t **spv,
                        size_t *nwords, char *err, size_t errlen)
{
    shaderc_compile_options_t opts = shaderc_compile_options_initialize();
    shaderc_compilation_result_t res;
    bool ok = false;

    *spv = NULL;
    *nwords = 0;
    if (!opts) {
        return fail(err, errlen, "shaderc options unavailable");
    }
    shaderc_compile_options_set_source_language(opts, shaderc_source_language_glsl);
    shaderc_compile_options_set_target_env(opts, shaderc_target_env_vulkan, shaderc_env_version_vulkan_1_2);
    shaderc_compile_options_set_optimization_level(opts, optimize ? shaderc_optimization_level_performance
                                                                  : shaderc_optimization_level_zero);
    res = shaderc_compile_into_spv(vk->compiler, glsl, strlen(glsl), shaderc_compute_shader, name, "main", opts);
    if (!res) {
        fail(err, errlen, "%s: shaderc failed", name);
    } else if (shaderc_result_get_compilation_status(res) != shaderc_compilation_status_success) {
        fail(err, errlen, "%s: %s", name, shaderc_result_get_error_message(res));
    } else {
        size_t len = shaderc_result_get_length(res);

        *spv = add_float_controls(vk, (const uint32_t *)shaderc_result_get_bytes(res), len / 4, nwords);
        if (!*spv) {
            fail(err, errlen, "%s: out of memory or malformed spir-v", name);
        } else {
            if (!optimize) {
                drop_dead_functions(spv, nwords);
            }
            ok = true;
        }
    }
    shaderc_result_release(res);
    shaderc_compile_options_release(opts);
    return ok;
}

/* VK_PIPELINE_COMPILE_REQUIRED leaves err empty and nothing built; any other failure says why in err */
static VkResult pipeline_create(SGXVk *vk, SGXVkPipeline *p, const uint32_t *spv, size_t nwords, uint32_t nbuffers,
                                uint32_t push_size, VkPipelineCreateFlags flags, char *err, size_t errlen)
{
    VkDescriptorSetLayoutBinding bind[SGX_VK_MAX_BINDINGS];
    VkShaderModule module = VK_NULL_HANDLE;
    VkResult res;

    memset(p, 0, sizeof(*p));
    if (nbuffers > SGX_VK_MAX_BINDINGS) {
        fail(err, errlen, "%u bindings is more than %u", nbuffers, SGX_VK_MAX_BINDINGS);
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    for (uint32_t i = 0; i < nbuffers; i++) {
        bind[i] = (VkDescriptorSetLayoutBinding){
            .binding = i,
            .descriptorType = VK_DESCRIPTOR_TYPE_STORAGE_BUFFER,
            .descriptorCount = 1,
            .stageFlags = VK_SHADER_STAGE_COMPUTE_BIT,
        };
    }
    VkDescriptorSetLayoutCreateInfo dl = {
        .sType = VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO,
        .flags = VK_DESCRIPTOR_SET_LAYOUT_CREATE_PUSH_DESCRIPTOR_BIT_KHR,
        .bindingCount = nbuffers,
        .pBindings = bind,
    };
    VkPushConstantRange range = { .stageFlags = VK_SHADER_STAGE_COMPUTE_BIT, .size = push_size };
    VkPipelineLayoutCreateInfo pl = {
        .sType = VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO,
        .setLayoutCount = 1,
        .pushConstantRangeCount = push_size ? 1 : 0,
        .pPushConstantRanges = &range,
    };
    VkShaderModuleCreateInfo mi = {
        .sType = VK_STRUCTURE_TYPE_SHADER_MODULE_CREATE_INFO,
        .codeSize = nwords * 4,
        .pCode = spv,
    };

    res = vkCreateDescriptorSetLayout(vk->dev, &dl, NULL, &p->set_layout);
    if (res == VK_SUCCESS) {
        pl.pSetLayouts = &p->set_layout;
        res = vkCreatePipelineLayout(vk->dev, &pl, NULL, &p->layout);
    }
    if (res == VK_SUCCESS) {
        res = vkCreateShaderModule(vk->dev, &mi, NULL, &module);
    }
    if (res == VK_SUCCESS) {
        VkComputePipelineCreateInfo ci = {
            .sType = VK_STRUCTURE_TYPE_COMPUTE_PIPELINE_CREATE_INFO,
            .flags = flags,
            .stage = {
                .sType = VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO,
                .stage = VK_SHADER_STAGE_COMPUTE_BIT,
                .module = module,
                .pName = "main",
            },
            .layout = p->layout,
        };

        res = vkCreateComputePipelines(vk->dev, vk->cache, 1, &ci, NULL, &p->pipe);
        vkDestroyShaderModule(vk->dev, module, NULL);
    }
    if (res != VK_SUCCESS) {
        sgx_vk_pipeline_destroy(vk, p);
        if (res != VK_PIPELINE_COMPILE_REQUIRED) {
            fail(err, errlen, "creating a compute pipeline: %d", res);
        }
        return res;
    }
    p->nbuffers = nbuffers;
    p->push_size = push_size;
    return VK_SUCCESS;
}

bool sgx_vk_pipeline_init(SGXVk *vk, SGXVkPipeline *p, const uint32_t *spv, size_t nwords, uint32_t nbuffers,
                          uint32_t push_size, char *err, size_t errlen)
{
    return pipeline_create(vk, p, spv, nwords, nbuffers, push_size, 0, err, errlen) == VK_SUCCESS;
}

SGXVkCachedBuild sgx_vk_pipeline_init_cached(SGXVk *vk, SGXVkPipeline *p, const uint32_t *spv, size_t nwords,
                                             uint32_t nbuffers, uint32_t push_size, char *err, size_t errlen)
{
    VkResult res;

    /* without the device's word that it will not compile, only a compile thread may build the pipeline */
    if (!vk->info.cache_control) {
        memset(p, 0, sizeof(*p));
        return SGX_VK_PIPE_NEEDS_COMPILE;
    }
    res = pipeline_create(vk, p, spv, nwords, nbuffers, push_size,
                          VK_PIPELINE_CREATE_FAIL_ON_PIPELINE_COMPILE_REQUIRED_BIT, err, errlen);
    if (res == VK_SUCCESS) {
        return SGX_VK_PIPE_BUILT;
    }
    return res == VK_PIPELINE_COMPILE_REQUIRED ? SGX_VK_PIPE_NEEDS_COMPILE : SGX_VK_PIPE_FAILED;
}

void sgx_vk_pipeline_destroy(SGXVk *vk, SGXVkPipeline *p)
{
    vkDestroyPipeline(vk->dev, p->pipe, NULL);
    vkDestroyPipelineLayout(vk->dev, p->layout, NULL);
    vkDestroyDescriptorSetLayout(vk->dev, p->set_layout, NULL);
    memset(p, 0, sizeof(*p));
}

/* rank of a device type for "auto": lower is better */
static int type_rank(VkPhysicalDeviceType t)
{
    switch (t) {
    case VK_PHYSICAL_DEVICE_TYPE_DISCRETE_GPU:
        return 0;
    case VK_PHYSICAL_DEVICE_TYPE_INTEGRATED_GPU:
        return 1;
    case VK_PHYSICAL_DEVICE_TYPE_VIRTUAL_GPU:
        return 2;
    case VK_PHYSICAL_DEVICE_TYPE_CPU:
        return 3;
    default:
        return 4;
    }
}

static bool has_extension(VkPhysicalDevice pd, const char *name)
{
    uint32_t n = 0;
    VkExtensionProperties *ext;
    bool found = false;

    if (vkEnumerateDeviceExtensionProperties(pd, NULL, &n, NULL) != VK_SUCCESS) {
        return false;
    }
    ext = calloc(n ? n : 1, sizeof(*ext));
    if (!ext) {
        return false;
    }
    if (vkEnumerateDeviceExtensionProperties(pd, NULL, &n, ext) == VK_SUCCESS) {
        for (uint32_t i = 0; i < n && !found; i++) {
            found = strcmp(ext[i].extensionName, name) == 0;
        }
    }
    free(ext);
    return found;
}

static uint32_t compute_family(VkPhysicalDevice pd)
{
    uint32_t n = 0, best = UINT32_MAX;
    VkQueueFamilyProperties *q;

    vkGetPhysicalDeviceQueueFamilyProperties(pd, &n, NULL);
    q = calloc(n ? n : 1, sizeof(*q));
    if (!q) {
        return UINT32_MAX;
    }
    vkGetPhysicalDeviceQueueFamilyProperties(pd, &n, q);
    for (uint32_t i = 0; i < n; i++) {
        if (q[i].queueFlags & VK_QUEUE_COMPUTE_BIT) {
            /* a graphics queue runs compute too, and on radv it is the one that is never busy with others */
            if (best == UINT32_MAX || (q[i].queueFlags & VK_QUEUE_GRAPHICS_BIT)) {
                best = i;
                if (q[i].queueFlags & VK_QUEUE_GRAPHICS_BIT) {
                    break;
                }
            }
        }
    }
    free(q);
    return best;
}

/*
 * the family of the second lane's queue: one that only computes, so its batches run beside the first lane's instead of
 * behind them, else another queue of the first family, else the first queue itself (*count is then 1)
 */
static uint32_t lane_family(VkPhysicalDevice pd, uint32_t first, uint32_t *count)
{
    uint32_t n = 0, best = first;
    VkQueueFamilyProperties *q;

    *count = 1;
    vkGetPhysicalDeviceQueueFamilyProperties(pd, &n, NULL);
    q = calloc(n ? n : 1, sizeof(*q));
    if (!q) {
        return first;
    }
    vkGetPhysicalDeviceQueueFamilyProperties(pd, &n, q);
    for (uint32_t i = 0; i < n && best == first; i++) {
        if (i != first && (q[i].queueFlags & VK_QUEUE_COMPUTE_BIT) && !(q[i].queueFlags & VK_QUEUE_GRAPHICS_BIT)) {
            best = i;
        }
    }
    if (best == first && first < n && q[first].queueCount > 1) {
        *count = 2;
    }
    free(q);
    return best;
}

static bool pick_device(SGXVk *vk, const char *want, char *err, size_t errlen)
{
    uint32_t n = 0;
    VkPhysicalDevice *pd;
    int best_rank = 1 << 30;
    bool any = !want || !*want || strcasecmp(want, "auto") == 0, cpu = want && strcasecmp(want, "cpu") == 0;

    if (vkEnumeratePhysicalDevices(vk->instance, &n, NULL) != VK_SUCCESS || n == 0) {
        return fail(err, errlen, "no vulkan devices");
    }
    pd = calloc(n, sizeof(*pd));
    if (!pd || vkEnumeratePhysicalDevices(vk->instance, &n, pd) != VK_SUCCESS) {
        free(pd);
        return fail(err, errlen, "cannot list the vulkan devices");
    }
    for (uint32_t i = 0; i < n; i++) {
        VkPhysicalDeviceProperties props;
        int rank;

        vkGetPhysicalDeviceProperties(pd[i], &props);
        if (props.apiVersion < VK_API_VERSION_1_2 || compute_family(pd[i]) == UINT32_MAX ||
            !has_extension(pd[i], VK_KHR_PUSH_DESCRIPTOR_EXTENSION_NAME)) {
            continue;
        }
        if (cpu) {
            rank = props.deviceType == VK_PHYSICAL_DEVICE_TYPE_CPU ? 0 : -1;
        } else if (any) {
            rank = type_rank(props.deviceType);
        } else {
            rank = strcasestr(props.deviceName, want) ? 0 : -1;
        }
        if (rank >= 0 && rank < best_rank) {
            best_rank = rank;
            vk->phys = pd[i];
        }
    }
    free(pd);
    if (!vk->phys) {
        return fail(err, errlen, "no vulkan 1.2 compute device with push descriptors matches \"%s\"",
                    want ? want : "auto");
    }
    return true;
}

static void load_cache(SGXVk *vk)
{
    VkPipelineCacheCreateInfo ci = { .sType = VK_STRUCTURE_TYPE_PIPELINE_CACHE_CREATE_INFO };
    void *data = NULL;
    FILE *f = vk->cache_path ? fopen(vk->cache_path, "rb") : NULL;

    if (f) {
        long len = fseek(f, 0, SEEK_END) == 0 ? ftell(f) : -1;

        /* a cache from another driver or device is ignored by the driver itself (its header says whose it is) */
        if (len > 0 && fseek(f, 0, SEEK_SET) == 0) {
            data = malloc((size_t)len);
            if (data && fread(data, 1, (size_t)len, f) == (size_t)len) {
                ci.initialDataSize = (size_t)len;
                ci.pInitialData = data;
            }
        }
        fclose(f);
    }
    if (vkCreatePipelineCache(vk->dev, &ci, NULL, &vk->cache) != VK_SUCCESS) {
        ci.initialDataSize = 0;
        ci.pInitialData = NULL;
        if (vkCreatePipelineCache(vk->dev, &ci, NULL, &vk->cache) != VK_SUCCESS) {
            vk->cache = VK_NULL_HANDLE;
        }
    }
    free(data);
}

/* written to a temporary name first so a crash never leaves a torn cache behind */
static void save_cache(SGXVk *vk)
{
    size_t len = 0;
    void *data;
    char *tmp;
    FILE *f;

    if (!vk->cache_path || !vk->cache || vkGetPipelineCacheData(vk->dev, vk->cache, &len, NULL) != VK_SUCCESS ||
        len == 0) {
        return;
    }
    data = malloc(len);
    tmp = malloc(strlen(vk->cache_path) + 5);
    if (data && tmp && vkGetPipelineCacheData(vk->dev, vk->cache, &len, data) == VK_SUCCESS) {
        sprintf(tmp, "%s.tmp", vk->cache_path);
        f = fopen(tmp, "wb");
        if (f) {
            bool ok = fwrite(data, 1, len, f) == len;

            ok = fclose(f) == 0 && ok;
            if (!ok || rename(tmp, vk->cache_path) != 0) {
                remove(tmp);
            }
        }
    }
    free(tmp);
    free(data);
}

/* the command buffer, fence, and staging rings that batches on vk->queue need */
static bool open_lane(SGXVk *vk, char *err, size_t errlen)
{
    VkResult res;

    VkCommandPoolCreateInfo pi = {
        .sType = VK_STRUCTURE_TYPE_COMMAND_POOL_CREATE_INFO,
        .flags = VK_COMMAND_POOL_CREATE_RESET_COMMAND_BUFFER_BIT,
        .queueFamilyIndex = vk->queue_family,
    };
    VkFenceCreateInfo fi = { .sType = VK_STRUCTURE_TYPE_FENCE_CREATE_INFO };
    res = vkCreateCommandPool(vk->dev, &pi, NULL, &vk->pool);
    if (res == VK_SUCCESS) {
        VkCommandBufferAllocateInfo ai = {
            .sType = VK_STRUCTURE_TYPE_COMMAND_BUFFER_ALLOCATE_INFO,
            .commandPool = vk->pool,
            .level = VK_COMMAND_BUFFER_LEVEL_PRIMARY,
            .commandBufferCount = 1,
        };

        res = vkAllocateCommandBuffers(vk->dev, &ai, &vk->cmd);
    }
    if (res == VK_SUCCESS) {
        res = vkCreateFence(vk->dev, &fi, NULL, &vk->fence);
    }
    if (res != VK_SUCCESS) {
        return fail(err, errlen, "cannot create the command pool: %d", res);
    }
    return staging_init(vk, &vk->up, STAGING_MIN, false, err, errlen) &&
           staging_init(vk, &vk->down, STAGING_MIN, true, err, errlen);
}

static void close_lane(SGXVk *vk)
{
    if (vk->up.buf) {
        staging_destroy(vk, &vk->up);
    }
    if (vk->down.buf) {
        staging_destroy(vk, &vk->down);
    }
    vkDestroyFence(vk->dev, vk->fence, NULL);
    vkDestroyCommandPool(vk->dev, vk->pool, NULL);
    free(vk->downloads);
}

static bool open_device(SGXVk *vk, char *err, size_t errlen)
{
    VkPhysicalDeviceProperties props;
    VkPhysicalDeviceFeatures feats;
    VkPhysicalDeviceVulkan12Properties p12 = { .sType = VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_VULKAN_1_2_PROPERTIES };
    VkPhysicalDeviceVulkan11Properties p11 = { .sType = VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_VULKAN_1_1_PROPERTIES,
                                               .pNext = &p12 };
    VkPhysicalDeviceProperties2 props2 = { .sType = VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_PROPERTIES_2, .pNext = &p11 };
    float prio[2] = { 1.0f, 1.0f };
    const char *exts[2] = { VK_KHR_PUSH_DESCRIPTOR_EXTENSION_NAME };
    uint32_t nexts = 1;
    VkPhysicalDevicePipelineCreationCacheControlFeatures cc = {
        .sType = VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_PIPELINE_CREATION_CACHE_CONTROL_FEATURES,
    };
    VkPhysicalDeviceFeatures2 feats2 = { .sType = VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_FEATURES_2, .pNext = &cc };
    VkResult res;

    vkGetPhysicalDeviceProperties(vk->phys, &props);
    vkGetPhysicalDeviceProperties2(vk->phys, &props2);
    vkGetPhysicalDeviceFeatures(vk->phys, &feats);
    vkGetPhysicalDeviceMemoryProperties(vk->phys, &vk->memprops);
    snprintf(vk->info.name, sizeof(vk->info.name), "%s", props.deviceName);
    vk->info.cpu = props.deviceType == VK_PHYSICAL_DEVICE_TYPE_CPU;
    vk->info.float64 = feats.shaderFloat64;
    vk->info.subgroup = p11.subgroupSize;
    vk->info.preserve32 = p12.shaderSignedZeroInfNanPreserveFloat32;
    vk->info.preserve64 = p12.shaderSignedZeroInfNanPreserveFloat64;
    vk->info.ftz32 = p12.shaderDenormFlushToZeroFloat32;
    vk->info.quad_compute = (p11.subgroupSupportedStages & VK_SHADER_STAGE_COMPUTE_BIT) &&
                            (p11.subgroupSupportedOperations & VK_SUBGROUP_FEATURE_QUAD_BIT);
    vk->queue_family = compute_family(vk->phys);
    /* the instance is vulkan 1.2, so cache control comes from its extension rather than 1.3 core */
    if (has_extension(vk->phys, VK_EXT_PIPELINE_CREATION_CACHE_CONTROL_EXTENSION_NAME)) {
        vkGetPhysicalDeviceFeatures2(vk->phys, &feats2);
        vk->info.cache_control = cc.pipelineCreationCacheControl;
    }
    if (vk->info.cache_control) {
        exts[nexts++] = VK_EXT_PIPELINE_CREATION_CACHE_CONTROL_EXTENSION_NAME;
    }

    VkPhysicalDeviceFeatures enable = { .shaderFloat64 = feats.shaderFloat64, .shaderInt64 = feats.shaderInt64 };
    uint32_t count;
    vk->lane_family = lane_family(vk->phys, vk->queue_family, &count);
    VkDeviceQueueCreateInfo qi[2] = {
        {
            .sType = VK_STRUCTURE_TYPE_DEVICE_QUEUE_CREATE_INFO,
            .queueFamilyIndex = vk->queue_family,
            .queueCount = count,
            .pQueuePriorities = prio,
        }, {
            .sType = VK_STRUCTURE_TYPE_DEVICE_QUEUE_CREATE_INFO,
            .queueFamilyIndex = vk->lane_family,
            .queueCount = 1,
            .pQueuePriorities = prio,
        },
    };
    VkDeviceCreateInfo di = {
        .sType = VK_STRUCTURE_TYPE_DEVICE_CREATE_INFO,
        .queueCreateInfoCount = vk->lane_family == vk->queue_family ? 1 : 2,
        .pQueueCreateInfos = qi,
        .pNext = vk->info.cache_control ? &cc : NULL,
        .enabledExtensionCount = nexts,
        .ppEnabledExtensionNames = exts,
        .pEnabledFeatures = &enable,
    };
    res = vkCreateDevice(vk->phys, &di, NULL, &vk->dev);
    if (res != VK_SUCCESS) {
        return fail(err, errlen, "vkCreateDevice on %s: %d", vk->info.name, res);
    }
    vkGetDeviceQueue(vk->dev, vk->queue_family, 0, &vk->queue);
    vkGetDeviceQueue(vk->dev, vk->lane_family, count - 1, &vk->lane_queue);
    vk->push_descriptor = (PFN_vkCmdPushDescriptorSetKHR)vkGetDeviceProcAddr(vk->dev, "vkCmdPushDescriptorSetKHR");
    if (!vk->push_descriptor) {
        return fail(err, errlen, "%s has no vkCmdPushDescriptorSetKHR", vk->info.name);
    }

    load_cache(vk);
    return open_lane(vk, err, errlen);
}

SGXVk *sgx_vk_new(const char *device, const char *cache_path, char *err, size_t errlen)
{
    SGXVk *vk = calloc(1, sizeof(*vk));
    VkApplicationInfo app = {
        .sType = VK_STRUCTURE_TYPE_APPLICATION_INFO,
        .pApplicationName = "fourscore-sgx535",
        .apiVersion = VK_API_VERSION_1_2,
    };
    VkInstanceCreateInfo ii = { .sType = VK_STRUCTURE_TYPE_INSTANCE_CREATE_INFO, .pApplicationInfo = &app };
    const char *layer = "VK_LAYER_KHRONOS_validation";
    VkResult res;

    if (!vk) {
        fail(err, errlen, "out of memory");
        return NULL;
    }
    vk->owner = vk;
    pthread_mutex_init(&vk->submit, NULL);
    /* the validation layer is opt in: it is slow and not always installed */
    if (getenv("SGX_VK_VALIDATE")) {
        ii.enabledLayerCount = 1;
        ii.ppEnabledLayerNames = &layer;
    }
    res = vkCreateInstance(&ii, NULL, &vk->instance);
    if (res != VK_SUCCESS) {
        fail(err, errlen, "vkCreateInstance: %d", res);
        pthread_mutex_destroy(&vk->submit);
        free(vk);
        return NULL;
    }
    if (cache_path && *cache_path) {
        vk->cache_path = strdup(cache_path);
    }
    vk->compiler = shaderc_compiler_initialize();
    if (!vk->compiler) {
        fail(err, errlen, "shaderc compiler unavailable");
    } else if (pick_device(vk, device, err, errlen) && open_device(vk, err, errlen)) {
        return vk;
    }
    sgx_vk_free(vk);
    return NULL;
}

void sgx_vk_free(SGXVk *vk)
{
    if (!vk) {
        return;
    }
    if (vk->dev) {
        if (vk->recording) {
            vkEndCommandBuffer(vk->cmd);
        }
        vkDeviceWaitIdle(vk->dev);
        save_cache(vk);
        close_lane(vk);
        vkDestroyPipelineCache(vk->dev, vk->cache, NULL);
        vkDestroyDevice(vk->dev, NULL);
    }
    if (vk->compiler) {
        shaderc_compiler_release(vk->compiler);
    }
    if (vk->instance) {
        vkDestroyInstance(vk->instance, NULL);
    }
    pthread_mutex_destroy(&vk->submit);
    free(vk->cache_path);
    free(vk);
}

SGXVk *sgx_vk_lane_new(SGXVk *owner, char *err, size_t errlen)
{
    SGXVk *vk = calloc(1, sizeof(*vk));

    if (!vk) {
        fail(err, errlen, "out of memory");
        return NULL;
    }
    vk->owner = owner;
    vk->phys = owner->phys;
    vk->dev = owner->dev;
    vk->queue = owner->lane_queue;
    vk->queue_family = owner->lane_family;
    vk->memprops = owner->memprops;
    vk->push_descriptor = owner->push_descriptor;
    vk->info = owner->info;
    if (!open_lane(vk, err, errlen)) {
        sgx_vk_lane_free(vk);
        return NULL;
    }
    return vk;
}

void sgx_vk_lane_free(SGXVk *vk)
{
    if (!vk) {
        return;
    }
    /* every submitted batch was waited for, so only one still being recorded is left */
    if (vk->recording) {
        vkEndCommandBuffer(vk->cmd);
    }
    close_lane(vk);
    free(vk);
}
