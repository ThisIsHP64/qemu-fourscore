/*
 * unit tests of the vulkan context behind the sgx535 gpu pixel stage. they run on the software device
 * (lavapipe) so they need no gpu; without one the tests skip rather than fail
 */
#include "qemu/osdep.h"
#include "../../hw/arm/s5l8930/sgx/vk/vk-context.h"
#include "../../hw/arm/s5l8930/sgx/vk/vk-pixel.h"

#define DEVICE "cpu"

static const char add_glsl[] =
    "#version 450\n"
    "layout(local_size_x = 64) in;\n"
    "layout(std430, binding = 0) buffer B { uint v[]; };\n"
    "layout(push_constant) uniform P { uint count; uint add; } pc;\n"
    "void main()\n"
    "{\n"
    "    uint i = gl_GlobalInvocationID.x;\n"
    "    if (i < pc.count) {\n"
    "        v[i] += pc.add;\n"
    "    }\n"
    "}\n";

static SGXVk *open_vk(void)
{
    char err[256];
    SGXVk *vk = sgx_vk_new(DEVICE, NULL, err, sizeof(err));

    if (!vk) {
        g_test_skip(err);
    }
    return vk;
}

/* rows outside the range stay as they were, rows inside come back unchanged */
static void test_roundtrip(void)
{
    enum { W = 333, H = 77, Y0 = 5, Y1 = 70 };
    char err[256];
    SGXVkPixel *px = sgx_vk_pixel_new(DEVICE, NULL, err, sizeof(err));
    g_autofree uint32_t *frame = g_new(uint32_t, W * H);
    g_autofree uint32_t *want = g_new(uint32_t, W * H);

    if (!px) {
        g_test_skip(err);
        return;
    }
    for (uint32_t i = 0; i < W * H; i++) {
        frame[i] = want[i] = i * 2654435761u;
    }
    g_assert_true(sgx_vk_pixel_roundtrip(px, frame, W, Y0, Y1, err, sizeof(err)));
    g_assert_cmpmem(frame, W * H * 4, want, W * H * 4);
    /* an empty range does nothing and succeeds */
    g_assert_true(sgx_vk_pixel_roundtrip(px, frame, W, Y1, Y1, err, sizeof(err)));
    sgx_vk_pixel_free(px);
}

/* commands of one batch run in recording order: each download sees the uploads and dispatches before it */
static void test_batch_order(void)
{
    enum { N = 1000 };
    char err[256];
    SGXVk *vk = open_vk();
    SGXVkBuffer buf = { 0 };
    SGXVkPipeline add;
    uint32_t *spv, a[N], b[N], c[N];
    size_t nwords;

    if (!vk) {
        return;
    }
    g_assert_true(sgx_vk_compile(vk, "add", add_glsl, &spv, &nwords, err, sizeof(err)));
    g_assert_true(sgx_vk_pipeline_init(vk, &add, spv, nwords, 1, 8, err, sizeof(err)));
    g_free(spv);
    g_assert_true(sgx_vk_buffer_reserve(vk, &buf, N * 4, err, sizeof(err)));
    for (uint32_t i = 0; i < N; i++) {
        a[i] = i;
    }

    SGXVkBuffer *bufs[1] = { &buf };
    uint32_t push[2] = { N, 1000 };

    g_assert_true(sgx_vk_upload(vk, &buf, 0, a, sizeof(a), err, sizeof(err)));
    g_assert_true(sgx_vk_dispatch(vk, &add, bufs, push, (N + 63) / 64, 1, 1, err, sizeof(err)));
    g_assert_true(sgx_vk_download(vk, &buf, 0, b, sizeof(b), err, sizeof(err)));
    /* the caller's memory may change right after an upload */
    memset(a, 0, sizeof(a));
    g_assert_true(sgx_vk_fill(vk, &buf, 0, sizeof(a), 7, err, sizeof(err)));
    g_assert_true(sgx_vk_dispatch(vk, &add, bufs, push, (N + 63) / 64, 1, 1, err, sizeof(err)));
    g_assert_true(sgx_vk_download(vk, &buf, 0, c, sizeof(c), err, sizeof(err)));
    g_assert_true(sgx_vk_flush(vk, err, sizeof(err)));
    for (uint32_t i = 0; i < N; i++) {
        g_assert_cmpuint(b[i], ==, i + 1000);
        g_assert_cmpuint(c[i], ==, 1007);
    }
    /* an empty batch flushes cleanly */
    g_assert_true(sgx_vk_flush(vk, err, sizeof(err)));
    sgx_vk_pipeline_destroy(vk, &add);
    sgx_vk_buffer_destroy(vk, &buf);
    sgx_vk_free(vk);
}

/*
 * a cache-only build either builds a whole pipeline or leaves nothing behind, and never compiles: the driver
 * may answer that a compile is required at any time (lavapipe always does), so only that contract is checked,
 * and that a device without cache control is never asked
 */
static void test_cached_build(void)
{
    char err[256] = "";
    SGXVk *vk = open_vk();
    SGXVkPipeline full, cached;
    SGXVkCachedBuild r;
    uint32_t *spv;
    size_t nwords;

    if (!vk) {
        return;
    }
    g_assert_true(sgx_vk_compile(vk, "add", add_glsl, &spv, &nwords, err, sizeof(err)));
    r = sgx_vk_pipeline_init_cached(vk, &cached, spv, nwords, 1, 8, err, sizeof(err));
    g_assert_cmpint(r, !=, SGX_VK_PIPE_FAILED);
    if (r == SGX_VK_PIPE_BUILT) {
        g_assert_true(cached.pipe != VK_NULL_HANDLE);
    } else {
        g_assert_true(cached.pipe == VK_NULL_HANDLE && cached.layout == VK_NULL_HANDLE);
    }
    sgx_vk_pipeline_destroy(vk, &cached);

    g_assert_true(sgx_vk_pipeline_init(vk, &full, spv, nwords, 1, 8, err, sizeof(err)));
    r = sgx_vk_pipeline_init_cached(vk, &cached, spv, nwords, 1, 8, err, sizeof(err));
    if (!sgx_vk_info(vk)->cache_control) {
        g_assert_cmpint(r, ==, SGX_VK_PIPE_NEEDS_COMPILE);
    }
    if (r == SGX_VK_PIPE_BUILT) {
        g_assert_true(cached.pipe != VK_NULL_HANDLE && cached.nbuffers == 1 && cached.push_size == 8);
    } else {
        g_assert_cmpint(r, ==, SGX_VK_PIPE_NEEDS_COMPILE);
        g_assert_true(cached.pipe == VK_NULL_HANDLE && cached.layout == VK_NULL_HANDLE);
    }
    g_assert_cmpstr(err, ==, "");
    sgx_vk_pipeline_destroy(vk, &cached);
    sgx_vk_pipeline_destroy(vk, &full);
    g_free(spv);
    sgx_vk_free(vk);
}

/* uploads larger than the staging ring grow it; many small ones that fill it flush the batch on the way */
static void test_staging_growth(void)
{
    enum { BIG = 12u << 20, SMALL = 1u << 20, BLOCKS = 12, COUNT = 30 };
    char err[256];
    SGXVk *vk = open_vk();
    SGXVkBuffer buf = { 0 };
    g_autofree uint8_t *src = g_malloc(BIG);
    g_autofree uint8_t *dst = g_malloc0(BIG);

    if (!vk) {
        return;
    }
    for (size_t i = 0; i < BIG; i++) {
        src[i] = (uint8_t)(i * 31 + (i >> 13));
    }
    g_assert_true(sgx_vk_buffer_reserve(vk, &buf, BIG, err, sizeof(err)));
    g_assert_true(sgx_vk_upload(vk, &buf, 0, src, BIG, err, sizeof(err)));
    g_assert_true(sgx_vk_download(vk, &buf, 0, dst, BIG, err, sizeof(err)));
    g_assert_true(sgx_vk_flush(vk, err, sizeof(err)));
    g_assert_cmpmem(dst, BIG, src, BIG);

    memset(dst, 0, BIG);
    g_assert_true(sgx_vk_fill(vk, &buf, 0, BIG, 0, err, sizeof(err)));
    /* 30 mb of uploads through a 12 mb ring: the later ones land after the earlier ones */
    for (uint32_t i = 0; i < COUNT; i++) {
        size_t off = (size_t)(i % BLOCKS) * SMALL;

        g_assert_true(sgx_vk_upload(vk, &buf, off, src + off, SMALL, err, sizeof(err)));
    }
    g_assert_true(sgx_vk_download(vk, &buf, 0, dst, BIG, err, sizeof(err)));
    g_assert_true(sgx_vk_flush(vk, err, sizeof(err)));
    g_assert_cmpmem(dst, BIG, src, BIG);
    sgx_vk_buffer_destroy(vk, &buf);
    sgx_vk_free(vk);
}

/* bad glsl and out of range transfers fail with a reason instead of crashing */
static void test_errors(void)
{
    char err[256] = "";
    SGXVk *vk = open_vk();
    SGXVkBuffer buf = { 0 };
    uint32_t *spv, word = 0;
    size_t nwords;

    if (!vk) {
        return;
    }
    g_assert_false(sgx_vk_compile(vk, "broken", "#version 450\nvoid main() { undefined_call(); }\n", &spv,
                                  &nwords, err, sizeof(err)));
    g_assert_nonnull(strstr(err, "broken"));
    g_assert_null(spv);
    g_assert_true(sgx_vk_buffer_reserve(vk, &buf, 16, err, sizeof(err)));
    g_assert_false(sgx_vk_upload(vk, &buf, buf.size, &word, 4, err, sizeof(err)));
    g_assert_false(sgx_vk_download(vk, &buf, buf.size - 2, &word, 4, err, sizeof(err)));
    g_assert_false(sgx_vk_fill(vk, &buf, 2, 4, 0, err, sizeof(err)));
    g_assert_true(sgx_vk_flush(vk, err, sizeof(err)));
    sgx_vk_buffer_destroy(vk, &buf);
    sgx_vk_free(vk);

    g_assert_null(sgx_vk_new("no such device name", NULL, err, sizeof(err)));
    g_assert_nonnull(strstr(err, "no such device name"));
}

/* a pipeline cache file is written on close and accepted when the next context opens */
static void test_pipeline_cache(void)
{
    char err[256];
    g_autofree char *dir = g_dir_make_tmp("sgx-vk-XXXXXX", NULL);
    g_autofree char *path = g_build_filename(dir, "pipelines.bin", NULL);
    SGXVkPixel *px = sgx_vk_pixel_new(DEVICE, path, err, sizeof(err));

    if (!px) {
        g_test_skip(err);
        g_rmdir(dir);
        return;
    }
    sgx_vk_pixel_free(px);
    g_assert_true(g_file_test(path, G_FILE_TEST_IS_REGULAR));
    px = sgx_vk_pixel_new(DEVICE, path, err, sizeof(err));
    g_assert_nonnull(px);
    sgx_vk_pixel_free(px);
    g_unlink(path);
    g_rmdir(dir);
}

int main(int argc, char **argv)
{
    g_test_init(&argc, &argv, NULL);
    g_test_add_func("/sgx/vk/roundtrip", test_roundtrip);
    g_test_add_func("/sgx/vk/batch-order", test_batch_order);
    g_test_add_func("/sgx/vk/staging-growth", test_staging_growth);
    g_test_add_func("/sgx/vk/errors", test_errors);
    g_test_add_func("/sgx/vk/pipeline-cache", test_pipeline_cache);
    g_test_add_func("/sgx/vk/cached-build", test_cached_build);
    return g_test_run();
}
