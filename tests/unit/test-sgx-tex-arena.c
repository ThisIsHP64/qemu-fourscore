/*
 * unit tests of the gpu pixel stage's resident texture bookkeeping (hw/arm/s5l8930/sgx/vk/tex-arena.c): which
 * textures a render must upload, where they go, and when everything starts again
 */
#include "qemu/osdep.h"
#include "../../hw/arm/s5l8930/sgx/vk/tex-arena.h"

#define FIRST 100u

/* places and commits like a render whose uploads all succeed; returns whether the arena forgot */
static bool render(SGXVkTexArena *a, uint32_t n, const uint64_t *serials, const uint64_t *words, uint64_t cap,
                   uint32_t *base, bool *fresh, uint64_t *end)
{
    bool forgot = sgx_vk_tex_arena_place(a, n, serials, words, cap, base, fresh, end);

    for (uint32_t i = 0; i < n; i++) {
        if (fresh[i]) {
            sgx_vk_tex_arena_commit(a, serials[i], base[i]);
        }
    }
    return forgot;
}

/* a texture of an earlier render is found where it was put; a new one goes after it */
static void test_reuse(void)
{
    SGXVkTexArena a;
    uint64_t s1[] = { 7, 9 }, w1[] = { 10, 20 }, s2[] = { 9, 11 }, w2[] = { 20, 5 }, end;
    uint32_t base[2];
    bool fresh[2];

    g_assert_true(sgx_vk_tex_arena_init(&a, FIRST, 16));
    g_assert_false(render(&a, 2, s1, w1, 1000, base, fresh, &end));
    g_assert_true(fresh[0] && fresh[1]);
    g_assert_cmpuint(base[0], ==, FIRST);
    g_assert_cmpuint(base[1], ==, FIRST + 10);
    g_assert_cmpuint(end, ==, FIRST + 30);

    g_assert_false(render(&a, 2, s2, w2, 1000, base, fresh, &end));
    g_assert_false(fresh[0]);
    g_assert_cmpuint(base[0], ==, FIRST + 10);
    g_assert_true(fresh[1]);
    g_assert_cmpuint(base[1], ==, FIRST + 30);
    g_assert_cmpuint(end, ==, FIRST + 35);
    sgx_vk_tex_arena_destroy(&a);
}

/* fresh textures that do not fit forget everything, and the render's textures start again from the front,
 * the ones that were resident included */
static void test_full_buffer(void)
{
    SGXVkTexArena a;
    uint64_t s1[] = { 1 }, w1[] = { 60 }, s2[] = { 1, 2 }, w2[] = { 60, 50 }, end;
    uint32_t base[2];
    bool fresh[2];

    g_assert_true(sgx_vk_tex_arena_init(&a, FIRST, 16));
    g_assert_false(render(&a, 1, s1, w1, FIRST + 100, base, fresh, &end));
    g_assert_true(render(&a, 2, s2, w2, FIRST + 100, base, fresh, &end));
    g_assert_true(fresh[0] && fresh[1]);
    g_assert_cmpuint(base[0], ==, FIRST);
    g_assert_cmpuint(base[1], ==, FIRST + 60);
    /* more than the buffer holds: the caller makes it larger, which the forgetting allows */
    g_assert_cmpuint(end, ==, FIRST + 110);
    sgx_vk_tex_arena_destroy(&a);
}

/* a table three quarters taken starts again before it would take more */
static void test_full_table(void)
{
    SGXVkTexArena a;
    uint64_t serials[6], words[6] = { 1, 1, 1, 1, 1, 1 }, end;
    uint32_t base[6];
    bool fresh[6];

    for (uint32_t i = 0; i < 6; i++) {
        serials[i] = 100 + i;
    }
    g_assert_true(sgx_vk_tex_arena_init(&a, FIRST, 8));
    g_assert_false(render(&a, 6, serials, words, 1000, base, fresh, &end));
    g_assert_cmpuint(a.count, ==, 6);
    /* one more texture would pass six of eight slots */
    serials[0] = 200;
    g_assert_true(render(&a, 1, serials, words, 1000, base, fresh, &end));
    g_assert_cmpuint(base[0], ==, FIRST);
    g_assert_cmpuint(a.count, ==, 1);
    sgx_vk_tex_arena_destroy(&a);
}

/* serial 0 (a texture not from a decode) is uploaded every time and never kept */
static void test_serial_zero(void)
{
    SGXVkTexArena a;
    uint64_t serials[] = { 0 }, words[] = { 4 }, end;
    uint32_t base[1];
    bool fresh[1];

    g_assert_true(sgx_vk_tex_arena_init(&a, FIRST, 16));
    render(&a, 1, serials, words, 1000, base, fresh, &end);
    g_assert_true(fresh[0]);
    render(&a, 1, serials, words, 1000, base, fresh, &end);
    g_assert_true(fresh[0]);
    g_assert_cmpuint(a.count, ==, 0);
    sgx_vk_tex_arena_destroy(&a);
}

/* a reset (a device error) forgets everything: the next render uploads again from the front */
static void test_reset(void)
{
    SGXVkTexArena a;
    uint64_t serials[] = { 5 }, words[] = { 8 }, end;
    uint32_t base[1];
    bool fresh[1];

    g_assert_true(sgx_vk_tex_arena_init(&a, FIRST, 16));
    render(&a, 1, serials, words, 1000, base, fresh, &end);
    render(&a, 1, serials, words, 1000, base, fresh, &end);
    g_assert_false(fresh[0]);
    sgx_vk_tex_arena_reset(&a);
    render(&a, 1, serials, words, 1000, base, fresh, &end);
    g_assert_true(fresh[0]);
    g_assert_cmpuint(base[0], ==, FIRST);
    sgx_vk_tex_arena_destroy(&a);
}

/* a placed texture whose upload was never committed is not resident */
static void test_uncommitted(void)
{
    SGXVkTexArena a;
    uint64_t serials[] = { 3 }, words[] = { 8 }, end;
    uint32_t base[1];
    bool fresh[1];

    g_assert_true(sgx_vk_tex_arena_init(&a, FIRST, 16));
    sgx_vk_tex_arena_place(&a, 1, serials, words, 1000, base, fresh, &end);
    sgx_vk_tex_arena_place(&a, 1, serials, words, 1000, base, fresh, &end);
    g_assert_true(fresh[0]);
    sgx_vk_tex_arena_destroy(&a);
}

/* many serials through a small table: probing finds every committed one and never loops on a full table */
static void test_probing(void)
{
    SGXVkTexArena a;
    uint64_t serial[1], words[] = { 1 }, end;
    uint32_t base[1];
    bool fresh[1];

    g_assert_true(sgx_vk_tex_arena_init(&a, FIRST, 64));
    for (uint64_t s = 1; s <= 1000; s++) {
        serial[0] = s * 0x10000;
        render(&a, 1, serial, words, 1u << 20, base, fresh, &end);
        g_assert_cmpuint(a.count, <=, 48);
        g_assert_true(fresh[0]);
        render(&a, 1, serial, words, 1u << 20, base, fresh, &end);
        g_assert_false(fresh[0]);
    }
    sgx_vk_tex_arena_destroy(&a);
    g_assert_false(sgx_vk_tex_arena_init(&a, FIRST, 12));
}

int main(int argc, char **argv)
{
    g_test_init(&argc, &argv, NULL);
    g_test_add_func("/sgx/tex-arena/reuse", test_reuse);
    g_test_add_func("/sgx/tex-arena/full-buffer", test_full_buffer);
    g_test_add_func("/sgx/tex-arena/full-table", test_full_table);
    g_test_add_func("/sgx/tex-arena/serial-zero", test_serial_zero);
    g_test_add_func("/sgx/tex-arena/reset", test_reset);
    g_test_add_func("/sgx/tex-arena/uncommitted", test_uncommitted);
    g_test_add_func("/sgx/tex-arena/probing", test_probing);
    return g_test_run();
}
