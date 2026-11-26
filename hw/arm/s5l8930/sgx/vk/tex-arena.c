/*
 * resident textures of the gpu pixel stage, see tex-arena.h
 */
#include <stdlib.h>
#include <string.h>
#include "tex-arena.h"

bool sgx_vk_tex_arena_init(SGXVkTexArena *a, uint64_t first, uint32_t cap)
{
    memset(a, 0, sizeof(*a));
    if (cap < 4 || (cap & (cap - 1))) {
        return false;
    }
    a->res = calloc(cap, sizeof(*a->res));
    if (!a->res) {
        return false;
    }
    a->cap = cap;
    a->first = first;
    a->top = first;
    return true;
}

void sgx_vk_tex_arena_destroy(SGXVkTexArena *a)
{
    free(a->res);
    memset(a, 0, sizeof(*a));
}

void sgx_vk_tex_arena_reset(SGXVkTexArena *a)
{
    if (a->res) {
        memset(a->res, 0, a->cap * sizeof(*a->res));
    }
    a->count = 0;
    a->top = a->first;
}

/* the table slot of a serial: its entry, or the free slot it would take. the table always keeps a free slot
 * (commit stops short of filling it), so the probe ends */
static SGXVkTexResident *slot(SGXVkTexArena *a, uint64_t serial)
{
    uint32_t mask = a->cap - 1, i = (uint32_t)((serial * 0x9e3779b97f4a7c15ull) >> 32) & mask;

    while (a->res[i].serial && a->res[i].serial != serial) {
        i = (i + 1) & mask;
    }
    return &a->res[i];
}

bool sgx_vk_tex_arena_place(SGXVkTexArena *a, uint32_t n, const uint64_t *serials, const uint64_t *words,
                            uint64_t capacity, uint32_t *base, bool *fresh, uint64_t *end)
{
    uint64_t need = 0;
    uint32_t nfresh = 0;
    bool forgot = false;

    for (uint32_t i = 0; i < n; i++) {
        const SGXVkTexResident *e = serials[i] && a->res ? slot(a, serials[i]) : NULL;

        fresh[i] = !e || !e->serial;
        if (fresh[i]) {
            need += words[i];
            nfresh++;
        } else {
            base[i] = e->base;
        }
    }
    /* three quarters keeps the probes short */
    if (a->top + need > capacity || a->count + nfresh > a->cap / 4 * 3) {
        sgx_vk_tex_arena_reset(a);
        forgot = true;
        for (uint32_t i = 0; i < n; i++) {
            fresh[i] = true;
        }
    }
    for (uint32_t i = 0; i < n; i++) {
        if (fresh[i]) {
            base[i] = (uint32_t)a->top;
            a->top += words[i];
        }
    }
    *end = a->top;
    return forgot;
}

void sgx_vk_tex_arena_commit(SGXVkTexArena *a, uint64_t serial, uint32_t base)
{
    SGXVkTexResident *e;

    if (!serial || !a->res) {
        return;
    }
    e = slot(a, serial);
    if (!e->serial) {
        if (a->count + 1 >= a->cap) {
            return;
        }
        a->count++;
    }
    e->serial = serial;
    e->base = base;
}
