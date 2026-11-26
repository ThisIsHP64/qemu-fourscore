/*
 * where decoded textures live in the gpu pixel stage's texture buffer between renders. pure bookkeeping, no
 * vulkan: vk-stage.c asks it where each texture of a render goes and which ones it must upload, and does
 * the uploads itself
 *
 * textures are keyed by their SGXTexture serial, which is unique for the life of the process, so a texture
 * the guest rewrote (a new decode with a new serial) never finds the old texels. space is handed out from
 * the front like a stack and never freed one by one: when the buffer or the table runs out, everything is
 * forgotten and the render's textures are placed again from the start
 */
#ifndef HW_ARM_S5L8930_SGX_VK_TEX_ARENA_H
#define HW_ARM_S5L8930_SGX_VK_TEX_ARENA_H

#include <stdbool.h>
#include <stdint.h>

typedef struct SGXVkTexResident {
    uint64_t serial;  /* 0 for a free slot */
    uint32_t base;    /* the texture's first texel word */
} SGXVkTexResident;

typedef struct SGXVkTexArena {
    SGXVkTexResident *res;  /* open addressed table of cap slots, cap a power of two */
    uint32_t cap, count;
    uint64_t first;         /* the first word texels may use */
    uint64_t top;           /* the first free word */
} SGXVkTexArena;

/* an empty arena whose texels start at word first, with a table of cap slots (a power of two of at least 4);
 * false when out of memory */
bool sgx_vk_tex_arena_init(SGXVkTexArena *a, uint64_t first, uint32_t cap);
void sgx_vk_tex_arena_destroy(SGXVkTexArena *a);

/* forgets every texture, for a device error or a buffer that was replaced */
void sgx_vk_tex_arena_reset(SGXVkTexArena *a);

/*
 * places the n textures of a render: serials[i] (0 is never kept) of words[i] texel words each, in a buffer
 * of capacity words. base[i] gets each texture's first word and fresh[i] whether it has to be uploaded. when
 * the fresh ones do not fit the buffer or the table, everything is forgotten and all n are placed from the
 * start. *end is the first word after the placed textures, which the buffer must reach; the return value
 * says whether everything was forgotten, so a larger buffer can replace the old one without losing anything
 */
bool sgx_vk_tex_arena_place(SGXVkTexArena *a, uint32_t n, const uint64_t *serials, const uint64_t *words,
                            uint64_t capacity, uint32_t *base, bool *fresh, uint64_t *end);

/* records a placed texture as resident, once its upload is recorded */
void sgx_vk_tex_arena_commit(SGXVkTexArena *a, uint64_t serial, uint32_t base);

#endif
