/*
 * fourscore s5l8930 sgx535 packet capture
 *
 * the job packets the kext queues are mostly copies of user space command data whose layout is not
 * in the gpl ddk, so they are reversed from captures. with the "dump" property set, every packet the
 * hle microkernel drains is appended to that file together with the memory its words point at, so
 * the decoder (tools/fourscore_tools/sgxdump.py) can follow device addresses offline.
 *
 * file layout, all little endian:
 *   file header   "SGXDUMP1"
 *   record        u32 magic 'SGXP', u32 kind (1 render, 2 transfer), u32 kick, u32 packet device
 *                 address, u32 block count, then the blocks
 *   block         u32 device address, u32 depth (0 = the packet itself), u64 physical address of
 *                 the first byte, u32 length, then the bytes (cut short at the first unmapped page)
 * blocks at depth n + 1 are the targets of the aligned words of the blocks at depth n that translate
 * through the sgx mmu, each captured once per record. a word whose top nibble is 4, 6 or 7 is also
 * followed as (word & 0x0fffffff) << 4, the way the vdm control stream names pds programs.
 *   map record    u32 magic 'SGXM', u32 kick, u32 count, then count pairs {u32 device page, u32
 *                 physical page}: every valid 4 kb mapping, written before a packet record whenever
 *                 the mapping differs from the last one written, so any word can be translated
 *   page record   u32 magic 'SGXG', u32 kick, u32 device page, u64 physical page, then 4096 bytes:
 *                 a mapped page inside the 2 mb window of a set USE_CODE_BASE register (usse code),
 *                 written before a packet record when its content differs from the last copy written,
 *                 so shader code is captured once rather than per packet
 *   base record   u32 magic 'SGXB', u32 kick, then the 16 USE_CODE_BASE register values, written
 *                 before a packet record whenever they differ from the last ones written (all zero
 *                 until the first one)
 *   full record   u32 magic 'SGXF', u32 kick, u32 count, then count pages {u32 device page, u64
 *                 physical page, 4096 bytes}: every mapped page that reads back, written before every
 *                 dump-full'th render packet and every transfer packet, so a render can be replayed
 *                 offline with its vertex,
 *                 index, texture and target memory (about 11 mb each on a booted guest)
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "system/address-spaces.h"
#include "qemu/crc32c.h"
#include "hw/arm/s5l8930/sgx535.h"

#define DUMP_FILE_MAGIC     "SGXDUMP1"
#define DUMP_RECORD_MAGIC   0x50584753u
#define DUMP_MAP_MAGIC      0x4d584753u
#define DUMP_PAGE_MAGIC     0x47584753u
#define DUMP_BASE_MAGIC     0x42584753u
#define DUMP_FULL_MAGIC     0x46584753u
#define DUMP_PAGE           0x1000u
#define USE_CODE_BASE0      0xa0c
#define USE_CODE_BASES      16
#define USE_CODE_ADDR_MASK  0x01ffffffu
/* a doutu names code by an 18 bit offset in 8 byte units from its base register */
#define USE_CODE_WINDOW     0x200000u
#define SGX_PT_ENTRIES      1024
/* bounds a record, so a packet full of address-like words cannot blow up the file */
#define DUMP_MAX_BLOCKS     1024
#define DUMP_MAX_CHASE      0x10000u

typedef struct SGXDumpBlock {
    uint32_t dva;
    uint32_t depth;
    hwaddr pa;
    uint32_t len;
    uint8_t *data;
} SGXDumpBlock;

static void sgx_dump_fail(S5L8930SGXState *s, const char *what)
{
    qemu_log_mask(LOG_GUEST_ERROR, "s5l8930-sgx535: packet dump to %s stopped: %s: %s\n",
                  s->dump_path, what, strerror(errno));
    if (s->dump_file) {
        fclose(s->dump_file);
        s->dump_file = NULL;
    }
    s->dump_failed = true;
}

static bool sgx_dump_open(S5L8930SGXState *s)
{
    if (s->dump_file) {
        return true;
    }
    if (!s->dump_path || !*s->dump_path || s->dump_failed) {
        return false;
    }
    s->dump_file = fopen(s->dump_path, "wb");
    if (!s->dump_file) {
        sgx_dump_fail(s, "open");
        return false;
    }
    if (fwrite(DUMP_FILE_MAGIC, 1, 8, s->dump_file) != 8) {
        sgx_dump_fail(s, "write");
        return false;
    }
    return true;
}

static bool sgx_dump_put32(FILE *f, uint32_t v)
{
    uint32_t le = cpu_to_le32(v);

    return fwrite(&le, 4, 1, f) == 1;
}

static bool sgx_dump_seen(GArray *blocks, uint32_t dva)
{
    for (guint i = 0; i < blocks->len; i++) {
        if (g_array_index(blocks, SGXDumpBlock, i).dva == dva) {
            return true;
        }
    }
    return false;
}

static void sgx_dump_capture(S5L8930SGXState *s, GArray *blocks, uint32_t dva, uint32_t depth,
                             uint32_t len)
{
    SGXDumpBlock b = { .dva = dva, .depth = depth };

    if (blocks->len >= DUMP_MAX_BLOCKS || sgx_dump_seen(blocks, dva) ||
        !s5l8930_sgx_translate(s, dva, &b.pa)) {
        return;
    }
    b.data = g_malloc(len);
    b.len = s5l8930_sgx_read(s, dva, b.data, len);
    g_array_append_val(blocks, b);
}

static void sgx_dump_block_clear(gpointer p)
{
    g_free(((SGXDumpBlock *)p)->data);
}

/* every valid {device page, physical page} pair of directory list 0, in device address order */
static GArray *sgx_dump_collect_map(S5L8930SGXState *s)
{
    GArray *map = g_array_new(false, false, sizeof(uint32_t));
    g_autofree uint32_t *pd = g_new(uint32_t, SGX_PT_ENTRIES);
    g_autofree uint32_t *pt = g_new(uint32_t, SGX_PT_ENTRIES);
    hwaddr base = s->regs[S5L8930_SGX_DIR_LIST_BASE0 / 4] & ~0xfffu;

    if (!base || address_space_read(&address_space_memory, base, MEMTXATTRS_UNSPECIFIED, pd,
                                    SGX_PT_ENTRIES * 4) != MEMTX_OK) {
        return map;
    }
    for (uint32_t i = 0; i < SGX_PT_ENTRIES; i++) {
        uint32_t pde = le32_to_cpu(pd[i]);

        /* same rules as s5l8930_sgx_translate: valid, 4 kb pages only */
        if (!(pde & 1) || (pde & 0xe) ||
            address_space_read(&address_space_memory, pde & ~0xfffu, MEMTXATTRS_UNSPECIFIED, pt,
                               SGX_PT_ENTRIES * 4) != MEMTX_OK) {
            continue;
        }
        for (uint32_t j = 0; j < SGX_PT_ENTRIES; j++) {
            uint32_t pte = le32_to_cpu(pt[j]);

            if (pte & 1) {
                uint32_t pair[2] = { (i << 22) | (j << 12), pte & ~0xfffu };

                g_array_append_vals(map, pair, 2);
            }
        }
    }
    return map;
}

static bool sgx_dump_map(S5L8930SGXState *s)
{
    GArray *map = sgx_dump_collect_map(s);
    FILE *f = s->dump_file;
    bool ok;

    if (s->dump_map && s->dump_map->len == map->len &&
        !memcmp(s->dump_map->data, map->data, map->len * sizeof(uint32_t))) {
        g_array_free(map, true);
        return true;
    }
    if (s->dump_map) {
        g_array_free(s->dump_map, true);
    }
    s->dump_map = map;
    ok = sgx_dump_put32(f, DUMP_MAP_MAGIC) && sgx_dump_put32(f, s->kicks) &&
         sgx_dump_put32(f, map->len / 2);
    for (guint i = 0; ok && i < map->len; i++) {
        ok = sgx_dump_put32(f, g_array_index(map, uint32_t, i));
    }
    return ok;
}

/* writes the usse code pages that are new or changed since the last copy written */
static bool sgx_dump_code(S5L8930SGXState *s)
{
    g_autoptr(GHashTable) visited = g_hash_table_new(NULL, NULL);
    g_autofree uint8_t *page = g_malloc(DUMP_PAGE);
    FILE *f = s->dump_file;

    if (!s->dump_pages) {
        s->dump_pages = g_hash_table_new(NULL, NULL);
    }
    /* dump_bases starts zeroed, so a capture whose bases were never set has no base record */
    if (memcmp(s->dump_bases, &s->regs[USE_CODE_BASE0 / 4], sizeof(s->dump_bases))) {
        memcpy(s->dump_bases, &s->regs[USE_CODE_BASE0 / 4], sizeof(s->dump_bases));
        if (!(sgx_dump_put32(f, DUMP_BASE_MAGIC) && sgx_dump_put32(f, s->kicks))) {
            return false;
        }
        for (int n = 0; n < USE_CODE_BASES; n++) {
            if (!sgx_dump_put32(f, s->dump_bases[n])) {
                return false;
            }
        }
    }
    for (int n = 0; n < USE_CODE_BASES; n++) {
        uint32_t base = (s->regs[USE_CODE_BASE0 / 4 + n] & USE_CODE_ADDR_MASK) << 7;

        if (!base) {
            continue;
        }
        for (uint32_t off = 0; off <= USE_CODE_WINDOW; off += DUMP_PAGE) {
            uint32_t dva = (base & ~(DUMP_PAGE - 1)) + off;
            /* page addresses have the low bit clear, so | 1 keeps page 0 from being a null key */
            gpointer key = GUINT_TO_POINTER(dva | 1);
            gpointer old;
            uint32_t crc;
            hwaddr pa;

            if (dva < (base & ~(DUMP_PAGE - 1)) ||
                !g_hash_table_add(visited, key) || !s5l8930_sgx_translate(s, dva, &pa) ||
                s5l8930_sgx_read(s, dva, page, DUMP_PAGE) != DUMP_PAGE) {
                continue;
            }
            crc = crc32c(0xffffffff, page, DUMP_PAGE);
            if (g_hash_table_lookup_extended(s->dump_pages, key, NULL, &old) &&
                GPOINTER_TO_UINT(old) == crc) {
                continue;
            }
            g_hash_table_insert(s->dump_pages, key, GUINT_TO_POINTER(crc));
            if (!(sgx_dump_put32(f, DUMP_PAGE_MAGIC) && sgx_dump_put32(f, s->kicks) &&
                  sgx_dump_put32(f, dva) && sgx_dump_put32(f, (uint32_t)pa) &&
                  sgx_dump_put32(f, (uint32_t)(pa >> 32)) && fwrite(page, DUMP_PAGE, 1, f) == 1)) {
                return false;
            }
        }
    }
    return true;
}

/* every mapped page, after sgx_dump_map has refreshed dump_map; unreadable pages are left out */
static bool sgx_dump_full(S5L8930SGXState *s)
{
    g_autofree uint8_t *page = g_malloc(DUMP_PAGE);
    FILE *f = s->dump_file;
    guint pairs = s->dump_map ? s->dump_map->len / 2 : 0;
    uint32_t count = 0;
    long count_at;

    if (!(sgx_dump_put32(f, DUMP_FULL_MAGIC) && sgx_dump_put32(f, s->kicks))) {
        return false;
    }
    /* the count is patched in afterwards since pages that fail to read are skipped */
    count_at = ftell(f);
    if (count_at < 0 || !sgx_dump_put32(f, 0)) {
        return false;
    }
    for (guint i = 0; i < pairs; i++) {
        uint32_t dva = g_array_index(s->dump_map, uint32_t, i * 2);
        hwaddr pa;

        if (!s5l8930_sgx_translate(s, dva, &pa) ||
            s5l8930_sgx_read(s, dva, page, DUMP_PAGE) != DUMP_PAGE) {
            continue;
        }
        if (!(sgx_dump_put32(f, dva) && sgx_dump_put32(f, (uint32_t)pa) &&
              sgx_dump_put32(f, (uint32_t)(pa >> 32)) && fwrite(page, DUMP_PAGE, 1, f) == 1)) {
            return false;
        }
        count++;
    }
    return fseek(f, count_at, SEEK_SET) == 0 && sgx_dump_put32(f, count) &&
           fseek(f, 0, SEEK_END) == 0;
}

void s5l8930_sgx_dump_packet(S5L8930SGXState *s, uint32_t kind, uint32_t packet, uint32_t size)
{
    g_autoptr(GArray) blocks = NULL;
    FILE *f;
    bool ok;

    if (!sgx_dump_open(s)) {
        return;
    }
    blocks = g_array_new(false, true, sizeof(SGXDumpBlock));
    g_array_set_clear_func(blocks, sgx_dump_block_clear);
    sgx_dump_capture(s, blocks, packet, 0, size);
    /* breadth first: each level only scans the blocks the previous level added */
    for (guint start = 0, depth = 0; depth < s->dump_depth && start < blocks->len; depth++) {
        guint end = blocks->len;

        for (guint i = start; i < end; i++) {
            SGXDumpBlock b = g_array_index(blocks, SGXDumpBlock, i);

            for (uint32_t off = 0; off + 4 <= b.len; off += 4) {
                uint32_t word = ldl_le_p(b.data + off);

                uint32_t type = word >> 28;

                if (word && !(word & 3)) {
                    sgx_dump_capture(s, blocks, word, depth + 1,
                                     MIN(s->dump_chase, DUMP_MAX_CHASE));
                }
                if (type == 4 || type == 6 || type == 7) {
                    sgx_dump_capture(s, blocks, (word & 0x0fffffffu) << 4, depth + 1,
                                     MIN(s->dump_chase, DUMP_MAX_CHASE));
                }
            }
        }
        start = end;
    }

    f = s->dump_file;
    ok = sgx_dump_map(s) && sgx_dump_code(s) &&
         /* transfers are rare and read memory no packet word points at (the background block), so every
          * one gets a snapshot when renders do */
         (!s->dump_full ||
          (kind == S5L8930_SGX_KIND_RENDER && (s->renders < s->dump_full_min || s->renders % s->dump_full)) ||
          sgx_dump_full(s)) &&
         sgx_dump_put32(f, DUMP_RECORD_MAGIC) && sgx_dump_put32(f, kind) &&
         sgx_dump_put32(f, s->kicks) && sgx_dump_put32(f, packet) &&
         sgx_dump_put32(f, blocks->len);
    for (guint i = 0; ok && i < blocks->len; i++) {
        SGXDumpBlock *b = &g_array_index(blocks, SGXDumpBlock, i);

        ok = sgx_dump_put32(f, b->dva) && sgx_dump_put32(f, b->depth) &&
             sgx_dump_put32(f, (uint32_t)b->pa) && sgx_dump_put32(f, (uint32_t)(b->pa >> 32)) &&
             sgx_dump_put32(f, b->len) && (!b->len || fwrite(b->data, b->len, 1, f) == 1);
    }
    /* flushed per record so a capture stays readable when the boot is killed */
    if (!ok || fflush(f)) {
        sgx_dump_fail(s, "write");
    }
}

void s5l8930_sgx_dump_close(S5L8930SGXState *s)
{
    if (s->dump_map) {
        g_array_free(s->dump_map, true);
        s->dump_map = NULL;
    }
    if (s->dump_pages) {
        g_hash_table_destroy(s->dump_pages);
        s->dump_pages = NULL;
    }
    if (s->dump_file) {
        fclose(s->dump_file);
        s->dump_file = NULL;
    }
}
