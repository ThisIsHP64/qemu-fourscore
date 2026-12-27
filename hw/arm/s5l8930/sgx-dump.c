/*
 * fourscore powervr sgx packet capture, shared by the graphics cores of both phones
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
 *                 physical page, 4096 bytes}: every mapped page that reads back, written right
 *                 before the packets the device picks, so a render can be replayed
 *                 offline with its vertex,
 *                 index, texture and target memory (about 11 mb each on a booted iPhone 4)
 *   register record  u32 magic 'SGXR', u32 kick, u32 count, then count core register values from offset 0 up,
 *                 written before a packet record whenever they differ from the last ones (iPhone 5 only)
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/bswap.h"
#include "system/address-spaces.h"
#include "system/memory.h"
#include "qemu/crc32c.h"
#include "hw/arm/s5l8930/sgx-dump.h"
#include "hw/arm/s5l8930/sgx-mmu.h"

#define DUMP_FILE_MAGIC     "SGXDUMP1"
#define DUMP_RECORD_MAGIC   0x50584753u
#define DUMP_MAP_MAGIC      0x4d584753u
#define DUMP_PAGE_MAGIC     0x47584753u
#define DUMP_BASE_MAGIC     0x42584753u
#define DUMP_FULL_MAGIC     0x46584753u
#define DUMP_REGS_MAGIC     0x52584753u
#define DUMP_PAGE           0x1000u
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

static void sgx_dump_fail(SGXDump *d, const char *what)
{
    qemu_log_mask(LOG_GUEST_ERROR, "sgx: packet dump to %s stopped: %s: %s\n",
                  d->path, what, strerror(errno));
    if (d->file) {
        fclose(d->file);
        d->file = NULL;
    }
    d->failed = true;
}

static bool sgx_dump_open(SGXDump *d)
{
    if (d->file) {
        return true;
    }
    if (!d->path || !*d->path || d->failed) {
        return false;
    }
    d->file = fopen(d->path, "wb");
    if (!d->file) {
        sgx_dump_fail(d, "open");
        return false;
    }
    if (fwrite(DUMP_FILE_MAGIC, 1, 8, d->file) != 8) {
        sgx_dump_fail(d, "write");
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

static void sgx_dump_capture(uint32_t pd, GArray *blocks, uint32_t dva, uint32_t depth,
                             uint32_t len)
{
    SGXDumpBlock b = { .dva = dva, .depth = depth };

    if (blocks->len >= DUMP_MAX_BLOCKS || sgx_dump_seen(blocks, dva) ||
        !sgx_mmu_translate(pd, dva, &b.pa)) {
        return;
    }
    b.data = g_malloc(len);
    b.len = sgx_mmu_read(pd, NULL, dva, b.data, len);
    g_array_append_val(blocks, b);
}

static void sgx_dump_block_clear(gpointer p)
{
    g_free(((SGXDumpBlock *)p)->data);
}

/* every valid {device page, physical page} pair of directory list 0, in device address order */
static GArray *sgx_dump_collect_map(uint32_t base)
{
    GArray *map = g_array_new(false, false, sizeof(uint32_t));
    g_autofree uint32_t *pd = g_new(uint32_t, SGX_PT_ENTRIES);
    g_autofree uint32_t *pt = g_new(uint32_t, SGX_PT_ENTRIES);

    if (!base || address_space_read(&address_space_memory, base, MEMTXATTRS_UNSPECIFIED, pd,
                                    SGX_PT_ENTRIES * 4) != MEMTX_OK) {
        return map;
    }
    for (uint32_t i = 0; i < SGX_PT_ENTRIES; i++) {
        uint32_t pde = le32_to_cpu(pd[i]);

        /* same rules as sgx_mmu_translate: valid, 4 kb pages only */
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

static bool sgx_dump_map(SGXDump *d, const SGXDumpPacket *p)
{
    GArray *map = sgx_dump_collect_map(p->pd);
    FILE *f = d->file;
    bool ok;

    if (d->map && d->map->len == map->len &&
        !memcmp(d->map->data, map->data, map->len * sizeof(uint32_t))) {
        g_array_free(map, true);
        return true;
    }
    if (d->map) {
        g_array_free(d->map, true);
    }
    d->map = map;
    ok = sgx_dump_put32(f, DUMP_MAP_MAGIC) && sgx_dump_put32(f, p->kick) &&
         sgx_dump_put32(f, map->len / 2);
    for (guint i = 0; ok && i < map->len; i++) {
        ok = sgx_dump_put32(f, g_array_index(map, uint32_t, i));
    }
    return ok;
}

/* writes the usse code pages that are new or changed since the last copy written */
static bool sgx_dump_code(SGXDump *d, const SGXDumpPacket *p)
{
    g_autoptr(GHashTable) visited = g_hash_table_new(NULL, NULL);
    g_autofree uint8_t *page = g_malloc(DUMP_PAGE);
    FILE *f = d->file;

    if (!d->pages) {
        d->pages = g_hash_table_new(NULL, NULL);
    }
    /* dump_bases starts zeroed, so a capture whose bases were never set has no base record */
    if (memcmp(d->bases, p->bases, sizeof(d->bases))) {
        memcpy(d->bases, p->bases, sizeof(d->bases));
        if (!(sgx_dump_put32(f, DUMP_BASE_MAGIC) && sgx_dump_put32(f, p->kick))) {
            return false;
        }
        for (int n = 0; n < SGX_DUMP_CODE_BASES; n++) {
            if (!sgx_dump_put32(f, d->bases[n])) {
                return false;
            }
        }
    }
    for (int n = 0; p->code && n < SGX_DUMP_CODE_BASES; n++) {
        uint32_t base = (p->bases[n] & USE_CODE_ADDR_MASK) << 7;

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
                !g_hash_table_add(visited, key) || !sgx_mmu_translate(p->pd, dva, &pa) ||
                sgx_mmu_read(p->pd, NULL, dva, page, DUMP_PAGE) != DUMP_PAGE) {
                continue;
            }
            crc = crc32c(0xffffffff, page, DUMP_PAGE);
            if (g_hash_table_lookup_extended(d->pages, key, NULL, &old) &&
                GPOINTER_TO_UINT(old) == crc) {
                continue;
            }
            g_hash_table_insert(d->pages, key, GUINT_TO_POINTER(crc));
            if (!(sgx_dump_put32(f, DUMP_PAGE_MAGIC) && sgx_dump_put32(f, p->kick) &&
                  sgx_dump_put32(f, dva) && sgx_dump_put32(f, (uint32_t)pa) &&
                  sgx_dump_put32(f, (uint32_t)(pa >> 32)) && fwrite(page, DUMP_PAGE, 1, f) == 1)) {
                return false;
            }
        }
    }
    return true;
}

/* every mapped page, after sgx_dump_map has refreshed dump_map; unreadable pages are left out */
static bool sgx_dump_full(SGXDump *d, const SGXDumpPacket *p)
{
    g_autofree uint8_t *page = g_malloc(DUMP_PAGE);
    FILE *f = d->file;
    guint pairs = d->map ? d->map->len / 2 : 0;
    uint32_t count = 0;
    long count_at;

    if (!(sgx_dump_put32(f, DUMP_FULL_MAGIC) && sgx_dump_put32(f, p->kick))) {
        return false;
    }
    /* the count is patched in afterwards since pages that fail to read are skipped */
    count_at = ftell(f);
    if (count_at < 0 || !sgx_dump_put32(f, 0)) {
        return false;
    }
    for (guint i = 0; i < pairs; i++) {
        uint32_t dva = g_array_index(d->map, uint32_t, i * 2);
        hwaddr pa;

        if (!sgx_mmu_translate(p->pd, dva, &pa) ||
            sgx_mmu_read(p->pd, NULL, dva, page, DUMP_PAGE) != DUMP_PAGE) {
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

static bool sgx_dump_regs(SGXDump *d, const SGXDumpPacket *p)
{
    FILE *f = d->file;
    bool ok;

    if (!p->regs || (d->regs && !memcmp(d->regs, p->regs, p->nregs * 4))) {
        return true;
    }
    g_free(d->regs);
    d->regs = g_memdup2(p->regs, p->nregs * 4);
    ok = sgx_dump_put32(f, DUMP_REGS_MAGIC) && sgx_dump_put32(f, p->kick) && sgx_dump_put32(f, p->nregs);
    for (uint32_t i = 0; ok && i < p->nregs; i++) {
        ok = sgx_dump_put32(f, d->regs[i]);
    }
    return ok;
}

void sgx_dump_packet(SGXDump *d, const SGXDumpPacket *p)
{
    g_autoptr(GArray) blocks = NULL;
    FILE *f;
    bool ok;

    if (!sgx_dump_open(d)) {
        return;
    }
    blocks = g_array_new(false, true, sizeof(SGXDumpBlock));
    g_array_set_clear_func(blocks, sgx_dump_block_clear);
    sgx_dump_capture(p->pd, blocks, p->packet, 0, p->size);
    /* breadth first: each level only scans the blocks the previous level added */
    for (guint start = 0, depth = 0; depth < d->depth && start < blocks->len; depth++) {
        guint end = blocks->len;

        for (guint i = start; i < end; i++) {
            SGXDumpBlock b = g_array_index(blocks, SGXDumpBlock, i);

            for (uint32_t off = 0; off + 4 <= b.len; off += 4) {
                uint32_t word = ldl_le_p(b.data + off);

                uint32_t type = word >> 28;

                if (word && !(word & 3)) {
                    sgx_dump_capture(p->pd, blocks, word, depth + 1,
                                     MIN(d->chase, DUMP_MAX_CHASE));
                }
                if (type == 4 || type == 6 || type == 7) {
                    sgx_dump_capture(p->pd, blocks, (word & 0x0fffffffu) << 4, depth + 1,
                                     MIN(d->chase, DUMP_MAX_CHASE));
                }
            }
        }
        start = end;
    }

    f = d->file;
    ok = sgx_dump_regs(d, p) && sgx_dump_map(d, p) && sgx_dump_code(d, p) && (!p->full || sgx_dump_full(d, p)) &&
         sgx_dump_put32(f, DUMP_RECORD_MAGIC) && sgx_dump_put32(f, p->kind) && sgx_dump_put32(f, p->kick) &&
         sgx_dump_put32(f, p->packet) && sgx_dump_put32(f, blocks->len);
    for (guint i = 0; ok && i < blocks->len; i++) {
        SGXDumpBlock *b = &g_array_index(blocks, SGXDumpBlock, i);

        ok = sgx_dump_put32(f, b->dva) && sgx_dump_put32(f, b->depth) &&
             sgx_dump_put32(f, (uint32_t)b->pa) && sgx_dump_put32(f, (uint32_t)(b->pa >> 32)) &&
             sgx_dump_put32(f, b->len) && (!b->len || fwrite(b->data, b->len, 1, f) == 1);
    }
    /* flushed per record so a capture stays readable when the boot is killed */
    if (!ok || fflush(f)) {
        sgx_dump_fail(d, "write");
    }
}

void sgx_dump_close(SGXDump *d)
{
    g_free(d->regs);
    d->regs = NULL;
    if (d->map) {
        g_array_free(d->map, true);
        d->map = NULL;
    }
    if (d->pages) {
        g_hash_table_destroy(d->pages);
        d->pages = NULL;
    }
    if (d->file) {
        fclose(d->file);
        d->file = NULL;
    }
}
