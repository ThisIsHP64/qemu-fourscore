/*
 * fourscore s5l8930 vxd375 message capture
 *
 * the command buffers AppleVXD375 builds for the firmware are register streams and bitstream dma
 * records whose exact layout for this firmware build is reversed from captures. with the "dump"
 * property set, every to-firmware message is appended to that file together with the memory its
 * words point at, followed two levels deep through the core's mmu.
 *
 * file layout, all little endian:
 *   file header   "VXDDUMP1"
 *   record        u32 magic 'VXDM', u32 message number (from 1), u32 page directory, u32 word count,
 *                 the message words, u32 block count, then the blocks
 *   block         u32 device address of the first byte, u32 depth (1 = named by the message, 2 = named
 *                 by a depth 1 block), u32 device address that named it, u64 physical address of the
 *                 first byte, u32 length, then the bytes (cut short at the first unmapped page)
 * a block starts up to 64 bytes before the address that named it, so the bytes just ahead of a
 * bitstream pointer (the nal unit's length prefix and header) are in the capture too.
 * with the vxd kernel patch, word 3 of a render message is the in-kernel decoder object: it is
 * captured from kernel virtual memory as depth 3, and every kernel pointer inside it as depth 4.
 * these blocks carry kernel virtual addresses and a physical address of all ones.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "hw/arm/s5l8930/vxd375.h"

#define VXD_DUMP_MAGIC_RECORD   0x4d445856u     /* 'VXDM' */
#define VXD_DUMP_LOOKBACK       0x40u
#define VXD_DUMP_MAX_BLOCKS     256u
#define VXD_DUMP_MMU_DIR        0x694
#define VXD_MSG_RENDER          0x81
#define VXD_DUMP_KERNEL_PA      UINT64_MAX
#define VXD_DUMP_OBJECT_LEN     0x3000u
#define VXD_DUMP_POINTEE_LEN    0x400u
/* kernel heap and kext addresses; user and device space lie below */
#define VXD_DUMP_KVA_MIN        0x80000000u

typedef struct VXDDumpBlock {
    uint32_t dva;
    uint32_t depth;
    uint32_t named_by;
    uint64_t pa;
    uint32_t len;
    uint8_t *data;
} VXDDumpBlock;

static bool vxd_dump_open(S5L8930VXDState *s)
{
    if (s->dump_file) {
        return true;
    }
    if (!s->dump_path || s->dump_failed) {
        return false;
    }
    s->dump_file = fopen(s->dump_path, "wb");
    if (!s->dump_file || fwrite("VXDDUMP1", 8, 1, s->dump_file) != 1) {
        qemu_log_mask(LOG_GUEST_ERROR, "s5l8930-vxd375: cannot write the dump %s: %s\n", s->dump_path,
                      strerror(errno));
        if (s->dump_file) {
            fclose(s->dump_file);
            s->dump_file = NULL;
        }
        s->dump_failed = true;
        return false;
    }
    return true;
}

static bool vxd_dump_seen(GArray *blocks, uint32_t dva)
{
    for (guint i = 0; i < blocks->len; i++) {
        VXDDumpBlock *b = &g_array_index(blocks, VXDDumpBlock, i);

        if (dva >= b->dva && dva < b->dva + b->len) {
            return true;
        }
    }
    return false;
}

/* captures the memory around dva if it is mapped and not already inside a captured block */
static void vxd_dump_capture(S5L8930VXDState *s, uint32_t pd, GArray *blocks, uint32_t dva, uint32_t depth,
                             uint32_t named_by)
{
    VXDDumpBlock b = { .depth = depth, .named_by = named_by };
    hwaddr pa;

    if (blocks->len >= VXD_DUMP_MAX_BLOCKS || vxd_dump_seen(blocks, dva) ||
        !s5l8930_vxd_translate(pd, dva, &pa)) {
        return;
    }
    b.dva = dva;
    if (dva >= VXD_DUMP_LOOKBACK && s5l8930_vxd_translate(pd, dva - VXD_DUMP_LOOKBACK, &pa)) {
        b.dva = dva - VXD_DUMP_LOOKBACK;
    }
    if (!s5l8930_vxd_translate(pd, b.dva, &pa)) {
        return;
    }
    b.pa = pa;
    b.data = g_malloc(s->dump_chase + VXD_DUMP_LOOKBACK);
    b.len = s5l8930_vxd_read(pd, b.dva, b.data, s->dump_chase + VXD_DUMP_LOOKBACK);
    if (!b.len) {
        g_free(b.data);
        return;
    }
    g_array_append_val(blocks, b);
}

/* captures len bytes of kernel virtual memory at va unless already captured */
static void vxd_dump_capture_kernel(GArray *blocks, uint32_t va, uint32_t len, uint32_t depth,
                                    uint32_t named_by)
{
    VXDDumpBlock b = { .dva = va, .depth = depth, .named_by = named_by, .pa = VXD_DUMP_KERNEL_PA };

    if (blocks->len >= VXD_DUMP_MAX_BLOCKS || va < VXD_DUMP_KVA_MIN || (va & 3)) {
        return;
    }
    for (guint i = 0; i < blocks->len; i++) {
        VXDDumpBlock *o = &g_array_index(blocks, VXDDumpBlock, i);

        if (o->pa == VXD_DUMP_KERNEL_PA && va >= o->dva && va < o->dva + o->len) {
            return;
        }
    }
    b.data = g_malloc(len);
    b.len = s5l8930_vxd_read_kernel(va, b.data, len);
    if (!b.len) {
        g_free(b.data);
        return;
    }
    g_array_append_val(blocks, b);
}

static bool vxd_dump_u32(FILE *f, uint32_t v)
{
    v = cpu_to_le32(v);
    return fwrite(&v, 4, 1, f) == 1;
}

static bool vxd_dump_u64(FILE *f, uint64_t v)
{
    v = cpu_to_le64(v);
    return fwrite(&v, 8, 1, f) == 1;
}

void s5l8930_vxd_dump_message(S5L8930VXDState *s, const uint32_t *msg, uint32_t words)
{
    uint32_t pd = s->regs[VXD_DUMP_MMU_DIR / 4];
    GArray *blocks;
    guint level1;
    bool ok;

    if (!vxd_dump_open(s)) {
        return;
    }
    /* a render message carries the page directory it was built against */
    if (((msg[0] >> 8) & 0xff) == VXD_MSG_RENDER && words > 1 && (msg[1] & ~0xfffu)) {
        pd = msg[1] & ~0xfffu;
    }
    blocks = g_array_new(false, true, sizeof(VXDDumpBlock));
    for (uint32_t i = 1; i < words; i++) {
        vxd_dump_capture(s, pd, blocks, msg[i], 1, msg[i]);
    }
    level1 = blocks->len;
    for (guint i = 0; i < level1; i++) {
        VXDDumpBlock *b = &g_array_index(blocks, VXDDumpBlock, i);
        uint32_t len = b->len, base = b->dva;
        uint8_t *data = b->data;

        for (uint32_t off = 0; off + 4 <= len; off += 4) {
            vxd_dump_capture(s, pd, blocks, ldl_le_p(data + off), 2, base + off);
        }
    }
    if (((msg[0] >> 8) & 0xff) == VXD_MSG_RENDER && words > 3 && msg[3] >= VXD_DUMP_KVA_MIN) {
        guint object = blocks->len;

        vxd_dump_capture_kernel(blocks, msg[3], VXD_DUMP_OBJECT_LEN, 3, msg[3]);
        if (blocks->len > object) {
            VXDDumpBlock *b = &g_array_index(blocks, VXDDumpBlock, object);
            uint32_t len = b->len, base = b->dva;
            uint8_t *data = g_memdup2(b->data, len);

            for (uint32_t off = 0; off + 4 <= len; off += 4) {
                vxd_dump_capture_kernel(blocks, ldl_le_p(data + off), VXD_DUMP_POINTEE_LEN, 4, base + off);
            }
            g_free(data);
        }
    }

    ok = vxd_dump_u32(s->dump_file, VXD_DUMP_MAGIC_RECORD) && vxd_dump_u32(s->dump_file, s->messages) &&
         vxd_dump_u32(s->dump_file, pd) && vxd_dump_u32(s->dump_file, words);
    for (uint32_t i = 0; ok && i < words; i++) {
        ok = vxd_dump_u32(s->dump_file, msg[i]);
    }
    ok = ok && vxd_dump_u32(s->dump_file, blocks->len);
    for (guint i = 0; i < blocks->len; i++) {
        VXDDumpBlock *b = &g_array_index(blocks, VXDDumpBlock, i);

        ok = ok && vxd_dump_u32(s->dump_file, b->dva) && vxd_dump_u32(s->dump_file, b->depth) &&
             vxd_dump_u32(s->dump_file, b->named_by) && vxd_dump_u64(s->dump_file, b->pa) &&
             vxd_dump_u32(s->dump_file, b->len) && fwrite(b->data, b->len, 1, s->dump_file) == 1;
        g_free(b->data);
    }
    g_array_free(blocks, true);
    if (ok) {
        ok = fflush(s->dump_file) == 0;
    }
    if (!ok) {
        qemu_log_mask(LOG_GUEST_ERROR, "s5l8930-vxd375: writing the dump failed, capture stopped\n");
        s5l8930_vxd_dump_close(s);
        s->dump_failed = true;
    }
}

void s5l8930_vxd_dump_close(S5L8930VXDState *s)
{
    if (s->dump_file) {
        fclose(s->dump_file);
        s->dump_file = NULL;
    }
}
