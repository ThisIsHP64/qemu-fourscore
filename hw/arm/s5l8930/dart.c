/*
 * fourscore s5l8930 dart
 *
 * the iommu between a group of bus masters (dart2: clcd, rgbout, scaler) and dram. the layout comes from
 * the 9b208 kernel driver (0x808ab000 region) as seen with -d unimp:
 *   +0x00 command: bits 31:22 a device address, bits 9:8 the stream, bits 3:0 the operation. 5 stores the
 *         data register as the first level entry of that address's 4 mb slot, 2 flushes the tlb. the
 *         driver polls this register until the busy bits clear; the model finishes every command at once.
 *   +0x08 command data: a first level entry, second level table physical address | 1 for valid
 *   +0x0c translation enable, one byte per stream (bit 7). the driver keeps stream 0 of dart2 in bypass
 *         while iboot's framebuffer is still scanning out and turns it on once its own mappings exist.
 *   +0x10, +0x18, +0x1000..: interrupt and error setup, stored only
 * a second level table is 1024 little endian words in dram, one per 4 kb page, holding the physical
 * page address; a zero word is unmapped. tables are read on every lookup, so no tlb state is kept and a
 * flush has nothing to drop.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "migration/vmstate.h"
#include "system/address-spaces.h"
#include "hw/arm/s5l8930/dart.h"

#define DART_CMD            0x00
#define DART_CMD_DATA       0x08
#define DART_ENABLE         0x0c
#define DART_CMD_OP_MASK    0xf
#define DART_CMD_SET_L1     5
#define DART_CMD_FLUSH      2
#define DART_CMD_SID_SHIFT  8
#define DART_CMD_SID_MASK   0x3
#define DART_L1_SHIFT       22
#define DART_L1_VALID       (1u << 0)
#define DART_L2_INDEX_MASK  0x3ff
#define DART_PAGE_MASK      (S5L8930_DART_PAGE_SIZE - 1)
#define DART_STREAM_ON(r, sid) (((r) >> (8 * (sid) + 7)) & 1)

bool s5l8930_dart_translate(S5L8930DartState *s, unsigned sid, uint32_t dva, hwaddr *pa)
{
    uint32_t slot = dva >> DART_L1_SHIFT;
    uint32_t l1, pte;
    MemTxResult res;

    if (sid >= S5L8930_DART_STREAMS) {
        return false;
    }
    if (!DART_STREAM_ON(s->regs[DART_ENABLE / 4], sid)) {
        *pa = dva;
        return true;
    }
    if (slot >= S5L8930_DART_L1_ENTRIES) {
        return false;
    }
    l1 = s->l1[sid][slot];
    if (!(l1 & DART_L1_VALID)) {
        return false;
    }
    pte = address_space_ldl_le(&address_space_memory,
                               (l1 & ~DART_PAGE_MASK) + ((dva >> 12) & DART_L2_INDEX_MASK) * 4,
                               MEMTXATTRS_UNSPECIFIED, &res);
    if (res != MEMTX_OK || !pte) {
        return false;
    }
    *pa = (pte & ~DART_PAGE_MASK) | (dva & DART_PAGE_MASK);
    return true;
}

static void dart_command(S5L8930DartState *s, uint32_t cmd)
{
    unsigned sid = (cmd >> DART_CMD_SID_SHIFT) & DART_CMD_SID_MASK;

    switch (cmd & DART_CMD_OP_MASK) {
    case DART_CMD_SET_L1:
        s->l1[sid][cmd >> DART_L1_SHIFT & (S5L8930_DART_L1_ENTRIES - 1)] = s->regs[DART_CMD_DATA / 4];
        break;
    case DART_CMD_FLUSH:
        break;
    default:
        qemu_log_mask(LOG_UNIMP, "s5l8930-dart: command 0x%08x\n", cmd);
        break;
    }
}

static uint64_t dart_read(void *opaque, hwaddr offset, unsigned size)
{
    S5L8930DartState *s = opaque;

    /* commands complete immediately, so the busy poll sees an idle block */
    if (offset == DART_CMD) {
        return 0;
    }
    return s->regs[offset / 4];
}

static void dart_write(void *opaque, hwaddr offset, uint64_t value, unsigned size)
{
    S5L8930DartState *s = opaque;

    s->regs[offset / 4] = value;
    if (offset == DART_CMD) {
        dart_command(s, value);
    }
}

static const MemoryRegionOps dart_ops = {
    .read = dart_read,
    .write = dart_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = {
        .min_access_size = 4,
        .max_access_size = 4,
    },
};

static void dart_reset_hold(Object *obj, ResetType type)
{
    S5L8930DartState *s = S5L8930_DART(obj);

    memset(s->regs, 0, sizeof(s->regs));
    memset(s->l1, 0, sizeof(s->l1));
}

static void dart_init(Object *obj)
{
    S5L8930DartState *s = S5L8930_DART(obj);

    memory_region_init_io(&s->iomem, obj, &dart_ops, s, TYPE_S5L8930_DART, S5L8930_DART_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->iomem);
}

static const VMStateDescription dart_vmstate = {
    .name = TYPE_S5L8930_DART,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32_ARRAY(regs, S5L8930DartState, S5L8930_DART_REGS),
        VMSTATE_UINT32_2DARRAY(l1, S5L8930DartState, S5L8930_DART_STREAMS, S5L8930_DART_L1_ENTRIES),
        VMSTATE_END_OF_LIST()
    },
};

static void dart_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    ResettableClass *rc = RESETTABLE_CLASS(klass);

    rc->phases.hold = dart_reset_hold;
    dc->vmsd = &dart_vmstate;
    dc->user_creatable = false;
}

static const TypeInfo dart_info = {
    .name = TYPE_S5L8930_DART,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(S5L8930DartState),
    .instance_init = dart_init,
    .class_init = dart_class_init,
};

static void dart_register_types(void)
{
    type_register_static(&dart_info);
}

type_init(dart_register_types)
