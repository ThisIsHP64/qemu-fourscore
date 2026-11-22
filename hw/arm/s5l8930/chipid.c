/*
 * fourscore s5l8930 chip id and fuse block
 *
 *   0x0 fuse word (see chipid.h for the fields iboot reads)
 *   0x4 fuse lock; the securerom writes bit 31 once it has sampled the fuses
 *   0x8 ecid low word, 0xc ecid high word
 *
 * the ecid is a per virtual device property. a real one is never needed: the
 * emulator generates its own, which keeps every virtual phone distinct without
 * borrowing an identity from real hardware.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "migration/vmstate.h"
#include "hw/core/qdev-properties.h"
#include "hw/arm/s5l8930/chipid.h"

#define CHIPID_FUSES    0x0
#define CHIPID_LOCK     0x4
#define CHIPID_ECID_LO  0x8
#define CHIPID_ECID_HI  0xc

/* production, secure, security domain 1, perf bin 2: what a retail iphone 4 reports */
#define CHIPID_RETAIL_FUSES (CHIPID_FUSE_PRODUCTION | CHIPID_FUSE_SECURE | \
                             (1u << CHIPID_FUSE_SDOM_SHIFT) | \
                             (2u << CHIPID_FUSE_PERF_SHIFT))

uint8_t s5l8930_chipid_perf_bin(const S5L8930ChipIDState *s)
{
    return (s->fuses >> CHIPID_FUSE_PERF_SHIFT) & CHIPID_FUSE_PERF_MASK;
}

static uint64_t chipid_read(void *opaque, hwaddr offset, unsigned size)
{
    S5L8930ChipIDState *s = opaque;

    switch (offset) {
    case CHIPID_FUSES:
        return s->fuses;
    case CHIPID_LOCK:
        return s->lock;
    case CHIPID_ECID_LO:
        return (uint32_t)s->ecid;
    case CHIPID_ECID_HI:
        return s->ecid >> 32;
    default:
        qemu_log_mask(LOG_UNIMP, "s5l8930-chipid: read 0x%" HWADDR_PRIx "\n", offset);
        return 0;
    }
}

static void chipid_write(void *opaque, hwaddr offset, uint64_t value, unsigned size)
{
    S5L8930ChipIDState *s = opaque;

    if (offset == CHIPID_LOCK) {
        /* the lock is sticky until reset, like a real fuse lock */
        s->lock |= value;
        return;
    }
    qemu_log_mask(LOG_GUEST_ERROR, "s5l8930-chipid: write to read only fuse 0x%"
                  HWADDR_PRIx "\n", offset);
}

static const MemoryRegionOps chipid_ops = {
    .read = chipid_read,
    .write = chipid_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = {
        .min_access_size = 4,
        .max_access_size = 4,
    },
};

static void chipid_reset_hold(Object *obj, ResetType type)
{
    S5L8930_CHIPID(obj)->lock = 0;
}

static void chipid_init(Object *obj)
{
    S5L8930ChipIDState *s = S5L8930_CHIPID(obj);

    memory_region_init_io(&s->iomem, obj, &chipid_ops, s, "s5l8930-chipid",
                          S5L8930_CHIPID_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->iomem);
}

static const Property chipid_properties[] = {
    DEFINE_PROP_UINT32("fuses", S5L8930ChipIDState, fuses, CHIPID_RETAIL_FUSES),
    DEFINE_PROP_UINT64("ecid", S5L8930ChipIDState, ecid, 0),
};

static const VMStateDescription chipid_vmstate = {
    .name = "s5l8930-chipid",
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32(lock, S5L8930ChipIDState),
        VMSTATE_END_OF_LIST()
    },
};

static void chipid_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    ResettableClass *rc = RESETTABLE_CLASS(klass);

    rc->phases.hold = chipid_reset_hold;
    device_class_set_props(dc, chipid_properties);
    dc->vmsd = &chipid_vmstate;
    dc->user_creatable = false;
}

static const TypeInfo chipid_info = {
    .name = TYPE_S5L8930_CHIPID,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(S5L8930ChipIDState),
    .instance_init = chipid_init,
    .class_init = chipid_class_init,
};

static void chipid_register_types(void)
{
    type_register_static(&chipid_info);
}

type_init(chipid_register_types)
