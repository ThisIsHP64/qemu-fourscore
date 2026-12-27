/*
 * fourscore s5l8950x iop: the helper core that runs the embedded io firmware
 *
 * the registers are the ones AppleA5IOP writes in startCPU of ios 7.0.6 (0x80e5693c):
 *   +0x00  bit 0 lets the core run, 0 holds it in reset
 *   +0x04  physical address of the firmware, which the core sees at address 0
 *   +0x34  0x01ff01ff, or 0x03ff01ff when the device tree's iop-version is 1; its meaning is not known
 *
 * the firmware turns its mmu on at once. it maps the first megabyte, where its image is, and dram a
 * second time at 0xc0000000 without the cache, which is how it reaches the kernel's messages. its
 * interrupts and its timer come from the interrupt controller, where it is core 2. both doorbells are
 * software interrupts there: 3 rings the firmware and 2 rings the kernel. it sleeps in wfi when idle.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "hw/arm/s5l8950/iop.h"
#include "hw/arm/s5l8950/s5l8950.h"
#include "hw/core/qdev-properties.h"
#include "migration/vmstate.h"

#define IOP_CONTROL         0x00
#define IOP_FIRMWARE        0x04
#define CONTROL_RUN         (1u << 0)

static void iop_set_running(S5L8950IOPState *s, bool run)
{
    if (run && !s5l8950_helper_core_map(&s->core, s->regs[IOP_FIRMWARE / 4])) {
        qemu_log_mask(LOG_GUEST_ERROR, "s5l8950-iop: started with firmware at 0x%08x, outside dram\n",
                      s->regs[IOP_FIRMWARE / 4]);
        return;
    }
    s5l8950_helper_core_run(&s->core, run);
}

static uint64_t iop_read(void *opaque, hwaddr offset, unsigned size)
{
    S5L8950IOPState *s = opaque;

    return s->regs[offset / 4];
}

static void iop_write(void *opaque, hwaddr offset, uint64_t value, unsigned size)
{
    S5L8950IOPState *s = opaque;
    uint32_t old = s->regs[offset / 4];

    s->regs[offset / 4] = value;
    if (offset == IOP_CONTROL && ((old ^ value) & CONTROL_RUN)) {
        iop_set_running(s, value & CONTROL_RUN);
    }
}

static const MemoryRegionOps iop_ops = {
    .read = iop_read,
    .write = iop_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = {
        .min_access_size = 4,
        .max_access_size = 4,
    },
};

static void iop_reset_hold(Object *obj, ResetType type)
{
    S5L8950IOPState *s = S5L8950_IOP(obj);

    if (s->regs[IOP_CONTROL / 4] & CONTROL_RUN) {
        iop_set_running(s, false);
    }
    memset(s->regs, 0, sizeof(s->regs));
}

static void iop_init(Object *obj)
{
    S5L8950IOPState *s = S5L8950_IOP(obj);

    s5l8950_helper_core_init(&s->core, obj);
    memory_region_init_io(&s->iomem, obj, &iop_ops, s, "s5l8950-iop", S5L8950_IOP_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->iomem);
}

static void iop_realize(DeviceState *dev, Error **errp)
{
    s5l8950_helper_core_realize(&S5L8950_IOP(dev)->core, dev, S5L8950_IOP_CORE, errp);
}

static const Property iop_properties[] = {
    DEFINE_PROP_LINK("dram", S5L8950IOPState, core.dram, TYPE_MEMORY_REGION, MemoryRegion *),
};

static int iop_post_load(void *opaque, int version_id)
{
    S5L8950IOPState *s = opaque;

    s5l8950_helper_core_map(&s->core, s->regs[IOP_FIRMWARE / 4]);
    return 0;
}

static const VMStateDescription iop_vmstate = {
    .name = "s5l8950-iop",
    .version_id = 1,
    .minimum_version_id = 1,
    .post_load = iop_post_load,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32_ARRAY(regs, S5L8950IOPState, S5L8950_IOP_REGS),
        VMSTATE_END_OF_LIST()
    },
};

static void iop_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    ResettableClass *rc = RESETTABLE_CLASS(klass);

    dc->realize = iop_realize;
    rc->phases.hold = iop_reset_hold;
    dc->vmsd = &iop_vmstate;
    device_class_set_props(dc, iop_properties);
    dc->user_creatable = false;
}

static const TypeInfo iop_info = {
    .name = TYPE_S5L8950_IOP,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(S5L8950IOPState),
    .instance_init = iop_init,
    .class_init = iop_class_init,
};

static void iop_register_types(void)
{
    type_register_static(&iop_info);
}

type_init(iop_register_types)
