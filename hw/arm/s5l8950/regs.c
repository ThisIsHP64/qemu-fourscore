/*
 * fourscore s5l8950 register storage, see the header
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qapi/error.h"
#include "qemu/log.h"
#include "hw/arm/s5l8950/regs.h"
#include "hw/core/qdev-properties.h"
#include "migration/vmstate.h"

#define GO_BIT (1u << 0)

static uint64_t regs_read(void *opaque, hwaddr offset, unsigned size)
{
    return S5L8950_REGS(opaque)->regs[offset / 4];
}

static void regs_write(void *opaque, hwaddr offset, uint64_t value, unsigned size)
{
    S5L8950RegsState *s = opaque;
    unsigned n = offset / 4;

    qemu_log_mask(LOG_UNIMP, "%s: write 0x%03x = 0x%08x\n", s->name, (unsigned)offset, (unsigned)value);
    if (n < 32 && (s->go_registers & (1u << n))) {
        value &= ~(uint64_t)GO_BIT;
    }
    s->regs[n] = value;
}

static const MemoryRegionOps regs_ops = {
    .read = regs_read,
    .write = regs_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.min_access_size = 4,
    .valid.max_access_size = 4,
};

static void regs_reset_hold(Object *obj, ResetType type)
{
    S5L8950RegsState *s = S5L8950_REGS(obj);

    memset(s->regs, 0, sizeof(s->regs));
}

static void regs_realize(DeviceState *dev, Error **errp)
{
    S5L8950RegsState *s = S5L8950_REGS(dev);

    if (!s->name) {
        error_setg(errp, "s5l8950-regs: name must be set");
        return;
    }
    memory_region_init_io(&s->iomem, OBJECT(dev), &regs_ops, s, s->name, S5L8950_REGS_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(dev), &s->iomem);
}

static const VMStateDescription regs_vmstate = {
    .name = TYPE_S5L8950_REGS,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32_ARRAY(regs, S5L8950RegsState, S5L8950_REGS_SIZE / 4),
        VMSTATE_END_OF_LIST()
    },
};

static const Property regs_properties[] = {
    DEFINE_PROP_STRING("name", S5L8950RegsState, name),
    DEFINE_PROP_UINT32("go-registers", S5L8950RegsState, go_registers, 0),
};

static void regs_class_init(ObjectClass *oc, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(oc);

    dc->realize = regs_realize;
    dc->vmsd = &regs_vmstate;
    RESETTABLE_CLASS(oc)->phases.hold = regs_reset_hold;
    device_class_set_props(dc, regs_properties);
}

static const TypeInfo regs_info = {
    .name = TYPE_S5L8950_REGS,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(S5L8950RegsState),
    .class_init = regs_class_init,
};

static void regs_register_types(void)
{
    type_register_static(&regs_info);
}

type_init(regs_register_types)
