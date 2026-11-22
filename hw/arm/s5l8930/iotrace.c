/*
 * fourscore s5l8930 catch all io tracer
 *
 * covers every io window that has no device model yet, so firmware that pokes an
 * unknown register is visible with its guest pc instead of silently reading zero.
 * enable with "-d unimp"; run with "-accel tcg,one-insn-per-tb=on" for exact pcs.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qapi/error.h"
#include "hw/core/qdev-properties.h"
#include "hw/core/cpu.h"
#include "hw/arm/s5l8930/iotrace.h"
#include "target/arm/cpu.h"

static uint32_t iotrace_guest_pc(void)
{
    if (!current_cpu) {
        return 0;
    }
    return ARM_CPU(current_cpu)->env.regs[15];
}

static void iotrace_flush_repeat(S5L8930IOTraceState *s)
{
    if (s->repeat) {
        qemu_log_mask(LOG_UNIMP, "%s: last access repeated %" PRIu64 " more times\n",
                      s->name, s->repeat);
        s->repeat = 0;
    }
}

static void iotrace_record(S5L8930IOTraceState *s, hwaddr addr, uint64_t value,
                           unsigned size, bool is_write)
{
    if (s->last_addr == addr && s->last_value == value &&
        s->last_is_write == is_write) {
        s->repeat++;
        return;
    }
    iotrace_flush_repeat(s);
    s->last_addr = addr;
    s->last_value = value;
    s->last_is_write = is_write;
    qemu_log_mask(LOG_UNIMP, "%s: %s%u 0x%08" HWADDR_PRIx " = 0x%08" PRIx64
                  " pc 0x%08x\n", s->name, is_write ? "write" : "read",
                  size * 8, addr, value, iotrace_guest_pc());
}

static uint64_t iotrace_read(void *opaque, hwaddr offset, unsigned size)
{
    S5L8930IOTraceState *s = opaque;

    iotrace_record(s, s->iomem.addr + offset, 0, size, false);
    return 0;
}

static void iotrace_write(void *opaque, hwaddr offset, uint64_t value,
                          unsigned size)
{
    S5L8930IOTraceState *s = opaque;

    iotrace_record(s, s->iomem.addr + offset, value, size, true);
}

static const MemoryRegionOps iotrace_ops = {
    .read = iotrace_read,
    .write = iotrace_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = {
        .min_access_size = 1,
        .max_access_size = 4,
    },
};

static void iotrace_realize(DeviceState *dev, Error **errp)
{
    S5L8930IOTraceState *s = S5L8930_IOTRACE(dev);

    if (!s->size) {
        error_setg(errp, "iotrace: size must be set");
        return;
    }
    if (!s->name) {
        s->name = g_strdup("iotrace");
    }
    /* an impossible initial address so the very first access is always logged */
    s->last_addr = (hwaddr)-1;
    memory_region_init_io(&s->iomem, OBJECT(s), &iotrace_ops, s, s->name,
                          s->size);
    sysbus_init_mmio(SYS_BUS_DEVICE(s), &s->iomem);
}

static void iotrace_unrealize(DeviceState *dev)
{
    iotrace_flush_repeat(S5L8930_IOTRACE(dev));
}

static const Property iotrace_properties[] = {
    DEFINE_PROP_STRING("name", S5L8930IOTraceState, name),
    DEFINE_PROP_UINT64("size", S5L8930IOTraceState, size, 0),
};

static void iotrace_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    dc->realize = iotrace_realize;
    dc->unrealize = iotrace_unrealize;
    device_class_set_props(dc, iotrace_properties);
    dc->user_creatable = false;
}

static const TypeInfo iotrace_info = {
    .name = TYPE_S5L8930_IOTRACE,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(S5L8930IOTraceState),
    .class_init = iotrace_class_init,
};

static void iotrace_register_types(void)
{
    type_register_static(&iotrace_info);
}

type_init(iotrace_register_types)
