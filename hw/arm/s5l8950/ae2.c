/*
 * fourscore s5l8950x audio engine (ae2)
 *
 * a helper core with 192 KiB of its own memory, which decodes compressed audio. its firmware is part of the kernel's
 * cache. the registers are the ones AppleA5AE2 (kext at 0x80461000) and the firmware use in ios 7.0.6:
 *   mcs +0x04       bits 1:0 let the core run, 0 holds it in reset; bit 8 is set while audio port 6 is in use
 *   mcs +0x08       physical address of the firmware, which the core sees at address 0
 *   mcs +0x10 + 4n  which clock audio port n takes
 *   acs +0x00       clock setting; bit 16 reads as 1 while it changes, which is never here
 *   acs +0x10 + 4n  1 stops the clock of the registers of audio port n
 *   wgt             memory priorities, only stored
 * the application cores ("host") and the engine's core each have a page to interrupt the other with:
 *   +0x00 +0x10     inputs
 *   +0x04 +0x14     inputs that raise the irq, and the fiq
 *   +0x08 +0x18     add to them
 *   +0x0c +0x1c     remove from them
 *   +0x20           raises inputs of the other side
 *   +0x24           clears inputs of this side
 * input 4 is the doorbell and input 5 the kernel's nmi to the core. input 0 of the core is its timer, which has a page
 * of its own: +0x00 runs it and +0x04 counts down at 24 mhz. the input stays up from the end of the count until the
 * timer is stopped.
 *
 * the firmware turns its mmu on, and sleeps in wfi when idle.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qapi/error.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "hw/arm/s5l8950/ae2.h"
#include "hw/arm/s5l8950/s5l8950.h"
#include "hw/core/irq.h"
#include "hw/core/qdev-properties.h"
#include "migration/vmstate.h"

#define MCS_CONTROL         0x04
#define MCS_FIRMWARE        0x08
#define CONTROL_RUN         (1u << 0)

#define IRQ_BANK_SIZE       0x10
#define IRQ_BANKS_END       0x20
#define IRQ_STATUS          0x00
#define IRQ_ENABLE          0x04
#define IRQ_ENABLE_SET      0x08
#define IRQ_ENABLE_CLR      0x0c
#define IRQ_RAISE           0x20
#define IRQ_CLEAR           0x24
#define INPUT_TIMER         (1u << 0)

#define TIMER_CONTROL       0x00
#define TIMER_COUNT         0x04
#define TIMER_RUN           (1u << 0)

static void ae2_set_running(S5L8950AE2State *s, bool run)
{
    if (run && !s5l8950_helper_core_map(&s->core, s->mcs[MCS_FIRMWARE / 4])) {
        qemu_log_mask(LOG_GUEST_ERROR, "s5l8950-ae2: started with firmware at 0x%08x, outside dram\n",
                      s->mcs[MCS_FIRMWARE / 4]);
        return;
    }
    s5l8950_helper_core_run(&s->core, run);
}

static uint64_t ae2_mcs_read(void *opaque, hwaddr offset, unsigned size)
{
    return S5L8950_AE2(opaque)->mcs[offset / 4];
}

static void ae2_mcs_write(void *opaque, hwaddr offset, uint64_t value, unsigned size)
{
    S5L8950AE2State *s = opaque;
    uint32_t old = s->mcs[offset / 4];

    s->mcs[offset / 4] = value;
    if (offset == MCS_CONTROL && ((old ^ value) & CONTROL_RUN)) {
        ae2_set_running(s, value & CONTROL_RUN);
    }
}

static uint64_t ae2_acs_read(void *opaque, hwaddr offset, unsigned size)
{
    return S5L8950_AE2(opaque)->acs[offset / 4];
}

static void ae2_acs_write(void *opaque, hwaddr offset, uint64_t value, unsigned size)
{
    S5L8950_AE2(opaque)->acs[offset / 4] = value;
}

static uint64_t ae2_wgt_read(void *opaque, hwaddr offset, unsigned size)
{
    return S5L8950_AE2(opaque)->wgt[offset / 4];
}

static void ae2_wgt_write(void *opaque, hwaddr offset, uint64_t value, unsigned size)
{
    S5L8950_AE2(opaque)->wgt[offset / 4] = value;
}

static void ae2_update(S5L8950AE2Interrupts *side)
{
    for (int i = 0; i < ARRAY_SIZE(side->out); i++) {
        qemu_set_irq(side->out[i], (side->status & side->enable[i]) != 0);
    }
}

static uint64_t ae2_irq_read(void *opaque, hwaddr offset, unsigned size)
{
    S5L8950AE2Interrupts *side = opaque;

    if (offset < IRQ_BANKS_END) {
        switch (offset % IRQ_BANK_SIZE) {
        case IRQ_STATUS:
            return side->status;
        default:
            return side->enable[offset / IRQ_BANK_SIZE];
        }
    }
    qemu_log_mask(LOG_UNIMP, "s5l8950-ae2: %s read 0x%03x\n", side->iomem.name, (unsigned)offset);
    return 0;
}

static void ae2_irq_write(void *opaque, hwaddr offset, uint64_t value, unsigned size)
{
    S5L8950AE2Interrupts *side = opaque;
    S5L8950AE2State *s = side->ae2;
    S5L8950AE2Interrupts *other = &s->side[side == &s->side[AE2_SIDE_HOST] ? AE2_SIDE_CORE : AE2_SIDE_HOST];

    if (offset < IRQ_BANKS_END && offset % IRQ_BANK_SIZE == IRQ_ENABLE_SET) {
        side->enable[offset / IRQ_BANK_SIZE] |= value;
    } else if (offset < IRQ_BANKS_END && offset % IRQ_BANK_SIZE == IRQ_ENABLE_CLR) {
        side->enable[offset / IRQ_BANK_SIZE] &= ~value;
    } else if (offset == IRQ_RAISE) {
        other->status |= value;
        ae2_update(other);
        return;
    } else if (offset == IRQ_CLEAR) {
        side->status &= ~value;
    } else {
        qemu_log_mask(LOG_UNIMP, "s5l8950-ae2: %s write 0x%03x = 0x%08x\n", side->iomem.name, (unsigned)offset,
                      (unsigned)value);
        return;
    }
    ae2_update(side);
}

static void ae2_set_timer_input(S5L8950AE2State *s, bool level)
{
    S5L8950AE2Interrupts *core = &s->side[AE2_SIDE_CORE];

    core->status = level ? core->status | INPUT_TIMER : core->status & ~INPUT_TIMER;
    ae2_update(core);
}

static void ae2_timer_expired(void *opaque)
{
    ae2_set_timer_input(opaque, true);
}

static uint32_t ae2_timer_count(S5L8950AE2State *s)
{
    int64_t left = s->timer_deadline - qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);

    if (!(s->timer_control & TIMER_RUN)) {
        return s->timer_count;
    }
    return left > 0 ? muldiv64(left, S5L8950_TIMEBASE_HZ, NANOSECONDS_PER_SECOND) : 0;
}

static void ae2_timer_start(S5L8950AE2State *s)
{
    s->timer_deadline = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
                        muldiv64(s->timer_count, NANOSECONDS_PER_SECOND, S5L8950_TIMEBASE_HZ);
    ae2_set_timer_input(s, false);
    timer_mod(s->timer, s->timer_deadline);
}

static uint64_t ae2_timer_read(void *opaque, hwaddr offset, unsigned size)
{
    S5L8950AE2State *s = opaque;

    switch (offset) {
    case TIMER_CONTROL:
        return s->timer_control;
    case TIMER_COUNT:
        return ae2_timer_count(s);
    default:
        qemu_log_mask(LOG_UNIMP, "s5l8950-ae2: timer read 0x%03x\n", (unsigned)offset);
        return 0;
    }
}

static void ae2_timer_write(void *opaque, hwaddr offset, uint64_t value, unsigned size)
{
    S5L8950AE2State *s = opaque;
    uint32_t count;

    switch (offset) {
    case TIMER_CONTROL:
        count = ae2_timer_count(s);
        if (!(value & TIMER_RUN)) {
            timer_del(s->timer);
            s->timer_count = count;
            ae2_set_timer_input(s, false);
        } else if (!(s->timer_control & TIMER_RUN)) {
            ae2_timer_start(s);
        }
        s->timer_control = value;
        break;
    case TIMER_COUNT:
        s->timer_count = value;
        if (s->timer_control & TIMER_RUN) {
            ae2_timer_start(s);
        }
        break;
    default:
        qemu_log_mask(LOG_UNIMP, "s5l8950-ae2: timer write 0x%03x = 0x%08x\n", (unsigned)offset, (unsigned)value);
        break;
    }
}

#define AE2_OPS(block)                          \
    static const MemoryRegionOps block##_ops = { \
        .read = block##_read,                   \
        .write = block##_write,                 \
        .endianness = DEVICE_LITTLE_ENDIAN,     \
        .valid.min_access_size = 4,             \
        .valid.max_access_size = 4,             \
    }

AE2_OPS(ae2_mcs);
AE2_OPS(ae2_acs);
AE2_OPS(ae2_wgt);
AE2_OPS(ae2_irq);
AE2_OPS(ae2_timer);

static void ae2_reset_hold(Object *obj, ResetType type)
{
    S5L8950AE2State *s = S5L8950_AE2(obj);

    if (s->mcs[MCS_CONTROL / 4] & CONTROL_RUN) {
        ae2_set_running(s, false);
    }
    memset(s->mcs, 0, sizeof(s->mcs));
    memset(s->acs, 0, sizeof(s->acs));
    memset(s->wgt, 0, sizeof(s->wgt));
    for (int i = 0; i < AE2_SIDES; i++) {
        s->side[i].status = 0;
        memset(s->side[i].enable, 0, sizeof(s->side[i].enable));
    }
    timer_del(s->timer);
    s->timer_control = 0;
    s->timer_count = 0;
    s->timer_deadline = 0;
}

static void ae2_reset_exit(Object *obj, ResetType type)
{
    for (int i = 0; i < AE2_SIDES; i++) {
        ae2_update(&S5L8950_AE2(obj)->side[i]);
    }
}

static void ae2_realize(DeviceState *dev, Error **errp)
{
    S5L8950AE2State *s = S5L8950_AE2(dev);
    SysBusDevice *sbd = SYS_BUS_DEVICE(dev);
    Object *obj = OBJECT(dev);
    S5L8950AE2Interrupts *host = &s->side[AE2_SIDE_HOST];
    S5L8950AE2Interrupts *core = &s->side[AE2_SIDE_CORE];

    memory_region_init_io(&s->mcs_iomem, obj, &ae2_mcs_ops, s, "s5l8950-ae2-mcs", S5L8950_AE2_PAGE_SIZE);
    memory_region_init_io(&host->iomem, obj, &ae2_irq_ops, host, "s5l8950-ae2-host-irq", S5L8950_AE2_PAGE_SIZE);
    memory_region_init_io(&s->acs_iomem, obj, &ae2_acs_ops, s, "s5l8950-ae2-acs", S5L8950_AE2_PAGE_SIZE);
    memory_region_init_io(&s->wgt_iomem, obj, &ae2_wgt_ops, s, "s5l8950-ae2-wgt", S5L8950_AE2_WGT_SIZE);
    memory_region_init_io(&core->iomem, obj, &ae2_irq_ops, core, "s5l8950-ae2-core-irq", S5L8950_AE2_PAGE_SIZE);
    memory_region_init_io(&s->timer_iomem, obj, &ae2_timer_ops, s, "s5l8950-ae2-timer", S5L8950_AE2_PAGE_SIZE);
    if (!memory_region_init_ram(&s->sram, obj, "s5l8950-ae2-sram", S5L8950_AE2_SRAM_SIZE, errp)) {
        return;
    }
    sysbus_init_mmio(sbd, &s->mcs_iomem);
    sysbus_init_mmio(sbd, &host->iomem);
    sysbus_init_mmio(sbd, &s->acs_iomem);
    sysbus_init_mmio(sbd, &s->wgt_iomem);
    sysbus_init_mmio(sbd, &s->sram);
    sysbus_init_mmio(sbd, &core->iomem);
    sysbus_init_mmio(sbd, &s->timer_iomem);

    if (!s5l8950_helper_core_realize(&s->core, dev, S5L8950_AE2_CORE, errp)) {
        return;
    }
    core->out[0] = qdev_get_gpio_in(DEVICE(&s->core.cpu), ARM_CPU_IRQ);
    core->out[1] = qdev_get_gpio_in(DEVICE(&s->core.cpu), ARM_CPU_FIQ);
}

static void ae2_init(Object *obj)
{
    S5L8950AE2State *s = S5L8950_AE2(obj);

    s5l8950_helper_core_init(&s->core, obj);
    for (int i = 0; i < AE2_SIDES; i++) {
        s->side[i].ae2 = s;
    }
    for (int i = 0; i < ARRAY_SIZE(s->side[AE2_SIDE_HOST].out); i++) {
        sysbus_init_irq(SYS_BUS_DEVICE(obj), &s->side[AE2_SIDE_HOST].out[i]);
    }
    s->timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, ae2_timer_expired, s);
}

static void ae2_finalize(Object *obj)
{
    timer_free(S5L8950_AE2(obj)->timer);
}

static const Property ae2_properties[] = {
    DEFINE_PROP_LINK("dram", S5L8950AE2State, core.dram, TYPE_MEMORY_REGION, MemoryRegion *),
};

static int ae2_post_load(void *opaque, int version_id)
{
    S5L8950AE2State *s = opaque;

    s5l8950_helper_core_map(&s->core, s->mcs[MCS_FIRMWARE / 4]);
    return 0;
}

static const VMStateDescription ae2_interrupts_vmstate = {
    .name = "s5l8950-ae2-interrupts",
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32(status, S5L8950AE2Interrupts),
        VMSTATE_UINT32_ARRAY(enable, S5L8950AE2Interrupts, 2),
        VMSTATE_END_OF_LIST()
    },
};

static const VMStateDescription ae2_vmstate = {
    .name = "s5l8950-ae2",
    .version_id = 1,
    .minimum_version_id = 1,
    .post_load = ae2_post_load,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32_ARRAY(mcs, S5L8950AE2State, S5L8950_AE2_PAGE_SIZE / 4),
        VMSTATE_UINT32_ARRAY(acs, S5L8950AE2State, S5L8950_AE2_PAGE_SIZE / 4),
        VMSTATE_UINT32_ARRAY(wgt, S5L8950AE2State, S5L8950_AE2_WGT_SIZE / 4),
        VMSTATE_STRUCT_ARRAY(side, S5L8950AE2State, AE2_SIDES, 1, ae2_interrupts_vmstate, S5L8950AE2Interrupts),
        VMSTATE_TIMER_PTR(timer, S5L8950AE2State),
        VMSTATE_UINT32(timer_control, S5L8950AE2State),
        VMSTATE_UINT32(timer_count, S5L8950AE2State),
        VMSTATE_INT64(timer_deadline, S5L8950AE2State),
        VMSTATE_END_OF_LIST()
    },
};

static void ae2_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    ResettableClass *rc = RESETTABLE_CLASS(klass);

    dc->realize = ae2_realize;
    dc->vmsd = &ae2_vmstate;
    rc->phases.hold = ae2_reset_hold;
    rc->phases.exit = ae2_reset_exit;
    device_class_set_props(dc, ae2_properties);
    dc->user_creatable = false;
}

static const TypeInfo ae2_info = {
    .name = TYPE_S5L8950_AE2,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(S5L8950AE2State),
    .instance_init = ae2_init,
    .instance_finalize = ae2_finalize,
    .class_init = ae2_class_init,
};

static void ae2_register_types(void)
{
    type_register_static(&ae2_info);
}

type_init(ae2_register_types)
