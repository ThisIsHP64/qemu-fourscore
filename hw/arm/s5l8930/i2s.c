/*
 * fourscore s5l8930 i2s controller
 *
 * the ios 5.1.1 AppleSamsungI2S kext (kernelcache 0x80a55000) starts an
 * interface by writing 0x20, 0x30 or 0x34 to the control register at offset 0
 * (and 0x300 to offset 0x410 in one mode), then polls control bit 1 every 10 us
 * with interrupts toggled around each delay, forever if it never sets. that bit
 * is therefore hardware status for "interface running", and it is the only
 * register the driver ever waits on. everything else is configuration the driver
 * writes and reads back, so the block is a word register file plus that bit.
 * samples are not moved: nothing consumes or produces audio data yet.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "migration/vmstate.h"
#include "hw/arm/s5l8930/i2s.h"

#define I2S_CONTROL         0x00
#define I2S_CONTROL_RUNNING (1u << 1)

static uint64_t i2s_read(void *opaque, hwaddr offset, unsigned size)
{
    S5L8930I2SState *s = opaque;
    uint32_t v = s->regs[offset / 4];

    /* the interface reports running as soon as any mode has been programmed */
    if (offset == I2S_CONTROL && (v & ~I2S_CONTROL_RUNNING)) {
        v |= I2S_CONTROL_RUNNING;
    }
    qemu_log_mask(LOG_UNIMP, "s5l8930-i2s: read  0x%03" HWADDR_PRIx " = 0x%08x\n",
                  offset, v);
    return v;
}

static void i2s_write(void *opaque, hwaddr offset, uint64_t value, unsigned size)
{
    S5L8930I2SState *s = opaque;

    qemu_log_mask(LOG_UNIMP, "s5l8930-i2s: write 0x%03" HWADDR_PRIx " = 0x%08" PRIx64 "\n",
                  offset, value);
    /* the running bit is status, never stored from the host side */
    if (offset == I2S_CONTROL) {
        value &= ~I2S_CONTROL_RUNNING;
    }
    s->regs[offset / 4] = value;
}

static const MemoryRegionOps i2s_ops = {
    .read = i2s_read,
    .write = i2s_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = {
        .min_access_size = 4,
        .max_access_size = 4,
    },
};

static void i2s_reset_hold(Object *obj, ResetType type)
{
    S5L8930I2SState *s = S5L8930_I2S(obj);

    memset(s->regs, 0, sizeof(s->regs));
}

static void i2s_init(Object *obj)
{
    S5L8930I2SState *s = S5L8930_I2S(obj);

    memory_region_init_io(&s->iomem, obj, &i2s_ops, s, "s5l8930-i2s", S5L8930_I2S_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->iomem);
}

static const VMStateDescription i2s_vmstate = {
    .name = TYPE_S5L8930_I2S,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32_ARRAY(regs, S5L8930I2SState, S5L8930_I2S_SIZE / 4),
        VMSTATE_END_OF_LIST()
    },
};

static void i2s_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    ResettableClass *rc = RESETTABLE_CLASS(klass);

    rc->phases.hold = i2s_reset_hold;
    dc->vmsd = &i2s_vmstate;
    dc->user_creatable = false;
}

static const TypeInfo i2s_info = {
    .name = TYPE_S5L8930_I2S,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(S5L8930I2SState),
    .instance_init = i2s_init,
    .class_init = i2s_class_init,
};

static void i2s_register_types(void)
{
    type_register_static(&i2s_info);
}

type_init(i2s_register_types)
