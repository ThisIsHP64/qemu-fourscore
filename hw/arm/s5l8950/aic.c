/*
 * fourscore s5l8950x apple interrupt controller, revision 1
 *
 * the registers are the ones AppleInterruptController uses in ios 7.0.6 (kext at 0x80b4b000):
 *   0x0004 info     bits 9:0 number of interrupts, bits 20:16 number of cores less one
 *   0x0010 config   bit 0 enables the outputs
 *   0x0020 0x0028   24 mhz timebase, low and high word
 *   0x2000 whoami   index of the core that reads it
 *   0x3000 + 4n     cores that interrupt n goes to, one bit each
 *   0x4000 0x4080   software request set and clear, one bit per interrupt
 *   0x4100 0x4180   mask set and clear; both read the mask, which the driver saves and restores
 *   0x4200          input lines
 * every core also has a window, at 0x5000 + 0x80 * core and at 0x2000 for the core that asks:
 *   +0x04 event     type << 16 | number; type 1 is an interrupt, type 4 is from a processor, with number
 *                   1 when another core sent it and 2 when the core sent it to itself
 *   +0x08 +0x0c     processor interrupt send and clear; bit n is core n to send and "from another core"
 *                   in bit 0 to clear, and bit 31 is the core itself in both
 *   +0x10 config    bit 0 runs the local timer; bit 1 sends it to irq instead of fiq, and bit 3 does the
 *                   same for the software event
 *   +0x14 count     the local timer counts down from here at 24 mhz
 *   +0x18 status    bit 0 is set when the count ends, write 1 to clear
 *   +0x1c +0x20     set and clear: bit 0 is the software event and bit 1 the mask of the local timer
 *   +0x24 +0x28     processor interrupt mask set and clear, with the bits of the clear register
 * reading an event masks what it reports, and the driver unmasks it once it is handled.
 *
 * local events have type 7, with number 1 for the timer and 4 for the software event. only the iop uses
 * them: its firmware runs on the timer, and the kernel's nmi to it is the software event, which arrives
 * as a fiq. the application cores run on their own arm generic timers and never start this one, and the
 * kernel's driver panics on an event of that type. the meaning of the routing bits is read from what the
 * iop firmware does to them (0x21d8 in its image).
 *
 * the number of cores counts the helper cores too: 0 and 1 are the application cores, 2 is the iop, and
 * 3 is the one in the audio engine. the driver ignores an nmi to a core beyond that number.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/bitops.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "qemu/timer.h"
#include "hw/core/cpu.h"
#include "hw/core/irq.h"
#include "hw/arm/s5l8950/aic.h"
#include "migration/vmstate.h"

#define AIC_INFO            0x0004
#define AIC_CONFIG          0x0010
#define AIC_TIME_LO         0x0020
#define AIC_TIME_HI         0x0028
#define AIC_WHOAMI          0x2000
#define AIC_ALIAS_WINDOW    0x2000
#define AIC_TARGET          0x3000
#define AIC_SW_SET          0x4000
#define AIC_SW_CLR          0x4080
#define AIC_MASK_SET        0x4100
#define AIC_MASK_CLR        0x4180
#define AIC_LINES           0x4200
#define AIC_CPU_WINDOW      0x5000
#define AIC_WINDOW_SIZE     0x80

#define WIN_EVENT           0x04
#define WIN_IPI_SET         0x08
#define WIN_IPI_CLR         0x0c
#define WIN_LOCAL_CONFIG    0x10
#define WIN_LOCAL_COUNT     0x14
#define WIN_LOCAL_STATUS    0x18
#define WIN_LOCAL_SET       0x1c
#define WIN_LOCAL_CLR       0x20
#define WIN_IPI_MASK_SET    0x24
#define WIN_IPI_MASK_CLR    0x28

#define CONFIG_ENABLE       (1u << 0)
#define IPI_OTHER           (1u << 0)
#define IPI_SELF            (1u << 31)
#define IPI_BITS            (IPI_OTHER | IPI_SELF)
#define EVENT_IRQ           (1u << 16)
#define EVENT_IPI           (4u << 16)
#define EVENT_LOCAL         (7u << 16)
#define EVENT_IPI_OTHER     1
#define EVENT_IPI_SELF      2
#define EVENT_LOCAL_TIMER   1
#define EVENT_LOCAL_SW      4

#define LOCAL_RUN           (1u << 0)
#define LOCAL_TIMER_IRQ     (1u << 1)
#define LOCAL_SW_IRQ        (1u << 3)
#define LOCAL_ENDED         (1u << 0)
#define LOCAL_SW            (1u << 0)
#define LOCAL_TIMER_MASK    (1u << 1)
#define LOCAL_BITS          (LOCAL_SW | LOCAL_TIMER_MASK)

#define AIC_TIMEBASE_HZ     24000000

/* the first interrupt waiting for a core, or -1 */
static int aic_pending_irq(S5L8950AICState *s, unsigned cpu)
{
    for (unsigned w = 0; w < S5L8950_AIC_WORDS; w++) {
        uint32_t active = (s->line[w] | s->sw[w]) & ~s->mask[w];

        while (active) {
            unsigned n = w * 32 + ctz32(active);

            if (s->target[n] & (1u << cpu)) {
                return n;
            }
            active &= active - 1;
        }
    }
    return -1;
}

/* the local events of a core that go to its irq, or to its fiq */
static uint32_t aic_local_events(S5L8950AICState *s, unsigned cpu, bool fiq)
{
    uint32_t config = s->local_config[cpu];
    uint32_t events = 0;

    if ((s->local_status[cpu] & LOCAL_ENDED) && !(s->local_set[cpu] & LOCAL_TIMER_MASK) &&
        fiq == !(config & LOCAL_TIMER_IRQ)) {
        events |= 1u << EVENT_LOCAL_TIMER;
    }
    if ((s->local_set[cpu] & LOCAL_SW) && fiq == !(config & LOCAL_SW_IRQ)) {
        events |= 1u << EVENT_LOCAL_SW;
    }
    return events;
}

static void aic_update(S5L8950AICState *s)
{
    for (unsigned cpu = 0; cpu < S5L8950_AIC_CPUS; cpu++) {
        bool level = (s->config & CONFIG_ENABLE) &&
                     ((s->ipi_pending[cpu] & ~s->ipi_mask[cpu]) || aic_local_events(s, cpu, false) ||
                      aic_pending_irq(s, cpu) >= 0);

        qemu_set_irq(s->cpu_irq[cpu], level);
        qemu_set_irq(s->cpu_fiq[cpu], (s->config & CONFIG_ENABLE) && aic_local_events(s, cpu, true));
    }
}

static uint32_t aic_local_count(S5L8950AICState *s, unsigned cpu)
{
    int64_t left = s->local_deadline[cpu] - qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);

    if (!(s->local_config[cpu] & LOCAL_RUN)) {
        return s->local_count[cpu];
    }
    return left > 0 ? muldiv64(left, AIC_TIMEBASE_HZ, NANOSECONDS_PER_SECOND) : 0;
}

/* counts down from the stored count, starting now */
static void aic_local_start(S5L8950AICState *s, unsigned cpu)
{
    s->local_deadline[cpu] = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
                             muldiv64(s->local_count[cpu], NANOSECONDS_PER_SECOND, AIC_TIMEBASE_HZ);
    timer_mod(s->local_timer[cpu], s->local_deadline[cpu]);
}

static void aic_local_configure(S5L8950AICState *s, unsigned cpu, uint32_t v)
{
    uint32_t count = aic_local_count(s, cpu);
    bool was_running = s->local_config[cpu] & LOCAL_RUN;

    s->local_config[cpu] = v;
    if (was_running && !(v & LOCAL_RUN)) {
        s->local_count[cpu] = count;
        timer_del(s->local_timer[cpu]);
    } else if (!was_running && (v & LOCAL_RUN)) {
        aic_local_start(s, cpu);
    }
}

static void aic_local_timer(void *opaque)
{
    S5L8950AICState *s = opaque;
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);

    for (unsigned cpu = 0; cpu < S5L8950_AIC_CPUS; cpu++) {
        if ((s->local_config[cpu] & LOCAL_RUN) && !timer_pending(s->local_timer[cpu]) &&
            now >= s->local_deadline[cpu]) {
            s->local_status[cpu] |= LOCAL_ENDED;
        }
    }
    aic_update(s);
}

static void aic_set_irq(void *opaque, int n, int level)
{
    S5L8950AICState *s = opaque;

    s->line[n / 32] = deposit32(s->line[n / 32], n % 32, 1, level != 0);
    aic_update(s);
}

static uint32_t aic_take_event(S5L8950AICState *s, unsigned cpu)
{
    uint32_t ipi = s->ipi_pending[cpu] & ~s->ipi_mask[cpu];
    uint32_t local = aic_local_events(s, cpu, false);
    uint32_t event = 0;
    int n;

    if (!(s->config & CONFIG_ENABLE)) {
        return 0;
    }
    if (ipi) {
        bool other = ipi & IPI_OTHER;

        s->ipi_mask[cpu] |= other ? IPI_OTHER : IPI_SELF;
        event = EVENT_IPI | (other ? EVENT_IPI_OTHER : EVENT_IPI_SELF);
    } else if (local & (1u << EVENT_LOCAL_TIMER)) {
        s->local_set[cpu] |= LOCAL_TIMER_MASK;
        event = EVENT_LOCAL | EVENT_LOCAL_TIMER;
    } else if (local) {
        event = EVENT_LOCAL | EVENT_LOCAL_SW;
    } else if ((n = aic_pending_irq(s, cpu)) >= 0) {
        s->mask[n / 32] |= 1u << (n % 32);
        event = EVENT_IRQ | n;
    }
    aic_update(s);
    return event;
}

static void aic_send_ipi(S5L8950AICState *s, unsigned from, uint32_t value)
{
    if (value & IPI_SELF) {
        s->ipi_pending[from] |= IPI_SELF;
    }
    for (unsigned cpu = 0; cpu < S5L8950_AIC_CPUS; cpu++) {
        if (value & (1u << cpu)) {
            s->ipi_pending[cpu] |= IPI_OTHER;
        }
    }
}

/* the core doing the access; the monitor and qtest count as core 0 */
static unsigned aic_current_cpu(void)
{
    return current_cpu && current_cpu->cpu_index < S5L8950_AIC_CPUS ? current_cpu->cpu_index : 0;
}

/* splits an offset inside a core's window, seen directly or through the alias */
static bool aic_window(hwaddr offset, unsigned *cpu, hwaddr *reg)
{
    if (offset >= AIC_ALIAS_WINDOW && offset < AIC_ALIAS_WINDOW + AIC_WINDOW_SIZE) {
        *cpu = aic_current_cpu();
        *reg = offset - AIC_ALIAS_WINDOW;
        return true;
    }
    if (offset >= AIC_CPU_WINDOW &&
        offset < AIC_CPU_WINDOW + S5L8950_AIC_CPUS * AIC_WINDOW_SIZE) {
        *cpu = (offset - AIC_CPU_WINDOW) / AIC_WINDOW_SIZE;
        *reg = (offset - AIC_CPU_WINDOW) % AIC_WINDOW_SIZE;
        return true;
    }
    return false;
}

/* word index into one of the per interrupt bitmaps, or -1 when the offset is not in it */
static int aic_word(hwaddr offset, hwaddr base)
{
    return offset >= base && offset < base + 4 * S5L8950_AIC_WORDS ? (offset - base) / 4 : -1;
}

static uint64_t aic_read(void *opaque, hwaddr offset, unsigned size)
{
    S5L8950AICState *s = opaque;
    uint64_t now;
    unsigned cpu;
    hwaddr reg;
    int w;

    if (offset == AIC_WHOAMI) {
        return aic_current_cpu();
    }
    if (aic_window(offset, &cpu, &reg)) {
        switch (reg) {
        case WIN_EVENT:
            return aic_take_event(s, cpu);
        case WIN_IPI_SET:
        case WIN_IPI_CLR:
            return s->ipi_pending[cpu];
        case WIN_LOCAL_CONFIG:
            return s->local_config[cpu];
        case WIN_LOCAL_COUNT:
            return aic_local_count(s, cpu);
        case WIN_LOCAL_STATUS:
            return s->local_status[cpu];
        case WIN_LOCAL_SET:
        case WIN_LOCAL_CLR:
            return s->local_set[cpu];
        case WIN_IPI_MASK_SET:
        case WIN_IPI_MASK_CLR:
            return s->ipi_mask[cpu];
        default:
            break;
        }
    } else if (offset >= AIC_TARGET && offset < AIC_TARGET + 4 * S5L8950_AIC_IRQS) {
        return s->target[(offset - AIC_TARGET) / 4];
    } else if ((w = aic_word(offset, AIC_SW_SET)) >= 0 || (w = aic_word(offset, AIC_SW_CLR)) >= 0) {
        return s->sw[w];
    } else if ((w = aic_word(offset, AIC_MASK_SET)) >= 0 || (w = aic_word(offset, AIC_MASK_CLR)) >= 0) {
        return s->mask[w];
    } else if ((w = aic_word(offset, AIC_LINES)) >= 0) {
        return s->line[w];
    } else if (offset == AIC_INFO) {
        return (S5L8950_AIC_CPUS - 1) << 16 | S5L8950_AIC_IRQS;
    } else if (offset == AIC_CONFIG) {
        return s->config;
    } else if (offset == AIC_TIME_LO || offset == AIC_TIME_HI) {
        now = muldiv64(qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL), AIC_TIMEBASE_HZ, NANOSECONDS_PER_SECOND);
        return offset == AIC_TIME_LO ? (uint32_t)now : now >> 32;
    }
    qemu_log_mask(LOG_UNIMP, "s5l8950-aic: read 0x%04" HWADDR_PRIx "\n", offset);
    return 0;
}

static void aic_write(void *opaque, hwaddr offset, uint64_t value, unsigned size)
{
    S5L8950AICState *s = opaque;
    uint32_t v = value;
    unsigned cpu;
    hwaddr reg;
    int w;

    if (aic_window(offset, &cpu, &reg)) {
        switch (reg) {
        case WIN_IPI_SET:
            aic_send_ipi(s, cpu, v);
            break;
        case WIN_IPI_CLR:
            s->ipi_pending[cpu] &= ~v;
            break;
        case WIN_LOCAL_CONFIG:
            aic_local_configure(s, cpu, v);
            break;
        case WIN_LOCAL_COUNT:
            s->local_count[cpu] = v;
            if (s->local_config[cpu] & LOCAL_RUN) {
                aic_local_start(s, cpu);
            }
            break;
        case WIN_LOCAL_STATUS:
            s->local_status[cpu] &= ~v;
            break;
        case WIN_LOCAL_SET:
            s->local_set[cpu] |= v & LOCAL_BITS;
            break;
        case WIN_LOCAL_CLR:
            s->local_set[cpu] &= ~v;
            break;
        case WIN_IPI_MASK_SET:
            s->ipi_mask[cpu] |= v & IPI_BITS;
            break;
        case WIN_IPI_MASK_CLR:
            s->ipi_mask[cpu] &= ~v;
            break;
        default:
            goto unknown;
        }
    } else if (offset >= AIC_TARGET && offset < AIC_TARGET + 4 * S5L8950_AIC_IRQS) {
        s->target[(offset - AIC_TARGET) / 4] = v;
    } else if ((w = aic_word(offset, AIC_SW_SET)) >= 0) {
        s->sw[w] |= v;
    } else if ((w = aic_word(offset, AIC_SW_CLR)) >= 0) {
        s->sw[w] &= ~v;
    } else if ((w = aic_word(offset, AIC_MASK_SET)) >= 0) {
        s->mask[w] |= v;
    } else if ((w = aic_word(offset, AIC_MASK_CLR)) >= 0) {
        s->mask[w] &= ~v;
    } else if (offset == AIC_CONFIG) {
        s->config = v;
    } else {
        goto unknown;
    }
    aic_update(s);
    return;

unknown:
    qemu_log_mask(LOG_UNIMP, "s5l8950-aic: write 0x%04" HWADDR_PRIx " = 0x%08x\n", offset, v);
}

static const MemoryRegionOps aic_ops = {
    .read = aic_read,
    .write = aic_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = {
        .min_access_size = 4,
        .max_access_size = 4,
    },
};

/* the lines belong to the devices, so they stay as they are */
static void aic_reset_hold(Object *obj, ResetType type)
{
    S5L8950AICState *s = S5L8950_AIC(obj);

    /* the driver never enables the block, so iboot hands it over running with everything masked */
    s->config = CONFIG_ENABLE;
    memset(s->sw, 0, sizeof(s->sw));
    memset(s->mask, 0xff, sizeof(s->mask));
    memset(s->target, 0, sizeof(s->target));
    memset(s->local_config, 0, sizeof(s->local_config));
    for (unsigned cpu = 0; cpu < S5L8950_AIC_CPUS; cpu++) {
        s->ipi_pending[cpu] = 0;
        s->ipi_mask[cpu] = IPI_BITS;
        s->local_set[cpu] = LOCAL_TIMER_MASK;
        s->local_status[cpu] = 0;
        s->local_count[cpu] = 0;
        s->local_deadline[cpu] = 0;
        timer_del(s->local_timer[cpu]);
    }
}

static void aic_reset_exit(Object *obj, ResetType type)
{
    aic_update(S5L8950_AIC(obj));
}

static void aic_init(Object *obj)
{
    S5L8950AICState *s = S5L8950_AIC(obj);

    memory_region_init_io(&s->iomem, obj, &aic_ops, s, "s5l8950-aic", S5L8950_AIC_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->iomem);
    for (unsigned cpu = 0; cpu < S5L8950_AIC_CPUS; cpu++) {
        sysbus_init_irq(SYS_BUS_DEVICE(obj), &s->cpu_irq[cpu]);
        s->local_timer[cpu] = timer_new_ns(QEMU_CLOCK_VIRTUAL, aic_local_timer, s);
    }
    qdev_init_gpio_out_named(DEVICE(obj), s->cpu_fiq, "fiq", S5L8950_AIC_CPUS);
    qdev_init_gpio_in(DEVICE(obj), aic_set_irq, S5L8950_AIC_IRQS);
}

static void aic_finalize(Object *obj)
{
    for (unsigned cpu = 0; cpu < S5L8950_AIC_CPUS; cpu++) {
        timer_free(S5L8950_AIC(obj)->local_timer[cpu]);
    }
}

static const VMStateDescription aic_vmstate = {
    .name = "s5l8950-aic",
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32(config, S5L8950AICState),
        VMSTATE_UINT32_ARRAY(line, S5L8950AICState, S5L8950_AIC_WORDS),
        VMSTATE_UINT32_ARRAY(sw, S5L8950AICState, S5L8950_AIC_WORDS),
        VMSTATE_UINT32_ARRAY(mask, S5L8950AICState, S5L8950_AIC_WORDS),
        VMSTATE_UINT32_ARRAY(target, S5L8950AICState, S5L8950_AIC_IRQS),
        VMSTATE_UINT32_ARRAY(ipi_pending, S5L8950AICState, S5L8950_AIC_CPUS),
        VMSTATE_UINT32_ARRAY(ipi_mask, S5L8950AICState, S5L8950_AIC_CPUS),
        VMSTATE_UINT32_ARRAY(local_config, S5L8950AICState, S5L8950_AIC_CPUS),
        VMSTATE_UINT32_ARRAY(local_set, S5L8950AICState, S5L8950_AIC_CPUS),
        VMSTATE_UINT32_ARRAY(local_status, S5L8950AICState, S5L8950_AIC_CPUS),
        VMSTATE_UINT32_ARRAY(local_count, S5L8950AICState, S5L8950_AIC_CPUS),
        VMSTATE_INT64_ARRAY(local_deadline, S5L8950AICState, S5L8950_AIC_CPUS),
        VMSTATE_TIMER_PTR_ARRAY(local_timer, S5L8950AICState, S5L8950_AIC_CPUS),
        VMSTATE_END_OF_LIST()
    },
};

static void aic_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    ResettableClass *rc = RESETTABLE_CLASS(klass);

    rc->phases.hold = aic_reset_hold;
    rc->phases.exit = aic_reset_exit;
    dc->vmsd = &aic_vmstate;
    dc->user_creatable = false;
}

static const TypeInfo aic_info = {
    .name = TYPE_S5L8950_AIC,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(S5L8950AICState),
    .instance_init = aic_init,
    .instance_finalize = aic_finalize,
    .class_init = aic_class_init,
};

static void aic_register_types(void)
{
    type_register_static(&aic_info);
}

type_init(aic_register_types)
