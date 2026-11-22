/*
 * fourscore s5l8930 interrupt controller: four arm pl192 vics
 *
 * apple firmware treats the four vics as independent banks rather than a daisy
 * chain: its handler scans each bank's irqstatus, reads that bank's vicaddress to
 * learn the line (vectaddr is programmed with the global irq number) and writes
 * vicaddress to finish. so each bank keeps its own pl192 priority state and the
 * cpu irq line is simply the or of all banks.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "migration/vmstate.h"
#include "hw/core/irq.h"
#include "hw/arm/s5l8930/vic.h"
#include "hw/core/qdev-properties.h"

#define VIC_IRQSTATUS       0x000
#define VIC_FIQSTATUS       0x004
#define VIC_RAWINTR         0x008
#define VIC_INTSELECT       0x00c
#define VIC_INTENABLE       0x010
#define VIC_INTENCLEAR      0x014
#define VIC_SOFTINT         0x018
#define VIC_SOFTINTCLEAR    0x01c
#define VIC_PROTECTION      0x020
#define VIC_SWPRIORITYMASK  0x024
#define VIC_PRIORITYDAISY   0x028
#define VIC_VECTADDR        0x100
#define VIC_VECTPRIORITY    0x200
#define VIC_ADDRESS         0xf00
#define VIC_ID_BASE         0xfe0

static const uint8_t vic_id[8] = { 0x92, 0x11, 0x04, 0x00, 0x0d, 0xf0, 0x05, 0xb1 };

/* lines 49 and 50 are the first two cdma channel interrupts, the ones being chased */
#define VIC_TRACE_LINES 0x60000u

/* bring up aid: traces what the guest handler does with one bank, capped so a storm cannot flood the log */
/* tracing starts at the first cdma line raise so earlier boot traffic does not eat the budget */
static bool vic_trace_armed;

static void vic_trace(const S5L8930VICState *s, unsigned bank, const char *what, uint32_t v)
{
    static unsigned budget = 400;

    if (s->debug && bank == s->debug_bank && vic_trace_armed && budget) {
        budget--;
        qemu_log("vic%u: %s 0x%08x\n", bank, what, v);
    }
}

static uint32_t vic_raw(const S5L8930VICBank *b)
{
    return b->level | b->soft;
}

/* lowest priority number currently in service, or 16 when nothing is */
static unsigned vic_current_level(const S5L8930VICBank *b)
{
    return b->in_service ? ctz32(b->in_service) : S5L8930_VIC_PRIORITIES;
}

/* the highest priority irq line that may preempt what is in service, or -1 */
static int vic_best_irq(const S5L8930VICBank *b)
{
    uint32_t pending = vic_raw(b) & b->enable & ~b->select;
    unsigned limit = vic_current_level(b);
    int best = -1;
    unsigned best_prio = S5L8930_VIC_PRIORITIES;

    while (pending) {
        int line = ctz32(pending);
        unsigned prio = b->vect_priority[line] & 0xf;

        pending &= pending - 1;
        if (prio >= limit || !(b->sw_priority_mask & (1u << prio))) {
            continue;
        }
        /* equal priorities resolve to the lowest line number, as on silicon */
        if (prio < best_prio) {
            best_prio = prio;
            best = line;
        }
    }
    return best;
}

static void vic_update(S5L8930VICState *s)
{
    bool irq = false;
    bool fiq = false;

    for (int i = 0; i < S5L8930_VIC_BANKS; i++) {
        S5L8930VICBank *b = &s->bank[i];

        irq |= vic_best_irq(b) >= 0;
        fiq |= (vic_raw(b) & b->enable & b->select) != 0;
    }
    qemu_set_irq(s->irq, irq);
    qemu_set_irq(s->fiq, fiq);
}

static void vic_set_irq(void *opaque, int n, int level)
{
    S5L8930VICState *s = opaque;
    S5L8930VICBank *b = &s->bank[n / S5L8930_VIC_LINES];
    uint32_t bit = 1u << (n % S5L8930_VIC_LINES);

    if (level) {
        b->level |= bit;
    } else {
        b->level &= ~bit;
    }
    if (bit & VIC_TRACE_LINES) {
        if (level && n / S5L8930_VIC_LINES == s->debug_bank) {
            vic_trace_armed = true;
        }
        vic_trace(s, n / S5L8930_VIC_LINES, level ? "line raised" : "line lowered", bit);
        if (level && s->debug) {
            qemu_log("vic%u: enable 0x%08x select 0x%08x in_service 0x%x swmask 0x%x prio %u\n",
                     n / S5L8930_VIC_LINES, b->enable, b->select, b->in_service,
                     b->sw_priority_mask, b->vect_priority[n % S5L8930_VIC_LINES]);
        }
    }
    vic_update(s);
}

/* a line of bank b becomes the one in service and its vector address is latched */
static uint32_t vic_acquire(S5L8930VICBank *b, int line)
{
    b->in_service |= 1u << (b->vect_priority[line] & 0xf);
    b->address = b->vect_addr[line];
    return b->address;
}

/*
 * the kernel's vic driver reads only bank 0's vicaddress and relies on the
 * daisy chain to hand it lines of the other banks, then writes vicaddress for
 * banks n down to 0 to finish. a bank 0 read with nothing pending in bank 0
 * therefore falls through to the first other bank that has a line to deliver.
 * the independent bank scan used by iboot never hits that fall through
 * because it only reads a bank that reports its own pending line.
 */
static uint32_t vic_read_address(S5L8930VICState *s, unsigned idx)
{
    S5L8930VICBank *b = &s->bank[idx];
    int line = vic_best_irq(b);

    if (line >= 0) {
        return vic_acquire(b, line);
    }
    if (idx == 0) {
        for (unsigned i = 1; i < S5L8930_VIC_BANKS; i++) {
            line = vic_best_irq(&s->bank[i]);
            if (line >= 0) {
                b->address = vic_acquire(&s->bank[i], line);
                return b->address;
            }
        }
    }
    return b->address;
}

static uint64_t vic_read(void *opaque, hwaddr offset, unsigned size)
{
    S5L8930VICState *s = opaque;
    unsigned idx = offset / S5L8930_VIC_BANK_STRIDE;
    hwaddr reg = offset % S5L8930_VIC_BANK_STRIDE;
    S5L8930VICBank *b = &s->bank[idx];
    uint64_t ret;

    if (reg >= VIC_VECTADDR && reg < VIC_VECTADDR + 4 * S5L8930_VIC_LINES) {
        return b->vect_addr[(reg - VIC_VECTADDR) / 4];
    }
    if (reg >= VIC_VECTPRIORITY && reg < VIC_VECTPRIORITY + 4 * S5L8930_VIC_LINES) {
        return b->vect_priority[(reg - VIC_VECTPRIORITY) / 4];
    }
    if (reg >= VIC_ID_BASE && reg < VIC_ID_BASE + 4 * ARRAY_SIZE(vic_id)) {
        return vic_id[(reg - VIC_ID_BASE) / 4];
    }
    switch (reg) {
    case VIC_IRQSTATUS:
        return vic_raw(b) & b->enable & ~b->select;
    case VIC_FIQSTATUS:
        return vic_raw(b) & b->enable & b->select;
    case VIC_RAWINTR:
        return vic_raw(b);
    case VIC_INTSELECT:
        return b->select;
    case VIC_INTENABLE:
        return b->enable;
    case VIC_SOFTINT:
        return b->soft;
    case VIC_PROTECTION:
        return b->protection;
    case VIC_SWPRIORITYMASK:
        return b->sw_priority_mask;
    case VIC_PRIORITYDAISY:
        return b->priority_daisy;
    case VIC_ADDRESS:
        ret = vic_read_address(s, idx);
        vic_trace(s, idx, "read address", ret);
        /* reading vicaddress raises the in service level, which can drop the irq line */
        vic_update(s);
        return ret;
    default:
        qemu_log_mask(LOG_GUEST_ERROR, "s5l8930-vic%u: bad read 0x%03" HWADDR_PRIx "\n",
                      idx, reg);
        return 0;
    }
}

static void vic_write(void *opaque, hwaddr offset, uint64_t value, unsigned size)
{
    S5L8930VICState *s = opaque;
    unsigned idx = offset / S5L8930_VIC_BANK_STRIDE;
    hwaddr reg = offset % S5L8930_VIC_BANK_STRIDE;
    S5L8930VICBank *b = &s->bank[idx];
    uint32_t v = value;

    if (reg >= VIC_VECTADDR && reg < VIC_VECTADDR + 4 * S5L8930_VIC_LINES) {
        b->vect_addr[(reg - VIC_VECTADDR) / 4] = v;
        return;
    }
    if (reg >= VIC_VECTPRIORITY && reg < VIC_VECTPRIORITY + 4 * S5L8930_VIC_LINES) {
        b->vect_priority[(reg - VIC_VECTPRIORITY) / 4] = v & 0xf;
        vic_update(s);
        return;
    }
    switch (reg) {
    case VIC_INTSELECT:
        b->select = v;
        break;
    case VIC_INTENABLE:
        if (v & VIC_TRACE_LINES) {
            vic_trace(s, idx, "enable", v);
        }
        b->enable |= v;
        break;
    case VIC_INTENCLEAR:
        if (v & VIC_TRACE_LINES) {
            vic_trace(s, idx, "disable", v);
        }
        b->enable &= ~v;
        break;
    case VIC_SOFTINT:
        b->soft |= v;
        break;
    case VIC_SOFTINTCLEAR:
        b->soft &= ~v;
        break;
    case VIC_PROTECTION:
        b->protection = v & 1;
        break;
    case VIC_SWPRIORITYMASK:
        b->sw_priority_mask = v & 0xffff;
        break;
    case VIC_PRIORITYDAISY:
        b->priority_daisy = v & 0xf;
        break;
    case VIC_ADDRESS:
        vic_trace(s, idx, "write address", v);
        /* any write ends service of the highest active priority level */
        if (b->in_service) {
            b->in_service &= b->in_service - 1;
        }
        break;
    default:
        qemu_log_mask(LOG_GUEST_ERROR, "s5l8930-vic%u: bad write 0x%03" HWADDR_PRIx "\n",
                      idx, reg);
        return;
    }
    vic_update(s);
}

static const MemoryRegionOps vic_ops = {
    .read = vic_read,
    .write = vic_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = {
        .min_access_size = 4,
        .max_access_size = 4,
    },
};

static void vic_reset_hold(Object *obj, ResetType type)
{
    S5L8930VICState *s = S5L8930_VIC(obj);

    for (int i = 0; i < S5L8930_VIC_BANKS; i++) {
        S5L8930VICBank *b = &s->bank[i];
        uint32_t level = b->level;

        memset(b, 0, sizeof(*b));
        /* input lines are driven by other devices and survive a controller reset */
        b->level = level;
        b->sw_priority_mask = 0xffff;
        b->priority_daisy = 0xf;
        for (int l = 0; l < S5L8930_VIC_LINES; l++) {
            b->vect_priority[l] = 0xf;
        }
    }
}

static void vic_reset_exit(Object *obj, ResetType type)
{
    vic_update(S5L8930_VIC(obj));
}

static void vic_init(Object *obj)
{
    S5L8930VICState *s = S5L8930_VIC(obj);
    SysBusDevice *sbd = SYS_BUS_DEVICE(obj);

    memory_region_init_io(&s->iomem, obj, &vic_ops, s, "s5l8930-vic",
                          S5L8930_VIC_SIZE);
    sysbus_init_mmio(sbd, &s->iomem);
    qdev_init_gpio_in(DEVICE(obj), vic_set_irq, S5L8930_VIC_IRQS);
    sysbus_init_irq(sbd, &s->irq);
    sysbus_init_irq(sbd, &s->fiq);
}

static const VMStateDescription vic_bank_vmstate = {
    .name = "s5l8930-vic-bank",
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32(level, S5L8930VICBank),
        VMSTATE_UINT32(soft, S5L8930VICBank),
        VMSTATE_UINT32(select, S5L8930VICBank),
        VMSTATE_UINT32(enable, S5L8930VICBank),
        VMSTATE_UINT32(protection, S5L8930VICBank),
        VMSTATE_UINT32(sw_priority_mask, S5L8930VICBank),
        VMSTATE_UINT32(priority_daisy, S5L8930VICBank),
        VMSTATE_UINT32_ARRAY(vect_addr, S5L8930VICBank, S5L8930_VIC_LINES),
        VMSTATE_UINT32_ARRAY(vect_priority, S5L8930VICBank, S5L8930_VIC_LINES),
        VMSTATE_UINT32(address, S5L8930VICBank),
        VMSTATE_UINT32(in_service, S5L8930VICBank),
        VMSTATE_END_OF_LIST()
    },
};

static const VMStateDescription vic_vmstate = {
    .name = "s5l8930-vic",
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_STRUCT_ARRAY(bank, S5L8930VICState, S5L8930_VIC_BANKS, 1,
                             vic_bank_vmstate, S5L8930VICBank),
        VMSTATE_END_OF_LIST()
    },
};

static const Property vic_properties[] = {
    DEFINE_PROP_BOOL("debug", S5L8930VICState, debug, false),
    DEFINE_PROP_UINT32("debug-bank", S5L8930VICState, debug_bank, 1),
};

static void vic_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    ResettableClass *rc = RESETTABLE_CLASS(klass);

    device_class_set_props(dc, vic_properties);
    rc->phases.hold = vic_reset_hold;
    rc->phases.exit = vic_reset_exit;
    dc->vmsd = &vic_vmstate;
    dc->user_creatable = false;
}

static const TypeInfo vic_info = {
    .name = TYPE_S5L8930_VIC,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(S5L8930VICState),
    .instance_init = vic_init,
    .class_init = vic_class_init,
};

static void vic_register_types(void)
{
    type_register_static(&vic_info);
}

type_init(vic_register_types)
