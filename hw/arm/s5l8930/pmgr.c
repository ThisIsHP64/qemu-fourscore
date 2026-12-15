/*
 * fourscore s5l8930 power manager: plls, clock and power gates, timer, watchdog
 *
 * behaviour is derived from how the securerom drives this block:
 *  - pll control words are polled until the lock bit is set, which real silicon
 *    does after a few microseconds; we report lock immediately.
 *  - power gate words take the requested state in bits 3:0 and report the actual
 *    state in bits 7:4; the rom spins until they match, so we mirror instantly.
 *  - the 64 bit timebase counts at 24 mhz and is read hi, lo, hi to avoid tearing.
 *  - arming the watchdog with a zero count is how the rom requests a chip reset.
 *  - two one shot timers count down in timebase ticks (iboot table at 0x39180:
 *    timer 0 is irq 6, timer 1 is irq 5). control bit 0 enables, writing bit 1
 *    acknowledges; iboot writes 2 to stop and 3 to arm.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "qemu/main-loop.h"
#include "migration/vmstate.h"
#include "hw/core/qdev-properties.h"
#include "system/runstate.h"
#include "hw/arm/s5l8930/pmgr.h"
#include "hw/core/cpu.h"
#include "target/arm/cpu.h"

static int64_t pmgr_now_ns(void)
{
    return qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
}

uint32_t s5l8930_pmgr_reg(S5L8930PMGRState *s, hwaddr offset)
{
    if (offset >= S5L8930_PMGR_SIZE || (offset & 3)) {
        return 0;
    }
    return qatomic_read(&s->regs[offset / 4]);
}

uint64_t s5l8930_pmgr_timebase(S5L8930PMGRState *s)
{
    return muldiv64(pmgr_now_ns() - s->timebase_start_ns, S5L8930_TIMEBASE_HZ,
                    NANOSECONDS_PER_SECOND);
}

static void pmgr_wdt_fire(void *opaque)
{
    qemu_log_mask(LOG_GUEST_ERROR, "s5l8930-pmgr: watchdog reset\n");
    qemu_system_reset_request(SHUTDOWN_CAUSE_GUEST_RESET);
}

static void pmgr_wdt_update(S5L8930PMGRState *s)
{
    uint32_t ctrl = s->regs[PMGR_WDT_CTRL / 4];
    uint32_t count = s->regs[PMGR_WDT_COUNT / 4];

    if (!(ctrl & PMGR_WDT_RESET_ENABLE)) {
        timer_del(s->wdt_timer);
        return;
    }
    /* count is in timebase ticks; an expired or tiny count fires on the next tick */
    timer_mod(s->wdt_timer, pmgr_now_ns() +
              muldiv64(count, NANOSECONDS_PER_SECOND, S5L8930_TIMEBASE_HZ));
}

static void pmgr_tmr_update_irq(S5L8930PMGRState *s, int n)
{
    qemu_set_irq(s->tmr_irq[n], s->tmr_pending[n]);
}

static void pmgr_tmr_start(S5L8930PMGRState *s, int n)
{
    s->tmr_deadline_ns[n] = pmgr_now_ns() +
        muldiv64(s->regs[PMGR_TMR_COUNT(n) / 4], NANOSECONDS_PER_SECOND,
                 S5L8930_TIMEBASE_HZ);
    timer_mod(s->tmr[n], s->tmr_deadline_ns[n]);
}

/*
 * a count is loaded when it is nonzero and not counting yet. an enabled timer starts a count as it is
 * written, enabling starts a loaded one, and expiry or a disable leave the count at zero: rewriting enable
 * (the kernel acknowledges with 3, then writes 1) never restarts a timer that already fired, which would
 * otherwise interrupt again every few ticks for as long as the last count was short
 */
static void pmgr_tmr_write(S5L8930PMGRState *s, int n, bool is_ctrl, uint32_t v)
{
    bool running = timer_pending(s->tmr[n]);

    if (!is_ctrl) {
        s->regs[PMGR_TMR_COUNT(n) / 4] = v;
        if (s->regs[PMGR_TMR_CTRL(n) / 4] & PMGR_TMR_ENABLE) {
            pmgr_tmr_start(s, n);
        }
        return;
    }
    s->regs[PMGR_TMR_CTRL(n) / 4] = v;
    if (v & PMGR_TMR_ACK) {
        s->tmr_pending[n] = false;
        pmgr_tmr_update_irq(s, n);
    }
    if (!(v & PMGR_TMR_ENABLE)) {
        timer_del(s->tmr[n]);
        s->regs[PMGR_TMR_COUNT(n) / 4] = 0;
    } else if (!running && s->regs[PMGR_TMR_COUNT(n) / 4]) {
        pmgr_tmr_start(s, n);
    }
}

static void pmgr_tmr_fire(S5L8930PMGRState *s, int n)
{
    s->regs[PMGR_TMR_COUNT(n) / 4] = 0;
    s->tmr_pending[n] = true;
    pmgr_tmr_update_irq(s, n);
}

static void pmgr_tmr0_cb(void *opaque)
{
    pmgr_tmr_fire(opaque, 0);
}

static void pmgr_tmr1_cb(void *opaque)
{
    pmgr_tmr_fire(opaque, 1);
}

static uint32_t pmgr_tmr_remaining(S5L8930PMGRState *s, int n)
{
    int64_t left = s->tmr_deadline_ns[n] - pmgr_now_ns();

    if (!timer_pending(s->tmr[n]) || left <= 0) {
        return 0;
    }
    return muldiv64(left, S5L8930_TIMEBASE_HZ, NANOSECONDS_PER_SECOND);
}

static int pmgr_tmr_index(hwaddr offset, bool *is_ctrl)
{
    for (int n = 0; n < PMGR_NUM_TIMERS; n++) {
        if (offset == PMGR_TMR_COUNT(n)) {
            *is_ctrl = false;
            return n;
        }
        if (offset == PMGR_TMR_CTRL(n)) {
            *is_ctrl = true;
            return n;
        }
    }
    return -1;
}

static uint64_t pmgr_read(void *opaque, hwaddr offset, unsigned size)
{
    S5L8930PMGRState *s = opaque;
    bool is_ctrl;
    int n = pmgr_tmr_index(offset, &is_ctrl);

    if (n >= 0 && !is_ctrl) {
        return pmgr_tmr_remaining(s, n);
    }
    switch (offset) {
    case PMGR_TIMER_LO:
        return (uint32_t)s5l8930_pmgr_timebase(s);
    case PMGR_TIMER_HI:
        return s5l8930_pmgr_timebase(s) >> 32;
    case PMGR_PERF_STATE:
        return (s->regs[offset / 4] & ((1u << PMGR_PERF_LEVEL_SHIFT) - 1)) |
               ((uint32_t)s->perf_level << PMGR_PERF_LEVEL_SHIFT);
    default:
        break;
    }
    if (offset < PMGR_PLL_END) {
        return s->regs[offset / 4] | PMGR_PLL_LOCKED;
    }
    return s->regs[offset / 4];
}

static void pmgr_write(void *opaque, hwaddr offset, uint64_t value,
                       unsigned size)
{
    S5L8930PMGRState *s = opaque;
    uint32_t v = value;
    bool is_ctrl;
    int n = pmgr_tmr_index(offset, &is_ctrl);

    if (n >= 0) {
        pmgr_tmr_write(s, n, is_ctrl, v);
        return;
    }
    if (offset >= PMGR_GATE_BASE && offset < PMGR_GATE_END) {
        /* the gate reaches its requested state instantly */
        v = (v & ~0xf0u) | ((v & 0xfu) << 4);
    }
    switch (offset) {
    case PMGR_TIMER_LO:
    case PMGR_TIMER_HI:
        qemu_log_mask(LOG_GUEST_ERROR, "s5l8930-pmgr: write to read only timebase\n");
        return;
    default:
        break;
    }
    s->regs[offset / 4] = v;
    if (offset >= PMGR_WDT_CTRL && offset <= PMGR_WDT_CLEAR) {
        pmgr_wdt_update(s);
    } else if (offset >= PMGR_GATE_END && offset != PMGR_PERF_STATE) {
        /* outside the plls and gates every register still awaits a behavioural model */
        qemu_log_mask(LOG_UNIMP, "s5l8930-pmgr: write 0x%04" HWADDR_PRIx
                      " = 0x%08x pc 0x%08x\n", offset, v,
                      current_cpu ? ARM_CPU(current_cpu)->env.regs[15] : 0);
    }
}

static const MemoryRegionOps pmgr_ops = {
    .read = pmgr_read,
    .write = pmgr_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = {
        .min_access_size = 4,
        .max_access_size = 4,
    },
};

/*
 * both cores read the timebase in their hottest loops (the kernel's mach_absolute_time,
 * the iop scheduler on every pass), so its page is a lockless region: a timebase read is
 * a pure clock computation and skips the bql, and tcg then also skips the retranslation
 * it otherwise does for device accesses inside a block. every other register in the page
 * moves timers and interrupts, so it takes the bql as an ordinary access would.
 */
static uint64_t pmgr_timer_page_read(void *opaque, hwaddr offset, unsigned size)
{
    S5L8930PMGRState *s = opaque;
    hwaddr reg = PMGR_TIMER_PAGE + offset;

    if (reg == PMGR_TIMER_LO) {
        return (uint32_t)s5l8930_pmgr_timebase(s);
    }
    if (reg == PMGR_TIMER_HI) {
        return s5l8930_pmgr_timebase(s) >> 32;
    }
    BQL_LOCK_GUARD();
    return pmgr_read(s, reg, size);
}

static void pmgr_timer_page_write(void *opaque, hwaddr offset, uint64_t value,
                                  unsigned size)
{
    BQL_LOCK_GUARD();
    pmgr_write(opaque, PMGR_TIMER_PAGE + offset, value, size);
}

static const MemoryRegionOps pmgr_timer_page_ops = {
    .read = pmgr_timer_page_read,
    .write = pmgr_timer_page_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = {
        .min_access_size = 4,
        .max_access_size = 4,
    },
};

/*
 * the clock tree llb leaves behind, from openiboot plat-a4/clock.c clock_init():
 * apll 800 mhz (the iphone 4 cpu clock), mpll 500 mhz, epll 1026 mhz, vpll 48 mhz
 * from the 48 mhz reference, then the 48 clock configuration words at 0x40.
 * later stages derive every bus and peripheral frequency from these, so leaving
 * them zero makes iboot divide by zero when it computes nand timings.
 */
#define PLL_ENABLE      (1u << 31)
#define PLL_CON0(p, m, s) (PLL_ENABLE | ((m) << 3) | ((p) << 14) | (s))
#define PLL_CON1(fsel)  (((fsel) << 17) | 0x960)

static const struct {
    hwaddr con0;
    uint32_t p, m, s, fsel;
} pmgr_llb_plls[] = {
    { 0x00, 6, 200, 1, 0x1c },
    { 0x08, 6, 125, 1, 0x05 },
    { 0x10, 4, 171, 1, 0x1c },
    { 0x20, 2, 64, 5, 0x1c },
};

static const uint32_t pmgr_llb_clock_con[48] = {
    0x80802401, 0x80000004, 0xa000000a, 0xa0000001,
    0x80000005, 0xa000001f, 0, 0xa0000013,
    0xa0000003, 0x30000000, 0xa0000015, 0,
    0x80000002, 0x90000002, 0x80000004, 0,
    0, 0xa000000f, 0xa0000003, 0xa0000006,
    0xb0000001, 0xb000001f, 0x80000000, 0xa0000000,
    0x80000000, 0x90000000, 0xb0000000, 0x90000000,
    0x90000000, 0x90000000, 0x80000000, 0,
    0, 0x8000000c, 0x80000000, 0x80000001,
    0x90000000, 0x80000002, 0, 0xb0000000,
    0xb0000000, 0x80000000, 0xb0000000, 0xb0000000,
    0x80000002, 0x80000002, 0x80000002, 0,
};

#define PMGR_CLOCK_CON_BASE 0x40
#define PMGR_CLOCK_CON1     0x5030
#define PMGR_PERF_BASE      0x50c0
#define PMGR_NUM_PERF       3

static void pmgr_preset_llb_clocks(S5L8930PMGRState *s)
{
    for (size_t i = 0; i < ARRAY_SIZE(pmgr_llb_plls); i++) {
        s->regs[pmgr_llb_plls[i].con0 / 4] =
            PLL_CON0(pmgr_llb_plls[i].p, pmgr_llb_plls[i].m, pmgr_llb_plls[i].s);
        s->regs[pmgr_llb_plls[i].con0 / 4 + 1] = PLL_CON1(pmgr_llb_plls[i].fsel);
    }
    for (size_t i = 0; i < ARRAY_SIZE(pmgr_llb_clock_con); i++) {
        s->regs[PMGR_CLOCK_CON_BASE / 4 + i] = pmgr_llb_clock_con[i];
    }
    for (int i = 0; i < PMGR_NUM_PERF; i++) {
        s->regs[PMGR_PERF_BASE / 4 + 2 * i] = 0x8241;
        s->regs[PMGR_PERF_BASE / 4 + 2 * i + 1] = 0x9009;
    }
    s->regs[PMGR_CLOCK_CON1 / 4] = 7;
}

static void pmgr_reset_hold(Object *obj, ResetType type)
{
    S5L8930PMGRState *s = S5L8930_PMGR(obj);

    memset(s->regs, 0, sizeof(s->regs));
    if (s->preset_clocks) {
        pmgr_preset_llb_clocks(s);
    }
    s->timebase_start_ns = pmgr_now_ns();
    timer_del(s->wdt_timer);
    for (int n = 0; n < PMGR_NUM_TIMERS; n++) {
        timer_del(s->tmr[n]);
        s->tmr_deadline_ns[n] = 0;
        s->tmr_pending[n] = false;
    }
}

static void pmgr_reset_exit(Object *obj, ResetType type)
{
    S5L8930PMGRState *s = S5L8930_PMGR(obj);

    for (int n = 0; n < PMGR_NUM_TIMERS; n++) {
        pmgr_tmr_update_irq(s, n);
    }
}

static void pmgr_init(Object *obj)
{
    S5L8930PMGRState *s = S5L8930_PMGR(obj);

    memory_region_init_io(&s->iomem, obj, &pmgr_ops, s, "s5l8930-pmgr",
                          S5L8930_PMGR_SIZE);
    memory_region_init_io(&s->timer_page, obj, &pmgr_timer_page_ops, s,
                          "s5l8930-pmgr-timer", PMGR_TIMER_PAGE_SIZE);
    memory_region_enable_lockless_io(&s->timer_page);
    memory_region_add_subregion_overlap(&s->iomem, PMGR_TIMER_PAGE, &s->timer_page, 1);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->iomem);
    s->wdt_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, pmgr_wdt_fire, s);
    s->tmr[0] = timer_new_ns(QEMU_CLOCK_VIRTUAL, pmgr_tmr0_cb, s);
    s->tmr[1] = timer_new_ns(QEMU_CLOCK_VIRTUAL, pmgr_tmr1_cb, s);
    for (int n = 0; n < PMGR_NUM_TIMERS; n++) {
        sysbus_init_irq(SYS_BUS_DEVICE(obj), &s->tmr_irq[n]);
    }
}

static void pmgr_finalize(Object *obj)
{
    S5L8930PMGRState *s = S5L8930_PMGR(obj);

    timer_free(s->wdt_timer);
    for (int n = 0; n < PMGR_NUM_TIMERS; n++) {
        timer_free(s->tmr[n]);
    }
}

static const VMStateDescription pmgr_vmstate = {
    .name = "s5l8930-pmgr",
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32_ARRAY(regs, S5L8930PMGRState, S5L8930_PMGR_REGS),
        VMSTATE_INT64(timebase_start_ns, S5L8930PMGRState),
        VMSTATE_TIMER_PTR(wdt_timer, S5L8930PMGRState),
        VMSTATE_TIMER_PTR_ARRAY(tmr, S5L8930PMGRState, PMGR_NUM_TIMERS),
        VMSTATE_INT64_ARRAY(tmr_deadline_ns, S5L8930PMGRState, PMGR_NUM_TIMERS),
        VMSTATE_BOOL_ARRAY(tmr_pending, S5L8930PMGRState, PMGR_NUM_TIMERS),
        VMSTATE_END_OF_LIST()
    },
};

static const Property pmgr_properties[] = {
    DEFINE_PROP_UINT8("perf-level", S5L8930PMGRState, perf_level, 2),
    DEFINE_PROP_BOOL("preset-clocks", S5L8930PMGRState, preset_clocks, false),
};

static void pmgr_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    ResettableClass *rc = RESETTABLE_CLASS(klass);

    device_class_set_props(dc, pmgr_properties);
    rc->phases.hold = pmgr_reset_hold;
    rc->phases.exit = pmgr_reset_exit;
    dc->vmsd = &pmgr_vmstate;
    dc->user_creatable = false;
}

static const TypeInfo pmgr_info = {
    .name = TYPE_S5L8930_PMGR,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(S5L8930PMGRState),
    .instance_init = pmgr_init,
    .instance_finalize = pmgr_finalize,
    .class_init = pmgr_class_init,
};

static void pmgr_register_types(void)
{
    type_register_static(&pmgr_info);
}

type_init(pmgr_register_types)
