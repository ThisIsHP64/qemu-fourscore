/*
 * fourscore s5l8950x power manager
 *
 * register use comes from AppleS5L8950XPerformanceController in ios 7.0.6 (0x80c93000) and from llb and
 * iboot 1940.3.5:
 *   0x0000 + 0x18n  plls 0 to 8: control (bit 31 enable, bit 29 locked), then the dividers, where the output
 *                   is 24 mhz * (bits 26:18 + 1) / (bits 17:9 + 1) / (bits 8:0 + 1)
 *   0x0140 to 0x02ac  clock words; bit 31 enables and bit 30 is set while a change is under way
 *   0x02b0 + 0x10n  clock generators of the audio ports, 0 to 6: control (bit 31 set and bit 16 clear when on, bits 30
 *                   and 9 while a change is under way), then the frequency in hz times 2, and that less 342 mhz
 *   0x1000 + 4n     power gates; bits 3:0 are the state asked for and bits 7:4 the state reached
 *   0x1204          bit 6 is a request the iop firmware makes when it starts, clear once it is done
 *   0x1210 0x1214   stop and start cores, one bit each; 0x1220 lets the started ones run
 *   0x1400 + 0x20n  cpu speed slots: pll dividers, then a word whose low byte is set when the slot is valid
 *   0x1700          performance state; bit 31 is set while a change is under way and bits 30:24 ask for one
 *   0x1704 to 0x1728  activity counters
 *   0x3020          watchdog: count, reset compare, interrupt compare, and control (bit 2 enables the reset)
 *   0x6000 0x6004   which voltage and speed slots the firmware left in use
 * every change completes at once, so no busy bit ever reads as set.
 *
 * a core leaves reset at physical address 0, where the first page of dram appears.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "hw/arm/s5l8950/pmgr.h"
#include "migration/vmstate.h"
#include "system/runstate.h"
#include "target/arm/arm-powerctl.h"

#define PMGR_PLL_STRIDE     0x18
#define PMGR_PLL_COUNT      9
#define PMGR_PLL_END        (PMGR_PLL_COUNT * PMGR_PLL_STRIDE)
#define PLL_ENABLE          (1u << 31)
#define PLL_LOCKED          (1u << 29)
#define PMGR_PLL_CPU        0x100
#define PMGR_CLOCK_BASE     0x140
#define PMGR_CLOCK_COUNT    91
#define PMGR_CLOCK_END      (PMGR_CLOCK_BASE + 4 * PMGR_CLOCK_COUNT)
#define CLOCK_BUSY          (1u << 30)
#define PMGR_NCO_BASE       0x2b0
#define PMGR_NCO_STRIDE     0x10
#define PMGR_NCO_COUNT      7
#define PMGR_NCO_FREQUENCY  0x04
#define NCO_ENABLE          (1u << 31)
#define NCO_OFF             (1u << 16)
#define PMGR_GATE_BASE      0x1000
#define PMGR_GATE_END       0x1148
#define GATE_ON             0xff
#define PMGR_IOP_REQUEST    0x1204
#define IOP_REQUEST_BUSY    (1u << 6)
#define PMGR_CORE_STOP      0x1210
#define PMGR_CORE_START     0x1214
#define PMGR_SPEED_BASE     0x1400
#define PMGR_SPEED_STRIDE   0x20
#define PMGR_PERF           0x1700
#define PERF_REQUEST        0xff000000u
#define PMGR_WDT_COUNT      0x3020
#define PMGR_WDT_RESET_CMP  0x3024
#define PMGR_WDT_CTRL       0x302c
#define WDT_CTRL_BITS       0x0d
#define WDT_CTRL_RESET      (1u << 2)
#define PMGR_FW_VOLTAGE     0x6000
#define PMGR_FW_PERF        0x6004

#define PMGR_CRYSTAL_HZ     24000000

/* the plls llb starts, by index; the others stay off */
static const struct {
    unsigned index;
    uint32_t dividers;
} pmgr_llb_plls[] = {
    { 2, 0x00c40400 }, { 4, 0x02a80600 }, { 5, 0x01800401 }, { 6, 0x00d80000 }, { 8, 0x004c0000 },
};

/* the clock words llb programs from 0x140 */
static const uint32_t pmgr_llb_clocks[PMGR_CLOCK_COUNT] = {
    0x80000001, 0, 0, 0, 0x00000001, 0x80000002, 0x80000001, 0,
    0, 0x80000001, 0x80000001, 0xb0000002, 0x80000001, 0x80000001, 0, 0,
    0, 0, 0, 0, 0x90000005, 0x90000004, 0x90000003, 0xa0000001,
    0x90000002, 0x90000014, 0x90000007, 0, 0, 0, 0, 0,
    0, 0, 0, 0, 0x80000001, 0x80000002, 0x80000001, 0x80000001,
    0x80000001, 0x80000001, 0x80000001, 0x80000001, 0x80000001, 0x80000001, 0x80000001, 0x80000001,
    0x80000001, 0x80000001, 0x80000001, 0, 0, 0, 0, 0,
    0, 0, 0, 0, 0x00000001, 0x8000000a, 0x90000001, 0x90000013,
    0x8000000a, 0xb0000001, 0x80000004, 0x80000001, 0x80000001, 0x90000002, 0x80000001, 0x90000001,
    0xa0000007, 0xa000000e, 0x80000001, 0xa000001f, 0xb0000001, 0xb0000001, 0xb0000001, 0xb0000001,
    0xb0000001, 0x80000018, 0x80000014, 0x80000001, 0x80000001, 0x80000002, 0xa0000002, 0x00000001,
    0, 0x80000001, 0x80000001,
};

/* speed slots 2 to 5: 600, 840, 1104, and 1296 mhz */
static const uint32_t pmgr_llb_speeds[] = { 0x00600000, 0x00880000, 0x00b40000, 0x00d40000 };
#define PMGR_FIRST_SPEED    2
/* iboot starts the kernel with the cores in slot 2 */
#define PMGR_BOOT_PERF      0x00200200

uint32_t s5l8950_pmgr_nco_hz(S5L8950PMGRState *s, unsigned n)
{
    hwaddr base = PMGR_NCO_BASE + n * PMGR_NCO_STRIDE;

    g_assert(n < PMGR_NCO_COUNT);
    if ((s->regs[base / 4] & (NCO_ENABLE | NCO_OFF)) != NCO_ENABLE) {
        return 0;
    }
    return s->regs[(base + PMGR_NCO_FREQUENCY) / 4] / 2;
}

static uint32_t pmgr_wdt_count(S5L8950PMGRState *s)
{
    return muldiv64(qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) - s->wdt_start_ns, PMGR_CRYSTAL_HZ,
                    NANOSECONDS_PER_SECOND);
}

static void pmgr_wdt_fire(void *opaque)
{
    qemu_log_mask(LOG_GUEST_ERROR, "s5l8950-pmgr: watchdog reset\n");
    qemu_system_reset_request(SHUTDOWN_CAUSE_GUEST_RESET);
}

static void pmgr_wdt_update(S5L8950PMGRState *s)
{
    uint32_t left;

    if (!(s->regs[PMGR_WDT_CTRL / 4] & WDT_CTRL_RESET)) {
        timer_del(s->wdt_timer);
        return;
    }
    /* a compare behind the count is met when the 32 bit count wraps around to it */
    left = s->regs[PMGR_WDT_RESET_CMP / 4] - pmgr_wdt_count(s);
    timer_mod(s->wdt_timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
              muldiv64(left, NANOSECONDS_PER_SECOND, PMGR_CRYSTAL_HZ));
}

static uint64_t pmgr_read(void *opaque, hwaddr offset, unsigned size)
{
    S5L8950PMGRState *s = opaque;

    if (offset == PMGR_WDT_COUNT) {
        return pmgr_wdt_count(s);
    }
    return s->regs[offset / 4];
}

static void pmgr_switch_cores(uint32_t mask, bool on)
{
    for (unsigned core = 0; core < S5L8950_PMGR_CORES; core++) {
        int ret;

        if (!(mask & (1u << core))) {
            continue;
        }
        ret = on ? arm_set_cpu_on(core, 0, 0, 1, false) : arm_set_cpu_off(core);
        /* the kernel also names the core it runs on, which is on already */
        if (ret != QEMU_ARM_POWERCTL_RET_SUCCESS && ret != QEMU_ARM_POWERCTL_ALREADY_ON) {
            qemu_log_mask(LOG_GUEST_ERROR, "s5l8950-pmgr: core %u cannot be switched %s (%d)\n",
                          core, on ? "on" : "off", ret);
        }
    }
}

static void pmgr_write(void *opaque, hwaddr offset, uint64_t value, unsigned size)
{
    S5L8950PMGRState *s = opaque;
    uint32_t v = value;

    if (offset < PMGR_PLL_END || offset == PMGR_PLL_CPU) {
        if (offset == PMGR_PLL_CPU || offset % PMGR_PLL_STRIDE == 0) {
            v = v & PLL_ENABLE ? v | PLL_LOCKED : v & ~PLL_LOCKED;
        }
    } else if (offset >= PMGR_CLOCK_BASE && offset < PMGR_CLOCK_END) {
        v &= ~CLOCK_BUSY;
    } else if (offset >= PMGR_GATE_BASE && offset < PMGR_GATE_END) {
        v = (v & ~0xf0u) | (v & 0xf) << 4;
    }

    switch (offset) {
    case PMGR_CORE_STOP:
    case PMGR_CORE_START:
        pmgr_switch_cores(v, offset == PMGR_CORE_START);
        return;
    case PMGR_IOP_REQUEST:
        s->regs[offset / 4] = v & ~IOP_REQUEST_BUSY;
        return;
    case PMGR_PERF:
        s->regs[offset / 4] = v & ~PERF_REQUEST;
        return;
    case PMGR_WDT_COUNT:
        s->wdt_start_ns = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) -
                          muldiv64(v, NANOSECONDS_PER_SECOND, PMGR_CRYSTAL_HZ);
        pmgr_wdt_update(s);
        return;
    case PMGR_WDT_CTRL:
        v &= WDT_CTRL_BITS;
        /* fall through */
    case PMGR_WDT_RESET_CMP:
        s->regs[offset / 4] = v;
        pmgr_wdt_update(s);
        return;
    default:
        s->regs[offset / 4] = v;
        return;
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

/* the kernel is entered directly, so the block starts the way llb and iboot leave it */
static void pmgr_reset_hold(Object *obj, ResetType type)
{
    S5L8950PMGRState *s = S5L8950_PMGR(obj);

    memset(s->regs, 0, sizeof(s->regs));
    for (size_t i = 0; i < ARRAY_SIZE(pmgr_llb_plls); i++) {
        hwaddr pll = pmgr_llb_plls[i].index * PMGR_PLL_STRIDE;

        s->regs[pll / 4] = PLL_ENABLE | PLL_LOCKED;
        s->regs[pll / 4 + 1] = pmgr_llb_plls[i].dividers;
    }
    memcpy(&s->regs[PMGR_CLOCK_BASE / 4], pmgr_llb_clocks, sizeof(pmgr_llb_clocks));
    for (hwaddr gate = PMGR_GATE_BASE; gate < PMGR_GATE_END; gate += 4) {
        s->regs[gate / 4] = GATE_ON;
    }
    for (size_t i = 0; i < ARRAY_SIZE(pmgr_llb_speeds); i++) {
        hwaddr slot = PMGR_SPEED_BASE + (PMGR_FIRST_SPEED + i) * PMGR_SPEED_STRIDE;

        s->regs[slot / 4] = pmgr_llb_speeds[i];
        s->regs[slot / 4 + 1] = 1;
    }
    s->regs[PMGR_PERF / 4] = PMGR_BOOT_PERF;
    s->regs[PMGR_FW_PERF / 4] = 0x54325032;
    s->wdt_start_ns = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    timer_del(s->wdt_timer);
}

static void pmgr_init(Object *obj)
{
    S5L8950PMGRState *s = S5L8950_PMGR(obj);

    memory_region_init_io(&s->iomem, obj, &pmgr_ops, s, "s5l8950-pmgr", S5L8950_PMGR_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->iomem);
    s->wdt_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, pmgr_wdt_fire, s);
}

static void pmgr_finalize(Object *obj)
{
    timer_free(S5L8950_PMGR(obj)->wdt_timer);
}

static const VMStateDescription pmgr_vmstate = {
    .name = "s5l8950-pmgr",
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32_ARRAY(regs, S5L8950PMGRState, S5L8950_PMGR_REGS),
        VMSTATE_INT64(wdt_start_ns, S5L8950PMGRState),
        VMSTATE_TIMER_PTR(wdt_timer, S5L8950PMGRState),
        VMSTATE_END_OF_LIST()
    },
};

static void pmgr_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    ResettableClass *rc = RESETTABLE_CLASS(klass);

    rc->phases.hold = pmgr_reset_hold;
    dc->vmsd = &pmgr_vmstate;
    dc->user_creatable = false;
}

static const TypeInfo pmgr_info = {
    .name = TYPE_S5L8950_PMGR,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(S5L8950PMGRState),
    .instance_init = pmgr_init,
    .instance_finalize = pmgr_finalize,
    .class_init = pmgr_class_init,
};

static void pmgr_register_types(void)
{
    type_register_static(&pmgr_info);
}

type_init(pmgr_register_types)
