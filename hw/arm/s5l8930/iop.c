/*
 * fourscore s5l8930 iop: the secondary core that runs the embedded io firmware
 *
 * the kernel's AppleARM7M driver halts the core by writing 0x10 to the control
 * word at +0x100 of the first window and expects bit 1 (stopped) to read back, then
 * programs +0x110 (dram base of the iop memory), +0x114 (its size) and +0x118, copies
 * the firmware into that memory and releases the core by writing 1. the firmware is
 * linked at address 0, so the core gets a private address space: the whole ap physical
 * map with the programmed dram window overlaid at address 0. the core is powered on and
 * reset by the release write and powered off by a halt. every other word in both
 * register windows is stored so the driver can read back what it wrote.
 *
 * the second window at 0xbf300000 is the iop's own pl192 interrupt controller (the firmware
 * fills its vector table there), so it is a real vic: the application cpu rings the iop by
 * raising a soft interrupt in it, and its irq output drives the iop core. peripheral
 * interrupts reach it through the "vic" inputs. both doorbells are plain vic soft interrupts:
 * the kernel rings the iop through this vic's softint register and the firmware rings the
 * kernel by writing softint of the application vic (0xbf200018), so no irq line is wired here.
 *
 * the firmware's idle thread never waits for an interrupt: its idle function (0xb40) calls the
 * scheduler's yield in a loop, and the yield reads the timebase for cpu time accounting, then
 * returns at once while no thread is runnable. only an interrupt handler can make a thread
 * runnable (handlers mark threads ready and return without switching), so the core may sleep at
 * that timebase read until its next interrupt: on wake the handler runs first, and the runnable
 * check that follows the read sees its result. a timebase window in the core's own address
 * space does this, so the idle core stops costing a host core. the addresses belong to the
 * ios 5.1.1 firmware and are checked against its code before the first sleep; any other
 * firmware keeps spinning as before.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/module.h"
#include "qemu/log.h"
#include "qapi/error.h"
#include "hw/arm/s5l8930/s5l8930.h"
#include "hw/arm/s5l8930/vic.h"
#include "hw/core/cpu.h"
#include "hw/core/qdev-properties.h"
#include "target/arm/cpu.h"
#include "target/arm/arm-powerctl.h"
#include "system/address-spaces.h"
#include "hw/arm/s5l8930/pmgr.h"
#include "system/qtest.h"
#include "migration/vmstate.h"
#include "hw/core/irq.h"
#include "hw/core/sysbus.h"
#include "qom/object.h"

#define TYPE_S5L8930_IOP "s5l8930-iop"
OBJECT_DECLARE_SIMPLE_TYPE(S5L8930IOPState, S5L8930_IOP)

#define IOP_WINDOW_SIZE   0x1000
#define IOP_WINDOW_WORDS  (IOP_WINDOW_SIZE / 4)
#define IOP_CONTROL       0x100
#define IOP_VIC_LINES     S5L8930_VIC_IRQS
#define IOP_CTRL_RUN      (1u << 0)
#define IOP_CTRL_STOPPED  (1u << 1)
#define IOP_CMD_HALT      (1u << 4)
#define IOP_REG_WINDOW_BASE 0x110
#define IOP_REG_WINDOW_SIZE 0x114
#define IOP_SPACE_SIZE    (4ULL * 1024 * 1024 * 1024)
#define IOP_WINDOW_PRIORITY 10
#define IOP_TIMEBASE_PRIORITY 1

/* the ios 5.1.1 iop firmware's scheduler, as the idle sleep reads it */
#define IOP_FW_YIELD_TIMEBASE_RET 0xe8acu  /* the yield's return from its timebase read */
#define IOP_FW_IDLE_RET           0xb4cu   /* the idle function's return from the yield */
#define IOP_FW_YIELD_LR_SLOT      16       /* the yield pushes r4 to r7 and lr */
#define IOP_FW_READY_COUNT        0x1c2f4u /* number of runnable threads */
#define IOP_FW_CURRENT_THREAD     0x170a0u /* pointer to the running thread */
#define IOP_FW_THREAD_STATE       0x14     /* in a thread: 2 while it runs */
#define IOP_FW_THREAD_RUNNING     2

/* code and literals the idle sleep depends on: the idle loop and the yield's fast path */
static const struct {
    uint32_t addr;
    uint32_t word;
} iop_fw_idle_code[] = {
    { 0xb40, 0xe92d4080 }, { 0xb44, 0xe1a0700d }, { 0xb48, 0xeb003752 }, { 0xb4c, 0xeafffffd },
    { 0xe898, 0xe92d40f0 }, { 0xe89c, 0xe28d700c }, { 0xe8a0, 0xe59f4160 },
    { 0xe8a4, 0xe59f5160 }, { 0xe8a8, 0xebfff4ab }, { 0xe8ac, 0xe5940004 },
    { 0xe8b0, 0xe3500000 }, { 0xe8b4, 0xe5951000 }, { 0xe8b8, 0x05910014 },
    { 0xe8bc, 0x03500002 }, { 0xe8c0, 0x0a000045 },
    { 0xea08, IOP_FW_READY_COUNT - 4 }, { 0xea0c, IOP_FW_CURRENT_THREAD },
};

struct S5L8930IOPState {
    SysBusDevice parent_obj;

    MemoryRegion core;
    S5L8930VICState vic;
    ARMCPU cpu;
    /* the core's own view: the ap physical map with the iop memory window at address 0 */
    MemoryRegion space;
    MemoryRegion sys_alias;
    MemoryRegion window;
    bool window_added;
    MemoryRegion *dram;
    /* the pmgr timebase as the core sees it, where its idle thread sleeps */
    MemoryRegion timebase;
    bool idle_sleep;
    /* 0 until the firmware is checked, then 1 when it matches iop_fw_idle_code, -1 otherwise */
    int fw_idle_match;
    uint32_t core_regs[IOP_WINDOW_WORDS];
    bool running;
    /* log every register access with the guest pc, to learn the driver's protocol */
    bool trace;
    uint32_t last_off;
    uint32_t last_val;
    bool last_write;
    const char *last_win;
    uint64_t repeat;
};

static void iop_log(S5L8930IOPState *s, const char *win, hwaddr off, uint32_t val, bool write)
{
    if (!s->trace) {
        return;
    }
    if (s->last_win == win && s->last_off == off && s->last_val == val &&
        s->last_write == write) {
        s->repeat++;
        return;
    }
    if (s->repeat) {
        qemu_log_mask(LOG_UNIMP, "s5l8930-iop: last access repeated %" PRIu64 " more times\n",
                      s->repeat);
        s->repeat = 0;
    }
    s->last_win = win;
    s->last_off = off;
    s->last_val = val;
    s->last_write = write;
    qemu_log_mask(LOG_UNIMP, "s5l8930-iop: %s %s +0x%03" HWADDR_PRIx " = 0x%08x pc 0x%08x\n",
                  win, write ? "write" : "read", off, val,
                  current_cpu ? ARM_CPU(current_cpu)->env.regs[15] : 0);
}

static bool iop_read_word(CPUState *cs, vaddr addr, uint32_t *value)
{
    uint8_t buf[4];

    if (cpu_memory_rw_debug(cs, addr, buf, sizeof(buf), false) < 0) {
        return false;
    }
    *value = ldl_le_p(buf);
    return true;
}

static bool iop_firmware_has_idle_loop(CPUState *cs)
{
    for (size_t i = 0; i < ARRAY_SIZE(iop_fw_idle_code); i++) {
        uint32_t word;

        if (!iop_read_word(cs, iop_fw_idle_code[i].addr, &word) ||
            word != iop_fw_idle_code[i].word) {
            return false;
        }
    }
    return true;
}

/*
 * called on every timebase read by the core: halts it, as a wait for interrupt would, when the
 * read comes from the idle thread's yield and no thread is runnable. the halt takes effect at
 * the end of the current block, which only finishes the read; any interrupt wakes the core.
 */
static void iop_idle_check(S5L8930IOPState *s)
{
    CPUState *cs = current_cpu;
    CPUARMState *env = &s->cpu.env;
    uint32_t ret, ready, thread, state;

    if (!s->idle_sleep || cs != CPU(&s->cpu) || cs->halted ||
        env->regs[14] != IOP_FW_YIELD_TIMEBASE_RET) {
        return;
    }
    if (s->fw_idle_match == 0) {
        s->fw_idle_match = iop_firmware_has_idle_loop(cs) ? 1 : -1;
    }
    if (s->fw_idle_match < 0 ||
        !iop_read_word(cs, env->regs[13] + IOP_FW_YIELD_LR_SLOT, &ret) || ret != IOP_FW_IDLE_RET ||
        !iop_read_word(cs, IOP_FW_READY_COUNT, &ready) || ready != 0 ||
        !iop_read_word(cs, IOP_FW_CURRENT_THREAD, &thread) ||
        !iop_read_word(cs, thread + IOP_FW_THREAD_STATE, &state) ||
        state != IOP_FW_THREAD_RUNNING || cpu_has_work(cs)) {
        return;
    }
    cs->halted = 1;
    cpu_exit(cs);
}

static uint64_t iop_timebase_read(void *opaque, hwaddr offset, unsigned size)
{
    S5L8930IOPState *s = opaque;
    uint8_t buf[4] = { 0 };

    iop_idle_check(s);
    address_space_read(&address_space_memory, S5L8930_PMGR_BASE + PMGR_TIMER_LO + offset,
                       MEMTXATTRS_UNSPECIFIED, buf, sizeof(buf));
    return (uint32_t)ldl_le_p(buf);
}

static void iop_timebase_write(void *opaque, hwaddr offset, uint64_t value, unsigned size)
{
    uint8_t buf[4];

    stl_le_p(buf, value);
    address_space_write(&address_space_memory, S5L8930_PMGR_BASE + PMGR_TIMER_LO + offset,
                        MEMTXATTRS_UNSPECIFIED, buf, sizeof(buf));
}

static const MemoryRegionOps iop_timebase_ops = {
    .read = iop_timebase_read,
    .write = iop_timebase_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};

/* points the address 0 window at the dram range the driver programmed */
static void iop_update_window(S5L8930IOPState *s)
{
    uint32_t base = s->core_regs[IOP_REG_WINDOW_BASE / 4];
    uint32_t size = s->core_regs[IOP_REG_WINDOW_SIZE / 4];
    uint64_t dram_size = memory_region_size(s->dram);
    uint64_t dram_base = S5L8930_DRAM_BASE;

    if (size == 0 || base < dram_base || base - dram_base >= dram_size ||
        size > dram_size - (base - dram_base)) {
        memory_region_set_enabled(&s->window, false);
        return;
    }
    memory_region_set_alias_offset(&s->window, base - dram_base);
    memory_region_set_size(&s->window, size);
    memory_region_set_enabled(&s->window, true);
}

static void iop_set_core_power(S5L8930IOPState *s, bool on)
{
    /* qtest never runs guest code, so there is no cpu thread to power */
    if (qtest_enabled()) {
        return;
    }
    if (on) {
        arm_set_cpu_on_and_reset(s->cpu.mp_affinity);
    } else {
        arm_set_cpu_off(s->cpu.mp_affinity);
    }
}

static uint64_t iop_core_read(void *opaque, hwaddr offset, unsigned size)
{
    S5L8930IOPState *s = opaque;

    uint32_t v;

    if (offset == IOP_CONTROL) {
        v = s->running ? IOP_CTRL_RUN : IOP_CTRL_STOPPED;
    } else {
        v = s->core_regs[offset / 4];
    }
    iop_log(s, "core", offset, v, false);
    return v;
}

static void iop_core_write(void *opaque, hwaddr offset, uint64_t value, unsigned size)
{
    S5L8930IOPState *s = opaque;

    iop_log(s, "core", offset, value, true);
    if (offset == IOP_CONTROL) {
        /*
         * a halt request wins over a simultaneous run bit, as a held core would. the
         * system sleep path stops the core by clearing the run bit (writing 0) and then
         * waits for the stopped bit, so a write without the run bit stops it too.
         */
        if ((value & IOP_CMD_HALT) || !(value & IOP_CTRL_RUN)) {
            if (s->running) {
                iop_set_core_power(s, false);
            }
            s->running = false;
        } else {
            if (!s->running) {
                iop_update_window(s);
                /* a release loads new firmware */
                s->fw_idle_match = 0;
                iop_set_core_power(s, true);
            }
            s->running = true;
        }
        return;
    }
    s->core_regs[offset / 4] = value;
    if (offset == IOP_REG_WINDOW_BASE || offset == IOP_REG_WINDOW_SIZE) {
        iop_update_window(s);
    }
}

static const MemoryRegionOps iop_core_ops = {
    .read = iop_core_read,
    .write = iop_core_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};

static void iop_reset_hold(Object *obj, ResetType type)
{
    S5L8930IOPState *s = S5L8930_IOP(obj);

    memset(s->core_regs, 0, sizeof(s->core_regs));
    s->running = false;
    s->fw_idle_match = 0;
    s->repeat = 0;
    s->last_win = NULL;
    iop_update_window(s);
    /* nothing else resets this core, and one left powered on would ignore the release by a restarted kernel */
    cpu_reset(CPU(&s->cpu));
}

/* a peripheral interrupt line forwarded into the iop's own interrupt controller */
static void iop_vic_input(void *opaque, int n, int level)
{
    S5L8930IOPState *s = opaque;

    qemu_set_irq(qdev_get_gpio_in(DEVICE(&s->vic), n), level);
}

static void iop_init(Object *obj)
{
    S5L8930IOPState *s = S5L8930_IOP(obj);

    object_initialize_child(obj, "core-cpu", &s->cpu, ARM_CPU_TYPE_NAME("cortex-a8"));
    memory_region_init(&s->space, obj, "iop-space", IOP_SPACE_SIZE);

    memory_region_init_io(&s->core, obj, &iop_core_ops, s, "s5l8930-iop-core", IOP_WINDOW_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->core);
    qdev_init_gpio_in_named(DEVICE(obj), iop_vic_input, "vic", IOP_VIC_LINES);
    object_initialize_child(obj, "iop-vic", &s->vic, TYPE_S5L8930_VIC);
}

static void iop_realize(DeviceState *dev, Error **errp)
{
    S5L8930IOPState *s = S5L8930_IOP(dev);

    if (!s->dram) {
        error_setg(errp, "s5l8930-iop: dram link not set");
        return;
    }
    memory_region_init_alias(&s->sys_alias, OBJECT(dev), "iop-sysmem", get_system_memory(),
                             0, IOP_SPACE_SIZE);
    memory_region_add_subregion(&s->space, 0, &s->sys_alias);
    memory_region_init_alias(&s->window, OBJECT(dev), "iop-window", s->dram, 0, 0x1000);
    memory_region_add_subregion_overlap(&s->space, 0, &s->window, IOP_WINDOW_PRIORITY);
    memory_region_set_enabled(&s->window, false);
    /* timebase reads skip the bql, as the pmgr's own timebase page does */
    memory_region_init_io(&s->timebase, OBJECT(dev), &iop_timebase_ops, s, "iop-timebase", 8);
    memory_region_enable_lockless_io(&s->timebase);
    memory_region_add_subregion_overlap(&s->space, S5L8930_PMGR_BASE + PMGR_TIMER_LO,
                                        &s->timebase, IOP_TIMEBASE_PRIORITY);

    if (!sysbus_realize(SYS_BUS_DEVICE(&s->vic), errp)) {
        return;
    }
    sysbus_mmio_map(SYS_BUS_DEVICE(&s->vic), 0, S5L8930_IOP_AUX_BASE);
    sysbus_connect_irq(SYS_BUS_DEVICE(&s->vic), 0, qdev_get_gpio_in(DEVICE(&s->cpu), ARM_CPU_IRQ));
    sysbus_connect_irq(SYS_BUS_DEVICE(&s->vic), 1, qdev_get_gpio_in(DEVICE(&s->cpu), ARM_CPU_FIQ));

    /* the firmware is linked for low vectors and runs only after the driver releases it */
    if (!object_property_set_bool(OBJECT(&s->cpu), "reset-hivecs", false, errp) ||
        !object_property_set_bool(OBJECT(&s->cpu), "start-powered-off", true, errp) ||
        !object_property_set_link(OBJECT(&s->cpu), "memory", OBJECT(&s->space), errp) ||
        !qdev_realize(DEVICE(&s->cpu), NULL, errp)) {
        return;
    }
}

static const Property iop_properties[] = {
    DEFINE_PROP_BOOL("trace", S5L8930IOPState, trace, false),
    DEFINE_PROP_BOOL("idle-sleep", S5L8930IOPState, idle_sleep, true),
    DEFINE_PROP_LINK("dram", S5L8930IOPState, dram, TYPE_MEMORY_REGION, MemoryRegion *),
};

static const VMStateDescription iop_vmstate = {
    .name = TYPE_S5L8930_IOP,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32_ARRAY(core_regs, S5L8930IOPState, IOP_WINDOW_WORDS),
        VMSTATE_BOOL(running, S5L8930IOPState),
        VMSTATE_END_OF_LIST()
    },
};

static void iop_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    ResettableClass *rc = RESETTABLE_CLASS(klass);

    rc->phases.hold = iop_reset_hold;
    dc->vmsd = &iop_vmstate;
    dc->realize = iop_realize;
    device_class_set_props(dc, iop_properties);
    dc->user_creatable = false;
}

static const TypeInfo iop_info = {
    .name = TYPE_S5L8930_IOP,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(S5L8930IOPState),
    .instance_init = iop_init,
    .class_init = iop_class_init,
};

static void iop_register_types(void)
{
    type_register_static(&iop_info);
}

type_init(iop_register_types)
