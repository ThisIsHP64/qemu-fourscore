/*
 * fourscore s5l8930 power manager: plls, clock and power gates, timer, watchdog
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_ARM_S5L8930_PMGR_H
#define HW_ARM_S5L8930_PMGR_H

#include "hw/core/sysbus.h"
#include "hw/core/irq.h"
#include "qemu/timer.h"
#include "qom/object.h"

#define TYPE_S5L8930_PMGR "s5l8930-pmgr"
OBJECT_DECLARE_SIMPLE_TYPE(S5L8930PMGRState, S5L8930_PMGR)

/* the device tree lists 0x6000, but iboot also uses the perf state word just past it */
#define S5L8930_PMGR_SIZE        0x8000
#define S5L8930_PMGR_REGS        (S5L8930_PMGR_SIZE / 4)

/* the a4 timebase runs from the 24 mhz crystal */
#define S5L8930_TIMEBASE_HZ      24000000ULL

/* register layout relative to the pmgr base (0xbf100000) */
#define PMGR_PLL_BASE            0x0000
#define PMGR_PLL_END             0x0040
#define PMGR_PLL_LOCKED          (1u << 29)
#define PMGR_GATE_BASE           0x1000
#define PMGR_GATE_END            0x2000
/* the timebase, timer and watchdog page, served without the bql (see pmgr.c) */
#define S5L8930_I2S0_BCLK_REG    0x104
#define PMGR_TIMER_PAGE          0x2000
#define PMGR_TIMER_PAGE_SIZE     0x1000
#define PMGR_TIMER_LO            0x2000
#define PMGR_TIMER_HI            0x2004
/* two one shot countdown timers: count at 0x2008 + 4n, control at 0x2010 + 4n */
#define PMGR_NUM_TIMERS          2
#define PMGR_TMR_COUNT(n)        (0x2008 + 4 * (n))
#define PMGR_TMR_CTRL(n)         (0x2010 + 4 * (n))
#define PMGR_TMR_ENABLE          (1u << 0)
#define PMGR_TMR_ACK             (1u << 1)
#define PMGR_WDT_CTRL            0x2020
#define PMGR_WDT_COUNT           0x2024
#define PMGR_WDT_CLEAR           0x202c
#define PMGR_WDT_RESET_ENABLE    (1u << 31)
#define PMGR_PERF_STATE          0x6000
#define PMGR_PERF_LEVEL_SHIFT    24

struct S5L8930PMGRState {
    SysBusDevice parent_obj;

    MemoryRegion iomem;
    MemoryRegion timer_page;
    uint32_t regs[S5L8930_PMGR_REGS];

    /* timebase offset so the counter starts at zero on reset rather than at host boot */
    int64_t timebase_start_ns;
    QEMUTimer *wdt_timer;

    QEMUTimer *tmr[PMGR_NUM_TIMERS];
    int64_t tmr_deadline_ns[PMGR_NUM_TIMERS];
    bool tmr_pending[PMGR_NUM_TIMERS];
    qemu_irq tmr_irq[PMGR_NUM_TIMERS];

    /* hardware performance level, which must match the fused perf bin */
    uint8_t perf_level;
    /* start with the plls and clock dividers llb programs, for boots that skip llb */
    bool preset_clocks;
};

uint64_t s5l8930_pmgr_timebase(S5L8930PMGRState *s);
/* a stored configuration word, for devices whose clock ios programs in the pmgr */
uint32_t s5l8930_pmgr_reg(S5L8930PMGRState *s, hwaddr offset);

#endif
