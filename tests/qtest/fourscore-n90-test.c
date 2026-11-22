/*
 * QTest testcase for the Fourscore n90 board (iPhone 4, Apple A4 / S5L8930)
 *
 * Exercises the vic, pmgr, chip id, i2c (with the d1815 pmu), spi and display
 * pipe models through their mmio windows. the board skips firmware loading
 * under qtest, so the machine starts without -bios.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/bitops.h"
#include "qemu/timer.h"
#include "qemu/bswap.h"
#include "libqtest.h"

#define N90_ARGS            "-M fourscore-n90"
#define SOC_PATH            "/machine/soc"

/* vic: four independent pl192 banks, 32 lines each */
#define VIC_BASE            0xbf200000ULL
#define VIC_BANK_STRIDE     0x10000
#define VIC_IRQSTATUS       0x000
#define VIC_FIQSTATUS       0x004
#define VIC_RAWINTR         0x008
#define VIC_INTSELECT       0x00c
#define VIC_INTENABLE       0x010
#define VIC_INTENCLEAR      0x014
#define VIC_SOFTINT         0x018
#define VIC_SOFTINTCLEAR    0x01c
#define VIC_SWPRIORITYMASK  0x024
#define VIC_VECTADDR(n)     (0x100 + 4 * (n))
#define VIC_VECTPRIORITY(n) (0x200 + 4 * (n))
#define VIC_ADDRESS         0xf00
#define VIC_ID_BASE         0xfe0

/* the arm cpu's unnamed gpio inputs */
#define CPU_IRQ_PIN         0
#define CPU_FIQ_PIN         1

#define PMGR_BASE           0xbf100000ULL
#define PMGR_PLL_BASE       0x0000
#define PMGR_PLL_END        0x0040
#define PMGR_PLL_LOCKED     (1u << 29)
#define PMGR_GATE_BASE      0x1000
#define PMGR_GATE_LAST      0x1ffc
#define PMGR_TIMER_LO       0x2000
#define PMGR_TIMER_HI       0x2004
#define PMGR_TMR_COUNT(n)   (0x2008 + 4 * (n))
#define PMGR_TMR_CTRL(n)    (0x2010 + 4 * (n))
#define PMGR_PERF_STATE     0x6000
#define TMR_ENABLE          (1u << 0)
#define TMR_ACK             (1u << 1)
#define TIMER0_IRQ          6
#define TIMER1_IRQ          5

#define CHIPID_BASE         0xbf500000ULL
#define CHIPID_FUSES        0x0
#define CHIPID_LOCK         0x4
#define CHIPID_ECID_LO      0x8
#define CHIPID_ECID_HI      0xc
/* production, secure, security domain 1, perf bin 2 */
#define RETAIL_FUSES        0x00000407u
#define DEFAULT_ECID        0x0000a3d1c5c0e004ULL

#define OTG_BASE            0x86100000ULL
#define OTG_GRSTCTL         0x010
#define OTG_GINTSTS         0x014
#define OTG_GINTMSK         0x018
#define OTG_DCTL            0x804
#define OTG_CSFTRST         (1u << 0)
#define OTG_DCTL_SFTDISCON  (1u << 1)
#define OTG_USBRST          (1u << 12)
#define OTG_ENUMDONE        (1u << 13)

#define I2C_BASE(n)         (0x83200000ULL + (n) * 0x100000)
#define I2C_IRQ(n)          (19 + (n))
#define I2C_ADDR            0x00
#define I2C_STATUS          0x0c
#define I2C_SUBADDR         0x10
#define I2C_COUNT           0x18
#define I2C_DATA            0x20
#define I2C_COMMAND         0x24
#define I2C_CMD_READ        4
#define I2C_CMD_WRITE       5
#define I2C_STATUS_DONE     (1u << 0)
#define I2C_STATUS_XFER     (1u << 4)
#define I2C_STATUS_NAK      (1u << 5)
#define PMU_ADDR            0x74

#define SPI_BASE(n)         (0x82000000ULL + (n) * 0x100000)
#define SPI_IRQ(n)          (29 + (n))
#define SPI_CTRL            0x00
#define SPI_SETUP           0x04
#define SPI_STATUS          0x08
#define SPI_PIN             0x0c
#define SPI_TXDATA          0x10
#define SPI_RXDATA          0x20
#define SPI_RXCOUNT         0x34
#define SPI_CTRL_START      (1u << 0)
#define SPI_CTRL_FLUSH_TX   (1u << 2)
#define SPI_CTRL_FLUSH_RX   (1u << 3)
#define SPI_SETUP_TX_IRQ    (1u << 21)
#define SPI_STATUS_DRAINED  (1u << 1)
#define SPI_STATUS_RX_DONE  (1u << 22)
#define SPI_TX_LEVEL(st)    (((st) >> 6) & 0x1f)
#define SPI_RX_LEVEL(st)    (((st) >> 11) & 0x1f)
#define SPI_FIFO_DEPTH      16

#define DISPLAYPIPE_BASE    0x89000000ULL
#define DISPLAYPIPE_END     0x7000

/* virtual time helpers; the pmgr timebase runs at 24 MHz */
#define US_TO_NS(us)        ((us) * 1000LL)
#define TICKS_PER_US        24

static uint64_t vic_reg_addr(unsigned bank, uint32_t reg)
{
    return VIC_BASE + (uint64_t)bank * VIC_BANK_STRIDE + reg;
}

static uint32_t vic_read(QTestState *qts, unsigned bank, uint32_t reg)
{
    return qtest_readl(qts, vic_reg_addr(bank, reg));
}

static void vic_write(QTestState *qts, unsigned bank, uint32_t reg, uint32_t v)
{
    qtest_writel(qts, vic_reg_addr(bank, reg), v);
}

/* raw state of one global input line, which is how device irqs are seen */
static bool vic_line_raw(QTestState *qts, unsigned line)
{
    return (vic_read(qts, line / 32, VIC_RAWINTR) >> (line % 32)) & 1;
}

static uint32_t pmgr_read(QTestState *qts, uint32_t reg)
{
    return qtest_readl(qts, PMGR_BASE + reg);
}

static void pmgr_write(QTestState *qts, uint32_t reg, uint32_t v)
{
    qtest_writel(qts, PMGR_BASE + reg, v);
}

static uint64_t pmgr_timebase(QTestState *qts)
{
    /* hi, lo, hi so a rollover between the reads is detected */
    uint32_t hi, lo;

    do {
        hi = pmgr_read(qts, PMGR_TIMER_HI);
        lo = pmgr_read(qts, PMGR_TIMER_LO);
    } while (hi != pmgr_read(qts, PMGR_TIMER_HI));
    return ((uint64_t)hi << 32) | lo;
}

/* drives a vic input pin directly, as a device irq would */
static void drive_vic_line(QTestState *qts, unsigned line, int level)
{
    qtest_set_irq_in(qts, SOC_PATH "/vic", NULL, line, level);
}

/* ---------------------------------------------------------------- vic */

static void test_vic_enable_clear(void)
{
    QTestState *qts = qtest_init(N90_ARGS);

    for (unsigned bank = 0; bank < 4; bank++) {
        g_assert_cmphex(vic_read(qts, bank, VIC_INTENABLE), ==, 0);
        vic_write(qts, bank, VIC_INTENABLE, 0x0000f00f);
        g_assert_cmphex(vic_read(qts, bank, VIC_INTENABLE), ==, 0x0000f00f);
        /* enable is write one to set, so a second write accumulates */
        vic_write(qts, bank, VIC_INTENABLE, 0x00ff0000);
        g_assert_cmphex(vic_read(qts, bank, VIC_INTENABLE), ==, 0x00fff00f);
        vic_write(qts, bank, VIC_INTENCLEAR, 0x0000f000);
        g_assert_cmphex(vic_read(qts, bank, VIC_INTENABLE), ==, 0x00ff000f);
        vic_write(qts, bank, VIC_INTENCLEAR, 0xffffffff);
        g_assert_cmphex(vic_read(qts, bank, VIC_INTENABLE), ==, 0);
    }
    qtest_quit(qts);
}

static void test_vic_softint(void)
{
    QTestState *qts = qtest_init(N90_ARGS);

    vic_write(qts, 0, VIC_SOFTINT, 0x14);
    g_assert_cmphex(vic_read(qts, 0, VIC_SOFTINT), ==, 0x14);
    g_assert_cmphex(vic_read(qts, 0, VIC_RAWINTR), ==, 0x14);
    /* raw shows the source, status additionally needs the enable bit */
    g_assert_cmphex(vic_read(qts, 0, VIC_IRQSTATUS), ==, 0);

    vic_write(qts, 0, VIC_INTENABLE, 0x04);
    g_assert_cmphex(vic_read(qts, 0, VIC_IRQSTATUS), ==, 0x04);
    vic_write(qts, 0, VIC_INTENABLE, 0x10);
    g_assert_cmphex(vic_read(qts, 0, VIC_IRQSTATUS), ==, 0x14);

    /* other banks are unaffected */
    g_assert_cmphex(vic_read(qts, 1, VIC_RAWINTR), ==, 0);

    vic_write(qts, 0, VIC_SOFTINTCLEAR, 0x04);
    g_assert_cmphex(vic_read(qts, 0, VIC_RAWINTR), ==, 0x10);
    g_assert_cmphex(vic_read(qts, 0, VIC_IRQSTATUS), ==, 0x10);
    vic_write(qts, 0, VIC_INTENCLEAR, 0x10);
    g_assert_cmphex(vic_read(qts, 0, VIC_IRQSTATUS), ==, 0);
    g_assert_cmphex(vic_read(qts, 0, VIC_RAWINTR), ==, 0x10);
    qtest_quit(qts);
}

static void test_vic_hw_lines_per_bank(void)
{
    QTestState *qts = qtest_init(N90_ARGS);

    /* global line 33 is bank 1 line 1 and must not leak into bank 0 */
    drive_vic_line(qts, 33, 1);
    g_assert_cmphex(vic_read(qts, 1, VIC_RAWINTR), ==, 0x2);
    g_assert_cmphex(vic_read(qts, 0, VIC_RAWINTR), ==, 0);
    drive_vic_line(qts, 127, 1);
    g_assert_cmphex(vic_read(qts, 3, VIC_RAWINTR), ==, 0x80000000);
    drive_vic_line(qts, 33, 0);
    g_assert_cmphex(vic_read(qts, 1, VIC_RAWINTR), ==, 0);
    qtest_quit(qts);
}

static void test_vic_vector_regs(void)
{
    QTestState *qts = qtest_init(N90_ARGS);

    for (unsigned bank = 0; bank < 4; bank++) {
        for (unsigned n = 0; n < 32; n += 7) {
            g_assert_cmphex(vic_read(qts, bank, VIC_VECTADDR(n)), ==, 0);
            /* priorities come out of reset at the lowest level */
            g_assert_cmphex(vic_read(qts, bank, VIC_VECTPRIORITY(n)), ==, 0xf);
            vic_write(qts, bank, VIC_VECTADDR(n), 0xc0de0000 + bank * 32 + n);
            vic_write(qts, bank, VIC_VECTPRIORITY(n), n % 16);
            g_assert_cmphex(vic_read(qts, bank, VIC_VECTADDR(n)), ==,
                            0xc0de0000 + bank * 32 + n);
            g_assert_cmphex(vic_read(qts, bank, VIC_VECTPRIORITY(n)), ==,
                            n % 16);
        }
    }
    /* only four priority bits exist */
    vic_write(qts, 0, VIC_VECTPRIORITY(1), 0xfffffff3);
    g_assert_cmphex(vic_read(qts, 0, VIC_VECTPRIORITY(1)), ==, 0x3);
    qtest_quit(qts);
}

static void test_vic_address_priority(void)
{
    QTestState *qts = qtest_init(N90_ARGS);

    vic_write(qts, 0, VIC_VECTADDR(3), 0xa3);
    vic_write(qts, 0, VIC_VECTPRIORITY(3), 4);
    vic_write(qts, 0, VIC_VECTADDR(7), 0xa7);
    vic_write(qts, 0, VIC_VECTPRIORITY(7), 2);
    vic_write(qts, 0, VIC_VECTADDR(9), 0xa9);
    vic_write(qts, 0, VIC_VECTPRIORITY(9), 2);
    vic_write(qts, 0, VIC_VECTADDR(20), 0xb0);
    vic_write(qts, 0, VIC_VECTPRIORITY(20), 1);

    vic_write(qts, 0, VIC_INTENABLE, BIT(3) | BIT(7) | BIT(9) | BIT(20));
    vic_write(qts, 0, VIC_SOFTINT, BIT(3) | BIT(7) | BIT(9));

    /* priority 2 beats 4, and equal priorities resolve to the lowest line */
    g_assert_cmphex(vic_read(qts, 0, VIC_ADDRESS), ==, 0xa7);
    /* everything at or below the level in service is masked until the write */
    g_assert_cmphex(vic_read(qts, 0, VIC_ADDRESS), ==, 0xa7);

    vic_write(qts, 0, VIC_SOFTINTCLEAR, BIT(7));
    vic_write(qts, 0, VIC_ADDRESS, 0);
    g_assert_cmphex(vic_read(qts, 0, VIC_ADDRESS), ==, 0xa9);
    vic_write(qts, 0, VIC_SOFTINTCLEAR, BIT(9));
    vic_write(qts, 0, VIC_ADDRESS, 0);
    g_assert_cmphex(vic_read(qts, 0, VIC_ADDRESS), ==, 0xa3);

    /* a strictly higher priority preempts what is in service */
    vic_write(qts, 0, VIC_SOFTINT, BIT(20));
    g_assert_cmphex(vic_read(qts, 0, VIC_ADDRESS), ==, 0xb0);

    /* each write retires one level, innermost first */
    vic_write(qts, 0, VIC_SOFTINTCLEAR, BIT(20) | BIT(3));
    vic_write(qts, 0, VIC_ADDRESS, 0);
    vic_write(qts, 0, VIC_ADDRESS, 0);
    vic_write(qts, 0, VIC_SOFTINT, BIT(3));
    g_assert_cmphex(vic_read(qts, 0, VIC_ADDRESS), ==, 0xa3);
    qtest_quit(qts);
}

static void test_vic_address_banks_independent(void)
{
    QTestState *qts = qtest_init(N90_ARGS);

    vic_write(qts, 0, VIC_VECTADDR(1), 0x1111);
    vic_write(qts, 0, VIC_VECTPRIORITY(1), 5);
    vic_write(qts, 2, VIC_VECTADDR(1), 0x2222);
    vic_write(qts, 2, VIC_VECTPRIORITY(1), 5);
    vic_write(qts, 0, VIC_INTENABLE, BIT(1));
    vic_write(qts, 2, VIC_INTENABLE, BIT(1));
    vic_write(qts, 0, VIC_SOFTINT, BIT(1));
    vic_write(qts, 2, VIC_SOFTINT, BIT(1));

    /* servicing bank 0 must not mask bank 2 at the same priority */
    g_assert_cmphex(vic_read(qts, 0, VIC_ADDRESS), ==, 0x1111);
    g_assert_cmphex(vic_read(qts, 2, VIC_ADDRESS), ==, 0x2222);
    qtest_quit(qts);
}

static void test_vic_swpriority_mask(void)
{
    QTestState *qts = qtest_init(N90_ARGS);

    g_assert_cmphex(vic_read(qts, 0, VIC_SWPRIORITYMASK), ==, 0xffff);
    qtest_irq_intercept_in(qts, SOC_PATH "/cpu");

    vic_write(qts, 0, VIC_VECTADDR(5), 0x5555);
    vic_write(qts, 0, VIC_VECTPRIORITY(5), 3);
    vic_write(qts, 0, VIC_INTENABLE, BIT(5));
    vic_write(qts, 0, VIC_SOFTINT, BIT(5));
    g_assert_true(qtest_get_irq(qts, CPU_IRQ_PIN));

    /* masking priority 3 hides the line from the cpu and from vicaddress */
    vic_write(qts, 0, VIC_SWPRIORITYMASK, 0xffff & ~BIT(3));
    g_assert_cmphex(vic_read(qts, 0, VIC_SWPRIORITYMASK), ==, 0xfff7);
    g_assert_false(qtest_get_irq(qts, CPU_IRQ_PIN));
    g_assert_cmphex(vic_read(qts, 0, VIC_ADDRESS), ==, 0);
    /* the status register is not affected by the priority mask */
    g_assert_cmphex(vic_read(qts, 0, VIC_IRQSTATUS), ==, BIT(5));

    vic_write(qts, 0, VIC_SWPRIORITYMASK, 0xffff);
    g_assert_true(qtest_get_irq(qts, CPU_IRQ_PIN));
    g_assert_cmphex(vic_read(qts, 0, VIC_ADDRESS), ==, 0x5555);
    /* now in service, the line drops until the handler writes vicaddress */
    g_assert_false(qtest_get_irq(qts, CPU_IRQ_PIN));
    qtest_quit(qts);
}

static void test_vic_fiq_select(void)
{
    QTestState *qts = qtest_init(N90_ARGS);

    qtest_irq_intercept_in(qts, SOC_PATH "/cpu");
    vic_write(qts, 1, VIC_INTENABLE, BIT(4));
    vic_write(qts, 1, VIC_SOFTINT, BIT(4));
    g_assert_cmphex(vic_read(qts, 1, VIC_IRQSTATUS), ==, BIT(4));
    g_assert_true(qtest_get_irq(qts, CPU_IRQ_PIN));
    g_assert_false(qtest_get_irq(qts, CPU_FIQ_PIN));

    vic_write(qts, 1, VIC_INTSELECT, BIT(4));
    g_assert_cmphex(vic_read(qts, 1, VIC_INTSELECT), ==, BIT(4));
    g_assert_cmphex(vic_read(qts, 1, VIC_IRQSTATUS), ==, 0);
    g_assert_cmphex(vic_read(qts, 1, VIC_FIQSTATUS), ==, BIT(4));
    g_assert_false(qtest_get_irq(qts, CPU_IRQ_PIN));
    g_assert_true(qtest_get_irq(qts, CPU_FIQ_PIN));

    /* the raw view is independent of the routing */
    g_assert_cmphex(vic_read(qts, 1, VIC_RAWINTR), ==, BIT(4));

    vic_write(qts, 1, VIC_INTSELECT, 0);
    g_assert_cmphex(vic_read(qts, 1, VIC_FIQSTATUS), ==, 0);
    g_assert_false(qtest_get_irq(qts, CPU_FIQ_PIN));
    qtest_quit(qts);
}

static void test_vic_cpu_irq_is_or_of_banks(void)
{
    QTestState *qts = qtest_init(N90_ARGS);

    qtest_irq_intercept_in(qts, SOC_PATH "/cpu");
    g_assert_false(qtest_get_irq(qts, CPU_IRQ_PIN));
    vic_write(qts, 3, VIC_INTENABLE, BIT(0));
    drive_vic_line(qts, 96, 1);
    g_assert_true(qtest_get_irq(qts, CPU_IRQ_PIN));
    drive_vic_line(qts, 96, 0);
    g_assert_false(qtest_get_irq(qts, CPU_IRQ_PIN));
    qtest_quit(qts);
}

static void test_vic_peripheral_id(void)
{
    static const uint8_t id[8] = { 0x92, 0x11, 0x04, 0x00,
                                   0x0d, 0xf0, 0x05, 0xb1 };
    QTestState *qts = qtest_init(N90_ARGS);

    for (unsigned bank = 0; bank < 4; bank++) {
        for (unsigned i = 0; i < ARRAY_SIZE(id); i++) {
            g_assert_cmphex(vic_read(qts, bank, VIC_ID_BASE + 4 * i), ==,
                            id[i]);
        }
    }
    qtest_quit(qts);
}

/* --------------------------------------------------------------- pmgr */

static void test_pmgr_pll_lock(void)
{
    QTestState *qts = qtest_init(N90_ARGS);

    for (uint32_t off = PMGR_PLL_BASE; off < PMGR_PLL_END; off += 4) {
        g_assert_true(pmgr_read(qts, off) & PMGR_PLL_LOCKED);
    }
    /* lock is forced on top of whatever the guest programs */
    pmgr_write(qts, 0x8, 0x00000123);
    g_assert_cmphex(pmgr_read(qts, 0x8), ==, PMGR_PLL_LOCKED | 0x123);
    pmgr_write(qts, 0x8, 0);
    g_assert_true(pmgr_read(qts, 0x8) & PMGR_PLL_LOCKED);
    qtest_quit(qts);
}

static void test_pmgr_gate_mirror(void)
{
    QTestState *qts = qtest_init(N90_ARGS);

    pmgr_write(qts, PMGR_GATE_BASE, 0x5);
    g_assert_cmphex(pmgr_read(qts, PMGR_GATE_BASE), ==, 0x55);
    pmgr_write(qts, PMGR_GATE_BASE + 4, 0xa);
    g_assert_cmphex(pmgr_read(qts, PMGR_GATE_BASE + 4), ==, 0xaa);
    pmgr_write(qts, PMGR_GATE_LAST, 0x3);
    g_assert_cmphex(pmgr_read(qts, PMGR_GATE_LAST), ==, 0x33);

    /* a stale actual state is overwritten and other bits are kept */
    pmgr_write(qts, PMGR_GATE_BASE, 0xf0);
    g_assert_cmphex(pmgr_read(qts, PMGR_GATE_BASE), ==, 0x00);
    pmgr_write(qts, PMGR_GATE_BASE, 0x00000f03);
    g_assert_cmphex(pmgr_read(qts, PMGR_GATE_BASE), ==, 0x00000f33);
    pmgr_write(qts, PMGR_GATE_BASE, 0x80000000);
    g_assert_cmphex(pmgr_read(qts, PMGR_GATE_BASE), ==, 0x80000000);
    qtest_quit(qts);
}

static void test_pmgr_timebase(void)
{
    QTestState *qts = qtest_init(N90_ARGS);
    uint64_t t0, t1;

    t0 = pmgr_timebase(qts);
    g_assert_cmpuint(t0, ==, pmgr_timebase(qts));

    qtest_clock_step(qts, US_TO_NS(1000));
    t1 = pmgr_timebase(qts);
    /* one millisecond is 24000 ticks, give or take rounding of the origin */
    g_assert_cmpuint(t1 - t0, >=, 1000 * TICKS_PER_US - 1);
    g_assert_cmpuint(t1 - t0, <=, 1000 * TICKS_PER_US + 1);

    qtest_clock_step(qts, US_TO_NS(1));
    g_assert_cmpuint(pmgr_timebase(qts) - t1, >=, TICKS_PER_US - 1);
    g_assert_cmpuint(pmgr_timebase(qts) - t1, <=, TICKS_PER_US + 1);

    /* the timebase is read only */
    t0 = pmgr_timebase(qts);
    pmgr_write(qts, PMGR_TIMER_LO, 0);
    pmgr_write(qts, PMGR_TIMER_HI, 0);
    g_assert_cmpuint(pmgr_timebase(qts), ==, t0);
    qtest_quit(qts);
}

static void test_pmgr_timebase_64bit(void)
{
    QTestState *qts = qtest_init(N90_ARGS);
    uint64_t t0 = pmgr_timebase(qts);
    uint64_t t1;

    /* 200 seconds is 4.8e9 ticks, which needs the high word */
    qtest_clock_step(qts, 200LL * NANOSECONDS_PER_SECOND);
    g_assert_cmpuint(pmgr_read(qts, PMGR_TIMER_HI), ==, 1);
    t1 = pmgr_timebase(qts);
    g_assert_cmpuint(t1 - t0, >=, 4800000000ULL - 1);
    g_assert_cmpuint(t1 - t0, <=, 4800000000ULL + 1);
    qtest_quit(qts);
}

static void test_pmgr_timer0_oneshot(void)
{
    QTestState *qts = qtest_init(N90_ARGS);

    g_assert_false(vic_line_raw(qts, TIMER0_IRQ));

    /* 2400 ticks at 24 MHz is 100 us */
    pmgr_write(qts, PMGR_TMR_COUNT(0), 2400);
    pmgr_write(qts, PMGR_TMR_CTRL(0), TMR_ENABLE);
    g_assert_cmphex(pmgr_read(qts, PMGR_TMR_CTRL(0)), ==, TMR_ENABLE);

    qtest_clock_step(qts, US_TO_NS(40));
    g_assert_false(vic_line_raw(qts, TIMER0_IRQ));
    /* the count register reads the time remaining */
    g_assert_cmpuint(pmgr_read(qts, PMGR_TMR_COUNT(0)), >=, 1440 - 1);
    g_assert_cmpuint(pmgr_read(qts, PMGR_TMR_COUNT(0)), <=, 1440 + 1);
    qtest_clock_step(qts, US_TO_NS(59));
    g_assert_false(vic_line_raw(qts, TIMER0_IRQ));
    qtest_clock_step(qts, US_TO_NS(2));
    g_assert_true(vic_line_raw(qts, TIMER0_IRQ));
    g_assert_cmphex(vic_read(qts, 0, VIC_RAWINTR), ==, BIT(TIMER0_IRQ));
    g_assert_cmpuint(pmgr_read(qts, PMGR_TMR_COUNT(0)), ==, 0);

    /* the line is a level and stays up until acknowledged */
    qtest_clock_step(qts, US_TO_NS(1000));
    g_assert_true(vic_line_raw(qts, TIMER0_IRQ));
    vic_write(qts, 0, VIC_INTENABLE, BIT(TIMER0_IRQ));
    g_assert_cmphex(vic_read(qts, 0, VIC_IRQSTATUS), ==, BIT(TIMER0_IRQ));

    pmgr_write(qts, PMGR_TMR_CTRL(0), TMR_ACK);
    g_assert_false(vic_line_raw(qts, TIMER0_IRQ));
    g_assert_cmphex(vic_read(qts, 0, VIC_IRQSTATUS), ==, 0);

    /* one shot: nothing fires again without rearming */
    qtest_clock_step(qts, US_TO_NS(1000));
    g_assert_false(vic_line_raw(qts, TIMER0_IRQ));

    /* iboot rearms by writing enable and ack together */
    pmgr_write(qts, PMGR_TMR_COUNT(0), 240);
    pmgr_write(qts, PMGR_TMR_CTRL(0), TMR_ENABLE | TMR_ACK);
    qtest_clock_step(qts, US_TO_NS(5));
    g_assert_false(vic_line_raw(qts, TIMER0_IRQ));
    qtest_clock_step(qts, US_TO_NS(6));
    g_assert_true(vic_line_raw(qts, TIMER0_IRQ));
    qtest_quit(qts);
}

static void test_pmgr_timer_disable(void)
{
    QTestState *qts = qtest_init(N90_ARGS);

    pmgr_write(qts, PMGR_TMR_COUNT(0), 2400);
    pmgr_write(qts, PMGR_TMR_CTRL(0), TMR_ENABLE);
    qtest_clock_step(qts, US_TO_NS(50));
    pmgr_write(qts, PMGR_TMR_CTRL(0), 0);
    g_assert_cmphex(pmgr_read(qts, PMGR_TMR_CTRL(0)), ==, 0);
    qtest_clock_step(qts, US_TO_NS(5000));
    g_assert_false(vic_line_raw(qts, TIMER0_IRQ));
    g_assert_cmpuint(pmgr_read(qts, PMGR_TMR_COUNT(0)), ==, 0);
    qtest_quit(qts);
}

static void test_pmgr_timer_stop_with_ack(void)
{
    QTestState *qts = qtest_init(N90_ARGS);

    /* iboot writes 2 to stop a timer: no enable, so it must not fire */
    pmgr_write(qts, PMGR_TMR_COUNT(0), 2400);
    pmgr_write(qts, PMGR_TMR_CTRL(0), TMR_ENABLE);
    pmgr_write(qts, PMGR_TMR_CTRL(0), TMR_ACK);
    qtest_clock_step(qts, US_TO_NS(5000));
    g_assert_false(vic_line_raw(qts, TIMER0_IRQ));
    qtest_quit(qts);
}

static void test_pmgr_timer1(void)
{
    QTestState *qts = qtest_init(N90_ARGS);

    /* timer 1 is 50 us, timer 0 is 200 us, and each has its own line */
    pmgr_write(qts, PMGR_TMR_COUNT(0), 4800);
    pmgr_write(qts, PMGR_TMR_COUNT(1), 1200);
    pmgr_write(qts, PMGR_TMR_CTRL(0), TMR_ENABLE);
    pmgr_write(qts, PMGR_TMR_CTRL(1), TMR_ENABLE);

    qtest_clock_step(qts, US_TO_NS(49));
    g_assert_cmphex(vic_read(qts, 0, VIC_RAWINTR), ==, 0);
    qtest_clock_step(qts, US_TO_NS(2));
    g_assert_cmphex(vic_read(qts, 0, VIC_RAWINTR), ==, BIT(TIMER1_IRQ));
    qtest_clock_step(qts, US_TO_NS(150));
    g_assert_cmphex(vic_read(qts, 0, VIC_RAWINTR), ==,
                    BIT(TIMER1_IRQ) | BIT(TIMER0_IRQ));

    /* acking one leaves the other pending */
    pmgr_write(qts, PMGR_TMR_CTRL(1), TMR_ACK);
    g_assert_cmphex(vic_read(qts, 0, VIC_RAWINTR), ==, BIT(TIMER0_IRQ));
    pmgr_write(qts, PMGR_TMR_CTRL(0), TMR_ACK);
    g_assert_cmphex(vic_read(qts, 0, VIC_RAWINTR), ==, 0);
    qtest_quit(qts);
}

static void test_pmgr_perf_state(void)
{
    QTestState *qts = qtest_init(N90_ARGS);

    g_assert_cmphex(pmgr_read(qts, PMGR_PERF_STATE) >> 24, ==, 2);
    /* the level is hardware owned, other bits are plain storage */
    pmgr_write(qts, PMGR_PERF_STATE, 0xff000012);
    g_assert_cmphex(pmgr_read(qts, PMGR_PERF_STATE), ==, 0x02000012);
    pmgr_write(qts, PMGR_PERF_STATE, 0);
    g_assert_cmphex(pmgr_read(qts, PMGR_PERF_STATE), ==, 0x02000000);
    qtest_quit(qts);
}

/* ------------------------------------------------------------ chip id */

static void test_chipid_defaults(void)
{
    QTestState *qts = qtest_init(N90_ARGS);

    g_assert_cmphex(qtest_readl(qts, CHIPID_BASE + CHIPID_FUSES), ==,
                    RETAIL_FUSES);
    g_assert_cmphex(qtest_readl(qts, CHIPID_BASE + CHIPID_ECID_LO), ==,
                    (uint32_t)DEFAULT_ECID);
    g_assert_cmphex(qtest_readl(qts, CHIPID_BASE + CHIPID_ECID_HI), ==,
                    DEFAULT_ECID >> 32);

    /* the fuses are read only */
    qtest_writel(qts, CHIPID_BASE + CHIPID_FUSES, 0xffffffff);
    qtest_writel(qts, CHIPID_BASE + CHIPID_ECID_LO, 0);
    qtest_writel(qts, CHIPID_BASE + CHIPID_ECID_HI, 0);
    g_assert_cmphex(qtest_readl(qts, CHIPID_BASE + CHIPID_FUSES), ==,
                    RETAIL_FUSES);
    g_assert_cmphex(qtest_readl(qts, CHIPID_BASE + CHIPID_ECID_LO), ==,
                    (uint32_t)DEFAULT_ECID);
    g_assert_cmphex(qtest_readl(qts, CHIPID_BASE + CHIPID_ECID_HI), ==,
                    DEFAULT_ECID >> 32);
    qtest_quit(qts);
}

static void test_chipid_lock_sticky(void)
{
    QTestState *qts = qtest_init(N90_ARGS);

    g_assert_cmphex(qtest_readl(qts, CHIPID_BASE + CHIPID_LOCK), ==, 0);
    qtest_writel(qts, CHIPID_BASE + CHIPID_LOCK, 0x80000000);
    g_assert_cmphex(qtest_readl(qts, CHIPID_BASE + CHIPID_LOCK), ==,
                    0x80000000);
    /* once set, the lock cannot be cleared by writing zero */
    qtest_writel(qts, CHIPID_BASE + CHIPID_LOCK, 0);
    g_assert_cmphex(qtest_readl(qts, CHIPID_BASE + CHIPID_LOCK), ==,
                    0x80000000);
    qtest_writel(qts, CHIPID_BASE + CHIPID_LOCK, 0x00000001);
    g_assert_cmphex(qtest_readl(qts, CHIPID_BASE + CHIPID_LOCK), ==,
                    0x80000001);
    qtest_quit(qts);
}

static void test_chipid_custom_ecid(void)
{
    QTestState *qts = qtest_init(N90_ARGS ",ecid=0x1122334455667788");

    g_assert_cmphex(qtest_readl(qts, CHIPID_BASE + CHIPID_ECID_LO), ==,
                    0x55667788);
    g_assert_cmphex(qtest_readl(qts, CHIPID_BASE + CHIPID_ECID_HI), ==,
                    0x11223344);
    /* the fuse word is independent of the ecid */
    g_assert_cmphex(qtest_readl(qts, CHIPID_BASE + CHIPID_FUSES), ==,
                    RETAIL_FUSES);
    qtest_quit(qts);
}

static void test_chipid_default_ecid_is_supported_unit(void)
{
    QTestState *qts = qtest_init(N90_ARGS);
    uint32_t hi = qtest_readl(qts, CHIPID_BASE + CHIPID_ECID_HI);

    /* iboot halts with "this unit is not supported" unless bits 15:10 exceed 16 */
    g_assert_cmpuint((hi >> 10) & 0x3f, >, 16);
    qtest_quit(qts);
}

static void test_chipid_perf_bin_matches_pmgr(void)
{
    QTestState *qts = qtest_init(N90_ARGS);
    uint32_t fuses = qtest_readl(qts, CHIPID_BASE + CHIPID_FUSES);

    /* iboot panics if the fused performance bin and the pmgr disagree */
    g_assert_cmphex((fuses >> 9) & 0x7f, ==,
                    pmgr_read(qts, PMGR_PERF_STATE) >> 24);
    qtest_quit(qts);
}

/* ----------------------------------------------------------------- usb otg */

/* iboot never writes dctl; unmasking the reset interrupts is its "ready" signal */
static void test_otg_connects_when_reset_irq_unmasked(void)
{
    QTestState *qts = qtest_init(N90_ARGS);

    g_assert_cmphex(qtest_readl(qts, OTG_BASE + OTG_DCTL) & OTG_DCTL_SFTDISCON,
                    ==, 0);
    g_assert_cmphex(qtest_readl(qts, OTG_BASE + OTG_GINTSTS) &
                    (OTG_USBRST | OTG_ENUMDONE), ==, 0);

    qtest_writel(qts, OTG_BASE + OTG_GINTMSK, OTG_USBRST | OTG_ENUMDONE);
    g_assert_cmphex(qtest_readl(qts, OTG_BASE + OTG_GINTSTS) &
                    (OTG_USBRST | OTG_ENUMDONE), ==,
                    OTG_USBRST | OTG_ENUMDONE);

    /* the pending bits are write one to clear */
    qtest_writel(qts, OTG_BASE + OTG_GINTSTS, OTG_USBRST | OTG_ENUMDONE);
    g_assert_cmphex(qtest_readl(qts, OTG_BASE + OTG_GINTSTS) &
                    (OTG_USBRST | OTG_ENUMDONE), ==, 0);
    qtest_quit(qts);
}

static void test_otg_soft_disconnect_blocks_connect(void)
{
    QTestState *qts = qtest_init(N90_ARGS);

    qtest_writel(qts, OTG_BASE + OTG_DCTL, OTG_DCTL_SFTDISCON);
    qtest_writel(qts, OTG_BASE + OTG_GINTMSK, OTG_USBRST | OTG_ENUMDONE);
    g_assert_cmphex(qtest_readl(qts, OTG_BASE + OTG_GINTSTS) &
                    (OTG_USBRST | OTG_ENUMDONE), ==, 0);

    /* firmware that does clear soft disconnect still connects */
    qtest_writel(qts, OTG_BASE + OTG_DCTL, 0);
    g_assert_cmphex(qtest_readl(qts, OTG_BASE + OTG_GINTSTS) &
                    (OTG_USBRST | OTG_ENUMDONE), ==,
                    OTG_USBRST | OTG_ENUMDONE);
    qtest_quit(qts);
}

static void test_otg_core_reset_disconnects(void)
{
    QTestState *qts = qtest_init(N90_ARGS);

    qtest_writel(qts, OTG_BASE + OTG_GINTMSK, OTG_USBRST);
    qtest_writel(qts, OTG_BASE + OTG_GINTSTS, OTG_USBRST | OTG_ENUMDONE);
    qtest_writel(qts, OTG_BASE + OTG_GRSTCTL, OTG_CSFTRST);
    /* a reset core is idle again until firmware unmasks the interrupt */
    g_assert_cmphex(qtest_readl(qts, OTG_BASE + OTG_GINTMSK), ==, 0);
    g_assert_cmphex(qtest_readl(qts, OTG_BASE + OTG_GINTSTS) &
                    (OTG_USBRST | OTG_ENUMDONE), ==, 0);
    qtest_writel(qts, OTG_BASE + OTG_GINTMSK, OTG_USBRST);
    g_assert_cmphex(qtest_readl(qts, OTG_BASE + OTG_GINTSTS) &
                    (OTG_USBRST | OTG_ENUMDONE), ==,
                    OTG_USBRST | OTG_ENUMDONE);
    qtest_quit(qts);
}

/* ----------------------------------------------------------------- iop */

#define IOP_BASE            0x86300000ULL
#define IOP_AUX_BASE        0xbf300000ULL
#define IOP_CONTROL         0x100
#define IOP_RUN             0x1
#define IOP_STOPPED         0x2
#define IOP_HALT            0x10

static void test_iop_halt_and_run(void)
{
    QTestState *qts = qtest_init(N90_ARGS);

    /* the core comes out of reset held, so a halt request reads back stopped */
    g_assert_cmphex(qtest_readl(qts, IOP_BASE + IOP_CONTROL), ==, IOP_STOPPED);
    qtest_writel(qts, IOP_BASE + IOP_CONTROL, IOP_HALT);
    g_assert_cmphex(qtest_readl(qts, IOP_BASE + IOP_CONTROL) & IOP_STOPPED, ==, IOP_STOPPED);
    qtest_writel(qts, IOP_BASE + IOP_CONTROL, IOP_RUN);
    g_assert_cmphex(qtest_readl(qts, IOP_BASE + IOP_CONTROL), ==, IOP_RUN);
    /* halt wins over a simultaneous run bit */
    qtest_writel(qts, IOP_BASE + IOP_CONTROL, IOP_HALT | IOP_RUN);
    g_assert_cmphex(qtest_readl(qts, IOP_BASE + IOP_CONTROL), ==, IOP_STOPPED);
    /* the sleep path stops a running core by clearing the run bit */
    qtest_writel(qts, IOP_BASE + IOP_CONTROL, IOP_RUN);
    g_assert_cmphex(qtest_readl(qts, IOP_BASE + IOP_CONTROL), ==, IOP_RUN);
    qtest_writel(qts, IOP_BASE + IOP_CONTROL, 0);
    g_assert_cmphex(qtest_readl(qts, IOP_BASE + IOP_CONTROL), ==, IOP_STOPPED);
    qtest_quit(qts);
}

static void test_iop_registers_store_values(void)
{
    QTestState *qts = qtest_init(N90_ARGS);

    qtest_writel(qts, IOP_BASE + 0x110, 0x12345678);
    qtest_writel(qts, IOP_BASE + 0x118, 0x86300000);
    g_assert_cmphex(qtest_readl(qts, IOP_BASE + 0x110), ==, 0x12345678);
    g_assert_cmphex(qtest_readl(qts, IOP_BASE + 0x118), ==, 0x86300000);
    qtest_quit(qts);
}

/* the second window is the iop's own pl192: a soft interrupt shows up in its raw status */
static void test_iop_vic_softint_doorbell(void)
{
    QTestState *qts = qtest_init(N90_ARGS);

    g_assert_cmphex(qtest_readl(qts, IOP_AUX_BASE + VIC_RAWINTR), ==, 0);
    qtest_writel(qts, IOP_AUX_BASE + VIC_SOFTINT, 1u << 3);
    g_assert_cmphex(qtest_readl(qts, IOP_AUX_BASE + VIC_RAWINTR), ==, 1u << 3);
    /* masked until the firmware enables the line, then it is reported */
    g_assert_cmphex(qtest_readl(qts, IOP_AUX_BASE + VIC_IRQSTATUS), ==, 0);
    qtest_writel(qts, IOP_AUX_BASE + VIC_INTENABLE, 1u << 3);
    g_assert_cmphex(qtest_readl(qts, IOP_AUX_BASE + VIC_IRQSTATUS), ==, 1u << 3);
    qtest_writel(qts, IOP_AUX_BASE + VIC_SOFTINTCLEAR, 1u << 3);
    g_assert_cmphex(qtest_readl(qts, IOP_AUX_BASE + VIC_IRQSTATUS), ==, 0);
    /* the application vic does not see the iop's soft interrupt */
    g_assert_cmphex(qtest_readl(qts, VIC_BASE + VIC_RAWINTR), ==, 0);
    qtest_quit(qts);
}

/* ----------------------------------------------------- i2c and the pmu */

static uint8_t i2c_status(QTestState *qts, unsigned n)
{
    return qtest_readb(qts, I2C_BASE(n) + I2C_STATUS);
}

static void i2c_setup(QTestState *qts, unsigned n, uint8_t addr, uint8_t sub,
                      uint8_t count)
{
    qtest_writeb(qts, I2C_BASE(n) + I2C_ADDR, addr);
    qtest_writeb(qts, I2C_BASE(n) + I2C_SUBADDR, sub);
    qtest_writeb(qts, I2C_BASE(n) + I2C_COUNT, count);
}

static void i2c_write_data(QTestState *qts, unsigned n, uint8_t addr,
                           uint8_t sub, const uint8_t *data, unsigned len)
{
    i2c_setup(qts, n, addr, sub, len);
    for (unsigned i = 0; i < len; i++) {
        qtest_writeb(qts, I2C_BASE(n) + I2C_DATA, data[i]);
    }
    qtest_writeb(qts, I2C_BASE(n) + I2C_COMMAND, I2C_CMD_WRITE);
}

static void i2c_read_data(QTestState *qts, unsigned n, uint8_t addr,
                          uint8_t sub, uint8_t *data, unsigned len)
{
    i2c_setup(qts, n, addr, sub, len);
    qtest_writeb(qts, I2C_BASE(n) + I2C_COMMAND, I2C_CMD_READ);
    for (unsigned i = 0; i < len; i++) {
        data[i] = qtest_readb(qts, I2C_BASE(n) + I2C_DATA);
    }
}

static void test_i2c_registers(void)
{
    QTestState *qts = qtest_init(N90_ARGS);

    for (unsigned n = 0; n < 3; n++) {
        g_assert_cmphex(i2c_status(qts, n), ==, 0);
        /* the slave address is 7 bit */
        qtest_writeb(qts, I2C_BASE(n) + I2C_ADDR, 0xf4);
        g_assert_cmphex(qtest_readb(qts, I2C_BASE(n) + I2C_ADDR), ==, 0x74);
        qtest_writeb(qts, I2C_BASE(n) + I2C_SUBADDR, 0x3c);
        g_assert_cmphex(qtest_readb(qts, I2C_BASE(n) + I2C_SUBADDR), ==, 0x3c);
        qtest_writeb(qts, I2C_BASE(n) + I2C_COUNT, 9);
        g_assert_cmphex(qtest_readb(qts, I2C_BASE(n) + I2C_COUNT), ==, 9);
    }
    qtest_quit(qts);
}

static void test_i2c_pmu_write_read(void)
{
    static const uint8_t val = 0xab;
    QTestState *qts = qtest_init(N90_ARGS);
    uint8_t got = 0;

    g_assert_false(vic_line_raw(qts, I2C_IRQ(0)));
    i2c_write_data(qts, 0, PMU_ADDR, 0x10, &val, 1);
    g_assert_cmphex(i2c_status(qts, 0) & I2C_STATUS_DONE, ==, I2C_STATUS_DONE);
    /* the ios interrupt handler only accepts bit 4 as the end of a transfer */
    g_assert_cmphex(i2c_status(qts, 0) & I2C_STATUS_XFER, ==, I2C_STATUS_XFER);
    g_assert_cmphex(i2c_status(qts, 0) & I2C_STATUS_NAK, ==, 0);
    g_assert_true(vic_line_raw(qts, I2C_IRQ(0)));

    /* writing one to a status bit clears it and lowers the irq */
    qtest_writeb(qts, I2C_BASE(0) + I2C_STATUS, I2C_STATUS_DONE);
    g_assert_cmphex(i2c_status(qts, 0), ==, I2C_STATUS_XFER);
    g_assert_true(vic_line_raw(qts, I2C_IRQ(0)));
    qtest_writeb(qts, I2C_BASE(0) + I2C_STATUS, I2C_STATUS_XFER);
    g_assert_cmphex(i2c_status(qts, 0), ==, 0);
    g_assert_false(vic_line_raw(qts, I2C_IRQ(0)));

    i2c_read_data(qts, 0, PMU_ADDR, 0x10, &got, 1);
    g_assert_cmphex(i2c_status(qts, 0) & I2C_STATUS_DONE, ==, I2C_STATUS_DONE);
    g_assert_cmphex(i2c_status(qts, 0) & I2C_STATUS_NAK, ==, 0);
    g_assert_true(vic_line_raw(qts, I2C_IRQ(0)));
    g_assert_cmphex(got, ==, val);

    qtest_writeb(qts, I2C_BASE(0) + I2C_STATUS, 0xff);
    g_assert_cmphex(i2c_status(qts, 0), ==, 0);
    g_assert_false(vic_line_raw(qts, I2C_IRQ(0)));
    qtest_quit(qts);
}

/* ------------------------------------------ pmu interrupt through the gpio ic */

#define GPIO_BASE           0xbfa00000
#define GPIO_IRQ            116
#define GPIO_IC_MASK_SET    0x800
#define GPIO_IC_UNMASK      0x840
#define GPIO_IC_STATUS      0x880
#define GPIO_IC_SUMMARY     0xc00
#define GPIO_PMU_PIN        13
#define GPIO_PIN_LEVEL_CFG  0x4

static void pmu_write(QTestState *qts, uint8_t reg, uint8_t val)
{
    i2c_write_data(qts, 0, PMU_ADDR, reg, &val, 1);
}

/* an adc conversion latches the done event (status 2 bit 5) when it is unmasked */
static void pmu_start_adc(QTestState *qts)
{
    pmu_write(qts, 0x0d, 0x5f);
    pmu_write(qts, 0x30, 0x33);
}

static void test_gpio_ic_masks_by_default(void)
{
    QTestState *qts = qtest_init(N90_ARGS);

    pmu_start_adc(qts);
    /* the pmu event is latched by the gpio block but pin 13 is still masked */
    g_assert_cmphex(qtest_readl(qts, GPIO_BASE + GPIO_IC_SUMMARY), ==, 0);
    g_assert_cmphex(qtest_readl(qts, GPIO_BASE + GPIO_IC_STATUS), ==, 0);
    g_assert_false(vic_line_raw(qts, GPIO_IRQ));

    qtest_writel(qts, GPIO_BASE + GPIO_IC_UNMASK, 1u << GPIO_PMU_PIN);
    g_assert_cmphex(qtest_readl(qts, GPIO_BASE + GPIO_IC_SUMMARY), ==, 1);
    g_assert_cmphex(qtest_readl(qts, GPIO_BASE + GPIO_IC_STATUS), ==,
                    1u << GPIO_PMU_PIN);
    g_assert_true(vic_line_raw(qts, GPIO_IRQ));

    qtest_writel(qts, GPIO_BASE + GPIO_IC_MASK_SET, 1u << GPIO_PMU_PIN);
    g_assert_false(vic_line_raw(qts, GPIO_IRQ));
    qtest_quit(qts);
}

static void test_gpio_ic_edge_ack(void)
{
    QTestState *qts = qtest_init(N90_ARGS);

    pmu_start_adc(qts);
    qtest_writel(qts, GPIO_BASE + GPIO_IC_UNMASK, 1u << GPIO_PMU_PIN);
    g_assert_true(vic_line_raw(qts, GPIO_IRQ));
    /* an edge pin is one shot: acknowledging drops it though the pmu still asserts */
    qtest_writel(qts, GPIO_BASE + GPIO_IC_STATUS, 1u << GPIO_PMU_PIN);
    g_assert_cmphex(qtest_readl(qts, GPIO_BASE + GPIO_IC_STATUS), ==, 0);
    g_assert_false(vic_line_raw(qts, GPIO_IRQ));
    qtest_quit(qts);
}

static void test_gpio_ic_level_follows_pmu_event(void)
{
    QTestState *qts = qtest_init(N90_ARGS);
    uint8_t ev[6];

    /* the pin word of pin 13 selects level sensitivity (bits 3:2 equal 1) */
    qtest_writel(qts, GPIO_BASE + 4 * GPIO_PMU_PIN, GPIO_PIN_LEVEL_CFG);
    pmu_start_adc(qts);
    qtest_writel(qts, GPIO_BASE + GPIO_IC_UNMASK, 1u << GPIO_PMU_PIN);
    g_assert_true(vic_line_raw(qts, GPIO_IRQ));

    /* acknowledging does nothing while the pmu keeps the event latched */
    qtest_writel(qts, GPIO_BASE + GPIO_IC_STATUS, 1u << GPIO_PMU_PIN);
    g_assert_cmphex(qtest_readl(qts, GPIO_BASE + GPIO_IC_STATUS), ==,
                    1u << GPIO_PMU_PIN);
    g_assert_true(vic_line_raw(qts, GPIO_IRQ));

    /* the event registers clear on read, which drops the pmu line */
    i2c_read_data(qts, 0, PMU_ADDR, 0x01, ev, 6);
    g_assert_cmphex(ev[1], ==, 0x20);
    g_assert_cmphex(qtest_readl(qts, GPIO_BASE + GPIO_IC_STATUS), ==, 0);
    g_assert_false(vic_line_raw(qts, GPIO_IRQ));
    i2c_read_data(qts, 0, PMU_ADDR, 0x01, ev, 6);
    g_assert_cmphex(ev[1], ==, 0);
    qtest_quit(qts);
}

/* uart: apple's interrupt flags live in utrstat and are enabled through ucon */
#define UART_BASE(n)        (0x82500000ULL + (n) * 0x100000)
#define UART_IRQ(n)         (22 + (n))
#define UART_UCON           0x04
#define UART_UFCON          0x08
#define UART_UTRSTAT        0x10
#define UART_UFSTAT         0x18
#define UART_UTXH           0x20
#define UART_UINTSP         0x34
#define UART_UINTM          0x38
#define UCON_RXTHRESH_ENA   (1u << 12)
#define UCON_TXTHRESH_ENA   (1u << 13)
#define UTRSTAT_IDLE        0x6u
#define UTRSTAT_TXTHRESH    (1u << 5)

static void test_uart_idle_state(void)
{
    QTestState *qts = qtest_init(N90_ARGS);

    g_assert_cmphex(qtest_readl(qts, UART_BASE(0) + UART_UTRSTAT), ==, UTRSTAT_IDLE);
    g_assert_cmphex(qtest_readl(qts, UART_BASE(5) + UART_UFSTAT), ==, 0);
    qtest_quit(qts);
}

static void test_uart_unmasked_idle_port_is_quiet(void)
{
    QTestState *qts = qtest_init(N90_ARGS);
    uint64_t base = UART_BASE(5);

    /* the baseband uart setup of the ios driver: rx interrupts on, everything unmasked */
    qtest_writel(qts, base + UART_UFCON, 0x1c1);
    qtest_writel(qts, base + UART_UCON, 0x115c85);
    qtest_writel(qts, base + UART_UINTSP, 0);
    qtest_writel(qts, base + UART_UINTM, 0);
    g_assert_false(vic_line_raw(qts, UART_IRQ(5)));
    g_assert_cmphex(qtest_readl(qts, base + UART_UTRSTAT), ==, UTRSTAT_IDLE);
    qtest_quit(qts);
}

static void test_uart_tx_threshold_flag(void)
{
    QTestState *qts = qtest_init(N90_ARGS);
    uint64_t base = UART_BASE(5);

    /* the flag stays down until the driver enables the tx interrupt */
    qtest_writel(qts, base + UART_UTXH, 'a');
    g_assert_cmphex(qtest_readl(qts, base + UART_UTRSTAT), ==, UTRSTAT_IDLE);
    g_assert_false(vic_line_raw(qts, UART_IRQ(5)));

    qtest_writel(qts, base + UART_UCON, UCON_TXTHRESH_ENA);
    g_assert_cmphex(qtest_readl(qts, base + UART_UTRSTAT), ==,
                    UTRSTAT_IDLE | UTRSTAT_TXTHRESH);
    g_assert_true(vic_line_raw(qts, UART_IRQ(5)));

    /* writing one acknowledges, writing zero does not */
    qtest_writel(qts, base + UART_UTRSTAT, 0);
    g_assert_true(vic_line_raw(qts, UART_IRQ(5)));
    qtest_writel(qts, base + UART_UTRSTAT, UTRSTAT_TXTHRESH);
    g_assert_cmphex(qtest_readl(qts, base + UART_UTRSTAT), ==, UTRSTAT_IDLE);
    g_assert_false(vic_line_raw(qts, UART_IRQ(5)));

    /* each byte sent raises it again while enabled, and disabling the enable drops the line */
    qtest_writel(qts, base + UART_UTXH, 'b');
    g_assert_true(vic_line_raw(qts, UART_IRQ(5)));
    qtest_writel(qts, base + UART_UCON, 0);
    g_assert_false(vic_line_raw(qts, UART_IRQ(5)));
    qtest_quit(qts);
}

static void test_uart_channels_independent(void)
{
    QTestState *qts = qtest_init(N90_ARGS);

    qtest_writel(qts, UART_BASE(2) + UART_UCON, UCON_TXTHRESH_ENA);
    g_assert_true(vic_line_raw(qts, UART_IRQ(2)));
    g_assert_false(vic_line_raw(qts, UART_IRQ(0)));
    g_assert_false(vic_line_raw(qts, UART_IRQ(5)));
    qtest_quit(qts);
}

/* cdma: the ios driver stops a channel with a flush request, a poll and an abort */
#define CDMA_BASE           0x87000000ULL
#define CDMA_CH(n)          (CDMA_BASE + ((uint64_t)(n) << 12))
#define CDMA_CTRL_ABORT     0x2u
#define CDMA_CTRL_FLUSH     0x4u
#define CDMA_STATUS_FLUSHED (1u << 21)

static void test_cdma_flush_then_abort(void)
{
    QTestState *qts = qtest_init(N90_ARGS);
    uint32_t ctrl;

    g_assert_cmphex(qtest_readl(qts, CDMA_CH(17)), ==, 0);
    qtest_writel(qts, CDMA_CH(17), CDMA_CTRL_FLUSH);
    ctrl = qtest_readl(qts, CDMA_CH(17));
    g_assert_cmphex(ctrl & CDMA_STATUS_FLUSHED, ==, CDMA_STATUS_FLUSHED);
    /* only the flushed channel reports it */
    g_assert_cmphex(qtest_readl(qts, CDMA_CH(16)), ==, 0);

    /* the driver ors the abort bit into the status word it just read */
    qtest_writel(qts, CDMA_CH(17), ctrl | CDMA_CTRL_ABORT);
    g_assert_cmphex(qtest_readl(qts, CDMA_CH(17)) & CDMA_STATUS_FLUSHED, ==, 0);
    qtest_quit(qts);
}

static void test_cdma_plain_abort_clears_flush(void)
{
    QTestState *qts = qtest_init(N90_ARGS);

    qtest_writel(qts, CDMA_CH(5), CDMA_CTRL_FLUSH);
    g_assert_cmphex(qtest_readl(qts, CDMA_CH(5)) & CDMA_STATUS_FLUSHED, ==,
                    CDMA_STATUS_FLUSHED);
    qtest_writel(qts, CDMA_CH(5), CDMA_CTRL_ABORT);
    g_assert_cmphex(qtest_readl(qts, CDMA_CH(5)), ==, 0);
    qtest_quit(qts);
}

static void test_i2c_pmu_burst(void)
{
    static const uint8_t out[4] = { 0x11, 0x22, 0x33, 0x44 };
    QTestState *qts = qtest_init(N90_ARGS);
    uint8_t in[4] = { 0 };
    uint8_t one = 0;

    /* the pmu register pointer auto increments */
    i2c_write_data(qts, 0, PMU_ADDR, 0x40, out, sizeof(out));
    qtest_writeb(qts, I2C_BASE(0) + I2C_STATUS, 0xff);
    i2c_read_data(qts, 0, PMU_ADDR, 0x40, in, sizeof(in));
    g_assert_cmpmem(in, sizeof(in), out, sizeof(out));

    i2c_read_data(qts, 0, PMU_ADDR, 0x42, &one, 1);
    g_assert_cmphex(one, ==, 0x33);
    /* a register that was never written reads as zero */
    i2c_read_data(qts, 0, PMU_ADDR, 0x80, &one, 1);
    g_assert_cmphex(one, ==, 0);
    qtest_quit(qts);
}

static void test_i2c_nak_absent_address(void)
{
    static const uint8_t val = 0x5a;
    QTestState *qts = qtest_init(N90_ARGS);

    i2c_write_data(qts, 0, 0x50, 0x00, &val, 1);
    g_assert_cmphex(i2c_status(qts, 0) & I2C_STATUS_NAK, ==, I2C_STATUS_NAK);
    g_assert_cmphex(i2c_status(qts, 0) & I2C_STATUS_DONE, ==, I2C_STATUS_DONE);
    g_assert_cmphex(i2c_status(qts, 0) & I2C_STATUS_XFER, ==, 0);
    g_assert_true(vic_line_raw(qts, I2C_IRQ(0)));

    qtest_writeb(qts, I2C_BASE(0) + I2C_STATUS,
                 I2C_STATUS_NAK | I2C_STATUS_DONE);
    g_assert_cmphex(i2c_status(qts, 0), ==, 0);
    g_assert_false(vic_line_raw(qts, I2C_IRQ(0)));

    /* a read from an absent address naks too */
    qtest_writeb(qts, I2C_BASE(0) + I2C_ADDR, 0x51);
    qtest_writeb(qts, I2C_BASE(0) + I2C_COUNT, 1);
    qtest_writeb(qts, I2C_BASE(0) + I2C_COMMAND, I2C_CMD_READ);
    g_assert_cmphex(i2c_status(qts, 0) & I2C_STATUS_NAK, ==, I2C_STATUS_NAK);
    qtest_quit(qts);
}

static void test_i2c_other_buses_have_no_pmu(void)
{
    static const uint8_t val = 0x77;
    QTestState *qts = qtest_init(N90_ARGS);

    for (unsigned n = 1; n < 3; n++) {
        i2c_write_data(qts, n, PMU_ADDR, 0x10, &val, 1);
        g_assert_cmphex(i2c_status(qts, n) & I2C_STATUS_NAK, ==,
                        I2C_STATUS_NAK);
        /* each controller raises its own line */
        g_assert_true(vic_line_raw(qts, I2C_IRQ(n)));
    }
    g_assert_false(vic_line_raw(qts, I2C_IRQ(0)));
    qtest_quit(qts);
}

/* ---------------------------------------------------------------- spi */

static uint32_t spi_read(QTestState *qts, unsigned n, uint32_t reg)
{
    return qtest_readl(qts, SPI_BASE(n) + reg);
}

static void spi_write(QTestState *qts, unsigned n, uint32_t reg, uint32_t v)
{
    qtest_writel(qts, SPI_BASE(n) + reg, v);
}

static void test_spi_reset_state(void)
{
    QTestState *qts = qtest_init(N90_ARGS);

    for (unsigned n = 0; n < 5; n++) {
        g_assert_cmphex(spi_read(qts, n, SPI_STATUS), ==, 0);
        g_assert_cmphex(spi_read(qts, n, SPI_CTRL), ==, 0);
        /* chip select comes out of reset deasserted (high) */
        g_assert_cmphex(spi_read(qts, n, SPI_PIN), ==, 0x2);
    }
    qtest_quit(qts);
}

static void test_spi_tx_drain(void)
{
    QTestState *qts = qtest_init(N90_ARGS);

    for (unsigned n = 0; n < 5; n++) {
        uint32_t st;

        g_assert_false(vic_line_raw(qts, SPI_IRQ(n)));
        spi_write(qts, n, SPI_SETUP, SPI_SETUP_TX_IRQ);

        /* before the transfer is started the bytes just queue */
        for (unsigned i = 0; i < 5; i++) {
            spi_write(qts, n, SPI_TXDATA, 0xa0 + i);
        }
        st = spi_read(qts, n, SPI_STATUS);
        g_assert_cmpuint(SPI_TX_LEVEL(st), ==, 5);
        g_assert_cmphex(st & SPI_STATUS_DRAINED, ==, 0);
        g_assert_false(vic_line_raw(qts, SPI_IRQ(n)));

        spi_write(qts, n, SPI_CTRL, SPI_CTRL_START);
        st = spi_read(qts, n, SPI_STATUS);
        g_assert_cmpuint(SPI_TX_LEVEL(st), ==, 0);
        g_assert_cmphex(st & SPI_STATUS_DRAINED, ==, SPI_STATUS_DRAINED);
        g_assert_true(vic_line_raw(qts, SPI_IRQ(n)));

        /* the event bit is write one to clear and drops the irq */
        spi_write(qts, n, SPI_STATUS, SPI_STATUS_DRAINED);
        g_assert_cmphex(spi_read(qts, n, SPI_STATUS) & SPI_STATUS_DRAINED,
                        ==, 0);
        g_assert_false(vic_line_raw(qts, SPI_IRQ(n)));

        /* once started, a further byte drains immediately */
        spi_write(qts, n, SPI_TXDATA, 0x5a);
        st = spi_read(qts, n, SPI_STATUS);
        g_assert_cmpuint(SPI_TX_LEVEL(st), ==, 0);
        g_assert_cmphex(st & SPI_STATUS_DRAINED, ==, SPI_STATUS_DRAINED);
    }
    qtest_quit(qts);
}

static void test_spi_irq_masked_by_setup(void)
{
    QTestState *qts = qtest_init(N90_ARGS);

    spi_write(qts, 0, SPI_TXDATA, 0x11);
    spi_write(qts, 0, SPI_CTRL, SPI_CTRL_START);
    g_assert_cmphex(spi_read(qts, 0, SPI_STATUS) & SPI_STATUS_DRAINED, ==,
                    SPI_STATUS_DRAINED);
    /* with no irq enabled in setup the status bit alone leaves the line low */
    g_assert_false(vic_line_raw(qts, SPI_IRQ(0)));
    qtest_quit(qts);
}

static void test_spi_rx_only(void)
{
    QTestState *qts = qtest_init(N90_ARGS);
    uint32_t st;

    spi_write(qts, 2, SPI_CTRL, SPI_CTRL_START);
    spi_write(qts, 2, SPI_RXCOUNT, 4);
    st = spi_read(qts, 2, SPI_STATUS);
    g_assert_cmpuint(SPI_RX_LEVEL(st), ==, 4);
    g_assert_cmphex(st & SPI_STATUS_RX_DONE, ==, SPI_STATUS_RX_DONE);
    g_assert_cmpuint(spi_read(qts, 2, SPI_RXCOUNT), ==, 0);

    for (unsigned i = 0; i < 4; i++) {
        spi_read(qts, 2, SPI_RXDATA);
    }
    g_assert_cmpuint(SPI_RX_LEVEL(spi_read(qts, 2, SPI_STATUS)), ==, 0);
    qtest_quit(qts);
}

static void test_spi_rx_only_idle_bus_reads_ff(void)
{
    QTestState *qts = qtest_init(N90_ARGS);

    spi_write(qts, 0, SPI_CTRL, SPI_CTRL_START);
    spi_write(qts, 0, SPI_RXCOUNT, 4);
    /* a floating miso line reads high, so dummy clocks should return 0xff */
    g_assert_cmphex(spi_read(qts, 0, SPI_RXDATA), ==, 0xff);
    for (unsigned i = 1; i < 4; i++) {
        g_assert_cmphex(spi_read(qts, 0, SPI_RXDATA), ==, 0xff);
    }
    qtest_quit(qts);
}

static void test_spi_rx_only_longer_than_fifo(void)
{
    QTestState *qts = qtest_init(N90_ARGS);
    uint32_t st;

    spi_write(qts, 1, SPI_CTRL, SPI_CTRL_START);
    spi_write(qts, 1, SPI_RXCOUNT, 20);
    st = spi_read(qts, 1, SPI_STATUS);
    /* the fifo holds 16 bytes and the rest is clocked in as it drains */
    g_assert_cmpuint(SPI_RX_LEVEL(st), ==, SPI_FIFO_DEPTH);
    g_assert_cmphex(st & SPI_STATUS_RX_DONE, ==, 0);
    g_assert_cmpuint(spi_read(qts, 1, SPI_RXCOUNT), ==, 4);

    for (unsigned i = 0; i < 20; i++) {
        spi_read(qts, 1, SPI_RXDATA);
    }
    st = spi_read(qts, 1, SPI_STATUS);
    g_assert_cmpuint(SPI_RX_LEVEL(st), ==, 0);
    g_assert_cmphex(st & SPI_STATUS_RX_DONE, ==, SPI_STATUS_RX_DONE);
    g_assert_cmpuint(spi_read(qts, 1, SPI_RXCOUNT), ==, 0);
    qtest_quit(qts);
}

static void test_spi_flush(void)
{
    QTestState *qts = qtest_init(N90_ARGS);
    uint32_t st;

    /* tx flush discards queued bytes without starting a transfer */
    for (unsigned i = 0; i < 3; i++) {
        spi_write(qts, 0, SPI_TXDATA, i);
    }
    g_assert_cmpuint(SPI_TX_LEVEL(spi_read(qts, 0, SPI_STATUS)), ==, 3);
    spi_write(qts, 0, SPI_CTRL, SPI_CTRL_FLUSH_TX);
    st = spi_read(qts, 0, SPI_STATUS);
    g_assert_cmpuint(SPI_TX_LEVEL(st), ==, 0);
    g_assert_cmphex(st & SPI_STATUS_DRAINED, ==, 0);

    /* rx flush discards received bytes, and only the rx side */
    spi_write(qts, 0, SPI_CTRL, SPI_CTRL_START);
    spi_write(qts, 0, SPI_RXCOUNT, 6);
    g_assert_cmpuint(SPI_RX_LEVEL(spi_read(qts, 0, SPI_STATUS)), ==, 6);
    spi_write(qts, 0, SPI_CTRL, SPI_CTRL_FLUSH_RX);
    g_assert_cmpuint(SPI_RX_LEVEL(spi_read(qts, 0, SPI_STATUS)), ==, 0);

    /* both at once */
    spi_write(qts, 0, SPI_TXDATA, 1);
    spi_write(qts, 0, SPI_TXDATA, 2);
    spi_write(qts, 0, SPI_CTRL, SPI_CTRL_START);
    spi_write(qts, 0, SPI_RXCOUNT, 3);
    spi_write(qts, 0, SPI_CTRL, SPI_CTRL_FLUSH_TX | SPI_CTRL_FLUSH_RX);
    st = spi_read(qts, 0, SPI_STATUS);
    g_assert_cmpuint(SPI_TX_LEVEL(st), ==, 0);
    g_assert_cmpuint(SPI_RX_LEVEL(st), ==, 0);
    qtest_quit(qts);
}

static void test_spi_controllers_independent(void)
{
    QTestState *qts = qtest_init(N90_ARGS);

    spi_write(qts, 3, SPI_TXDATA, 0x42);
    g_assert_cmpuint(SPI_TX_LEVEL(spi_read(qts, 3, SPI_STATUS)), ==, 1);
    for (unsigned n = 0; n < 5; n++) {
        if (n != 3) {
            g_assert_cmpuint(SPI_TX_LEVEL(spi_read(qts, n, SPI_STATUS)), ==, 0);
        }
    }
    qtest_quit(qts);
}

/* -------------------------------------------------------- display pipe */

static void test_displaypipe_regfile(void)
{
    static const uint32_t offs[] = { 0x0, 0x4, 0x4040, 0x4044, 0x4048, 0x4060,
                                     0x5040, DISPLAYPIPE_END - 4 };
    QTestState *qts = qtest_init(N90_ARGS);

    for (unsigned i = 0; i < ARRAY_SIZE(offs); i++) {
        g_assert_cmphex(qtest_readl(qts, DISPLAYPIPE_BASE + offs[i]), ==, 0);
    }
    for (unsigned i = 0; i < ARRAY_SIZE(offs); i++) {
        qtest_writel(qts, DISPLAYPIPE_BASE + offs[i], 0xd0000000 + i);
    }
    for (unsigned i = 0; i < ARRAY_SIZE(offs); i++) {
        g_assert_cmphex(qtest_readl(qts, DISPLAYPIPE_BASE + offs[i]), ==,
                        0xd0000000 + i);
    }
    qtest_quit(qts);
}

/* ---------------------------------------------------------------- fmi */

#define FMI_BASE            0x81200000ULL
#define FMI_PAGE_CFG        0x00000
#define FMI_XFER_CTRL       0x00004
#define FMI_DATA            0x00014
#define FMI_CE_MASK         0x4000c
#define FMI_TRIGGER         0x40010
#define FMI_CMD             0x40014
#define FMI_ADDR0           0x40018
#define FMI_ADDR1           0x4001c
#define FMI_NADDR           0x40020
#define FMI_TRIG_READ_PAGE  0x0b
#define FMI_TRIG_CMD0       0x01
#define FMI_NAND_BLOCKS     4152
#define FMI_PAGES_PER_BLOCK 128
#define FMI_PAGES_PER_CHIP  ((uint64_t)FMI_NAND_BLOCKS * FMI_PAGES_PER_BLOCK)
#define FMI_RECORD_BYTES    8208
#define FMI_XFER_READ       0x03
#define FMI_XFER_READ_ECC   0x83

/* writes one programmed page record; the first words of the page identify it */
static void fmi_seed_page(int fd, unsigned chip, uint32_t row, uint32_t tag)
{
    uint8_t rec[FMI_RECORD_BYTES];
    off_t off = ((off_t)chip * FMI_PAGES_PER_CHIP + row) * FMI_RECORD_BYTES;

    memset(rec, 0, sizeof(rec));
    rec[0] = 1;
    for (unsigned i = 0; i < 4; i++) {
        stl_le_p(rec + 1 + 4 * i, tag + i);
    }
    g_assert_cmpint(pwrite(fd, rec, sizeof(rec), off), ==, sizeof(rec));
}

static void fmi_write(QTestState *qts, unsigned bus, uint32_t reg, uint32_t v)
{
    qtest_writel(qts, FMI_BASE + bus * 0x100000ULL + reg, v);
}

static uint32_t fmi_read(QTestState *qts, unsigned bus, uint32_t reg)
{
    return qtest_readl(qts, FMI_BASE + bus * 0x100000ULL + reg);
}

/* sends a page read command (00 addr 30) to one pin of bus 0 */
static void fmi_start_page_read(QTestState *qts, unsigned pin, uint32_t row)
{
    fmi_write(qts, 0, FMI_CE_MASK, 1u << pin);
    fmi_write(qts, 0, FMI_ADDR1, row >> 16);
    fmi_write(qts, 0, FMI_ADDR0, row << 16);
    fmi_write(qts, 0, FMI_NADDR, 4);
    fmi_write(qts, 0, FMI_CMD, 0x3000);
    fmi_write(qts, 0, FMI_TRIGGER, FMI_TRIG_READ_PAGE);
}

static QTestState *fmi_init_with_pages(char **path)
{
    GError *err = NULL;
    int fd = g_file_open_tmp("fourscore-nand-XXXXXX", path, &err);
    QTestState *qts;

    g_assert_no_error(err);
    fmi_seed_page(fd, 0, 0x10, 0x11110000);
    fmi_seed_page(fd, 1, 0x20, 0x22220000);
    close(fd);
    qts = qtest_initf("-M fourscore-n90 -drive if=mtd,file=%s,format=raw,snapshot=on",
                      *path);
    /* ecc format of a full page; a zero mode field would select the boot sector format */
    for (unsigned bus = 0; bus < 2; bus++) {
        fmi_write(qts, bus, FMI_PAGE_CFG, 0xf5);
    }
    return qts;
}

/* reads started on two pins are served by whichever pin is selected for the data out */
static void test_fmi_interleaved_pin_reads(void)
{
    char *path;
    QTestState *qts = fmi_init_with_pages(&path);

    fmi_start_page_read(qts, 0, 0x10);
    fmi_start_page_read(qts, 1, 0x20);

    /* pin 0 was started first, but the command sent last was for pin 1 */
    fmi_write(qts, 0, FMI_CE_MASK, 1);
    fmi_write(qts, 0, FMI_CMD, 0);
    fmi_write(qts, 0, FMI_TRIGGER, FMI_TRIG_CMD0);
    fmi_write(qts, 0, FMI_XFER_CTRL, FMI_XFER_READ);
    g_assert_cmphex(fmi_read(qts, 0, FMI_DATA), ==, 0x11110000);

    fmi_write(qts, 0, FMI_CE_MASK, 2);
    fmi_write(qts, 0, FMI_CMD, 0);
    fmi_write(qts, 0, FMI_TRIGGER, FMI_TRIG_CMD0);
    fmi_write(qts, 0, FMI_XFER_CTRL, FMI_XFER_READ);
    g_assert_cmphex(fmi_read(qts, 0, FMI_DATA), ==, 0x22220000);

    qtest_quit(qts);
    unlink(path);
    g_free(path);
}

/* the 0x03 write that follows an ecc readout drops the ecc bit and keeps the page position */
static void test_fmi_ecc_release_keeps_transfer(void)
{
    char *path;
    QTestState *qts = fmi_init_with_pages(&path);

    fmi_start_page_read(qts, 0, 0x10);
    fmi_write(qts, 0, FMI_XFER_CTRL, FMI_XFER_READ_ECC);
    g_assert_cmphex(fmi_read(qts, 0, FMI_DATA), ==, 0x11110000);
    fmi_write(qts, 0, FMI_XFER_CTRL, FMI_XFER_READ);
    g_assert_cmphex(fmi_read(qts, 0, FMI_DATA), ==, 0x11110001);

    /* a fresh write of 0x03 with no ecc bit pending starts the page over */
    fmi_write(qts, 0, FMI_XFER_CTRL, 0);
    fmi_write(qts, 0, FMI_XFER_CTRL, FMI_XFER_READ);
    g_assert_cmphex(fmi_read(qts, 0, FMI_DATA), ==, 0x11110000);

    qtest_quit(qts);
    unlink(path);
    g_free(path);
}

int main(int argc, char **argv)
{
    g_test_init(&argc, &argv, NULL);

    qtest_add_func("/fourscore-n90/vic/enable-clear", test_vic_enable_clear);
    qtest_add_func("/fourscore-n90/vic/softint", test_vic_softint);
    qtest_add_func("/fourscore-n90/vic/hw-lines-per-bank",
                   test_vic_hw_lines_per_bank);
    qtest_add_func("/fourscore-n90/vic/vector-regs", test_vic_vector_regs);
    qtest_add_func("/fourscore-n90/vic/address-priority",
                   test_vic_address_priority);
    qtest_add_func("/fourscore-n90/vic/address-banks-independent",
                   test_vic_address_banks_independent);
    qtest_add_func("/fourscore-n90/vic/swpriority-mask",
                   test_vic_swpriority_mask);
    qtest_add_func("/fourscore-n90/vic/fiq-select", test_vic_fiq_select);
    qtest_add_func("/fourscore-n90/vic/cpu-irq-or-of-banks",
                   test_vic_cpu_irq_is_or_of_banks);
    qtest_add_func("/fourscore-n90/vic/peripheral-id", test_vic_peripheral_id);

    qtest_add_func("/fourscore-n90/pmgr/pll-lock", test_pmgr_pll_lock);
    qtest_add_func("/fourscore-n90/pmgr/gate-mirror", test_pmgr_gate_mirror);
    qtest_add_func("/fourscore-n90/pmgr/timebase", test_pmgr_timebase);
    qtest_add_func("/fourscore-n90/pmgr/timebase-64bit",
                   test_pmgr_timebase_64bit);
    qtest_add_func("/fourscore-n90/pmgr/timer0-oneshot",
                   test_pmgr_timer0_oneshot);
    qtest_add_func("/fourscore-n90/pmgr/timer-disable",
                   test_pmgr_timer_disable);
    qtest_add_func("/fourscore-n90/pmgr/timer-stop-with-ack",
                   test_pmgr_timer_stop_with_ack);
    qtest_add_func("/fourscore-n90/pmgr/timer1", test_pmgr_timer1);
    qtest_add_func("/fourscore-n90/pmgr/perf-state", test_pmgr_perf_state);

    qtest_add_func("/fourscore-n90/chipid/defaults", test_chipid_defaults);
    qtest_add_func("/fourscore-n90/chipid/lock-sticky",
                   test_chipid_lock_sticky);
    qtest_add_func("/fourscore-n90/chipid/custom-ecid",
                   test_chipid_custom_ecid);
    qtest_add_func("/fourscore-n90/chipid/default-ecid-supported-unit",
                   test_chipid_default_ecid_is_supported_unit);
    qtest_add_func("/fourscore-n90/chipid/perf-bin-matches-pmgr",
                   test_chipid_perf_bin_matches_pmgr);

    qtest_add_func("/fourscore-n90/i2c/registers", test_i2c_registers);
    qtest_add_func("/fourscore-n90/i2c/pmu-write-read",
                   test_i2c_pmu_write_read);
    qtest_add_func("/fourscore-n90/i2c/pmu-burst", test_i2c_pmu_burst);
    qtest_add_func("/fourscore-n90/gpio-ic/masks-by-default",
                   test_gpio_ic_masks_by_default);
    qtest_add_func("/fourscore-n90/gpio-ic/edge-ack", test_gpio_ic_edge_ack);
    qtest_add_func("/fourscore-n90/gpio-ic/level-follows-pmu-event",
                   test_gpio_ic_level_follows_pmu_event);
    qtest_add_func("/fourscore-n90/uart/idle-state", test_uart_idle_state);
    qtest_add_func("/fourscore-n90/uart/unmasked-idle-port-is-quiet",
                   test_uart_unmasked_idle_port_is_quiet);
    qtest_add_func("/fourscore-n90/uart/tx-threshold-flag",
                   test_uart_tx_threshold_flag);
    qtest_add_func("/fourscore-n90/uart/channels-independent",
                   test_uart_channels_independent);
    qtest_add_func("/fourscore-n90/cdma/flush-then-abort", test_cdma_flush_then_abort);
    qtest_add_func("/fourscore-n90/cdma/plain-abort-clears-flush",
                   test_cdma_plain_abort_clears_flush);
    qtest_add_func("/fourscore-n90/i2c/nak-absent-address",
                   test_i2c_nak_absent_address);
    qtest_add_func("/fourscore-n90/i2c/other-buses-have-no-pmu",
                   test_i2c_other_buses_have_no_pmu);

    qtest_add_func("/fourscore-n90/spi/reset-state", test_spi_reset_state);
    qtest_add_func("/fourscore-n90/spi/tx-drain", test_spi_tx_drain);
    qtest_add_func("/fourscore-n90/spi/irq-masked-by-setup",
                   test_spi_irq_masked_by_setup);
    qtest_add_func("/fourscore-n90/spi/rx-only", test_spi_rx_only);
    qtest_add_func("/fourscore-n90/spi/rx-only-idle-bus-reads-ff",
                   test_spi_rx_only_idle_bus_reads_ff);
    qtest_add_func("/fourscore-n90/spi/rx-only-longer-than-fifo",
                   test_spi_rx_only_longer_than_fifo);
    qtest_add_func("/fourscore-n90/spi/flush", test_spi_flush);
    qtest_add_func("/fourscore-n90/spi/controllers-independent",
                   test_spi_controllers_independent);

    qtest_add_func("/fourscore-n90/displaypipe/regfile",
                   test_displaypipe_regfile);

    qtest_add_func("/fourscore-n90/otg/connects-when-reset-irq-unmasked",
                   test_otg_connects_when_reset_irq_unmasked);
    qtest_add_func("/fourscore-n90/otg/soft-disconnect-blocks-connect",
                   test_otg_soft_disconnect_blocks_connect);
    qtest_add_func("/fourscore-n90/iop/halt-and-run", test_iop_halt_and_run);
    qtest_add_func("/fourscore-n90/iop/registers-store-values",
                   test_iop_registers_store_values);
    qtest_add_func("/fourscore-n90/iop/vic-softint-doorbell",
                   test_iop_vic_softint_doorbell);
    qtest_add_func("/fourscore-n90/otg/core-reset-disconnects",
                   test_otg_core_reset_disconnects);

    qtest_add_func("/fourscore-n90/fmi/interleaved-pin-reads",
                   test_fmi_interleaved_pin_reads);
    qtest_add_func("/fourscore-n90/fmi/ecc-release-keeps-transfer",
                   test_fmi_ecc_release_keeps_transfer);

    return g_test_run();
}
