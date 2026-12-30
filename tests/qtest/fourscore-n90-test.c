/*
 * QTest testcase for the Fourscore n90 board (iPhone 4, Apple A4 / S5L8930)
 *
 * Exercises the vic, pmgr, chip id, i2c (with the d1815 pmu and the audio
 * parts), spi and display pipe models through their mmio windows. the board
 * skips firmware loading under qtest, so the machine starts without -bios.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/bitops.h"
#include "qemu/timer.h"
#include "qemu/bswap.h"
#include "libqtest.h"
#include "qobject/qdict.h"
#include <netinet/in.h>
#include <sys/socket.h>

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
#define MIKEY_ADDR          0x39
#define CODEC_ADDR          0x4a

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

/*
 * the kernel keeps the timer enabled: it acknowledges with enable and ack, writes enable again, and starts
 * each deadline by writing the count alone. an expired timer must not count its last value down again, or
 * a short deadline turns into an interrupt every few ticks
 */
static void test_pmgr_timer_kernel_rearm(void)
{
    QTestState *qts = qtest_init(N90_ARGS);

    pmgr_write(qts, PMGR_TMR_CTRL(0), TMR_ENABLE);
    pmgr_write(qts, PMGR_TMR_COUNT(0), 10);
    qtest_clock_step(qts, US_TO_NS(1));
    g_assert_true(vic_line_raw(qts, TIMER0_IRQ));
    pmgr_write(qts, PMGR_TMR_CTRL(0), TMR_ENABLE | TMR_ACK);
    pmgr_write(qts, PMGR_TMR_CTRL(0), TMR_ENABLE);
    g_assert_false(vic_line_raw(qts, TIMER0_IRQ));
    qtest_clock_step(qts, US_TO_NS(1000));
    g_assert_false(vic_line_raw(qts, TIMER0_IRQ));
    g_assert_cmpuint(pmgr_read(qts, PMGR_TMR_COUNT(0)), ==, 0);

    /* the next deadline: the count alone starts it, since the timer stayed enabled */
    pmgr_write(qts, PMGR_TMR_COUNT(0), 2400);
    qtest_clock_step(qts, US_TO_NS(99));
    g_assert_false(vic_line_raw(qts, TIMER0_IRQ));
    qtest_clock_step(qts, US_TO_NS(2));
    g_assert_true(vic_line_raw(qts, TIMER0_IRQ));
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

/* ----------------------------------------------------------------- iop */

#define IOP_BASE            0x86300000ULL
#define IOP_AUX_BASE        0xbf300000ULL
#define IOP_CONTROL         0x100
#define IOP_RUN             0x1
#define IOP_STOPPED         0x2
#define IOP_HALT            0x10

/*
 * sdio: the iop firmware drives the host at 0x80000000 with standard sdhci
 * registers; the bcm4329 wi-fi model is the card behind it
 */
#define SDIO_BASE           0x80000000ULL
#define SDIO_IRQ            38
#define SDHCI_BLKSIZE       0x04
#define SDHCI_BLKCNT        0x06
#define SDHCI_ARG           0x08
#define SDHCI_XFERMODE      0x0c
#define SDHCI_CMD           0x0e
#define SDHCI_RESP0         0x10
#define SDHCI_DATA          0x20
#define SDHCI_PRESENT       0x24
#define SDHCI_CLKCTL        0x2c
#define SDHCI_SWRESET       0x2f
#define SDHCI_NIS           0x30
#define SDHCI_EIS           0x32
#define SDHCI_NISEN         0x34
#define SDHCI_NISSIG        0x38
#define SDHCI_CAPS          0x40
#define NIS_CMD_DONE        0x0001
#define NIS_XFER_DONE       0x0002
#define NIS_CARD_INT        0x0100
/* the command flags the iop firmware uses: crc and index checks, 48 bit response */
#define CMD_FLAGS_R5        0x1a
#define CMD_FLAGS_DATA      0x20
#define XFER_READ_SINGLE    0x13
#define XFER_WRITE_SINGLE   0x03
#define BCM_ENUM_BASE       0x18000000u
#define BCM_ARM_CORE        2
#define BCM_SDIOD_CORE      0x11

static uint32_t sdio_cmd(QTestState *qts, uint8_t index, uint32_t arg, uint8_t flags)
{
    qtest_writel(qts, SDIO_BASE + SDHCI_ARG, arg);
    qtest_writew(qts, SDIO_BASE + SDHCI_CMD, (index << 8) | flags);
    g_assert_cmphex(qtest_readw(qts, SDIO_BASE + SDHCI_NIS) & NIS_CMD_DONE, ==, NIS_CMD_DONE);
    g_assert_cmphex(qtest_readw(qts, SDIO_BASE + SDHCI_EIS), ==, 0);
    qtest_writew(qts, SDIO_BASE + SDHCI_NIS, NIS_CMD_DONE);
    return qtest_readl(qts, SDIO_BASE + SDHCI_RESP0);
}

static uint8_t sdio_cmd52(QTestState *qts, bool write, unsigned func, uint32_t addr,
                          uint8_t data)
{
    uint32_t arg = ((uint32_t)write << 31) | (func << 28) | (addr << 9) | data;

    return sdio_cmd(qts, 52, arg, CMD_FLAGS_R5) & 0xff;
}

/* a byte mode, incrementing cmd53 moved through the buffer data port */
static void sdio_cmd53(QTestState *qts, bool write, unsigned func, uint32_t addr,
                       uint8_t *buf, uint16_t len)
{
    uint32_t arg = ((uint32_t)write << 31) | (func << 28) | (1u << 26) | (addr << 9) |
                   (len & 0x1ff);

    qtest_writew(qts, SDIO_BASE + SDHCI_BLKSIZE, len);
    qtest_writew(qts, SDIO_BASE + SDHCI_BLKCNT, 1);
    qtest_writew(qts, SDIO_BASE + SDHCI_XFERMODE, write ? XFER_WRITE_SINGLE : XFER_READ_SINGLE);
    sdio_cmd(qts, 53, arg, CMD_FLAGS_R5 | CMD_FLAGS_DATA);
    for (uint16_t i = 0; i < len; i += 4) {
        if (write) {
            uint32_t v = 0;

            memcpy(&v, buf + i, MIN(4, len - i));
            qtest_writel(qts, SDIO_BASE + SDHCI_DATA, le32_to_cpu(v));
        } else {
            uint32_t v = cpu_to_le32(qtest_readl(qts, SDIO_BASE + SDHCI_DATA));

            memcpy(buf + i, &v, MIN(4, len - i));
        }
    }
    g_assert_cmphex(qtest_readw(qts, SDIO_BASE + SDHCI_NIS) & NIS_XFER_DONE, ==, NIS_XFER_DONE);
    qtest_writew(qts, SDIO_BASE + SDHCI_NIS, NIS_XFER_DONE);
}

static void bcm_set_window(QTestState *qts, uint32_t base)
{
    sdio_cmd52(qts, true, 1, 0x1000a, (base >> 8) & 0x80);
    sdio_cmd52(qts, true, 1, 0x1000b, base >> 16);
    sdio_cmd52(qts, true, 1, 0x1000c, base >> 24);
}

static uint32_t bcm_bp_read32(QTestState *qts, uint32_t addr)
{
    uint8_t b[4];

    bcm_set_window(qts, addr & ~0x7fffu);
    sdio_cmd53(qts, false, 1, 0x8000 | (addr & 0x7fff), b, 4);
    return ldl_le_p(b);
}

static void bcm_bp_write32(QTestState *qts, uint32_t addr, uint32_t v)
{
    uint8_t b[4];

    stl_le_p(b, v);
    bcm_set_window(qts, addr & ~0x7fffu);
    sdio_cmd53(qts, true, 1, 0x8000 | (addr & 0x7fff), b, 4);
}

static void test_sdio_reset_and_clock(void)
{
    QTestState *qts = qtest_init(N90_ARGS);

    qtest_writeb(qts, SDIO_BASE + SDHCI_SWRESET, 1);
    g_assert_cmphex(qtest_readb(qts, SDIO_BASE + SDHCI_SWRESET), ==, 0);
    g_assert_cmphex(qtest_readl(qts, SDIO_BASE + SDHCI_CAPS), !=, 0);
    /* nothing inhibited, card present */
    g_assert_cmphex(qtest_readl(qts, SDIO_BASE + SDHCI_PRESENT) & 0x10003, ==, 0x10000);
    /* the internal clock reports stable as soon as it is enabled */
    qtest_writew(qts, SDIO_BASE + SDHCI_CLKCTL, 0x0101);
    g_assert_cmphex(qtest_readw(qts, SDIO_BASE + SDHCI_CLKCTL), ==, 0x0103);
    qtest_writew(qts, SDIO_BASE + SDHCI_CLKCTL, 0x0100);
    g_assert_cmphex(qtest_readw(qts, SDIO_BASE + SDHCI_CLKCTL), ==, 0x0100);
    qtest_quit(qts);
}

static void test_sdio_cmd5_ocr(void)
{
    QTestState *qts = qtest_init(N90_ARGS);

    /* ready, two io functions, no memory */
    g_assert_cmphex(sdio_cmd(qts, 5, 0, 0x02), ==, 0xa0ff8000);
    /* status bits are write one to clear */
    g_assert_cmphex(qtest_readw(qts, SDIO_BASE + SDHCI_NIS), ==, 0);
    qtest_quit(qts);
}

static void test_sdio_cis_manufacturer(void)
{
    QTestState *qts = qtest_init(N90_ARGS);
    uint32_t cis = sdio_cmd52(qts, false, 0, 0x09, 0) |
                   (sdio_cmd52(qts, false, 0, 0x0a, 0) << 8) |
                   (sdio_cmd52(qts, false, 0, 0x0b, 0) << 16);
    static const uint8_t manfid[] = { 0x20, 0x04, 0xd0, 0x02, 0x29, 0x43 };

    for (unsigned i = 0; i < sizeof(manfid); i++) {
        g_assert_cmphex(sdio_cmd52(qts, false, 0, cis + i, 0), ==, manfid[i]);
    }
    qtest_quit(qts);
}

static void test_sdio_backplane_chip_id(void)
{
    QTestState *qts = qtest_init(N90_ARGS);

    /* bcm4329 revision b1 with five cores, as the apple chip manager expects */
    g_assert_cmphex(bcm_bp_read32(qts, BCM_ENUM_BASE), ==, 0x05034329);
    /* every core identifies itself as broadcom in sbidhigh */
    g_assert_cmphex(bcm_bp_read32(qts, BCM_ENUM_BASE + 0xffc) >> 16, ==, 0x4243);
    qtest_quit(qts);
}

static void test_sdio_cdma_fifo_read(void)
{
    QTestState *qts = qtest_init(N90_ARGS);
    const uint64_t chan = 0x87000000ULL + (3 << 12);
    const uint32_t dst = 0x41000000, entry = 0x41000100;
    uint32_t arg = (1u << 28) | (1u << 26) | (0x8000u << 9) | 4;

    bcm_set_window(qts, BCM_ENUM_BASE);
    qtest_writel(qts, dst, 0);
    qtest_writel(qts, entry, 0);
    qtest_writel(qts, entry + 4, 0x103);
    qtest_writel(qts, entry + 8, dst);
    qtest_writel(qts, entry + 12, 4);
    /* the firmware issues the command first and then starts channel 3 on the data port */
    qtest_writew(qts, SDIO_BASE + SDHCI_BLKSIZE, 4);
    qtest_writew(qts, SDIO_BASE + SDHCI_BLKCNT, 1);
    qtest_writew(qts, SDIO_BASE + SDHCI_XFERMODE, XFER_READ_SINGLE);
    sdio_cmd(qts, 53, arg, CMD_FLAGS_R5 | CMD_FLAGS_DATA);
    qtest_writel(qts, chan + 0x04, 0);
    qtest_writel(qts, chan + 0x08, SDIO_BASE + SDHCI_DATA);
    qtest_writel(qts, chan + 0x14, entry);
    qtest_writel(qts, chan, 0x1c0000);
    g_assert_cmphex(qtest_readl(qts, dst), ==, 0x05034329);
    g_assert_cmphex(qtest_readw(qts, SDIO_BASE + SDHCI_NIS) & NIS_XFER_DONE, ==, NIS_XFER_DONE);
    qtest_quit(qts);
}

static void test_sdio_irq_signal(void)
{
    QTestState *qts = qtest_init(N90_ARGS);

    /* a completed command only interrupts when its signal is enabled */
    qtest_writel(qts, SDIO_BASE + SDHCI_ARG, 0);
    qtest_writew(qts, SDIO_BASE + SDHCI_CMD, 0x0502);
    g_assert_false(vic_line_raw(qts, SDIO_IRQ));
    qtest_writew(qts, SDIO_BASE + SDHCI_NISSIG, NIS_CMD_DONE);
    g_assert_true(vic_line_raw(qts, SDIO_IRQ));
    qtest_writew(qts, SDIO_BASE + SDHCI_NIS, NIS_CMD_DONE);
    g_assert_false(vic_line_raw(qts, SDIO_IRQ));
    qtest_quit(qts);
}

/* boots the model the way the host does, then exchanges one bcdc ioctl over function 2 */
static void test_sdio_bcm_ioctl_roundtrip(void)
{
    QTestState *qts = qtest_init(N90_ARGS);
    uint8_t fw[8] = { 1, 2, 3, 4, 5, 6, 7, 8 };
    uint8_t frame[64] = { 0 };
    uint8_t rx[64];
    uint32_t arm_tml = BCM_ENUM_BASE + BCM_ARM_CORE * 0x1000 + 0xf98;
    uint32_t sd = BCM_ENUM_BASE + BCM_SDIOD_CORE * 0x1000;
    uint16_t flen = 12 + 16 + 4;

    /* function 2 is not ready before the firmware runs */
    sdio_cmd52(qts, true, 0, 0x02, 0x06);
    g_assert_cmphex(sdio_cmd52(qts, false, 0, 0x03, 0), ==, 0x02);
    bcm_set_window(qts, 0);
    sdio_cmd53(qts, true, 1, 0, fw, sizeof(fw));
    bcm_bp_write32(qts, arm_tml, 0x10000);
    g_assert_cmphex(sdio_cmd52(qts, false, 0, 0x03, 0), ==, 0x06);

    /* the frame indication reaches the host as the function 1 card interrupt */
    sdio_cmd52(qts, true, 0, 0x04, 0x03);
    bcm_bp_write32(qts, sd + 0x24, 0x40);
    qtest_writew(qts, SDIO_BASE + SDHCI_NISEN, NIS_CARD_INT);

    stw_le_p(frame, flen);
    stw_le_p(frame + 2, ~flen);
    frame[7] = 12;
    stl_le_p(frame + 12, 0);            /* WLC_GET_MAGIC */
    stl_le_p(frame + 16, 4);
    stl_le_p(frame + 20, 7u << 16);     /* request id 7 */
    sdio_cmd53(qts, true, 2, 0, frame, sizeof(frame));
    g_assert_cmphex(qtest_readw(qts, SDIO_BASE + SDHCI_NIS) & NIS_CARD_INT, ==, NIS_CARD_INT);
    g_assert_cmphex(bcm_bp_read32(qts, sd + 0x20) & 0x40, ==, 0x40);

    sdio_cmd53(qts, false, 2, 0, rx, sizeof(rx));
    g_assert_cmphex(lduw_le_p(rx), ==, flen);
    g_assert_cmphex(lduw_le_p(rx + 2), ==, (uint16_t)~flen);
    g_assert_cmphex(rx[5] & 0x0f, ==, 0);
    g_assert_cmphex(ldl_le_p(rx + 12 + 8) >> 16, ==, 7);
    g_assert_cmphex(ldl_le_p(rx + 12 + 12), ==, 0);
    g_assert_cmphex(ldl_le_p(rx + 12 + 16), ==, 0x14e46c77);

    /* once drained and acknowledged, the interrupt drops */
    bcm_bp_write32(qts, sd + 0x20, 0x40);
    g_assert_cmphex(qtest_readw(qts, SDIO_BASE + SDHCI_NIS) & NIS_CARD_INT, ==, 0);
    qtest_quit(qts);
}

/*
 * bcm4329 firmware: scan, join and the data path. the access point only exists
 * while a netdev backs the chip; a socketpair netdev lets the test play the network.
 */
#define BCM_CHAN_CTRL       0
#define BCM_CHAN_EVT        1
#define BCM_CHAN_DATA       2
#define BCM_EVT_SET_SSID    0
#define BCM_EVT_AUTH        3
#define BCM_EVT_ASSOC       7
#define BCM_EVT_LINK        16
#define BCM_EVT_SCAN_DONE   26
#define BCM_WLC_SET_SSID    26
#define BCM_WLC_GET_BSSID   23
#define BCM_WLC_GET_VAR     262
#define BCM_WLC_SET_VAR     263
#define BCM_FRAME_MAX       1600
/* the virtual time a scan or join needs to complete, with margin */
#define BCM_SETTLE_NS       (500 * SCALE_MS)
#define BCM_NIC_ARGS        N90_ARGS " -net nic,model=bcm4329-sdio,netdev=n0 -netdev socket,id=n0,fd=%d"

static const uint8_t bcm_test_bssid[6] = { 0x02, 0x46, 0x53, 0x43, 0x00, 0xfe };
static const uint8_t bcm_test_mac[6] = { 0x02, 0x46, 0x53, 0x43, 0x00, 0x01 };

/* downloads and starts the firmware and unmasks the frame indication interrupt */
static void bcm_boot(QTestState *qts)
{
    uint8_t fw[8] = { 0 };

    sdio_cmd52(qts, true, 0, 0x02, 0x06);
    bcm_set_window(qts, 0);
    sdio_cmd53(qts, true, 1, 0, fw, sizeof(fw));
    bcm_bp_write32(qts, BCM_ENUM_BASE + BCM_ARM_CORE * 0x1000 + 0xf98, 0x10000);
    sdio_cmd52(qts, true, 0, 0x04, 0x03);
    bcm_bp_write32(qts, BCM_ENUM_BASE + BCM_SDIOD_CORE * 0x1000 + 0x24, 0x40);
}

static void bcm_send(QTestState *qts, uint8_t chan, const uint8_t *payload, size_t len)
{
    g_autofree uint8_t *f = g_malloc0(12 + len + 4);
    uint16_t flen = 12 + len;
    size_t total = ROUND_UP(flen, 4);

    stw_le_p(f, flen);
    stw_le_p(f + 2, ~flen);
    f[5] = chan;
    f[7] = 12;
    memcpy(f + 12, payload, len);
    for (size_t off = 0; off < total; off += 256) {
        sdio_cmd53(qts, true, 2, 0, f + off, MIN(256, total - off));
    }
}

/* reads one queued frame; returns its channel and puts the payload (after the sdpcm header) in out */
static int bcm_recv(QTestState *qts, uint8_t *out, size_t *len)
{
    uint8_t hdr[12];
    uint16_t flen;

    sdio_cmd53(qts, false, 2, 0, hdr, sizeof(hdr));
    flen = lduw_le_p(hdr);
    if (!flen) {
        return -1;
    }
    g_assert_cmphex((uint16_t)(flen ^ lduw_le_p(hdr + 2)), ==, 0xffff);
    g_assert_cmpuint(flen, <=, 12 + BCM_FRAME_MAX);
    *len = flen - 12;
    for (size_t off = 0; off < *len; off += 256) {
        sdio_cmd53(qts, false, 2, 0, out + off, MIN(256, *len - off));
    }
    return hdr[5] & 0x0f;
}

/* reads frames until one on chan arrives, failing if the queue empties first */
static size_t bcm_recv_chan(QTestState *qts, int chan, uint8_t *out)
{
    size_t len;

    for (int i = 0; i < 16; i++) {
        int got = bcm_recv(qts, out, &len);

        g_assert_cmpint(got, >=, 0);
        if (got == chan) {
            return len;
        }
    }
    g_assert_not_reached();
}

/* one bcdc ioctl; returns the reply payload length and leaves the payload in out */
static size_t bcm_ioctl(QTestState *qts, uint32_t cmd, bool set, const void *in, size_t inlen,
                        uint32_t olen, uint8_t *out)
{
    uint8_t msg[16 + 256] = { 0 };
    uint8_t rx[16 + BCM_FRAME_MAX];
    size_t len;

    g_assert_cmpuint(inlen, <=, 256);
    stl_le_p(msg, cmd);
    stl_le_p(msg + 4, olen);
    stl_le_p(msg + 8, (set ? 2 : 0) | (9u << 16));
    memcpy(msg + 16, in, inlen);
    bcm_send(qts, BCM_CHAN_CTRL, msg, 16 + inlen);
    len = bcm_recv_chan(qts, BCM_CHAN_CTRL, rx);
    g_assert_cmpuint(len, >=, 16);
    g_assert_cmphex(ldl_le_p(rx), ==, cmd);
    g_assert_cmphex(ldl_le_p(rx + 8) >> 16, ==, 9);
    g_assert_cmpint(ldl_le_p(rx + 12), ==, 0);
    memcpy(out, rx + 16, len - 16);
    return len - 16;
}

static void bcm_set_var(QTestState *qts, const char *name, const void *val, size_t len)
{
    uint8_t buf[256];
    size_t nlen = strlen(name) + 1;
    uint8_t out[256];

    memcpy(buf, name, nlen);
    memcpy(buf + nlen, val, len);
    bcm_ioctl(qts, BCM_WLC_SET_VAR, true, buf, nlen + len, nlen + len, out);
}

/* checks the next event frame's bdc, ethernet and bcmeth framing; returns the event message */
static const uint8_t *bcm_expect_event(QTestState *qts, uint8_t *buf, uint32_t type,
                                       uint32_t status)
{
    size_t len = bcm_recv_chan(qts, BCM_CHAN_EVT, buf);
    const uint8_t *msg = buf + 4 + 14 + 10;

    g_assert_cmpuint(len, >=, 4 + 14 + 10 + 48);
    g_assert_cmphex(buf[0] >> 4, ==, 2);
    g_assert_cmphex(lduw_be_p(buf + 4 + 12), ==, 0x886c);
    g_assert_cmphex(buf[4 + 14 + 5], ==, 0x00);
    g_assert_cmphex(buf[4 + 14 + 6], ==, 0x10);
    g_assert_cmphex(buf[4 + 14 + 7], ==, 0x18);
    g_assert_cmphex(lduw_be_p(buf + 4 + 14 + 8), ==, 1);
    g_assert_cmpuint(ldl_be_p(msg + 4), ==, type);
    g_assert_cmpuint(ldl_be_p(msg + 8), ==, status);
    return msg;
}

/* scans and returns the iscanresults reply (status word, then wl_scan_results) */
static size_t bcm_scan(QTestState *qts, uint8_t *res, uint32_t cap)
{
    uint8_t evt[BCM_FRAME_MAX];
    uint8_t params[64] = { 0 };
    char req[] = "iscanresults";

    bcm_set_var(qts, "iscan", params, sizeof(params));
    qtest_clock_step(qts, BCM_SETTLE_NS);
    bcm_expect_event(qts, evt, BCM_EVT_SCAN_DONE, 0);
    return bcm_ioctl(qts, BCM_WLC_GET_VAR, false, req, sizeof(req), cap, res);
}

static void bcm_join(QTestState *qts, const char *ssid)
{
    uint8_t in[36] = { 0 };
    uint8_t out[64];

    stl_le_p(in, strlen(ssid));
    memcpy(in + 4, ssid, strlen(ssid));
    bcm_ioctl(qts, BCM_WLC_SET_SSID, true, in, sizeof(in), sizeof(in), out);
    qtest_clock_step(qts, BCM_SETTLE_NS);
}

static void test_sdio_bcm_scan_without_backend(void)
{
    /* without any network option qemu would add its default user mode backend */
    QTestState *qts = qtest_init(N90_ARGS " -nic none");
    uint8_t res[1024];

    bcm_boot(qts);
    g_assert_cmpuint(bcm_scan(qts, res, sizeof(res)), ==, sizeof(res));
    g_assert_cmpuint(ldl_le_p(res), ==, 0);         /* complete */
    g_assert_cmpuint(ldl_le_p(res + 4), ==, 12);    /* nothing but the header */
    g_assert_cmpuint(ldl_le_p(res + 12), ==, 0);    /* no bss */
    qtest_quit(qts);
}

static void test_sdio_bcm_scan_finds_ap(void)
{
    int sv[2];
    QTestState *qts;
    uint8_t res[1024];
    const uint8_t *bss = res + 16;

    g_assert_cmpint(socketpair(PF_UNIX, SOCK_STREAM, 0, sv), ==, 0);
    qts = qtest_initf(BCM_NIC_ARGS, sv[1]);
    bcm_boot(qts);
    bcm_scan(qts, res, sizeof(res));
    g_assert_cmpuint(ldl_le_p(res), ==, 0);
    g_assert_cmpuint(ldl_le_p(res + 8), ==, 109);
    g_assert_cmpuint(ldl_le_p(res + 12), ==, 1);
    /* the checks the apple driver makes: lengths within the reply, ie offset past the fixed part */
    g_assert_cmpuint(ldl_le_p(res + 4), ==, 12 + ldl_le_p(bss + 4));
    g_assert_cmpuint(ldl_le_p(res + 4), <=, sizeof(res) - 4);
    g_assert_cmpuint(lduw_le_p(bss + 116), ==, 128);
    g_assert_cmpuint(lduw_le_p(bss + 116) + ldl_le_p(bss + 120), ==, ldl_le_p(bss + 4));
    g_assert_cmpmem(bss + 8, 6, bcm_test_bssid, 6);
    g_assert_cmpuint(bss[18], ==, 9);
    g_assert_cmpmem(bss + 19, 9, "Fourscore", 9);
    g_assert_cmphex(lduw_le_p(bss + 16) & 0x10, ==, 0);   /* open: no privacy bit */
    g_assert_cmphex(lduw_le_p(bss + 72), ==, 0x2b06);
    /* the first ie is the ssid again */
    g_assert_cmpuint(bss[128], ==, 0);
    g_assert_cmpuint(bss[129], ==, 9);
    /* then rates (8) and ds channel (1), then the 802.11d country: us, channels 1 to 11 */
    {
        static const uint8_t country[] = { 7, 6, 'U', 'S', ' ', 1, 11, 30 };
        const uint8_t *ie = bss + 128 + (2 + 9) + (2 + 8) + (2 + 1);

        g_assert_cmpmem(ie, sizeof(country), country, sizeof(country));
    }
    qtest_quit(qts);
    close(sv[0]);
}

static void test_sdio_bcm_join_wrong_ssid(void)
{
    int sv[2];
    QTestState *qts;
    uint8_t evt[BCM_FRAME_MAX];

    g_assert_cmpint(socketpair(PF_UNIX, SOCK_STREAM, 0, sv), ==, 0);
    qts = qtest_initf(BCM_NIC_ARGS, sv[1]);
    bcm_boot(qts);
    bcm_join(qts, "Elsewhere");
    bcm_expect_event(qts, evt, BCM_EVT_SET_SSID, 3);     /* no networks */
    qtest_quit(qts);
    close(sv[0]);
}

static void test_sdio_bcm_join_and_data(void)
{
    int sv[2];
    QTestState *qts;
    uint8_t buf[BCM_FRAME_MAX];
    uint8_t pkt[64];
    uint8_t wire[4 + sizeof(pkt)];
    uint32_t be_len;
    const uint8_t *msg;
    size_t len;
    char ssid_req[] = "";

    g_assert_cmpint(socketpair(PF_UNIX, SOCK_STREAM, 0, sv), ==, 0);
    qts = qtest_initf(BCM_NIC_ARGS, sv[1]);
    bcm_boot(qts);
    bcm_join(qts, "Fourscore");
    bcm_expect_event(qts, buf, BCM_EVT_AUTH, 0);
    bcm_expect_event(qts, buf, BCM_EVT_ASSOC, 0);
    msg = bcm_expect_event(qts, buf, BCM_EVT_LINK, 0);
    g_assert_cmphex(lduw_be_p(msg + 2) & 1, ==, 1);
    g_assert_cmpmem(msg + 24, 6, bcm_test_bssid, 6);
    bcm_expect_event(qts, buf, BCM_EVT_SET_SSID, 0);
    bcm_ioctl(qts, BCM_WLC_GET_BSSID, false, ssid_req, 0, 6, buf);
    g_assert_cmpmem(buf, 6, bcm_test_bssid, 6);

    /* host to network: a bdc header with one word of signalling before the frame */
    for (size_t i = 0; i < sizeof(pkt); i++) {
        pkt[i] = i * 7;
    }
    memcpy(pkt, bcm_test_bssid, 6);
    memcpy(pkt + 6, bcm_test_mac, 6);
    memset(buf, 0, 8);
    buf[0] = 0x20;
    buf[3] = 1;
    memcpy(buf + 8, pkt, sizeof(pkt));
    bcm_send(qts, BCM_CHAN_DATA, buf, 8 + sizeof(pkt));
    g_assert_cmpint(recv(sv[0], &be_len, 4, MSG_WAITALL), ==, 4);
    g_assert_cmpuint(ntohl(be_len), ==, sizeof(pkt));
    g_assert_cmpint(recv(sv[0], buf, sizeof(pkt), MSG_WAITALL), ==, sizeof(pkt));
    g_assert_cmpmem(buf, sizeof(pkt), pkt, sizeof(pkt));

    /* network to host: the frame is announced and arrives behind a bdc header */
    memcpy(pkt, bcm_test_mac, 6);
    memcpy(pkt + 6, bcm_test_bssid, 6);
    stl_be_p(wire, sizeof(pkt));
    memcpy(wire + 4, pkt, sizeof(pkt));
    g_assert_cmpint(write(sv[0], wire, sizeof(wire)), ==, sizeof(wire));
    for (int i = 0; i < 1000; i++) {
        if (qtest_readw(qts, SDIO_BASE + SDHCI_NIS) & NIS_CARD_INT) {
            break;
        }
        g_usleep(1000);
    }
    len = bcm_recv_chan(qts, BCM_CHAN_DATA, buf);
    g_assert_cmpuint(len, ==, 4 + sizeof(pkt));
    g_assert_cmphex(buf[0] >> 4, ==, 2);
    g_assert_cmpmem(buf + 4 + 4 * buf[3], sizeof(pkt), pkt, sizeof(pkt));
    qtest_quit(qts);
    close(sv[0]);
}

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

/* ---------------------------------------------------- buttons through the gpio ic */

#define GPIO_PIN_BOTH_CFG   0xc
#define BTN_HOME            0
#define BTN_HOLD            1
#define BTN_VOLUP           2
#define BTN_VOLDOWN         3
#define BTN_RINGER          4

static void button_set(QTestState *qts, int n, int pressed)
{
    qtest_set_irq_in(qts, SOC_PATH "/gpio", "button", n, pressed);
}

/* bit 0 of a pin word is the board level, and the buttons are active low */
static bool button_pin_high(QTestState *qts, int n)
{
    return qtest_readl(qts, GPIO_BASE + 4 * n) & 1;
}

/* a released button reads high, except the ringer switch, whose ring position reads low */
static bool button_pin_at_rest(QTestState *qts, int n)
{
    return button_pin_high(qts, n) == (n != BTN_RINGER);
}

static void test_gpio_button_edges_latch(void)
{
    QTestState *qts = qtest_init(N90_ARGS);
    uint32_t bit = 1u << BTN_VOLUP;

    qtest_writel(qts, GPIO_BASE + 4 * BTN_VOLUP, GPIO_PIN_BOTH_CFG);
    qtest_writel(qts, GPIO_BASE + GPIO_IC_UNMASK, bit);
    g_assert_false(vic_line_raw(qts, GPIO_IRQ));

    button_set(qts, BTN_VOLUP, 1);
    g_assert_false(button_pin_high(qts, BTN_VOLUP));
    g_assert_cmphex(qtest_readl(qts, GPIO_BASE + GPIO_IC_STATUS), ==, bit);
    g_assert_true(vic_line_raw(qts, GPIO_IRQ));
    qtest_writel(qts, GPIO_BASE + GPIO_IC_STATUS, bit);
    g_assert_false(vic_line_raw(qts, GPIO_IRQ));

    /* a both edge pin interrupts on the release as well */
    button_set(qts, BTN_VOLUP, 0);
    g_assert_true(button_pin_high(qts, BTN_VOLUP));
    g_assert_cmphex(qtest_readl(qts, GPIO_BASE + GPIO_IC_STATUS), ==, bit);
    qtest_writel(qts, GPIO_BASE + GPIO_IC_STATUS, bit);
    g_assert_false(vic_line_raw(qts, GPIO_IRQ));
    qtest_quit(qts);
}

static void test_gpio_button_masked_is_quiet(void)
{
    QTestState *qts = qtest_init(N90_ARGS);

    qtest_writel(qts, GPIO_BASE + 4 * BTN_HOME, GPIO_PIN_BOTH_CFG);
    button_set(qts, BTN_HOME, 1);
    g_assert_cmphex(qtest_readl(qts, GPIO_BASE + GPIO_IC_STATUS), ==, 0);
    g_assert_false(vic_line_raw(qts, GPIO_IRQ));
    /* the latched edge shows up once the driver unmasks the pin */
    qtest_writel(qts, GPIO_BASE + GPIO_IC_UNMASK, 1u << BTN_HOME);
    g_assert_true(vic_line_raw(qts, GPIO_IRQ));
    qtest_quit(qts);
}

static void test_gpio_button_level_pin_holds(void)
{
    QTestState *qts = qtest_init(N90_ARGS);
    uint32_t bit = 1u << BTN_VOLDOWN;

    qtest_writel(qts, GPIO_BASE + 4 * BTN_VOLDOWN, GPIO_PIN_LEVEL_CFG);
    qtest_writel(qts, GPIO_BASE + GPIO_IC_UNMASK, bit);
    button_set(qts, BTN_VOLDOWN, 1);
    qtest_writel(qts, GPIO_BASE + GPIO_IC_STATUS, bit);
    g_assert_cmphex(qtest_readl(qts, GPIO_BASE + GPIO_IC_STATUS), ==, bit);
    button_set(qts, BTN_VOLDOWN, 0);
    g_assert_cmphex(qtest_readl(qts, GPIO_BASE + GPIO_IC_STATUS), ==, 0);
    g_assert_false(vic_line_raw(qts, GPIO_IRQ));
    qtest_quit(qts);
}

static void test_gpio_quick_click_waits_for_read(void)
{
    QTestState *qts = qtest_init(N90_ARGS);
    uint32_t bit = 1u << BTN_VOLUP;

    qtest_writel(qts, GPIO_BASE + 4 * BTN_VOLUP, GPIO_PIN_BOTH_CFG);
    qtest_writel(qts, GPIO_BASE + GPIO_IC_UNMASK, bit);
    /* released before the driver read the pin: the first read still shows the press */
    button_set(qts, BTN_VOLUP, 1);
    button_set(qts, BTN_VOLUP, 0);
    g_assert_cmphex(qtest_readl(qts, GPIO_BASE + GPIO_IC_STATUS), ==, bit);
    qtest_writel(qts, GPIO_BASE + GPIO_IC_STATUS, bit);
    g_assert_false(button_pin_high(qts, BTN_VOLUP));
    /* the release lands right after that read and interrupts as its own edge */
    g_assert_cmphex(qtest_readl(qts, GPIO_BASE + GPIO_IC_STATUS), ==, bit);
    g_assert_true(button_pin_high(qts, BTN_VOLUP));
    qtest_quit(qts);
}

static void test_gpio_unwatched_release_is_immediate(void)
{
    QTestState *qts = qtest_init(N90_ARGS);
    uint32_t bit = 1u << BTN_HOME;

    /* nobody listens on a masked pin, so a release is never held back */
    qtest_writel(qts, GPIO_BASE + 4 * BTN_HOME, GPIO_PIN_BOTH_CFG);
    button_set(qts, BTN_HOME, 1);
    button_set(qts, BTN_HOME, 0);
    g_assert_true(button_pin_high(qts, BTN_HOME));

    /* a release waiting on a watched pin goes ahead once the driver masks it */
    qtest_writel(qts, GPIO_BASE + GPIO_IC_UNMASK, bit);
    button_set(qts, BTN_HOME, 1);
    button_set(qts, BTN_HOME, 0);
    qtest_writel(qts, GPIO_BASE + GPIO_IC_MASK_SET, bit);
    g_assert_true(button_pin_high(qts, BTN_HOME));
    qtest_quit(qts);
}

static void test_gpio_boot_hold_release_is_clean(void)
{
    QTestState *qts = qtest_init(N90_ARGS);

    /* the power button is held at power on, then let go while the ic is unconfigured */
    g_assert_false(button_pin_high(qts, BTN_HOLD));
    qtest_writel(qts, GPIO_BASE + GPIO_IC_UNMASK, 1u << BTN_HOLD);
    qtest_clock_step(qts, 4 * NANOSECONDS_PER_SECOND);
    g_assert_true(button_pin_high(qts, BTN_HOLD));
    g_assert_cmphex(qtest_readl(qts, GPIO_BASE + GPIO_IC_STATUS), ==, 0);
    g_assert_false(vic_line_raw(qts, GPIO_IRQ));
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

/* the rtc seconds counter (unix time) and the offset the ios driver adds to it */
#define PMU_RTC_COUNT       0x4c
#define PMU_RTC_OFFSET      0x84
/* 2020-01-02 03:04:05 utc */
#define RTC_FIXED_DATE      "2020-01-02T03:04:05"
#define RTC_FIXED_SECONDS   1577934245u

static uint32_t pmu_read32(QTestState *qts, uint8_t reg)
{
    uint8_t buf[4] = { 0 };

    i2c_read_data(qts, 0, PMU_ADDR, reg, buf, sizeof(buf));
    qtest_writeb(qts, I2C_BASE(0) + I2C_STATUS, 0xff);
    return ldl_le_p(buf);
}

static void test_pmu_rtc_follows_host_clock(void)
{
    QTestState *qts = qtest_init(N90_ARGS);
    int64_t before = time(NULL);
    uint32_t count = pmu_read32(qts, PMU_RTC_COUNT);
    int64_t after = time(NULL);

    /* the default -rtc base=utc,clock=host passes the host clock through */
    g_assert_cmpint(count, >=, before - 2);
    g_assert_cmpint(count, <=, after + 2);
    g_assert_cmphex(pmu_read32(qts, PMU_RTC_OFFSET), ==, 0);
    qtest_quit(qts);
}

#define PMU_SHUTDOWN_CTRL   0x7b
#define PMU_RESTART_FLAGS   0x81

static void pmu_write8(QTestState *qts, uint8_t reg, uint8_t v)
{
    i2c_write_data(qts, 0, PMU_ADDR, reg, &v, 1);
    qtest_writeb(qts, I2C_BASE(0) + I2C_STATUS, 0xff);
}

/* the event the pmu's power down write raises, and the reason it carries */
static void pmu_expect_event(QTestState *qts, const char *event, const char *reason)
{
    QDict *ev = qtest_qmp_eventwait_ref(qts, event);
    QDict *data = qdict_get_qdict(ev, "data");

    g_assert_cmpstr(qdict_get_str(data, "reason"), ==, reason);
    qobject_unref(ev);
}

/* the kernel's power off: scratch 0x81 = 0, then 0x7b = 0x0b ends the machine */
static void test_pmu_power_off(void)
{
    QTestState *qts = qtest_init(N90_ARGS " -no-shutdown");

    pmu_write8(qts, PMU_RESTART_FLAGS, 0);
    /* a write without the enter bit leaves the board running */
    pmu_write8(qts, PMU_SHUTDOWN_CTRL, 0x08);
    g_assert_false(qtest_qmp_event_ref(qts, "SHUTDOWN"));
    pmu_write8(qts, PMU_SHUTDOWN_CTRL, 0x0b);
    pmu_expect_event(qts, "SHUTDOWN", "guest-shutdown");
    qtest_quit(qts);
}

/* a restart sets 0xe0 in scratch 0x81 first and resets the machine instead */
static void test_pmu_restart(void)
{
    QTestState *qts = qtest_init(N90_ARGS);

    pmu_write8(qts, PMU_RESTART_FLAGS, 0xe0);
    pmu_write8(qts, PMU_SHUTDOWN_CTRL, 0x0b);
    pmu_expect_event(qts, "RESET", "guest-reset");
    qtest_quit(qts);
}

static void test_pmu_rtc_fixed_base_ticks(void)
{
    static const uint8_t junk[4] = { 0xde, 0xad, 0xbe, 0xef };
    static const uint8_t offset[4] = { 0x10, 0x20, 0x30, 0x40 };
    QTestState *qts = qtest_init(N90_ARGS " -rtc base=" RTC_FIXED_DATE
                                 ",clock=vm");

    g_assert_cmphex(pmu_read32(qts, PMU_RTC_COUNT), ==, RTC_FIXED_SECONDS);
    qtest_clock_step(qts, 3 * NANOSECONDS_PER_SECOND);
    g_assert_cmphex(pmu_read32(qts, PMU_RTC_COUNT), ==, RTC_FIXED_SECONDS + 3);

    /* the counter ignores writes; the guest moves time through the offset */
    i2c_write_data(qts, 0, PMU_ADDR, PMU_RTC_COUNT, junk, sizeof(junk));
    qtest_writeb(qts, I2C_BASE(0) + I2C_STATUS, 0xff);
    g_assert_cmphex(pmu_read32(qts, PMU_RTC_COUNT), ==, RTC_FIXED_SECONDS + 3);
    i2c_write_data(qts, 0, PMU_ADDR, PMU_RTC_OFFSET, offset, sizeof(offset));
    qtest_writeb(qts, I2C_BASE(0) + I2C_STATUS, 0xff);
    g_assert_cmphex(pmu_read32(qts, PMU_RTC_OFFSET), ==, ldl_le_p(offset));

    /* a system reset keeps the clock running and clears the offset */
    qtest_system_reset(qts);
    qtest_clock_step(qts, 2 * NANOSECONDS_PER_SECOND);
    g_assert_cmphex(pmu_read32(qts, PMU_RTC_COUNT), ==, RTC_FIXED_SECONDS + 5);
    g_assert_cmphex(pmu_read32(qts, PMU_RTC_OFFSET), ==, 0);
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

/* ------------------------------------------------- audio parts on i2c0 */

static void test_i2c_mikey_reset_sequence(void)
{
    static const uint8_t reset = 0x80, config = 0x21;
    QTestState *qts = qtest_init(N90_ARGS);
    uint8_t got = 0xff;

    /* the driver reports "could not reset Mikey" unless these two writes ack */
    i2c_write_data(qts, 0, MIKEY_ADDR, 0x01, &reset, 1);
    g_assert_cmphex(i2c_status(qts, 0) & I2C_STATUS_NAK, ==, 0);
    qtest_writeb(qts, I2C_BASE(0) + I2C_STATUS, 0xff);
    i2c_write_data(qts, 0, MIKEY_ADDR, 0x04, &config, 1);
    g_assert_cmphex(i2c_status(qts, 0) & I2C_STATUS_NAK, ==, 0);
    qtest_writeb(qts, I2C_BASE(0) + I2C_STATUS, 0xff);

    i2c_read_data(qts, 0, MIKEY_ADDR, 0x04, &got, 1);
    g_assert_cmphex(i2c_status(qts, 0) & I2C_STATUS_NAK, ==, 0);
    g_assert_cmphex(got, ==, config);
    qtest_quit(qts);
}

static void test_i2c_mikey_reports_no_headset(void)
{
    QTestState *qts = qtest_init(N90_ARGS);
    uint8_t got[3] = { 0xff, 0xff, 0xff };

    /* buttons (0x0a), unused 0x0b and status (0x0c) all read zero at power on */
    i2c_read_data(qts, 0, MIKEY_ADDR, 0x0a, got, sizeof(got));
    g_assert_cmphex(i2c_status(qts, 0) & I2C_STATUS_NAK, ==, 0);
    g_assert_cmphex(got[0], ==, 0);
    g_assert_cmphex(got[2], ==, 0);
    qtest_quit(qts);
}

#define N90_HEADPHONES_ARGS N90_ARGS " -global cd3282-mikey.headphones=on"
#define MIKEY_MASK_HEADSET  0x09
#define MIKEY_EVENT_HEADSET 0x0e
/* pmu event 0x17: status register 3 bit 7 */
#define PMU_MIKEY_STATUS    0x03
#define PMU_MIKEY_BIT       0x80

static void mikey_write(QTestState *qts, uint8_t reg, uint8_t value)
{
    i2c_write_data(qts, 0, MIKEY_ADDR, reg, &value, 1);
    g_assert_cmphex(i2c_status(qts, 0) & I2C_STATUS_NAK, ==, 0);
    qtest_writeb(qts, I2C_BASE(0) + I2C_STATUS, 0xff);
}

static void test_i2c_mikey_reports_headphones(void)
{
    QTestState *qts = qtest_init(N90_HEADPHONES_ARGS);
    uint8_t got[3] = { 0xff, 0xff, 0xff };
    uint8_t ev = 0xff;

    /* jack occupied (bit 3) by headphones without a mic (bit 0) */
    i2c_read_data(qts, 0, MIKEY_ADDR, 0x0a, got, sizeof(got));
    g_assert_cmphex(i2c_status(qts, 0) & I2C_STATUS_NAK, ==, 0);
    g_assert_cmphex(got[0], ==, 0);
    g_assert_cmphex(got[2], ==, 0x09);

    /* the driver's burst sets address bit 7, the auto increment flag */
    memset(got, 0xff, sizeof(got));
    i2c_read_data(qts, 0, MIKEY_ADDR, 0x8a, got, sizeof(got));
    g_assert_cmphex(got[0], ==, 0);
    g_assert_cmphex(got[2], ==, 0x09);

    /* plug events alone (the idle mode's mask 0xfc) give no identify result */
    mikey_write(qts, MIKEY_MASK_HEADSET, 0xfc);
    i2c_read_data(qts, 0, MIKEY_ADDR, MIKEY_EVENT_HEADSET, &ev, 1);
    g_assert_cmphex(ev, ==, 0);

    /* the identify mode unmasks bits 4:3 (mask 0xe4) and gets one result */
    mikey_write(qts, MIKEY_MASK_HEADSET, 0xe4);
    i2c_read_data(qts, 0, MIKEY_ADDR, MIKEY_EVENT_HEADSET, &ev, 1);
    g_assert_cmphex(ev, ==, 0x08);
    i2c_read_data(qts, 0, MIKEY_ADDR, MIKEY_EVENT_HEADSET, &ev, 1);
    g_assert_cmphex(ev, ==, 0);
    mikey_write(qts, MIKEY_MASK_HEADSET, 0xe4);
    i2c_read_data(qts, 0, MIKEY_ADDR, MIKEY_EVENT_HEADSET, &ev, 1);
    g_assert_cmphex(ev, ==, 0);

    /* a reset command measures the plug again */
    mikey_write(qts, 0x01, 0x80);
    mikey_write(qts, MIKEY_MASK_HEADSET, 0xe4);
    i2c_read_data(qts, 0, MIKEY_ADDR, MIKEY_EVENT_HEADSET, &ev, 1);
    g_assert_cmphex(ev, ==, 0x08);
    qtest_quit(qts);
}

static void test_i2c_mikey_headset_event_reaches_pmu(void)
{
    QTestState *qts = qtest_init(N90_HEADPHONES_ARGS);
    uint8_t ev[6];

    i2c_read_data(qts, 0, PMU_ADDR, 0x01, ev, 6);
    g_assert_cmphex(ev[PMU_MIKEY_STATUS - 1], ==, 0);

    /* the identify result raises pmu event 0x17 */
    mikey_write(qts, MIKEY_MASK_HEADSET, 0xe4);
    i2c_read_data(qts, 0, PMU_ADDR, 0x01, ev, 6);
    g_assert_cmphex(ev[PMU_MIKEY_STATUS - 1], ==, PMU_MIKEY_BIT);

    /* reading mikey's event drops its line; the pmu latched only one edge */
    i2c_read_data(qts, 0, MIKEY_ADDR, MIKEY_EVENT_HEADSET, &ev[0], 1);
    g_assert_cmphex(ev[0], ==, 0x08);
    i2c_read_data(qts, 0, PMU_ADDR, 0x01, ev, 6);
    g_assert_cmphex(ev[PMU_MIKEY_STATUS - 1], ==, 0);
    qtest_quit(qts);
}

static void test_i2c_mikey_no_headset_no_event(void)
{
    QTestState *qts = qtest_init(N90_ARGS);
    uint8_t ev[6];

    mikey_write(qts, MIKEY_MASK_HEADSET, 0xe4);
    i2c_read_data(qts, 0, PMU_ADDR, 0x01, ev, 6);
    g_assert_cmphex(ev[PMU_MIKEY_STATUS - 1], ==, 0);
    i2c_read_data(qts, 0, MIKEY_ADDR, MIKEY_EVENT_HEADSET, &ev[0], 1);
    g_assert_cmphex(ev[0], ==, 0);
    qtest_quit(qts);
}

static void test_i2c_codec_burst_readback(void)
{
    static const uint8_t vals[3] = { 0x80, 0x3f, 0x40 };
    QTestState *qts = qtest_init(N90_ARGS);
    uint8_t got[3] = { 0 };

    /* the register pointer auto increments across a burst in both directions */
    i2c_write_data(qts, 0, CODEC_ADDR, 0x06, vals, sizeof(vals));
    g_assert_cmphex(i2c_status(qts, 0) & I2C_STATUS_NAK, ==, 0);
    qtest_writeb(qts, I2C_BASE(0) + I2C_STATUS, 0xff);
    i2c_read_data(qts, 0, CODEC_ADDR, 0x06, got, sizeof(got));
    g_assert_cmphex(i2c_status(qts, 0) & I2C_STATUS_NAK, ==, 0);
    g_assert_cmpmem(got, sizeof(got), vals, sizeof(vals));

    /* the first register the driver reads is acked even before any write */
    i2c_read_data(qts, 0, CODEC_ADDR, 0x05, got, 1);
    g_assert_cmphex(i2c_status(qts, 0) & I2C_STATUS_NAK, ==, 0);
    g_assert_cmphex(got[0], ==, 0);
    qtest_quit(qts);
}

/* ------------------------------------------------- accelerometer on i2c2 */

#define ACCEL_BUS           2
#define ACCEL_ADDR          0x19

static void accel_sample(QTestState *qts, int16_t xyz[3])
{
    uint8_t raw[6];

    /* bit 7 of the register address asks for auto increment, as the driver's 6 byte read does */
    i2c_read_data(qts, ACCEL_BUS, ACCEL_ADDR, 0xa8, raw, sizeof(raw));
    g_assert_cmphex(i2c_status(qts, ACCEL_BUS) & I2C_STATUS_NAK, ==, 0);
    qtest_writeb(qts, I2C_BASE(ACCEL_BUS) + I2C_STATUS, 0xff);
    for (int i = 0; i < 3; i++) {
        xyz[i] = (int16_t)(raw[2 * i] | (raw[2 * i + 1] << 8));
    }
}

static void test_accel_identity_and_boot(void)
{
    static const uint8_t boot = 0x80;
    QTestState *qts = qtest_init(N90_ARGS);
    uint8_t got = 0;

    i2c_read_data(qts, ACCEL_BUS, ACCEL_ADDR, 0x0f, &got, 1);
    g_assert_cmphex(i2c_status(qts, ACCEL_BUS) & I2C_STATUS_NAK, ==, 0);
    g_assert_cmphex(got, ==, 0x32);
    qtest_writeb(qts, I2C_BASE(ACCEL_BUS) + I2C_STATUS, 0xff);
    /* the driver polls ctrl_reg2 until the memory reboot bit drops; it must drop at once */
    i2c_write_data(qts, ACCEL_BUS, ACCEL_ADDR, 0x21, &boot, 1);
    qtest_writeb(qts, I2C_BASE(ACCEL_BUS) + I2C_STATUS, 0xff);
    got = 0xff;
    i2c_read_data(qts, ACCEL_BUS, ACCEL_ADDR, 0x21, &got, 1);
    g_assert_cmphex(got, ==, 0);
    qtest_quit(qts);
}

static void test_accel_gravity_follows_rotation(void)
{
    static const struct {
        int rotation;
        int16_t xyz[3];
    } poses[] = {
        /* upright portrait: device y = -1 g is chip x = +1 g (1000 mg, 12 bit left aligned) */
        { 0, { 16000, 0, 0 } },
        { 90, { 0, 16000, 0 } },
        { 180, { -16000, 0, 0 } },
        { 270, { 0, -16000, 0 } },
    };
    QTestState *qts = qtest_init(N90_ARGS);
    int16_t xyz[3];
    uint8_t lo[2];

    for (unsigned i = 0; i < G_N_ELEMENTS(poses); i++) {
        qtest_qmp_assert_success(qts,
            "{'execute': 'qom-set', 'arguments': {'path': '/machine/soc/skin',"
            " 'property': 'rotation', 'value': %d}}", poses[i].rotation);
        accel_sample(qts, xyz);
        g_assert_cmpint(xyz[0], ==, poses[i].xyz[0]);
        g_assert_cmpint(xyz[1], ==, poses[i].xyz[1]);
        g_assert_cmpint(xyz[2], ==, poses[i].xyz[2]);
    }
    /* without bit 7 the pointer stays put: both bytes come from out_x_l */
    qtest_qmp_assert_success(qts,
        "{'execute': 'qom-set', 'arguments': {'path': '/machine/soc/skin',"
        " 'property': 'rotation', 'value': 0}}");
    i2c_read_data(qts, ACCEL_BUS, ACCEL_ADDR, 0x28, lo, sizeof(lo));
    g_assert_cmphex(lo[0], ==, 16000 & 0xff);
    g_assert_cmphex(lo[1], ==, 16000 & 0xff);
    qtest_quit(qts);
}

/* ------------------------------------------------------------------ i2s */

#define I2S_BASE(n)         (0x84500400 + (n) * 0x1000)
#define I2S_CONTROL_RUNNING (1u << 1)

static void test_i2s_running_after_mode_write(void)
{
    QTestState *qts = qtest_init(N90_ARGS);

    for (unsigned n = 0; n < 3; n++) {
        /* idle until the driver programs a mode */
        g_assert_cmphex(qtest_readl(qts, I2S_BASE(n)), ==, 0);
        qtest_writel(qts, I2S_BASE(n), 0x34);
        g_assert_cmphex(qtest_readl(qts, I2S_BASE(n)), ==, 0x34 | I2S_CONTROL_RUNNING);
        /* stopping the interface clears the status again */
        qtest_writel(qts, I2S_BASE(n), 0);
        g_assert_cmphex(qtest_readl(qts, I2S_BASE(n)), ==, 0);
        /* the status bit alone cannot be written by the host */
        qtest_writel(qts, I2S_BASE(n), I2S_CONTROL_RUNNING);
        g_assert_cmphex(qtest_readl(qts, I2S_BASE(n)), ==, 0);
    }
    qtest_quit(qts);
}

static void test_i2s_config_readback(void)
{
    QTestState *qts = qtest_init(N90_ARGS);

    qtest_writel(qts, I2S_BASE(0) + 0x410, 0x300);
    g_assert_cmphex(qtest_readl(qts, I2S_BASE(0) + 0x410), ==, 0x300);
    /* the controllers are independent */
    g_assert_cmphex(qtest_readl(qts, I2S_BASE(1) + 0x410), ==, 0);
    qtest_quit(qts);
}

/*
 * playback: applecdma streams 16 bit stereo into the i2s0 transmit fifo on channel 26 and appends
 * each period over the previous terminator while the channel still runs. without an audiodev the
 * fifo drains at 44.1 khz x 4 bytes of virtual time, so the clock paces the whole transfer
 */
#define I2S_TXCOM           0x08
#define I2S_TXDATA          0x10
#define I2S_FIFO_BYTES      8192
#define AUDIO_CH            26
#define AUDIO_IRQ           (0x30 + AUDIO_CH)
#define AUDIO_SETTINGS      0x000400a6u
#define CDMA_STATUS_RUNNING (1u << 16)
#define CDMA_DONE_ACK       0x180000u
#define AUDIO_RING          0x41000000u
#define AUDIO_BUF           0x41100000u

static void audio_entry(QTestState *qts, uint32_t at, uint32_t next, uint32_t flags,
                        uint32_t addr, uint32_t len)
{
    qtest_writel(qts, at + 8, addr);
    qtest_writel(qts, at + 12, len);
    qtest_writel(qts, at, next);
    qtest_writel(qts, at + 4, flags);
}

static void test_i2s_cdma_paced_playback(void)
{
    QTestState *qts = qtest_init(N90_ARGS);
    const uint32_t e0 = AUDIO_RING, e1 = AUDIO_RING + 32, e2 = AUDIO_RING + 64;

    /* command a: 16 kb, more than the fifo holds, then a terminator */
    audio_entry(qts, e0, e1, 0x303, AUDIO_BUF, 16384);
    audio_entry(qts, e1, e2, 0, 0, 0);
    qtest_writel(qts, CDMA_CH(AUDIO_CH) + 0x04, AUDIO_SETTINGS);
    qtest_writel(qts, CDMA_CH(AUDIO_CH) + 0x08, I2S_BASE(0) + I2S_TXDATA);
    qtest_writel(qts, CDMA_CH(AUDIO_CH) + 0x14, e0);
    qtest_writel(qts, CDMA_CH(AUDIO_CH), 0x19);

    /* the fifo fills and stalls the channel until transmit starts */
    qtest_clock_step(qts, 100 * SCALE_MS);
    g_assert_cmphex(qtest_readl(qts, CDMA_CH(AUDIO_CH)) & CDMA_STATUS_RUNNING, ==,
                    CDMA_STATUS_RUNNING);
    g_assert_false(vic_line_raw(qts, AUDIO_IRQ));
    qtest_writel(qts, I2S_BASE(0) + I2S_TXCOM, 6);

    /* command b is appended over the terminator while a still streams, then restarted */
    audio_entry(qts, e2, 0, 0, 0, 0);
    audio_entry(qts, e1, e2, 0x303, AUDIO_BUF + 16384, 4096);
    qtest_writel(qts, CDMA_CH(AUDIO_CH), 0x19);

    /* 8 kb drain in about 46 ms, so a is not done after 30 ms */
    qtest_clock_step(qts, 30 * SCALE_MS);
    g_assert_false(vic_line_raw(qts, AUDIO_IRQ));
    /* by 60 ms command a ended: done interrupt, chain register on b, and the channel goes on */
    qtest_clock_step(qts, 30 * SCALE_MS);
    g_assert_true(vic_line_raw(qts, AUDIO_IRQ));
    g_assert_cmphex(qtest_readl(qts, CDMA_CH(AUDIO_CH) + 0x14), ==, e1);
    g_assert_cmphex(qtest_readl(qts, CDMA_CH(AUDIO_CH)) & CDMA_STATUS_RUNNING, ==,
                    CDMA_STATUS_RUNNING);
    qtest_writel(qts, CDMA_CH(AUDIO_CH), qtest_readl(qts, CDMA_CH(AUDIO_CH)) | CDMA_DONE_ACK);
    g_assert_false(vic_line_raw(qts, AUDIO_IRQ));

    /* b's 4 kb follow at the same pace; a rewind would replay a and still be running */
    qtest_clock_step(qts, 40 * SCALE_MS);
    g_assert_true(vic_line_raw(qts, AUDIO_IRQ));
    g_assert_cmphex(qtest_readl(qts, CDMA_CH(AUDIO_CH)) & CDMA_STATUS_RUNNING, ==, 0);
    g_assert_cmphex(qtest_readl(qts, CDMA_CH(AUDIO_CH) + 0x14), ==, e2);
    qtest_quit(qts);
}

/*
 * ios programs the i2s0 bit clock into pmgr +0x104 before a stream starts, 64 clocks per stereo
 * frame; voice control drops it to 22.05 khz. the transmit fifo must then drain at that rate, or
 * the host plays the session's samples at twice their speed
 */
#define PMGR_I2S0_BCLK (0xbf100000 + 0x104)

static void test_i2s_follows_pmgr_bit_clock(void)
{
    QTestState *qts = qtest_init(N90_ARGS);
    const uint32_t e0 = AUDIO_RING, e1 = AUDIO_RING + 32;

    qtest_writel(qts, PMGR_I2S0_BCLK, 22050 * 64);
    audio_entry(qts, e0, e1, 0x303, AUDIO_BUF, 16384);
    audio_entry(qts, e1, 0, 0, 0, 0);
    qtest_writel(qts, CDMA_CH(AUDIO_CH) + 0x04, AUDIO_SETTINGS);
    qtest_writel(qts, CDMA_CH(AUDIO_CH) + 0x08, I2S_BASE(0) + I2S_TXDATA);
    qtest_writel(qts, CDMA_CH(AUDIO_CH) + 0x14, e0);
    qtest_writel(qts, CDMA_CH(AUDIO_CH), 0x19);
    qtest_writel(qts, I2S_BASE(0) + I2S_TXCOM, 6);

    /* the fifo takes 8 kb at once; the other 8 kb need ~93 ms at 22.05 khz, ~46 ms at 44.1 */
    qtest_clock_step(qts, 70 * SCALE_MS);
    g_assert_false(vic_line_raw(qts, AUDIO_IRQ));
    qtest_clock_step(qts, 50 * SCALE_MS);
    g_assert_true(vic_line_raw(qts, AUDIO_IRQ));
    qtest_writel(qts, I2S_BASE(0) + I2S_TXCOM, 0);

    /* the next stream starts back at 44.1 khz: 8 kb past the fifo drain within 60 ms */
    qtest_writel(qts, CDMA_CH(AUDIO_CH), qtest_readl(qts, CDMA_CH(AUDIO_CH)) | CDMA_DONE_ACK);
    qtest_writel(qts, PMGR_I2S0_BCLK, 44100 * 64);
    audio_entry(qts, e0, e1, 0x303, AUDIO_BUF, 16384);
    qtest_writel(qts, CDMA_CH(AUDIO_CH) + 0x14, e0);
    qtest_writel(qts, CDMA_CH(AUDIO_CH), 0x19);
    qtest_writel(qts, I2S_BASE(0) + I2S_TXCOM, 6);
    qtest_clock_step(qts, 60 * SCALE_MS);
    g_assert_true(vic_line_raw(qts, AUDIO_IRQ));
    qtest_quit(qts);
}

/*
 * the bit clock word drives the running stream too: unity games move a stream that already runs at
 * 44.1 khz to 24 khz without restarting it, and a transmit fifo still draining at the old rate plays
 * the game's audio twice as fast
 */
static void test_i2s_follows_bit_clock_while_running(void)
{
    QTestState *qts = qtest_init(N90_ARGS);
    const uint32_t e0 = AUDIO_RING, e1 = AUDIO_RING + 32;

    qtest_writel(qts, PMGR_I2S0_BCLK, 44100 * 64);
    audio_entry(qts, e0, e1, 0x303, AUDIO_BUF, 16384);
    audio_entry(qts, e1, 0, 0, 0, 0);
    qtest_writel(qts, CDMA_CH(AUDIO_CH) + 0x04, AUDIO_SETTINGS);
    qtest_writel(qts, CDMA_CH(AUDIO_CH) + 0x08, I2S_BASE(0) + I2S_TXDATA);
    qtest_writel(qts, CDMA_CH(AUDIO_CH) + 0x14, e0);
    qtest_writel(qts, CDMA_CH(AUDIO_CH), 0x19);
    qtest_writel(qts, I2S_BASE(0) + I2S_TXCOM, 6);
    qtest_clock_step(qts, 2 * SCALE_MS);
    qtest_writel(qts, PMGR_I2S0_BCLK, 24000 * 64);

    /* the 8 kb past the fifo need ~85 ms at 24 khz, ~46 ms had the stream kept 44.1 */
    qtest_clock_step(qts, 70 * SCALE_MS);
    g_assert_false(vic_line_raw(qts, AUDIO_IRQ));
    qtest_clock_step(qts, 40 * SCALE_MS);
    g_assert_true(vic_line_raw(qts, AUDIO_IRQ));
    qtest_quit(qts);
}

/*
 * ios times its input reads from how far the transmit dma has got, so the transfer must move
 * with the word clock in small steady steps; moving it in host sized bursts made recordings
 * splice. after one fifo of lead, every millisecond moves about 176 bytes (44.1 khz x 4)
 */
static void test_i2s_dma_moves_every_millisecond(void)
{
    QTestState *qts = qtest_init(N90_ARGS);
    const uint32_t e0 = AUDIO_RING, e1 = AUDIO_RING + 32;
    uint32_t last;

    audio_entry(qts, e0, e1, 0x303, AUDIO_BUF, 65536);
    audio_entry(qts, e1, 0, 0, 0, 0);
    qtest_writel(qts, CDMA_CH(AUDIO_CH) + 0x04, AUDIO_SETTINGS);
    qtest_writel(qts, CDMA_CH(AUDIO_CH) + 0x08, I2S_BASE(0) + I2S_TXDATA);
    qtest_writel(qts, CDMA_CH(AUDIO_CH) + 0x14, e0);
    qtest_writel(qts, CDMA_CH(AUDIO_CH), 0x19);
    qtest_writel(qts, I2S_BASE(0) + I2S_TXCOM, 6);

    /* the lead goes at once */
    g_assert_cmphex(qtest_readl(qts, CDMA_CH(AUDIO_CH) + 0x10), ==, AUDIO_BUF + I2S_FIFO_BYTES);
    last = AUDIO_BUF + I2S_FIFO_BYTES;
    for (int ms = 1; ms <= 30; ms++) {
        uint32_t now;

        qtest_clock_step(qts, SCALE_MS);
        now = qtest_readl(qts, CDMA_CH(AUDIO_CH) + 0x10);
        g_assert_cmpuint(now - last, >=, 168);
        g_assert_cmpuint(now - last, <=, 184);
        last = now;
    }
    qtest_quit(qts);
}

static void test_i2s_stop_flushes_fifo(void)
{
    QTestState *qts = qtest_init(N90_ARGS);
    const uint32_t e0 = AUDIO_RING, e1 = AUDIO_RING + 32;

    audio_entry(qts, e0, e1, 0x303, AUDIO_BUF, I2S_FIFO_BYTES + 4096);
    audio_entry(qts, e1, 0, 0, 0, 0);
    qtest_writel(qts, CDMA_CH(AUDIO_CH) + 0x04, AUDIO_SETTINGS);
    qtest_writel(qts, CDMA_CH(AUDIO_CH) + 0x08, I2S_BASE(0) + I2S_TXDATA);
    qtest_writel(qts, CDMA_CH(AUDIO_CH) + 0x14, e0);
    qtest_writel(qts, CDMA_CH(AUDIO_CH), 0x19);
    g_assert_cmphex(qtest_readl(qts, CDMA_CH(AUDIO_CH)) & CDMA_STATUS_RUNNING, ==,
                    CDMA_STATUS_RUNNING);
    /* enable alone (without the dma request bit) does not drain */
    qtest_writel(qts, I2S_BASE(0) + I2S_TXCOM, 2);
    qtest_clock_step(qts, 100 * SCALE_MS);
    g_assert_false(vic_line_raw(qts, AUDIO_IRQ));
    /* a full start then stop drops the queued samples, so the stalled rest moves in at once */
    qtest_writel(qts, I2S_BASE(0) + I2S_TXCOM, 6);
    qtest_writel(qts, I2S_BASE(0) + I2S_TXCOM, 0);
    g_assert_true(vic_line_raw(qts, AUDIO_IRQ));
    g_assert_cmphex(qtest_readl(qts, CDMA_CH(AUDIO_CH)) & CDMA_STATUS_RUNNING, ==, 0);
    qtest_quit(qts);
}

static void test_cdma_stop_reports_position(void)
{
    QTestState *qts = qtest_init(N90_ARGS);
    const uint32_t e0 = AUDIO_RING, e1 = AUDIO_RING + 32, e2 = AUDIO_RING + 64;
    uint32_t ctrl, mar;

    /* two 8 kb commands; the fifo takes the first, the second stalls mid entry */
    audio_entry(qts, e0, e1, 0x303, AUDIO_BUF, I2S_FIFO_BYTES);
    audio_entry(qts, e1, e2, 0x303, AUDIO_BUF + 0x10000, I2S_FIFO_BYTES);
    audio_entry(qts, e2, 0, 0, 0, 0);
    qtest_writel(qts, CDMA_CH(AUDIO_CH) + 0x04, AUDIO_SETTINGS);
    qtest_writel(qts, CDMA_CH(AUDIO_CH) + 0x08, I2S_BASE(0) + I2S_TXDATA);
    qtest_writel(qts, CDMA_CH(AUDIO_CH) + 0x14, e0);
    qtest_writel(qts, CDMA_CH(AUDIO_CH), 0x19);
    qtest_writel(qts, I2S_BASE(0) + I2S_TXCOM, 6);
    qtest_clock_step(qts, 20 * SCALE_MS);
    g_assert_true(vic_line_raw(qts, AUDIO_IRQ));

    /* applecdma's stop: flush with the status (done bit included) or'd in, poll, then abort */
    ctrl = qtest_readl(qts, CDMA_CH(AUDIO_CH));
    qtest_writel(qts, CDMA_CH(AUDIO_CH), ctrl | CDMA_CTRL_FLUSH);
    ctrl = qtest_readl(qts, CDMA_CH(AUDIO_CH));
    g_assert_cmphex(ctrl & CDMA_STATUS_FLUSHED, ==, CDMA_STATUS_FLUSHED);
    qtest_writel(qts, CDMA_CH(AUDIO_CH), ctrl | CDMA_CTRL_ABORT);
    g_assert_cmphex(qtest_readl(qts, CDMA_CH(AUDIO_CH)) & CDMA_STATUS_RUNNING, ==, 0);

    /* the chain register names the entry in progress and the address lies inside it */
    g_assert_cmphex(qtest_readl(qts, CDMA_CH(AUDIO_CH) + 0x14), ==, e1);
    mar = qtest_readl(qts, CDMA_CH(AUDIO_CH) + 0x10);
    g_assert_cmphex(mar, >, AUDIO_BUF + 0x10000);
    g_assert_cmphex(mar, <, AUDIO_BUF + 0x10000 + I2S_FIFO_BYTES);
    qtest_quit(qts);
}

/*
 * recording: applecdma pulls 16 bit stereo out of the i2s0 receive fifo on channel 27. without an
 * audiodev the fifo fills with silence at 44.1 khz x 4 bytes of virtual time, so the clock paces it
 */
#define I2S_RXCOM           0x34
#define I2S_RXDATA          0x38
#define MIC_CH              27
#define MIC_IRQ             (0x30 + MIC_CH)
/* the transmit settings without the to-peripheral direction bit */
#define MIC_SETTINGS        (AUDIO_SETTINGS & ~0x2u)
#define MIC_RING            0x41200000u
#define MIC_BUF             0x41300000u
#define MIC_FILL            0xa5a5a5a5u

static void mic_start_channel(QTestState *qts, uint32_t len)
{
    const uint32_t e0 = MIC_RING, e1 = MIC_RING + 32;

    for (uint32_t off = 0; off < len; off += 4) {
        qtest_writel(qts, MIC_BUF + off, MIC_FILL);
    }
    audio_entry(qts, e0, e1, 0x303, MIC_BUF, len);
    audio_entry(qts, e1, 0, 0, 0, 0);
    qtest_writel(qts, CDMA_CH(MIC_CH) + 0x04, MIC_SETTINGS);
    qtest_writel(qts, CDMA_CH(MIC_CH) + 0x08, I2S_BASE(0) + I2S_RXDATA);
    qtest_writel(qts, CDMA_CH(MIC_CH) + 0x14, e0);
    qtest_writel(qts, CDMA_CH(MIC_CH), 0x19);
}

static void test_i2s_cdma_paced_capture(void)
{
    QTestState *qts = qtest_init(N90_ARGS);

    /* 50 ms of samples */
    mic_start_channel(qts, 8820);

    /* nothing arrives before the guest starts receive */
    qtest_clock_step(qts, 100 * SCALE_MS);
    g_assert_cmphex(qtest_readl(qts, CDMA_CH(MIC_CH)) & CDMA_STATUS_RUNNING, ==,
                    CDMA_STATUS_RUNNING);
    g_assert_cmphex(qtest_readl(qts, MIC_BUF), ==, MIC_FILL);
    qtest_writel(qts, I2S_BASE(0) + I2S_RXCOM, 6);

    /* after 30 ms the start holds recorded silence but the command is not done */
    qtest_clock_step(qts, 30 * SCALE_MS);
    g_assert_cmphex(qtest_readl(qts, MIC_BUF), ==, 0);
    g_assert_cmphex(qtest_readl(qts, MIC_BUF + 8816), ==, MIC_FILL);
    g_assert_false(vic_line_raw(qts, MIC_IRQ));

    /* by 60 ms all 50 ms of samples arrived and the channel finished */
    qtest_clock_step(qts, 30 * SCALE_MS);
    g_assert_true(vic_line_raw(qts, MIC_IRQ));
    g_assert_cmphex(qtest_readl(qts, CDMA_CH(MIC_CH)) & CDMA_STATUS_RUNNING, ==, 0);
    g_assert_cmphex(qtest_readl(qts, MIC_BUF + 8816), ==, 0);
    qtest_quit(qts);
}

static void test_i2s_rx_stop_halts_capture(void)
{
    QTestState *qts = qtest_init(N90_ARGS);
    uint32_t mar;

    mic_start_channel(qts, 4 * I2S_FIFO_BYTES);
    /* enable alone (without the dma request bit) records nothing */
    qtest_writel(qts, I2S_BASE(0) + I2S_RXCOM, 2);
    qtest_clock_step(qts, 50 * SCALE_MS);
    g_assert_cmphex(qtest_readl(qts, MIC_BUF), ==, MIC_FILL);

    qtest_writel(qts, I2S_BASE(0) + I2S_RXCOM, 6);
    qtest_clock_step(qts, 20 * SCALE_MS);
    qtest_writel(qts, I2S_BASE(0) + I2S_RXCOM, 0);
    mar = qtest_readl(qts, CDMA_CH(MIC_CH) + 0x10);
    g_assert_cmphex(mar, >, MIC_BUF);

    /* once stopped no more samples arrive; the channel waits for the driver's abort */
    qtest_clock_step(qts, 50 * SCALE_MS);
    g_assert_cmphex(qtest_readl(qts, CDMA_CH(MIC_CH) + 0x10), ==, mar);
    g_assert_false(vic_line_raw(qts, MIC_IRQ));
    g_assert_cmphex(qtest_readl(qts, CDMA_CH(MIC_CH)) & CDMA_STATUS_RUNNING, ==,
                    CDMA_STATUS_RUNNING);
    qtest_quit(qts);
}

static void test_i2s_tx_and_rx_together(void)
{
    QTestState *qts = qtest_init(N90_ARGS);
    const uint32_t e0 = AUDIO_RING, e1 = AUDIO_RING + 32;

    /* 16 kb of playback (~93 ms) and 4 kb of recording (~23 ms) on one interface */
    audio_entry(qts, e0, e1, 0x303, AUDIO_BUF, 16384);
    audio_entry(qts, e1, 0, 0, 0, 0);
    qtest_writel(qts, CDMA_CH(AUDIO_CH) + 0x04, AUDIO_SETTINGS);
    qtest_writel(qts, CDMA_CH(AUDIO_CH) + 0x08, I2S_BASE(0) + I2S_TXDATA);
    qtest_writel(qts, CDMA_CH(AUDIO_CH) + 0x14, e0);
    qtest_writel(qts, CDMA_CH(AUDIO_CH), 0x19);
    mic_start_channel(qts, 4096);
    qtest_writel(qts, I2S_BASE(0) + I2S_TXCOM, 6);
    qtest_writel(qts, I2S_BASE(0) + I2S_RXCOM, 6);

    /* the fifos are separate: recording ends on its own clock while playback still runs */
    qtest_clock_step(qts, 40 * SCALE_MS);
    g_assert_true(vic_line_raw(qts, MIC_IRQ));
    g_assert_false(vic_line_raw(qts, AUDIO_IRQ));
    g_assert_cmphex(qtest_readl(qts, MIC_BUF), ==, 0);
    qtest_clock_step(qts, 80 * SCALE_MS);
    g_assert_true(vic_line_raw(qts, AUDIO_IRQ));
    g_assert_cmphex(qtest_readl(qts, CDMA_CH(AUDIO_CH)) & CDMA_STATUS_RUNNING, ==, 0);
    qtest_quit(qts);
}

/*
 * applecdma points the transmit and receive channels at the same ring pages: iokit clips output
 * ahead of the transmit position and the received words land behind it. if receive ever got ahead
 * of transmit, the speaker would play the fresh microphone samples back
 */
static void test_i2s_rx_trails_tx_on_shared_ring(void)
{
    QTestState *qts = qtest_init(N90_ARGS);
    const uint32_t len = 4 * I2S_FIFO_BYTES;
    const uint32_t t0 = AUDIO_RING, t1 = AUDIO_RING + 32;
    const uint32_t r0 = MIC_RING, r1 = MIC_RING + 32;

    audio_entry(qts, t0, t1, 0x303, AUDIO_BUF, len);
    audio_entry(qts, t1, 0, 0, 0, 0);
    audio_entry(qts, r0, r1, 0x303, AUDIO_BUF, len);
    audio_entry(qts, r1, 0, 0, 0, 0);
    qtest_writel(qts, CDMA_CH(AUDIO_CH) + 0x04, AUDIO_SETTINGS);
    qtest_writel(qts, CDMA_CH(AUDIO_CH) + 0x08, I2S_BASE(0) + I2S_TXDATA);
    qtest_writel(qts, CDMA_CH(AUDIO_CH) + 0x14, t0);
    qtest_writel(qts, CDMA_CH(MIC_CH) + 0x04, MIC_SETTINGS);
    qtest_writel(qts, CDMA_CH(MIC_CH) + 0x08, I2S_BASE(0) + I2S_RXDATA);
    qtest_writel(qts, CDMA_CH(MIC_CH) + 0x14, r0);
    /* receive is enabled first, the order most likely to let it run ahead */
    qtest_writel(qts, I2S_BASE(0) + I2S_RXCOM, 6);
    qtest_writel(qts, CDMA_CH(MIC_CH), 0x19);
    qtest_writel(qts, CDMA_CH(AUDIO_CH), 0x19);
    qtest_writel(qts, I2S_BASE(0) + I2S_TXCOM, 6);

    for (unsigned i = 0; i < 18; i++) {
        uint32_t tx = qtest_readl(qts, CDMA_CH(AUDIO_CH) + 0x10);
        uint32_t rx = qtest_readl(qts, CDMA_CH(MIC_CH) + 0x10);

        if (qtest_readl(qts, CDMA_CH(AUDIO_CH)) & CDMA_STATUS_RUNNING) {
            g_assert_cmphex(rx, <=, tx);
        }
        qtest_clock_step(qts, 10 * SCALE_MS);
    }
    /* both finished: receive got exactly as many words as transmit sent */
    g_assert_true(vic_line_raw(qts, AUDIO_IRQ));
    g_assert_true(vic_line_raw(qts, MIC_IRQ));
    qtest_quit(qts);
}

static void test_i2c_audio_parts_only_on_bus0(void)
{
    QTestState *qts = qtest_init(N90_ARGS);
    uint8_t got;

    for (unsigned n = 1; n < 3; n++) {
        i2c_read_data(qts, n, MIKEY_ADDR, 0x0c, &got, 1);
        g_assert_cmphex(i2c_status(qts, n) & I2C_STATUS_NAK, ==, I2C_STATUS_NAK);
        qtest_writeb(qts, I2C_BASE(n) + I2C_STATUS, 0xff);
        i2c_read_data(qts, n, CODEC_ADDR, 0x05, &got, 1);
        g_assert_cmphex(i2c_status(qts, n) & I2C_STATUS_NAK, ==, I2C_STATUS_NAK);
        qtest_writeb(qts, I2C_BASE(n) + I2C_STATUS, 0xff);
    }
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

/*
 * program window a over a framebuffer written into dram and read the pixels back through the
 * console with screendump: this is the path the boot logo takes to the host window
 */
#define DP_WIN_A            0x4000
#define DP_WIN_CTRL         0x40
#define DP_WIN_ADDR         0x44
#define DP_WIN_STRIDE       0x48
#define DP_WIN_START        0x50
#define DP_WIN_END          0x60
#define DP_LAYER_ENABLE     0x1038
#define DP_LAYER_A          0x100
#define DP_PPM_HEADER       "P6\n640 960\n255\n"
#define DP_FB_ADDR          0x5f000000ULL

static void dp_dump(QTestState *qts, uint8_t **ppm, gsize *len)
{
    g_autofree char *path = NULL;
    g_autoptr(GError) err = NULL;
    int fd = g_file_open_tmp("n90-screendump-XXXXXX", &path, &err);

    g_assert_no_error(err);
    close(fd);
    g_free(qtest_hmp(qts, "screendump %s", path));
    g_assert_true(g_file_get_contents(path, (gchar **)ppm, len, &err));
    unlink(path);
    g_assert_cmpuint(*len, ==, strlen(DP_PPM_HEADER) + 640 * 960 * 3);
    g_assert_cmpint(memcmp(*ppm, DP_PPM_HEADER, strlen(DP_PPM_HEADER)), ==, 0);
}

static void test_displaypipe_scanout(void)
{
    /* xrgb8888 little endian is b, g, r, x in memory */
    static const uint8_t px[] = { 0x10, 0x20, 0x30, 0x00, 0xa0, 0xb0, 0xc0, 0x00 };
    QTestState *qts = qtest_init(N90_ARGS);
    g_autofree uint8_t *ppm = NULL;
    uint8_t *rgb;
    gsize len;

    dp_dump(qts, &ppm, &len);
    rgb = ppm + strlen(DP_PPM_HEADER);
    for (unsigned i = 0; i < 640 * 960 * 3; i++) {
        g_assert_cmpuint(rgb[i], ==, 0);
    }
    g_free(ppm);
    ppm = NULL;

    qtest_memwrite(qts, DP_FB_ADDR, px, sizeof(px));
    qtest_writel(qts, DISPLAYPIPE_BASE + DP_WIN_A + DP_WIN_ADDR, DP_FB_ADDR);
    qtest_writel(qts, DISPLAYPIPE_BASE + DP_WIN_A + DP_WIN_STRIDE, 640 * 4);
    qtest_writel(qts, DISPLAYPIPE_BASE + DP_WIN_A + DP_WIN_END, (2u << 16) | 1);
    qtest_writel(qts, DISPLAYPIPE_BASE + DP_WIN_A + DP_WIN_CTRL, 1);
    /* an enabled window stays off the panel until its layer is enabled too */
    dp_dump(qts, &ppm, &len);
    g_assert_cmphex(ppm[strlen(DP_PPM_HEADER)], ==, 0);
    g_free(ppm);
    ppm = NULL;
    qtest_writel(qts, DISPLAYPIPE_BASE + DP_LAYER_ENABLE, DP_LAYER_A);
    dp_dump(qts, &ppm, &len);
    rgb = ppm + strlen(DP_PPM_HEADER);
    g_assert_cmphex(rgb[0], ==, 0x30);
    g_assert_cmphex(rgb[1], ==, 0x20);
    g_assert_cmphex(rgb[2], ==, 0x10);
    g_assert_cmphex(rgb[3], ==, 0xc0);
    g_assert_cmphex(rgb[4], ==, 0xb0);
    g_assert_cmphex(rgb[5], ==, 0xa0);
    /* outside the window size the panel stays black, as does the second row */
    g_assert_cmphex(rgb[6], ==, 0);
    g_assert_cmphex(rgb[640 * 3], ==, 0);
    g_free(ppm);
    ppm = NULL;

    /* the corners are start and end, not origin and size: start (1, 1) to end (3, 2) puts the same two
     * pixels one row down and one column right */
    qtest_writel(qts, DISPLAYPIPE_BASE + DP_WIN_A + DP_WIN_START, (1u << 16) | 1);
    qtest_writel(qts, DISPLAYPIPE_BASE + DP_WIN_A + DP_WIN_END, (3u << 16) | 2);
    dp_dump(qts, &ppm, &len);
    rgb = ppm + strlen(DP_PPM_HEADER);
    g_assert_cmphex(rgb[0], ==, 0);
    g_assert_cmphex(rgb[(640 + 1) * 3], ==, 0x30);
    g_assert_cmphex(rgb[(640 + 2) * 3], ==, 0xc0);
    g_assert_cmphex(rgb[(640 + 3) * 3], ==, 0);
    g_free(ppm);
    ppm = NULL;

    /* an end corner before the start is an empty window */
    qtest_writel(qts, DISPLAYPIPE_BASE + DP_WIN_A + DP_WIN_END, (1u << 16) | 2);
    dp_dump(qts, &ppm, &len);
    g_assert_cmphex(ppm[strlen(DP_PPM_HEADER) + (640 + 1) * 3], ==, 0);
    g_free(ppm);
    ppm = NULL;

    /* only the layer bit switches a window off; control bit 0 selects the linear layout */
    qtest_writel(qts, DISPLAYPIPE_BASE + DP_WIN_A + DP_WIN_END, (3u << 16) | 2);
    qtest_writel(qts, DISPLAYPIPE_BASE + DP_LAYER_ENABLE, 0);
    dp_dump(qts, &ppm, &len);
    g_assert_cmphex(ppm[strlen(DP_PPM_HEADER) + (640 + 1) * 3], ==, 0);
    qtest_quit(qts);
}

/*
 * a window with control bit 0 clear reads a tiled surface, as the gpu renders it: 4 kb tiles of 16 rows
 * of 256 bytes, and the stride register holds the pitch of a 16 row band (bytes per row << 4)
 */
static void test_displaypipe_tiled(void)
{
    static const uint8_t a[] = { 0x01, 0x02, 0x03, 0x00 };
    static const uint8_t b[] = { 0x11, 0x12, 0x13, 0x00 };
    static const uint8_t c[] = { 0x21, 0x22, 0x23, 0x00 };
    static const uint8_t d[] = { 0x31, 0x32, 0x33, 0x00 };
    const uint32_t band = 640 * 4 * 16;
    QTestState *qts = qtest_init(N90_ARGS);
    g_autofree uint8_t *ppm = NULL;
    uint8_t *rgb;
    gsize len;

    /* (0, 0) starts tile 0; (0, 1) is the next 256 byte row of that tile; (64, 0) starts tile 1;
     * (0, 16) starts the second band */
    qtest_memwrite(qts, DP_FB_ADDR, a, sizeof(a));
    qtest_memwrite(qts, DP_FB_ADDR + 256, b, sizeof(b));
    qtest_memwrite(qts, DP_FB_ADDR + 4096, c, sizeof(c));
    qtest_memwrite(qts, DP_FB_ADDR + band, d, sizeof(d));
    qtest_writel(qts, DISPLAYPIPE_BASE + DP_WIN_A + DP_WIN_ADDR, DP_FB_ADDR);
    qtest_writel(qts, DISPLAYPIPE_BASE + DP_WIN_A + DP_WIN_STRIDE, band | 2);
    qtest_writel(qts, DISPLAYPIPE_BASE + DP_WIN_A + DP_WIN_END, (640u << 16) | 960);
    qtest_writel(qts, DISPLAYPIPE_BASE + DP_WIN_A + DP_WIN_CTRL, 0);
    qtest_writel(qts, DISPLAYPIPE_BASE + DP_LAYER_ENABLE, DP_LAYER_A);
    dp_dump(qts, &ppm, &len);
    rgb = ppm + strlen(DP_PPM_HEADER);
    g_assert_cmphex(rgb[0], ==, 0x03);
    g_assert_cmphex(rgb[640 * 3], ==, 0x13);
    g_assert_cmphex(rgb[64 * 3], ==, 0x23);
    g_assert_cmphex(rgb[16 * 640 * 3], ==, 0x33);
    /* read linearly, (0, 1) would be 2560 bytes in, which is empty */
    g_free(ppm);
    ppm = NULL;
    qtest_writel(qts, DISPLAYPIPE_BASE + DP_WIN_A + DP_WIN_STRIDE, 640 * 4);
    qtest_writel(qts, DISPLAYPIPE_BASE + DP_WIN_A + DP_WIN_CTRL, 1);
    dp_dump(qts, &ppm, &len);
    rgb = ppm + strlen(DP_PPM_HEADER);
    g_assert_cmphex(rgb[0], ==, 0x03);
    g_assert_cmphex(rgb[640 * 3], ==, 0);
    g_assert_cmphex(rgb[64 * 3], ==, 0x13);
    qtest_quit(qts);
}

/* the pipe latches a vertical blank bit at 60 hz that the guest acknowledges by writing it back */
#define DP_INT_STATUS  0x102c

static void test_displaypipe_vblank(void)
{
    QTestState *qts = qtest_init(N90_ARGS);

    g_assert_cmphex(qtest_readl(qts, DISPLAYPIPE_BASE + DP_INT_STATUS), ==, 0);
    qtest_clock_step(qts, 2 * NANOSECONDS_PER_SECOND);
    g_assert_cmphex(qtest_readl(qts, DISPLAYPIPE_BASE + DP_INT_STATUS), ==, 1);
    /* writing a zero acknowledges nothing, writing the bit clears it until the next frame */
    qtest_writel(qts, DISPLAYPIPE_BASE + DP_INT_STATUS, 0);
    g_assert_cmphex(qtest_readl(qts, DISPLAYPIPE_BASE + DP_INT_STATUS), ==, 1);
    qtest_writel(qts, DISPLAYPIPE_BASE + DP_INT_STATUS, 1);
    g_assert_cmphex(qtest_readl(qts, DISPLAYPIPE_BASE + DP_INT_STATUS), ==, 0);
    qtest_clock_step(qts, 20 * SCALE_MS);
    g_assert_cmphex(qtest_readl(qts, DISPLAYPIPE_BASE + DP_INT_STATUS), ==, 1);
    qtest_quit(qts);
}

/* a committed command fifo packet executes on the next blank: the token shows up and status bit 8 is set */
#define DP_FIFO_COMMIT  0x1034
#define DP_FIFO_DATA    0x103c
#define DP_FIFO_TOKEN   0x1048

static void test_displaypipe_fifo(void)
{
    QTestState *qts = qtest_init(N90_ARGS);

    /* header: magic, two words, token 0x0009; the words are not parsed as headers even if they look like one */
    qtest_writel(qts, DISPLAYPIPE_BASE + DP_FIFO_DATA, 0xa0020009);
    qtest_writel(qts, DISPLAYPIPE_BASE + DP_FIFO_DATA, 0x00012044);
    qtest_writel(qts, DISPLAYPIPE_BASE + DP_FIFO_DATA, 0xa1234567);
    g_assert_cmphex(qtest_readl(qts, DISPLAYPIPE_BASE + DP_FIFO_TOKEN), ==, 0);
    qtest_clock_step(qts, 2 * NANOSECONDS_PER_SECOND);
    /* without a commit nothing completes and only the blank bit is set */
    g_assert_cmphex(qtest_readl(qts, DISPLAYPIPE_BASE + DP_INT_STATUS), ==, 1);
    g_assert_cmphex(qtest_readl(qts, DISPLAYPIPE_BASE + DP_FIFO_TOKEN), ==, 0);
    qtest_writel(qts, DISPLAYPIPE_BASE + DP_INT_STATUS, 1);

    qtest_writel(qts, DISPLAYPIPE_BASE + DP_FIFO_COMMIT, 8);
    g_assert_cmphex(qtest_readl(qts, DISPLAYPIPE_BASE + DP_FIFO_TOKEN), ==, 0);
    qtest_clock_step(qts, 20 * SCALE_MS);
    g_assert_cmphex(qtest_readl(qts, DISPLAYPIPE_BASE + DP_INT_STATUS), ==, 0x101);
    g_assert_cmphex(qtest_readl(qts, DISPLAYPIPE_BASE + DP_FIFO_TOKEN), ==, 9);
    /* acknowledging the blank bit leaves the completion bit until it is acknowledged itself */
    qtest_writel(qts, DISPLAYPIPE_BASE + DP_INT_STATUS, 1);
    g_assert_cmphex(qtest_readl(qts, DISPLAYPIPE_BASE + DP_INT_STATUS), ==, 0x100);
    qtest_writel(qts, DISPLAYPIPE_BASE + DP_INT_STATUS, 0x100);
    g_assert_cmphex(qtest_readl(qts, DISPLAYPIPE_BASE + DP_INT_STATUS), ==, 0);
    qtest_quit(qts);
}

/*
 * a swap that finishes while the blank is masked raises nothing and keeps its completion bit, and unmasking the
 * blank then delivers it. ios starts its first swap after a boot this way
 */
#define DP_INT_MASK     0x1028
#define DP_IRQ          42
#define DP_CLCD_IRQ     41

static void test_displaypipe_masked_blank_waits(void)
{
    QTestState *qts = qtest_init(N90_ARGS);

    qtest_writel(qts, DISPLAYPIPE_BASE + DP_FIFO_DATA, 0xa0020009);
    qtest_writel(qts, DISPLAYPIPE_BASE + DP_FIFO_DATA, 0x00012044);
    qtest_writel(qts, DISPLAYPIPE_BASE + DP_FIFO_DATA, 0);
    qtest_writel(qts, DISPLAYPIPE_BASE + DP_FIFO_COMMIT, 8);
    qtest_clock_step(qts, 2 * NANOSECONDS_PER_SECOND);
    g_assert_cmphex(qtest_readl(qts, DISPLAYPIPE_BASE + DP_INT_STATUS), ==, 0x101);
    g_assert_false(vic_line_raw(qts, DP_IRQ));
    g_assert_false(vic_line_raw(qts, DP_CLCD_IRQ));

    qtest_writel(qts, DISPLAYPIPE_BASE + DP_INT_MASK, 1);
    g_assert_true(vic_line_raw(qts, DP_IRQ));
    g_assert_true(vic_line_raw(qts, DP_CLCD_IRQ));
    g_assert_cmphex(qtest_readl(qts, DISPLAYPIPE_BASE + DP_INT_STATUS), ==, 0x101);

    /* the completion bit is not in the mask, so it does not hold the line once the blank is acknowledged */
    qtest_writel(qts, DISPLAYPIPE_BASE + DP_INT_STATUS, 1);
    g_assert_false(vic_line_raw(qts, DP_IRQ));
    g_assert_cmphex(qtest_readl(qts, DISPLAYPIPE_BASE + DP_INT_STATUS), ==, 0x100);

    qtest_clock_step(qts, 20 * SCALE_MS);
    g_assert_true(vic_line_raw(qts, DP_IRQ));
    qtest_writel(qts, DISPLAYPIPE_BASE + DP_INT_MASK, 0);
    g_assert_false(vic_line_raw(qts, DP_IRQ));
    qtest_quit(qts);
}

static void dp_fifo_send(QTestState *qts, uint16_t token, const uint32_t *words, unsigned n)
{
    qtest_writel(qts, DISPLAYPIPE_BASE + DP_FIFO_DATA, 0xa0000000u | (n << 16) | token);
    for (unsigned i = 0; i < n; i++) {
        qtest_writel(qts, DISPLAYPIPE_BASE + DP_FIFO_DATA, words[i]);
    }
}

static void dp_fifo_commit(QTestState *qts)
{
    qtest_writel(qts, DISPLAYPIPE_BASE + DP_FIFO_COMMIT, 8);
    qtest_clock_step(qts, 20 * SCALE_MS);
}

/* the address and value pairs of a committed packet land in the window registers at the blank */
static void test_displaypipe_fifo_applies_window(void)
{
    static const uint8_t px[] = { 0x10, 0x20, 0x30, 0x00 };
    const uint32_t swap[] = {
        0x00010000 | (DP_WIN_A + DP_WIN_ADDR), DP_FB_ADDR,
        0x00010000 | (DP_WIN_A + DP_WIN_STRIDE), 640 * 4,
        0x00010000 | (DP_WIN_A + DP_WIN_END), (1u << 16) | 1,
        0x00010000 | DP_LAYER_ENABLE, DP_LAYER_A,
    };
    QTestState *qts = qtest_init(N90_ARGS);
    g_autofree uint8_t *ppm = NULL;
    gsize len;

    qtest_memwrite(qts, DP_FB_ADDR, px, sizeof(px));
    qtest_writel(qts, DISPLAYPIPE_BASE + DP_WIN_A + DP_WIN_CTRL, 1);
    dp_fifo_send(qts, 7, swap, G_N_ELEMENTS(swap));
    /* uploaded but not committed: nothing moves */
    qtest_clock_step(qts, 2 * NANOSECONDS_PER_SECOND);
    g_assert_cmphex(qtest_readl(qts, DISPLAYPIPE_BASE + DP_WIN_A + DP_WIN_ADDR), ==, 0);
    dp_fifo_commit(qts);
    g_assert_cmphex(qtest_readl(qts, DISPLAYPIPE_BASE + DP_FIFO_TOKEN), ==, 7);
    g_assert_cmphex(qtest_readl(qts, DISPLAYPIPE_BASE + DP_WIN_A + DP_WIN_ADDR), ==, DP_FB_ADDR);
    dp_dump(qts, &ppm, &len);
    g_assert_cmphex(ppm[strlen(DP_PPM_HEADER)], ==, 0x30);
    g_free(ppm);
    ppm = NULL;

    /* a later swap that turns the layer off blanks the window instead of keeping the old frame */
    const uint32_t blank[] = { 0x00010000 | DP_LAYER_ENABLE, 0 };
    dp_fifo_send(qts, 8, blank, G_N_ELEMENTS(blank));
    dp_fifo_commit(qts);
    dp_dump(qts, &ppm, &len);
    g_assert_cmphex(ppm[strlen(DP_PPM_HEADER)], ==, 0);
    qtest_quit(qts);
}

/* the display off packet has bit 29 of the header clear; it is still a packet and still applies */
static void test_displaypipe_fifo_plain_header(void)
{
    QTestState *qts = qtest_init(N90_ARGS);

    qtest_writel(qts, DISPLAYPIPE_BASE + DP_LAYER_ENABLE, DP_LAYER_A);
    qtest_writel(qts, DISPLAYPIPE_BASE + DP_FIFO_DATA, 0x80020009);
    qtest_writel(qts, DISPLAYPIPE_BASE + DP_FIFO_DATA, 0x00010000 | DP_LAYER_ENABLE);
    qtest_writel(qts, DISPLAYPIPE_BASE + DP_FIFO_DATA, 0);
    qtest_clock_step(qts, 2 * NANOSECONDS_PER_SECOND);
    dp_fifo_commit(qts);
    g_assert_cmphex(qtest_readl(qts, DISPLAYPIPE_BASE + DP_FIFO_TOKEN), ==, 9);
    g_assert_cmphex(qtest_readl(qts, DISPLAYPIPE_BASE + DP_LAYER_ENABLE), ==, 0);
    /* a word without bit 31 outside a packet is still not a header */
    qtest_writel(qts, DISPLAYPIPE_BASE + DP_FIFO_DATA, 0x00020005);
    qtest_writel(qts, DISPLAYPIPE_BASE + DP_FIFO_DATA, 0x80000006);
    dp_fifo_commit(qts);
    g_assert_cmphex(qtest_readl(qts, DISPLAYPIPE_BASE + DP_FIFO_TOKEN), ==, 6);
    qtest_quit(qts);
}

/* a malformed packet is dropped whole, completes its swap and does not desynchronise the next header */
/*
 * during video the driver sends 546 word packets (273 register writes); one that size must land whole,
 * since a dropped packet loses the window update with it
 */
static void test_displaypipe_fifo_large_packet(void)
{
    uint32_t words[546];
    QTestState *qts = qtest_init(N90_ARGS);

    for (unsigned i = 0; i < G_N_ELEMENTS(words) / 2; i++) {
        /* fill registers of the video block, then the window stride last */
        words[2 * i] = 0x00010000 | (0x3100 + 4 * i);
        words[2 * i + 1] = 0x1000 + i;
    }
    words[G_N_ELEMENTS(words) - 2] = 0x00010000 | (DP_WIN_A + DP_WIN_STRIDE);
    words[G_N_ELEMENTS(words) - 1] = 0x2800;
    qtest_clock_step(qts, 2 * NANOSECONDS_PER_SECOND);
    dp_fifo_send(qts, 7, words, G_N_ELEMENTS(words));
    dp_fifo_commit(qts);
    g_assert_cmphex(qtest_readl(qts, DISPLAYPIPE_BASE + DP_FIFO_TOKEN), ==, 7);
    g_assert_cmphex(qtest_readl(qts, DISPLAYPIPE_BASE + 0x3100), ==, 0x1000);
    g_assert_cmphex(qtest_readl(qts, DISPLAYPIPE_BASE + 0x3100 + 4 * 271), ==, 0x1000 + 271);
    g_assert_cmphex(qtest_readl(qts, DISPLAYPIPE_BASE + DP_WIN_A + DP_WIN_STRIDE), ==, 0x2800);
    qtest_quit(qts);
}

static void test_displaypipe_fifo_bad_packets(void)
{
    const uint32_t odd[] = { 0x00010000 | (DP_WIN_A + DP_WIN_ADDR), 0x1234, 0x00010000 };
    const uint32_t wrong_op[] = { 0x00020000 | (DP_WIN_A + DP_WIN_ADDR), 0x5678 };
    const uint32_t out_of_range[] = { 0x0001fffc, 0x9abc };
    const uint32_t good[] = { 0x00010000 | (DP_WIN_A + DP_WIN_STRIDE), 0x1400 };
    QTestState *qts = qtest_init(N90_ARGS);

    /* the blank pulse starts a second after realize */
    qtest_clock_step(qts, 2 * NANOSECONDS_PER_SECOND);
    dp_fifo_send(qts, 1, odd, G_N_ELEMENTS(odd));
    dp_fifo_commit(qts);
    g_assert_cmphex(qtest_readl(qts, DISPLAYPIPE_BASE + DP_FIFO_TOKEN), ==, 1);
    g_assert_cmphex(qtest_readl(qts, DISPLAYPIPE_BASE + DP_WIN_A + DP_WIN_ADDR), ==, 0);

    dp_fifo_send(qts, 2, wrong_op, G_N_ELEMENTS(wrong_op));
    dp_fifo_send(qts, 3, out_of_range, G_N_ELEMENTS(out_of_range));
    dp_fifo_send(qts, 4, good, G_N_ELEMENTS(good));
    dp_fifo_commit(qts);
    g_assert_cmphex(qtest_readl(qts, DISPLAYPIPE_BASE + DP_FIFO_TOKEN), ==, 4);
    g_assert_cmphex(qtest_readl(qts, DISPLAYPIPE_BASE + DP_WIN_A + DP_WIN_ADDR), ==, 0);
    g_assert_cmphex(qtest_readl(qts, DISPLAYPIPE_BASE + DP_WIN_A + DP_WIN_STRIDE), ==, 0x1400);
    qtest_quit(qts);
}

/* ---------------------------------------------------------------- dart */

/*
 * dart2 translates the clcd stream: the driver installs a first level entry through the command
 * register, the second level table lives in dram, and the scanout reads through it
 */
#define DART2_BASE          0x89d00000ULL
#define DART_CMD            0x00
#define DART_CMD_DATA       0x08
#define DART_ENABLE         0x0c
#define DART_L2_TABLE       0x5e000000ULL

static void dart_set_l1(QTestState *qts, uint32_t dva, unsigned sid, uint32_t entry)
{
    qtest_writel(qts, DART2_BASE + DART_CMD_DATA, entry);
    qtest_writel(qts, DART2_BASE + DART_CMD, (dva & 0xffc00000) | (sid << 8) | 5);
}

static void dp_show_window_a(QTestState *qts, uint32_t addr)
{
    qtest_writel(qts, DISPLAYPIPE_BASE + DP_WIN_A + DP_WIN_ADDR, addr);
    qtest_writel(qts, DISPLAYPIPE_BASE + DP_WIN_A + DP_WIN_STRIDE, 640 * 4);
    qtest_writel(qts, DISPLAYPIPE_BASE + DP_WIN_A + DP_WIN_END, (2u << 16) | 1);
    qtest_writel(qts, DISPLAYPIPE_BASE + DP_WIN_A + DP_WIN_CTRL, 1);
    qtest_writel(qts, DISPLAYPIPE_BASE + DP_LAYER_ENABLE, DP_LAYER_A);
}

static uint8_t dp_first_red(QTestState *qts)
{
    g_autofree uint8_t *ppm = NULL;
    gsize len;

    dp_dump(qts, &ppm, &len);
    return ppm[strlen(DP_PPM_HEADER)];
}

static void test_dart_scanout_translates(void)
{
    /* the window's two pixels straddle a page boundary of the device space */
    static const uint8_t lo[] = { 0x10, 0x20, 0x30, 0x00 };
    static const uint8_t hi[] = { 0xa0, 0xb0, 0xc0, 0x00 };
    const uint32_t dva = 0x00401ffc;
    QTestState *qts = qtest_init(N90_ARGS);
    g_autofree uint8_t *ppm = NULL;
    gsize len;

    /* the two device pages map to physical pages in the opposite order */
    qtest_memwrite(qts, DP_FB_ADDR + 0x1ffc, lo, sizeof(lo));
    qtest_memwrite(qts, DP_FB_ADDR, hi, sizeof(hi));
    qtest_writel(qts, DART_L2_TABLE + 1 * 4, DP_FB_ADDR + 0x1000);
    qtest_writel(qts, DART_L2_TABLE + 2 * 4, DP_FB_ADDR);
    dart_set_l1(qts, dva, 0, DART_L2_TABLE | 1);
    /* with translation still off the stream passes addresses through, as during the boot logo */
    dp_show_window_a(qts, dva);
    g_assert_cmphex(dp_first_red(qts), ==, 0);

    qtest_writel(qts, DART2_BASE + DART_ENABLE, 0x80);
    dp_dump(qts, &ppm, &len);
    g_assert_cmphex(ppm[strlen(DP_PPM_HEADER)], ==, 0x30);
    g_assert_cmphex(ppm[strlen(DP_PPM_HEADER) + 3], ==, 0xc0);
    /* commands complete at once, so the driver's busy poll reads an idle block */
    g_assert_cmphex(qtest_readl(qts, DART2_BASE + DART_CMD), ==, 0);
    qtest_quit(qts);
}

/* reads one of the display pipe's counters through qom */
static uint64_t dp_counter(QTestState *qts, const char *name)
{
    QDict *rsp = qtest_qmp(qts, "{ 'execute': 'qom-get', 'arguments': { 'path': %s, "
                           "'property': %s } }", SOC_PATH "/displaypipe", name);
    uint64_t v;

    g_assert(qdict_haskey(rsp, "return"));
    v = qdict_get_int(rsp, "return");
    qobject_unref(rsp);
    return v;
}

/*
 * with a display attached the pipe composes on every vertical blank, but only a frame that differs
 * reaches the display, and the refresh path (here a screendump) leaves composing to the blank
 */
static void test_displaypipe_vblank_presents_changes(void)
{
    static const uint8_t px[] = { 0x10, 0x20, 0x30, 0x00 };
    static const uint8_t px2[] = { 0x40, 0x50, 0x60, 0x00 };
    const int64_t frame = NANOSECONDS_PER_SECOND / 60 + 1;
    QTestState *qts = qtest_init(N90_ARGS " -vnc none");
    uint64_t presents, composes;

    qtest_memwrite(qts, DP_FB_ADDR, px, sizeof(px));
    dp_show_window_a(qts, DP_FB_ADDR);
    qtest_clock_step(qts, 2 * NANOSECONDS_PER_SECOND);
    presents = dp_counter(qts, "presents");
    composes = dp_counter(qts, "composes");
    g_assert_cmpuint(presents, >=, 1);
    g_assert_cmpuint(composes, >=, 1);

    /* unchanged frames are neither composed nor presented: the blank sees no write to the scanout */
    qtest_clock_step(qts, 5 * frame);
    g_assert_cmpuint(dp_counter(qts, "presents"), ==, presents);
    g_assert_cmpuint(dp_counter(qts, "composes"), ==, composes);
    g_assert_cmpuint(dp_counter(qts, "compose-skips"), >=, 5);

    /* a changed pixel is presented at the next blank, once */
    qtest_memwrite(qts, DP_FB_ADDR, px2, sizeof(px2));
    qtest_clock_step(qts, frame);
    g_assert_cmpuint(dp_counter(qts, "presents"), ==, presents + 1);
    qtest_clock_step(qts, 3 * frame);
    g_assert_cmpuint(dp_counter(qts, "presents"), ==, presents + 1);
    composes = dp_counter(qts, "composes");
    g_assert_cmphex(dp_first_red(qts), ==, 0x60);
    g_assert_cmpuint(dp_counter(qts, "composes"), ==, composes);
    qtest_quit(qts);
}

/*
 * a skipped blank still notices every way the picture can change: a write into the framebuffer, a
 * window register write, and the dart moving the scanout to other pages each compose at the next blank
 */
static void test_displaypipe_compose_skip_wakes(void)
{
    static const uint8_t px[] = { 0x10, 0x20, 0x30, 0x00 };
    static const uint8_t px2[] = { 0x40, 0x50, 0x60, 0x00 };
    static const uint8_t px3[] = { 0x70, 0x80, 0x90, 0x00 };
    const int64_t frame = NANOSECONDS_PER_SECOND / 60 + 1;
    const uint32_t dva = 0x00400000;
    QTestState *qts = qtest_init(N90_ARGS " -vnc none");
    uint64_t composes;

    /* the window reads device page 0, mapped to the framebuffer; page 1 maps elsewhere */
    qtest_memwrite(qts, DP_FB_ADDR, px, sizeof(px));
    qtest_memwrite(qts, DP_FB_ADDR + 0x10000, px3, sizeof(px3));
    qtest_writel(qts, DART_L2_TABLE + 0 * 4, DP_FB_ADDR);
    dart_set_l1(qts, dva, 0, DART_L2_TABLE | 1);
    qtest_writel(qts, DART2_BASE + DART_ENABLE, 0x80);
    dp_show_window_a(qts, dva);
    qtest_clock_step(qts, 2 * NANOSECONDS_PER_SECOND);
    composes = dp_counter(qts, "composes");
    qtest_clock_step(qts, 3 * frame);
    g_assert_cmpuint(dp_counter(qts, "composes"), ==, composes);

    /* a write into the scanout */
    qtest_memwrite(qts, DP_FB_ADDR, px2, sizeof(px2));
    qtest_clock_step(qts, frame);
    g_assert_cmpuint(dp_counter(qts, "composes"), ==, composes + 1);
    g_assert_cmphex(dp_first_red(qts), ==, 0x60);
    qtest_clock_step(qts, 3 * frame);
    g_assert_cmpuint(dp_counter(qts, "composes"), ==, composes + 1);

    /* a window register write, even one that leaves the picture alone */
    qtest_writel(qts, DISPLAYPIPE_BASE + DP_WIN_A + DP_WIN_STRIDE, 640 * 4);
    qtest_clock_step(qts, frame);
    g_assert_cmpuint(dp_counter(qts, "composes"), ==, composes + 2);

    /* the dart remaps the scanout page: same registers, other memory */
    qtest_writel(qts, DART_L2_TABLE + 0 * 4, DP_FB_ADDR + 0x10000);
    qtest_clock_step(qts, frame);
    g_assert_cmpuint(dp_counter(qts, "composes"), ==, composes + 3);
    g_assert_cmphex(dp_first_red(qts), ==, 0x90);
    qtest_quit(qts);
}

/* with vblank-present off the blank never composes; the refresh path does, as without a display */
static void test_displaypipe_vblank_present_off(void)
{
    static const uint8_t px[] = { 0x10, 0x20, 0x30, 0x00 };
    QTestState *qts = qtest_init(N90_ARGS " -vnc none -global s5l8930-displaypipe.vblank-present=off");
    uint64_t composes;

    qtest_memwrite(qts, DP_FB_ADDR, px, sizeof(px));
    dp_show_window_a(qts, DP_FB_ADDR);
    composes = dp_counter(qts, "composes");
    qtest_clock_step(qts, 2 * NANOSECONDS_PER_SECOND);
    g_assert_cmpuint(dp_counter(qts, "composes"), ==, composes);
    g_assert_cmphex(dp_first_red(qts), ==, 0x30);
    g_assert_cmpuint(dp_counter(qts, "composes"), ==, composes + 1);
    qtest_quit(qts);
}

/*
 * a tiled band is fetched in one read that the dart splits per page: two tiles of a band whose device
 * pages map to physical pages in the opposite order still land side by side, every row
 */
static void test_dart_tiled_band_translates(void)
{
    static const uint8_t a[] = { 0x01, 0x02, 0x03, 0x00 };
    static const uint8_t b[] = { 0x11, 0x12, 0x13, 0x00 };
    static const uint8_t c[] = { 0x21, 0x22, 0x23, 0x00 };
    const uint32_t dva = 0x00400000;
    QTestState *qts = qtest_init(N90_ARGS);
    g_autofree uint8_t *ppm = NULL;
    const uint8_t *rgb;
    gsize len;

    /* tile 0 (device page 0) lives at the second physical page, tile 1 at the first */
    qtest_memwrite(qts, DP_FB_ADDR + 0x1000, a, sizeof(a));
    qtest_memwrite(qts, DP_FB_ADDR, b, sizeof(b));
    qtest_memwrite(qts, DP_FB_ADDR + 0x1000 + 256, c, sizeof(c));
    qtest_writel(qts, DART_L2_TABLE + 0 * 4, DP_FB_ADDR + 0x1000);
    qtest_writel(qts, DART_L2_TABLE + 1 * 4, DP_FB_ADDR);
    dart_set_l1(qts, dva, 0, DART_L2_TABLE | 1);
    qtest_writel(qts, DART2_BASE + DART_ENABLE, 0x80);
    qtest_writel(qts, DISPLAYPIPE_BASE + DP_WIN_A + DP_WIN_ADDR, dva);
    qtest_writel(qts, DISPLAYPIPE_BASE + DP_WIN_A + DP_WIN_STRIDE, 2 * 4096 | 2);
    qtest_writel(qts, DISPLAYPIPE_BASE + DP_WIN_A + DP_WIN_END, (128u << 16) | 16);
    qtest_writel(qts, DISPLAYPIPE_BASE + DP_WIN_A + DP_WIN_CTRL, 0);
    qtest_writel(qts, DISPLAYPIPE_BASE + DP_LAYER_ENABLE, DP_LAYER_A);
    dp_dump(qts, &ppm, &len);
    rgb = ppm + strlen(DP_PPM_HEADER);
    /* pixel 0 of row 0 is tile 0, pixel 64 is tile 1, pixel 0 of row 1 the next row of tile 0 */
    g_assert_cmphex(rgb[0], ==, 0x03);
    g_assert_cmphex(rgb[64 * 3], ==, 0x13);
    g_assert_cmphex(rgb[640 * 3], ==, 0x23);
    qtest_quit(qts);
}

static void test_dart_unmapped_is_black(void)
{
    static const uint8_t px[] = { 0x10, 0x20, 0x30, 0x00 };
    QTestState *qts = qtest_init(N90_ARGS);

    qtest_memwrite(qts, DP_FB_ADDR, px, sizeof(px));
    qtest_writel(qts, DART_L2_TABLE, DP_FB_ADDR);
    qtest_writel(qts, DART2_BASE + DART_ENABLE, 0x80);
    /* no first level entry yet */
    dp_show_window_a(qts, 0);
    g_assert_cmphex(dp_first_red(qts), ==, 0);
    /* an entry for another stream does not map the clcd one */
    dart_set_l1(qts, 0, 1, DART_L2_TABLE | 1);
    g_assert_cmphex(dp_first_red(qts), ==, 0);
    /* an entry without its valid bit is ignored */
    dart_set_l1(qts, 0, 0, DART_L2_TABLE);
    g_assert_cmphex(dp_first_red(qts), ==, 0);
    dart_set_l1(qts, 0, 0, DART_L2_TABLE | 1);
    g_assert_cmphex(dp_first_red(qts), ==, 0x30);
    /* a zero second level word is an unmapped page */
    qtest_writel(qts, DART_L2_TABLE, 0);
    g_assert_cmphex(dp_first_red(qts), ==, 0);
    qtest_quit(qts);
}

/*
 * window b sits above window a and blends by its premultiplied alpha, as when coreanimation puts a
 * full screen game in window a and a ui overlay in window b; the lowest window stays opaque whatever
 * its alpha byte holds
 */
#define DP_WIN_B            0x5000
#define DP_LAYER_B          0x200
#define DP_FB_B_ADDR        0x5f010000ULL

static void test_displaypipe_window_blend(void)
{
    /* window a: two pixels with a zero alpha byte, which must still show (b, g, r, a in memory) */
    static const uint8_t under[] = { 0x10, 0x20, 0xc0, 0x00, 0x40, 0x80, 0xfe, 0x00, 0x40, 0x80, 0xfe, 0x00 };
    /* window b: clear, then half covered black, then opaque green */
    static const uint8_t over[] = { 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x80, 0x00, 0xff, 0x00, 0xff };
    QTestState *qts = qtest_init(N90_ARGS);
    g_autofree uint8_t *ppm = NULL;
    const uint8_t *rgb;
    gsize len;

    qtest_memwrite(qts, DP_FB_ADDR, under, sizeof(under));
    qtest_memwrite(qts, DP_FB_B_ADDR, over, sizeof(over));
    for (unsigned n = 0; n < 2; n++) {
        uint64_t win = DISPLAYPIPE_BASE + (n ? DP_WIN_B : DP_WIN_A);

        qtest_writel(qts, win + DP_WIN_ADDR, n ? DP_FB_B_ADDR : DP_FB_ADDR);
        qtest_writel(qts, win + DP_WIN_STRIDE, 640 * 4);
        qtest_writel(qts, win + DP_WIN_END, (3u << 16) | 1);
        qtest_writel(qts, win + DP_WIN_CTRL, 1);
    }
    /* window a alone is opaque */
    qtest_writel(qts, DISPLAYPIPE_BASE + DP_LAYER_ENABLE, DP_LAYER_A);
    dp_dump(qts, &ppm, &len);
    rgb = ppm + strlen(DP_PPM_HEADER);
    g_assert_cmphex(rgb[0], ==, 0xc0);
    g_assert_cmphex(rgb[3], ==, 0xfe);
    g_free(ppm);
    ppm = NULL;

    /* both: clear shows window a, half alpha darkens it to half, opaque replaces it */
    qtest_writel(qts, DISPLAYPIPE_BASE + DP_LAYER_ENABLE, DP_LAYER_A | DP_LAYER_B);
    dp_dump(qts, &ppm, &len);
    rgb = ppm + strlen(DP_PPM_HEADER);
    g_assert_cmphex(rgb[0], ==, 0xc0);
    g_assert_cmphex(rgb[1], ==, 0x20);
    g_assert_cmphex(rgb[2], ==, 0x10);
    g_assert_cmphex(rgb[3], ==, 0x7f);
    g_assert_cmphex(rgb[4], ==, 0x40);
    g_assert_cmphex(rgb[5], ==, 0x20);
    g_assert_cmphex(rgb[6], ==, 0x00);
    g_assert_cmphex(rgb[7], ==, 0xff);
    g_assert_cmphex(rgb[8], ==, 0x00);
    g_free(ppm);
    ppm = NULL;

    /* window b alone is the lowest, so opaque: its clear pixel is black, not see-through */
    qtest_writel(qts, DISPLAYPIPE_BASE + DP_LAYER_ENABLE, DP_LAYER_B);
    dp_dump(qts, &ppm, &len);
    rgb = ppm + strlen(DP_PPM_HEADER);
    g_assert_cmphex(rgb[0], ==, 0x00);
    g_assert_cmphex(rgb[7], ==, 0xff);
    qtest_quit(qts);
}

/* -------------------------------------------------------- video plane */

/*
 * the display pipe's yuv plane (0x3000 block) draws a two plane 4:2:0 picture under the windows, with
 * the guest's own offsets and matrix: the path upright video takes to the panel
 */
#define DP_VID_OFFSETS      0x3020
#define DP_VID_MATRIX       0x3024
#define DP_VID_CTRL         0x3070
#define DP_VID_LUMA         0x307c
#define DP_VID_CHROMA       0x3080
#define DP_VID_LUMA_PITCH   0x3088
#define DP_VID_CHROMA_PITCH 0x308c
#define DP_VID_SRC_SIZE     0x3094
#define DP_VID_DST_SIZE     0x309c
#define DP_VID_DST_CORNER   0x30a0
#define DP_VID_LUMA_ADDR    0x5f000000ULL
#define DP_VID_CHROMA_ADDR  0x5f001000ULL

static void test_displaypipe_video_plane(void)
{
    /* the bt.601 video range matrix the driver loads, rows r, g, b by columns y, cb, cr in 4.12 */
    static const uint32_t matrix[9] = { 0x12a1, 0, 0x1989, 0x12a1, 0xf9bc, 0xf2fe, 0x12a1, 0x2046, 0 };
    /* a 2x2 picture: white, black over grey, grey; neutral chroma */
    static const uint8_t luma[] = { 235, 16, 0, 0, 126, 126 };
    static const uint8_t chroma[] = { 128, 128 };
    QTestState *qts = qtest_init(N90_ARGS);
    g_autofree uint8_t *ppm = NULL;
    const uint8_t *rgb;
    gsize len;

    qtest_memwrite(qts, DP_VID_LUMA_ADDR, luma, 2);
    qtest_memwrite(qts, DP_VID_LUMA_ADDR + 0x40, luma + 4, 2);
    qtest_memwrite(qts, DP_VID_CHROMA_ADDR, chroma, sizeof(chroma));
    for (unsigned i = 0; i < 9; i++) {
        qtest_writel(qts, DISPLAYPIPE_BASE + DP_VID_MATRIX + 4 * i, matrix[i]);
    }
    qtest_writel(qts, DISPLAYPIPE_BASE + DP_VID_OFFSETS, 0xf0808000);
    qtest_writel(qts, DISPLAYPIPE_BASE + DP_VID_LUMA, DP_VID_LUMA_ADDR);
    qtest_writel(qts, DISPLAYPIPE_BASE + DP_VID_CHROMA, DP_VID_CHROMA_ADDR);
    /* the low six bits of the pitches are flags */
    qtest_writel(qts, DISPLAYPIPE_BASE + DP_VID_LUMA_PITCH, 0x40 | 2);
    qtest_writel(qts, DISPLAYPIPE_BASE + DP_VID_CHROMA_PITCH, 0x40);
    qtest_writel(qts, DISPLAYPIPE_BASE + DP_VID_SRC_SIZE, (2u << 16) | 2);
    qtest_writel(qts, DISPLAYPIPE_BASE + DP_VID_DST_SIZE, (2u << 16) | 2);
    qtest_writel(qts, DISPLAYPIPE_BASE + DP_VID_DST_CORNER, (1u << 16) | 1);
    /* everything programmed but the plane off: black panel */
    g_assert_cmphex(dp_first_red(qts), ==, 0);
    qtest_writel(qts, DISPLAYPIPE_BASE + DP_VID_CTRL, 0x101);
    dp_dump(qts, &ppm, &len);
    rgb = ppm + strlen(DP_PPM_HEADER);
    g_assert_cmphex(rgb[0], ==, 0);
    g_assert_cmphex(rgb[(640 + 1) * 3], ==, 0xff);
    g_assert_cmphex(rgb[(640 + 1) * 3 + 1], ==, 0xff);
    g_assert_cmphex(rgb[(640 + 1) * 3 + 2], ==, 0xff);
    g_assert_cmphex(rgb[(640 + 2) * 3], ==, 0);
    g_assert_cmphex(rgb[(2 * 640 + 1) * 3], ==, 0x80);
    g_assert_cmphex(rgb[(2 * 640 + 2) * 3 + 2], ==, 0x80);
    g_assert_cmphex(rgb[(640 + 3) * 3], ==, 0);
    qtest_quit(qts);
}

/* ------------------------------------------------------------ m2 scaler */

/*
 * the m2 scaler blits one surface into another through stream 2 of dart2, converting yuv to bgra
 * with the guest's matrix and scaling between the two sizes
 */
#define M2S_BASE            0x89300000ULL
#define M2S_CONTROL         0x04
#define M2S_ENABLE          0x08
#define M2S_INT_STATUS      0x0c
#define M2S_SRC_FORMAT      0x10
#define M2S_SRC_PLANE0      0x14
#define M2S_SRC_PLANE1      0x18
#define M2S_SRC_PITCH       0x1c
#define M2S_SRC_SIZE        0x24
#define M2S_DST_FORMAT      0x30
#define M2S_DST_PLANE0      0x34
#define M2S_DST_PITCH       0x3c
#define M2S_DST_SIZE        0x40
#define M2S_TRANSFORM       0x58
#define M2S_MATRIX          0x220
#define M2S_IRQ             11
#define M2S_SRC_ADDR        0x5f000000ULL
#define M2S_DST_ADDR        0x5f010000ULL

static uint32_t m2s_counter(QTestState *qts, const char *name)
{
    QDict *rsp = qtest_qmp(qts, "{ 'execute': 'qom-get', 'arguments': { 'path': %s, "
                           "'property': %s } }", SOC_PATH "/m2scaler", name);
    uint32_t v;

    g_assert(qdict_haskey(rsp, "return"));
    v = qdict_get_int(rsp, "return");
    qobject_unref(rsp);
    return v;
}

/* starts a job with the given control flags and waits until the worker has completed it, the jobs counter at n */
static void m2s_go(QTestState *qts, uint32_t control, uint32_t n)
{
    qtest_writel(qts, M2S_BASE + M2S_CONTROL, control | 1);
    for (int i = 0; i < 5000 && m2s_counter(qts, "jobs") < n; i++) {
        g_usleep(1000);
    }
    g_assert_cmpuint(m2s_counter(qts, "jobs"), ==, n);
}

static void test_m2scaler_reset(void)
{
    QTestState *qts = qtest_init(N90_ARGS);

    /* step 1: the reset bit clears itself; the driver polls it with a byte read */
    qtest_writel(qts, M2S_BASE + M2S_CONTROL, 2);
    g_assert_cmphex(qtest_readb(qts, M2S_BASE + M2S_CONTROL), ==, 0);
    /* step 2: the driver waits for bit 0 of 0x10 to read back set */
    qtest_writel(qts, M2S_BASE + M2S_SRC_FORMAT, 1);
    g_assert_cmphex(qtest_readl(qts, M2S_BASE + M2S_SRC_FORMAT) & 1, ==, 1);
    g_assert_cmphex(qtest_readl(qts, M2S_BASE + M2S_INT_STATUS), ==, 0);
    qtest_quit(qts);
}

/* a 2x2 nv12 picture to 2x2 or 4x4 bgra, video range bt.601, as the movie player programs it */
static void m2s_program(QTestState *qts, uint32_t src, uint32_t dst, uint32_t dst_w, uint32_t dst_h)
{
    static const uint32_t matrix[9] = { 0x254, 0, 0x331, 0x254, 0xf38, 0xe60, 0x254, 0x409, 0 };

    for (unsigned i = 0; i < 9; i++) {
        qtest_writel(qts, M2S_BASE + M2S_MATRIX + 4 * i, matrix[i]);
    }
    qtest_writel(qts, M2S_BASE + M2S_SRC_FORMAT, 0);
    qtest_writel(qts, M2S_BASE + M2S_SRC_PLANE0, src);
    qtest_writel(qts, M2S_BASE + M2S_SRC_PLANE1, src + 0x1000);
    qtest_writel(qts, M2S_BASE + M2S_SRC_PITCH, (0x40u << 16) | 0x40);
    qtest_writel(qts, M2S_BASE + M2S_SRC_SIZE, (2u << 16) | 2);
    qtest_writel(qts, M2S_BASE + M2S_DST_FORMAT, 6);
    qtest_writel(qts, M2S_BASE + M2S_DST_PLANE0, dst);
    qtest_writel(qts, M2S_BASE + M2S_DST_PITCH, (0x40u << 16) | 0x40);
    qtest_writel(qts, M2S_BASE + M2S_DST_SIZE, (dst_w << 16) | dst_h);
    qtest_writel(qts, M2S_BASE + M2S_ENABLE, 1);
}

static void m2s_write_source(QTestState *qts, uint64_t src)
{
    static const uint8_t row0[] = { 235, 16 }, row1[] = { 126, 126 }, chroma[] = { 128, 128 };

    qtest_memwrite(qts, src, row0, sizeof(row0));
    qtest_memwrite(qts, src + 0x40, row1, sizeof(row1));
    qtest_memwrite(qts, src + 0x1000, chroma, sizeof(chroma));
}

static void test_m2scaler_job(void)
{
    QTestState *qts = qtest_init(N90_ARGS);

    m2s_write_source(qts, M2S_SRC_ADDR);
    m2s_program(qts, M2S_SRC_ADDR, M2S_DST_ADDR, 2, 2);
    /* bit 9 asks for the video range black level to come off luma */
    m2s_go(qts, (1u << 9), 1);
    g_assert_cmphex(qtest_readl(qts, M2S_DST_ADDR), ==, 0xffffffff);
    g_assert_cmphex(qtest_readl(qts, M2S_DST_ADDR + 4), ==, 0xff000000);
    g_assert_cmphex(qtest_readl(qts, M2S_DST_ADDR + 0x100), ==, 0xff808080);
    g_assert_cmphex(qtest_readl(qts, M2S_DST_ADDR + 0x104), ==, 0xff808080);
    /* the start bit does not stay set; the done bit raises irq 11 until written back */
    g_assert_cmphex(qtest_readl(qts, M2S_BASE + M2S_CONTROL) & 1, ==, 0);
    g_assert_cmphex(qtest_readl(qts, M2S_BASE + M2S_INT_STATUS), ==, 1);
    g_assert_cmphex(vic_read(qts, 0, VIC_RAWINTR) & BIT(M2S_IRQ), ==, BIT(M2S_IRQ));
    qtest_writel(qts, M2S_BASE + M2S_INT_STATUS, 1);
    g_assert_cmphex(qtest_readl(qts, M2S_BASE + M2S_INT_STATUS), ==, 0);
    g_assert_cmphex(vic_read(qts, 0, VIC_RAWINTR) & BIT(M2S_IRQ), ==, 0);

    /* 2x2 to 4x4: the corners keep the source pixels, the middle mixes them */
    m2s_program(qts, M2S_SRC_ADDR, M2S_DST_ADDR, 4, 4);
    m2s_go(qts, (1u << 9), 2);
    g_assert_cmphex(qtest_readl(qts, M2S_DST_ADDR), ==, 0xffffffff);
    g_assert_cmphex(qtest_readl(qts, M2S_DST_ADDR + 12), ==, 0xff000000);
    g_assert_cmphex(qtest_readl(qts, M2S_DST_ADDR + 3 * 0x100), ==, 0xff808080);
    g_assert_cmphex(qtest_readl(qts, M2S_DST_ADDR + 4) & 0xff, <, 0xff);
    g_assert_cmphex(qtest_readl(qts, M2S_DST_ADDR + 4) & 0xff, >, 0);
    g_assert_cmpuint(m2s_counter(qts, "jobs"), ==, 2);
    g_assert_cmpuint(m2s_counter(qts, "jobs-skipped"), ==, 0);
    qtest_quit(qts);
}

static void test_m2scaler_through_dart(void)
{
    const uint32_t src_dva = 0x00400000, dst_dva = 0x00410000;
    QTestState *qts = qtest_init(N90_ARGS);

    m2s_write_source(qts, M2S_SRC_ADDR);
    /* device pages 0 and 1 of the table at 4 mb hold the source planes, page 0x10 the destination */
    qtest_writel(qts, DART_L2_TABLE, M2S_SRC_ADDR);
    qtest_writel(qts, DART_L2_TABLE + 4, M2S_SRC_ADDR + 0x1000);
    qtest_writel(qts, DART_L2_TABLE + 0x10 * 4, M2S_DST_ADDR);
    dart_set_l1(qts, src_dva, 2, DART_L2_TABLE | 1);
    qtest_writel(qts, DART2_BASE + DART_ENABLE, 0x80u << 16);
    m2s_program(qts, src_dva, dst_dva, 2, 2);
    m2s_go(qts, (1u << 9), 1);
    g_assert_cmphex(qtest_readl(qts, M2S_DST_ADDR), ==, 0xffffffff);
    g_assert_cmphex(qtest_readl(qts, M2S_DST_ADDR + 0x104), ==, 0xff808080);

    /* an unmapped destination still completes the job, so the driver never waits forever */
    qtest_writel(qts, M2S_DST_ADDR, 0);
    m2s_program(qts, src_dva, 0x00800000, 2, 2);
    qtest_writel(qts, M2S_BASE + M2S_INT_STATUS, 1);
    m2s_go(qts, (1u << 9), 2);
    g_assert_cmphex(qtest_readl(qts, M2S_BASE + M2S_INT_STATUS), ==, 1);
    g_assert_cmphex(qtest_readl(qts, M2S_DST_ADDR), ==, 0);
    qtest_quit(qts);
}

/* the youtube app shrinks its picture yuv to yuv: each plane scales on its own, chroma as cb, cr pairs */
static void test_m2scaler_yuv_to_yuv(void)
{
    static const uint8_t luma0[] = { 10, 20, 30, 40 }, luma1[] = { 50, 60, 70, 80 };
    static const uint8_t chroma[] = { 100, 200, 120, 220 };
    QTestState *qts = qtest_init(N90_ARGS);

    /* 4x2 source, two chroma pairs on one row, to 2x1 */
    qtest_memwrite(qts, M2S_SRC_ADDR, luma0, sizeof(luma0));
    qtest_memwrite(qts, M2S_SRC_ADDR + 0x40, luma1, sizeof(luma1));
    qtest_memwrite(qts, M2S_SRC_ADDR + 0x1000, chroma, sizeof(chroma));
    m2s_program(qts, M2S_SRC_ADDR, M2S_DST_ADDR, 2, 1);
    qtest_writel(qts, M2S_BASE + M2S_SRC_SIZE, (4u << 16) | 2);
    qtest_writel(qts, M2S_BASE + M2S_DST_FORMAT, 0);
    qtest_writel(qts, M2S_BASE + 0x38, M2S_DST_ADDR + 0x1000);
    m2s_go(qts, 0, 1);
    /* each output pixel is the mean of a 2x2 block: 10, 20, 50, 60 and 30, 40, 70, 80 */
    g_assert_cmpuint(qtest_readb(qts, M2S_DST_ADDR), ==, 35);
    g_assert_cmpuint(qtest_readb(qts, M2S_DST_ADDR + 1), ==, 55);
    /* one chroma pair out: the mean of the two pairs in */
    g_assert_cmpuint(qtest_readb(qts, M2S_DST_ADDR + 0x1000), ==, 110);
    g_assert_cmpuint(qtest_readb(qts, M2S_DST_ADDR + 0x1001), ==, 210);
    /* nothing past the destination row is written */
    g_assert_cmpuint(qtest_readb(qts, M2S_DST_ADDR + 2), ==, 0);
    g_assert_cmpuint(qtest_readb(qts, M2S_DST_ADDR + 0x1002), ==, 0);
    g_assert_cmpuint(m2s_counter(qts, "jobs-skipped"), ==, 0);
    qtest_quit(qts);
}

static void test_m2scaler_skips_unknown(void)
{
    QTestState *qts = qtest_init(N90_ARGS);

    m2s_write_source(qts, M2S_SRC_ADDR);
    /* a rotating job is not converted: the destination stays as it was but the job completes */
    m2s_program(qts, M2S_SRC_ADDR, M2S_DST_ADDR, 2, 2);
    qtest_writel(qts, M2S_BASE + M2S_TRANSFORM, 1);
    m2s_go(qts, 0, 1);
    g_assert_cmphex(qtest_readl(qts, M2S_DST_ADDR), ==, 0);
    g_assert_cmphex(qtest_readl(qts, M2S_BASE + M2S_INT_STATUS), ==, 1);
    /* so is bgra to yuv, which no captured job asks for */
    qtest_writel(qts, M2S_BASE + M2S_TRANSFORM, 0);
    qtest_writel(qts, M2S_BASE + M2S_SRC_FORMAT, 6);
    qtest_writel(qts, M2S_BASE + M2S_DST_FORMAT, 0);
    m2s_go(qts, 0, 2);
    g_assert_cmphex(qtest_readl(qts, M2S_DST_ADDR), ==, 0);
    g_assert_cmpuint(m2s_counter(qts, "jobs"), ==, 2);
    g_assert_cmpuint(m2s_counter(qts, "jobs-skipped"), ==, 2);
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

#define CDMA_AES(n)         (0x87800000ULL + ((uint64_t)(n) << 12))
#define FMI_TRIG_CMD0_ADDR  0x09
#define FMI_TRIG_CMD1       0x02
#define FMI_XFER_WRITE      0x05
#define FMI_PAGE_BYTES      8192
#define ENC_CHAN            5
#define ENC_SRC             0x41000000u
#define ENC_CHAIN           0x41010000u

/* opens a page program (80 addr) on pin 0 of bus 0; the data phase starts separately */
static void fmi_open_program(QTestState *qts, uint32_t row)
{
    fmi_write(qts, 0, FMI_CE_MASK, 1);
    fmi_write(qts, 0, FMI_ADDR1, row >> 16);
    fmi_write(qts, 0, FMI_ADDR0, row << 16);
    fmi_write(qts, 0, FMI_NADDR, 4);
    fmi_write(qts, 0, FMI_CMD, 0x1080);
    fmi_write(qts, 0, FMI_TRIGGER, FMI_TRIG_CMD0_ADDR);
}

/* starts an aes-128 encrypting cdma transfer of the source page into the fmi0 data fifo */
static void cdma_start_encrypted_write(QTestState *qts)
{
    const uint64_t chan = CDMA_CH(ENC_CHAN);

    qtest_writel(qts, CDMA_AES(1), (ENC_CHAN << 8) | (1u << 16) | (1u << 20));
    for (unsigned i = 0; i < 4; i++) {
        qtest_writel(qts, CDMA_AES(1) + 0x20 + 4 * i, 0x01020304u * (i + 1));
    }
    /* an iv load entry, then one page of data that ends the chain */
    qtest_writel(qts, ENC_CHAIN, ENC_CHAIN + 32);
    qtest_writel(qts, ENC_CHAIN + 4, 2);
    for (unsigned i = 0; i < 4; i++) {
        qtest_writel(qts, ENC_CHAIN + 16 + 4 * i, 0xa0b0c0d0u + i);
    }
    qtest_writel(qts, ENC_CHAIN + 32, 0);
    qtest_writel(qts, ENC_CHAIN + 36, 0x103);
    qtest_writel(qts, ENC_CHAIN + 40, ENC_SRC);
    qtest_writel(qts, ENC_CHAIN + 44, FMI_PAGE_BYTES);
    qtest_writel(qts, chan + 0x04, 1u << 1);
    qtest_writel(qts, chan + 0x08, (uint32_t)FMI_BASE + FMI_DATA);
    qtest_writel(qts, chan + 0x14, ENC_CHAIN);
    qtest_writel(qts, chan, 0x1c0000 | (1u << 8));
}

static void fmi_read_record_data(const char *path, uint32_t row, uint8_t *out)
{
    int fd = open(path, O_RDONLY);
    off_t off = (off_t)row * FMI_RECORD_BYTES + 1;

    g_assert_cmpint(fd, >=, 0);
    g_assert_cmpint(pread(fd, out, FMI_PAGE_BYTES, off), ==, FMI_PAGE_BYTES);
    close(fd);
}

/*
 * the kernel may start an encrypting dma before the nand accepts data. the
 * stalled chunk is retried later and must come out exactly as an unstalled
 * one: a cbc state left advanced by the refused attempt corrupts the first
 * block of the page, which is where a file's header lives.
 */
static void test_fmi_encrypted_write_survives_stall(void)
{
    g_autofree uint8_t *plain = g_malloc(FMI_PAGE_BYTES);
    g_autofree uint8_t *stalled = g_malloc(FMI_PAGE_BYTES);
    g_autofree uint8_t *direct = g_malloc(FMI_PAGE_BYTES);
    GError *err = NULL;
    char *path;
    int fd = g_file_open_tmp("fourscore-nand-XXXXXX", &path, &err);
    QTestState *qts;

    g_assert_no_error(err);
    /* sparse, but long enough that the programmed rows land inside the image */
    g_assert_cmpint(ftruncate(fd, (off_t)0x80 * FMI_RECORD_BYTES), ==, 0);
    close(fd);
    qts = qtest_initf("-M fourscore-n90 -drive if=mtd,file=%s,format=raw", path);
    fmi_write(qts, 0, FMI_PAGE_CFG, 0xf5);
    for (unsigned i = 0; i < FMI_PAGE_BYTES; i++) {
        plain[i] = (uint8_t)(i * 13 + 7);
    }
    qtest_memwrite(qts, ENC_SRC, plain, FMI_PAGE_BYTES);

    /* row 0x40: the channel starts first and stalls until the data phase opens */
    fmi_open_program(qts, 0x40);
    cdma_start_encrypted_write(qts);
    fmi_write(qts, 0, FMI_XFER_CTRL, FMI_XFER_WRITE);
    fmi_write(qts, 0, FMI_TRIGGER, FMI_TRIG_CMD1);

    /* row 0x41: the data phase is open before the channel starts */
    fmi_open_program(qts, 0x41);
    fmi_write(qts, 0, FMI_XFER_CTRL, FMI_XFER_WRITE);
    cdma_start_encrypted_write(qts);
    fmi_write(qts, 0, FMI_TRIGGER, FMI_TRIG_CMD1);
    qtest_quit(qts);

    fmi_read_record_data(path, 0x40, stalled);
    fmi_read_record_data(path, 0x41, direct);
    g_assert_cmpint(memcmp(direct, plain, 16), !=, 0);
    g_assert_cmpmem(stalled, FMI_PAGE_BYTES, direct, FMI_PAGE_BYTES);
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

/* the first data word of a page read on pin 0 of bus 0 */
static uint32_t fmi_first_word(QTestState *qts, uint32_t row)
{
    fmi_start_page_read(qts, 0, row);
    fmi_write(qts, 0, FMI_XFER_CTRL, 0);
    fmi_write(qts, 0, FMI_XFER_CTRL, FMI_XFER_READ);
    return fmi_read(qts, 0, FMI_DATA);
}

static uint8_t fmi_record_flag(const char *path, uint32_t row)
{
    int fd = open(path, O_RDONLY);
    uint8_t flag = 0xaa;

    g_assert_cmpint(fd, >=, 0);
    g_assert_cmpint(pread(fd, &flag, 1, (off_t)row * FMI_RECORD_BYTES), ==, 1);
    close(fd);
    return flag;
}

/*
 * a block erase (60 row d0) clears the flag of each of its 128 records in one backing
 * request, so every page of the block reads erased and its neighbours keep their data.
 */
static void test_fmi_block_erase(void)
{
    GError *err = NULL;
    char *path;
    int fd = g_file_open_tmp("fourscore-nand-XXXXXX", &path, &err);
    QTestState *qts;

    g_assert_no_error(err);
    fmi_seed_page(fd, 0, 0x7f, 0x7f7f0000);
    fmi_seed_page(fd, 0, 0x80, 0x80800000);
    fmi_seed_page(fd, 0, 0xff, 0xffff0000);
    fmi_seed_page(fd, 0, 0x100, 0x01000000);
    close(fd);
    qts = qtest_initf("-M fourscore-n90 -drive if=mtd,file=%s,format=raw,discard=unmap",
                      path);
    fmi_write(qts, 0, FMI_PAGE_CFG, 0xf5);
    g_assert_cmphex(fmi_first_word(qts, 0x80), ==, 0x80800000);

    /* erase block 1 with a three cycle row address taken from inside the block */
    fmi_write(qts, 0, FMI_CE_MASK, 1);
    fmi_write(qts, 0, FMI_ADDR0, 0xc5);
    fmi_write(qts, 0, FMI_ADDR1, 0);
    fmi_write(qts, 0, FMI_NADDR, 2);
    fmi_write(qts, 0, FMI_CMD, 0xd060);
    fmi_write(qts, 0, FMI_TRIGGER, FMI_TRIG_READ_PAGE);

    g_assert_cmphex(fmi_first_word(qts, 0x7f), ==, 0x7f7f0000);
    g_assert_cmphex(fmi_first_word(qts, 0x80), ==, 0xffffffff);
    g_assert_cmphex(fmi_first_word(qts, 0xff), ==, 0xffffffff);
    g_assert_cmphex(fmi_first_word(qts, 0x100), ==, 0x01000000);
    qtest_quit(qts);

    g_assert_cmpint(fmi_record_flag(path, 0x7f), ==, 1);
    for (uint32_t row = 0x80; row < 0x100; row++) {
        g_assert_cmpint(fmi_record_flag(path, row), ==, 0);
    }
    g_assert_cmpint(fmi_record_flag(path, 0x100), ==, 1);
    unlink(path);
    g_free(path);
}

/* the multitouch controller on spi1: chip select is gpio 49, reset gpio 20, interrupt gpio 21 */
#define MT_SPI              1
#define MT_CS_PIN           49
#define MT_RESET_PIN        20
#define MT_IRQ_PIN          21
#define GPIO_PIN_OUTPUT     0x2
#define MT_FILL             0x18e1

static void mt_pin(QTestState *qts, unsigned pin, unsigned level)
{
    qtest_writel(qts, GPIO_BASE + 4 * pin, GPIO_PIN_OUTPUT | level);
}

/* one full duplex transfer the way the guest driver does it: count first, then 16 byte chunks */
static void mt_xfer(QTestState *qts, const uint8_t *tx, uint8_t *rx, unsigned n)
{
    spi_write(qts, MT_SPI, SPI_CTRL, SPI_CTRL_START | SPI_CTRL_FLUSH_TX | SPI_CTRL_FLUSH_RX);
    spi_write(qts, MT_SPI, SPI_RXCOUNT, n);
    mt_pin(qts, MT_CS_PIN, 0);
    for (unsigned done = 0; done < n;) {
        unsigned chunk = MIN(n - done, SPI_FIFO_DEPTH);

        for (unsigned i = 0; i < chunk; i++) {
            spi_write(qts, MT_SPI, SPI_TXDATA, tx[done + i]);
        }
        for (unsigned i = 0; i < chunk; i++) {
            rx[done + i] = spi_read(qts, MT_SPI, SPI_RXDATA);
        }
        done += chunk;
    }
    mt_pin(qts, MT_CS_PIN, 1);
}

static uint16_t mt_sum(const uint8_t *p, unsigned n)
{
    uint16_t sum = 0;

    while (n--) {
        sum += *p++;
    }
    return sum;
}

/* the hbpp probe: the idle pattern must read back as 18 e1 */
static void mt_probe(QTestState *qts, uint8_t *rx)
{
    uint8_t tx[16] = { 0x1a, 0xa1 };

    for (unsigned i = 2; i < 16; i += 2) {
        tx[i] = MT_FILL >> 8;
        tx[i + 1] = MT_FILL & 0xff;
    }
    mt_xfer(qts, tx, rx, 16);
}

/* a rom mode data packet with a short payload, acknowledged by an attention ack */
static uint16_t mt_download(QTestState *qts, const uint8_t *cmd, unsigned n)
{
    uint8_t ack[2] = { 0x1a, 0xa1 }, rx[2], scratch[64];

    mt_xfer(qts, cmd, scratch, n);
    mt_xfer(qts, ack, rx, 2);
    return (rx[0] << 8) | rx[1];
}

static void mt_enter_firmware(QTestState *qts)
{
    uint8_t exec[12] = { 0x1d, 0x53, 0x18, 0x00, 0x10, 0x00, 0x00, 0x01, 0x00, 0x00 };
    uint8_t rx[12];

    mt_xfer(qts, exec, rx, sizeof(exec));
}

static void mt_e_packet(uint8_t *p, uint8_t cmd, uint8_t a, uint8_t b)
{
    memset(p, 0, 16);
    p[0] = cmd;
    p[1] = a;
    p[2] = b;
    p[14] = mt_sum(p, 14);
    p[15] = mt_sum(p, 14) >> 8;
}

static void host_touch(QTestState *qts, int x, int y, int down)
{
    /* absolute axes run 0 to 0x7fff over the whole panel */
    qtest_qmp_assert_success(qts,
        "{'execute': 'input-send-event', 'arguments': {'events': ["
        "{'type': 'abs', 'data': {'axis': 'x', 'value': %d}},"
        "{'type': 'abs', 'data': {'axis': 'y', 'value': %d}},"
        "{'type': 'btn', 'data': {'down': %i, 'button': 'left'}}]}}",
        x, y, down);
}

static void test_mt_hbpp_detect(void)
{
    QTestState *qts = qtest_init(N90_ARGS);
    uint8_t rx[16];

    mt_probe(qts, rx);
    g_assert_cmphex((rx[0] << 8) | rx[1], ==, MT_FILL);
    g_assert_cmphex((rx[2] << 8) | rx[3], ==, MT_FILL);
    qtest_quit(qts);
}

static void test_mt_rom_download_acks(void)
{
    QTestState *qts = qtest_init(N90_ARGS);
    uint8_t data[40] = { 0x18, 0xe1, 0x30, 0x01, 0x00, 0x04 };
    uint8_t regwr[16] = { 0x1e, 0x33, 0x30, 0x0c, 0x10, 0x00 };

    /* a data packet reads back as 0x4bc1 and a register write as 0x4ad1, the words the driver checks */
    g_assert_cmphex(mt_download(qts, data, sizeof(data)), ==, 0x4bc1);
    g_assert_cmphex(mt_download(qts, regwr, sizeof(regwr)), ==, 0x4ad1);
    qtest_quit(qts);
}

static void test_mt_firmware_properties(void)
{
    QTestState *qts = qtest_init(N90_ARGS);
    uint8_t tx[16], rx[16];

    mt_enter_firmware(qts);

    /* the device info and report info queries are asked twice, the second transfer collects */
    mt_e_packet(tx, 0xe2, 0, 0);
    mt_xfer(qts, tx, rx, 16);
    mt_xfer(qts, tx, rx, 16);
    g_assert_cmphex(rx[0], ==, 0xe2);
    g_assert_cmphex(rx[14] | (rx[15] << 8), ==, mt_sum(rx, 14));

    mt_e_packet(tx, 0xe3, 0xd1, 0);
    mt_xfer(qts, tx, rx, 16);
    mt_xfer(qts, tx, rx, 16);
    g_assert_cmphex(rx[0], ==, 0xe3);
    g_assert_cmpuint(rx[2], ==, 0);
    g_assert_cmpuint(rx[3], ==, 1);

    /* an unknown report is refused, not an error on the wire */
    mt_e_packet(tx, 0xe3, 0x77, 0);
    mt_xfer(qts, tx, rx, 16);
    mt_xfer(qts, tx, rx, 16);
    g_assert_cmpuint(rx[2], ==, 1);

    /* a two stage control read of the family id */
    mt_e_packet(tx, 0xe6, 0xd1, 0);
    tx[3] = 1;
    mt_xfer(qts, tx, rx, 16);
    tx[2] = 1;
    mt_xfer(qts, tx, rx, 16);
    g_assert_cmphex(rx[0], ==, 0xe6);
    g_assert_cmphex(rx[3], ==, 0x50);
    qtest_quit(qts);
}

static void test_mt_touch_frames(void)
{
    QTestState *qts = qtest_init(N90_ARGS);
    uint8_t tx[16], len[16], rx[128];
    unsigned flen;

    qtest_writel(qts, GPIO_BASE + 4 * MT_IRQ_PIN, 0x20a);
    qtest_writel(qts, GPIO_BASE + GPIO_IC_UNMASK, 1u << MT_IRQ_PIN);
    mt_enter_firmware(qts);

    /* a touch in the middle of the panel announces a frame on gpio 21 */
    host_touch(qts, 0x4000, 0x4000, 1);
    g_assert_cmphex(qtest_readl(qts, GPIO_BASE + GPIO_IC_STATUS) & (1u << MT_IRQ_PIN), ==,
                    1u << MT_IRQ_PIN);

    /* the length packet is what the idle chip shifts out during the next transfer */
    mt_e_packet(tx, 0xeb, 1, 0);
    mt_xfer(qts, tx, len, 16);
    g_assert_cmphex(len[0], ==, 0xea);
    flen = len[1] | (len[2] << 8);
    g_assert_cmpuint(flen, ==, 0x18 + 0x1c + 2);
    g_assert_cmphex(len[14] | (len[15] << 8), ==, mt_sum(len, 14));

    /* then the frame itself: a header whose first five bytes sum to zero, the report and its sum */
    {
        uint8_t clear[128] = { 0 };

        clear[0] = 0xeb;
        clear[1] = 1;
        clear[2] = 1;
        mt_xfer(qts, clear, rx, flen + 5);
    }
    g_assert_cmphex(rx[0], ==, 0xea);
    g_assert_cmpuint(rx[2] | (rx[3] << 8), ==, flen);
    g_assert_cmpuint(mt_sum(rx, 5) & 0xff, ==, 0);
    g_assert_cmphex(rx[5], ==, 0x44);
    g_assert_cmpuint(rx[5 + 0x10], ==, 1);
    g_assert_cmpuint(rx[5 + 0x11], ==, 0x1c);
    /* finger 1 makes touch, in the middle of the sensor surface */
    g_assert_cmpuint(rx[5 + 0x18], ==, 1);
    g_assert_cmpuint(rx[5 + 0x18 + 1], ==, 3);
    {
        int16_t x = rx[5 + 0x18 + 4] | (rx[5 + 0x18 + 5] << 8);
        int16_t y = rx[5 + 0x18 + 6] | (rx[5 + 0x18 + 7] << 8);

        g_assert_cmpint(x, >, 2000);
        g_assert_cmpint(x, <, 3500);
        g_assert_cmpint(y, >, 3000);
        g_assert_cmpint(y, <, 5000);
    }
    g_assert_cmphex(rx[5 + flen - 2] | (rx[5 + flen - 1] << 8), ==, mt_sum(rx + 5, flen - 2));

    /* a finger near the top of the screen is near the top of the sensor range, y runs upward */
    qtest_writel(qts, GPIO_BASE + GPIO_IC_STATUS, 1u << MT_IRQ_PIN);
    host_touch(qts, 0x4000, 0x0, 1);
    mt_e_packet(tx, 0xeb, 2, 0);
    mt_xfer(qts, tx, len, 16);
    g_assert_cmphex(len[0], ==, 0xea);
    {
        uint8_t clear[128] = { 0 };
        int16_t y;

        clear[0] = 0xeb;
        clear[1] = 2;
        clear[2] = 1;
        mt_xfer(qts, clear, rx, flen + 5);
        g_assert_cmpuint(rx[5 + 0x18 + 1], ==, 4);
        y = rx[5 + 0x18 + 6] | (rx[5 + 0x18 + 7] << 8);
        g_assert_cmpint(y, >, 7000);
    }
    qtest_quit(qts);
}

/* reads the next queued finger frame into rx (header at rx + 5) and returns its length */
static unsigned mt_read_frame(QTestState *qts, uint8_t seq, uint8_t *rx)
{
    uint8_t tx[16], len[16], clear[128] = { 0 };
    unsigned flen;

    mt_e_packet(tx, 0xeb, seq, 0);
    mt_xfer(qts, tx, len, 16);
    g_assert_cmphex(len[0], ==, 0xea);
    flen = len[1] | (len[2] << 8);
    g_assert_cmpuint(flen, <=, 123);
    clear[0] = 0xeb;
    clear[1] = seq;
    clear[2] = 1;
    mt_xfer(qts, clear, rx, flen + 5);
    g_assert_cmphex(rx[5], ==, 0x44);
    return flen;
}

static uint32_t mt_frame_ts(const uint8_t *rx)
{
    return rx[5 + 4] | (rx[5 + 5] << 8) | (rx[5 + 6] << 16) | ((uint32_t)rx[5 + 7] << 24);
}

static bool mt_irq_raised(QTestState *qts)
{
    return qtest_readl(qts, GPIO_BASE + GPIO_IC_STATUS) & (1u << MT_IRQ_PIN);
}

static void mt_irq_clear(QTestState *qts)
{
    qtest_writel(qts, GPIO_BASE + GPIO_IC_STATUS, 1u << MT_IRQ_PIN);
}

/*
 * once the display's blank drives the scan, moves inside one frame give a single report at the next
 * blank, carrying the last position, and held reports follow one frame apart
 */
static void test_mt_scan_coalesces_moves(void)
{
    const int64_t frame = NANOSECONDS_PER_SECOND / 60 + 1;
    QTestState *qts = qtest_init(N90_ARGS);
    uint8_t rx[128];
    uint32_t ts;
    int16_t x;

    qtest_writel(qts, GPIO_BASE + 4 * MT_IRQ_PIN, 0x20a);
    qtest_writel(qts, GPIO_BASE + GPIO_IC_UNMASK, 1u << MT_IRQ_PIN);
    mt_enter_firmware(qts);
    qtest_clock_step(qts, 2 * NANOSECONDS_PER_SECOND);

    host_touch(qts, 0x4000, 0x4000, 1);
    g_assert_true(mt_irq_raised(qts));
    mt_read_frame(qts, 1, rx);
    g_assert_cmpuint(rx[5 + 0x18 + 1], ==, 3);
    mt_irq_clear(qts);

    host_touch(qts, 0x2000, 0x4000, 1);
    host_touch(qts, 0x1000, 0x4000, 1);
    g_assert_false(mt_irq_raised(qts));

    qtest_clock_step(qts, frame);
    g_assert_true(mt_irq_raised(qts));
    mt_read_frame(qts, 2, rx);
    g_assert_cmpuint(rx[5 + 0x18 + 1], ==, 4);
    /* 0x1000 of 0x7fff is about 570 on the sensor; the earlier 0x2000 move would be about 1230 */
    x = rx[5 + 0x18 + 4] | (rx[5 + 0x18 + 5] << 8);
    g_assert_cmpint(x, <, 900);
    ts = mt_frame_ts(rx);
    mt_irq_clear(qts);

    /* the held finger reports again one frame later, not a second frame from the same scan */
    qtest_clock_step(qts, frame);
    g_assert_true(mt_irq_raised(qts));
    mt_read_frame(qts, 3, rx);
    g_assert_cmpuint(rx[5 + 0x18 + 1], ==, 4);
    g_assert_cmpuint(mt_frame_ts(rx) - ts, >=, 16);
    g_assert_cmpuint(mt_frame_ts(rx) - ts, <=, 17);
    qtest_quit(qts);
}

/* a tap goes out at the host events even while the scan drives moves: make, break, then no finger */
static void test_mt_tap_is_immediate(void)
{
    QTestState *qts = qtest_init(N90_ARGS);
    uint8_t rx[128];

    qtest_writel(qts, GPIO_BASE + 4 * MT_IRQ_PIN, 0x20a);
    qtest_writel(qts, GPIO_BASE + GPIO_IC_UNMASK, 1u << MT_IRQ_PIN);
    mt_enter_firmware(qts);
    qtest_clock_step(qts, 2 * NANOSECONDS_PER_SECOND);

    host_touch(qts, 0x4000, 0x4000, 1);
    host_touch(qts, 0x4000, 0x4000, 0);
    mt_read_frame(qts, 1, rx);
    g_assert_cmpuint(rx[5 + 0x18 + 1], ==, 3);
    mt_read_frame(qts, 2, rx);
    g_assert_cmpuint(rx[5 + 0x18 + 1], ==, 5);
    mt_read_frame(qts, 3, rx);
    g_assert_cmpuint(rx[5 + 0x10], ==, 0);
    qtest_quit(qts);
}

/* ---------------------------------------------------- device frame (skin) */

/*
 * a frame without an image: 800x1100, the panel at 80,70 (so it spans 80..719 x 70..1029), and the
 * five buttons on the bezel around it
 */
#define SKIN_W              800
#define SKIN_H              1100
#define SKIN_SCREEN_X       80
#define SKIN_SCREEN_Y       70
#define SKIN_LAYOUT \
    "{\"size\": [800, 1100], \"screen\": [80, 70], \"background\": \"#102030\",\n" \
    " \"buttons\": {\"home\": [350, 1040, 100, 50], \"power\": [600, 0, 100, 30],\n" \
    "  \"ringer\": [0, 100, 30, 60], \"volume-up\": [0, 200, 30, 60],\n" \
    "  \"volume-down\": [0, 300, 30, 60]}}\n"

typedef struct SkinFixture {
    char *dir;
    char *layout;
} SkinFixture;

static void skin_fixture_write(SkinFixture *f, const char *json)
{
    GError *err = NULL;

    f->dir = g_dir_make_tmp("fourscore-skin-XXXXXX", &err);
    g_assert_no_error(err);
    f->layout = g_build_filename(f->dir, "skin.json", NULL);
    g_file_set_contents(f->layout, json, -1, &err);
    g_assert_no_error(err);
}

static void skin_fixture_remove(SkinFixture *f)
{
    g_unlink(f->layout);
    g_rmdir(f->dir);
    g_free(f->layout);
    g_free(f->dir);
}

static QTestState *skin_init(SkinFixture *f)
{
    skin_fixture_write(f, SKIN_LAYOUT);
    return qtest_initf(N90_ARGS ",skin=%s", f->layout);
}

/* the input layer value that lands on frame pixel p of a side of n pixels */
static int skin_abs(int p, int n)
{
    return ((int64_t)p * 0x7fff + 0x7fff / 2) / n;
}

static void skin_pointer(QTestState *qts, int x, int y, int down)
{
    host_touch(qts, skin_abs(x, SKIN_W), skin_abs(y, SKIN_H), down);
}

static void skin_move(QTestState *qts, int x, int y)
{
    qtest_qmp_assert_success(qts,
        "{'execute': 'input-send-event', 'arguments': {'events': ["
        "{'type': 'abs', 'data': {'axis': 'x', 'value': %d}},"
        "{'type': 'abs', 'data': {'axis': 'y', 'value': %d}}]}}",
        skin_abs(x, SKIN_W), skin_abs(y, SKIN_H));
}

static void test_skin_click_presses_button(void)
{
    SkinFixture f;
    QTestState *qts = skin_init(&f);
    uint32_t bit = 1u << BTN_VOLDOWN;

    qtest_writel(qts, GPIO_BASE + 4 * BTN_VOLDOWN, GPIO_PIN_BOTH_CFG);
    qtest_writel(qts, GPIO_BASE + GPIO_IC_UNMASK, bit);

    skin_pointer(qts, 15, 330, 1);
    g_assert_false(button_pin_high(qts, BTN_VOLDOWN));
    g_assert_cmphex(qtest_readl(qts, GPIO_BASE + GPIO_IC_STATUS), ==, bit);
    qtest_writel(qts, GPIO_BASE + GPIO_IC_STATUS, bit);
    skin_pointer(qts, 15, 330, 0);
    /* the guest already read the press, so the release follows the mouse at once */
    g_assert_true(button_pin_high(qts, BTN_VOLDOWN));
    g_assert_cmphex(qtest_readl(qts, GPIO_BASE + GPIO_IC_STATUS), ==, bit);

    /* the home button sits under the panel */
    skin_pointer(qts, 400, 1060, 1);
    g_assert_false(button_pin_high(qts, BTN_HOME));
    g_assert_true(button_pin_high(qts, BTN_VOLUP));
    qtest_quit(qts);
    skin_fixture_remove(&f);
}

static void test_skin_long_hold_releases_at_once(void)
{
    SkinFixture f;
    QTestState *qts = skin_init(&f);

    /* the boot hold of the power button must be over before it is tested */
    qtest_clock_step(qts, 4 * NANOSECONDS_PER_SECOND);
    skin_pointer(qts, 650, 10, 1);
    g_assert_false(button_pin_high(qts, BTN_HOLD));
    qtest_clock_step(qts, 3 * NANOSECONDS_PER_SECOND);
    /* letting go off the button still ends its press */
    skin_pointer(qts, 400, 500, 0);
    g_assert_true(button_pin_high(qts, BTN_HOLD));
    qtest_quit(qts);
    skin_fixture_remove(&f);
}

static void test_skin_double_click_two_presses(void)
{
    SkinFixture f;
    QTestState *qts = skin_init(&f);
    uint32_t bit = 1u << BTN_HOME;

    qtest_writel(qts, GPIO_BASE + 4 * BTN_HOME, GPIO_PIN_BOTH_CFG);
    qtest_writel(qts, GPIO_BASE + GPIO_IC_UNMASK, bit);
    /* two quick clicks, each read by the guest in between, are two whole presses */
    for (int i = 0; i < 2; i++) {
        skin_pointer(qts, 400, 1060, 1);
        skin_pointer(qts, 400, 1060, 0);
        g_assert_false(button_pin_high(qts, BTN_HOME));
        g_assert_true(button_pin_high(qts, BTN_HOME));
        qtest_writel(qts, GPIO_BASE + GPIO_IC_STATUS, bit);
    }
    /* no virtual time passed: nothing is stretched by a clock */
    qtest_quit(qts);
    skin_fixture_remove(&f);
}

static void test_skin_ringer_toggles(void)
{
    SkinFixture f;
    QTestState *qts = skin_init(&f);

    /* the switch starts at ring, which ios reads from a low pin */
    g_assert_false(button_pin_high(qts, BTN_RINGER));
    skin_pointer(qts, 10, 130, 1);
    skin_pointer(qts, 10, 130, 0);
    /* the switch stays at silent after the mouse is let go */
    g_assert_true(button_pin_high(qts, BTN_RINGER));
    skin_pointer(qts, 10, 130, 1);
    skin_pointer(qts, 10, 130, 0);
    g_assert_false(button_pin_high(qts, BTN_RINGER));
    qtest_quit(qts);
    skin_fixture_remove(&f);
}

/* reads the pending finger frame (packet number seq) into rx and returns its stage, x and y */
static void skin_take_finger(QTestState *qts, uint8_t seq, int *stage, int *x, int *y)
{
    uint8_t tx[16], len[16], rx[128] = { 0 }, clear[128] = { 0 };
    unsigned flen;

    mt_e_packet(tx, 0xeb, seq, 0);
    mt_xfer(qts, tx, len, 16);
    g_assert_cmphex(len[0], ==, 0xea);
    flen = len[1] | (len[2] << 8);
    g_assert_cmpuint(flen, ==, 0x18 + 0x1c + 2);
    clear[0] = 0xeb;
    clear[1] = seq;
    clear[2] = 1;
    mt_xfer(qts, clear, rx, flen + 5);
    g_assert_cmphex(rx[5], ==, 0x44);
    *stage = rx[5 + 0x18 + 1];
    *x = (int16_t)(rx[5 + 0x18 + 4] | (rx[5 + 0x18 + 5] << 8));
    *y = (int16_t)(rx[5 + 0x18 + 6] | (rx[5 + 0x18 + 7] << 8));
}

static bool skin_touch_irq(QTestState *qts)
{
    return qtest_readl(qts, GPIO_BASE + GPIO_IC_STATUS) & (1u << MT_IRQ_PIN);
}

static void test_skin_bezel_click_does_nothing(void)
{
    SkinFixture f;
    QTestState *qts = skin_init(&f);

    qtest_clock_step(qts, 4 * NANOSECONDS_PER_SECOND);
    qtest_writel(qts, GPIO_BASE + 4 * MT_IRQ_PIN, 0x20a);
    qtest_writel(qts, GPIO_BASE + GPIO_IC_UNMASK, 1u << MT_IRQ_PIN);
    mt_enter_firmware(qts);
    qtest_writel(qts, GPIO_BASE + GPIO_IC_STATUS, 1u << MT_IRQ_PIN);

    /* a press on bare bezel, then dragged over the panel and a button, drives neither */
    skin_pointer(qts, 40, 600, 1);
    skin_move(qts, 400, 500);
    skin_move(qts, 15, 330);
    qtest_clock_step(qts, 100 * SCALE_MS);
    g_assert_false(skin_touch_irq(qts));
    for (int n = 0; n < 5; n++) {
        g_assert_true(button_pin_at_rest(qts, n));
    }
    skin_pointer(qts, 15, 330, 0);
    g_assert_false(skin_touch_irq(qts));
    qtest_quit(qts);
    skin_fixture_remove(&f);
}

static void test_skin_screen_touch_maps_panel(void)
{
    SkinFixture f;
    QTestState *qts = skin_init(&f);
    int stage, x, y;

    qtest_writel(qts, GPIO_BASE + 4 * MT_IRQ_PIN, 0x20a);
    qtest_writel(qts, GPIO_BASE + GPIO_IC_UNMASK, 1u << MT_IRQ_PIN);
    mt_enter_firmware(qts);

    /* the panel's centre in the frame is the middle of the sensor surface, as on the bare panel */
    skin_pointer(qts, SKIN_SCREEN_X + 320, SKIN_SCREEN_Y + 480, 1);
    g_assert_true(skin_touch_irq(qts));
    skin_take_finger(qts, 1, &stage, &x, &y);
    g_assert_cmpint(stage, ==, 3);
    g_assert_cmpint(x, >, 2000);
    g_assert_cmpint(x, <, 3500);
    g_assert_cmpint(y, >, 3000);
    g_assert_cmpint(y, <, 5000);

    /* dragged above the frame's top the finger stays on the panel's top edge, y runs upward */
    qtest_writel(qts, GPIO_BASE + GPIO_IC_STATUS, 1u << MT_IRQ_PIN);
    skin_move(qts, 0, 0);
    skin_take_finger(qts, 2, &stage, &x, &y);
    g_assert_cmpint(stage, ==, 4);
    g_assert_cmpint(x, <, 0);
    g_assert_cmpint(y, >, 7000);
    qtest_quit(qts);
    skin_fixture_remove(&f);
}

/* qemu must refuse to start with a layout that does not fit, and say why */
static void skin_expect_refused(const char *json, const char *why)
{
    SkinFixture f;
    g_autofree char *machine = NULL;
    g_autofree char *err = NULL;
    GError *gerr = NULL;
    int status;

    skin_fixture_write(&f, json);
    machine = g_strdup_printf("fourscore-n90,skin=%s", f.layout);
    {
        const char *argv[] = {
            qtest_qemu_binary(NULL), "-M", machine, "-display", "none", "-nodefaults",
            "-S", "-accel", "qtest", "-qtest", "null", NULL,
        };

        g_assert_true(g_spawn_sync(NULL, (char **)argv, NULL, G_SPAWN_STDOUT_TO_DEV_NULL, NULL, NULL,
                                   NULL, &err, &status, &gerr));
    }
    g_assert_no_error(gerr);
    g_assert_true(WIFEXITED(status) && WEXITSTATUS(status) != 0);
    g_assert_nonnull(strstr(err, why));
    skin_fixture_remove(&f);
}

static void test_skin_bad_layouts_refused(void)
{
    skin_expect_refused("{\"size\": [700, 1000], \"screen\": [80, 70]}", "does not fit");
    skin_expect_refused("{\"size\": [800, 1100], \"screen\": [80, 70], "
                        "\"buttons\": {\"home\": [790, 1090, 20, 20]}}", "outside the frame");
    skin_expect_refused("{\"size\": [800, 1100], \"screen\": [80, 70], "
                        "\"buttons\": {\"menu\": [0, 0, 10, 10]}}", "unknown button");
    skin_expect_refused("{\"size\": [800, 1100], \"screen\": [80, 70], \"colour\": 1}", "unknown key");
    skin_expect_refused("{\"size\": [800, 1100], \"screen\": [80, 70], \"frame\": \"none.png\"}",
                        "cannot read frame");
    skin_expect_refused("{\"size\": [800, 1100], \"screen\": ", "skin: layout");
}

/* the skin turned clockwise by 90 degrees: the window is 1100x800 */
static void skin_pointer_rot90(QTestState *qts, int x, int y, int down)
{
    /* upright frame pixel x, y lands at SKIN_H - 1 - y, x of the turned window */
    host_touch(qts, skin_abs(SKIN_H - 1 - y, SKIN_H), skin_abs(x, SKIN_W), down);
}

static void skin_rotation(QTestState *qts, int degrees)
{
    qtest_qmp_assert_success(qts,
        "{'execute': 'qom-set', 'arguments': {'path': '/machine/soc/skin',"
        " 'property': 'rotation', 'value': %d}}", degrees);
}

static int64_t skin_get_rotation(QTestState *qts)
{
    QDict *rsp = qtest_qmp(qts, "{'execute': 'qom-get', 'arguments': {'path': '/machine/soc/skin',"
                           " 'property': 'rotation'}}");
    int64_t v = qdict_get_int(rsp, "return");

    qobject_unref(rsp);
    return v;
}

static void test_skin_rotated_click_presses_button(void)
{
    SkinFixture f;
    QTestState *qts = skin_init(&f);

    skin_rotation(qts, 90);
    /* volume down sits at 15, 330 of the upright frame */
    skin_pointer_rot90(qts, 15, 330, 1);
    g_assert_false(button_pin_high(qts, BTN_VOLDOWN));
    g_assert_true(button_pin_high(qts, BTN_VOLUP));
    skin_pointer_rot90(qts, 15, 330, 0);
    g_assert_true(button_pin_high(qts, BTN_VOLDOWN));
    /* the untransformed position of that click is on the panel, not a button */
    skin_rotation(qts, 0);
    skin_pointer_rot90(qts, 15, 330, 1);
    g_assert_true(button_pin_high(qts, BTN_VOLDOWN));
    skin_pointer_rot90(qts, 15, 330, 0);
    qtest_quit(qts);
    skin_fixture_remove(&f);
}

static void skin_key(QTestState *qts, const char *qcode)
{
    qtest_qmp_assert_success(qts,
        "{'execute': 'send-key', 'arguments': {'keys': [{'type': 'qcode', 'data': %s}]}}", qcode);
    /* send-key releases (and queues later keys) on the virtual clock */
    qtest_clock_step(qts, 200 * SCALE_MS);
}

static void test_skin_rotation_keys_and_bounds(void)
{
    SkinFixture f;
    QTestState *qts = skin_init(&f);
    QDict *rsp;

    g_assert_cmpint(skin_get_rotation(qts), ==, 0);
    skin_key(qts, "r");
    g_assert_cmpint(skin_get_rotation(qts), ==, 90);
    skin_key(qts, "l");
    skin_key(qts, "l");
    g_assert_cmpint(skin_get_rotation(qts), ==, 270);
    /* a shortcut with ctrl held does not turn the device */
    qtest_qmp_assert_success(qts,
        "{'execute': 'send-key', 'arguments': {'keys': ["
        "{'type': 'qcode', 'data': 'ctrl'}, {'type': 'qcode', 'data': 'r'}]}}");
    qtest_clock_step(qts, 200 * SCALE_MS);
    g_assert_cmpint(skin_get_rotation(qts), ==, 270);
    skin_key(qts, "r");
    g_assert_cmpint(skin_get_rotation(qts), ==, 0);
    rsp = qtest_qmp(qts, "{'execute': 'qom-set', 'arguments': {'path': '/machine/soc/skin',"
                    " 'property': 'rotation', 'value': 45}}");
    g_assert_true(qdict_haskey(rsp, "error"));
    qobject_unref(rsp);
    qtest_quit(qts);
    skin_fixture_remove(&f);
}

static void test_skin_rotation_turns_console(void)
{
    static const char header[] = "P6\n1100 800\n255\n";
    SkinFixture f;
    QTestState *qts = skin_init(&f);
    g_autofree char *path = NULL;
    g_autofree uint8_t *ppm = NULL;
    g_autoptr(GError) err = NULL;
    gsize len;
    int fd = g_file_open_tmp("n90-rot-XXXXXX", &path, &err);
    const uint8_t *rgb, *bezel, *panel;

    g_assert_no_error(err);
    close(fd);
    skin_rotation(qts, 90);
    g_free(qtest_hmp(qts, "screendump %s", path));
    g_assert_true(g_file_get_contents(path, (gchar **)&ppm, &len, &err));
    unlink(path);
    g_assert_cmpuint(len, ==, strlen(header) + 1100 * 800 * 3);
    g_assert_cmpint(memcmp(ppm, header, strlen(header)), ==, 0);
    rgb = ppm + strlen(header);
    /* upright 10, 1090 (bottom left bezel) lands at 9, 10; upright 400, 500 (panel) at 599, 400 */
    bezel = rgb + (10 * 1100 + 9) * 3;
    panel = rgb + (400 * 1100 + 599) * 3;
    g_assert_cmphex(bezel[0], ==, 0x10);
    g_assert_cmphex(bezel[1], ==, 0x20);
    g_assert_cmphex(bezel[2], ==, 0x30);
    g_assert_cmphex(panel[0] | panel[1] | panel[2], ==, 0);
    qtest_quit(qts);
    skin_fixture_remove(&f);
}

static void test_mt_reset_returns_to_rom(void)
{
    QTestState *qts = qtest_init(N90_ARGS);
    uint8_t rx[16];

    mt_enter_firmware(qts);
    mt_probe(qts, rx);
    /* in firmware mode the idle answer is a length packet, not the rom pattern */
    g_assert_cmphex(rx[0], ==, 0xea);

    /* the driver resets the chip by pulling the line low; any low drive is a reset */
    mt_pin(qts, MT_RESET_PIN, 0);
    mt_probe(qts, rx);
    g_assert_cmphex((rx[0] << 8) | rx[1], ==, MT_FILL);
    qtest_quit(qts);
}

static void test_spi_duplex_longer_than_fifo(void)
{
    QTestState *qts = qtest_init(N90_ARGS);
    uint8_t tx[48] = { 0x18, 0xe1, 0x30, 0x01 }, rx[48];

    /*
     * the rom chip shifts its idle pattern out of every byte past its answer, so a
     * transfer of three fifo loads must return the pattern intact: no byte may be
     * lost or doubled when the rx fifo fills up between chunks
     */
    mt_xfer(qts, tx, rx, sizeof(tx));
    mt_xfer(qts, tx, rx, sizeof(tx));
    for (unsigned i = 0; i < 2; i++) {
        g_assert_cmphex(rx[i], ==, 0x4b + 0x76 * i);
    }
    for (unsigned i = 2; i < sizeof(tx); i++) {
        g_assert_cmphex(rx[i], ==, (i & 1) ? 0xe1 : 0x18);
    }
    g_assert_cmphex(spi_read(qts, MT_SPI, SPI_RXCOUNT), ==, 0);
    qtest_quit(qts);
}

/* ---------------------------------------------------------------- sgx */

#define SGX_BASE            0x85100000ULL
#define SGX_IRQ             47
#define SGX_EVENT_HOST_ENABLE2 0x110
#define SGX_EVENT_STATUS2   0x118
#define SGX_EVENT_STATUS    0x12c
#define SGX_EVENT_HOST_ENABLE 0x130
#define SGX_EVENT_HOST_CLEAR 0x134
#define SGX_USE_IDLE        0xaa4
#define SGX_EVENT_KICKER    0xac4
#define SGX_EVENT_KICK      0xac8
#define SGX_DIR_LIST_BASE0  0xc84
#define SGX_SW_EVENT        (1u << 14)
#define SGX_MASTER          (1u << 31)

/* page directory and one page table in dram, mapping device space 0x84800000 onto SGX_PHYS */
#define SGX_PD              0x47f00000u
#define SGX_PT              0x47f01000u
#define SGX_DEV             0x84800000u
#define SGX_PHYS            0x48000000u
#define SGX_PAGES           64
/* the kext's layout: root, host control, command ring (two pages), its indices, the kick page */
#define SGX_ROOT            (SGX_DEV + 0x5000)
#define SGX_HOSTCTL         (SGX_DEV + 0x6000)
#define SGX_CMD_RING        (SGX_DEV + 0x7000)
#define SGX_CMD_INDEX       (SGX_DEV + 0x9000)
#define SGX_KICK_PAGE       (SGX_DEV + 0xa000)
#define SGX_RENDER_JOB      (SGX_DEV + 0xb000)
#define SGX_RENDER_INDEX    (SGX_DEV + 0xb100)
#define SGX_XFER_JOB        (SGX_DEV + 0xb200)
#define SGX_XFER_INDEX      (SGX_DEV + 0xb300)
#define SGX_STAMP           (SGX_DEV + 0xc000)
#define SGX_SLOT            (SGX_DEV + 0xd000)
#define SGX_RENDER_RING     (SGX_DEV + 0x10000)
#define SGX_XFER_RING       (SGX_DEV + 0x20000)

static uint64_t sgx_pa(uint32_t dva)
{
    return SGX_PHYS + (dva - SGX_DEV);
}

static uint32_t sgx_mem_read(QTestState *qts, uint32_t dva)
{
    return qtest_readl(qts, sgx_pa(dva));
}

static void sgx_mem_write(QTestState *qts, uint32_t dva, uint32_t v)
{
    qtest_writel(qts, sgx_pa(dva), v);
}

/* builds the mmu tables and the shared blocks the way the kext leaves them before its first kick */
static void sgx_setup(QTestState *qts)
{
    qtest_writel(qts, SGX_PD + (SGX_DEV >> 22) * 4, SGX_PT | 1);
    for (unsigned n = 0; n < SGX_PAGES; n++) {
        qtest_writel(qts, SGX_PT + (((SGX_DEV >> 12) + n) & 0x3ff) * 4,
                     (SGX_PHYS + n * 0x1000) | 1);
    }
    sgx_mem_write(qts, SGX_ROOT + 0x00, SGX_ROOT);
    sgx_mem_write(qts, SGX_ROOT + 0x04, SGX_HOSTCTL);
    sgx_mem_write(qts, SGX_ROOT + 0x08, SGX_CMD_INDEX);
    sgx_mem_write(qts, SGX_ROOT + 0x64, SGX_CMD_RING);
    sgx_mem_write(qts, SGX_HOSTCTL + 0x24, 1);
    sgx_mem_write(qts, SGX_RENDER_JOB + 0x0c, SGX_RENDER_RING);
    sgx_mem_write(qts, SGX_RENDER_JOB + 0x10, SGX_RENDER_INDEX);
    sgx_mem_write(qts, SGX_XFER_JOB + 0x0c, SGX_XFER_RING);
    sgx_mem_write(qts, SGX_XFER_JOB + 0x10, SGX_XFER_INDEX);
    sgx_mem_write(qts, SGX_STAMP, 0);
    qtest_writel(qts, SGX_BASE + SGX_DIR_LIST_BASE0, SGX_PD);
    qtest_writel(qts, SGX_BASE + SGX_EVENT_KICKER, SGX_KICK_PAGE);
    qtest_writel(qts, SGX_BASE + SGX_EVENT_HOST_ENABLE, SGX_SW_EVENT);
    qtest_writel(qts, SGX_BASE + SGX_EVENT_HOST_ENABLE2, 0x10);
}

/* queues one command ring entry as the kext's submit does, without kicking */
static void sgx_queue(QTestState *qts, uint32_t handler, uint32_t arg2)
{
    uint32_t write = sgx_mem_read(qts, SGX_CMD_INDEX);
    uint32_t entry = SGX_CMD_RING + write * 32;

    sgx_mem_write(qts, entry, handler);
    sgx_mem_write(qts, entry + 4, 0);
    sgx_mem_write(qts, entry + 8, 0);
    sgx_mem_write(qts, entry + 12, arg2);
    sgx_mem_write(qts, SGX_CMD_INDEX, (write + 1) & 0xff);
}

/* reads one of the model's counters through qom */
static uint32_t sgx_counter(QTestState *qts, const char *name)
{
    QDict *rsp = qtest_qmp(qts, "{ 'execute': 'qom-get', 'arguments': { 'path': %s, "
                           "'property': %s } }", SOC_PATH "/sgx", name);
    uint32_t v;

    g_assert(qdict_haskey(rsp, "return"));
    v = qdict_get_int(rsp, "return");
    qobject_unref(rsp);
    return v;
}

/* kicks and waits until the worker (render-async) has completed every job, so results can be read at once */
static void sgx_kick(QTestState *qts)
{
    qtest_writel(qts, SGX_BASE + SGX_EVENT_KICK, 1);
    for (int i = 0; sgx_counter(qts, "jobs-pending"); i++) {
        g_assert_cmpint(i, <, 20000);
        g_usleep(1000);
    }
}

static void test_sgx_power_up(void)
{
    QTestState *qts = qtest_init(N90_ARGS);

    /* a kick with no address space must not fault or raise anything */
    sgx_kick(qts);
    g_assert_false(vic_line_raw(qts, SGX_IRQ));

    sgx_setup(qts);
    g_assert_false(vic_line_raw(qts, SGX_IRQ));
    sgx_kick(qts);
    /* the host polls for the running bit, then for hardware recovery to clear */
    g_assert_cmphex(sgx_mem_read(qts, SGX_HOSTCTL) & 1, ==, 1);
    g_assert_cmphex(sgx_mem_read(qts, SGX_HOSTCTL + 0x24) & 1, ==, 0);
    g_assert_cmphex(qtest_readl(qts, SGX_BASE + SGX_EVENT_STATUS), ==, SGX_MASTER | SGX_SW_EVENT);
    g_assert_true(vic_line_raw(qts, SGX_IRQ));
    g_assert_cmpuint(sgx_counter(qts, "root"), ==, SGX_ROOT);

    qtest_writel(qts, SGX_BASE + SGX_EVENT_HOST_CLEAR, SGX_SW_EVENT);
    g_assert_cmphex(qtest_readl(qts, SGX_BASE + SGX_EVENT_STATUS), ==, 0);
    g_assert_cmphex(qtest_readl(qts, SGX_BASE + SGX_EVENT_STATUS2), ==, 0);
    g_assert_false(vic_line_raw(qts, SGX_IRQ));

    /* the event stays latched while masked and reaches the line once enabled */
    qtest_writel(qts, SGX_BASE + SGX_EVENT_HOST_ENABLE, 0);
    sgx_kick(qts);
    g_assert_false(vic_line_raw(qts, SGX_IRQ));
    qtest_writel(qts, SGX_BASE + SGX_EVENT_HOST_ENABLE, SGX_SW_EVENT);
    g_assert_true(vic_line_raw(qts, SGX_IRQ));
    qtest_quit(qts);
}

static void test_sgx_jobs_complete(void)
{
    QTestState *qts = qtest_init(N90_ARGS);

    sgx_setup(qts);
    sgx_kick(qts);

    /* two render packets: only the last carries the stamp record, as for a multi item command */
    sgx_mem_write(qts, SGX_RENDER_RING + 0x000, 0x2c0);
    sgx_mem_write(qts, SGX_RENDER_RING + 0x090, 0);
    sgx_mem_write(qts, SGX_RENDER_RING + 0x2c0, 0x2c0);
    sgx_mem_write(qts, SGX_RENDER_RING + 0x2c0 + 0x90, 1);
    sgx_mem_write(qts, SGX_RENDER_RING + 0x2c0 + 0x94, 7);
    sgx_mem_write(qts, SGX_RENDER_RING + 0x2c0 + 0x98, SGX_STAMP);
    /* the second packet also points at a busy command slot, which the job releases */
    sgx_mem_write(qts, SGX_RENDER_RING + 0x2c0 + 0x100, SGX_SLOT);
    sgx_mem_write(qts, SGX_SLOT + 0x94, SGX_SLOT + 0x19c);
    sgx_mem_write(qts, SGX_SLOT + 0x19c, 1);
    sgx_mem_write(qts, SGX_RENDER_INDEX, 0x580);
    sgx_queue(qts, 0xf0, SGX_RENDER_JOB);
    sgx_queue(qts, 0xf0, SGX_RENDER_JOB);
    sgx_kick(qts);
    /* a record holds the stamp before the job, so completion stores one more */
    g_assert_cmphex(sgx_mem_read(qts, SGX_STAMP), ==, 8);
    g_assert_cmphex(sgx_mem_read(qts, SGX_RENDER_INDEX + 4), ==, 0x580);
    g_assert_cmphex(sgx_mem_read(qts, SGX_CMD_INDEX + 4), ==, 2);
    g_assert_cmphex(sgx_mem_read(qts, SGX_SLOT + 0x19c), ==, 0);
    g_assert_cmpuint(sgx_counter(qts, "slots"), ==, 1);

    /* a transfer packet keeps its size at +0x68 and its records at +0x70 */
    sgx_mem_write(qts, SGX_XFER_RING + 0x68, 0x4c0);
    sgx_mem_write(qts, SGX_XFER_RING + 0x70, 1);
    sgx_mem_write(qts, SGX_XFER_RING + 0x74, 8);
    sgx_mem_write(qts, SGX_XFER_RING + 0x78, SGX_STAMP);
    sgx_mem_write(qts, SGX_XFER_INDEX, 0x4c0);
    sgx_queue(qts, 0xce, SGX_XFER_JOB);
    sgx_kick(qts);
    g_assert_cmphex(sgx_mem_read(qts, SGX_STAMP), ==, 9);
    g_assert_cmphex(sgx_mem_read(qts, SGX_XFER_INDEX + 4), ==, 0x4c0);
    g_assert_cmphex(sgx_mem_read(qts, SGX_CMD_INDEX + 4), ==, 3);
    g_assert_cmpuint(sgx_counter(qts, "stamps"), ==, 2);

    /* a corrupt packet size drops the rest of the ring instead of looping */
    sgx_mem_write(qts, SGX_RENDER_RING + 0x580, 0);
    sgx_mem_write(qts, SGX_RENDER_INDEX, 0x840);
    sgx_queue(qts, 0xf0, SGX_RENDER_JOB);
    sgx_kick(qts);
    g_assert_cmphex(sgx_mem_read(qts, SGX_RENDER_INDEX + 4), ==, 0x840);
    g_assert_cmphex(sgx_mem_read(qts, SGX_STAMP), ==, 9);
    qtest_quit(qts);
}

/*
 * software renderer wiring: a render packet whose pixel event, end of tile program (render 99 of the
 * lock screen capture) and code base lead to a 640 x 960 surface at 0xe0000000, with an empty vdm
 * stream. nothing is drawn, so the surface must come back as it was, and the job must still complete.
 */
#define SGX_R_CMD           (SGX_DEV + 0xe000)
#define SGX_R_PDS           (SGX_DEV + 0xf000)
#define SGX_R_VDM           (SGX_DEV + 0x30000)
#define SGX_R_CODE          (SGX_DEV + 0x38000)
#define SGX_USE_CODE_BASE2  0xa14
#define SGX_BIF_TILE1       0xc10
/* the range ios 5 programs at boot: 0xe0000000 to 0xefffffff tiled with a 4 kb row stride */
#define SGX_BIF_IOS5_TILE1  0x0beffe00u
#define SGX_R_TARGET        0xe0000000u
#define SGX_R_TARGET_PHYS   0x48100000ULL
#define SGX_R_BANDS         60
#define SGX_R_BAND_PAGES    10
#define SGX_R_STRIDE        0x10000u

static const uint32_t sgx_r_pds[] = {
    0x00004e02, 0x00000000, 0x00004f02, 0x08000000, 0x0007f800, 0x10000000, 0x07f80000, 0x08000000,
    0x00000000, 0x18000000, 0x00005602, 0x20000000, 0x00000008, 0x00000002, 0x00000004, 0x00000000,
    0xcf821070, 0x8700c100, 0x90000005, 0x07000305, 0xaf000000, 0xcf821470, 0x8700c100, 0x90000013,
    0xf7800b70, 0xcf08c070, 0xc70ac030, 0xf7800b70, 0xcf0cc070, 0xc760c030, 0xf7811970, 0xcf0ec070,
    0xc760c030, 0x07603605, 0xaf000000, 0xcf821870, 0x8700c100, 0x90000017, 0x07040385, 0xaf000000,
};
static const uint32_t sgx_r_task_a[] = { 0x00000000, 0xf8348000 };
static const uint32_t sgx_r_task_eot[] = {
    0x00000000, 0xfca00000, 0x003bf27f, 0xfca00010, 0x005f8000, 0xfca000f0,
    0x00600000, 0xfca38000, 0x04200080, 0xfb200000, 0x01208180, 0xfb240000,
};
static const uint32_t sgx_r_task_b[] = { 0x00000000, 0xfca00000, 0x81200000, 0xfb260000 };

static void sgx_mem_write_words(QTestState *qts, uint32_t dva, const uint32_t *words, size_t n)
{
    for (size_t i = 0; i < n; i++) {
        sgx_mem_write(qts, dva + i * 4, words[i]);
    }
}

/* physical address of a byte of the tiled target surface, bands 0x10000 apart in device space */
static uint64_t sgx_r_target_pa(uint32_t dva)
{
    uint32_t off = dva - SGX_R_TARGET;

    return SGX_R_TARGET_PHYS + (uint64_t)(off / SGX_R_STRIDE) * SGX_R_BAND_PAGES * 0x1000 +
           off % SGX_R_STRIDE;
}

/* maps the target surface (ten of every sixteen pages of each band) behind its own page table */
static void sgx_r_map_target(QTestState *qts)
{
    uint32_t pt = SGX_PT + 0x1000;

    qtest_writel(qts, SGX_PD + (SGX_R_TARGET >> 22) * 4, pt | 1);
    for (unsigned band = 0; band < SGX_R_BANDS; band++) {
        for (unsigned page = 0; page < SGX_R_BAND_PAGES; page++) {
            uint32_t dva = SGX_R_TARGET + band * SGX_R_STRIDE + page * 0x1000;

            qtest_writel(qts, pt + ((dva >> 12) & 0x3ff) * 4,
                         (uint32_t)(SGX_R_TARGET_PHYS + (band * SGX_R_BAND_PAGES + page) * 0x1000) | 1);
        }
    }
}

/* one render packet in the ring at offset 0, stamp record included */
static void sgx_r_queue_render(QTestState *qts, uint32_t vdm)
{
    sgx_mem_write(qts, SGX_RENDER_RING + 0x000, 0x2c0);
    sgx_mem_write(qts, SGX_RENDER_RING + 0x04c, SGX_R_CMD);
    sgx_mem_write(qts, SGX_RENDER_RING + 0x090, 1);
    sgx_mem_write(qts, SGX_RENDER_RING + 0x094, 3);
    sgx_mem_write(qts, SGX_RENDER_RING + 0x098, SGX_STAMP);
    sgx_mem_write(qts, SGX_RENDER_RING + 0x25c, vdm);
    sgx_mem_write(qts, SGX_R_CMD + 0x54, SGX_R_PDS);
    sgx_mem_write(qts, SGX_R_CMD + 0x58, 4);
    sgx_mem_write(qts, SGX_R_VDM, 0xc0000000);
    sgx_mem_write_words(qts, SGX_R_PDS, sgx_r_pds, ARRAY_SIZE(sgx_r_pds));
    sgx_mem_write_words(qts, SGX_R_CODE + 0x4e0, sgx_r_task_a, ARRAY_SIZE(sgx_r_task_a));
    sgx_mem_write_words(qts, SGX_R_CODE + 0x560, sgx_r_task_eot, ARRAY_SIZE(sgx_r_task_eot));
    sgx_mem_write_words(qts, SGX_R_CODE + 0x4f0, sgx_r_task_b, ARRAY_SIZE(sgx_r_task_b));
    qtest_writel(qts, SGX_BASE + SGX_USE_CODE_BASE2, SGX_R_CODE >> 7);
    /* the pbe words describe the swap chain as linear rows of 1024 pixels; the bif turns them into tiles */
    qtest_writel(qts, SGX_BASE + SGX_BIF_TILE1, SGX_BIF_IOS5_TILE1);
    sgx_mem_write(qts, SGX_RENDER_INDEX, 0x2c0);
    sgx_queue(qts, 0xf0, SGX_RENDER_JOB);
    sgx_kick(qts);
}

static void test_sgx_render_empty_scene(void)
{
    QTestState *qts = qtest_init(N90_ARGS);
    uint32_t pixel_dva = SGX_R_TARGET + 3 * 256 + 5 * 4;

    sgx_setup(qts);
    sgx_r_map_target(qts);
    sgx_kick(qts);
    qtest_writel(qts, sgx_r_target_pa(pixel_dva), 0x11223344);

    sgx_r_queue_render(qts, SGX_R_VDM);
    g_assert_cmpuint(sgx_counter(qts, "renders"), ==, 1);
    g_assert_cmpuint(sgx_counter(qts, "draws"), ==, 0);
    g_assert_cmpuint(sgx_counter(qts, "render-errors"), ==, 0);
    /* nothing was drawn, so no row is written back and the surface keeps what the guest left */
    g_assert_cmphex(qtest_readl(qts, sgx_r_target_pa(pixel_dva)), ==, 0x11223344);
    g_assert_cmphex(sgx_mem_read(qts, SGX_STAMP), ==, 4);
    g_assert_cmphex(sgx_mem_read(qts, SGX_RENDER_INDEX + 4), ==, 0x2c0);
    qtest_quit(qts);
}

static void test_sgx_render_unmapped_target(void)
{
    QTestState *qts = qtest_init(N90_ARGS);

    sgx_setup(qts);
    sgx_kick(qts);

    /* the surface has no page table: the render is counted as failed and the job still completes */
    sgx_r_queue_render(qts, SGX_R_VDM);
    g_assert_cmpuint(sgx_counter(qts, "render-errors"), ==, 1);
    g_assert_cmpuint(sgx_counter(qts, "draws"), ==, 0);
    g_assert_cmphex(sgx_mem_read(qts, SGX_STAMP), ==, 4);
    g_assert_cmphex(sgx_mem_read(qts, SGX_RENDER_INDEX + 4), ==, 0x2c0);
    qtest_quit(qts);
}

/*
 * a command drains the packets that were on the ring at its kick only: one queued later belongs to a later kick,
 * whose mmu and code base registers may differ, so it stays put until that kick
 */
static void test_sgx_jobs_bounded_by_kick(void)
{
    QTestState *qts = qtest_init(N90_ARGS);

    sgx_setup(qts);
    sgx_kick(qts);
    sgx_mem_write(qts, SGX_XFER_RING + 0x68, 0x4c0);
    sgx_mem_write(qts, SGX_XFER_RING + 0x70, 1);
    sgx_mem_write(qts, SGX_XFER_RING + 0x74, 8);
    sgx_mem_write(qts, SGX_XFER_RING + 0x78, SGX_STAMP);
    sgx_mem_write(qts, SGX_XFER_RING + 0x4c0 + 0x68, 0x4c0);
    sgx_mem_write(qts, SGX_XFER_RING + 0x4c0 + 0x70, 1);
    sgx_mem_write(qts, SGX_XFER_RING + 0x4c0 + 0x74, 9);
    sgx_mem_write(qts, SGX_XFER_RING + 0x4c0 + 0x78, SGX_STAMP);
    sgx_mem_write(qts, SGX_XFER_INDEX, 0x4c0);
    sgx_queue(qts, 0xce, SGX_XFER_JOB);
    qtest_writel(qts, SGX_BASE + SGX_EVENT_KICK, 1);
    /* the second packet arrives while the first may still be on the worker */
    sgx_mem_write(qts, SGX_XFER_INDEX, 0x980);
    sgx_kick(qts);
    g_assert_cmphex(sgx_mem_read(qts, SGX_XFER_INDEX + 4), ==, 0x4c0);
    g_assert_cmphex(sgx_mem_read(qts, SGX_STAMP), ==, 9);
    sgx_queue(qts, 0xce, SGX_XFER_JOB);
    sgx_kick(qts);
    g_assert_cmphex(sgx_mem_read(qts, SGX_XFER_INDEX + 4), ==, 0x980);
    g_assert_cmphex(sgx_mem_read(qts, SGX_STAMP), ==, 10);
    qtest_quit(qts);
}

/* without render-async the job completes inside the kick write itself, before the helper's wait */
static void test_sgx_jobs_sync(void)
{
    QTestState *qts = qtest_initf(N90_ARGS " -global s5l8930-sgx535.render-async=off");

    sgx_setup(qts);
    sgx_kick(qts);
    sgx_mem_write(qts, SGX_XFER_RING + 0x68, 0x4c0);
    sgx_mem_write(qts, SGX_XFER_RING + 0x70, 1);
    sgx_mem_write(qts, SGX_XFER_RING + 0x74, 8);
    sgx_mem_write(qts, SGX_XFER_RING + 0x78, SGX_STAMP);
    sgx_mem_write(qts, SGX_XFER_INDEX, 0x4c0);
    sgx_queue(qts, 0xce, SGX_XFER_JOB);
    qtest_writel(qts, SGX_BASE + SGX_EVENT_KICK, 1);
    g_assert_cmphex(sgx_mem_read(qts, SGX_STAMP), ==, 9);
    g_assert_cmphex(sgx_mem_read(qts, SGX_XFER_INDEX + 4), ==, 0x4c0);
    g_assert_cmpuint(sgx_counter(qts, "jobs-pending"), ==, 0);
    qtest_quit(qts);
}

static void test_sgx_render_unreachable_programs(void)
{
    QTestState *qts = qtest_init(N90_ARGS);

    sgx_setup(qts);
    sgx_kick(qts);

    /* the guest's test packets of other tests point nowhere: a packet without a vdm stream fails cleanly */
    sgx_mem_write(qts, SGX_RENDER_RING + 0x000, 0x2c0);
    sgx_mem_write(qts, SGX_RENDER_INDEX, 0x2c0);
    sgx_queue(qts, 0xf0, SGX_RENDER_JOB);
    sgx_kick(qts);
    g_assert_cmpuint(sgx_counter(qts, "render-errors"), ==, 1);
    g_assert_cmphex(sgx_mem_read(qts, SGX_RENDER_INDEX + 4), ==, 0x2c0);
    qtest_quit(qts);
}

static void test_sgx_render_off(void)
{
    QTestState *qts = qtest_initf(N90_ARGS " -global s5l8930-sgx535.render=off");

    sgx_setup(qts);
    sgx_r_map_target(qts);
    sgx_kick(qts);
    sgx_r_queue_render(qts, SGX_R_VDM);
    g_assert_cmpuint(sgx_counter(qts, "renders"), ==, 1);
    g_assert_cmpuint(sgx_counter(qts, "render-errors"), ==, 0);
    g_assert_cmpuint(sgx_counter(qts, "render-us"), ==, 0);
    g_assert_cmphex(sgx_mem_read(qts, SGX_STAMP), ==, 4);
    qtest_quit(qts);
}

/*
 * the vulkan pixel stage on the software device, and a device name that matches nothing: either way the
 * render completes like on the cpu (a build without vulkan, or a host without the device, stays on the cpu)
 */
static void test_sgx_render_vulkan(void)
{
    const char *devices[] = { "cpu", "no-such-gpu" };

    for (size_t i = 0; i < ARRAY_SIZE(devices); i++) {
        QTestState *qts = qtest_initf(N90_ARGS " -global s5l8930-sgx535.renderer=vulkan"
                                      " -global s5l8930-sgx535.render-device=%s", devices[i]);
        uint32_t pixel_dva = SGX_R_TARGET + 3 * 256 + 5 * 4;

        sgx_setup(qts);
        sgx_r_map_target(qts);
        sgx_kick(qts);
        qtest_writel(qts, sgx_r_target_pa(pixel_dva), 0x11223344);
        sgx_r_queue_render(qts, SGX_R_VDM);
        g_assert_cmpuint(sgx_counter(qts, "renders"), ==, 1);
        g_assert_cmpuint(sgx_counter(qts, "render-errors"), ==, 0);
        g_assert_cmphex(qtest_readl(qts, sgx_r_target_pa(pixel_dva)), ==, 0x11223344);
        g_assert_cmphex(sgx_mem_read(qts, SGX_STAMP), ==, 4);
        qtest_quit(qts);
    }
}

static void test_sgx_power_down(void)
{
    QTestState *qts = qtest_init(N90_ARGS);

    sgx_setup(qts);
    sgx_kick(qts);
    g_assert_cmphex(qtest_readl(qts, SGX_BASE + SGX_USE_IDLE), ==, 0);
    sgx_queue(qts, 0x83, 1);
    sgx_kick(qts);
    g_assert_cmphex(sgx_mem_read(qts, SGX_HOSTCTL + 4) & 8, ==, 8);
    g_assert_cmphex(qtest_readl(qts, SGX_BASE + SGX_USE_IDLE), ==, 0xaaaaaaaa);
    /* clocks report ungated and the bus idle, which the power down sequence polls */
    g_assert_cmphex(qtest_readl(qts, SGX_BASE + 0x004), ==, 0);
    g_assert_cmphex(qtest_readl(qts, SGX_BASE + 0xca8), ==, 0);

    /* power up again clears the running bit before its kick, and the microkernel sets it */
    sgx_mem_write(qts, SGX_HOSTCTL, 0);
    sgx_kick(qts);
    g_assert_cmphex(sgx_mem_read(qts, SGX_HOSTCTL) & 1, ==, 1);
    g_assert_cmphex(qtest_readl(qts, SGX_BASE + SGX_USE_IDLE), ==, 0);
    qtest_quit(qts);
}

/* walks one dump record: returns the offset past it, or 0 when the bytes run out */
static size_t sgx_dump_record(const uint8_t *buf, size_t len, size_t off, uint32_t *kind,
                              uint32_t *packet, uint32_t *nblocks)
{
    if (off < len && ldl_le_p(buf + off) != 0x50584753u) {
        return 0;
    }
    if (off + 20 > len || ldl_le_p(buf + off) != 0x50584753u) {
        return 0;
    }
    *kind = ldl_le_p(buf + off + 4);
    *packet = ldl_le_p(buf + off + 12);
    *nblocks = ldl_le_p(buf + off + 16);
    off += 20;
    for (uint32_t i = 0; i < *nblocks; i++) {
        g_assert_cmpuint(off + 20, <=, len);
        off += 20 + ldl_le_p(buf + off + 16);
    }
    g_assert_cmpuint(off, <=, len);
    return off;
}

/* finds the block captured from a device address in the record starting at off */
static const uint8_t *sgx_dump_block(const uint8_t *buf, size_t off, uint32_t dva,
                                     uint32_t *depth, uint32_t *blen)
{
    uint32_t nblocks = ldl_le_p(buf + off + 16);

    off += 20;
    for (uint32_t i = 0; i < nblocks; i++) {
        uint32_t len = ldl_le_p(buf + off + 16);

        if (ldl_le_p(buf + off) == dva) {
            *depth = ldl_le_p(buf + off + 4);
            g_assert_cmphex(ldl_le_p(buf + off + 8), ==, sgx_pa(dva));
            *blen = len;
            return buf + off + 20;
        }
        off += 20 + len;
    }
    return NULL;
}

static void test_sgx_dump(void)
{
    g_autoptr(GError) err = NULL;
    g_autofree char *path = NULL;
    g_autofree uint8_t *buf = NULL;
    const uint8_t *slot;
    uint32_t kind, packet, nblocks, depth, blen;
    size_t len, off, next;
    int fd = g_file_open_tmp("fourscore-sgxdump-XXXXXX", &path, &err);
    QTestState *qts;

    g_assert_cmpint(fd, >=, 0);
    close(fd);
    qts = qtest_initf(N90_ARGS " -global s5l8930-sgx535.dump=%s", path);
    sgx_setup(qts);
    sgx_kick(qts);

    /* a render packet whose word points at a busy slot, then a transfer packet */
    sgx_mem_write(qts, SGX_RENDER_RING + 0x000, 0x2c0);
    sgx_mem_write(qts, SGX_RENDER_RING + 0x100, SGX_SLOT);
    sgx_mem_write(qts, SGX_SLOT + 0x94, SGX_SLOT + 0x19c);
    sgx_mem_write(qts, SGX_SLOT + 0x19c, 1);
    sgx_mem_write(qts, SGX_RENDER_INDEX, 0x2c0);
    sgx_queue(qts, 0xf0, SGX_RENDER_JOB);
    sgx_mem_write(qts, SGX_XFER_RING + 0x68, 0x4c0);
    sgx_mem_write(qts, SGX_XFER_INDEX, 0x4c0);
    sgx_queue(qts, 0xce, SGX_XFER_JOB);
    sgx_kick(qts);
    g_assert_cmpuint(sgx_counter(qts, "renders"), ==, 1);
    g_assert_cmpuint(sgx_counter(qts, "transfers"), ==, 1);
    qtest_quit(qts);

    g_assert_true(g_file_get_contents(path, (gchar **)&buf, &len, &err));
    g_assert_cmpuint(len, >, 8);
    g_assert_cmpmem(buf, 8, "SGXDUMP1", 8);

    /* the mmu mapping comes first: the SGX_PAGES pages sgx_setup maps, in device address order */
    g_assert_cmphex(ldl_le_p(buf + 8), ==, 0x4d584753u);
    g_assert_cmpuint(ldl_le_p(buf + 16), ==, SGX_PAGES);
    g_assert_cmphex((uint32_t)ldl_le_p(buf + 20), ==, SGX_DEV);
    g_assert_cmphex(ldl_le_p(buf + 24), ==, SGX_PHYS);
    g_assert_cmphex((uint32_t)ldl_le_p(buf + 20 + (SGX_PAGES - 1) * 8), ==, SGX_DEV + (SGX_PAGES - 1) * 0x1000);
    off = 20 + SGX_PAGES * 8;

    next = sgx_dump_record(buf, len, off, &kind, &packet, &nblocks);
    g_assert_cmpuint(next, >, 0);
    g_assert_cmpuint(kind, ==, 1);
    g_assert_cmphex(packet, ==, SGX_RENDER_RING);
    g_assert_nonnull(sgx_dump_block(buf, off, SGX_RENDER_RING, &depth, &blen));
    g_assert_cmpuint(depth, ==, 0);
    g_assert_cmpuint(blen, ==, 0x2c0);
    /* the slot is captured one level down, still busy since capture precedes completion */
    slot = sgx_dump_block(buf, off, SGX_SLOT, &depth, &blen);
    g_assert_nonnull(slot);
    g_assert_cmpuint(depth, ==, 1);
    g_assert_cmpuint(blen, ==, 0x200);
    g_assert_cmphex(ldl_le_p(slot + 0x19c), ==, 1);
    /* and the slot's own pointer to its busy word is followed at depth 2 */
    g_assert_nonnull(sgx_dump_block(buf, off, SGX_SLOT + 0x19c, &depth, &blen));
    g_assert_cmpuint(depth, ==, 2);

    /* the mapping did not change, so the transfer record follows directly */
    off = next;
    next = sgx_dump_record(buf, len, off, &kind, &packet, &nblocks);
    g_assert_cmpuint(next, ==, len);
    g_assert_cmpuint(kind, ==, 2);
    g_assert_cmphex(packet, ==, SGX_XFER_RING);
    unlink(path);
}

#define SGX_USE_CODE_BASE0  0xa0c
#define SGX_CODE            (SGX_DEV + 0x30000)
#define SGX_CODE_PAGES      (SGX_PAGES - 0x30)

/* skips the usse code page records at off; counts them and returns the offset past the last */
static size_t sgx_dump_pages(const uint8_t *buf, size_t len, size_t off, uint32_t *count,
                             uint32_t *first_dva)
{
    *count = 0;
    while (off + 20 + 0x1000 <= len && ldl_le_p(buf + off) == 0x47584753u) {
        if (!*count) {
            *first_dva = (uint32_t)ldl_le_p(buf + off + 8);
        }
        g_assert_cmphex((uint32_t)ldl_le_p(buf + off + 12), ==, sgx_pa((uint32_t)ldl_le_p(buf + off + 8)));
        (*count)++;
        off += 20 + 0x1000;
    }
    return off;
}

static void sgx_dump_render(QTestState *qts, uint32_t ring_off)
{
    sgx_mem_write(qts, SGX_RENDER_RING + ring_off, 0x2c0);
    /* a vdm style packed pointer: type 4 in the top nibble, the address >> 4 below it */
    sgx_mem_write(qts, SGX_RENDER_RING + ring_off + 0x104, 0x40000000u | (SGX_STAMP >> 4));
    sgx_mem_write(qts, SGX_RENDER_INDEX, ring_off + 0x2c0);
    sgx_queue(qts, 0xf0, SGX_RENDER_JOB);
    sgx_kick(qts);
}

static void test_sgx_dump_code(void)
{
    g_autoptr(GError) err = NULL;
    g_autofree char *path = NULL;
    g_autofree uint8_t *buf = NULL;
    uint32_t kind, packet, nblocks, depth, blen, count, first = 0;
    size_t len, off;
    int fd = g_file_open_tmp("fourscore-sgxdump-XXXXXX", &path, &err);
    QTestState *qts;

    g_assert_cmpint(fd, >=, 0);
    close(fd);
    qts = qtest_initf(N90_ARGS " -global s5l8930-sgx535.dump=%s", path);
    sgx_setup(qts);
    sgx_kick(qts);
    /* code base 0 in 128 byte units, with the data master bits the kext sets */
    qtest_writel(qts, SGX_BASE + SGX_USE_CODE_BASE0, 0x06000000u | (SGX_CODE >> 7));
    sgx_mem_write(qts, SGX_CODE, 0xdeadbeef);
    sgx_dump_render(qts, 0);
    sgx_dump_render(qts, 0x2c0);
    sgx_mem_write(qts, SGX_CODE + 0x1008, 0x12345678);
    sgx_dump_render(qts, 0x580);
    qtest_quit(qts);

    g_assert_true(g_file_get_contents(path, (gchar **)&buf, &len, &err));
    off = 8 + 12 + SGX_PAGES * 8;

    /* the code base registers come first, then every mapped page of the code window, then the packet */
    g_assert_cmphex((uint32_t)ldl_le_p(buf + off), ==, 0x42584753u);
    g_assert_cmphex((uint32_t)ldl_le_p(buf + off + 8), ==, 0x06000000u | (SGX_CODE >> 7));
    off += 8 + 16 * 4;
    off = sgx_dump_pages(buf, len, off, &count, &first);
    g_assert_cmpuint(count, ==, SGX_CODE_PAGES);
    g_assert_cmphex(first, ==, SGX_CODE);
    g_assert_cmphex((uint32_t)ldl_le_p(buf + off - SGX_CODE_PAGES * (20 + 0x1000) + 20), ==, 0xdeadbeef);
    g_assert_nonnull(sgx_dump_block(buf, off, SGX_STAMP, &depth, &blen));
    g_assert_cmpuint(depth, ==, 1);
    off = sgx_dump_record(buf, len, off, &kind, &packet, &nblocks);
    g_assert_cmpuint(off, >, 0);

    /* unchanged code is not written again */
    off = sgx_dump_pages(buf, len, off, &count, &first);
    g_assert_cmpuint(count, ==, 0);
    off = sgx_dump_record(buf, len, off, &kind, &packet, &nblocks);
    g_assert_cmpuint(off, >, 0);

    /* a changed page is written again, alone */
    off = sgx_dump_pages(buf, len, off, &count, &first);
    g_assert_cmpuint(count, ==, 1);
    g_assert_cmphex(first, ==, SGX_CODE + 0x1000);
    g_assert_cmphex((uint32_t)ldl_le_p(buf + off - 0x1000 + 8), ==, 0x12345678);
    off = sgx_dump_record(buf, len, off, &kind, &packet, &nblocks);
    g_assert_cmpuint(off, ==, len);
    unlink(path);
}

/* checks an 'SGXF' full snapshot at off holds every mapped page; returns the offset past it */
static size_t sgx_dump_full_record(const uint8_t *buf, size_t len, size_t off, uint32_t marker_dva,
                                   uint32_t marker)
{
    uint32_t count;
    bool seen = false;

    g_assert_cmpuint(off + 12, <=, len);
    g_assert_cmphex((uint32_t)ldl_le_p(buf + off), ==, 0x46584753u);
    count = ldl_le_p(buf + off + 8);
    g_assert_cmpuint(count, ==, SGX_PAGES);
    off += 12;
    for (uint32_t i = 0; i < count; i++) {
        uint32_t dva = ldl_le_p(buf + off);

        g_assert_cmpuint(off + 12 + 0x1000, <=, len);
        g_assert_cmphex((uint32_t)ldl_le_p(buf + off + 4), ==, sgx_pa(dva));
        if (dva == (marker_dva & ~0xfffu)) {
            g_assert_cmphex((uint32_t)ldl_le_p(buf + off + 12 + (marker_dva & 0xfff)), ==, marker);
            seen = true;
        }
        off += 12 + 0x1000;
    }
    g_assert_true(seen);
    return off;
}

static void test_sgx_dump_full(void)
{
    g_autoptr(GError) err = NULL;
    g_autofree char *path = NULL;
    g_autofree uint8_t *buf = NULL;
    uint32_t kind, packet, nblocks;
    size_t len, off;
    int fd = g_file_open_tmp("fourscore-sgxdump-XXXXXX", &path, &err);
    QTestState *qts;

    g_assert_cmpint(fd, >=, 0);
    close(fd);
    qts = qtest_initf(N90_ARGS " -global s5l8930-sgx535.dump=%s -global s5l8930-sgx535.dump-full=2",
                      path);
    sgx_setup(qts);
    sgx_kick(qts);
    sgx_mem_write(qts, SGX_DEV + 0x3f008, 0xfeedf00d);
    sgx_dump_render(qts, 0);
    sgx_dump_render(qts, 0x2c0);
    qtest_quit(qts);

    g_assert_true(g_file_get_contents(path, (gchar **)&buf, &len, &err));
    off = 8 + 12 + SGX_PAGES * 8;
    /* render 1 has no snapshot, render 2 has one right before its packet record */
    off = sgx_dump_record(buf, len, off, &kind, &packet, &nblocks);
    g_assert_cmpuint(off, >, 0);
    off = sgx_dump_full_record(buf, len, off, SGX_DEV + 0x3f008, 0xfeedf00d);
    off = sgx_dump_record(buf, len, off, &kind, &packet, &nblocks);
    g_assert_cmpuint(off, ==, len);
    g_assert_cmpuint(kind, ==, 1);
    unlink(path);
}

/* ---------------------------------------------------------------- vxd */

#define VXD_BASE            0x85000000ULL
#define VXD_IRQ             48
#define VXD_MTX_ENABLE      0x000
#define VXD_MTX_KICK        0x080
#define VXD_MTX_REG_RW_REQ  0x0fc
#define VXD_MTX_SOFT_RESET  0x200
#define VXD_MTX_DMA_DONE    0x348
#define VXD_DMA_COUNT       0x504
#define VXD_DMA_STATUS      0x50c
#define VXD_CONTROL         0x600
#define VXD_INT_STATUS      0x608
#define VXD_INT_CLEAR       0x60c
#define VXD_INT_ENABLE      0x610
#define VXD_MMU_DIR_BASE    0x694
#define VXD_INT_MTX         (1u << 14)
#define VXD_COMMS           0x2000
#define VXD_FW_FLAGS        0x2fd8
#define VXD_FW_SIGNATURE    0x2fe0
#define VXD_TO_HOST_DESC    0x2fe4
#define VXD_TO_HOST_RD      0x2fe8
#define VXD_TO_HOST_WR      0x2fec
#define VXD_TO_FW_DESC      0x2ff0
#define VXD_TO_FW_RD        0x2ff4
#define VXD_TO_FW_WR        0x2ffc

/* page directory and one page table in dram, mapping device space 0x00100000 onto VXD_PHYS */
#define VXD_PD              0x47e00000u
#define VXD_PT              0x47e01000u
#define VXD_DEV             0x00100000u
#define VXD_PHYS            0x47e10000u
#define VXD_PAGES           4

static uint32_t vxd_rd(QTestState *qts, uint32_t reg)
{
    return qtest_readl(qts, VXD_BASE + reg);
}

static void vxd_wr(QTestState *qts, uint32_t reg, uint32_t v)
{
    qtest_writel(qts, VXD_BASE + reg, v);
}

/* the start sequence of MSVDXStart (kext 0x80458094), up to the signature the driver polls for */
static void vxd_start(QTestState *qts)
{
    vxd_wr(qts, VXD_CONTROL, 0x11110100);
    g_assert_cmphex(vxd_rd(qts, VXD_CONTROL) & 0x100, ==, 0);
    vxd_wr(qts, VXD_CONTROL, 0);
    vxd_wr(qts, VXD_INT_ENABLE, 0);
    vxd_wr(qts, VXD_INT_CLEAR, 0xffffffff);
    vxd_wr(qts, VXD_MTX_SOFT_RESET, 1);
    for (uint32_t r = VXD_FW_SIGNATURE; r <= VXD_TO_FW_WR; r += 4) {
        vxd_wr(qts, r, 0);
    }
    vxd_wr(qts, VXD_FW_FLAGS, 5);
    /* firmware dma upload: both completion polls must pass */
    vxd_wr(qts, VXD_DMA_STATUS, 0);
    vxd_wr(qts, VXD_DMA_COUNT, 0x1000);
    vxd_wr(qts, VXD_DMA_COUNT, 0x1000 | 0x10000);
    g_assert_cmphex(vxd_rd(qts, VXD_DMA_STATUS) & 0x20000, !=, 0);
    g_assert_cmphex(vxd_rd(qts, VXD_MTX_DMA_DONE) & 1, ==, 1);
    vxd_wr(qts, VXD_MTX_REG_RW_REQ, 5);
    g_assert_cmphex(vxd_rd(qts, VXD_MTX_REG_RW_REQ) >> 31, ==, 1);
    g_assert_cmphex(vxd_rd(qts, VXD_FW_SIGNATURE), ==, 0);
    vxd_wr(qts, VXD_MTX_ENABLE, 1);
    g_assert_cmphex(vxd_rd(qts, VXD_FW_SIGNATURE), ==, 0xa5a5a5a5);
    vxd_wr(qts, VXD_INT_ENABLE, VXD_INT_MTX);
}

/*
 * ring descriptor: offset in bytes from the shared ram << 16 | size in words, the way the kext
 * reads it (0x80458d4a); returned as a word offset for the address math below
 */
static void vxd_ring(QTestState *qts, uint32_t desc_reg, uint32_t *off, uint32_t *size)
{
    uint32_t desc = vxd_rd(qts, desc_reg);

    g_assert_cmphex((desc >> 16) & 3, ==, 0);
    *off = (desc >> 16) / 4;
    *size = desc & 0xffff;
}

/* writes one message at the to-firmware write index, the way the kext's send does, without kicking */
static void vxd_send(QTestState *qts, const uint32_t *words, uint32_t count)
{
    uint32_t off, size, wr;

    vxd_ring(qts, VXD_TO_FW_DESC, &off, &size);
    wr = vxd_rd(qts, VXD_TO_FW_WR);
    for (uint32_t i = 0; i < count; i++) {
        vxd_wr(qts, VXD_COMMS + (off + wr) * 4, words[i]);
        wr = (wr + 1) % size;
    }
    vxd_wr(qts, VXD_TO_FW_WR, wr);
}

/* reads the next to-host message's first two words and advances the host read index past it */
static void vxd_receive(QTestState *qts, uint32_t *header, uint32_t *word1)
{
    uint32_t off, size, rd, words;

    vxd_ring(qts, VXD_TO_HOST_DESC, &off, &size);
    rd = vxd_rd(qts, VXD_TO_HOST_RD);
    g_assert_cmpuint(rd, !=, vxd_rd(qts, VXD_TO_HOST_WR));
    *header = vxd_rd(qts, VXD_COMMS + (off + rd) * 4);
    *word1 = vxd_rd(qts, VXD_COMMS + (off + (rd + 1) % size) * 4);
    words = ((*header & 0xff) + 3) / 4;
    vxd_wr(qts, VXD_TO_HOST_RD, (rd + words) % size);
}

static void vxd_render_message(uint32_t *msg, uint32_t pd, uint32_t cmdbuf, uint32_t fence)
{
    memset(msg, 0, 32);
    msg[0] = 32 | 0x81 << 8;
    msg[1] = pd;
    msg[2] = cmdbuf;
    msg[4] = fence;
}

static uint32_t vxd_counter(QTestState *qts, const char *name)
{
    QDict *rsp = qtest_qmp(qts, "{ 'execute': 'qom-get', 'arguments': { 'path': %s, "
                           "'property': %s } }", SOC_PATH "/vxd", name);
    uint32_t v;

    g_assert(qdict_haskey(rsp, "return"));
    v = qdict_get_int(rsp, "return");
    qobject_unref(rsp);
    return v;
}

static void test_vxd_start(void)
{
    QTestState *qts = qtest_init(N90_ARGS);
    uint32_t fw_off, fw_size, host_off, host_size;

    /* without a start the window holds still: no signature, no rings */
    g_assert_cmphex(vxd_rd(qts, VXD_FW_SIGNATURE), ==, 0);
    vxd_start(qts);
    vxd_ring(qts, VXD_TO_FW_DESC, &fw_off, &fw_size);
    vxd_ring(qts, VXD_TO_HOST_DESC, &host_off, &host_size);
    g_assert_cmpuint(fw_size, >=, 16);
    g_assert_cmpuint(host_size, >=, 16);
    /* both rings stay clear of each other and of the control words from 0x2fd8 */
    g_assert_true(fw_off + fw_size <= host_off || host_off + host_size <= fw_off);
    g_assert_cmpuint(VXD_COMMS + (fw_off + fw_size) * 4, <=, VXD_FW_FLAGS);
    g_assert_cmpuint(VXD_COMMS + (host_off + host_size) * 4, <=, VXD_FW_FLAGS);
    g_assert_false(vic_line_raw(qts, VXD_IRQ));
    qtest_quit(qts);
}

static void test_vxd_render_completes(void)
{
    QTestState *qts = qtest_init(N90_ARGS);
    uint32_t msg[8], header, fence;

    /* a kick before the firmware runs is ignored */
    vxd_wr(qts, VXD_MTX_KICK, 1);
    g_assert_false(vic_line_raw(qts, VXD_IRQ));
    g_assert_cmpuint(vxd_counter(qts, "messages"), ==, 0);

    vxd_start(qts);
    vxd_render_message(msg, 0, 0, 0x1234);
    vxd_send(qts, msg, 8);
    vxd_wr(qts, VXD_MTX_KICK, 1);
    /* consumed, answered with a completion carrying the fence, and signalled on irq 48 */
    g_assert_cmpuint(vxd_rd(qts, VXD_TO_FW_RD), ==, vxd_rd(qts, VXD_TO_FW_WR));
    g_assert_cmphex(vxd_rd(qts, VXD_INT_STATUS) & VXD_INT_MTX, !=, 0);
    g_assert_true(vic_line_raw(qts, VXD_IRQ));
    vxd_receive(qts, &header, &fence);
    g_assert_cmphex(header, ==, 12 | 0xc0 << 8);
    g_assert_cmphex(fence, ==, 0x1234);
    g_assert_cmpuint(vxd_rd(qts, VXD_TO_HOST_RD), ==, vxd_rd(qts, VXD_TO_HOST_WR));
    vxd_wr(qts, VXD_INT_CLEAR, VXD_INT_MTX);
    g_assert_false(vic_line_raw(qts, VXD_IRQ));
    g_assert_cmpuint(vxd_counter(qts, "renders"), ==, 1);

    /* the enable register gates the line but not the status */
    vxd_wr(qts, VXD_INT_ENABLE, 0);
    vxd_render_message(msg, 0, 0, 0x1235);
    vxd_send(qts, msg, 8);
    vxd_wr(qts, VXD_MTX_KICK, 1);
    g_assert_false(vic_line_raw(qts, VXD_IRQ));
    g_assert_cmphex(vxd_rd(qts, VXD_INT_STATUS) & VXD_INT_MTX, !=, 0);
    vxd_wr(qts, VXD_INT_ENABLE, VXD_INT_MTX);
    g_assert_true(vic_line_raw(qts, VXD_IRQ));
    qtest_quit(qts);
}

static void test_vxd_padding_wraps(void)
{
    QTestState *qts = qtest_init(N90_ARGS);
    uint32_t msg[8], off, size, header, fence;

    vxd_start(qts);
    vxd_ring(qts, VXD_TO_FW_DESC, &off, &size);
    /* two words before the end: the kext pads to the end and starts the message at word 0 */
    vxd_wr(qts, VXD_TO_FW_RD, size - 2);
    vxd_wr(qts, VXD_TO_FW_WR, size - 2);
    vxd_wr(qts, VXD_COMMS + (off + size - 2) * 4, 8 | 0x00 << 8);
    vxd_wr(qts, VXD_TO_FW_WR, 0);
    vxd_render_message(msg, 0, 0, 0x77);
    vxd_send(qts, msg, 8);
    vxd_wr(qts, VXD_MTX_KICK, 1);
    g_assert_cmpuint(vxd_rd(qts, VXD_TO_FW_RD), ==, 8);
    vxd_receive(qts, &header, &fence);
    g_assert_cmphex(fence, ==, 0x77);
    g_assert_cmpuint(vxd_counter(qts, "messages"), ==, 1);
    qtest_quit(qts);
}

static void test_vxd_to_host_full(void)
{
    QTestState *qts = qtest_init(N90_ARGS);
    uint32_t msg[8], off, size, sent, used;

    vxd_start(qts);
    vxd_ring(qts, VXD_TO_HOST_DESC, &off, &size);
    g_assert_cmpuint(off * 4 + size * 4, <=, VXD_FW_FLAGS - VXD_COMMS);
    /* replies are three words; the host never drains, so the ring fills and further replies drop */
    sent = size / 3 + 2;
    for (uint32_t i = 0; i < sent; i++) {
        vxd_render_message(msg, 0, 0, i);
        vxd_send(qts, msg, 8);
        vxd_wr(qts, VXD_MTX_KICK, 1);
    }
    g_assert_cmpuint(vxd_counter(qts, "renders"), ==, sent);
    g_assert_cmpuint(vxd_counter(qts, "replies-dropped"), >=, 2);
    /* the ring is never overrun: it holds whole replies only, as many as fit in size - 1 words */
    used = (vxd_rd(qts, VXD_TO_HOST_WR) + size - vxd_rd(qts, VXD_TO_HOST_RD)) % size;
    g_assert_cmpuint(used, ==, (size - 1) / 3 * 3);
    g_assert_true(vic_line_raw(qts, VXD_IRQ));
    /* a reset stops the firmware and drops the pending interrupt */
    vxd_wr(qts, VXD_CONTROL, 0x11110100);
    g_assert_false(vic_line_raw(qts, VXD_IRQ));
    vxd_wr(qts, VXD_MTX_KICK, 1);
    g_assert_cmpuint(vxd_counter(qts, "renders"), ==, sent);
    qtest_quit(qts);
}

/* reads a little endian u32 of a dump at *off, advancing it */
static uint32_t vxd_dump_u32(const uint8_t *buf, size_t len, size_t *off)
{
    uint32_t v;

    g_assert_cmpuint(*off + 4, <=, len);
    v = ldl_le_p(buf + *off);
    *off += 4;
    return v;
}

static void test_vxd_dump(void)
{
    g_autoptr(GError) err = NULL;
    g_autofree char *path = NULL;
    g_autofree uint8_t *buf = NULL;
    uint32_t msg[8], words, nblocks, found = 0;
    size_t len, off;
    int fd = g_file_open_tmp("fourscore-vxddump-XXXXXX", &path, &err);
    QTestState *qts;

    g_assert_cmpint(fd, >=, 0);
    close(fd);
    qts = qtest_initf(N90_ARGS " -global s5l8930-vxd375.dump=%s", path);
    /* command buffer on device page 0 names a bitstream at device page 2 + 0x80 */
    qtest_writel(qts, VXD_PD + (VXD_DEV >> 22) * 4, VXD_PT | 1);
    for (unsigned n = 0; n < VXD_PAGES; n++) {
        qtest_writel(qts, VXD_PT + (((VXD_DEV >> 12) + n) & 0x3ff) * 4, (VXD_PHYS + n * 0x1000) | 1);
    }
    qtest_writel(qts, VXD_PHYS + 0x10, 0xa0000020);
    qtest_writel(qts, VXD_PHYS + 0x14, VXD_DEV + 0x2080);
    qtest_writel(qts, VXD_PHYS + 0x2080, 0x6588b800);
    vxd_wr(qts, VXD_MMU_DIR_BASE, VXD_PD);
    vxd_start(qts);
    vxd_render_message(msg, VXD_PD | 1, VXD_DEV, 9);
    vxd_send(qts, msg, 8);
    vxd_wr(qts, VXD_MTX_KICK, 1);
    qtest_quit(qts);

    g_assert_true(g_file_get_contents(path, (gchar **)&buf, &len, &err));
    g_assert_cmpuint(len, >, 8);
    g_assert_cmpmem(buf, 8, "VXDDUMP1", 8);
    off = 8;
    g_assert_cmphex(vxd_dump_u32(buf, len, &off), ==, 0x4d445856);
    g_assert_cmpuint(vxd_dump_u32(buf, len, &off), ==, 1);
    g_assert_cmphex(vxd_dump_u32(buf, len, &off), ==, VXD_PD);
    words = vxd_dump_u32(buf, len, &off);
    g_assert_cmpuint(words, ==, 8);
    off += words * 4;
    nblocks = vxd_dump_u32(buf, len, &off);
    g_assert_cmpuint(nblocks, >=, 2);
    for (uint32_t i = 0; i < nblocks; i++) {
        uint32_t dva = vxd_dump_u32(buf, len, &off);
        uint32_t depth = vxd_dump_u32(buf, len, &off);
        uint32_t blen;

        vxd_dump_u32(buf, len, &off);
        off += 8;
        blen = vxd_dump_u32(buf, len, &off);
        g_assert_cmpuint(off + blen, <=, len);
        /* the bitstream block starts 64 bytes early so the bytes ahead of the pointer are kept */
        if (depth == 2 && dva == VXD_DEV + 0x2040) {
            g_assert_cmphex(ldl_le_p(buf + off + 0x40), ==, 0x6588b800);
            found++;
        }
        off += blen;
    }
    g_assert_cmpuint(found, ==, 1);
    g_assert_cmpuint(off, ==, len);
    unlink(path);
}

/*
 * web remote: a client on loopback (an allowed address) speaks to the machine's remote over a real
 * socket. without a guest nothing presents frames, so input is checked where qtest can see it: the
 * skin's button outputs and its rotation property
 */
#define REMOTE_CODE "qtest-access-code-0123456789"

typedef struct RemoteFixture {
    QTestState *qts;
    char *dir;
    char *code_file;
    int port;
} RemoteFixture;

/* a port free right now; another program taking it before qemu does would only fail this test */
static int remote_free_port(void)
{
    struct sockaddr_in a = { .sin_family = AF_INET, .sin_addr.s_addr = htonl(INADDR_LOOPBACK) };
    socklen_t len = sizeof(a);
    int fd = socket(AF_INET, SOCK_STREAM, 0);
    int port;

    g_assert_cmpint(fd, >=, 0);
    g_assert_cmpint(bind(fd, (struct sockaddr *)&a, sizeof(a)), ==, 0);
    g_assert_cmpint(getsockname(fd, (struct sockaddr *)&a, &len), ==, 0);
    port = ntohs(a.sin_port);
    close(fd);
    return port;
}

static void remote_start(RemoteFixture *f)
{
    f->dir = g_dir_make_tmp("fourscore-remote-XXXXXX", NULL);
    g_assert_nonnull(f->dir);
    f->code_file = g_build_filename(f->dir, "remote-code", NULL);
    g_assert_true(g_file_set_contents(f->code_file, REMOTE_CODE "\n", -1, NULL));
    g_assert_cmpint(chmod(f->code_file, 0600), ==, 0);
    f->port = remote_free_port();
    f->qts = qtest_initf(N90_ARGS ",remote-port=%d,remote-token-file=%s", f->port, f->code_file);
}

static void remote_stop(RemoteFixture *f)
{
    qtest_quit(f->qts);
    unlink(f->code_file);
    rmdir(f->dir);
    g_free(f->code_file);
    g_free(f->dir);
}

static int remote_connect(RemoteFixture *f)
{
    struct sockaddr_in a = { .sin_family = AF_INET, .sin_addr.s_addr = htonl(INADDR_LOOPBACK),
                             .sin_port = htons(f->port) };
    struct timeval tv = { .tv_sec = 5 };
    int fd = socket(AF_INET, SOCK_STREAM, 0);

    g_assert_cmpint(fd, >=, 0);
    g_assert_cmpint(connect(fd, (struct sockaddr *)&a, sizeof(a)), ==, 0);
    g_assert_cmpint(setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv)), ==, 0);
    return fd;
}

static void remote_write(int fd, const void *buf, size_t len)
{
    g_assert_cmpint(send(fd, buf, len, MSG_NOSIGNAL), ==, (ssize_t)len);
}

/* reads until the peer closes or the http head ends; returns what arrived */
static char *remote_read_head(int fd)
{
    GString *s = g_string_new(NULL);
    char c;

    while (recv(fd, &c, 1, 0) == 1) {
        g_string_append_c(s, c);
        if (g_str_has_suffix(s->str, "\r\n\r\n")) {
            break;
        }
    }
    return g_string_free(s, false);
}

static void remote_read_exact(int fd, uint8_t *buf, size_t len)
{
    size_t got = 0;

    while (got < len) {
        ssize_t n = recv(fd, buf + got, len - got, 0);

        g_assert_cmpint(n, >, 0);
        got += n;
    }
}

/* one server frame, unmasked and unfragmented; payload must hold *len bytes */
static uint8_t remote_read_any_frame(int fd, uint8_t *payload, size_t *len)
{
    uint8_t h[10];
    uint64_t n;

    remote_read_exact(fd, h, 2);
    g_assert_cmphex(h[0] & 0xf0, ==, 0x80);
    g_assert_false(h[1] & 0x80);
    n = h[1] & 0x7f;
    if (n == 126) {
        remote_read_exact(fd, h + 2, 2);
        n = (h[2] << 8) | h[3];
    } else if (n == 127) {
        remote_read_exact(fd, h + 2, 8);
        n = 0;
        for (int i = 0; i < 8; i++) {
            n = (n << 8) | h[2 + i];
        }
    }
    g_assert_cmpuint(n, <=, *len);
    remote_read_exact(fd, payload, n);
    *len = n;
    return h[0] & 0x0f;
}

/*
 * the next frame that is not a picture. the console's refresh may present at any time, so pictures
 * can come between any two messages; each is checked to be a whole 640x960 jpeg on the way past
 */
static uint8_t remote_read_frame(int fd, uint8_t *payload, size_t *len)
{
    const size_t cap = 1024 * 1024;
    g_autofree uint8_t *buf = g_malloc(cap);

    for (;;) {
        size_t n = cap;
        uint8_t op = remote_read_any_frame(fd, buf, &n);

        if (op == 0x2 && n > 6 && buf[0] == 1) {
            g_assert_cmpuint(buf[1], <=, 3);
            g_assert_cmpuint(buf[2] | (buf[3] << 8), ==, 640);
            g_assert_cmpuint(buf[4] | (buf[5] << 8), ==, 960);
            g_assert_cmphex(buf[6], ==, 0xff);
            g_assert_cmphex(buf[7], ==, 0xd8);
            continue;
        }
        g_assert_cmpuint(n, <=, *len);
        memcpy(payload, buf, n);
        *len = n;
        return op;
    }
}

static void remote_send_frame(int fd, uint8_t opcode, const void *data, size_t len)
{
    uint8_t buf[256];
    static const uint8_t mask[4] = { 0x5a, 0xa5, 0x3c, 0xc3 };

    g_assert_cmpuint(len, <, 126);
    buf[0] = 0x80 | opcode;
    buf[1] = 0x80 | len;
    memcpy(buf + 2, mask, 4);
    for (size_t i = 0; i < len; i++) {
        buf[6 + i] = ((const uint8_t *)data)[i] ^ mask[i & 3];
    }
    remote_write(fd, buf, 6 + len);
}

/* waits for the server to hang up. all that may still come is a picture that was already on its way */
static void remote_expect_close(int fd)
{
    uint8_t buf[4096];
    ssize_t n = recv(fd, buf, 1, 0);

    if (n == 1) {
        g_assert_cmphex(buf[0], ==, 0x82);
        do {
            n = recv(fd, buf, sizeof(buf), 0);
        } while (n > 0);
    }
    g_assert_cmpint(n, ==, 0);
}

/* opens the websocket with the given origin host; returns the http status line's code */
static int remote_upgrade(RemoteFixture *f, int fd, const char *origin)
{
    g_autofree char *req = g_strdup_printf(
        "GET /ws HTTP/1.1\r\nHost: 127.0.0.1:%d\r\nUpgrade: websocket\r\nConnection: Upgrade\r\n"
        "Origin: %s\r\nSec-WebSocket-Key: dGhlIHNhbXBsZSBub25jZQ==\r\nSec-WebSocket-Version: 13\r\n\r\n",
        f->port, origin);
    g_autofree char *head = NULL;

    remote_write(fd, req, strlen(req));
    head = remote_read_head(fd);
    if (g_str_has_prefix(head, "HTTP/1.1 101 ")) {
        g_assert_nonnull(strstr(head, "Sec-WebSocket-Accept: s3pPLMBiTxaQ9kYGzzhZRbK+xOo=\r\n"));
        return 101;
    }
    return atoi(head + strlen("HTTP/1.1 "));
}

/* connects, upgrades and sends the access code; returns the socket once the server says ready */
static int remote_session(RemoteFixture *f)
{
    g_autofree char *origin = g_strdup_printf("http://127.0.0.1:%d", f->port);
    int fd = remote_connect(f);
    uint8_t payload[16];
    size_t len = sizeof(payload);

    g_assert_cmpint(remote_upgrade(f, fd, origin), ==, 101);
    remote_send_frame(fd, 0x1, REMOTE_CODE, strlen(REMOTE_CODE));
    g_assert_cmpuint(remote_read_frame(fd, payload, &len), ==, 0x2);
    g_assert_cmpuint(len, ==, 1);
    g_assert_cmpuint(payload[0], ==, 2);
    return fd;
}

/* polls an outcome the main loop produces after reading the socket */
static bool remote_wait_irq(QTestState *qts, int n, bool level)
{
    for (int i = 0; i < 200; i++) {
        /* a qtest command is a round trip on the socket interrupt changes arrive on, ahead of its answer */
        qtest_readl(qts, VIC_BASE);
        if (qtest_get_irq(qts, n) == level) {
            return true;
        }
        g_usleep(10 * 1000);
    }
    return false;
}

static void test_remote_serves_page(void)
{
    RemoteFixture f;
    g_autofree char *head = NULL;
    g_autofree char *nf = NULL;
    int fd;

    remote_start(&f);
    fd = remote_connect(&f);
    remote_write(fd, "GET / HTTP/1.1\r\nHost: 127.0.0.1\r\n\r\n", 35);
    head = remote_read_head(fd);
    g_assert_true(g_str_has_prefix(head, "HTTP/1.1 200 OK\r\n"));
    g_assert_nonnull(strstr(head, "Content-Type: text/html"));
    g_assert_nonnull(strstr(head, "Content-Security-Policy: "));
    close(fd);

    fd = remote_connect(&f);
    remote_write(fd, "GET /nothing HTTP/1.1\r\nHost: 127.0.0.1\r\n\r\n", 42);
    nf = remote_read_head(fd);
    g_assert_true(g_str_has_prefix(nf, "HTTP/1.1 404 "));
    close(fd);

    /* a name in the host header could be a rebound name of some other site */
    fd = remote_connect(&f);
    remote_write(fd, "GET / HTTP/1.1\r\nHost: evil.example\r\n\r\n", 38);
    g_free(nf);
    nf = remote_read_head(fd);
    g_assert_true(g_str_has_prefix(nf, "HTTP/1.1 421 "));
    close(fd);
    remote_stop(&f);
}

static void test_remote_refuses_strangers(void)
{
    RemoteFixture f;
    g_autofree char *origin = NULL;
    uint8_t payload[16];
    size_t len = sizeof(payload);
    int fd;

    remote_start(&f);
    /* a page from another site may not open the socket */
    fd = remote_connect(&f);
    g_assert_cmpint(remote_upgrade(&f, fd, "http://evil.example"), ==, 403);
    close(fd);

    /* a wrong code is told so with close code 4001 and let go */
    origin = g_strdup_printf("http://127.0.0.1:%d", f.port);
    fd = remote_connect(&f);
    g_assert_cmpint(remote_upgrade(&f, fd, origin), ==, 101);
    remote_send_frame(fd, 0x1, "qtest-access-code-0123456780", 28);
    g_assert_cmpuint(remote_read_frame(fd, payload, &len), ==, 0x8);
    g_assert_cmpuint(len, ==, 2);
    g_assert_cmpuint((payload[0] << 8) | payload[1], ==, 4001);
    g_assert_cmpint(recv(fd, payload, 1, 0), ==, 0);
    close(fd);

    /* input before the code closes the connection */
    fd = remote_connect(&f);
    g_assert_cmpint(remote_upgrade(&f, fd, origin), ==, 101);
    remote_send_frame(fd, 0x2, (const uint8_t[]){ 2, 0, 1 }, 3);
    g_assert_cmpint(recv(fd, payload, 1, 0), ==, 0);
    close(fd);
    remote_stop(&f);
}

static void test_remote_drives_buttons_and_rotation(void)
{
    RemoteFixture f;
    uint8_t payload[16];
    size_t len = sizeof(payload);
    int fd, fd2;
    bool turned = false;

    remote_start(&f);
    qtest_irq_intercept_out_named(f.qts, SOC_PATH "/skin", "button");
    fd = remote_session(&f);

    /* home down and up */
    remote_send_frame(fd, 0x2, (const uint8_t[]){ 2, 0, 1 }, 3);
    g_assert_true(remote_wait_irq(f.qts, 0, true));
    remote_send_frame(fd, 0x2, (const uint8_t[]){ 2, 0, 0 }, 3);
    g_assert_true(remote_wait_irq(f.qts, 0, false));

    /* a turn to 90 degrees reaches the skin */
    remote_send_frame(fd, 0x2, (const uint8_t[]){ 3, 1 }, 2);
    for (int i = 0; i < 200 && !turned; i++) {
        QDict *r = qtest_qmp(f.qts, "{ 'execute': 'qom-get', 'arguments': { 'path': %s, "
                             "'property': 'rotation' } }", SOC_PATH "/skin");

        turned = qdict_get_int(r, "return") == 90;
        qobject_unref(r);
        if (!turned) {
            g_usleep(10 * 1000);
        }
    }
    g_assert_true(turned);

    /* power held by this page is let go when another page takes over */
    remote_send_frame(fd, 0x2, (const uint8_t[]){ 2, 1, 1 }, 3);
    g_assert_true(remote_wait_irq(f.qts, 1, true));
    fd2 = remote_session(&f);
    g_assert_true(remote_wait_irq(f.qts, 1, false));
    g_assert_cmpuint(remote_read_frame(fd, payload, &len), ==, 0x8);
    g_assert_cmpuint((payload[0] << 8) | payload[1], ==, 4002);
    close(fd);

    /* a malformed message ends the session */
    remote_send_frame(fd2, 0x2, (const uint8_t[]){ 2, 9, 1 }, 3);
    remote_expect_close(fd2);
    close(fd2);
    remote_stop(&f);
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
    qtest_add_func("/fourscore-n90/pmgr/timer-kernel-rearm", test_pmgr_timer_kernel_rearm);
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
    qtest_add_func("/fourscore-n90/pmu/rtc-follows-host-clock",
                   test_pmu_rtc_follows_host_clock);
    qtest_add_func("/fourscore-n90/pmu/power-off", test_pmu_power_off);
    qtest_add_func("/fourscore-n90/pmu/restart", test_pmu_restart);
    qtest_add_func("/fourscore-n90/pmu/rtc-fixed-base-ticks",
                   test_pmu_rtc_fixed_base_ticks);
    qtest_add_func("/fourscore-n90/gpio-ic/masks-by-default",
                   test_gpio_ic_masks_by_default);
    qtest_add_func("/fourscore-n90/gpio-ic/edge-ack", test_gpio_ic_edge_ack);
    qtest_add_func("/fourscore-n90/gpio-ic/level-follows-pmu-event",
                   test_gpio_ic_level_follows_pmu_event);
    qtest_add_func("/fourscore-n90/gpio-ic/button-edges-latch",
                   test_gpio_button_edges_latch);
    qtest_add_func("/fourscore-n90/gpio-ic/button-masked-is-quiet",
                   test_gpio_button_masked_is_quiet);
    qtest_add_func("/fourscore-n90/gpio-ic/button-level-pin-holds",
                   test_gpio_button_level_pin_holds);
    qtest_add_func("/fourscore-n90/gpio/quick-click-waits-for-read",
                   test_gpio_quick_click_waits_for_read);
    qtest_add_func("/fourscore-n90/gpio/unwatched-release-is-immediate",
                   test_gpio_unwatched_release_is_immediate);
    qtest_add_func("/fourscore-n90/gpio-ic/boot-hold-release-is-clean",
                   test_gpio_boot_hold_release_is_clean);
    qtest_add_func("/fourscore-n90/skin/click-presses-button", test_skin_click_presses_button);
    qtest_add_func("/fourscore-n90/skin/long-hold-releases-at-once",
                   test_skin_long_hold_releases_at_once);
    qtest_add_func("/fourscore-n90/skin/double-click-two-presses", test_skin_double_click_two_presses);
    qtest_add_func("/fourscore-n90/skin/ringer-toggles", test_skin_ringer_toggles);
    qtest_add_func("/fourscore-n90/skin/bezel-click-does-nothing", test_skin_bezel_click_does_nothing);
    qtest_add_func("/fourscore-n90/skin/screen-touch-maps-panel", test_skin_screen_touch_maps_panel);
    qtest_add_func("/fourscore-n90/skin/bad-layouts-refused", test_skin_bad_layouts_refused);
    qtest_add_func("/fourscore-n90/skin/rotated-click-presses-button",
                   test_skin_rotated_click_presses_button);
    qtest_add_func("/fourscore-n90/skin/rotation-keys-and-bounds", test_skin_rotation_keys_and_bounds);
    qtest_add_func("/fourscore-n90/skin/rotation-turns-console", test_skin_rotation_turns_console);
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
    qtest_add_func("/fourscore-n90/i2c/mikey-reset-sequence",
                   test_i2c_mikey_reset_sequence);
    qtest_add_func("/fourscore-n90/i2c/mikey-no-headset",
                   test_i2c_mikey_reports_no_headset);
    qtest_add_func("/fourscore-n90/i2c/mikey-headphones",
                   test_i2c_mikey_reports_headphones);
    qtest_add_func("/fourscore-n90/i2c/mikey-headset-event-pmu",
                   test_i2c_mikey_headset_event_reaches_pmu);
    qtest_add_func("/fourscore-n90/i2c/mikey-no-headset-no-event",
                   test_i2c_mikey_no_headset_no_event);
    qtest_add_func("/fourscore-n90/i2c/codec-burst-readback",
                   test_i2c_codec_burst_readback);
    qtest_add_func("/fourscore-n90/i2c/audio-parts-only-on-bus0",
                   test_i2c_audio_parts_only_on_bus0);
    qtest_add_func("/fourscore-n90/i2s/running-after-mode-write",
                   test_i2s_running_after_mode_write);
    qtest_add_func("/fourscore-n90/i2s/config-readback", test_i2s_config_readback);
    qtest_add_func("/fourscore-n90/i2s/follows-pmgr-bit-clock", test_i2s_follows_pmgr_bit_clock);
    qtest_add_func("/fourscore-n90/i2s/follows-bit-clock-while-running", test_i2s_follows_bit_clock_while_running);
    qtest_add_func("/fourscore-n90/i2s/dma-moves-every-millisecond",
                   test_i2s_dma_moves_every_millisecond);
    qtest_add_func("/fourscore-n90/i2s/cdma-paced-playback", test_i2s_cdma_paced_playback);
    qtest_add_func("/fourscore-n90/i2s/stop-flushes-fifo", test_i2s_stop_flushes_fifo);
    qtest_add_func("/fourscore-n90/i2s/cdma-paced-capture", test_i2s_cdma_paced_capture);
    qtest_add_func("/fourscore-n90/i2s/rx-stop-halts-capture", test_i2s_rx_stop_halts_capture);
    qtest_add_func("/fourscore-n90/i2s/tx-and-rx-together", test_i2s_tx_and_rx_together);
    qtest_add_func("/fourscore-n90/i2s/rx-trails-tx-on-shared-ring",
                   test_i2s_rx_trails_tx_on_shared_ring);
    qtest_add_func("/fourscore-n90/cdma/stop-reports-position", test_cdma_stop_reports_position);
    qtest_add_func("/fourscore-n90/accel/identity-and-boot", test_accel_identity_and_boot);
    qtest_add_func("/fourscore-n90/accel/gravity-follows-rotation",
                   test_accel_gravity_follows_rotation);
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
    qtest_add_func("/fourscore-n90/displaypipe/tiled", test_displaypipe_tiled);
    qtest_add_func("/fourscore-n90/displaypipe/fifo-plain-header", test_displaypipe_fifo_plain_header);
    qtest_add_func("/fourscore-n90/displaypipe/scanout",
                   test_displaypipe_scanout);
    qtest_add_func("/fourscore-n90/displaypipe/vblank",
                   test_displaypipe_vblank);
    qtest_add_func("/fourscore-n90/displaypipe/masked-blank-waits", test_displaypipe_masked_blank_waits);
    qtest_add_func("/fourscore-n90/displaypipe/fifo-applies-window",
                   test_displaypipe_fifo_applies_window);
    qtest_add_func("/fourscore-n90/displaypipe/fifo-bad-packets",
                   test_displaypipe_fifo_bad_packets);
    qtest_add_func("/fourscore-n90/displaypipe/fifo",
                   test_displaypipe_fifo);
    qtest_add_func("/fourscore-n90/dart/scanout-translates",
                   test_dart_scanout_translates);
    qtest_add_func("/fourscore-n90/dart/unmapped-is-black",
                   test_dart_unmapped_is_black);

    qtest_add_func("/fourscore-n90/sdio/reset-and-clock", test_sdio_reset_and_clock);
    qtest_add_func("/fourscore-n90/sdio/cmd5-ocr", test_sdio_cmd5_ocr);
    qtest_add_func("/fourscore-n90/sdio/cis-manufacturer", test_sdio_cis_manufacturer);
    qtest_add_func("/fourscore-n90/sdio/backplane-chip-id", test_sdio_backplane_chip_id);
    qtest_add_func("/fourscore-n90/sdio/cdma-fifo-read", test_sdio_cdma_fifo_read);
    qtest_add_func("/fourscore-n90/sdio/irq-signal", test_sdio_irq_signal);
    qtest_add_func("/fourscore-n90/sdio/bcm-ioctl-roundtrip", test_sdio_bcm_ioctl_roundtrip);
    qtest_add_func("/fourscore-n90/sdio/bcm-scan-without-backend", test_sdio_bcm_scan_without_backend);
    qtest_add_func("/fourscore-n90/sdio/bcm-scan-finds-ap", test_sdio_bcm_scan_finds_ap);
    qtest_add_func("/fourscore-n90/sdio/bcm-join-wrong-ssid", test_sdio_bcm_join_wrong_ssid);
    qtest_add_func("/fourscore-n90/sdio/bcm-join-and-data", test_sdio_bcm_join_and_data);
    qtest_add_func("/fourscore-n90/iop/halt-and-run", test_iop_halt_and_run);
    qtest_add_func("/fourscore-n90/iop/registers-store-values",
                   test_iop_registers_store_values);
    qtest_add_func("/fourscore-n90/iop/vic-softint-doorbell",
                   test_iop_vic_softint_doorbell);

    qtest_add_func("/fourscore-n90/fmi/interleaved-pin-reads",
                   test_fmi_interleaved_pin_reads);
    qtest_add_func("/fourscore-n90/fmi/ecc-release-keeps-transfer",
                   test_fmi_ecc_release_keeps_transfer);
    qtest_add_func("/fourscore-n90/fmi/encrypted-write-survives-stall",
                   test_fmi_encrypted_write_survives_stall);
    qtest_add_func("/fourscore-n90/fmi/block-erase", test_fmi_block_erase);

    qtest_add_func("/fourscore-n90/multitouch/hbpp-detect", test_mt_hbpp_detect);
    qtest_add_func("/fourscore-n90/multitouch/rom-download-acks",
                   test_mt_rom_download_acks);
    qtest_add_func("/fourscore-n90/multitouch/firmware-properties",
                   test_mt_firmware_properties);
    qtest_add_func("/fourscore-n90/multitouch/touch-frames", test_mt_touch_frames);
    qtest_add_func("/fourscore-n90/multitouch/scan-coalesces-moves", test_mt_scan_coalesces_moves);
    qtest_add_func("/fourscore-n90/multitouch/tap-is-immediate", test_mt_tap_is_immediate);
    qtest_add_func("/fourscore-n90/multitouch/reset-returns-to-rom",
                   test_mt_reset_returns_to_rom);
    qtest_add_func("/fourscore-n90/spi/duplex-longer-than-fifo",
                   test_spi_duplex_longer_than_fifo);
    qtest_add_func("/fourscore-n90/sgx/power-up", test_sgx_power_up);
    qtest_add_func("/fourscore-n90/sgx/jobs-complete", test_sgx_jobs_complete);
    qtest_add_func("/fourscore-n90/sgx/jobs-sync", test_sgx_jobs_sync);
    qtest_add_func("/fourscore-n90/sgx/jobs-bounded-by-kick", test_sgx_jobs_bounded_by_kick);
    qtest_add_func("/fourscore-n90/sgx/render-empty-scene", test_sgx_render_empty_scene);
    qtest_add_func("/fourscore-n90/sgx/render-unmapped-target", test_sgx_render_unmapped_target);
    qtest_add_func("/fourscore-n90/sgx/render-unreachable-programs", test_sgx_render_unreachable_programs);
    qtest_add_func("/fourscore-n90/sgx/render-off", test_sgx_render_off);
    qtest_add_func("/fourscore-n90/sgx/render-vulkan", test_sgx_render_vulkan);
    qtest_add_func("/fourscore-n90/sgx/power-down", test_sgx_power_down);
    qtest_add_func("/fourscore-n90/sgx/dump", test_sgx_dump);
    qtest_add_func("/fourscore-n90/sgx/dump-code", test_sgx_dump_code);
    qtest_add_func("/fourscore-n90/sgx/dump-full", test_sgx_dump_full);
    qtest_add_func("/fourscore-n90/displaypipe/video-plane", test_displaypipe_video_plane);
    qtest_add_func("/fourscore-n90/displaypipe/window-blend", test_displaypipe_window_blend);
    qtest_add_func("/fourscore-n90/displaypipe/vblank-presents-changes",
                   test_displaypipe_vblank_presents_changes);
    qtest_add_func("/fourscore-n90/displaypipe/vblank-present-off", test_displaypipe_vblank_present_off);
    qtest_add_func("/fourscore-n90/displaypipe/compose-skip-wakes", test_displaypipe_compose_skip_wakes);
    qtest_add_func("/fourscore-n90/dart/tiled-band-translates", test_dart_tiled_band_translates);
    qtest_add_func("/fourscore-n90/displaypipe/fifo-large-packet", test_displaypipe_fifo_large_packet);
    qtest_add_func("/fourscore-n90/m2scaler/reset", test_m2scaler_reset);
    qtest_add_func("/fourscore-n90/m2scaler/job", test_m2scaler_job);
    qtest_add_func("/fourscore-n90/m2scaler/through-dart", test_m2scaler_through_dart);
    qtest_add_func("/fourscore-n90/m2scaler/yuv-to-yuv", test_m2scaler_yuv_to_yuv);
    qtest_add_func("/fourscore-n90/m2scaler/skips-unknown", test_m2scaler_skips_unknown);
    qtest_add_func("/fourscore-n90/vxd/start", test_vxd_start);
    qtest_add_func("/fourscore-n90/vxd/render-completes", test_vxd_render_completes);
    qtest_add_func("/fourscore-n90/vxd/padding-wraps", test_vxd_padding_wraps);
    qtest_add_func("/fourscore-n90/vxd/to-host-full", test_vxd_to_host_full);
    qtest_add_func("/fourscore-n90/vxd/dump", test_vxd_dump);
    qtest_add_func("/fourscore-n90/remote/serves-page", test_remote_serves_page);
    qtest_add_func("/fourscore-n90/remote/refuses-strangers", test_remote_refuses_strangers);
    qtest_add_func("/fourscore-n90/remote/drives-buttons-and-rotation", test_remote_drives_buttons_and_rotation);

    return g_test_run();
}
