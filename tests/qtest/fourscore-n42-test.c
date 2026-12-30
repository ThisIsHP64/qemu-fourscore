/*
 * QTest testcase for the Fourscore n42 board (iPhone 5, Apple A6 / S5L8950X)
 *
 * The register sequences are the ones the iOS 7.0.6 drivers use. The board skips the boot bundle under
 * qtest, so the machine starts without one.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/bswap.h"
#include "libqtest.h"
#include "qobject/qdict.h"

#define N42_ARGS            "-M fourscore-n42"
#define DRAM_BASE           0x80000000ULL
#define DRAM_SIZE           0x40000000ULL

#define AIC_BASE            0x3f200000ULL
#define AIC_INFO            0x0004
#define AIC_WHOAMI          0x2000
#define AIC_EVENT           0x2004
#define AIC_IPI_SET         0x2008
#define AIC_IPI_CLR         0x200c
#define AIC_LOCAL_STATUS    0x2018
/* offsets in a core's window */
#define WIN_EVENT           0x04
#define WIN_LOCAL_CONFIG    0x10
#define WIN_LOCAL_COUNT     0x14
#define WIN_LOCAL_STATUS    0x18
#define WIN_LOCAL_SET       0x1c
#define WIN_LOCAL_CLR       0x20
#define AIC_IPI_MASK_CLR    0x2028
#define AIC_TARGET(n)       (0x3000 + 4 * (n))
#define AIC_SW_SET          0x4000
#define AIC_SW_CLR          0x4080
#define AIC_MASK_SET        0x4100
#define AIC_MASK_CLR        0x4180
#define AIC_LINES           0x4200
#define AIC_CPU(n)          (0x5000 + 0x80 * (n))
#define AIC_IRQS            192
#define EVENT_IRQ(n)        (0x10000 | (n))
#define EVENT_IPI_OTHER     0x40001
#define EVENT_IPI_SELF      0x40002
#define IPI_SELF            0x80000000u
#define EVENT_LOCAL_TIMER   0x70001
#define CORE_IOP            2

#define IOP_BASE            0x3f300000ULL
#define IOP_CONTROL         0x00
#define IOP_FIRMWARE        0x04

#define PMGR_BASE           0x3f100000ULL
#define PMGR_WDT            0x3020
#define WDT_RESET_ENABLE    0x4

#define I2C_BASE(n)         (0x33200000ULL + (n) * 0x100000)
#define I2C_IRQ(n)          (18 + (n))
#define I2C_TXFIFO          0x00
#define I2C_RXFIFO          0x04
#define I2C_LEVELS          0x08
#define I2C_RESET           0x10
#define I2C_STATUS          0x14
#define I2C_IRQ_MASK        0x18
#define I2C_CONTROL         0x1c
#define I2C_READ_COUNT      0x2c
#define TX_START            0x100
#define TX_STOP             0x200
#define TX_READ             0x400
#define RX_EMPTY            0x100
#define STATUS_ENDED        0x08000000u
#define STATUS_NAK          0x00200000u
#define STATUS_RECEIVED     0x00100000u
/* what the driver enables for a write and for a read */
#define WRITE_IRQS          0x08800040u
#define READ_IRQS           0x00b00040u

#define PMU_ADDR            0x74
#define PMU_EVENTS          0x01
#define PMU_STATUS          0x0a
#define PMU_MASKS           0x12
#define PMU_STANDBY         0x1b
#define PMU_PAGE            0x1e
#define PMU_ADC             0x48
#define PMU_RTC             0x64
#define PMU_WATCHDOG        0x99
#define ADC_DONE            0x20

#define GPIO_BASE           0x3fa00000ULL
#define GPIO_IRQ            119
#define GPIO_PIN(n)         (GPIO_BASE + 4 * (n))
#define GPIO_MASK(g)        (GPIO_BASE + 0x800 + 4 * (g))
#define GPIO_UNMASK(g)      (GPIO_BASE + 0x840 + 4 * (g))
#define GPIO_STATUS(g)      (GPIO_BASE + 0x880 + 4 * (g))
#define GPIO_SUMMARY        (GPIO_BASE + 0xc00)
#define PIN_OUTPUT_HIGH     0x3
#define PIN_OUTPUT_LOW      0x2
#define PIN_LEVEL_IRQ       0x4
#define PIN_EDGE_IRQ        0xc
#define PIN_KEEPACT         19
#define PIN_PMU             6

#define SPI_BASE(n)         (0x32000000ULL + (n) * 0x100000)
#define SPI_IRQ(n)          (28 + (n))
#define SPI_CTRL            0x00
#define SPI_SETUP           0x04
#define SPI_STATUS          0x08
#define SPI_TXDATA          0x10
#define SPI_RXDATA          0x20
#define SPI_RXLENGTH        0x34
#define SPI_TXLENGTH        0x4c
#define SPI_SETUP_DMA_TX    (1u << 6)
#define SPI_SETUP_TX_IRQ    (1u << 21)
#define SPI_DRAINED         (1u << 1)
#define SPI_START           0xd
#define SPI_FIFO            16

#define BUTTONS             5

#define AE2_MCS_BASE        0x341e0000ULL
#define AE2_HOST_BASE       0x341e1000ULL
#define AE2_CORE_BASE       0x341a1000ULL
#define AE2_TIMER_BASE      0x341a2000ULL
#define AE2_SRAM_BASE       0x34000000ULL
#define AE2_SRAM_SIZE       0x30000
#define AE2_IRQ(n)          (97 + (n))
#define AE2_STATUS          0x00
#define AE2_ENABLE_SET(n)   (0x08 + 0x10 * (n))
#define AE2_ENABLE_CLR(n)   (0x0c + 0x10 * (n))
#define AE2_RAISE           0x20
#define AE2_CLEAR           0x24
#define AE2_DOORBELL        0x10

#define EHCI_BASE           0x36400000ULL
#define TRISTAR_ADDR        0x1a
#define AMP_ADDR            0x40
#define AMP_RATE            0x08
#define AMP_CLOCK           0x0d
#define AMP_CLOCK_MASTER    0x40
#define AMP_VOLUME          0x10
#define CODEC_SPI           3
#define CODEC_CS            87
#define CODEC_WRITE         0x6c
#define CODEC_READ          0x6d
#define CODEC_VOLUME        0x252
#define I2S_BASE(n)         (0x34190000ULL + (n) * 0x1000)
#define I2S_TXCOM           0x08
#define I2S_TXDATA          0x10
#define I2S_RXCOM           0x34
#define I2S_RXDATA          0x38
#define I2S_RUN             0x6
#define MCA_BASE(n)         (0x34196000ULL + (n) * 0x1000)
#define MCA_FORMAT          0x08
#define MCA_FRAME           0x0c
#define MCA_TX_CONFIG       0x18
#define MCA_TX_SLOTS        0x24
#define MCA_TXDATA          0x28
/* two slots of 16 bits, and half the generator's clock for the bits */
#define MCA_FRAME_STEREO    (1u << 20 | 1u << 12)
#define MCA_FRAME_MASTER    0x1
#define NCO_MCA0            0x310
#define AUDIO_CH            30
#define AUDIO_ENTRY         (DRAM_BASE + 0x1000)
#define AUDIO_BUF           (DRAM_BASE + 0x10000)
/* what the stream takes ahead of its clock */
#define AUDIO_LEAD_BYTES    8192

/* the touch controller on spi port 1 */
#define TOUCH_SPI           1
#define TOUCH_CS            49
#define TOUCH_IRQ           201
#define TOUCH_RESET         231
#define TOUCH_IDLE          0x18e1
#define TOUCH_DATA_OK       0x4bc1
#define TOUCH_FAMILY        0x57
#define TOUCH_HEADER        0x18
#define TOUCH_FINGER        0x1e
/* the model's command buffer, and more than it */
#define TOUCH_CMD_MAX       0x20000

#define UART_BASE(n)        (0x32500000ULL + (n) * 0x100000)
#define UART_IRQ(n)         (21 + (n))
#define UART_UCON           0x04
#define UART_UTRSTAT        0x10
#define UART_UTXH           0x20
#define UCON_TXTHRESH_ENA   (1u << 13)
#define UTRSTAT_EMPTY       0x6

#define CDMA_CH(n)          (0x37000000ULL + ((uint64_t)(n) << 12))
#define CDMA_IRQ(n)         (50 + (n))
#define CDMA_CHANNELS       45
#define CDMA_FLUSH          0x4u
#define CDMA_FLUSHED        (1u << 21)
/* go, with an interrupt at the end of the command */
#define CDMA_START          0x180019u
#define CDMA_RUNNING        (1u << 16)
#define CDMA_STATE          (3u << 16)
#define CDMA_HALTED         (2u << 16)
#define CDMA_ABORT          0x2u
#define CDMA_ACK            0x180000u
#define CDMA_TO_PERIPH      0x2

#define FMI_BASE(n)         (0x31200000ULL + (n) * 0x100000)
#define FMI_IRQ(n)          (33 + (n))
#define FMI_CONTROL         0x00004
#define FMI_EVENTS          0x0000c
#define FMI_EVENT_EN        0x00010
#define FMI_DATA            0x00014
#define FMI_META            0x00018
#define FMI_TRANSFER        0x00034
#define FMI_CE_MASK         0x4000c
#define FMI_TRIGGER         0x40010
#define FMI_CMD             0x40014
#define FMI_ADDR0           0x40018
#define FMI_ADDR1           0x4001c
#define FMI_NADDR           0x40020
#define FMI_STATUS_BYTE     0x40048
#define FMI_SEQ_CMD         0xc0000
#define FMI_SEQ_CODE        0xc0010
#define FMI_SEQ_EVENTS      0xc0020
#define FMI_SEQ_EVENT_EN    0xc0024
#define FMI_CMD0            0x1
#define FMI_CMD1            0x2
#define FMI_ADDR            0x8
#define FMI_POLL            0x50
#define FMI_START_RX        0x3
#define FMI_START_TX        0x5
#define FMI_RESET_FIFOS     0x6
#define FMI_SEQ_RUN         0x100
#define FMI_SEQ_EVENT       (1u << 28)
#define FMI_TRANSFER_DONE   (1u << 1)
#define PPN_UNITS           4
#define PPN_UNIT_WORDS      1024
#define PPN_META_WORDS      4
#define PPN_UNIT            (8 | 512 << 8 | 16 << 19)
#define PPN_ROW(cau, block, page) ((cau) << 19 | (block) << 8 | (page))
#define PPN_SLC             (1u << 23)
#define PPN_IMAGE_BYTES     17855152128LL
#define PPN_RECORD_BYTES    16512
#define PPN_GOOD            0x40
#define PPN_FAILED          0x41
#define PPN_ERASED          0x49

#define PANEL_WIDTH         640
#define PANEL_HEIGHT        1136
#define PANEL_STRIDE        (PANEL_WIDTH * 4)
#define DP_PPM_HEADER       "P6\n640 1136\n255\n"
/* where iboot keeps its framebuffer, and a free page for page tables */
#define BOOT_FB             0xbf000000u
#define DP_TABLE            0xbe000000u
#define DP_BASE             0x3a100000ULL
#define DP_IRQ              43
#define DP_INT_MASK         0x1028
#define DP_INT_STATUS       0x102c
#define DP_FIFO_COMMIT      0x1034
#define DP_LAYER_ENABLE     0x1038
#define DP_FIFO_DATA        0x103c
#define DP_FIFO_TOKEN       0x1048
#define DP_INT_VBLANK       (1u << 0)
#define DP_INT_FIFO_DONE    (1u << 8)
#define DP_LAYER_A          0x100
#define DP_WIN_A            0x4000
#define DP_WIN_CTRL         0x40
#define DP_WIN_ADDR         0x44
#define DP_WIN_STRIDE       0x48
#define DP_WIN_ORIGIN       0x4c
#define DP_WIN_POSITION     0x54
#define DP_WIN_SIZE         0x58
#define DP_WIN_START        0x60
#define DP_WIN_END          0x70
#define DP_WIN_MMU          0x90
#define DP_WIN_TABLE(n)     (0x98 + 4 * (n))
#define CLCD_BASE           0x39200000ULL
#define CLCD_IRQ            42
#define CLCD_UPDATE         0x2c
#define CLCD_UPDATE_GO      (1u << 6)
#define CLCD_VIDCON         0x50
#define CLCD_SIZE           0x60
#define CLCD_INT_MASK       0x64
#define CLCD_INT_STATUS     0x68
#define CLCD_INT_BLANK      0x5
#define DSIM_BASE           0x39500000ULL
#define DSIM_STATUS         0x00
#define DSIM_PLLCTRL        0x4c
#define DSIM_PLL_ON         (1u << 23)
/* pll stable, reset released, and the clock lane stopped */
#define DSIM_READY          0x80100100u
#define DSIM_PHY_BASE       0x3f110000ULL
#define DWI_BASE            0x3f700000ULL
#define BACKLIGHT_ADDR      0x63

#define MS_TO_NS(ms)        ((ms) * 1000000LL)

static uint32_t aic_read(QTestState *qts, uint32_t reg)
{
    return qtest_readl(qts, AIC_BASE + reg);
}

static void aic_write(QTestState *qts, uint32_t reg, uint32_t v)
{
    qtest_writel(qts, AIC_BASE + reg, v);
}

/* input line n of the interrupt controller, which is how device interrupts are seen */
static bool aic_line(QTestState *qts, unsigned n)
{
    return (aic_read(qts, AIC_LINES + 4 * (n / 32)) >> (n % 32)) & 1;
}

static uint32_t pmgr_read(QTestState *qts, uint32_t reg)
{
    return qtest_readl(qts, PMGR_BASE + reg);
}

static void pmgr_write(QTestState *qts, uint32_t reg, uint32_t v)
{
    qtest_writel(qts, PMGR_BASE + reg, v);
}

static void test_memory_map(void)
{
    QTestState *qts = qtest_init(N42_ARGS);

    /* a core that leaves reset at address 0 sees the first page of dram */
    qtest_writel(qts, DRAM_BASE + 0xffc, 0x12345678);
    g_assert_cmphex(qtest_readl(qts, 0xffc), ==, 0x12345678);
    qtest_writel(qts, DRAM_BASE + DRAM_SIZE - 4, 0xcafef00d);
    g_assert_cmphex(qtest_readl(qts, DRAM_BASE + DRAM_SIZE - 4), ==, 0xcafef00d);
    qtest_quit(qts);
}

static void test_aic_info(void)
{
    QTestState *qts = qtest_init(N42_ARGS);
    uint32_t info = aic_read(qts, AIC_INFO);

    g_assert_cmpuint(info & 0x3ff, ==, AIC_IRQS);
    /* less one; the kernel sends no nmi to the iop, core 2, when the number does not include it */
    g_assert_cmpuint((info >> 16) & 0x1f, ==, 3);
    g_assert_cmpuint(aic_read(qts, AIC_WHOAMI), ==, 0);
    /* everything starts masked */
    for (unsigned w = 0; w < AIC_IRQS / 32; w++) {
        g_assert_cmphex(aic_read(qts, AIC_MASK_SET + 4 * w), ==, 0xffffffff);
    }
    qtest_quit(qts);
}

/* the driver takes an event, handles it, and unmasks the interrupt again */
static void test_aic_event_masks(void)
{
    QTestState *qts = qtest_init(N42_ARGS);
    const unsigned n = 133;

    qtest_irq_intercept_out_named(qts, "/machine/soc/aic", "sysbus-irq");
    aic_write(qts, AIC_TARGET(n), 1);
    aic_write(qts, AIC_SW_SET + 4 * (n / 32), 1u << (n % 32));
    g_assert_cmphex(aic_read(qts, AIC_EVENT), ==, 0);
    g_assert_false(qtest_get_irq(qts, 0));

    aic_write(qts, AIC_MASK_CLR + 4 * (n / 32), 1u << (n % 32));
    /* output 0 is the interrupt line of core 0 and output 1 that of core 1 */
    g_assert_true(qtest_get_irq(qts, 0));
    g_assert_false(qtest_get_irq(qts, 1));
    g_assert_cmphex(aic_read(qts, AIC_EVENT), ==, EVENT_IRQ(n));
    g_assert_false(qtest_get_irq(qts, 0));
    g_assert_cmphex(aic_read(qts, AIC_MASK_SET + 4 * (n / 32)), ==, 0xffffffff);
    g_assert_cmphex(aic_read(qts, AIC_EVENT), ==, 0);

    /* still asserted, so unmasking reports it again */
    aic_write(qts, AIC_MASK_CLR + 4 * (n / 32), 1u << (n % 32));
    g_assert_cmphex(aic_read(qts, AIC_EVENT), ==, EVENT_IRQ(n));

    aic_write(qts, AIC_SW_CLR + 4 * (n / 32), 1u << (n % 32));
    aic_write(qts, AIC_MASK_CLR + 4 * (n / 32), 1u << (n % 32));
    g_assert_cmphex(aic_read(qts, AIC_EVENT), ==, 0);
    qtest_quit(qts);
}

static void test_aic_target_selects_core(void)
{
    QTestState *qts = qtest_init(N42_ARGS);
    const unsigned n = 40;

    aic_write(qts, AIC_TARGET(n), 2);
    aic_write(qts, AIC_SW_SET + 4, 1u << (n % 32));
    aic_write(qts, AIC_MASK_CLR + 4, 1u << (n % 32));
    /* qtest reads as core 0; the other core's window shows that the event went there */
    g_assert_cmphex(aic_read(qts, AIC_EVENT), ==, 0);
    g_assert_cmphex(aic_read(qts, AIC_CPU(1) + 4), ==, EVENT_IRQ(n));
    qtest_quit(qts);
}

static void test_aic_ipi(void)
{
    QTestState *qts = qtest_init(N42_ARGS);

    aic_write(qts, AIC_IPI_MASK_CLR, IPI_SELF | 1);
    aic_write(qts, AIC_CPU(1) + 0x28, IPI_SELF | 1);

    aic_write(qts, AIC_IPI_SET, 1u << 1);
    g_assert_cmphex(aic_read(qts, AIC_EVENT), ==, 0);
    g_assert_cmphex(aic_read(qts, AIC_CPU(1) + 4), ==, EVENT_IPI_OTHER);
    aic_write(qts, AIC_CPU(1) + 0xc, 1);
    aic_write(qts, AIC_CPU(1) + 0x28, 1);
    g_assert_cmphex(aic_read(qts, AIC_CPU(1) + 4), ==, 0);

    aic_write(qts, AIC_IPI_SET, IPI_SELF);
    g_assert_cmphex(aic_read(qts, AIC_EVENT), ==, EVENT_IPI_SELF);
    aic_write(qts, AIC_IPI_CLR, IPI_SELF);
    aic_write(qts, AIC_IPI_MASK_CLR, IPI_SELF);
    g_assert_cmphex(aic_read(qts, AIC_EVENT), ==, 0);

    /* the kernel clears the local timer status, which never has anything in it */
    aic_write(qts, AIC_LOCAL_STATUS, 1);
    g_assert_cmphex(aic_read(qts, AIC_LOCAL_STATUS), ==, 0);
    qtest_quit(qts);
}

/* the timer the iop firmware runs on, set up the way its driver does */
static void test_aic_local_timer(void)
{
    QTestState *qts = qtest_init(N42_ARGS);
    const uint32_t win = AIC_CPU(CORE_IOP);

    qtest_irq_intercept_out_named(qts, "/machine/soc/aic", "sysbus-irq");
    aic_write(qts, win + WIN_LOCAL_CONFIG, 0xe);
    aic_write(qts, win + WIN_LOCAL_CLR, 2);
    aic_write(qts, win + WIN_LOCAL_COUNT, 0xffffffff);
    aic_write(qts, win + WIN_LOCAL_CONFIG, 0xf);
    aic_write(qts, win + WIN_LOCAL_STATUS, 1);
    /* one millisecond */
    aic_write(qts, win + WIN_LOCAL_COUNT, 24000);

    qtest_clock_step(qts, MS_TO_NS(1) / 2);
    g_assert_false(qtest_get_irq(qts, CORE_IOP));
    g_assert_cmpuint(aic_read(qts, win + WIN_LOCAL_COUNT), <=, 12000);
    qtest_clock_step(qts, MS_TO_NS(1));
    g_assert_true(qtest_get_irq(qts, CORE_IOP));
    g_assert_false(qtest_get_irq(qts, 0));
    g_assert_cmphex(aic_read(qts, win + WIN_EVENT), ==, EVENT_LOCAL_TIMER);
    g_assert_false(qtest_get_irq(qts, CORE_IOP));

    aic_write(qts, win + WIN_LOCAL_CONFIG, 0xe);
    aic_write(qts, win + WIN_LOCAL_STATUS, 1);
    aic_write(qts, win + WIN_LOCAL_CLR, 2);
    g_assert_cmphex(aic_read(qts, win + WIN_EVENT), ==, 0);
    qtest_quit(qts);
}

/* the kernel's nmi to the iop, which its firmware has routed to the fiq */
static void test_aic_nmi(void)
{
    QTestState *qts = qtest_init(N42_ARGS);
    const uint32_t win = AIC_CPU(CORE_IOP);

    qtest_irq_intercept_out_named(qts, "/machine/soc/aic", "fiq");
    aic_write(qts, win + WIN_LOCAL_CONFIG, 0x16);
    aic_write(qts, win + WIN_LOCAL_SET, 1);
    g_assert_true(qtest_get_irq(qts, CORE_IOP));
    g_assert_cmphex(aic_read(qts, win + WIN_EVENT), ==, 0);
    aic_write(qts, win + WIN_LOCAL_CLR, 1);
    g_assert_false(qtest_get_irq(qts, CORE_IOP));
    qtest_quit(qts);
}

/* software interrupt 3 rings the iop and 2 the kernel */
static void test_iop_doorbells(void)
{
    QTestState *qts = qtest_init(N42_ARGS);

    aic_write(qts, AIC_TARGET(2), 1);
    aic_write(qts, AIC_TARGET(3), 1u << CORE_IOP);
    aic_write(qts, AIC_MASK_CLR, 0xc);
    aic_write(qts, AIC_SW_SET, 1u << 3);
    g_assert_cmphex(aic_read(qts, AIC_EVENT), ==, 0);
    g_assert_cmphex(aic_read(qts, AIC_CPU(CORE_IOP) + WIN_EVENT), ==, EVENT_IRQ(3));
    aic_write(qts, AIC_SW_SET, 1u << 2);
    g_assert_cmphex(aic_read(qts, AIC_EVENT), ==, EVENT_IRQ(2));
    qtest_quit(qts);
}

static void test_iop_start_stop(void)
{
    QTestState *qts = qtest_init(N42_ARGS);

    qtest_writel(qts, IOP_BASE + IOP_CONTROL, 0);
    qtest_writel(qts, IOP_BASE + IOP_FIRMWARE, DRAM_BASE + 0x100000);
    qtest_writel(qts, IOP_BASE + 0x34, 0x01ff01ff);
    qtest_writel(qts, IOP_BASE + IOP_CONTROL, 1);
    g_assert_cmphex(qtest_readl(qts, IOP_BASE + IOP_CONTROL), ==, 1);
    g_assert_cmphex(qtest_readl(qts, IOP_BASE + IOP_FIRMWARE), ==, DRAM_BASE + 0x100000);
    qtest_system_reset(qts);
    g_assert_cmphex(qtest_readl(qts, IOP_BASE + IOP_CONTROL), ==, 0);
    qtest_quit(qts);
}

static void test_pmgr_changes_complete(void)
{
    QTestState *qts = qtest_init(N42_ARGS);

    /* power gate: the state reached follows the state asked for */
    pmgr_write(qts, 0x1040, 0x0);
    g_assert_cmphex(pmgr_read(qts, 0x1040) & 0xff, ==, 0x00);
    pmgr_write(qts, 0x1040, 0xf);
    g_assert_cmphex(pmgr_read(qts, 0x1040) & 0xff, ==, 0xff);
    /* clock: the driver polls bit 30 until the change is over */
    pmgr_write(qts, 0x150, 0xc0000002);
    g_assert_cmphex(pmgr_read(qts, 0x150), ==, 0x80000002);
    /* pll: enabling locks it */
    pmgr_write(qts, 0x0, 0x80000000);
    g_assert_cmphex(pmgr_read(qts, 0x0) & (1u << 29), !=, 0);
    /* performance state: the request bits read back clear once it has changed */
    pmgr_write(qts, 0x1700, 0x81300300);
    g_assert_cmphex(pmgr_read(qts, 0x1700), ==, 0x00300300);
    qtest_quit(qts);
}

static void expect_event(QTestState *qts, const char *event, const char *reason)
{
    QDict *resp = qtest_qmp_eventwait_ref(qts, event);

    g_assert_cmpstr(qdict_get_str(qdict_get_qdict(resp, "data"), "reason"), ==, reason);
    qobject_unref(resp);
}

static void test_watchdog(void)
{
    QTestState *qts = qtest_init(N42_ARGS " -action reboot=shutdown");

    pmgr_write(qts, PMGR_WDT, 0);
    qtest_clock_step(qts, MS_TO_NS(1));
    g_assert_cmpuint(pmgr_read(qts, PMGR_WDT), ==, 24000);

    /* the kernel moves the compare ahead before the count gets there */
    pmgr_write(qts, PMGR_WDT + 4, 240000);
    pmgr_write(qts, PMGR_WDT + 0xc, WDT_RESET_ENABLE);
    qtest_clock_step(qts, MS_TO_NS(8));
    pmgr_write(qts, PMGR_WDT, 0);
    qtest_clock_step(qts, MS_TO_NS(9));
    g_assert_cmpuint(pmgr_read(qts, PMGR_WDT), ==, 216000);
    qtest_clock_step(qts, MS_TO_NS(2));
    expect_event(qts, "SHUTDOWN", "guest-reset");
    qtest_quit(qts);
}

static uint32_t i2c_reg(QTestState *qts, unsigned n, uint32_t reg)
{
    return qtest_readl(qts, I2C_BASE(n) + reg);
}

static void i2c_set(QTestState *qts, unsigned n, uint32_t reg, uint32_t v)
{
    qtest_writel(qts, I2C_BASE(n) + reg, v);
}

/* the driver's transfers, register number first; both end with a check of the status it waits for */
static void i2c_write(QTestState *qts, unsigned n, uint8_t addr, uint8_t reg, const uint8_t *data, unsigned len)
{
    i2c_set(qts, n, I2C_TXFIFO, TX_START | addr << 1);
    i2c_set(qts, n, I2C_TXFIFO, reg);
    for (unsigned i = 0; i < len; i++) {
        i2c_set(qts, n, I2C_TXFIFO, data[i] | (i == len - 1 ? TX_STOP : 0));
    }
    g_assert_cmphex(i2c_reg(qts, n, I2C_STATUS), ==, STATUS_ENDED);
    i2c_set(qts, n, I2C_STATUS, STATUS_ENDED);
}

static void i2c_read(QTestState *qts, unsigned n, uint8_t addr, uint8_t reg, uint8_t *data, unsigned len)
{
    i2c_set(qts, n, I2C_TXFIFO, TX_START | addr << 1);
    i2c_set(qts, n, I2C_TXFIFO, reg);
    i2c_set(qts, n, I2C_TXFIFO, TX_START | addr << 1 | 1);
    i2c_set(qts, n, I2C_READ_COUNT, len << 8);
    i2c_set(qts, n, I2C_TXFIFO, len | TX_READ | TX_STOP);
    g_assert_cmphex(i2c_reg(qts, n, I2C_STATUS), ==, STATUS_ENDED | STATUS_RECEIVED);
    i2c_set(qts, n, I2C_STATUS, STATUS_ENDED | STATUS_RECEIVED);
    g_assert_cmphex(i2c_reg(qts, n, I2C_LEVELS), ==, len << 8);
    for (unsigned i = 0; i < len; i++) {
        uint32_t v = i2c_reg(qts, n, I2C_RXFIFO);

        g_assert_cmphex(v & RX_EMPTY, ==, 0);
        data[i] = v;
    }
    g_assert_cmphex(i2c_reg(qts, n, I2C_RXFIFO), ==, RX_EMPTY);
}

static void pmu_write_many(QTestState *qts, uint8_t reg, const uint8_t *data, unsigned len)
{
    i2c_write(qts, 0, PMU_ADDR, reg, data, len);
}

static void pmu_read_many(QTestState *qts, uint8_t reg, uint8_t *data, unsigned len)
{
    i2c_read(qts, 0, PMU_ADDR, reg, data, len);
}

static void pmu_write(QTestState *qts, uint8_t reg, uint8_t v)
{
    pmu_write_many(qts, reg, &v, 1);
}

static uint8_t pmu_read(QTestState *qts, uint8_t reg)
{
    uint8_t v;

    pmu_read_many(qts, reg, &v, 1);
    return v;
}

static void test_i2c_transfer(void)
{
    QTestState *qts = qtest_init(N42_ARGS);
    const uint8_t out[9] = { 0xff, 0x5f, 0xff, 0xfe, 0xfd, 0xfc, 0xfb, 0xfa, 0xf9 };
    uint8_t in[9];

    pmu_write_many(qts, PMU_MASKS, out, sizeof(out));
    pmu_read_many(qts, PMU_MASKS, in, sizeof(in));
    g_assert_cmpmem(in, sizeof(in), out, sizeof(out));
    qtest_quit(qts);
}

static void test_i2c_irq(void)
{
    QTestState *qts = qtest_init(N42_ARGS);

    for (unsigned n = 0; n < 3; n++) {
        i2c_set(qts, n, I2C_TXFIFO, TX_START | 0x7e << 1);
        i2c_set(qts, n, I2C_TXFIFO, 0 | TX_STOP);
        g_assert_false(aic_line(qts, I2C_IRQ(n)));
        i2c_set(qts, n, I2C_IRQ_MASK, WRITE_IRQS);
        g_assert_true(aic_line(qts, I2C_IRQ(n)));
        i2c_set(qts, n, I2C_STATUS, i2c_reg(qts, n, I2C_STATUS));
        g_assert_false(aic_line(qts, I2C_IRQ(n)));
    }
    qtest_quit(qts);
}

/* a part that is not there: the driver sees the missing acknowledge, and the next transfer works */
/* the driver sets the count of a read after it has queued it, when the last read may have been longer */
static void test_i2c_late_read_count(void)
{
    QTestState *qts = qtest_init(N42_ARGS);
    uint8_t longer[9];

    pmu_read_many(qts, PMU_EVENTS, longer, sizeof(longer));
    i2c_set(qts, 0, I2C_TXFIFO, TX_START | PMU_ADDR << 1);
    i2c_set(qts, 0, I2C_TXFIFO, PMU_ADC);
    i2c_set(qts, 0, I2C_TXFIFO, TX_START | PMU_ADDR << 1 | 1);
    i2c_set(qts, 0, I2C_TXFIFO, 2 | TX_READ | TX_STOP);
    i2c_set(qts, 0, I2C_IRQ_MASK, READ_IRQS);
    g_assert_false(aic_line(qts, I2C_IRQ(0)));
    i2c_set(qts, 0, I2C_READ_COUNT, 2 << 8);
    g_assert_true(aic_line(qts, I2C_IRQ(0)));
    g_assert_cmphex(i2c_reg(qts, 0, I2C_STATUS), ==, STATUS_ENDED | STATUS_RECEIVED);
    qtest_quit(qts);
}

static void test_i2c_nak(void)
{
    QTestState *qts = qtest_init(N42_ARGS);
    const unsigned missing = 0x1b;

    i2c_set(qts, 0, I2C_IRQ_MASK, READ_IRQS);
    i2c_set(qts, 0, I2C_TXFIFO, TX_START | missing << 1);
    i2c_set(qts, 0, I2C_TXFIFO, 0x0f);
    i2c_set(qts, 0, I2C_TXFIFO, TX_START | missing << 1 | 1);
    i2c_set(qts, 0, I2C_READ_COUNT, 1 << 8);
    i2c_set(qts, 0, I2C_TXFIFO, 1 | TX_READ | TX_STOP);
    g_assert_cmphex(i2c_reg(qts, 0, I2C_STATUS), ==, STATUS_ENDED | STATUS_NAK);
    g_assert_true(aic_line(qts, I2C_IRQ(0)));
    g_assert_cmphex(i2c_reg(qts, 0, I2C_RXFIFO), ==, RX_EMPTY);

    i2c_set(qts, 0, I2C_CONTROL, 0x200 | 0x04);
    g_assert_cmphex(i2c_reg(qts, 0, I2C_CONTROL), ==, 0x04);
    i2c_set(qts, 0, I2C_RESET, 0x80000000);
    i2c_set(qts, 0, I2C_STATUS, 0x0aa00040);
    g_assert_cmphex(i2c_reg(qts, 0, I2C_STATUS), ==, 0);
    pmu_write(qts, 0x1c, 0x5a);
    g_assert_cmphex(pmu_read(qts, 0x1c), ==, 0x5a);
    qtest_quit(qts);
}

static void test_pmu_defaults(void)
{
    QTestState *qts = qtest_init(N42_ARGS);

    g_assert_cmphex(pmu_read(qts, PMU_STATUS), ==, 0x08);
    pmu_write(qts, PMU_STATUS, 0xff);
    g_assert_cmphex(pmu_read(qts, PMU_STATUS), ==, 0x08);
    g_assert_cmphex(pmu_read(qts, PMU_MASKS), ==, 0xff);
    qtest_quit(qts);

    qts = qtest_init(N42_ARGS " -global d1972-pmu.vbus=off");
    g_assert_cmphex(pmu_read(qts, PMU_STATUS), ==, 0x00);
    qtest_quit(qts);
}

/* registers from 0x5e up exist twice, and those below only once */
static void test_pmu_pages(void)
{
    QTestState *qts = qtest_init(N42_ARGS);

    pmu_write(qts, 0x1c, 0x11);
    pmu_write(qts, 0x5f, 0x22);
    pmu_write(qts, PMU_PAGE, 1);
    g_assert_cmphex(pmu_read(qts, 0x1c), ==, 0x11);
    g_assert_cmphex(pmu_read(qts, 0x5f), ==, 0x00);
    pmu_write(qts, 0x5f, 0x33);
    pmu_write(qts, PMU_PAGE, 0);
    g_assert_cmphex(pmu_read(qts, 0x5f), ==, 0x22);
    qtest_quit(qts);
}

/* the end of a conversion travels from the pmu through its gpio pin to the interrupt controller */
static void test_pmu_adc_interrupt(void)
{
    QTestState *qts = qtest_init(N42_ARGS);
    uint8_t result[2], events[9];

    pmu_write(qts, PMU_MASKS + 1, 0x5f);
    qtest_writel(qts, GPIO_PIN(PIN_PMU), PIN_LEVEL_IRQ);
    qtest_writel(qts, GPIO_UNMASK(0), 1u << PIN_PMU);
    g_assert_false(aic_line(qts, GPIO_IRQ));

    pmu_write(qts, PMU_ADC, 0x20 | 0x02);
    g_assert_true(aic_line(qts, GPIO_IRQ));
    g_assert_cmphex(qtest_readl(qts, GPIO_STATUS(0)), ==, 1u << PIN_PMU);
    pmu_read_many(qts, PMU_EVENTS, events, sizeof(events));
    g_assert_cmphex(events[1], ==, ADC_DONE);
    /* reading the events clears them, and with them the level the pin interrupts on */
    qtest_writel(qts, GPIO_STATUS(0), 1u << PIN_PMU);
    g_assert_false(aic_line(qts, GPIO_IRQ));

    /* the battery thermistor reads 25 degrees: 10000 ohms in the driver's scale of raw * 800000 / 65536 */
    pmu_read_many(qts, PMU_ADC + 1, result, sizeof(result));
    g_assert_cmpuint(((result[1] << 4 | (result[0] & 0xf)) * 800000ull) >> 16, ==, 9997);
    qtest_quit(qts);
}

static void test_pmu_clock(void)
{
    QTestState *qts = qtest_init(N42_ARGS " -rtc base=2014-02-21T00:00:00,clock=vm");
    uint8_t c[4];

    pmu_read_many(qts, PMU_RTC, c, sizeof(c));
    g_assert_cmpuint(c[0] | c[1] << 8 | c[2] << 16 | (uint32_t)c[3] << 24, ==, 1392940800);
    qtest_clock_step(qts, MS_TO_NS(5000));
    pmu_read_many(qts, PMU_RTC, c, sizeof(c));
    g_assert_cmpuint(c[0] | c[1] << 8 | c[2] << 16 | (uint32_t)c[3] << 24, ==, 1392940805);
    qtest_quit(qts);
}

/* the kernel arms the watchdog and toggles the keepact line every 500 ms */
static void test_pmu_watchdog_is_fed(void)
{
    QTestState *qts = qtest_init(N42_ARGS " -action reboot=shutdown");

    pmu_write(qts, PMU_WATCHDOG, 0x2f);
    for (unsigned i = 0; i < 40; i++) {
        qtest_clock_step(qts, MS_TO_NS(500));
        qtest_writel(qts, GPIO_PIN(PIN_KEEPACT), i & 1 ? PIN_OUTPUT_LOW : PIN_OUTPUT_HIGH);
    }
    /* still running after 20 s; a machine that had stopped would not take the write */
    pmu_write(qts, 0x1c, 0x77);
    g_assert_cmphex(pmu_read(qts, 0x1c), ==, 0x77);
    qtest_clock_step(qts, MS_TO_NS(9000));
    expect_event(qts, "SHUTDOWN", "guest-reset");
    qtest_quit(qts);
}

static void test_pmu_restart(void)
{
    QTestState *qts = qtest_init(N42_ARGS " -action reboot=shutdown");

    i2c_set(qts, 0, I2C_TXFIFO, TX_START | PMU_ADDR << 1);
    i2c_set(qts, 0, I2C_TXFIFO, PMU_WATCHDOG);
    i2c_set(qts, 0, I2C_TXFIFO, 0x2b | TX_STOP);
    expect_event(qts, "SHUTDOWN", "guest-reset");
    qtest_quit(qts);
}

static void test_pmu_power_off(void)
{
    QTestState *qts = qtest_init(N42_ARGS);

    i2c_set(qts, 0, I2C_TXFIFO, TX_START | PMU_ADDR << 1);
    i2c_set(qts, 0, I2C_TXFIFO, PMU_STANDBY);
    i2c_set(qts, 0, I2C_TXFIFO, 0x01 | TX_STOP);
    expect_event(qts, "SHUTDOWN", "guest-shutdown");
    qtest_quit(qts);
}

static void test_gpio_pull_ups(void)
{
    QTestState *qts = qtest_init(N42_ARGS);
    static const unsigned bus_pins[] = { 58, 59, 60, 61, 88, 89 };

    for (unsigned i = 0; i < ARRAY_SIZE(bus_pins); i++) {
        g_assert_cmphex(qtest_readl(qts, GPIO_PIN(bus_pins[i])) & 1, ==, 1);
    }
    g_assert_cmphex(qtest_readl(qts, GPIO_PIN(57)) & 1, ==, 0);
    /* a restart keeps them */
    qtest_system_reset(qts);
    g_assert_cmphex(qtest_readl(qts, GPIO_PIN(58)) & 1, ==, 1);
    qtest_quit(qts);
}

/* the a6 has two more groups of interrupt pins than the a4 */
static void test_gpio_last_group(void)
{
    QTestState *qts = qtest_init(N42_ARGS);
    const unsigned pin = 0xe6;

    qtest_writel(qts, GPIO_PIN(pin), PIN_LEVEL_IRQ);
    qtest_set_irq_in(qts, "/machine/soc/gpio", "pin", pin, 1);
    g_assert_false(aic_line(qts, GPIO_IRQ));
    qtest_writel(qts, GPIO_UNMASK(7), 1u << (pin % 32));
    g_assert_true(aic_line(qts, GPIO_IRQ));
    g_assert_cmphex(qtest_readl(qts, GPIO_SUMMARY), ==, 1u << 7);
    g_assert_cmphex(qtest_readl(qts, GPIO_STATUS(7)), ==, 1u << (pin % 32));
    qtest_writel(qts, GPIO_MASK(7), 1u << (pin % 32));
    g_assert_false(aic_line(qts, GPIO_IRQ));
    qtest_quit(qts);
}

/* the accelerometer, set up the way AppleAP3DSH does */
#define ACCEL_BUS           1
#define ACCEL_ADDR          0x1d
#define ACCEL_IRQ_PIN       30
#define ACCEL_1G            16666

static uint8_t accel_read(QTestState *qts, uint8_t reg)
{
    uint8_t v;

    i2c_read(qts, ACCEL_BUS, ACCEL_ADDR, reg, &v, 1);
    return v;
}

static void accel_write(QTestState *qts, uint8_t reg, uint8_t v)
{
    i2c_write(qts, ACCEL_BUS, ACCEL_ADDR, reg, &v, 1);
}

static void test_accel_poses(void)
{
    static const struct {
        int64_t degrees;
        int16_t out[3];
    } poses[] = {
        { 0, { 0, -ACCEL_1G, 0 } }, { 90, { ACCEL_1G, 0, 0 } }, { 180, { 0, ACCEL_1G, 0 } }, { 270, { -ACCEL_1G, 0, 0 } },
    };
    static const uint8_t setup[] = { 0x67, 0, 0, 0x40, 0xc0, 0x10 };
    QTestState *qts = qtest_init(N42_ARGS);
    uint8_t v[6];

    g_assert_cmphex(accel_read(qts, 0x0f), ==, 0x3f);
    i2c_write(qts, ACCEL_BUS, ACCEL_ADDR, 0xa0, setup, sizeof(setup));
    i2c_read(qts, ACCEL_BUS, ACCEL_ADDR, 0xa0, v, sizeof(v));
    g_assert_cmpmem(v, sizeof(v), setup, sizeof(setup));
    for (int i = 0; i < ARRAY_SIZE(poses); i++) {
        qtest_qmp_assert_success(qts, "{ 'execute': 'qom-set', 'arguments': { 'path': '/machine/soc/skin',"
                                 " 'property': 'rotation', 'value': %" PRId64 " } }", poses[i].degrees);
        i2c_read(qts, ACCEL_BUS, ACCEL_ADDR, 0xa8, v, sizeof(v));
        for (int axis = 0; axis < 3; axis++) {
            g_assert_cmpint((int16_t)lduw_le_p(v + 2 * axis), ==, poses[i].out[axis]);
        }
    }
    /* 16 g full scale: the same gravity in coarser counts */
    accel_write(qts, 0x24, 0xe0);
    i2c_read(qts, ACCEL_BUS, ACCEL_ADDR, 0xa8, v, 2);
    g_assert_cmpint((int16_t)lduw_le_p(v), ==, -2040);
    qtest_quit(qts);
}

static void test_accel_fifo(void)
{
    QTestState *qts = qtest_init(N42_ARGS);
    const uint32_t bit = 1u << ACCEL_IRQ_PIN;
    const int64_t period = 10000000;
    uint8_t v[31 * 6];

    qtest_writel(qts, GPIO_PIN(ACCEL_IRQ_PIN), PIN_LEVEL_IRQ);
    qtest_writel(qts, GPIO_UNMASK(0), bit);
    /* 100 samples a second in stream mode with a watermark of 1 */
    accel_write(qts, 0x20, 0x67);
    accel_write(qts, 0x24, 0xc0);
    accel_write(qts, 0x2e, 0x41);
    accel_write(qts, 0x23, 0x48);
    g_assert_cmphex(accel_read(qts, 0x2f), ==, 0x20);
    accel_write(qts, 0x25, 0x56);

    qtest_clock_step(qts, period);
    g_assert_cmphex(accel_read(qts, 0x2f), ==, 0x01);
    g_assert_false(aic_line(qts, GPIO_IRQ));
    qtest_clock_step(qts, period);
    g_assert_cmphex(accel_read(qts, 0x2f), ==, 0x82);
    g_assert_true(aic_line(qts, GPIO_IRQ));

    /* one transfer takes both samples, and the line drops */
    i2c_read(qts, ACCEL_BUS, ACCEL_ADDR, 0xa8, v, 12);
    g_assert_cmpmem(v, 6, v + 6, 6);
    g_assert_cmpint((int16_t)lduw_le_p(v + 8), ==, -ACCEL_1G);
    g_assert_cmphex(accel_read(qts, 0x2f), ==, 0x20);
    qtest_writel(qts, GPIO_STATUS(0), bit);
    g_assert_false(aic_line(qts, GPIO_IRQ));

    /* a full fifo reports it, and keeps the last 32 samples */
    qtest_clock_step(qts, 100 * period);
    g_assert_cmphex(accel_read(qts, 0x2f), ==, 0xdf);
    i2c_read(qts, ACCEL_BUS, ACCEL_ADDR, 0xa8, v, sizeof(v));
    g_assert_cmphex(accel_read(qts, 0x2f), ==, 0x01);

    /* polling again: no samples collect and nothing interrupts */
    accel_write(qts, 0x2e, 0);
    qtest_writel(qts, GPIO_STATUS(0), bit);
    qtest_clock_step(qts, 100 * period);
    g_assert_cmphex(accel_read(qts, 0x2f), ==, 0x20);
    g_assert_false(aic_line(qts, GPIO_IRQ));
    qtest_quit(qts);
}

static void test_spi_interrupts(void)
{
    QTestState *qts = qtest_init(N42_ARGS);

    for (unsigned n = 0; n < 4; n++) {
        qtest_writel(qts, SPI_BASE(n) + SPI_SETUP, SPI_SETUP_TX_IRQ);
        qtest_writel(qts, SPI_BASE(n) + SPI_TXDATA, 0xa5);
        g_assert_false(aic_line(qts, SPI_IRQ(n)));
        qtest_writel(qts, SPI_BASE(n) + SPI_CTRL, 1);
        g_assert_true(aic_line(qts, SPI_IRQ(n)));
        qtest_writel(qts, SPI_BASE(n) + SPI_STATUS, SPI_DRAINED);
        g_assert_false(aic_line(qts, SPI_IRQ(n)));
    }
    qtest_quit(qts);
}

static void test_uart_ports(void)
{
    QTestState *qts = qtest_init(N42_ARGS);

    for (unsigned n = 0; n < 7; n++) {
        g_assert_cmphex(qtest_readl(qts, UART_BASE(n) + UART_UTRSTAT) & UTRSTAT_EMPTY, ==, UTRSTAT_EMPTY);
        qtest_writel(qts, UART_BASE(n) + UART_UCON, UCON_TXTHRESH_ENA);
        qtest_writel(qts, UART_BASE(n) + UART_UTXH, 'a');
        g_assert_true(aic_line(qts, UART_IRQ(n)));
    }
    qtest_quit(qts);
}

/* the console is the last port, which the device tree marks boot-console */
static void test_uart_console(void)
{
    g_autofree char *dir = g_dir_make_tmp("n42-uart-XXXXXX", NULL);
    g_autofree char *path = g_build_filename(dir, "log", NULL);
    g_autofree char *log = NULL;
    QTestState *qts = qtest_initf(N42_ARGS " -serial file:%s", path);

    qtest_writel(qts, UART_BASE(0) + UART_UTXH, 'x');
    qtest_writel(qts, UART_BASE(6) + UART_UTXH, 'o');
    qtest_writel(qts, UART_BASE(6) + UART_UTXH, 'k');
    qtest_quit(qts);
    g_assert_true(g_file_get_contents(path, &log, NULL, NULL));
    g_assert_cmpstr(log, ==, "ok");
    unlink(path);
    rmdir(dir);
}

static void test_cdma_channels(void)
{
    QTestState *qts = qtest_init(N42_ARGS);

    /* channels 38 to 44 are the ones the a4 does not have */
    for (unsigned n = 1; n < CDMA_CHANNELS; n++) {
        g_assert_cmphex(qtest_readl(qts, CDMA_CH(n)), ==, 0);
        qtest_writel(qts, CDMA_CH(n), CDMA_FLUSH);
        g_assert_cmphex(qtest_readl(qts, CDMA_CH(n)) & CDMA_FLUSHED, ==, CDMA_FLUSHED);
    }
    qtest_quit(qts);
}

/* a transfer from memory to the transmit fifo of spi port 1 on channel 17, as the touch driver sets it up */
static void test_cdma_feeds_spi(void)
{
    QTestState *qts = qtest_init(N42_ARGS);
    const uint32_t entry = DRAM_BASE + 0x1000, buffer = DRAM_BASE + 0x2000;
    const unsigned ch = 0x11;

    /* one descriptor with data that ends the command, then a terminator */
    qtest_writel(qts, entry, entry + 32);
    qtest_writel(qts, entry + 4, 0x103);
    qtest_writel(qts, entry + 8, buffer);
    qtest_writel(qts, entry + 12, 8);
    qtest_writel(qts, entry + 36, 0);
    qtest_writel(qts, CDMA_CH(ch) + 0x04, CDMA_TO_PERIPH);
    qtest_writel(qts, CDMA_CH(ch) + 0x08, SPI_BASE(1) + SPI_TXDATA);
    qtest_writel(qts, CDMA_CH(ch) + 0x14, entry);

    /* the channel waits until the port asks for data */
    qtest_writel(qts, SPI_BASE(1) + SPI_TXLENGTH, 8);
    qtest_writel(qts, CDMA_CH(ch), CDMA_START);
    g_assert_cmphex(qtest_readl(qts, CDMA_CH(ch)) & CDMA_RUNNING, ==, CDMA_RUNNING);
    g_assert_false(aic_line(qts, CDMA_IRQ(ch)));
    qtest_writel(qts, SPI_BASE(1) + SPI_SETUP, SPI_SETUP_DMA_TX | SPI_SETUP_TX_IRQ);
    g_assert_cmphex(qtest_readl(qts, CDMA_CH(ch)) & CDMA_RUNNING, ==, 0);
    g_assert_true(aic_line(qts, CDMA_IRQ(ch)));
    g_assert_cmphex(qtest_readl(qts, SPI_BASE(1) + SPI_STATUS) & SPI_DRAINED, ==, SPI_DRAINED);
    g_assert_true(aic_line(qts, SPI_IRQ(1)));
    qtest_quit(qts);
}

/*
 * applecdma panics when a core handles the interrupt of a channel that another core
 * has stopped meanwhile, unless the channel says it is halted
 */
static void test_cdma_reports_halted(void)
{
    QTestState *qts = qtest_init(N42_ARGS);
    const uint32_t entry = DRAM_BASE + 0x1000, buffer = DRAM_BASE + 0x2000;
    const unsigned ch = 0x11;
    uint32_t status;

    qtest_writel(qts, entry, entry + 32);
    qtest_writel(qts, entry + 4, 0x103);
    qtest_writel(qts, entry + 8, buffer);
    qtest_writel(qts, entry + 12, 8);
    qtest_writel(qts, entry + 36, 0);
    qtest_writel(qts, CDMA_CH(ch) + 0x04, CDMA_TO_PERIPH);
    qtest_writel(qts, CDMA_CH(ch) + 0x08, SPI_BASE(1) + SPI_TXDATA);
    qtest_writel(qts, SPI_BASE(1) + SPI_TXLENGTH, 8);

    for (int round = 0; round < 2; round++) {
        /* the second start writes back the status it read, halted bit included, as the driver does */
        status = qtest_readl(qts, CDMA_CH(ch));
        g_assert_cmphex(status & CDMA_STATE, ==, round ? CDMA_HALTED : 0);
        qtest_writel(qts, CDMA_CH(ch) + 0x14, entry);
        qtest_writel(qts, CDMA_CH(ch), (status & ~CDMA_ACK) | CDMA_START);
        g_assert_cmphex(qtest_readl(qts, CDMA_CH(ch)) & CDMA_STATE, ==, CDMA_RUNNING);

        /* the driver's stop: flush, wait for it, abort. then the late interrupt handler acknowledges */
        qtest_writel(qts, CDMA_CH(ch), qtest_readl(qts, CDMA_CH(ch)) | CDMA_FLUSH);
        status = qtest_readl(qts, CDMA_CH(ch));
        g_assert_cmphex(status & CDMA_FLUSHED, ==, CDMA_FLUSHED);
        qtest_writel(qts, CDMA_CH(ch), status | CDMA_ABORT);
        qtest_writel(qts, CDMA_CH(ch), qtest_readl(qts, CDMA_CH(ch)) | CDMA_ACK);
        g_assert_cmphex(qtest_readl(qts, CDMA_CH(ch)), ==, CDMA_HALTED);
        g_assert_false(aic_line(qts, CDMA_IRQ(ch)));
    }

    /* a channel that comes to the end of its chain halts too */
    qtest_writel(qts, CDMA_CH(ch) + 0x14, entry);
    qtest_writel(qts, CDMA_CH(ch), CDMA_START);
    qtest_writel(qts, SPI_BASE(1) + SPI_SETUP, SPI_SETUP_DMA_TX | SPI_SETUP_TX_IRQ);
    g_assert_cmphex(qtest_readl(qts, CDMA_CH(ch)) & CDMA_STATE, ==, CDMA_HALTED);
    qtest_quit(qts);
}

static uint32_t fmi_reg(QTestState *qts, unsigned bus, uint32_t reg)
{
    return qtest_readl(qts, FMI_BASE(bus) + reg);
}

static void fmi_set(QTestState *qts, unsigned bus, uint32_t reg, uint32_t v)
{
    qtest_writel(qts, FMI_BASE(bus) + reg, v);
}

static void fmi_command(QTestState *qts, unsigned bus, uint8_t op, uint8_t confirm, uint32_t phases)
{
    fmi_set(qts, bus, FMI_CMD, op | confirm << 8);
    fmi_set(qts, bus, FMI_TRIGGER, phases);
}

static uint8_t ppn_status(QTestState *qts, unsigned bus)
{
    fmi_command(qts, bus, 0x77, 0x7d, FMI_CMD0 | FMI_CMD1);
    fmi_set(qts, bus, FMI_TRIGGER, FMI_POLL);
    return fmi_reg(qts, bus, FMI_STATUS_BYTE);
}

static uint32_t ppn_pattern(uint32_t row, unsigned n)
{
    return row * 2654435761u + n;
}

/* metadata words follow the data words in the pattern */
static uint8_t ppn_program(QTestState *qts, unsigned bus, uint32_t row)
{
    fmi_set(qts, bus, FMI_CONTROL, FMI_RESET_FIFOS);
    fmi_set(qts, bus, FMI_ADDR0, row);
    fmi_set(qts, bus, FMI_NADDR, 3);
    fmi_command(qts, bus, 0x8a, 0, FMI_CMD0 | FMI_ADDR);
    fmi_set(qts, bus, FMI_TRANSFER, PPN_UNIT);
    for (unsigned u = 0; u < PPN_UNITS; u++) {
        fmi_set(qts, bus, FMI_CONTROL, FMI_START_TX);
        for (unsigned i = 0; i < PPN_META_WORDS; i++) {
            fmi_set(qts, bus, FMI_META, ppn_pattern(row, PPN_UNITS * PPN_UNIT_WORDS + u * PPN_META_WORDS + i));
        }
        for (unsigned i = 0; i < PPN_UNIT_WORDS; i++) {
            fmi_set(qts, bus, FMI_DATA, ppn_pattern(row, u * PPN_UNIT_WORDS + i));
        }
    }
    fmi_command(qts, bus, 0x17, 0, FMI_CMD0);
    return ppn_status(qts, bus);
}

static uint8_t ppn_read(QTestState *qts, unsigned bus, uint32_t row)
{
    fmi_set(qts, bus, FMI_CONTROL, FMI_RESET_FIFOS);
    fmi_set(qts, bus, FMI_ADDR0, 0);
    fmi_set(qts, bus, FMI_ADDR1, row);
    fmi_set(qts, bus, FMI_NADDR, 7);
    fmi_command(qts, bus, 0x0a, 0, FMI_CMD0 | FMI_ADDR);
    return ppn_status(qts, bus);
}

/* takes the page a read has loaded off the bus */
static void ppn_check_page(QTestState *qts, unsigned bus, uint32_t row)
{
    fmi_command(qts, bus, 0x7a, 0, FMI_CMD0);
    fmi_set(qts, bus, FMI_TRANSFER, PPN_UNIT);
    for (unsigned u = 0; u < PPN_UNITS; u++) {
        fmi_set(qts, bus, FMI_CONTROL, FMI_START_RX);
        for (unsigned i = 0; i < PPN_UNIT_WORDS; i++) {
            g_assert_cmphex(fmi_reg(qts, bus, FMI_DATA), ==, ppn_pattern(row, u * PPN_UNIT_WORDS + i));
        }
        for (unsigned i = 0; i < PPN_META_WORDS; i++) {
            g_assert_cmphex(fmi_reg(qts, bus, FMI_META), ==,
                            ppn_pattern(row, PPN_UNITS * PPN_UNIT_WORDS + u * PPN_META_WORDS + i));
        }
    }
}

static uint8_t ppn_erase(QTestState *qts, unsigned bus, uint32_t row)
{
    fmi_set(qts, bus, FMI_ADDR0, row);
    fmi_set(qts, bus, FMI_NADDR, 3);
    fmi_command(qts, bus, 0x6a, 0, FMI_CMD0 | FMI_ADDR);
    return ppn_status(qts, bus);
}

/* boots with a blank flash image; the caller removes it */
static QTestState *ppn_start(char **path)
{
    GError *err = NULL;
    int fd = g_file_open_tmp("fourscore-ppn-XXXXXX", path, &err);
    QTestState *qts;

    g_assert_no_error(err);
    g_assert_cmpint(ftruncate(fd, PPN_IMAGE_BYTES), ==, 0);
    close(fd);
    qts = qtest_initf(N42_ARGS " -drive if=mtd,file=%s,format=raw,discard=unmap", *path);
    for (unsigned bus = 0; bus < 2; bus++) {
        fmi_set(qts, bus, FMI_CE_MASK, 1);
    }
    return qts;
}

static void ppn_stop(QTestState *qts, char *path)
{
    qtest_quit(qts);
    unlink(path);
    g_free(path);
}

static void test_ppn_identify(void)
{
    QTestState *qts = qtest_init(N42_ARGS);

    for (unsigned bus = 0; bus < 2; bus++) {
        fmi_set(qts, bus, FMI_CE_MASK, 1);
        fmi_set(qts, bus, FMI_ADDR0, 0);
        fmi_set(qts, bus, FMI_NADDR, 0);
        fmi_command(qts, bus, 0x90, 0, FMI_CMD0 | FMI_ADDR);
        fmi_set(qts, bus, FMI_TRANSFER, 1 | 8 << 8);
        fmi_set(qts, bus, FMI_CONTROL, FMI_START_RX);
        g_assert_cmphex(fmi_reg(qts, bus, FMI_DATA), ==, 0x014e5050);
        g_assert_cmphex(fmi_reg(qts, bus, FMI_DATA), ==, 0x0505);

        /* the parameter page: its title, then the caus and the blocks of each */
        fmi_command(qts, bus, 0x92, 0x97, FMI_CMD0 | FMI_CMD1);
        fmi_set(qts, bus, FMI_TRANSFER, 1 | 512 << 8);
        fmi_set(qts, bus, FMI_CONTROL, FMI_START_RX);
        for (unsigned i = 0; i < 128; i++) {
            uint32_t v = fmi_reg(qts, bus, FMI_DATA);

            if (i == 0) {
                g_assert_cmphex(v, ==, 0x204e5050);
            } else if (i == 0x10 / 4) {
                g_assert_cmpuint(v, ==, 2);
            } else if (i == 0x18 / 4) {
                g_assert_cmpuint(v, ==, 1056);
            }
        }
    }
    qtest_quit(qts);
}

static void test_ppn_program_read_erase(void)
{
    char *path = NULL;
    QTestState *qts = ppn_start(&path);
    const uint32_t row = PPN_ROW(1, 1055, 255);

    g_assert_cmphex(ppn_read(qts, 1, row), ==, PPN_ERASED);
    g_assert_cmphex(ppn_program(qts, 1, row), ==, PPN_GOOD);
    g_assert_cmphex(ppn_read(qts, 1, row), ==, PPN_GOOD);
    ppn_check_page(qts, 1, row);
    /* its neighbours, the other cau, and the other bus are untouched */
    g_assert_cmphex(ppn_read(qts, 1, row - 1), ==, PPN_ERASED);
    g_assert_cmphex(ppn_read(qts, 1, PPN_ROW(0, 1055, 255)), ==, PPN_ERASED);
    g_assert_cmphex(ppn_read(qts, 0, row), ==, PPN_ERASED);
    /* a page takes one program between erases */
    g_assert_cmphex(ppn_program(qts, 1, row), ==, PPN_FAILED);
    g_assert_cmphex(ppn_erase(qts, 1, PPN_ROW(1, 1055, 0)), ==, PPN_GOOD);
    g_assert_cmphex(ppn_read(qts, 1, row), ==, PPN_ERASED);
    /* there is no block 1056 */
    g_assert_cmphex(ppn_read(qts, 1, PPN_ROW(0, 1056, 0)), ==, PPN_FAILED);
    ppn_stop(qts, path);
}

static void test_ppn_slc(void)
{
    char *path = NULL;
    QTestState *qts = ppn_start(&path);
    const uint32_t row = PPN_ROW(0, 3, 127);

    g_assert_cmphex(ppn_program(qts, 0, row | PPN_SLC), ==, PPN_GOOD);
    g_assert_cmphex(ppn_read(qts, 0, row | PPN_SLC), ==, PPN_GOOD);
    ppn_check_page(qts, 0, row | PPN_SLC);
    /* the same cells mean nothing when they are read as two bits */
    g_assert_cmphex(ppn_read(qts, 0, row), ==, PPN_FAILED);
    /* a block has half the pages in this mode */
    g_assert_cmphex(ppn_program(qts, 0, PPN_ROW(0, 3, 128) | PPN_SLC), ==, PPN_FAILED);
    ppn_stop(qts, path);
}

/* the layout of the image, which the tools that build one depend on */
static void test_ppn_image(void)
{
    char *path = NULL;
    QTestState *qts = ppn_start(&path);
    const uint32_t row = PPN_ROW(1, 2, 5);
    const int64_t record = ((1 * 2 + 1) * 1056 + 2) * 256 + 5;
    uint32_t words[PPN_RECORD_BYTES / 4];
    FILE *f;

    g_assert_cmphex(ppn_program(qts, 1, row), ==, PPN_GOOD);
    qtest_quit(qts);
    f = fopen(path, "rb");
    g_assert_nonnull(f);
    g_assert_cmpint(fseeko(f, record * PPN_RECORD_BYTES, SEEK_SET), ==, 0);
    g_assert_cmpint(fread(words, sizeof(words), 1, f), ==, 1);
    fclose(f);
    for (unsigned i = 0; i < PPN_UNITS * (PPN_UNIT_WORDS + PPN_META_WORDS); i++) {
        g_assert_cmphex(le32_to_cpu(words[i]), ==, ppn_pattern(row, i));
    }
    g_assert_cmphex(le32_to_cpu(words[PPN_UNITS * (PPN_UNIT_WORDS + PPN_META_WORDS)]), ==, 1);

    qts = qtest_initf(N42_ARGS " -drive if=mtd,file=%s,format=raw", path);
    fmi_set(qts, 1, FMI_CE_MASK, 1);
    g_assert_cmphex(ppn_read(qts, 1, row), ==, PPN_GOOD);
    ppn_check_page(qts, 1, row);
    ppn_stop(qts, path);
}

/* dma may fill the fifo with a whole boot page before the first of its transfers starts */
static void test_ppn_boot_page(void)
{
    char *path = NULL;
    QTestState *qts = ppn_start(&path);
    const unsigned sectors = 3, words = 128;

    fmi_set(qts, 0, FMI_CONTROL, FMI_RESET_FIFOS);
    fmi_set(qts, 0, FMI_ADDR0, 0);
    fmi_set(qts, 0, FMI_NADDR, 3);
    fmi_command(qts, 0, 0x8a, 0, FMI_CMD0 | FMI_ADDR);
    fmi_set(qts, 0, FMI_TRANSFER, 1 | 512 << 8);
    for (unsigned i = 0; i < sectors * words; i++) {
        fmi_set(qts, 0, FMI_DATA, ppn_pattern(0, i));
    }
    for (unsigned n = 0; n < sectors; n++) {
        fmi_set(qts, 0, FMI_CONTROL, FMI_START_TX);
        g_assert_cmphex(fmi_reg(qts, 0, FMI_EVENTS) & FMI_TRANSFER_DONE, ==, FMI_TRANSFER_DONE);
        fmi_set(qts, 0, FMI_EVENTS, FMI_TRANSFER_DONE);
    }
    fmi_command(qts, 0, 0x17, 0, FMI_CMD0);
    g_assert_cmphex(ppn_status(qts, 0), ==, PPN_GOOD);

    g_assert_cmphex(ppn_read(qts, 0, 0), ==, PPN_GOOD);
    for (unsigned n = 0; n < sectors; n++) {
        fmi_set(qts, 0, FMI_CONTROL, FMI_START_RX);
        for (unsigned i = 0; i < words; i++) {
            g_assert_cmphex(fmi_reg(qts, 0, FMI_DATA), ==, ppn_pattern(0, n * words + i));
        }
    }
    ppn_stop(qts, path);
}

static void test_ppn_bad_block_table(void)
{
    QTestState *qts = qtest_init(N42_ARGS);

    /* one bit per block, set for a good one */
    fmi_set(qts, 0, FMI_CE_MASK, 1);
    fmi_set(qts, 0, FMI_ADDR0, 0x184);
    fmi_set(qts, 0, FMI_NADDR, 1);
    fmi_command(qts, 0, 0xee, 0, FMI_CMD0 | FMI_ADDR);
    fmi_set(qts, 0, FMI_TRANSFER, 1 | 132 << 8);
    fmi_set(qts, 0, FMI_CONTROL, FMI_START_RX);
    for (unsigned i = 0; i < 1056 / 32; i++) {
        g_assert_cmphex(fmi_reg(qts, 0, FMI_DATA), ==, 0xffffffff);
    }
    qtest_quit(qts);
}

static void test_fmi_sequencer(void)
{
    QTestState *qts = qtest_init(N42_ARGS);

    fmi_set(qts, 1, FMI_SEQ_EVENT_EN, 1);
    fmi_set(qts, 1, FMI_EVENT_EN, FMI_SEQ_EVENT);
    /* raise an event, stop, and raise another once told to go on */
    fmi_set(qts, 1, FMI_SEQ_CMD, 0x0c001234);
    g_assert_cmphex(fmi_reg(qts, 1, FMI_SEQ_CODE), ==, 0x1234);
    g_assert_true(aic_line(qts, FMI_IRQ(1)));
    g_assert_false(aic_line(qts, FMI_IRQ(0)));
    fmi_set(qts, 1, FMI_SEQ_EVENTS, 1);
    fmi_set(qts, 1, FMI_EVENTS, FMI_SEQ_EVENT);
    g_assert_false(aic_line(qts, FMI_IRQ(1)));
    fmi_set(qts, 1, FMI_SEQ_CMD, 0x0d000000);
    fmi_set(qts, 1, FMI_SEQ_CMD, 0x0c005678);
    g_assert_cmphex(fmi_reg(qts, 1, FMI_SEQ_CODE), ==, 0x1234);
    fmi_set(qts, 1, FMI_CONTROL, FMI_SEQ_RUN);
    g_assert_cmphex(fmi_reg(qts, 1, FMI_SEQ_CODE), ==, 0x5678);
    qtest_quit(qts);
}

/* -------------------------------------------------------- display */

static uint32_t dp_reg(QTestState *qts, uint32_t reg)
{
    return qtest_readl(qts, DP_BASE + reg);
}

static void dp_set(QTestState *qts, uint32_t reg, uint32_t v)
{
    qtest_writel(qts, DP_BASE + reg, v);
}

static uint32_t clcd_reg(QTestState *qts, uint32_t reg)
{
    return qtest_readl(qts, CLCD_BASE + reg);
}

static void clcd_set(QTestState *qts, uint32_t reg, uint32_t v)
{
    qtest_writel(qts, CLCD_BASE + reg, v);
}

/* the picture as the console shows it; also checks its size */
static uint8_t *dp_dump(QTestState *qts)
{
    g_autofree char *path = NULL;
    g_autoptr(GError) err = NULL;
    uint8_t *ppm;
    gsize len;
    int fd = g_file_open_tmp("n42-screendump-XXXXXX", &path, &err);

    g_assert_no_error(err);
    close(fd);
    g_free(qtest_hmp(qts, "screendump %s", path));
    g_assert_true(g_file_get_contents(path, (gchar **)&ppm, &len, &err));
    unlink(path);
    g_assert_cmpuint(len, ==, strlen(DP_PPM_HEADER) + PANEL_WIDTH * PANEL_HEIGHT * 3);
    g_assert_cmpint(memcmp(ppm, DP_PPM_HEADER, strlen(DP_PPM_HEADER)), ==, 0);
    return ppm;
}

static uint32_t dp_pixel(const uint8_t *ppm, unsigned x, unsigned y)
{
    const uint8_t *p = ppm + strlen(DP_PPM_HEADER) + (y * PANEL_WIDTH + x) * 3;

    return p[0] << 16 | p[1] << 8 | p[2];
}

static void dp_check_pixel(QTestState *qts, unsigned x, unsigned y, uint32_t rgb)
{
    g_autofree uint8_t *ppm = dp_dump(qts);

    g_assert_cmphex(dp_pixel(ppm, x, y), ==, rgb);
}

/* a linear xrgb8888 window a over the whole panel */
static void dp_show_window(QTestState *qts, uint32_t addr)
{
    dp_set(qts, DP_WIN_A + DP_WIN_ADDR, addr);
    dp_set(qts, DP_WIN_A + DP_WIN_STRIDE, PANEL_STRIDE);
    dp_set(qts, DP_WIN_A + DP_WIN_POSITION, 0);
    dp_set(qts, DP_WIN_A + DP_WIN_SIZE, PANEL_WIDTH << 16 | PANEL_HEIGHT);
    dp_set(qts, DP_WIN_A + DP_WIN_CTRL, 0x1001);
    dp_set(qts, DP_LAYER_ENABLE, DP_LAYER_A);
}

/* a restarted kernel must find its zero filled data empty and its segments as they were */
static void test_bundle_reset_clears_gaps(void)
{
    g_autofree char *path = NULL;
    g_autofree char *args = NULL;
    g_autoptr(GError) err = NULL;
    /* out of order like the real ones: boot_args, a segment past it, then the kernel's two */
    static const uint32_t segments[] = { 0x5000, 0x9000, 0x3000, 0x1000 };
    uint8_t bundle[20 + 4 * 8 + 4 * 320] = "FSBT";
    int fd = g_file_open_tmp("n42-bundle-XXXXXX", &path, &err);
    QTestState *qts;

    g_assert_no_error(err);
    stl_le_p(bundle + 4, 1);
    stl_le_p(bundle + 8, DRAM_BASE + 0x1000);
    stl_le_p(bundle + 12, DRAM_BASE + segments[0]);
    stl_le_p(bundle + 16, ARRAY_SIZE(segments));
    for (unsigned i = 0; i < ARRAY_SIZE(segments); i++) {
        stl_le_p(bundle + 20 + 8 * i, DRAM_BASE + segments[i]);
        stl_le_p(bundle + 24 + 8 * i, 320);
        /* boot_args stay empty, which means no picture */
        memset(bundle + 20 + 4 * 8 + 320 * i, i ? 0x11 * i : 0, 320);
    }
    g_assert_cmpint(write(fd, bundle, sizeof(bundle)), ==, sizeof(bundle));
    close(fd);

    args = g_strdup_printf("%s,boot-bundle=%s", N42_ARGS, path);
    qts = qtest_init(args);
    qtest_memset(qts, DRAM_BASE, 0xff, 0xa000);
    qtest_system_reset(qts);
    /* both ends of the gaps, which start right after a segment */
    g_assert_cmphex(qtest_readl(qts, DRAM_BASE + 0x1000 + 320), ==, 0);
    g_assert_cmphex(qtest_readl(qts, DRAM_BASE + 0x2ffc), ==, 0);
    g_assert_cmphex(qtest_readl(qts, DRAM_BASE + 0x3000 + 320), ==, 0);
    g_assert_cmphex(qtest_readl(qts, DRAM_BASE + 0x4ffc), ==, 0);
    for (unsigned i = 1; i < ARRAY_SIZE(segments); i++) {
        g_assert_cmphex(qtest_readl(qts, DRAM_BASE + segments[i]), ==, 0x11111111 * i);
        g_assert_cmphex(qtest_readl(qts, DRAM_BASE + segments[i] + 316), ==, 0x11111111 * i);
    }
    /* memory outside the kernel is not the loader's */
    g_assert_cmphex(qtest_readl(qts, DRAM_BASE), ==, 0xffffffff);
    g_assert_cmphex(qtest_readl(qts, DRAM_BASE + 0x8ffc), ==, 0xffffffff);
    qtest_quit(qts);
    unlink(path);
}

/* iboot leaves the logo in window a and the panel running; the display driver does not load without it */
static void test_display_handoff(void)
{
    g_autofree char *path = NULL;
    g_autofree char *args = NULL;
    g_autoptr(GError) err = NULL;
    uint8_t bundle[28 + 320] = "FSBT";
    uint8_t *boot_args = bundle + 28;
    int fd = g_file_open_tmp("n42-bundle-XXXXXX", &path, &err);
    QTestState *qts;

    g_assert_no_error(err);
    stl_le_p(bundle + 4, 1);
    stl_le_p(bundle + 8, DRAM_BASE);
    stl_le_p(bundle + 12, DRAM_BASE + 0x1000);
    stl_le_p(bundle + 16, 1);
    stl_le_p(bundle + 20, DRAM_BASE + 0x1000);
    stl_le_p(bundle + 24, 320);
    stl_le_p(boot_args + 20, BOOT_FB);
    stl_le_p(boot_args + 28, PANEL_STRIDE);
    stl_le_p(boot_args + 32, PANEL_WIDTH);
    stl_le_p(boot_args + 36, PANEL_HEIGHT);
    stl_le_p(boot_args + 40, 32);
    g_assert_cmpint(write(fd, bundle, sizeof(bundle)), ==, sizeof(bundle));
    close(fd);

    args = g_strdup_printf("%s,boot-bundle=%s", N42_ARGS, path);
    qts = qtest_init(args);
    for (unsigned pass = 0; pass < 2; pass++) {
        g_assert_cmphex(clcd_reg(qts, CLCD_VIDCON) & 1, ==, 1);
        g_assert_cmphex(clcd_reg(qts, CLCD_SIZE), ==, (PANEL_WIDTH - 1) << 16 | (PANEL_HEIGHT - 1));
        g_assert_cmphex(dp_reg(qts, DP_LAYER_ENABLE), ==, DP_LAYER_A);
        g_assert_cmphex(dp_reg(qts, DP_WIN_A + DP_WIN_ADDR), ==, BOOT_FB);
        g_assert_cmphex(dp_reg(qts, DP_WIN_A + DP_WIN_START), ==, 0);
        g_assert_cmphex(dp_reg(qts, DP_WIN_A + DP_WIN_END), ==, PANEL_WIDTH << 16 | PANEL_HEIGHT);
        qtest_writel(qts, BOOT_FB + 1135 * PANEL_STRIDE + 639 * 4, 0x00102030);
        dp_check_pixel(qts, 639, 1135, 0x102030);
        /* the second pass sees what a restart leaves */
        dp_set(qts, DP_LAYER_ENABLE, 0);
        clcd_set(qts, CLCD_VIDCON, 0);
        qtest_system_reset(qts);
    }
    qtest_quit(qts);
    unlink(path);
}

static void test_display_window(void)
{
    QTestState *qts = qtest_init(N42_ARGS);
    g_autofree uint8_t *ppm = NULL;

    qtest_writel(qts, BOOT_FB, 0x00112233);
    qtest_writel(qts, BOOT_FB + 2 * PANEL_STRIDE + 3 * 4, 0x00445566);
    dp_show_window(qts, BOOT_FB);
    dp_check_pixel(qts, 0, 0, 0x112233);

    /* a window at (1, 1100) that shows its surface from (3, 2) */
    dp_set(qts, DP_WIN_A + DP_WIN_ORIGIN, 3 << 16 | 2);
    dp_set(qts, DP_WIN_A + DP_WIN_POSITION, 1 << 16 | 1100);
    ppm = dp_dump(qts);
    g_assert_cmphex(dp_pixel(ppm, 0, 0), ==, 0);
    g_assert_cmphex(dp_pixel(ppm, 1, 1100), ==, 0x445566);
    qtest_quit(qts);
}

/* a window smaller than the panel, as voice memos has for its waveform, with the values ios writes */
static void test_display_window_placed(void)
{
    QTestState *qts = qtest_init(N42_ARGS);
    g_autofree uint8_t *ppm = NULL, *beyond = NULL;

    for (unsigned y = 0; y < 291; y++) {
        qtest_writel(qts, BOOT_FB + y * PANEL_STRIDE, 0x00100000 + y);
    }
    dp_show_window(qts, BOOT_FB);
    dp_set(qts, DP_WIN_A + DP_WIN_POSITION, 210);
    dp_set(qts, DP_WIN_A + DP_WIN_SIZE, PANEL_WIDTH << 16 | 290);
    /* the corners inside the surface do not move the window */
    dp_set(qts, DP_WIN_A + DP_WIN_START, 0);
    dp_set(qts, DP_WIN_A + DP_WIN_END, PANEL_WIDTH << 16 | 290);
    ppm = dp_dump(qts);
    g_assert_cmphex(dp_pixel(ppm, 0, 0), ==, 0);
    g_assert_cmphex(dp_pixel(ppm, 0, 209), ==, 0);
    g_assert_cmphex(dp_pixel(ppm, 0, 210), ==, 0x100000);
    g_assert_cmphex(dp_pixel(ppm, 0, 499), ==, 0x100000 + 289);
    g_assert_cmphex(dp_pixel(ppm, 0, 500), ==, 0);

    /* the largest fields there are reach past the panel, which cuts the window off */
    dp_set(qts, DP_WIN_A + DP_WIN_POSITION, 0xf800fc6f);
    dp_set(qts, DP_WIN_A + DP_WIN_SIZE, 0xffffffff);
    beyond = dp_dump(qts);
    g_assert_cmphex(dp_pixel(beyond, 0, 1134), ==, 0);
    g_assert_cmphex(dp_pixel(beyond, 0, 1135), ==, 0x100000);
    dp_set(qts, DP_WIN_A + DP_WIN_POSITION, 0xffffffff);
    dp_check_pixel(qts, 639, 1135, 0);
    qtest_quit(qts);
}

/* a swap arrives as address and value pairs and applies at the next blank */
static void test_display_swap(void)
{
    const uint32_t swap[] = {
        0x00010000 | (DP_WIN_A + DP_WIN_ADDR), BOOT_FB + 0x800000,
        0x00010000 | (DP_WIN_A + DP_WIN_POSITION), 5 << 16 | 1000,
    };
    QTestState *qts = qtest_init(N42_ARGS);

    qtest_writel(qts, BOOT_FB, 0x00112233);
    qtest_writel(qts, BOOT_FB + 0x800000, 0x00445566);
    dp_show_window(qts, BOOT_FB);
    dp_set(qts, DP_FIFO_DATA, 0xa0000000 | ARRAY_SIZE(swap) << 16 | 7);
    for (unsigned i = 0; i < ARRAY_SIZE(swap); i++) {
        dp_set(qts, DP_FIFO_DATA, swap[i]);
    }
    dp_check_pixel(qts, 0, 0, 0x112233);
    dp_set(qts, DP_FIFO_COMMIT, 8);
    qtest_clock_step(qts, MS_TO_NS(2000));
    g_assert_cmphex(dp_reg(qts, DP_FIFO_TOKEN), ==, 7);
    g_assert_cmphex(dp_reg(qts, DP_INT_STATUS) & DP_INT_FIFO_DONE, ==, DP_INT_FIFO_DONE);
    dp_check_pixel(qts, 0, 0, 0);
    dp_check_pixel(qts, 5, 1000, 0x445566);
    qtest_quit(qts);
}

/* each block has a mask of its own, and neither line moves for a status bit that its mask leaves out */
static void test_display_interrupts(void)
{
    QTestState *qts = qtest_init(N42_ARGS);

    clcd_set(qts, CLCD_VIDCON, 1);
    qtest_clock_step(qts, MS_TO_NS(2000));
    g_assert_cmphex(dp_reg(qts, DP_INT_STATUS), ==, DP_INT_VBLANK);
    g_assert_cmphex(clcd_reg(qts, CLCD_INT_STATUS) & CLCD_INT_BLANK, ==, CLCD_INT_BLANK);
    g_assert_false(aic_line(qts, DP_IRQ));
    g_assert_false(aic_line(qts, CLCD_IRQ));

    dp_set(qts, DP_INT_MASK, DP_INT_FIFO_DONE);
    g_assert_false(aic_line(qts, DP_IRQ));
    dp_set(qts, DP_INT_MASK, DP_INT_VBLANK);
    g_assert_true(aic_line(qts, DP_IRQ));
    g_assert_false(aic_line(qts, CLCD_IRQ));
    dp_set(qts, DP_INT_STATUS, DP_INT_VBLANK);
    g_assert_false(aic_line(qts, DP_IRQ));

    clcd_set(qts, CLCD_INT_MASK, CLCD_INT_BLANK);
    g_assert_true(aic_line(qts, CLCD_IRQ));
    clcd_set(qts, CLCD_INT_STATUS, CLCD_INT_BLANK);
    g_assert_false(aic_line(qts, CLCD_IRQ));
    qtest_clock_step(qts, MS_TO_NS(20));
    g_assert_true(aic_line(qts, CLCD_IRQ));
    qtest_quit(qts);
}

/* the pipe follows page tables in dram, one for every 4 mb of surface */
static void test_display_mmu(void)
{
    /* the first entry is the page the surface starts in, wherever that is in device space */
    static const uint32_t surfaces[] = { 0, 0x00412000 };
    static const struct { uint32_t page, rgb; } rows[] = {
        { 0, 0xbbbbbb }, { 1, 0xaaaaaa }, { 5, 0 }, { 10, 0xcccccc }, { 0x400, 0xdddddd },
    };
    QTestState *qts = qtest_init(N42_ARGS);

    /* the first two pages are swapped, page 5 is not mapped, and page 10 is */
    qtest_writel(qts, DP_TABLE, (BOOT_FB + 0x1000) | 1);
    qtest_writel(qts, DP_TABLE + 4, BOOT_FB | 1);
    qtest_writel(qts, DP_TABLE + 4 * 5, BOOT_FB);
    qtest_writel(qts, DP_TABLE + 4 * 10, (BOOT_FB + 0x2000) | 1);
    /* the page after the first table's last is the first of the second one */
    qtest_writel(qts, DP_TABLE + 0x1000, (BOOT_FB + 0x3000) | 1);
    qtest_writel(qts, BOOT_FB, 0x00aaaaaa);
    qtest_writel(qts, BOOT_FB + 0x1000, 0x00bbbbbb);
    qtest_writel(qts, BOOT_FB + 0x2000, 0x00cccccc);
    qtest_writel(qts, BOOT_FB + 0x3000, 0x00dddddd);
    dp_show_window(qts, 0);
    dp_set(qts, DP_WIN_A + DP_WIN_TABLE(0), DP_TABLE);
    dp_set(qts, DP_WIN_A + DP_WIN_TABLE(1), DP_TABLE + 0x1000);
    dp_set(qts, DP_WIN_A + DP_WIN_MMU, 1);
    /* a page to a row, and one row in reach of the panel at a time, so an unmapped one cannot hide the others */
    dp_set(qts, DP_WIN_A + DP_WIN_STRIDE, 0x1000);
    dp_set(qts, DP_WIN_A + DP_WIN_SIZE, 64 << 16 | 1);
    for (unsigned i = 0; i < ARRAY_SIZE(surfaces); i++) {
        dp_set(qts, DP_WIN_A + DP_WIN_ADDR, surfaces[i]);
        for (unsigned k = 0; k < ARRAY_SIZE(rows); k++) {
            dp_set(qts, DP_WIN_A + DP_WIN_ORIGIN, rows[k].page);
            dp_check_pixel(qts, 0, 0, rows[k].rgb);
        }
    }
    qtest_quit(qts);
}

/* the guest picks the tables, the pages, and the surface: whatever lies outside dram draws black */
static void test_display_mmu_bounds(void)
{
    static const uint32_t bad[] = { 0, 0x3f200000, 0x7ffff000, 0xc0000000, 0xfffff000 };
    QTestState *qts = qtest_init(N42_ARGS);

    qtest_writel(qts, BOOT_FB, 0x00aaaaaa);
    qtest_writel(qts, DP_TABLE, BOOT_FB | 1);
    dp_show_window(qts, 0);
    dp_set(qts, DP_WIN_A + DP_WIN_SIZE, 64 << 16 | 1);
    dp_set(qts, DP_WIN_A + DP_WIN_MMU, 1);
    for (unsigned i = 0; i < ARRAY_SIZE(bad); i++) {
        /* a table there, then a page there, then an untranslated surface there */
        dp_set(qts, DP_WIN_A + DP_WIN_TABLE(0), bad[i]);
        dp_check_pixel(qts, 0, 0, 0);
        dp_set(qts, DP_WIN_A + DP_WIN_TABLE(0), DP_TABLE + 0x1000);
        qtest_writel(qts, DP_TABLE + 0x1000, bad[i] | 1);
        dp_check_pixel(qts, 0, 0, 0);
        dp_set(qts, DP_WIN_A + DP_WIN_MMU, 0);
        dp_set(qts, DP_WIN_A + DP_WIN_ADDR, bad[i]);
        dp_check_pixel(qts, 0, 0, 0);
        dp_set(qts, DP_WIN_A + DP_WIN_ADDR, 0);
        dp_set(qts, DP_WIN_A + DP_WIN_MMU, 1);
    }
    /* past the 64 tables, and the last address there is */
    dp_set(qts, DP_WIN_A + DP_WIN_TABLE(0), DP_TABLE);
    dp_check_pixel(qts, 0, 0, 0xaaaaaa);
    dp_set(qts, DP_WIN_A + DP_WIN_STRIDE, 0x20000);
    dp_set(qts, DP_WIN_A + DP_WIN_ORIGIN, 0x800);
    dp_check_pixel(qts, 0, 0, 0);
    dp_set(qts, DP_WIN_A + DP_WIN_ORIGIN, 0);
    dp_check_pixel(qts, 0, 0, 0xaaaaaa);
    dp_set(qts, DP_WIN_A + DP_WIN_ADDR, 0xffffffff);
    dp_check_pixel(qts, 0, 0, 0);
    qtest_quit(qts);
}

/* the driver waits for the pll, the end of a reset, and the lanes in the stop state */
static void test_mipi_status(void)
{
    QTestState *qts = qtest_init(N42_ARGS);

    qtest_writel(qts, DSIM_BASE + DSIM_PLLCTRL, DSIM_PLL_ON);
    g_assert_cmphex(qtest_readl(qts, DSIM_BASE + DSIM_STATUS) & DSIM_READY, ==, DSIM_READY);
    /* the settings beside the link are only stored */
    qtest_writel(qts, DSIM_PHY_BASE + 0x10, 0x12345678);
    g_assert_cmphex(qtest_readl(qts, DSIM_PHY_BASE + 0x10), ==, 0x12345678);
    qtest_quit(qts);
}

static void test_backlight(void)
{
    static const uint32_t go[] = { 0x10, 0x20, 0x40 };
    QTestState *qts = qtest_init(N42_ARGS);

    i2c_set(qts, 0, I2C_TXFIFO, TX_START | BACKLIGHT_ADDR << 1);
    i2c_set(qts, 0, I2C_TXFIFO, 0x10);
    i2c_set(qts, 0, I2C_TXFIFO, TX_START | BACKLIGHT_ADDR << 1 | 1);
    i2c_set(qts, 0, I2C_READ_COUNT, 1 << 8);
    i2c_set(qts, 0, I2C_TXFIFO, 1 | TX_READ | TX_STOP);
    g_assert_cmphex(i2c_reg(qts, 0, I2C_STATUS), ==, STATUS_ENDED | STATUS_RECEIVED);
    g_assert_cmphex(i2c_reg(qts, 0, I2C_RXFIFO), ==, 1);

    /* a level is stored, and the busy bit the driver polls has cleared */
    qtest_writel(qts, DWI_BASE + 0x44, 0xa00007ff);
    g_assert_cmphex(qtest_readl(qts, DWI_BASE + 0x44), ==, 0xa00007ff);
    for (unsigned i = 0; i < ARRAY_SIZE(go); i++) {
        qtest_writel(qts, DWI_BASE + go[i], 0x71);
        g_assert_cmphex(qtest_readl(qts, DWI_BASE + go[i]), ==, 0x70);
    }
    qtest_quit(qts);
}

/* -------------------------------------------------------- touch and buttons */

static void set_pin(QTestState *qts, unsigned pin, bool high)
{
    qtest_writel(qts, GPIO_PIN(pin), high ? PIN_OUTPUT_HIGH : PIN_OUTPUT_LOW);
}

/* one full duplex transfer framed by the chip select, a fifo at a time. rx may be NULL */
static void spi_xfer(QTestState *qts, unsigned port, unsigned cs, const uint8_t *tx, uint8_t *rx, unsigned n)
{
    const uint64_t spi = SPI_BASE(port);

    qtest_writel(qts, spi + SPI_CTRL, SPI_START);
    qtest_writel(qts, spi + SPI_RXLENGTH, n);
    set_pin(qts, cs, false);
    for (unsigned done = 0; done < n;) {
        unsigned chunk = MIN(n - done, SPI_FIFO);

        for (unsigned i = 0; i < chunk; i++) {
            qtest_writel(qts, spi + SPI_TXDATA, tx[done + i]);
        }
        for (unsigned i = 0; i < chunk; i++) {
            uint8_t v = qtest_readl(qts, spi + SPI_RXDATA);

            if (rx) {
                rx[done + i] = v;
            }
        }
        done += chunk;
    }
    set_pin(qts, cs, true);
}

static void touch_xfer(QTestState *qts, const uint8_t *tx, uint8_t *rx, unsigned n)
{
    spi_xfer(qts, TOUCH_SPI, TOUCH_CS, tx, rx, n);
}

static uint16_t touch_sum(const uint8_t *p, unsigned n)
{
    uint16_t sum = 0;

    while (n--) {
        sum += *p++;
    }
    return sum;
}

/* the first word the chip shifts out while the driver probes it: the idle pattern in rom mode only */
static uint16_t touch_probe(QTestState *qts)
{
    uint8_t tx[16] = { 0x1a, 0xa1, 0x18, 0xe1 }, rx[16];

    touch_xfer(qts, tx, rx, sizeof(tx));
    return rx[0] << 8 | rx[1];
}

static void touch_start_firmware(QTestState *qts)
{
    const uint8_t execute[12] = { 0x1d, 0x53, 0x18, 0x00, 0x10, 0x00, 0x00, 0x01 };

    touch_xfer(qts, execute, NULL, sizeof(execute));
}

/* a sixteen byte command of the running firmware */
static void touch_command(QTestState *qts, uint8_t op, uint8_t a, uint8_t b, uint8_t *rx)
{
    uint8_t tx[16] = { op, a, b };
    uint16_t sum = touch_sum(tx, 14);

    tx[14] = sum;
    tx[15] = sum >> 8;
    touch_xfer(qts, tx, rx, sizeof(tx));
}

/* a property the driver reads in two steps */
static void touch_report(QTestState *qts, uint8_t id, uint8_t *data, unsigned n)
{
    uint8_t rx[16];

    touch_command(qts, 0xe6, id, 0, rx);
    touch_command(qts, 0xe6, id, 1, rx);
    g_assert_cmphex(rx[0], ==, 0xe6);
    g_assert_cmphex(rx[14] | rx[15] << 8, ==, touch_sum(rx, 14));
    memcpy(data, rx + 3, n);
}

/* a position on the panel in input layer units, 0 to 0x7fff on each axis */
static void touch_host(QTestState *qts, int x, int y, bool down)
{
    qtest_qmp_assert_success(qts,
        "{'execute': 'input-send-event', 'arguments': {'events': ["
        "{'type': 'abs', 'data': {'axis': 'x', 'value': %d}},"
        "{'type': 'abs', 'data': {'axis': 'y', 'value': %d}},"
        "{'type': 'btn', 'data': {'down': %i, 'button': 'left'}}]}}", x, y, down);
}

typedef struct TouchFrame {
    unsigned fingers;
    unsigned stage;
    int x;
    int y;
    /* bit 1: the tip of a finger that came from an edge */
    unsigned edge;
} TouchFrame;

/* reads the next finger frame, which starts five bytes into its transfer */
static TouchFrame touch_frame(QTestState *qts)
{
    uint8_t len[16], tx[128] = { 0xeb, 1, 1 }, rx[128];
    const uint8_t *f = rx + 5;
    TouchFrame frame = { 0 };
    unsigned n;

    touch_command(qts, 0xeb, 1, 0, len);
    g_assert_cmphex(len[0], ==, 0xea);
    n = len[1] | len[2] << 8;
    g_assert_cmpuint(n, >=, TOUCH_HEADER + 2);
    g_assert_cmpuint(n, <=, sizeof(rx) - 5);
    touch_xfer(qts, tx, rx, n + 5);
    g_assert_cmphex(f[0], ==, 0x44);
    g_assert_cmphex(f[n - 2] | f[n - 1] << 8, ==, touch_sum(f, n - 2));
    frame.fingers = f[0x10];
    if (frame.fingers) {
        g_assert_cmpuint(n, ==, TOUCH_HEADER + TOUCH_FINGER + 2);
        g_assert_cmpuint(f[0x11], ==, TOUCH_FINGER);
        frame.stage = f[TOUCH_HEADER + 1];
        frame.x = (int16_t)(f[TOUCH_HEADER + 4] | f[TOUCH_HEADER + 5] << 8);
        frame.y = (int16_t)(f[TOUCH_HEADER + 6] | f[TOUCH_HEADER + 7] << 8);
        frame.edge = f[TOUCH_HEADER + 0x1c] | f[TOUCH_HEADER + 0x1d] << 8;
    }
    return frame;
}

/* -------------------------------------------------------- audio */

static void codec_write(QTestState *qts, uint16_t reg, uint8_t v)
{
    const uint8_t tx[] = { CODEC_WRITE, reg >> 8, reg & 0x7f, 0, v };

    spi_xfer(qts, CODEC_SPI, CODEC_CS, tx, NULL, sizeof(tx));
}

static void codec_read(QTestState *qts, uint16_t reg, uint8_t *data, unsigned len)
{
    uint8_t tx[16] = { CODEC_READ, reg >> 8, (reg & 0x7f) | 0x80, len - 1 }, rx[16];

    g_assert_cmpuint(len, <=, sizeof(tx) - 4);
    spi_xfer(qts, CODEC_SPI, CODEC_CS, tx, rx, 4 + len);
    memcpy(data, rx + 4, len);
}

static void amp_write(QTestState *qts, uint8_t reg, uint8_t v)
{
    i2c_write(qts, 0, AMP_ADDR, reg, &v, 1);
}

/* the drivers give up without these answers */
static void test_audio_parts(void)
{
    QTestState *qts = qtest_init(N42_ARGS);
    static const uint8_t codec_id[] = { 0x42, 0xa6, 0x50 }, amp_id[] = { 0x35, 0xa1, 0x90 };
    uint8_t v[3];

    codec_read(qts, 1, v, 3);
    g_assert_cmpmem(v, 3, codec_id, 3);
    /* powered down only once it was asked to be */
    codec_read(qts, 0x4b, v, 1);
    g_assert_cmphex(v[0], ==, 0);
    codec_write(qts, 0x06, 0x01);
    codec_read(qts, 0x4b, v, 1);
    g_assert_cmphex(v[0], ==, 0x80);
    /* a register past the first 128, and the last one there is, after which the address starts over */
    codec_write(qts, 0x0253, 0x5a);
    codec_read(qts, 0x0252, v, 2);
    g_assert_cmphex(v[1], ==, 0x5a);
    codec_write(qts, 0xff7f, 0x77);
    codec_read(qts, 0xff7f, v, 1);
    g_assert_cmphex(v[0], ==, 0x77);

    i2c_read(qts, 0, AMP_ADDR, 1, v, 3);
    g_assert_cmpmem(v, 3, amp_id, 3);
    /* the port has nothing in it, and the chip a system id */
    i2c_read(qts, 0, TRISTAR_ADDR, 0x0c, v, 1);
    g_assert_cmphex(v[0], ==, 0x04);
    i2c_read(qts, 0, TRISTAR_ADDR, 0x20, v, 1);
    g_assert_cmphex(v[0], ==, 0x74);
    /* the controller for the wi-fi chip has four ports */
    g_assert_cmphex(qtest_readl(qts, EHCI_BASE + 4) & 0xf, ==, 4);
    qtest_quit(qts);
}

/* the loudest sample that the host got while a port played a steady one */
static int audio_peak(bool speaker, uint8_t volume)
{
    g_autofree char *dir = g_dir_make_tmp("n42-audio-XXXXXX", NULL);
    g_autofree char *path = g_build_filename(dir, "out.wav", NULL);
    g_autofree char *wav = NULL;
    QTestState *qts = qtest_initf(N42_ARGS ",audiodev=a -audiodev wav,id=a,path=%s", path);
    gsize len;
    int peak = 0;

    if (speaker) {
        amp_write(qts, AMP_CLOCK, AMP_CLOCK_MASTER);
        amp_write(qts, AMP_RATE, 0x4b);
        amp_write(qts, AMP_VOLUME, volume);
        qtest_writel(qts, MCA_BASE(0) + MCA_FORMAT, 16);
        qtest_writel(qts, MCA_BASE(0) + MCA_FRAME, MCA_FRAME_STEREO);
        qtest_writel(qts, MCA_BASE(0) + MCA_TX_SLOTS, 3);
    } else {
        codec_write(qts, CODEC_VOLUME, volume);
    }
    for (unsigned i = 0; i < 2000; i++) {
        qtest_writel(qts, speaker ? MCA_BASE(0) + MCA_TXDATA : I2S_BASE(0) + I2S_TXDATA, 0x40004000);
    }
    if (speaker) {
        qtest_writel(qts, MCA_BASE(0) + MCA_TX_CONFIG, 1);
    } else {
        qtest_writel(qts, I2S_BASE(0) + I2S_TXCOM, I2S_RUN);
    }
    for (unsigned i = 0; i < 20; i++) {
        qtest_clock_step(qts, MS_TO_NS(5));
    }
    qtest_quit(qts);
    g_assert_true(g_file_get_contents(path, &wav, &len, NULL));
    for (gsize i = 44; i + 2 <= len; i += 2) {
        peak = MAX(peak, (int16_t)lduw_le_p(wav + i));
    }
    unlink(path);
    rmdir(dir);
    return peak;
}

/* both parts count in half decibels, from what the top of the volume bar writes */
static void test_audio_volume(void)
{
    static const struct {
        bool speaker;
        uint8_t volume;
        int peak;
    } levels[] = {
        { false, 0xee, 16384 }, { false, 0xda, 5181 }, { false, 0x19, 0 }, { false, 0x33, 0 },
        /* louder than the top of the bar has no headroom left */
        { false, 0x18, 16384 },
        { true, 0x08, 16384 }, { true, 0xf4, 5181 }, { true, 0x19, 0 },
    };

    for (unsigned i = 0; i < ARRAY_SIZE(levels); i++) {
        int peak = audio_peak(levels[i].speaker, levels[i].volume);

        g_test_message("volume 0x%02x: %d", levels[i].volume, peak);
        g_assert_cmpint(ABS(peak - levels[i].peak), <=, 2);
    }
}

/* one command of len bytes on a dma channel, between dram and the fifo of an audio port */
static void audio_dma(QTestState *qts, uint64_t fifo, uint32_t settings, uint32_t len)
{
    qtest_writel(qts, AUDIO_ENTRY, AUDIO_ENTRY + 32);
    qtest_writel(qts, AUDIO_ENTRY + 4, 0x103);
    qtest_writel(qts, AUDIO_ENTRY + 8, AUDIO_BUF);
    qtest_writel(qts, AUDIO_ENTRY + 12, len);
    qtest_writel(qts, AUDIO_ENTRY + 36, 0);
    qtest_writel(qts, CDMA_CH(AUDIO_CH) + 0x04, settings);
    qtest_writel(qts, CDMA_CH(AUDIO_CH) + 0x08, fifo);
    qtest_writel(qts, CDMA_CH(AUDIO_CH) + 0x14, AUDIO_ENTRY);
    qtest_writel(qts, CDMA_CH(AUDIO_CH), CDMA_START);
}

static uint32_t audio_dma_done(QTestState *qts)
{
    return qtest_readl(qts, CDMA_CH(AUDIO_CH) + 0x10) - (uint32_t)AUDIO_BUF;
}

/* the speaker's port runs from its clock generator, or at the rate of the amplifier when that makes the clocks */
static void test_audio_speaker_clock(void)
{
    static const unsigned rates[] = { 44100, 24000 };

    for (unsigned i = 0; i < ARRAY_SIZE(rates); i++) {
        QTestState *qts = qtest_init(N42_ARGS);
        bool master = i == 0;
        uint32_t expected = AUDIO_LEAD_BYTES + rates[i] * 4 / 10;

        qtest_writel(qts, MCA_BASE(0) + MCA_FORMAT, 16);
        qtest_writel(qts, MCA_BASE(0) + MCA_TX_SLOTS, 3);
        qtest_writel(qts, MCA_BASE(0) + MCA_FRAME, MCA_FRAME_STEREO | (master ? MCA_FRAME_MASTER : 0));
        if (master) {
            pmgr_write(qts, NCO_MCA0 + 4, 2 * 64 * rates[i]);
            pmgr_write(qts, NCO_MCA0, 0x80000000);
        } else {
            amp_write(qts, AMP_CLOCK, AMP_CLOCK_MASTER);
            amp_write(qts, AMP_RATE, 0x51);
        }
        qtest_writel(qts, MCA_BASE(0) + MCA_TX_CONFIG, 1);
        audio_dma(qts, MCA_BASE(0) + MCA_TXDATA, CDMA_TO_PERIPH, 0x20000);
        qtest_clock_step(qts, MS_TO_NS(100));
        /* two milliseconds either way */
        g_assert_cmpint(ABS((int)audio_dma_done(qts) - (int)expected), <=, (int)rates[i] * 4 / 500);
        qtest_quit(qts);
    }
}

/*
 * ios reads its input where the progress of the transfer says the samples are, so the microphone's port has to follow
 * the clock closely, however the host delivers. the port only records: the speaker is on another one
 */
static void test_audio_record_clock(void)
{
    QTestState *qts = qtest_init(N42_ARGS ",audiodev=a -audiodev none,id=a");

    qtest_memset(qts, AUDIO_BUF, 0xa5, 0x10000);
    audio_dma(qts, I2S_BASE(0) + I2S_RXDATA, 0, 0x10000);
    qtest_clock_step(qts, MS_TO_NS(20));
    g_assert_cmpuint(audio_dma_done(qts), ==, 0);
    qtest_writel(qts, I2S_BASE(0) + I2S_RXCOM, I2S_RUN);
    for (int ms = 1; ms <= 200; ms++) {
        qtest_clock_step(qts, MS_TO_NS(1));
        g_assert_cmpint(ABS((int)audio_dma_done(qts) - ms * 44100 * 4 / 1000), <=, 2 * 44100 * 4 / 1000);
    }
    g_assert_cmphex(qtest_readl(qts, AUDIO_BUF), ==, 0);
    qtest_quit(qts);
}

static void ae2_set(QTestState *qts, uint64_t reg, uint32_t v)
{
    qtest_writel(qts, reg, v);
}

/* each side raises the other's inputs, and sees only its own */
static void test_ae2_doorbells(void)
{
    QTestState *qts = qtest_init(N42_ARGS);

    ae2_set(qts, AE2_HOST_BASE + AE2_RAISE, AE2_DOORBELL);
    g_assert_cmphex(qtest_readl(qts, AE2_CORE_BASE + AE2_STATUS), ==, AE2_DOORBELL);
    g_assert_cmphex(qtest_readl(qts, AE2_HOST_BASE + AE2_STATUS), ==, 0);
    ae2_set(qts, AE2_CORE_BASE + AE2_CLEAR, AE2_DOORBELL);
    g_assert_cmphex(qtest_readl(qts, AE2_CORE_BASE + AE2_STATUS), ==, 0);

    for (unsigned n = 0; n < 2; n++) {
        ae2_set(qts, AE2_CORE_BASE + AE2_RAISE, AE2_DOORBELL);
        g_assert_false(aic_line(qts, AE2_IRQ(n)));
        ae2_set(qts, AE2_HOST_BASE + AE2_ENABLE_SET(n), AE2_DOORBELL);
        g_assert_true(aic_line(qts, AE2_IRQ(n)));
        g_assert_false(aic_line(qts, AE2_IRQ(!n)));
        ae2_set(qts, AE2_HOST_BASE + AE2_CLEAR, AE2_DOORBELL);
        g_assert_false(aic_line(qts, AE2_IRQ(n)));
        ae2_set(qts, AE2_HOST_BASE + AE2_ENABLE_CLR(n), AE2_DOORBELL);
    }
    qtest_quit(qts);
}

static void test_ae2_timer(void)
{
    QTestState *qts = qtest_init(N42_ARGS);

    ae2_set(qts, AE2_TIMER_BASE + 4, 24000);
    ae2_set(qts, AE2_TIMER_BASE, 1);
    qtest_clock_step(qts, MS_TO_NS(1) / 2);
    g_assert_cmpuint(qtest_readl(qts, AE2_TIMER_BASE + 4), ==, 12000);
    g_assert_cmphex(qtest_readl(qts, AE2_CORE_BASE + AE2_STATUS), ==, 0);
    qtest_clock_step(qts, MS_TO_NS(1));
    g_assert_cmpuint(qtest_readl(qts, AE2_TIMER_BASE + 4), ==, 0);
    g_assert_cmphex(qtest_readl(qts, AE2_CORE_BASE + AE2_STATUS), ==, 1);
    ae2_set(qts, AE2_TIMER_BASE, 0);
    g_assert_cmphex(qtest_readl(qts, AE2_CORE_BASE + AE2_STATUS), ==, 0);
    qtest_quit(qts);
}

/* the guest picks where the firmware is; one outside dram is refused */
static void test_ae2_start_stop(void)
{
    static const uint32_t firmware[] = { DRAM_BASE + 0x100000, 0, 0x7fffffff, 0xbff00001, 0xffffffff };
    QTestState *qts = qtest_init(N42_ARGS);

    qtest_writel(qts, AE2_SRAM_BASE + AE2_SRAM_SIZE - 4, 0x12345678);
    g_assert_cmphex(qtest_readl(qts, AE2_SRAM_BASE + AE2_SRAM_SIZE - 4), ==, 0x12345678);
    for (unsigned i = 0; i < ARRAY_SIZE(firmware); i++) {
        ae2_set(qts, AE2_MCS_BASE + 8, firmware[i]);
        ae2_set(qts, AE2_MCS_BASE + 4, 1);
        g_assert_cmphex(qtest_readl(qts, AE2_MCS_BASE + 4), ==, 1);
        ae2_set(qts, AE2_MCS_BASE + 4, 0);
    }
    ae2_set(qts, AE2_MCS_BASE + 4, 1);
    ae2_set(qts, AE2_HOST_BASE + AE2_RAISE, AE2_DOORBELL);
    qtest_system_reset(qts);
    g_assert_cmphex(qtest_readl(qts, AE2_MCS_BASE + 4), ==, 0);
    g_assert_cmphex(qtest_readl(qts, AE2_CORE_BASE + AE2_STATUS), ==, 0);
    qtest_quit(qts);
}

/* -------------------------------------------------------- touch */

/* the rom mode chip answers the probe and takes a firmware larger than its buffer without harm */
static void test_touch_download(void)
{
    QTestState *qts = qtest_init(N42_ARGS);
    g_autofree uint8_t *blob = g_malloc0(TOUCH_CMD_MAX + 64);
    const uint8_t packet[40] = { 0x18, 0xe1, 0x30, 0x01, 0x00, 0x04 };

    g_assert_cmphex(touch_probe(qts), ==, TOUCH_IDLE);
    touch_xfer(qts, packet, NULL, sizeof(packet));
    g_assert_cmphex(touch_probe(qts), ==, TOUCH_DATA_OK);
    memcpy(blob, packet, 6);
    touch_xfer(qts, blob, NULL, TOUCH_CMD_MAX + 64);
    g_assert_cmphex(touch_probe(qts), ==, TOUCH_DATA_OK);
    g_assert_cmphex(touch_probe(qts), ==, TOUCH_IDLE);
    qtest_quit(qts);
}

/* what user space builds its picture of the sensor from: 20 by 10 cells over 50 by 89 mm */
static void test_touch_properties(void)
{
    QTestState *qts = qtest_init(N42_ARGS);
    uint8_t d[8];

    touch_start_firmware(qts);
    touch_report(qts, 0xd1, d, 1);
    g_assert_cmphex(d[0], ==, TOUCH_FAMILY);
    touch_report(qts, 0xd3, d, 5);
    g_assert_cmpuint(d[1], ==, 20);
    g_assert_cmpuint(d[2], ==, 10);
    g_assert_cmphex(d[3] | d[4] << 8, ==, 0x0264);
    touch_report(qts, 0xd9, d, 8);
    g_assert_cmpuint(ldl_le_p(d), ==, 5000);
    g_assert_cmpuint(ldl_le_p(d + 4), ==, 8900);
    qtest_quit(qts);
}

/* a finger is announced on pin 201 and lands on the bounds user space works out for this sensor */
static void test_touch_frames(void)
{
    QTestState *qts = qtest_init(N42_ARGS);
    static const struct {
        int host_x, host_y, x, y;
    } points[] = {
        { 0x4000, 0x4000, 2247, 4223 },
        /* y runs upwards on the sensor */
        { 0, 0, -81, 8518 },
        { 0x7fff, 0, 4575, 8518 },
        { 0, 0x7fff, -81, -72 },
        { 0x7fff, 0x7fff, 4575, -72 },
    };
    const unsigned group = TOUCH_IRQ / 32;
    const uint32_t bit = 1u << (TOUCH_IRQ % 32);

    qtest_writel(qts, GPIO_PIN(TOUCH_IRQ), PIN_EDGE_IRQ);
    qtest_writel(qts, GPIO_UNMASK(group), bit);
    touch_start_firmware(qts);
    qtest_writel(qts, GPIO_STATUS(group), bit);
    g_assert_false(aic_line(qts, GPIO_IRQ));

    for (unsigned i = 0; i < ARRAY_SIZE(points); i++) {
        TouchFrame f;

        touch_host(qts, points[i].host_x, points[i].host_y, true);
        g_assert_true(aic_line(qts, GPIO_IRQ));
        g_assert_cmphex(qtest_readl(qts, GPIO_STATUS(group)), ==, bit);
        f = touch_frame(qts);
        g_assert_cmpuint(f.fingers, ==, 1);
        g_assert_cmpuint(f.stage, ==, 3);
        g_assert_cmpint(ABS(f.x - points[i].x), <=, 1);
        g_assert_cmpint(ABS(f.y - points[i].y), <=, 1);

        /* the lift is a last frame with the finger and one without */
        touch_host(qts, points[i].host_x, points[i].host_y, false);
        g_assert_cmpuint(touch_frame(qts).stage, ==, 5);
        g_assert_cmpuint(touch_frame(qts).fingers, ==, 0);
        qtest_writel(qts, GPIO_STATUS(group), bit);
        g_assert_false(aic_line(qts, GPIO_IRQ));
    }
    qtest_quit(qts);
}

/* control center and the swipe back need the mark of a touch that began at an edge, for as long as it lasts */
static void test_touch_edge(void)
{
    QTestState *qts = qtest_init(N42_ARGS);
    static const struct {
        int x, y;
        unsigned edge;
    } starts[] = {
        { 0x4000, 0x4000, 0 },
        { 0x4000, 0x7fff, 2 }, { 0x4000, 0, 2 }, { 0, 0x4000, 2 }, { 0x7fff, 0x4000, 2 },
        /* 2.5 mm and 2.7 mm from the bottom of 89 mm, then from the left of 50 mm */
        { 0x4000, 0x7fff * 865 / 890, 2 }, { 0x4000, 0x7fff * 863 / 890, 0 },
        { 0x7fff * 25 / 500, 0x4000, 2 }, { 0x7fff * 27 / 500, 0x4000, 0 },
    };

    touch_start_firmware(qts);
    for (unsigned i = 0; i < ARRAY_SIZE(starts); i++) {
        /* the finger ends up on the other side of the limit */
        int end = starts[i].edge ? 0x4000 : 0x7fff;
        TouchFrame f;

        touch_host(qts, starts[i].x, starts[i].y, true);
        f = touch_frame(qts);
        g_assert_cmpuint(f.stage, ==, 3);
        g_assert_cmpuint(f.edge, ==, starts[i].edge);
        touch_host(qts, end, end, true);
        f = touch_frame(qts);
        g_assert_cmpuint(f.stage, ==, 4);
        g_assert_cmpuint(f.edge, ==, starts[i].edge);
        touch_host(qts, end, end, false);
        f = touch_frame(qts);
        g_assert_cmpuint(f.stage, ==, 5);
        g_assert_cmpuint(f.edge, ==, starts[i].edge);
        g_assert_cmpuint(touch_frame(qts).fingers, ==, 0);
    }
    qtest_quit(qts);
}

/* pin 231 takes the chip back to its rom, with no finger left over */
static void test_touch_reset(void)
{
    QTestState *qts = qtest_init(N42_ARGS);

    touch_start_firmware(qts);
    touch_host(qts, 0x4000, 0x4000, true);
    g_assert_cmphex(touch_probe(qts), !=, TOUCH_IDLE);
    set_pin(qts, TOUCH_RESET, false);
    set_pin(qts, TOUCH_RESET, true);
    g_assert_cmphex(touch_probe(qts), ==, TOUCH_IDLE);
    g_assert_cmphex(touch_probe(qts), ==, TOUCH_IDLE);
    qtest_quit(qts);
}

/* pins 0 to 4 interrupt on both edges. they are low while pressed, and the ringer switch is low at silent */
static void test_buttons(void)
{
    QTestState *qts = qtest_init(N42_ARGS);

    /* the power button is held for a moment at the start */
    qtest_clock_step(qts, MS_TO_NS(4000));
    for (unsigned n = 0; n < BUTTONS; n++) {
        const uint32_t bit = 1u << n;

        g_assert_cmphex(qtest_readl(qts, GPIO_PIN(n)) & 1, ==, 1);
        qtest_writel(qts, GPIO_PIN(n), PIN_EDGE_IRQ);
        qtest_writel(qts, GPIO_STATUS(0), bit);
        qtest_writel(qts, GPIO_UNMASK(0), bit);
        g_assert_false(aic_line(qts, GPIO_IRQ));
        for (int pressed = 1; pressed >= 0; pressed--) {
            qtest_set_irq_in(qts, "/machine/soc/gpio", "button", n, pressed);
            g_assert_cmphex(qtest_readl(qts, GPIO_PIN(n)) & 1, ==, !pressed);
            g_assert_cmphex(qtest_readl(qts, GPIO_STATUS(0)), ==, bit);
            g_assert_true(aic_line(qts, GPIO_IRQ));
            qtest_writel(qts, GPIO_STATUS(0), bit);
            g_assert_false(aic_line(qts, GPIO_IRQ));
        }
    }
    qtest_quit(qts);
}

/* a click on a drawn button presses it, and one on the drawn screen touches the panel there */
static void test_frame_clicks(void)
{
    static const char layout[] =
        "{\"size\": [800, 1300], \"screen\": [80, 100], \"background\": \"#102030\",\n"
        " \"buttons\": {\"home\": [350, 1240, 100, 50], \"volume-up\": [0, 200, 30, 60]}}\n";
    g_autofree char *dir = g_dir_make_tmp("n42-frame-XXXXXX", NULL);
    g_autofree char *path = g_build_filename(dir, "skin.json", NULL);
    QTestState *qts;
    TouchFrame f;

    g_assert_true(g_file_set_contents(path, layout, -1, NULL));
    qts = qtest_initf(N42_ARGS ",skin=%s", path);
    touch_start_firmware(qts);

    touch_host(qts, 400 * 0x7fff / 800, 1265 * 0x7fff / 1300, true);
    g_assert_cmphex(qtest_readl(qts, GPIO_PIN(0)) & 1, ==, 0);
    touch_host(qts, 400 * 0x7fff / 800, 1265 * 0x7fff / 1300, false);
    touch_host(qts, 15 * 0x7fff / 800, 230 * 0x7fff / 1300, true);
    g_assert_cmphex(qtest_readl(qts, GPIO_PIN(2)) & 1, ==, 0);
    touch_host(qts, 15 * 0x7fff / 800, 230 * 0x7fff / 1300, false);

    /* the middle of the drawn screen, within a pixel */
    touch_host(qts, 400 * 0x7fff / 800, 668 * 0x7fff / 1300, true);
    f = touch_frame(qts);
    g_assert_cmpuint(f.fingers, ==, 1);
    g_assert_cmpint(ABS(f.x - 2247), <=, 15);
    g_assert_cmpint(ABS(f.y - 4223), <=, 15);
    qtest_quit(qts);
    unlink(path);
    rmdir(dir);
}

/* the remote opens a port, so it must not start without a code to guard it */
static void test_remote_needs_a_code(void)
{
    const char *argv[] = {
        qtest_qemu_binary(NULL), "-M", "fourscore-n42,remote-port=1", "-display", "none", "-nodefaults",
        "-S", "-accel", "qtest", "-qtest", "null", NULL,
    };
    g_autofree char *err = NULL;
    GError *gerr = NULL;
    int status;

    g_spawn_sync(NULL, (char **)argv, NULL, G_SPAWN_STDOUT_TO_DEV_NULL, NULL, NULL, NULL, &err, &status, &gerr);
    g_assert_no_error(gerr);
    g_assert_true(WIFEXITED(status) && WEXITSTATUS(status) != 0);
    g_assert_nonnull(strstr(err, "remote-token-file"));
}

/* the driver waits for the panel to take new timings over, or the screen stays off after a lock */
static void test_display_update_completes(void)
{
    QTestState *qts = qtest_init(N42_ARGS);

    clcd_set(qts, CLCD_UPDATE, CLCD_UPDATE_GO | 0x5);
    g_assert_cmphex(clcd_reg(qts, CLCD_UPDATE), ==, 0x5);
    qtest_quit(qts);
}

/* -------------------------------------------------- video plane, decoder, and scalers */

#define DP_LAYER_VIDEO      (1u << 10)
#define DP_VID_OFFSET(n)    (0x3020 + 4 * (n))
#define DP_VID_MATRIX       0x302c
#define DP_VID_CTRL         0x3070
#define DP_VID_LUMA         0x307c
#define DP_VID_CHROMA       0x3080
#define DP_VID_LUMA_PITCH   0x3088
#define DP_VID_CHROMA_PITCH 0x308c
#define DP_VID_SRC_SIZE     0x3094
#define DP_VID_DST_SIZE     0x309c
#define DP_VID_DST_CORNER   0x30a0
#define DP_VID_LUMA_MMU     0x3d58
#define DP_VID_CHROMA_MMU   0x3d5c
#define DP_VID_LUMA_TABLE   0x3d70
#define DP_VID_CHROMA_TABLE 0x3df0
#define VIDEO_LUMA          0x88000000u
#define VIDEO_CHROMA        0x88001000u

/* a 2x2 picture through the plane's own page tables, whose first entry is the page the surface address lies in */
static void test_display_video_plane(void)
{
    /* the bt.601 video range matrix the driver loads, rows r, g, b by columns y, cb, cr in 4.12 */
    static const uint32_t matrix[9] = { 0x12a1, 0, 0x1989, 0x12a1, 0xf9bc, 0xf2fe, 0x12a1, 0x2046, 0 };
    static const uint8_t row0[] = { 235, 16 }, row1[] = { 126, 126 }, chroma[] = { 128, 128 };
    static const uint32_t surfaces[] = { 0x00412000, 0 };
    QTestState *qts = qtest_init(N42_ARGS);

    qtest_memwrite(qts, VIDEO_LUMA + 0x80, row0, sizeof(row0));
    qtest_memwrite(qts, VIDEO_LUMA + 0xc0, row1, sizeof(row1));
    qtest_memwrite(qts, VIDEO_CHROMA, chroma, sizeof(chroma));
    qtest_writel(qts, DP_TABLE, VIDEO_LUMA | 1);
    qtest_writel(qts, DP_TABLE + 0x1000, VIDEO_CHROMA | 1);
    dp_set(qts, DP_VID_LUMA_TABLE, DP_TABLE | 1);
    dp_set(qts, DP_VID_CHROMA_TABLE, (DP_TABLE + 0x1000) | 1);
    dp_set(qts, DP_VID_LUMA_MMU, 1);
    dp_set(qts, DP_VID_CHROMA_MMU, 1);
    for (unsigned i = 0; i < 9; i++) {
        dp_set(qts, DP_VID_MATRIX + 4 * i, matrix[i]);
    }
    /* quarters: 16 off luma, 128 off cb and cr */
    dp_set(qts, DP_VID_OFFSET(0), 0xffffffc0);
    dp_set(qts, DP_VID_OFFSET(1), 0xfffffe00);
    dp_set(qts, DP_VID_OFFSET(2), 0xfffffe00);
    dp_set(qts, DP_VID_LUMA_PITCH, 0x40);
    dp_set(qts, DP_VID_CHROMA_PITCH, 0x40);
    dp_set(qts, DP_VID_SRC_SIZE, 2 << 16 | 2);
    dp_set(qts, DP_VID_DST_SIZE, 2 << 16 | 2);
    dp_set(qts, DP_VID_DST_CORNER, 1 << 16 | 1);
    dp_set(qts, DP_VID_CTRL, 0x101);
    /* a surface at device address 0 is as good as any other: landscape video has one */
    for (unsigned i = 0; i < ARRAY_SIZE(surfaces); i++) {
        dp_set(qts, DP_VID_LUMA, surfaces[i] + 0x80);
        dp_set(qts, DP_VID_CHROMA, 0x00800000);
        dp_set(qts, DP_LAYER_ENABLE, 0);
        dp_check_pixel(qts, 1, 1, 0);
        dp_set(qts, DP_LAYER_ENABLE, DP_LAYER_VIDEO);
        dp_check_pixel(qts, 1, 1, 0xffffff);
        dp_check_pixel(qts, 2, 1, 0);
        dp_check_pixel(qts, 1, 2, 0x808080);
        dp_check_pixel(qts, 2, 2, 0x808080);
        dp_check_pixel(qts, 3, 1, 0);
    }
    /* pages without an entry, and addresses past the last table, leave the panel black */
    qtest_writel(qts, DP_TABLE, 0);
    dp_set(qts, DP_VID_CTRL, 0x101);
    dp_check_pixel(qts, 1, 1, 0);
    qtest_writel(qts, DP_TABLE, VIDEO_LUMA | 1);
    dp_set(qts, DP_VID_LUMA_PITCH, 0xffffffc0);
    dp_set(qts, DP_VID_SRC_SIZE, 0xffffffff);
    dp_set(qts, DP_VID_DST_SIZE, 0xffffffff);
    dp_set(qts, DP_VID_DST_CORNER, 0xffffffff);
    dp_check_pixel(qts, 1, 1, 0);
    qtest_quit(qts);
}

#define VXD_BASE            0x38100000ULL
#define VXD_IRQ             50
#define VXD_MTX_ENABLE      0x000
#define VXD_MTX_KICK        0x080
#define VXD_MTX_SOFT_RESET  0x200
#define VXD_CONTROL         0x600
#define VXD_INT_CLEAR       0x60c
#define VXD_INT_ENABLE      0x610
#define VXD_MMU_DIR_BASE    0x694
#define VXD_INT_MTX         (1u << 14)
#define VXD_COMMS           0x2000
#define VXD_FW_SIGNATURE    0x2fe0
#define VXD_TO_HOST_DESC    0x2fe4
#define VXD_TO_HOST_RD      0x2fe8
#define VXD_TO_HOST_WR      0x2fec
#define VXD_TO_FW_DESC      0x2ff0
#define VXD_TO_FW_RD        0x2ff4
#define VXD_TO_FW_WR        0x2ffc
#define VXD_PD              0x88100000u
#define VXD_PT              0x88101000u
/* device space from here on is VXD_PHYS */
#define VXD_DEV             0x00100000u
#define VXD_PHYS            0x88110000u
#define VXD_PAGES           16
#define VXD_STREAM          (VXD_DEV + 0x0000)
#define VXD_UNIT            (VXD_DEV + 0x1000)
#define VXD_LUMA            (VXD_DEV + 0x4000)
#define VXD_CHROMA          (VXD_DEV + 0x5000)
/* the driver's object and its parameter sets, by kernel address: one to one while the mmu is off */
#define VXD_OBJECT          0x88120000u
#define VXD_SPS             0x88121000u
#define VXD_PPS             0x88122000u
#define VXD_OPMODE          0x10211000u
#define VXD_MSG_SETUP       0x80u
#define VXD_MSG_RENDER      0x81u
#define VXD_LAST            0x4000u

static uint32_t vxd_rd(QTestState *qts, uint32_t reg)
{
    return qtest_readl(qts, VXD_BASE + reg);
}

static void vxd_wr(QTestState *qts, uint32_t reg, uint32_t v)
{
    qtest_writel(qts, VXD_BASE + reg, v);
}

static uint64_t soc_counter(QTestState *qts, const char *child, const char *name)
{
    g_autofree char *path = g_strdup_printf("/machine/soc/%s", child);
    QDict *rsp = qtest_qmp(qts, "{ 'execute': 'qom-get', 'arguments': { 'path': %s, 'property': %s } }", path, name);
    uint64_t v;

    g_assert(qdict_haskey(rsp, "return"));
    v = qdict_get_int(rsp, "return");
    qobject_unref(rsp);
    return v;
}

static QTestState *vxd_start(void)
{
    QTestState *qts = qtest_init(N42_ARGS);

    qtest_writel(qts, VXD_PD + (VXD_DEV >> 22) * 4, VXD_PT | 1);
    for (unsigned n = 0; n < VXD_PAGES; n++) {
        qtest_writel(qts, VXD_PT + (((VXD_DEV >> 12) + n) & 0x3ff) * 4, (VXD_PHYS + n * 0x1000) | 1);
    }
    vxd_wr(qts, VXD_CONTROL, 0x11110100);
    vxd_wr(qts, VXD_CONTROL, 0);
    vxd_wr(qts, VXD_INT_CLEAR, 0xffffffff);
    vxd_wr(qts, VXD_MTX_SOFT_RESET, 1);
    for (uint32_t r = VXD_FW_SIGNATURE; r <= VXD_TO_FW_WR; r += 4) {
        vxd_wr(qts, r, 0);
    }
    vxd_wr(qts, VXD_MMU_DIR_BASE, VXD_PD);
    g_assert_cmphex(vxd_rd(qts, VXD_FW_SIGNATURE), ==, 0);
    vxd_wr(qts, VXD_MTX_ENABLE, 1);
    g_assert_cmphex(vxd_rd(qts, VXD_FW_SIGNATURE), ==, 0xa5a5a5a5);
    vxd_wr(qts, VXD_INT_ENABLE, VXD_INT_MTX);
    return qts;
}

/* writes a five word message without a kick */
static void vxd_send(QTestState *qts, const uint32_t msg[5])
{
    uint32_t desc = vxd_rd(qts, VXD_TO_FW_DESC), wr = vxd_rd(qts, VXD_TO_FW_WR);

    for (unsigned i = 0; i < 5; i++) {
        vxd_wr(qts, VXD_COMMS + (desc >> 16) + wr * 4, msg[i]);
        wr = (wr + 1) % (desc & 0xffff);
    }
    vxd_wr(qts, VXD_TO_FW_WR, wr);
}

static void vxd_send_render(QTestState *qts, uint32_t fence, uint32_t words, uint32_t object)
{
    uint32_t msg[5] = {
        0x14 | VXD_MSG_RENDER << 8 | fence << 16, VXD_LAST | words << 16, VXD_STREAM, object, VXD_OPMODE,
    };

    vxd_send(qts, msg);
}

/* waits for the next reply, one word with the fence in its high half */
static uint32_t vxd_receive(QTestState *qts)
{
    uint32_t desc = vxd_rd(qts, VXD_TO_HOST_DESC), rd = vxd_rd(qts, VXD_TO_HOST_RD), v;

    for (int i = 0; i < 5000 && rd == vxd_rd(qts, VXD_TO_HOST_WR); i++) {
        g_usleep(1000);
    }
    g_assert_cmpuint(rd, !=, vxd_rd(qts, VXD_TO_HOST_WR));
    v = vxd_rd(qts, VXD_COMMS + (desc >> 16) + rd * 4);
    vxd_wr(qts, VXD_TO_HOST_RD, (rd + 1) % (desc & 0xffff));
    return v;
}

/* the picture setup, the row stride, and one slice, as the driver writes them */
static uint32_t vxd_write_stream(QTestState *qts, uint32_t slice, uint32_t size)
{
    const uint32_t w[] = {
        0x90000000, 0x000a0008, VXD_STREAM, 0x50051000, 15 << 12 | 15, 15 << 12 | 15, VXD_OPMODE, VXD_LUMA, VXD_CHROMA,
        0x5002103c, 0, 64, 0xb0000001, 8, size, 0xa0000000 | size, slice, 0x60000000,
    };

    for (unsigned i = 0; i < ARRAY_SIZE(w); i++) {
        qtest_writel(qts, VXD_PHYS + 4 * i, w[i]);
    }
    return ARRAY_SIZE(w);
}

/*
 * one 16x16 picture whose samples are in the stream as they are (i_pcm): the slice header, the macroblock type, then
 * 256 luma, 64 cb, and 64 cr bytes. returns the length of the unit
 */
static uint32_t vxd_write_picture(QTestState *qts)
{
    static const uint8_t head[] = { 0x65, 0x88, 0x84, 0x86, 0x80 };
    uint8_t unit[4 + sizeof(head) + 384 + 1];
    uint32_t len = sizeof(unit) - 4;

    stl_be_p(unit, len);
    memcpy(unit + 4, head, sizeof(head));
    for (unsigned i = 0; i < 256; i++) {
        unit[4 + sizeof(head) + i] = 16 + i % 200;
    }
    memset(unit + 4 + sizeof(head) + 256, 90, 64);
    memset(unit + 4 + sizeof(head) + 320, 160, 64);
    unit[sizeof(unit) - 1] = 0x80;
    qtest_memwrite(qts, VXD_PHYS + (VXD_UNIT - VXD_DEV), unit, sizeof(unit));

    /* baseline, picture order count type 2, 1x1 macroblocks, frames only */
    qtest_writel(qts, VXD_SPS + 0x000, 1);
    qtest_writel(qts, VXD_SPS + 0x004, 66);
    qtest_writel(qts, VXD_SPS + 0x01c, 10);
    qtest_writel(qts, VXD_SPS + 0x130, 2);
    qtest_writel(qts, VXD_SPS + 0x548, 1);
    qtest_writel(qts, VXD_SPS + 0x558, 1);
    qtest_writel(qts, VXD_SPS + 0x560, 1);
    qtest_writel(qts, VXD_OBJECT + 0x184, VXD_SPS);
    qtest_writel(qts, VXD_OBJECT + 0x188, VXD_PPS);
    return len;
}

static void test_vxd_messages(void)
{
    const uint32_t setup[5] = { 0x14 | VXD_MSG_SETUP << 8, 0x1000, 0x101000, 0x100, 0x100 << 16 };
    QTestState *qts = vxd_start();

    /* the setup message has no reply */
    vxd_send(qts, setup);
    vxd_wr(qts, VXD_MTX_KICK, 1);
    g_assert_cmpuint(vxd_rd(qts, VXD_TO_FW_RD), ==, 5);
    g_assert_cmpuint(vxd_rd(qts, VXD_TO_HOST_WR), ==, 0);
    g_assert_false(aic_line(qts, VXD_IRQ));
    /* every render has one, even without a stream to decode */
    vxd_send_render(qts, 0x1234, 0, 0);
    vxd_wr(qts, VXD_MTX_KICK, 1);
    g_assert_cmphex(vxd_receive(qts), ==, 0x1234c004);
    g_assert_true(aic_line(qts, VXD_IRQ));
    vxd_wr(qts, VXD_INT_CLEAR, VXD_INT_MTX);
    g_assert_false(aic_line(qts, VXD_IRQ));
    g_assert_cmpuint(soc_counter(qts, "vxd", "renders"), ==, 1);
    qtest_quit(qts);
}

/* decoding runs beside the guest: a picture is in memory before its reply, and no reply passes an earlier one */
static void test_vxd_picture(void)
{
    QTestState *qts = vxd_start();
    uint32_t len = vxd_write_picture(qts), words = vxd_write_stream(qts, VXD_UNIT + 4 + 2, len - 2);

    vxd_send_render(qts, 1, words, VXD_OBJECT);
    vxd_send_render(qts, 2, 0, 0);
    vxd_send_render(qts, 3, 0, 0);
    vxd_wr(qts, VXD_MTX_KICK, 1);
    g_assert_cmphex(vxd_receive(qts), ==, 0x0001c004);
    if (!soc_counter(qts, "vxd", "pictures") && !soc_counter(qts, "vxd", "decode-errors")) {
        g_test_skip("built without libavcodec");
        qtest_quit(qts);
        return;
    }
    for (unsigned y = 0; y < 16; y++) {
        for (unsigned x = 0; x < 16; x += 5) {
            g_assert_cmpuint(qtest_readb(qts, VXD_PHYS + 0x4000 + y * 64 + x), ==, 16 + (y * 16 + x) % 200);
        }
        /* nothing past the picture's own columns */
        g_assert_cmpuint(qtest_readb(qts, VXD_PHYS + 0x4000 + y * 64 + 16), ==, 0);
    }
    g_assert_cmphex(qtest_readl(qts, VXD_PHYS + 0x5000), ==, 0xa05aa05a);
    g_assert_cmphex(qtest_readl(qts, VXD_PHYS + 0x5000 + 7 * 64 + 12), ==, 0xa05aa05a);
    g_assert_cmphex(qtest_readl(qts, VXD_PHYS + 0x5000 + 8 * 64), ==, 0);
    g_assert_cmphex(vxd_receive(qts), ==, 0x0002c004);
    g_assert_cmphex(vxd_receive(qts), ==, 0x0003c004);
    g_assert_cmpuint(soc_counter(qts, "vxd", "pictures"), ==, 1);
    g_assert_cmpuint(soc_counter(qts, "vxd", "decode-errors"), ==, 0);
    qtest_quit(qts);
}

/* a reset with work in flight: the core comes back with empty rings and still decodes */
static void test_vxd_reset(void)
{
    QTestState *qts = vxd_start();
    uint32_t len = vxd_write_picture(qts), words = vxd_write_stream(qts, VXD_UNIT + 4, len);

    for (uint32_t i = 0; i < 20; i++) {
        vxd_send_render(qts, i, words, VXD_OBJECT);
    }
    vxd_wr(qts, VXD_MTX_KICK, 1);
    vxd_wr(qts, VXD_CONTROL, 0x11110100);
    g_assert_false(aic_line(qts, VXD_IRQ));
    vxd_wr(qts, VXD_CONTROL, 0);
    for (uint32_t r = VXD_FW_SIGNATURE; r <= VXD_TO_FW_WR; r += 4) {
        vxd_wr(qts, r, 0);
    }
    vxd_wr(qts, VXD_MTX_ENABLE, 1);
    vxd_wr(qts, VXD_INT_ENABLE, VXD_INT_MTX);
    vxd_send_render(qts, 0x77, words, VXD_OBJECT);
    vxd_wr(qts, VXD_MTX_KICK, 1);
    g_assert_cmphex(vxd_receive(qts), ==, 0x0077c004);
    g_assert_cmpuint(vxd_rd(qts, VXD_TO_HOST_RD), ==, vxd_rd(qts, VXD_TO_HOST_WR));
    qtest_quit(qts);
}

/* whatever the stream, the tables, and the parameter sets say, every render is answered */
static void test_vxd_bad_input(void)
{
    static const uint32_t values[] = { 0, 1, 0xffffffff, 0x7fffffff, 0x80000000, 0xa0ffffff, 0x50051000, 0xb0000001 };
    QTestState *qts = vxd_start();
    uint32_t len = vxd_write_picture(qts), words = vxd_write_stream(qts, VXD_UNIT + 4, len), fence = 1;

    for (uint32_t at = 0; at < words; at++) {
        for (unsigned k = 0; k < ARRAY_SIZE(values); k++) {
            qtest_writel(qts, VXD_PHYS + at * 4, values[k]);
            vxd_send_render(qts, fence, k % 2 ? words : 0xffff, VXD_OBJECT);
            vxd_wr(qts, VXD_MTX_KICK, 1);
            g_assert_cmphex(vxd_receive(qts), ==, fence++ << 16 | 0xc004);
        }
        vxd_write_stream(qts, VXD_UNIT + 4, len);
    }
    for (uint32_t at = 0; at < 0x968; at += 4) {
        uint32_t good = qtest_readl(qts, VXD_SPS + at);

        qtest_writel(qts, VXD_SPS + at, at % 8 ? 0x1ff : 0xffffffff);
        vxd_send_render(qts, fence, words, VXD_OBJECT);
        vxd_wr(qts, VXD_MTX_KICK, 1);
        g_assert_cmphex(vxd_receive(qts), ==, fence++ << 16 | 0xc004);
        qtest_writel(qts, VXD_SPS + at, good);
    }
    for (uint32_t i = 0; i < 300; i++) {
        uint32_t at = 4 + g_test_rand_int_range(0, len);

        /* damage in the coded picture itself */
        qtest_writeb(qts, VXD_PHYS + 0x1000 + at, g_test_rand_int_range(0, 256));
        vxd_send_render(qts, fence, words, VXD_OBJECT);
        vxd_wr(qts, VXD_MTX_KICK, 1);
        g_assert_cmphex(vxd_receive(qts), ==, fence++ << 16 | 0xc004);
    }
    /* objects, sets, and tables that lie nowhere, or on a device */
    vxd_send_render(qts, 7, words, 0xfffffffc);
    qtest_writel(qts, VXD_PT + ((VXD_LUMA >> 12) & 0x3ff) * 4, (uint32_t)VXD_BASE | 1);
    vxd_write_picture(qts);
    vxd_send_render(qts, 8, words, VXD_OBJECT);
    vxd_wr(qts, VXD_MTX_KICK, 1);
    g_assert_cmphex(vxd_receive(qts), ==, 0x0007c004);
    g_assert_cmphex(vxd_receive(qts), ==, 0x0008c004);
    vxd_wr(qts, VXD_MMU_DIR_BASE, 0xfffff000);
    vxd_send_render(qts, 9, words, VXD_OBJECT);
    vxd_wr(qts, VXD_MTX_KICK, 1);
    g_assert_cmphex(vxd_receive(qts), ==, 0x0009c004);
    /* a write index outside the ring */
    vxd_wr(qts, VXD_TO_FW_WR, 0xffffffff);
    vxd_wr(qts, VXD_MTX_KICK, 1);
    g_assert_cmphex(vxd_rd(qts, VXD_FW_SIGNATURE), ==, 0xa5a5a5a5);
    qtest_quit(qts);
}

#define SCALER_BASE(n)      (0x38300000ULL + (n) * 0x100000)
#define SCALER_IRQ(n)       (9 + (n))
#define SCALER_CONTROL      0x04
#define SCALER_ENABLE       0x08
#define SCALER_INT_STATUS   0x0c
#define SCALER_SRC_FORMAT   0x10
#define SCALER_SRC_PLANE(n) (0x14 + 4 * (n))
#define SCALER_SRC_PITCH    0x1c
#define SCALER_SRC_OFFSET   0x20
#define SCALER_SRC_SIZE     0x24
#define SCALER_DST_FORMAT   0x30
#define SCALER_DST_PLANE(n) (0x34 + 4 * (n))
#define SCALER_DST_PITCH    0x3c
#define SCALER_DST_SIZE     0x40
#define SCALER_TRANSFORM    0x58
#define SCALER_MATRIX       0x220
#define SCALER_VERSION      0x260
#define SCALER_FORMAT_BGRA  6
#define SCALER_DST_VIDEO    (1u << 9)
#define SCALER_SRC_VIDEO    (1u << 10)
#define DART_NRT_BASE       0x38b00000ULL
#define DART_CMD            0x00
#define DART_CMD_DATA       0x08
#define DART_ENABLE         0x0c
#define SCALER_SRC          0x88200000u
#define SCALER_DST          0x88210000u

static void scaler_set(QTestState *qts, unsigned n, uint32_t reg, uint32_t v)
{
    qtest_writel(qts, SCALER_BASE(n) + reg, v);
}

/* runs the programmed job of scaler n, its jobs counter reaching jobs */
static void scaler_go(QTestState *qts, unsigned n, uint32_t control, uint32_t jobs)
{
    g_autofree char *name = g_strdup_printf("scaler%u", n);

    scaler_set(qts, n, SCALER_INT_STATUS, 1);
    scaler_set(qts, n, SCALER_CONTROL, control | 1);
    for (int i = 0; i < 5000 && soc_counter(qts, name, "jobs") < jobs; i++) {
        g_usleep(1000);
    }
    g_assert_cmpuint(soc_counter(qts, name, "jobs"), ==, jobs);
    g_assert_true(aic_line(qts, SCALER_IRQ(n)));
}

/* a 4x2 picture: luma 10 to 80, two pairs of chroma */
static void scaler_program(QTestState *qts, unsigned n, uint32_t src, uint32_t dst, uint32_t dst_w, uint32_t dst_h)
{
    static const uint8_t row0[] = { 10, 20, 30, 40 }, row1[] = { 50, 60, 70, 80 }, chroma[] = { 100, 200, 120, 220 };

    qtest_memwrite(qts, SCALER_SRC, row0, sizeof(row0));
    qtest_memwrite(qts, SCALER_SRC + 0x40, row1, sizeof(row1));
    qtest_memwrite(qts, SCALER_SRC + 0x1000, chroma, sizeof(chroma));
    scaler_set(qts, n, SCALER_SRC_FORMAT, 0);
    scaler_set(qts, n, SCALER_SRC_PLANE(0), src);
    scaler_set(qts, n, SCALER_SRC_PLANE(1), src + 0x1000);
    scaler_set(qts, n, SCALER_SRC_PITCH, 0x40 << 16 | 0x40);
    scaler_set(qts, n, SCALER_SRC_SIZE, 4 << 16 | 2);
    scaler_set(qts, n, SCALER_DST_FORMAT, 0);
    scaler_set(qts, n, SCALER_DST_PLANE(0), dst);
    scaler_set(qts, n, SCALER_DST_PLANE(1), dst + 0x1000);
    scaler_set(qts, n, SCALER_DST_PITCH, 0x40 << 16 | 0x40);
    scaler_set(qts, n, SCALER_DST_SIZE, dst_w << 16 | dst_h);
    scaler_set(qts, n, SCALER_ENABLE, 1);
}

static void scaler_check(QTestState *qts, uint32_t addr, const uint8_t *want, unsigned w, unsigned h)
{
    for (unsigned y = 0; y < h; y++) {
        uint8_t row[8];

        qtest_memread(qts, addr + y * 0x40, row, w);
        g_assert_cmpmem(row, w, want + y * w, w);
    }
}

/* landscape video: the driver has the scaler turn each picture, clockwise by 90, 180, or 270 degrees */
static void test_scaler_turns(void)
{
    static const uint8_t luma[4][8] = {
        { 10, 20, 30, 40, 50, 60, 70, 80 }, { 40, 80, 30, 70, 20, 60, 10, 50 },
        { 80, 70, 60, 50, 40, 30, 20, 10 }, { 50, 10, 60, 20, 70, 30, 80, 40 },
    };
    static const uint8_t chroma[2][4] = { { 100, 200, 120, 220 }, { 120, 220, 100, 200 } };

    for (unsigned n = 0; n < 2; n++) {
        QTestState *qts = qtest_init(N42_ARGS);

        /* without a version it knows, the driver leaves turned video to the graphics core */
        g_assert_cmphex(qtest_readl(qts, SCALER_BASE(n) + SCALER_VERSION), !=, 0);
        for (uint32_t turn = 0; turn < 4; turn++) {
            unsigned w = turn & 1 ? 2 : 4, h = turn & 1 ? 4 : 2;

            scaler_program(qts, n, SCALER_SRC, SCALER_DST, w, h);
            scaler_set(qts, n, SCALER_TRANSFORM, turn);
            scaler_go(qts, n, 0, turn + 1);
            scaler_check(qts, SCALER_DST, luma[turn], w, h);
            scaler_check(qts, SCALER_DST + 0x1000, chroma[turn == 1 || turn == 2], w, h / 2);
        }
        g_assert_cmpuint(soc_counter(qts, n ? "scaler1" : "scaler0", "jobs-skipped"), ==, 0);
        qtest_quit(qts);
    }
}

/* the source's black level comes off when bit 10 says video range, not bit 9 as on the iphone 4 */
static void test_scaler_range(void)
{
    static const uint32_t matrix[9] = { 0x254, 0, 0x331, 0x254, 0xf38, 0xe60, 0x254, 0x409, 0 };
    static const uint8_t luma[] = { 235, 16, 16, 16 }, chroma[] = { 128, 128, 128, 128 };
    QTestState *qts = qtest_init(N42_ARGS);

    scaler_program(qts, 0, SCALER_SRC, SCALER_DST, 4, 2);
    qtest_memwrite(qts, SCALER_SRC, luma, sizeof(luma));
    qtest_memwrite(qts, SCALER_SRC + 0x1000, chroma, sizeof(chroma));
    for (unsigned i = 0; i < 9; i++) {
        scaler_set(qts, 0, SCALER_MATRIX + 4 * i, matrix[i]);
    }
    scaler_set(qts, 0, SCALER_DST_FORMAT, SCALER_FORMAT_BGRA);
    scaler_go(qts, 0, SCALER_SRC_VIDEO, 1);
    g_assert_cmphex(qtest_readl(qts, SCALER_DST), ==, 0xffffffff);
    g_assert_cmphex(qtest_readl(qts, SCALER_DST + 4), ==, 0xff000000);
    /* what the model does not convert is counted and still completes: a change of range, an offset, a mirror */
    scaler_set(qts, 0, SCALER_DST_FORMAT, 0);
    scaler_go(qts, 0, SCALER_SRC_VIDEO | SCALER_DST_VIDEO, 2);
    g_assert_cmpuint(soc_counter(qts, "scaler0", "jobs-skipped"), ==, 0);
    scaler_go(qts, 0, SCALER_SRC_VIDEO, 3);
    scaler_set(qts, 0, SCALER_SRC_OFFSET, 1);
    scaler_go(qts, 0, 0, 4);
    scaler_set(qts, 0, SCALER_SRC_OFFSET, 0);
    scaler_set(qts, 0, SCALER_TRANSFORM, 1 << 2);
    scaler_go(qts, 0, 0, 5);
    g_assert_cmpuint(soc_counter(qts, "scaler0", "jobs-skipped"), ==, 3);
    qtest_quit(qts);
}

/* both scalers reach memory through stream 2 of their own iommu */
static void test_scaler_through_dart(void)
{
    static const uint8_t turned[] = { 50, 10, 60, 20, 70, 30, 80, 40 };
    const uint32_t src = 0x00400000, dst = 0x00410000, table = 0x88300000;
    QTestState *qts = qtest_init(N42_ARGS);

    qtest_writel(qts, table, SCALER_SRC);
    qtest_writel(qts, table + 4, SCALER_SRC + 0x1000);
    qtest_writel(qts, table + 0x10 * 4, SCALER_DST);
    qtest_writel(qts, table + 0x11 * 4, SCALER_DST + 0x1000);
    qtest_writel(qts, DART_NRT_BASE + DART_CMD_DATA, table | 1);
    qtest_writel(qts, DART_NRT_BASE + DART_CMD, (src & 0xffc00000) | 2 << 8 | 5);
    qtest_writel(qts, DART_NRT_BASE + DART_ENABLE, 0x80u << 16);
    for (unsigned n = 0; n < 2; n++) {
        qtest_memset(qts, SCALER_DST, 0, 0x100);
        scaler_program(qts, n, src, dst, 2, 4);
        scaler_set(qts, n, SCALER_TRANSFORM, 3);
        scaler_go(qts, n, 0, 1);
        scaler_check(qts, SCALER_DST, turned, 2, 4);
        /* a surface that is not mapped, or that is a device, still completes */
        scaler_set(qts, n, SCALER_DST_PLANE(0), 0x00800000);
        scaler_go(qts, n, 0, 2);
        qtest_writel(qts, table + 0x10 * 4, (uint32_t)SCALER_BASE(n));
        scaler_set(qts, n, SCALER_DST_PLANE(0), dst);
        scaler_go(qts, n, 0, 3);
        qtest_writel(qts, table + 0x10 * 4, SCALER_DST);
    }
    qtest_quit(qts);
}

/* any register contents end in a completed job */
static void test_scaler_bad_input(void)
{
    static const uint32_t regs[] = {
        SCALER_SRC_FORMAT, SCALER_SRC_PLANE(0), SCALER_SRC_PLANE(1), SCALER_SRC_PITCH, SCALER_SRC_OFFSET,
        SCALER_SRC_SIZE, SCALER_DST_FORMAT, SCALER_DST_PLANE(0), SCALER_DST_PLANE(1), SCALER_DST_PITCH,
        SCALER_DST_SIZE, SCALER_TRANSFORM,
    };
    static const uint32_t values[] = { 0, 1, 6, 0xffffffff, 0x00010001, 0x0fff0001, 0x00010fff, 0x80000000 };
    QTestState *qts = qtest_init(N42_ARGS);
    uint32_t jobs = 0;

    for (unsigned i = 0; i < ARRAY_SIZE(regs); i++) {
        for (unsigned k = 0; k < ARRAY_SIZE(values); k++) {
            scaler_program(qts, 0, SCALER_SRC, SCALER_DST, 2, 4);
            scaler_set(qts, 0, SCALER_SRC_OFFSET, 0);
            scaler_set(qts, 0, SCALER_TRANSFORM, k & 3);
            scaler_set(qts, 0, regs[i], values[k]);
            scaler_go(qts, 0, 0, ++jobs);
        }
    }
    qtest_quit(qts);
}

/* ---------------------------------------------------------------- sgx */

#define SGX_BASE            0x35100000ULL
#define SGX_IRQ             49
#define SGX_MASTER_BANK     0x4000
#define SGX_CORE(n)         (0x8000 + 0x4000 * (n))
#define SGX_CLKGATESTATUS   0x008
#define SGX_EVENT_STATUS    0x12c
#define SGX_EVENT_HOST_ENABLE 0x130
#define SGX_EVENT_HOST_CLEAR 0x134
#define SGX_USE_IDLE        0xaa4
#define SGX_EVENT_KICKER    0xac4
#define SGX_EVENT_KICK      0xac8
#define SGX_USE_TASKS       0xb10
#define SGX_DIR_LIST_BASE0  0xc84
#define SGX_SW_EVENT        (1u << 14)
#define SGX_MASTER          (1u << 31)

/* page directory and one page table in dram, mapping device space 0x80000000 onto SGX_PHYS */
#define SGX_PD              0x87f00000u
#define SGX_PT              0x87f01000u
#define SGX_DEV             0x80000000u
#define SGX_PHYS            0x88000000u
#define SGX_PAGES           96
/* where the driver puts the microkernel's code */
#define SGX_CODE            0x80041000u
/* the driver's layout: root, host control, command ring (two pages), its indices, the kick page */
#define SGX_ROOT            (SGX_DEV + 0x5000)
#define SGX_HOSTCTL         (SGX_DEV + 0x6000)
#define SGX_CMD_RING        (SGX_DEV + 0x7000)
#define SGX_CMD_INDEX       (SGX_DEV + 0x9000)
#define SGX_KICK_PAGE       (SGX_DEV + 0xa000)
#define SGX_RENDER_CTX      (SGX_DEV + 0xb000)
#define SGX_RENDER_INDEX    (SGX_DEV + 0xb100)
#define SGX_XFER_CTX        (SGX_DEV + 0xb200)
#define SGX_XFER_INDEX      (SGX_DEV + 0xb300)
#define SGX_STAMP(n)        (SGX_DEV + 0xc000 + 4 * (n))
#define SGX_DETAILS         (SGX_DEV + 0xd000)
#define SGX_RENDER_RING     (SGX_DEV + 0x10000)
#define SGX_XFER_RING       (SGX_DEV + 0x20000)
#define SGX_UNMAPPED        (SGX_DEV + 0x300000)

#define SGX_RENDER          0x19e8
#define SGX_POWER           0x1630
#define SGX_TRANSFER        0x18c0
#define SGX_RECOVERY        0x1c10

#define RENDER_SIZE         0x140
#define XFER_SIZE           0x140
#define RENDER_FIRST        0x71
#define RENDER_MORE         0x70
#define RENDER_LAST         0x2

static uint32_t sgx_get(QTestState *qts, uint32_t dva)
{
    return qtest_readl(qts, SGX_PHYS + (dva - SGX_DEV));
}

static void sgx_set(QTestState *qts, uint32_t dva, uint32_t v)
{
    qtest_writel(qts, SGX_PHYS + (dva - SGX_DEV), v);
}

static uint32_t sgx_counter(QTestState *qts, const char *name)
{
    QDict *rsp = qtest_qmp(qts, "{ 'execute': 'qom-get', 'arguments': { 'path': '/machine/soc/sgx', "
                           "'property': %s } }", name);
    uint32_t v;

    g_assert(qdict_haskey(rsp, "return"));
    v = qdict_get_int(rsp, "return");
    qobject_unref(rsp);
    return v;
}

/* kicks and waits until the worker has run everything, so results can be read at once */
static void sgx_kick(QTestState *qts)
{
    qtest_writel(qts, SGX_BASE + SGX_CORE(0) + SGX_EVENT_KICK, 1);
    for (int i = 0; sgx_counter(qts, "jobs-pending"); i++) {
        g_assert_cmpint(i, <, 20000);
        g_usleep(1000);
    }
}

static void sgx_queue(QTestState *qts, uint32_t offset, uint32_t data1)
{
    uint32_t write = sgx_get(qts, SGX_CMD_INDEX);
    uint32_t entry = SGX_CMD_RING + write * 32;

    sgx_set(qts, entry, (SGX_CODE + offset) >> 3);
    sgx_set(qts, entry + 12, data1);
    sgx_set(qts, SGX_CMD_INDEX, (write + 1) & 0xff);
}

static void sgx_context(QTestState *qts, uint32_t ctx, uint32_t ring, uint32_t index)
{
    sgx_set(qts, ctx, 1);
    sgx_set(qts, ctx + 0x08, SGX_PD);
    sgx_set(qts, ctx + 0x0c, ring);
    sgx_set(qts, ctx + 0x10, index);
}

/* builds the mmu tables and the shared blocks, and starts the microkernel */
static QTestState *sgx_start_args(const char *args)
{
    QTestState *qts = qtest_initf(N42_ARGS "%s", args);

    qtest_writel(qts, SGX_PD + (SGX_DEV >> 22) * 4, SGX_PT | 1);
    for (unsigned n = 0; n < SGX_PAGES; n++) {
        qtest_writel(qts, SGX_PT + (((SGX_DEV >> 12) + n) & 0x3ff) * 4, (SGX_PHYS + n * 0x1000) | 1);
    }
    sgx_set(qts, SGX_ROOT + 0x00, SGX_ROOT);
    sgx_set(qts, SGX_ROOT + 0x04, SGX_HOSTCTL);
    sgx_set(qts, SGX_ROOT + 0x08, SGX_CMD_INDEX);
    sgx_set(qts, SGX_ROOT + 0xf4, SGX_CMD_RING);
    sgx_set(qts, SGX_HOSTCTL + 0x24, 1);
    sgx_context(qts, SGX_RENDER_CTX, SGX_RENDER_RING, SGX_RENDER_INDEX);
    sgx_context(qts, SGX_XFER_CTX, SGX_XFER_RING, SGX_XFER_INDEX);
    /* the driver sets these up through the broadcast bank */
    qtest_writel(qts, SGX_BASE + SGX_DIR_LIST_BASE0, SGX_PD);
    qtest_writel(qts, SGX_BASE + SGX_EVENT_KICKER, SGX_KICK_PAGE);
    qtest_writel(qts, SGX_BASE + SGX_EVENT_HOST_ENABLE, SGX_SW_EVENT);
    sgx_kick(qts);
    qtest_writel(qts, SGX_BASE + SGX_EVENT_HOST_CLEAR, SGX_SW_EVENT);
    return qts;
}

static QTestState *sgx_start(void)
{
    return sgx_start_args("");
}

/* a render packet at offset at of its ring, with one wait when wait_addr is not 0 */
static void sgx_render(QTestState *qts, uint32_t at, uint32_t flags, uint32_t stamp, uint32_t wait_addr,
                       uint32_t wait_value)
{
    uint32_t p = SGX_RENDER_RING + at;

    sgx_set(qts, p + 0x00, RENDER_SIZE);
    sgx_set(qts, p + 0x04, flags);
    sgx_set(qts, p + 0x50, SGX_DETAILS);
    sgx_set(qts, p + 0x64, 1);
    sgx_set(qts, p + 0x68, SGX_STAMP(0));
    sgx_set(qts, p + 0x6c, stamp);
    sgx_set(qts, p + 0x70, wait_addr ? 1 : 0);
    sgx_set(qts, p + 0x74, wait_addr);
    sgx_set(qts, p + 0x78, wait_value);
    sgx_set(qts, SGX_RENDER_INDEX, (at + RENDER_SIZE) & 0xffff);
    sgx_set(qts, SGX_DETAILS + 0x158, SGX_STAMP(3));
    sgx_set(qts, SGX_DETAILS + 0x15c, stamp);
}

static void sgx_transfer(QTestState *qts, uint32_t at, uint32_t stamp)
{
    uint32_t p = SGX_XFER_RING + at;

    sgx_set(qts, p + 0xa0, XFER_SIZE);
    sgx_set(qts, p + 0xac, SGX_STAMP(1));
    sgx_set(qts, p + 0xb0, stamp);
    sgx_set(qts, p + 0xb4, 0);
    sgx_set(qts, SGX_XFER_INDEX, (at + XFER_SIZE) & 0xffff);
}

static void test_sgx_banks(void)
{
    QTestState *qts = qtest_init(N42_ARGS);
    uint32_t tasks;

    /* a broadcast write reaches the cores and not the master */
    qtest_writel(qts, SGX_BASE + 0xa00, 0x7c000);
    for (int n = 0; n < 3; n++) {
        g_assert_cmphex(qtest_readl(qts, SGX_BASE + SGX_CORE(n) + 0xa00), ==, 0x7c000);
    }
    g_assert_cmphex(qtest_readl(qts, SGX_BASE + SGX_MASTER_BANK + 0xa00), ==, 0);
    qtest_writel(qts, SGX_BASE + SGX_CORE(1) + 0xa00, 1);
    g_assert_cmphex(qtest_readl(qts, SGX_BASE + SGX_CORE(0) + 0xa00), ==, 0x7c000);
    g_assert_cmphex(qtest_readl(qts, SGX_BASE + SGX_CORE(1) + SGX_CLKGATESTATUS), ==, 0);
    /* past the last core there is nothing */
    qtest_writel(qts, SGX_BASE + SGX_CORE(3) + 0xa00, 1);
    g_assert_cmphex(qtest_readl(qts, SGX_BASE + SGX_CORE(3) + 0xa00), ==, 0);
    tasks = qtest_readl(qts, SGX_BASE + SGX_USE_TASKS);
    g_assert_cmphex(qtest_readl(qts, SGX_BASE + SGX_USE_TASKS), !=, tasks);
    qtest_quit(qts);
}

static void test_sgx_power_up(void)
{
    QTestState *qts = qtest_init(N42_ARGS);

    /* a kick with no address space must not fault or raise anything */
    sgx_kick(qts);
    aic_write(qts, AIC_MASK_CLR + 4 * (SGX_IRQ / 32), 1u << (SGX_IRQ % 32));
    g_assert_false(aic_line(qts, SGX_IRQ));
    qtest_quit(qts);

    qts = sgx_start();
    g_assert_cmphex(sgx_get(qts, SGX_HOSTCTL) & 1, ==, 1);
    g_assert_cmphex(sgx_get(qts, SGX_HOSTCTL + 0x24) & 1, ==, 0);
    g_assert_cmpuint(sgx_counter(qts, "root"), ==, SGX_ROOT);
    g_assert_false(aic_line(qts, SGX_IRQ));
    qtest_quit(qts);
}

static void test_sgx_jobs(void)
{
    QTestState *qts = sgx_start();

    /* a render in two packets carries its stamp in both, and only the end of the second writes it */
    sgx_render(qts, 0, RENDER_FIRST, 5, 0, 0);
    sgx_queue(qts, SGX_RENDER, SGX_RENDER_CTX);
    sgx_kick(qts);
    g_assert_cmpuint(sgx_get(qts, SGX_STAMP(0)), ==, 0);
    sgx_render(qts, RENDER_SIZE, RENDER_MORE | RENDER_LAST, 5, 0, 0);
    sgx_transfer(qts, 0, 9);
    sgx_queue(qts, SGX_RENDER, SGX_RENDER_CTX);
    sgx_queue(qts, SGX_TRANSFER, SGX_XFER_CTX);
    sgx_kick(qts);
    g_assert_cmpuint(sgx_get(qts, SGX_STAMP(0)), ==, 5);
    g_assert_cmpuint(sgx_get(qts, SGX_STAMP(1)), ==, 9);
    g_assert_cmphex(sgx_get(qts, SGX_RENDER_INDEX + 4), ==, 2 * RENDER_SIZE);
    g_assert_cmphex(sgx_get(qts, SGX_XFER_INDEX + 4), ==, XFER_SIZE);
    g_assert_cmpuint(sgx_get(qts, SGX_CMD_INDEX + 4), ==, 3);
    g_assert_cmpuint(sgx_counter(qts, "renders"), ==, 2);
    g_assert_cmpuint(sgx_counter(qts, "transfers"), ==, 1);

    g_assert_cmphex(qtest_readl(qts, SGX_BASE + SGX_EVENT_STATUS), ==, SGX_MASTER | SGX_SW_EVENT);
    g_assert_true(aic_line(qts, SGX_IRQ));
    qtest_writel(qts, SGX_BASE + SGX_EVENT_HOST_CLEAR, SGX_MASTER | SGX_SW_EVENT);
    g_assert_false(aic_line(qts, SGX_IRQ));
    qtest_quit(qts);
}

static void test_sgx_waits(void)
{
    QTestState *qts = sgx_start();

    /* the render waits for the transfer that is kicked after it */
    sgx_render(qts, 0, RENDER_FIRST | RENDER_LAST, 1, SGX_STAMP(1), 3);
    sgx_queue(qts, SGX_RENDER, SGX_RENDER_CTX);
    sgx_kick(qts);
    g_assert_cmpuint(sgx_get(qts, SGX_STAMP(0)), ==, 0);
    g_assert_cmphex(sgx_get(qts, SGX_RENDER_INDEX + 4), ==, 0);
    g_assert_cmpuint(sgx_counter(qts, "blocked"), ==, 1);
    sgx_transfer(qts, 0, 3);
    sgx_queue(qts, SGX_TRANSFER, SGX_XFER_CTX);
    sgx_kick(qts);
    g_assert_cmpuint(sgx_get(qts, SGX_STAMP(0)), ==, 1);
    g_assert_cmpuint(sgx_counter(qts, "blocked"), ==, 0);

    /* a stamp the cpu writes is seen at the next kick, even one without a command. stamps compare signed */
    sgx_set(qts, SGX_STAMP(2), 0xfffffff0);
    sgx_render(qts, RENDER_SIZE, RENDER_FIRST | RENDER_LAST, 2, SGX_STAMP(2), 4);
    sgx_queue(qts, SGX_RENDER, SGX_RENDER_CTX);
    sgx_kick(qts);
    g_assert_cmpuint(sgx_get(qts, SGX_STAMP(0)), ==, 1);
    sgx_set(qts, SGX_STAMP(2), 4);
    sgx_kick(qts);
    g_assert_cmpuint(sgx_get(qts, SGX_STAMP(0)), ==, 2);
    qtest_quit(qts);
}

/* jobs complete alike on the vulkan pixel stage's software device and with a device name that matches nothing. a
 * build without vulkan, or a host without the device, stays on the cpu */
static void test_sgx_vulkan(void)
{
    const char *devices[] = { "cpu", "no-such-gpu" };

    for (size_t i = 0; i < ARRAY_SIZE(devices); i++) {
        g_autofree char *args = g_strdup_printf(" -global s5l8950-sgx543.renderer=vulkan"
                                                " -global s5l8950-sgx543.render-device=%s", devices[i]);
        QTestState *qts = sgx_start_args(args);

        sgx_render(qts, 0, RENDER_FIRST | RENDER_LAST, 5, 0, 0);
        sgx_queue(qts, SGX_RENDER, SGX_RENDER_CTX);
        sgx_kick(qts);
        g_assert_cmpuint(sgx_get(qts, SGX_STAMP(0)), ==, 5);
        g_assert_cmpuint(sgx_counter(qts, "renders"), ==, 1);
        /* the packet names no scene, so nothing reaches either stage */
        g_assert_cmpuint(sgx_counter(qts, "render-errors"), ==, 1);
        g_assert_cmpuint(sgx_counter(qts, "gpu-draws"), ==, 0);
        g_assert_cmpuint(sgx_counter(qts, "cpu-fallback-draws"), ==, 0);
        g_assert_cmpuint(sgx_counter(qts, "gpu-reruns"), ==, 0);
        qtest_quit(qts);
    }
}

/* the pixel stage has its own stamp and waits. neither stamp may come before the packet can be drawn whole */
static void test_sgx_stages(void)
{
    QTestState *qts = sgx_start();

    sgx_render(qts, 0, RENDER_FIRST, 4, 0, 0);
    sgx_queue(qts, SGX_RENDER, SGX_RENDER_CTX);
    sgx_kick(qts);
    g_assert_cmpuint(sgx_get(qts, SGX_STAMP(3)), ==, 0);

    sgx_render(qts, RENDER_SIZE, RENDER_MORE | RENDER_LAST, 4, 0, 0);
    sgx_set(qts, SGX_DETAILS + 0x160, 2);
    sgx_set(qts, SGX_DETAILS + 0x164, SGX_STAMP(1));
    sgx_set(qts, SGX_DETAILS + 0x168, 6);
    /* the driver has the pixel stage wait for the geometry stamp of its own packet */
    sgx_set(qts, SGX_DETAILS + 0x16c, SGX_STAMP(0));
    sgx_set(qts, SGX_DETAILS + 0x170, 4);
    sgx_queue(qts, SGX_RENDER, SGX_RENDER_CTX);
    sgx_kick(qts);
    g_assert_cmpuint(sgx_get(qts, SGX_STAMP(0)), ==, 0);
    g_assert_cmpuint(sgx_get(qts, SGX_STAMP(3)), ==, 0);
    g_assert_cmphex(sgx_get(qts, SGX_RENDER_INDEX + 4), ==, RENDER_SIZE);
    g_assert_cmpuint(sgx_counter(qts, "blocked"), ==, 1);

    sgx_transfer(qts, 0, 6);
    sgx_queue(qts, SGX_TRANSFER, SGX_XFER_CTX);
    sgx_kick(qts);
    g_assert_cmpuint(sgx_get(qts, SGX_STAMP(0)), ==, 4);
    g_assert_cmpuint(sgx_get(qts, SGX_STAMP(3)), ==, 4);
    g_assert_cmphex(sgx_get(qts, SGX_RENDER_INDEX + 4), ==, 2 * RENDER_SIZE);
    g_assert_cmpuint(sgx_counter(qts, "blocked"), ==, 0);
    /* one for each stage of the last packet and one for the transfer */
    g_assert_cmpuint(sgx_counter(qts, "stamps"), ==, 3);
    qtest_quit(qts);
}

/* the write index moves before the packet is filled in, so a packet past the kick's index must be left alone */
static void test_sgx_index_at_kick(void)
{
    QTestState *qts = sgx_start();

    sgx_render(qts, 0, RENDER_FIRST | RENDER_LAST, 1, SGX_STAMP(1), 1);
    sgx_queue(qts, SGX_RENDER, SGX_RENDER_CTX);
    sgx_kick(qts);
    sgx_set(qts, SGX_RENDER_INDEX, 2 * RENDER_SIZE);
    sgx_set(qts, SGX_STAMP(1), 1);
    sgx_kick(qts);
    g_assert_cmpuint(sgx_get(qts, SGX_STAMP(0)), ==, 1);
    g_assert_cmphex(sgx_get(qts, SGX_RENDER_INDEX + 4), ==, RENDER_SIZE);
    g_assert_cmpuint(sgx_counter(qts, "bad-packets"), ==, 0);
    qtest_quit(qts);
}

static void test_sgx_ring_wrap(void)
{
    QTestState *qts = sgx_start();
    uint32_t last = 0x10000 - RENDER_SIZE;

    sgx_set(qts, SGX_RENDER_INDEX + 4, last);
    sgx_render(qts, last, RENDER_FIRST | RENDER_LAST, 1, 0, 0);
    sgx_queue(qts, SGX_RENDER, SGX_RENDER_CTX);
    sgx_kick(qts);
    g_assert_cmpuint(sgx_get(qts, SGX_STAMP(0)), ==, 1);
    g_assert_cmphex(sgx_get(qts, SGX_RENDER_INDEX + 4), ==, 0);
    sgx_render(qts, 0, RENDER_FIRST | RENDER_LAST, 2, 0, 0);
    sgx_queue(qts, SGX_RENDER, SGX_RENDER_CTX);
    sgx_kick(qts);
    g_assert_cmpuint(sgx_get(qts, SGX_STAMP(0)), ==, 2);

    /* the command ring wraps too */
    sgx_set(qts, SGX_CMD_INDEX, 0xff);
    sgx_set(qts, SGX_CMD_INDEX + 4, 0xff);
    sgx_transfer(qts, 0, 1);
    sgx_queue(qts, SGX_TRANSFER, SGX_XFER_CTX);
    sgx_kick(qts);
    g_assert_cmpuint(sgx_get(qts, SGX_CMD_INDEX + 4), ==, 0);
    g_assert_cmpuint(sgx_get(qts, SGX_STAMP(1)), ==, 1);
    qtest_quit(qts);
}

static void test_sgx_power_down(void)
{
    QTestState *qts = sgx_start();

    sgx_queue(qts, SGX_POWER, 1);
    sgx_kick(qts);
    g_assert_cmphex(sgx_get(qts, SGX_HOSTCTL + 4), ==, 0x28);
    g_assert_cmphex(qtest_readl(qts, SGX_BASE + SGX_CORE(0) + SGX_USE_IDLE), ==, 0xaaaaaaaa);

    /* a queue that still waits is reported, survives the power cycle, and goes on when it is asked to */
    sgx_set(qts, SGX_HOSTCTL + 4, 0);
    sgx_set(qts, SGX_HOSTCTL, 0);
    sgx_render(qts, 0, RENDER_FIRST | RENDER_LAST, 1, SGX_STAMP(1), 1);
    sgx_queue(qts, SGX_RENDER, SGX_RENDER_CTX);
    sgx_queue(qts, SGX_POWER, 1);
    sgx_kick(qts);
    g_assert_cmphex(sgx_get(qts, SGX_HOSTCTL + 4), ==, 0x08);
    sgx_set(qts, SGX_HOSTCTL, 0);
    sgx_set(qts, SGX_STAMP(1), 1);
    sgx_queue(qts, SGX_RECOVERY, SGX_RENDER_CTX);
    sgx_kick(qts);
    g_assert_cmphex(sgx_get(qts, SGX_HOSTCTL) & 1, ==, 1);
    g_assert_cmpuint(sgx_get(qts, SGX_STAMP(0)), ==, 1);
    qtest_quit(qts);
}

/* what a broken or hostile guest can put in the shared blocks ends that job and nothing else */
static void test_sgx_bad_input(void)
{
    static const uint32_t sizes[] = { 0, 4, 0x141, 0x20000, 0xfffffffc };
    QTestState *qts = sgx_start();

    for (int i = 0; i < ARRAY_SIZE(sizes); i++) {
        sgx_set(qts, SGX_RENDER_INDEX + 4, 0);
        sgx_render(qts, 0, RENDER_FIRST | RENDER_LAST, 1, 0, 0);
        sgx_set(qts, SGX_RENDER_RING, sizes[i]);
        sgx_queue(qts, SGX_RENDER, SGX_RENDER_CTX);
        sgx_kick(qts);
        g_assert_cmpuint(sgx_counter(qts, "bad-packets"), ==, i + 1);
        g_assert_cmpuint(sgx_get(qts, SGX_STAMP(0)), ==, 0);
        g_assert_cmphex(sgx_get(qts, SGX_RENDER_INDEX + 4), ==, RENDER_SIZE);
    }
    /* contexts and rings that are not mapped, an unknown handler, and an index outside the ring */
    sgx_queue(qts, SGX_RENDER, SGX_UNMAPPED);
    sgx_queue(qts, SGX_RENDER, 0);
    sgx_queue(qts, 0x1234, SGX_RENDER_CTX);
    sgx_set(qts, SGX_XFER_CTX + 0x0c, SGX_UNMAPPED);
    sgx_set(qts, SGX_XFER_INDEX, 0xffffffff);
    sgx_queue(qts, SGX_TRANSFER, SGX_XFER_CTX);
    sgx_kick(qts);

    /* a wait on an address that is not mapped, a count past the packet, and a stamp nobody can write */
    sgx_set(qts, SGX_RENDER_INDEX + 4, 0);
    sgx_render(qts, 0, RENDER_FIRST | RENDER_LAST, 7, SGX_UNMAPPED, 1);
    sgx_set(qts, SGX_RENDER_RING + 0x70, 0xffffffff);
    sgx_set(qts, SGX_RENDER_RING + 0x68, SGX_UNMAPPED);
    sgx_set(qts, SGX_RENDER_RING + 0x50, SGX_UNMAPPED);
    sgx_queue(qts, SGX_RENDER, SGX_RENDER_CTX);
    sgx_kick(qts);
    g_assert_cmphex(sgx_get(qts, SGX_RENDER_INDEX + 4), ==, RENDER_SIZE);

    sgx_set(qts, SGX_RENDER_INDEX + 4, 0);
    sgx_render(qts, 0, RENDER_FIRST | RENDER_LAST, 8, 0, 0);
    sgx_queue(qts, SGX_RENDER, SGX_RENDER_CTX);
    sgx_kick(qts);
    g_assert_cmpuint(sgx_get(qts, SGX_STAMP(0)), ==, 8);
    qtest_quit(qts);
}

/*
 * wi-fi chip: usb transfers through the ehci's async schedule, with one queue head at address 0
 */
#define EHCI_CMD            (EHCI_BASE + 0x10)
#define EHCI_ASYNC          (EHCI_BASE + 0x28)
#define EHCI_CONFIGFLAG     (EHCI_BASE + 0x50)
#define EHCI_PORTSC         (EHCI_BASE + 0x54 + 4 * 3)
#define EHCI_CMD_RUN        0x1
#define EHCI_CMD_ASYNC      0x20
#define PORT_CONNECT        0x1
#define PORT_ENABLED        0x4
#define PORT_RESET          0x100
#define PORT_POWER          0x1000
#define USB_QH              (DRAM_BASE + 0x100000)
#define USB_QTD(n)          (DRAM_BASE + 0x100100 + 0x40 * (n))
#define USB_BUF(n)          (DRAM_BASE + 0x110000 + 0x4000 * (n))
#define USB_BUF_SIZE        0x4000
#define QTD_ACTIVE          0x80
#define QTD_HALTED          0x40
#define PID_OUT             0
#define PID_IN              1
#define PID_SETUP           2
#define USB_STALL           (-1)
#define USB_NAK             (-2)

#define PIN_WLAN_READY      54
#define PIN_WLAN_READY_IN   57
#define PIN_WLAN_WAKE       200
#define PMU_WLAN_RESET      0x72
#define WLAN_EP_INTR        1
#define WLAN_EP_IN          2
#define WLAN_EP_OUT         3
#define WLAN_VENDOR_IN      0xc1
#define WLAN_CLASS_OUT      0x21
#define WLAN_CLASS_IN       0xa1
#define WLAN_FRAME_MAX      2048
#define WLAN_CTL            0
#define WLAN_INTR           1
#define WLAN_DATA           2
#define WLAN_NIC_ARGS       N42_ARGS " -net nic,model=bcm4334-usb,netdev=n0 -netdev socket,id=n0,fd=%d"
#define WLC_SET_SSID        26
#define WLC_GET_VAR         262
#define WLC_SET_VAR         263
#define EVT_ESCAN           69
#define EVT_HDR             (4 + 14 + 10)
#define EVT_MSG             48
#define WLAN_SETTLE_NS      MS_TO_NS(500)

static const uint8_t wlan_bssid[6] = { 0x02, 0x46, 0x53, 0x43, 0x00, 0xfe };
static const uint8_t wlan_mac[6] = { 0x02, 0x46, 0x53, 0x43, 0x00, 0x01 };

static void usb_qtd(QTestState *qts, unsigned n, bool last, unsigned pid, uint32_t buf, uint32_t len)
{
    uint32_t w[8] = {
        last ? 1 : (uint32_t)USB_QTD(n + 1), 1, QTD_ACTIVE | pid << 8 | 3 << 10 | len << 16, buf,
    };

    for (int i = 1; i < 5; i++) {
        w[3 + i] = (buf & ~0xfffu) + i * 0x1000;
    }
    for (int i = 0; i < 8; i++) {
        qtest_writel(qts, USB_QTD(n) + 4 * i, w[i]);
    }
}

/* runs the queued transfers. returns the bytes that transfer n did not move, or USB_STALL or USB_NAK */
static int usb_run(QTestState *qts, unsigned ep, unsigned count, unsigned n)
{
    uint32_t max = ep == 0 || ep == WLAN_EP_INTR ? 64 : 512;
    uint32_t token = 0;
    int result = USB_NAK;

    qtest_writel(qts, USB_QH, (uint32_t)USB_QH | 2);
    qtest_writel(qts, USB_QH + 4, ep << 8 | 2 << 12 | 1 << 14 | 1 << 15 | max << 16);
    qtest_writel(qts, USB_QH + 8, 1u << 30);
    qtest_writel(qts, USB_QH + 12, 0);
    qtest_writel(qts, USB_QH + 16, USB_QTD(0));
    qtest_writel(qts, USB_QH + 20, 1);
    qtest_writel(qts, USB_QH + 24, 0);
    qtest_writel(qts, EHCI_ASYNC, USB_QH);
    qtest_writel(qts, EHCI_CMD, EHCI_CMD_RUN | EHCI_CMD_ASYNC);
    for (int i = 0; i < 20 && result == USB_NAK; i++) {
        qtest_clock_step(qts, MS_TO_NS(1));
        for (unsigned q = 0; q < count; q++) {
            token = qtest_readl(qts, USB_QTD(q) + 8);
            if (token & QTD_HALTED) {
                result = USB_STALL;
            }
        }
        if (result == USB_NAK && !(token & QTD_ACTIVE)) {
            result = qtest_readl(qts, USB_QTD(n) + 8) >> 16 & 0x7fff;
        }
    }
    qtest_writel(qts, EHCI_CMD, EHCI_CMD_RUN);
    qtest_clock_step(qts, MS_TO_NS(2));
    return result;
}

/* returns the length of the data stage, or an error */
static int usb_control(QTestState *qts, uint8_t type, uint8_t request, uint16_t value, uint16_t index, void *data,
                       uint16_t len)
{
    uint8_t setup[8] = { type, request };
    bool in = type & 0x80;
    unsigned n = 0;
    int left;

    stw_le_p(setup + 2, value);
    stw_le_p(setup + 4, index);
    stw_le_p(setup + 6, len);
    qtest_memwrite(qts, USB_BUF(0), setup, sizeof(setup));
    usb_qtd(qts, n++, false, PID_SETUP, USB_BUF(0), sizeof(setup));
    if (len) {
        if (!in) {
            qtest_memwrite(qts, USB_BUF(1), data, len);
        }
        usb_qtd(qts, n++, false, in ? PID_IN : PID_OUT, USB_BUF(1), len);
    }
    usb_qtd(qts, n++, true, in ? PID_OUT : PID_IN, USB_BUF(2), 0);
    left = usb_run(qts, 0, n, len ? 1 : 0);
    if (left < 0) {
        return left;
    }
    if (in && len) {
        qtest_memread(qts, USB_BUF(1), data, len - left);
    }
    return len - left;
}

static int usb_in(QTestState *qts, unsigned ep, void *data, uint32_t size)
{
    int left;

    usb_qtd(qts, 0, true, PID_IN, USB_BUF(1), size);
    left = usb_run(qts, ep, 1, 0);
    if (left < 0) {
        return left;
    }
    qtest_memread(qts, USB_BUF(1), data, size - left);
    return size - left;
}

static void usb_out(QTestState *qts, unsigned ep, const void *data, uint32_t len)
{
    qtest_memwrite(qts, USB_BUF(1), data, len);
    usb_qtd(qts, 0, true, PID_OUT, USB_BUF(1), len);
    g_assert_cmpint(usb_run(qts, ep, 1, 0), ==, 0);
}

static bool wlan_ready(QTestState *qts)
{
    return qtest_readl(qts, GPIO_PIN(PIN_WLAN_READY_IN)) & 1;
}

static bool wlan_attached(QTestState *qts)
{
    return qtest_readl(qts, EHCI_PORTSC) & PORT_CONNECT;
}

static void wlan_lines(QTestState *qts, bool reset, bool ready)
{
    pmu_write(qts, PMU_WLAN_RESET, reset ? 0 : 2);
    qtest_writel(qts, GPIO_PIN(PIN_WLAN_READY), ready ? PIN_OUTPUT_HIGH : PIN_OUTPUT_LOW);
    qtest_clock_step(qts, MS_TO_NS(5));
}

/* raises the host's ready line and brings the chip to the configured state */
static void wlan_attach(QTestState *qts)
{
    qtest_writel(qts, EHCI_CMD, EHCI_CMD_RUN);
    qtest_writel(qts, EHCI_CONFIGFLAG, 1);
    wlan_lines(qts, false, true);
    g_assert_true(wlan_ready(qts));
    g_assert_true(wlan_attached(qts));
    qtest_writel(qts, EHCI_PORTSC, PORT_POWER | PORT_RESET);
    qtest_clock_step(qts, MS_TO_NS(50));
    qtest_writel(qts, EHCI_PORTSC, PORT_POWER);
    qtest_clock_step(qts, MS_TO_NS(5));
    g_assert_cmphex(qtest_readl(qts, EHCI_PORTSC) & PORT_ENABLED, ==, PORT_ENABLED);
    g_assert_cmpint(usb_control(qts, 0x00, 9, 1, 0, NULL, 0), ==, 0);
}

/* the same from a reset, after which the chip runs its boot loader */
static void wlan_connect(QTestState *qts)
{
    wlan_lines(qts, true, false);
    wlan_attach(qts);
}

/* one of the boot loader's two word replies */
static uint32_t wlan_loader(QTestState *qts, uint8_t request, uint32_t *second)
{
    uint8_t reply[8];

    g_assert_cmpint(usb_control(qts, WLAN_VENDOR_IN, request, 1, 0, reply, sizeof(reply)), ==, sizeof(reply));
    *second = ldl_le_p(reply + 4);
    return ldl_le_p(reply);
}

static void wlan_image(uint8_t *image, uint32_t len)
{
    memset(image, 0x5a, len);
    memcpy(image, "HDR0", 4);
    stl_le_p(image + 4, len);
}

static void wlan_boot(QTestState *qts)
{
    uint8_t image[2000];
    uint32_t v;

    wlan_connect(qts);
    wlan_image(image, sizeof(image));
    usb_out(qts, WLAN_EP_OUT, image, sizeof(image));
    wlan_loader(qts, 2, &v);
    g_assert_cmphex(wlan_loader(qts, 5, &v), ==, 0xa123);
    g_assert_cmpuint(v, ==, 1);
}

static uint16_t wlan_sum(const uint8_t *hdr)
{
    uint32_t sum = 0;

    for (int i = 0; i < 16; i += 2) {
        sum += i == 2 ? 0 : lduw_le_p(hdr + i);
    }
    return ~(sum + (sum >> 16));
}

static size_t wlan_frame(uint8_t *f, unsigned chan, const void *payload, size_t len)
{
    memset(f, 0, 16);
    stw_le_p(f, 0x8001 | chan << 12);
    stw_le_p(f + 4, 16 + len);
    stw_le_p(f + 2, wlan_sum(f));
    memcpy(f + 16, payload, len);
    return 16 + len;
}

/* checks the bus header; the payload follows it */
static size_t wlan_unframe(const uint8_t *f, int got, unsigned chan)
{
    g_assert_cmpint(got, >=, 16);
    g_assert_cmphex(lduw_le_p(f), ==, 0x8001 | chan << 12);
    g_assert_cmphex(lduw_le_p(f + 2), ==, wlan_sum(f));
    g_assert_cmpuint(lduw_le_p(f + 4), ==, got);
    return got - 16;
}

/*
 * one control message and its answer. returns the status, and the data in out. a set gives its length in the high half,
 * and the olen bytes of a get must have room for what it sends
 */
static int32_t wlan_ioctl(QTestState *qts, uint32_t cmd, bool set, const void *in, size_t inlen, void *out,
                          size_t olen)
{
    uint8_t msg[16 + 512] = { 0 };
    uint8_t f[WLAN_FRAME_MAX];
    size_t len;

    g_assert_cmpuint(inlen, <=, 512);
    stl_le_p(msg, cmd);
    stw_le_p(msg + 4, olen);
    stw_le_p(msg + 6, set ? inlen : 0);
    stl_le_p(msg + 8, (set ? 2 : 0) | 9u << 16);
    memcpy(msg + 16, in, inlen);
    len = wlan_frame(f, WLAN_CTL, msg, 16 + inlen);
    g_assert_cmpint(usb_control(qts, WLAN_CLASS_OUT, 0, 0, 0, f, len), ==, len);

    g_assert_cmpuint(wlan_unframe(f, usb_in(qts, WLAN_EP_INTR, f, 64), WLAN_INTR), ==, 8);
    g_assert_cmphex(lduw_le_p(f + 16), ==, 0x01a1);

    len = wlan_unframe(f, usb_control(qts, WLAN_CLASS_IN, 0, 0, 0, f, 0x7fc), WLAN_CTL);
    g_assert_cmpuint(len, ==, 16 + olen);
    g_assert_cmpuint(ldl_le_p(f + 16), ==, cmd);
    g_assert_cmpuint(ldl_le_p(f + 24) >> 16, ==, 9);
    if (olen) {
        memcpy(out, f + 32, olen);
    }
    return ldl_le_p(f + 28);
}

static int32_t wlan_set_var(QTestState *qts, const char *name, const void *val, size_t len)
{
    uint8_t buf[512];
    size_t n = strlen(name) + 1;

    memcpy(buf, name, n);
    memcpy(buf + n, val, len);
    return wlan_ioctl(qts, WLC_SET_VAR, true, buf, n + len, NULL, 0);
}

/* the next event, its framing checked. returns the event message, which ends in a zero ethertype after its data */
static const uint8_t *wlan_event(QTestState *qts, uint8_t *f, uint32_t type, uint32_t status)
{
    size_t len = wlan_unframe(f, usb_in(qts, WLAN_EP_IN, f, WLAN_FRAME_MAX), WLAN_DATA);
    const uint8_t *p = f + 16, *msg = p + EVT_HDR;

    g_assert_cmpuint(len, >=, EVT_HDR + EVT_MSG + 2);
    g_assert_cmphex(p[0] >> 4, ==, 2);
    g_assert_cmphex(lduw_be_p(p + 4 + 12), ==, 0x886c);
    g_assert_cmpuint(ldl_be_p(msg + 4), ==, type);
    g_assert_cmpuint(ldl_be_p(msg + 8), ==, status);
    g_assert_cmpuint(len, ==, EVT_HDR + EVT_MSG + ldl_be_p(msg + 20) + 2);
    g_assert_cmphex(lduw_be_p(p + len - 2), ==, 0);
    return msg;
}

static void wlan_escan(QTestState *qts, uint16_t action, uint16_t id)
{
    uint8_t params[80] = { 1 };

    stw_le_p(params + 4, action);
    stw_le_p(params + 6, id);
    g_assert_cmpint(wlan_set_var(qts, "escan", params, sizeof(params)), ==, 0);
}

static void wlan_join(QTestState *qts)
{
    uint8_t ssid[36] = { 9 };

    memcpy(ssid + 4, "Fourscore", 9);
    g_assert_cmpint(wlan_ioctl(qts, WLC_SET_SSID, true, ssid, sizeof(ssid), NULL, 0), ==, 0);
    qtest_clock_step(qts, WLAN_SETTLE_NS);
}

static QTestState *wlan_start(int *net)
{
    QTestState *qts;
    int sv[2];

    g_assert_cmpint(socketpair(PF_UNIX, SOCK_STREAM, 0, sv), ==, 0);
    qts = qtest_initf(WLAN_NIC_ARGS, sv[1]);
    close(sv[1]);
    *net = sv[0];
    wlan_boot(qts);
    return qts;
}

/* the chip is on the bus only while it is out of reset and both sides are ready */
static void test_wlan_lines(void)
{
    QTestState *qts = qtest_init(N42_ARGS " -nic none");

    g_assert_false(wlan_ready(qts));
    g_assert_false(wlan_attached(qts));
    wlan_lines(qts, true, true);
    g_assert_false(wlan_ready(qts));
    wlan_lines(qts, false, false);
    g_assert_false(wlan_ready(qts));
    wlan_connect(qts);
    wlan_lines(qts, false, false);
    g_assert_false(wlan_ready(qts));
    g_assert_false(wlan_attached(qts));
    wlan_connect(qts);
    qtest_system_reset(qts);
    g_assert_false(wlan_ready(qts));
    g_assert_false(wlan_attached(qts));
    qtest_quit(qts);
}

static uint32_t wlan_otp(QTestState *qts, uint32_t offset)
{
    uint8_t reply[16];

    g_assert_cmpint(usb_control(qts, WLAN_VENDOR_IN, 0x11, 0x0800 + offset, 0x1800, reply, 16), ==, 16);
    g_assert_cmphex(ldl_le_p(reply), ==, 0x11);
    g_assert_cmphex(ldl_le_p(reply + 4), ==, 0x18000800 + offset);
    return ldl_le_p(reply + 12);
}

/* the strings that name the module, which the driver picks its firmware by */
static void test_wlan_otp(void)
{
    QTestState *qts = qtest_init(N42_ARGS " -nic none");
    uint8_t otp[0x200];
    uint32_t first, end;

    wlan_connect(qts);
    first = wlan_otp(qts, 0x38) >> 3;
    end = wlan_otp(qts, 0x3a) >> 3;
    g_assert_cmpuint(first, <, end);
    g_assert_cmpuint(end, <=, sizeof(otp));
    for (uint32_t i = first; i < end; i += 2) {
        stw_le_p(otp + i, wlan_otp(qts, i));
    }
    g_assert_cmphex(otp[first], ==, 0x15);
    g_assert_cmpuint(first + 2 + otp[first + 1], <, end);
    g_assert_cmpstr((char *)otp + first + 4, ==, "s=B2");
    g_assert_cmpstr((char *)otp + first + 9, ==, "P=N41 V=u");
    /* past the end of the memory */
    g_assert_cmphex(wlan_otp(qts, 0x1ff), ==, 0);
    qtest_quit(qts);
}

static void test_wlan_download(void)
{
    QTestState *qts = qtest_init(N42_ARGS " -nic none");
    uint8_t image[3000];
    uint32_t v;

    wlan_connect(qts);
    g_assert_cmphex(wlan_loader(qts, 5, &v), ==, 0x4334);
    g_assert_cmpuint(v, ==, 3);
    g_assert_cmpuint(wlan_loader(qts, 0, &v), ==, 0);
    /* nothing to start yet */
    wlan_loader(qts, 2, &v);
    g_assert_cmphex(wlan_loader(qts, 5, &v), ==, 0x4334);

    memset(image, 0, sizeof(image));
    usb_out(qts, WLAN_EP_OUT, image, 1500);
    g_assert_cmpuint(wlan_loader(qts, 0, &v), ==, 2);

    wlan_connect(qts);
    wlan_image(image, sizeof(image));
    usb_out(qts, WLAN_EP_OUT, image, 1500);
    g_assert_cmpuint(wlan_loader(qts, 0, &v), ==, 1);
    g_assert_cmpuint(v, ==, 1500);
    usb_out(qts, WLAN_EP_OUT, image + 1500, 1500);
    g_assert_cmpuint(wlan_loader(qts, 0, &v), ==, 4);
    g_assert_cmpuint(v, ==, 3000);
    wlan_loader(qts, 2, &v);
    g_assert_cmphex(wlan_loader(qts, 5, &v), ==, 0xa123);

    /* a length no chip could hold */
    wlan_connect(qts);
    stl_le_p(image + 4, 0xffffffff);
    usb_out(qts, WLAN_EP_OUT, image, 1500);
    g_assert_cmpuint(wlan_loader(qts, 0, &v), ==, 2);
    qtest_quit(qts);
}

static void test_wlan_control(void)
{
    QTestState *qts = qtest_init(N42_ARGS " -nic none");
    uint8_t out[128], f[WLAN_FRAME_MAX], v[4] = { 1 };

    wlan_boot(qts);
    /* no question, no answer */
    g_assert_cmpint(usb_control(qts, WLAN_CLASS_IN, 0, 0, 0, f, 0x7fc), ==, USB_STALL);
    g_assert_cmpint(usb_in(qts, WLAN_EP_INTR, f, 64), ==, USB_NAK);

    g_assert_cmpint(wlan_ioctl(qts, WLC_GET_VAR, false, "ver", 4, out, sizeof(out)), ==, 0);
    out[sizeof(out) - 1] = 0;
    g_assert_nonnull(strstr((char *)out, "BCM4334"));
    g_assert_cmpint(wlan_ioctl(qts, WLC_GET_VAR, false, "cur_etheraddr", 14, out, 32), ==, 0);
    g_assert_cmpmem(out, 6, wlan_mac, 6);
    /* the driver sends without credits once this fails */
    g_assert_cmpint(wlan_set_var(qts, "tlv", v, sizeof(v)), ==, -23);
    qtest_quit(qts);
}

static void test_wlan_scan(void)
{
    uint8_t f[WLAN_FRAME_MAX];
    const uint8_t *data;
    int net;
    QTestState *qts = wlan_start(&net);

    wlan_escan(qts, 1, 0x1234);
    qtest_clock_step(qts, WLAN_SETTLE_NS);
    data = wlan_event(qts, f, EVT_ESCAN, 8) + EVT_MSG;
    g_assert_cmpuint(ldl_le_p(data), ==, ldl_be_p(data - EVT_MSG + 20));
    g_assert_cmpuint(ldl_le_p(data + 4), ==, 109);
    g_assert_cmphex(lduw_le_p(data + 8), ==, 0x1234);
    g_assert_cmpuint(lduw_le_p(data + 10), ==, 1);
    g_assert_cmpuint(ldl_le_p(data), ==, 12 + ldl_le_p(data + 12 + 4));
    g_assert_cmpmem(data + 12 + 8, 6, wlan_bssid, 6);
    g_assert_cmpmem(data + 12 + 19, 9, "Fourscore", 9);
    data = wlan_event(qts, f, EVT_ESCAN, 0) + EVT_MSG;
    g_assert_cmphex(lduw_le_p(data + 8), ==, 0x1234);
    g_assert_cmpuint(lduw_le_p(data + 10), ==, 0);

    /* an abort ends a running scan at once, and only a running one */
    wlan_escan(qts, 1, 7);
    wlan_escan(qts, 3, 7);
    wlan_event(qts, f, EVT_ESCAN, 4);
    wlan_escan(qts, 3, 7);
    qtest_clock_step(qts, WLAN_SETTLE_NS);
    g_assert_cmpint(usb_in(qts, WLAN_EP_IN, f, sizeof(f)), ==, USB_NAK);
    qtest_quit(qts);
    close(net);
}

/* ios stops the usb host while nothing moves, and the chip has to ask for it */
static void test_wlan_wake(void)
{
    const unsigned group = PIN_WLAN_WAKE / 32;
    const uint32_t bit = 1u << PIN_WLAN_WAKE % 32;
    uint8_t f[WLAN_FRAME_MAX];
    int net;
    QTestState *qts = wlan_start(&net);

    qtest_writel(qts, GPIO_PIN(PIN_WLAN_WAKE), PIN_EDGE_IRQ);
    qtest_writel(qts, GPIO_UNMASK(group), bit);
    wlan_escan(qts, 1, 1);
    /* the answer to the command may have asked already, because this host is slow */
    qtest_writel(qts, GPIO_STATUS(group), bit);
    qtest_clock_step(qts, MS_TO_NS(5));
    g_assert_cmphex(qtest_readl(qts, GPIO_STATUS(group)), ==, 0);
    qtest_clock_step(qts, WLAN_SETTLE_NS);
    g_assert_cmphex(qtest_readl(qts, GPIO_STATUS(group)), ==, bit);
    g_assert_cmphex(qtest_readl(qts, GPIO_PIN(PIN_WLAN_WAKE)) & 1, ==, 1);
    g_assert_true(aic_line(qts, GPIO_IRQ));
    qtest_writel(qts, GPIO_STATUS(group), bit);

    /* one of two events read: the line drops, and rises again once the bus has been quiet */
    wlan_event(qts, f, EVT_ESCAN, 8);
    g_assert_cmphex(qtest_readl(qts, GPIO_STATUS(group)), ==, bit);
    qtest_clock_step(qts, MS_TO_NS(5));
    g_assert_cmphex(qtest_readl(qts, GPIO_PIN(PIN_WLAN_WAKE)) & 1, ==, 1);
    wlan_event(qts, f, EVT_ESCAN, 0);
    qtest_clock_step(qts, MS_TO_NS(50));
    g_assert_cmphex(qtest_readl(qts, GPIO_PIN(PIN_WLAN_WAKE)) & 1, ==, 0);

    /* a chip that is off the bus does not ask */
    wlan_escan(qts, 1, 2);
    wlan_lines(qts, false, false);
    qtest_clock_step(qts, WLAN_SETTLE_NS);
    g_assert_cmphex(qtest_readl(qts, GPIO_PIN(PIN_WLAN_WAKE)) & 1, ==, 0);
    qtest_quit(qts);
    close(net);
}

/* a frame from the network, which arrives some time after the write */
static size_t wlan_receive(QTestState *qts, int net, const uint8_t *pkt, uint32_t len, uint8_t *f)
{
    uint32_t be = htonl(len);
    int got = USB_NAK;

    g_assert_cmpint(write(net, &be, 4), ==, 4);
    g_assert_cmpint(write(net, pkt, len), ==, len);
    for (int i = 0; i < 100 && got == USB_NAK; i++) {
        got = usb_in(qts, WLAN_EP_IN, f, WLAN_FRAME_MAX);
        g_usleep(1000);
    }
    return wlan_unframe(f, got, WLAN_DATA);
}

static void test_wlan_join_and_data(void)
{
    /* the second frame fills its usb packets to the end */
    static const uint32_t sizes[] = { 64, 1024 - 16 - 4 };
    uint8_t f[WLAN_FRAME_MAX], pkt[1024], wire[1024], bdc[4 + 4 + 1024];
    const uint8_t *msg;
    uint32_t be;
    int net;
    QTestState *qts = wlan_start(&net);

    wlan_join(qts);
    wlan_event(qts, f, 3, 0);
    wlan_event(qts, f, 7, 0);
    msg = wlan_event(qts, f, 16, 0);
    g_assert_cmphex(lduw_be_p(msg + 2) & 1, ==, 1);
    wlan_event(qts, f, 0, 0);

    for (size_t i = 0; i < ARRAY_SIZE(sizes); i++) {
        for (size_t j = 0; j < sizes[i]; j++) {
            pkt[j] = j * 7 + i;
        }
        memcpy(pkt, wlan_bssid, 6);
        memcpy(pkt + 6, wlan_mac, 6);
        /* one word of signalling before the frame */
        memset(bdc, 0, 8);
        bdc[0] = 0x20;
        bdc[3] = 1;
        memcpy(bdc + 8, pkt, sizes[i]);
        usb_out(qts, WLAN_EP_OUT, f, wlan_frame(f, WLAN_DATA, bdc, 8 + sizes[i]));
        g_assert_cmpint(recv(net, &be, 4, MSG_WAITALL), ==, 4);
        g_assert_cmpuint(ntohl(be), ==, sizes[i]);
        g_assert_cmpint(recv(net, wire, sizes[i], MSG_WAITALL), ==, sizes[i]);
        g_assert_cmpmem(wire, sizes[i], pkt, sizes[i]);

        memcpy(pkt, wlan_mac, 6);
        memcpy(pkt + 6, wlan_bssid, 6);
        g_assert_cmpuint(wlan_receive(qts, net, pkt, sizes[i], f), ==, 4 + sizes[i]);
        g_assert_cmpmem(f + 16 + 4, sizes[i], pkt, sizes[i]);
    }

    /* off the bus and back: the connection is kept, and so is the running firmware */
    wlan_lines(qts, false, false);
    wlan_attach(qts);
    g_assert_cmphex(wlan_loader(qts, 5, &be), ==, 0xa123);
    g_assert_cmpuint(wlan_receive(qts, net, pkt, 64, f), ==, 4 + 64);
    qtest_quit(qts);
    close(net);
}

/* damaged messages must be refused or ignored, and the chip must still answer afterwards */
static void test_wlan_bad_input(void)
{
    uint8_t f[WLAN_FRAME_MAX], msg[256], out[32];
    g_autoptr(GRand) rnd = g_rand_new_with_seed(4334);
    size_t len;
    int net;
    QTestState *qts = wlan_start(&net);

    wlan_join(qts);
    memset(msg, 0, sizeof(msg));
    /* too short for a bus header, and a length past the end */
    g_assert_cmpint(usb_control(qts, WLAN_CLASS_OUT, 0, 0, 0, msg, 8), ==, USB_STALL);
    len = wlan_frame(f, WLAN_CTL, msg, 32);
    stw_le_p(f + 4, 0xffff);
    stw_le_p(f + 2, wlan_sum(f));
    g_assert_cmpint(usb_control(qts, WLAN_CLASS_OUT, 0, 0, 0, f, len), ==, USB_STALL);
    usb_out(qts, WLAN_EP_OUT, f, len);
    f[2] ^= 1;
    g_assert_cmpint(usb_control(qts, WLAN_CLASS_OUT, 0, 0, 0, f, len), ==, USB_STALL);
    /* a signalling area longer than the frame, and an escan without its parameters */
    msg[3] = 0xff;
    usb_out(qts, WLAN_EP_OUT, f, wlan_frame(f, WLAN_DATA, msg, 64));
    g_assert_cmpint(wlan_set_var(qts, "escan", msg, 3), ==, 0);

    for (int i = 0; i < 400; i++) {
        static const char *const names[] = { "escan", "join", "event_msgs", "iscan", "iscanresults", "ver" };
        const char *name = names[g_rand_int_range(rnd, 0, ARRAY_SIZE(names))];
        size_t n = g_rand_int_range(rnd, 0, sizeof(msg) + 1);

        for (size_t j = 0; j < sizeof(msg); j++) {
            msg[j] = g_rand_int(rnd);
        }
        if (i % 4) {
            stl_le_p(msg, i % 2 ? WLC_SET_VAR : g_rand_int_range(rnd, 0, 300));
            stl_le_p(msg + 8, g_rand_int(rnd) & 2);
            strcpy((char *)msg + 16, name);
        }
        if (i % 8 == 0) {
            usb_out(qts, WLAN_EP_OUT, f, wlan_frame(f, WLAN_DATA, msg, n));
        } else {
            len = wlan_frame(f, WLAN_CTL, msg, n);
            usb_control(qts, WLAN_CLASS_OUT, 0, 0, 0, f, len);
        }
        usb_control(qts, WLAN_CLASS_IN, 0, 0, 0, f, 0x7fc);
    }
    wlan_boot(qts);
    g_assert_cmpint(wlan_ioctl(qts, WLC_GET_VAR, false, "cur_etheraddr", 14, out, 32), ==, 0);
    g_assert_cmpmem(out, 6, wlan_mac, 6);
    qtest_quit(qts);
    close(net);
}

int main(int argc, char **argv)
{
    g_test_init(&argc, &argv, NULL);

    qtest_add_func("/fourscore-n42/memory-map", test_memory_map);
    qtest_add_func("/fourscore-n42/aic/info", test_aic_info);
    qtest_add_func("/fourscore-n42/aic/event-masks", test_aic_event_masks);
    qtest_add_func("/fourscore-n42/aic/target-selects-core", test_aic_target_selects_core);
    qtest_add_func("/fourscore-n42/aic/ipi", test_aic_ipi);
    qtest_add_func("/fourscore-n42/aic/local-timer", test_aic_local_timer);
    qtest_add_func("/fourscore-n42/aic/nmi", test_aic_nmi);
    qtest_add_func("/fourscore-n42/iop/doorbells", test_iop_doorbells);
    qtest_add_func("/fourscore-n42/iop/start-stop", test_iop_start_stop);
    qtest_add_func("/fourscore-n42/pmgr/changes-complete", test_pmgr_changes_complete);
    qtest_add_func("/fourscore-n42/pmgr/watchdog", test_watchdog);
    qtest_add_func("/fourscore-n42/i2c/transfer", test_i2c_transfer);
    qtest_add_func("/fourscore-n42/i2c/irq", test_i2c_irq);
    qtest_add_func("/fourscore-n42/i2c/late-read-count", test_i2c_late_read_count);
    qtest_add_func("/fourscore-n42/i2c/nak", test_i2c_nak);
    qtest_add_func("/fourscore-n42/pmu/defaults", test_pmu_defaults);
    qtest_add_func("/fourscore-n42/pmu/pages", test_pmu_pages);
    qtest_add_func("/fourscore-n42/pmu/adc-interrupt", test_pmu_adc_interrupt);
    qtest_add_func("/fourscore-n42/pmu/clock", test_pmu_clock);
    qtest_add_func("/fourscore-n42/pmu/watchdog-is-fed", test_pmu_watchdog_is_fed);
    qtest_add_func("/fourscore-n42/pmu/restart", test_pmu_restart);
    qtest_add_func("/fourscore-n42/pmu/power-off", test_pmu_power_off);
    qtest_add_func("/fourscore-n42/gpio/pull-ups", test_gpio_pull_ups);
    qtest_add_func("/fourscore-n42/gpio/last-group", test_gpio_last_group);
    qtest_add_func("/fourscore-n42/accel/poses", test_accel_poses);
    qtest_add_func("/fourscore-n42/accel/fifo", test_accel_fifo);
    qtest_add_func("/fourscore-n42/spi/interrupts", test_spi_interrupts);
    qtest_add_func("/fourscore-n42/uart/ports", test_uart_ports);
    qtest_add_func("/fourscore-n42/uart/console", test_uart_console);
    qtest_add_func("/fourscore-n42/cdma/channels", test_cdma_channels);
    qtest_add_func("/fourscore-n42/cdma/feeds-spi", test_cdma_feeds_spi);
    qtest_add_func("/fourscore-n42/cdma/reports-halted", test_cdma_reports_halted);
    qtest_add_func("/fourscore-n42/ppn/identify", test_ppn_identify);
    qtest_add_func("/fourscore-n42/ppn/program-read-erase", test_ppn_program_read_erase);
    qtest_add_func("/fourscore-n42/ppn/slc", test_ppn_slc);
    qtest_add_func("/fourscore-n42/ppn/image", test_ppn_image);
    qtest_add_func("/fourscore-n42/ppn/boot-page", test_ppn_boot_page);
    qtest_add_func("/fourscore-n42/ppn/bad-block-table", test_ppn_bad_block_table);
    qtest_add_func("/fourscore-n42/fmi/sequencer", test_fmi_sequencer);
    qtest_add_func("/fourscore-n42/display/handoff", test_display_handoff);
    qtest_add_func("/fourscore-n42/bundle/reset-clears-gaps", test_bundle_reset_clears_gaps);
    qtest_add_func("/fourscore-n42/display/window", test_display_window);
    qtest_add_func("/fourscore-n42/display/window-placed", test_display_window_placed);
    qtest_add_func("/fourscore-n42/display/swap", test_display_swap);
    qtest_add_func("/fourscore-n42/display/interrupts", test_display_interrupts);
    qtest_add_func("/fourscore-n42/display/mmu", test_display_mmu);
    qtest_add_func("/fourscore-n42/display/mmu-bounds", test_display_mmu_bounds);
    qtest_add_func("/fourscore-n42/sgx/banks", test_sgx_banks);
    qtest_add_func("/fourscore-n42/sgx/power-up", test_sgx_power_up);
    qtest_add_func("/fourscore-n42/sgx/jobs", test_sgx_jobs);
    qtest_add_func("/fourscore-n42/sgx/waits", test_sgx_waits);
    qtest_add_func("/fourscore-n42/sgx/vulkan", test_sgx_vulkan);
    qtest_add_func("/fourscore-n42/sgx/stages", test_sgx_stages);
    qtest_add_func("/fourscore-n42/sgx/index-at-kick", test_sgx_index_at_kick);
    qtest_add_func("/fourscore-n42/sgx/ring-wrap", test_sgx_ring_wrap);
    qtest_add_func("/fourscore-n42/sgx/power-down", test_sgx_power_down);
    qtest_add_func("/fourscore-n42/sgx/bad-input", test_sgx_bad_input);
    qtest_add_func("/fourscore-n42/mipi/status", test_mipi_status);
    qtest_add_func("/fourscore-n42/backlight", test_backlight);
    qtest_add_func("/fourscore-n42/display/update-completes", test_display_update_completes);
    qtest_add_func("/fourscore-n42/audio/parts", test_audio_parts);
    qtest_add_func("/fourscore-n42/audio/volume", test_audio_volume);
    qtest_add_func("/fourscore-n42/audio/speaker-clock", test_audio_speaker_clock);
    qtest_add_func("/fourscore-n42/audio/record-clock", test_audio_record_clock);
    qtest_add_func("/fourscore-n42/ae2/doorbells", test_ae2_doorbells);
    qtest_add_func("/fourscore-n42/ae2/timer", test_ae2_timer);
    qtest_add_func("/fourscore-n42/ae2/start-stop", test_ae2_start_stop);
    qtest_add_func("/fourscore-n42/wlan/lines", test_wlan_lines);
    qtest_add_func("/fourscore-n42/wlan/otp", test_wlan_otp);
    qtest_add_func("/fourscore-n42/wlan/download", test_wlan_download);
    qtest_add_func("/fourscore-n42/wlan/control", test_wlan_control);
    qtest_add_func("/fourscore-n42/wlan/scan", test_wlan_scan);
    qtest_add_func("/fourscore-n42/wlan/wake", test_wlan_wake);
    qtest_add_func("/fourscore-n42/wlan/join-and-data", test_wlan_join_and_data);
    qtest_add_func("/fourscore-n42/wlan/bad-input", test_wlan_bad_input);
    qtest_add_func("/fourscore-n42/touch/download", test_touch_download);
    qtest_add_func("/fourscore-n42/touch/properties", test_touch_properties);
    qtest_add_func("/fourscore-n42/touch/frames", test_touch_frames);
    qtest_add_func("/fourscore-n42/touch/edge", test_touch_edge);
    qtest_add_func("/fourscore-n42/touch/reset", test_touch_reset);
    qtest_add_func("/fourscore-n42/buttons", test_buttons);
    qtest_add_func("/fourscore-n42/frame-clicks", test_frame_clicks);
    qtest_add_func("/fourscore-n42/remote-needs-a-code", test_remote_needs_a_code);
    qtest_add_func("/fourscore-n42/display/video-plane", test_display_video_plane);
    qtest_add_func("/fourscore-n42/vxd/messages", test_vxd_messages);
    qtest_add_func("/fourscore-n42/vxd/picture", test_vxd_picture);
    qtest_add_func("/fourscore-n42/vxd/reset", test_vxd_reset);
    qtest_add_func("/fourscore-n42/vxd/bad-input", test_vxd_bad_input);
    qtest_add_func("/fourscore-n42/scaler/turns", test_scaler_turns);
    qtest_add_func("/fourscore-n42/scaler/range", test_scaler_range);
    qtest_add_func("/fourscore-n42/scaler/through-dart", test_scaler_through_dart);
    qtest_add_func("/fourscore-n42/scaler/bad-input", test_scaler_bad_input);

    return g_test_run();
}
