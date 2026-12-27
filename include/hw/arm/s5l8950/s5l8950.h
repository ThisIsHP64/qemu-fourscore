/*
 * fourscore s5l8950x (apple a6) soc
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_ARM_S5L8950_H
#define HW_ARM_S5L8950_H

#include "hw/core/qdev.h"
#include "hw/arm/s5l8930/cdma.h"
#include "hw/arm/s5l8930/displaypipe.h"
#include "hw/arm/s5l8930/iotrace.h"
#include "hw/arm/s5l8930/spi.h"
#include "hw/arm/s5l8950/aic.h"
#include "hw/arm/s5l8950/fmi-ppn.h"
#include "hw/arm/s5l8950/i2c.h"
#include "hw/arm/s5l8950/iop.h"
#include "hw/arm/s5l8950/pmgr.h"
#include "hw/arm/s5l8950/regs.h"
#include "hw/arm/s5l8950/sgx543.h"
#include "qom/object.h"
#include "target/arm/cpu.h"

#define TYPE_S5L8950 "s5l8950"
OBJECT_DECLARE_SIMPLE_TYPE(S5L8950State, S5L8950)

#define S5L8950_NUM_CPUS        2
#define S5L8950_TIMEBASE_HZ     24000000

#define S5L8950_DRAM_BASE       0x80000000
/* a core leaves reset at address 0, where the first page of dram appears */
#define S5L8950_RESET_PAGE      0x00000000
#define S5L8950_RESET_PAGE_SIZE 0x1000

/* every peripheral; what has no model yet is logged under -d unimp */
#define S5L8950_IO_BASE         0x30000000
#define S5L8950_IO_SIZE         0x10000000
#define S5L8950_IOTRACE_PRIORITY (-1000)

#define S5L8950_PMGR_BASE       0x3f100000
#define S5L8950_AIC_BASE        0x3f200000
#define S5L8950_IOP_BASE        0x3f300000

#define S5L8950_NUM_UART        7
#define S5L8950_UART_BASE(n)    (0x32500000 + (n) * 0x100000)
#define S5L8950_UART_IRQ(n)     (21 + (n))
/* the port the device tree marks boot-console */
#define S5L8950_CONSOLE_UART    6

/* the spi ports of the board: the touch controller on 1 and the audio codec on 3 */
#define S5L8950_NUM_SPI         4
#define S5L8950_SPI_BASE(n)     (0x32000000 + (n) * 0x100000)
#define S5L8950_SPI_IRQ(n)      (28 + (n))

#define S5L8950_NUM_I2C         3
#define S5L8950_I2C_BASE(n)     (0x33200000 + (n) * 0x100000)
#define S5L8950_I2C_IRQ(n)      (18 + (n))

#define S5L8950_CDMA_BASE       0x37000000
#define S5L8950_CDMA_AES_BASE   0x37800000
#define S5L8950_CDMA_IRQ_BASE   50

#define S5L8950_FMI_BASE(n)     (0x31200000 + (n) * 0x100000)
#define S5L8950_FMI_IRQ(n)      (33 + (n))

#define S5L8950_GPIO_BASE       0x3fa00000
#define S5L8950_GPIO_IRQ        119
#define S5L8950_GPIO_GROUPS     8

/* the touch controller: its spi port, and its gpio pins as port * 8 + pin */
#define S5L8950_TOUCH_SPI       1
#define S5L8950_TOUCH_CS_PIN    49
#define S5L8950_TOUCH_IRQ_PIN   201
#define S5L8950_TOUCH_RESET_PIN 231

/* the panel's timing block (clcd), a dither window beside it, and the pipe that composes and scans out */
#define S5L8950_CLCD_BASE       0x39200000
#define S5L8950_CLCD_IRQ        42
#define S5L8950_CLCD_WINDOW_BASE 0x39300000
#define S5L8950_DISPLAYPIPE_BASE 0x3a100000
#define S5L8950_DISPLAYPIPE_IRQ 43

#define S5L8950_SGX_BASE        0x35100000
#define S5L8950_SGX_IRQ         49

#define S5L8950_DSIM_BASE       0x39500000
#define S5L8950_DSIM_IRQ        41
#define S5L8950_DSIM_PHY_BASE   0x3f110000

/* carries backlight levels. its transfers start with bit 0 of the words at 0x10, 0x20, and 0x40 */
#define S5L8950_DWI_BASE        0x3f700000
#define S5L8950_DWI_GO          ((1u << (0x10 / 4)) | (1u << (0x20 / 4)) | (1u << (0x40 / 4)))

struct S5L8950State {
    DeviceState parent_obj;

    ARMCPU cpu[S5L8950_NUM_CPUS];
    S5L8930IOTraceState iotrace;
    S5L8950AICState aic;
    S5L8950PMGRState pmgr;
    S5L8950IOPState iop;
    S5L8930CDMAState cdma;
    S5L8950FMIState fmi;
    S5L8930SPIState spi[S5L8950_NUM_SPI];
    S5L8950I2CState i2c[S5L8950_NUM_I2C];
    S5L8930DisplayPipeState displaypipe;
    S5L8950SGXState sgx;
    S5L8950RegsState clcd_window;
    S5L8950RegsState dsim_phy;
    S5L8950RegsState dwi;
    DeviceState *gpio;

    char *skin_layout;
    char *remote_token_file;
    uint16_t remote_port;

    MemoryRegion *dram;
    MemoryRegion reset_page;
};

/* interrupt input n of the interrupt controller */
qemu_irq s5l8950_irq(S5L8950State *s, unsigned n);

#endif
