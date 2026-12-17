/*
 * fourscore s5l8930 (apple a4) system on chip
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_ARM_S5L8930_H
#define HW_ARM_S5L8930_H

#include "hw/core/sysbus.h"
#include "target/arm/cpu.h"
#include "hw/arm/s5l8930/iotrace.h"
#include "hw/arm/s5l8930/pmgr.h"
#include "hw/arm/s5l8930/vic.h"
#include "hw/arm/s5l8930/spi.h"
#include "hw/arm/s5l8930/i2s.h"
#include "hw/arm/s5l8930/chipid.h"
#include "hw/arm/s5l8930/i2c.h"
#include "hw/arm/s5l8930/displaypipe.h"
#include "hw/arm/s5l8930/dart.h"
#include "hw/arm/s5l8930/cdma.h"
#include "hw/arm/s5l8930/fmi.h"
#include "hw/arm/s5l8930/uart.h"
#include "hw/arm/s5l8930/sgx535.h"
#include "hw/arm/s5l8930/vxd375.h"
#include "hw/arm/s5l8930/m2scaler.h"
#include "qom/object.h"

#define TYPE_S5L8930 "s5l8930"
OBJECT_DECLARE_SIMPLE_TYPE(S5L8930State, S5L8930)

/* addresses come from the securerom literal pool and DeviceTree.n90ap */
#define S5L8930_ROM_BASE        0x00000000
#define S5L8930_ROM_SIZE        0x00010000
#define S5L8930_DRAM_BASE       0x40000000
/* dram appears a second time at physical address plus 0x80000000; the kernel hands the iop its
 * message buffers by these addresses (0xc157b000 is dram 0x4157b000) and every bus master uses them */
#define S5L8930_DRAM_ALIAS_BASE 0xc0000000
#define S5L8930_SRAM_BASE       0x84000000
#define S5L8930_SRAM_SIZE       0x00040000
#define S5L8930_IO_LOW_BASE     0x80000000
#define S5L8930_IO_LOW_SIZE     0x0a000000
#define S5L8930_IO_HIGH_BASE    0xbf000000
#define S5L8930_IO_HIGH_SIZE    0x01000000
#define S5L8930_PMGR_BASE       0xbf100000
#define S5L8930_VIC_BASE        0xbf200000
#define S5L8930_CHIPID_BASE     0xbf500000
#define S5L8930_TIMER0_IRQ      6
#define S5L8930_DISPLAYPIPE_BASE 0x89000000
#define S5L8930_CDMA_BASE       0x87000000
#define S5L8930_CDMA_AES_BASE   0x87800000
#define S5L8930_FMI_BASE(n)     (0x81200000 + (n) * 0x100000)
#define S5L8930_FMI_IRQ(n)      (0x22 + (n))
#define S5L8930_DISPLAYPIPE_IRQ 42
#define S5L8930_CLCD_IRQ        41
#define S5L8930_CLCD_BASE       0x89200000
/* dart1 fronts jpeg, isp and venc; dart2 fronts clcd (stream 0), rgbout and the scaler */
#define S5L8930_DART_BASE(n)    ((n) == 1 ? 0x88d00000 : 0x89d00000)
#define S5L8930_NUM_DART        2
#define S5L8930_CLCD_DART       1
#define S5L8930_CLCD_DART_SID   0
#define S5L8930_DSIM_BASE       0x89500000
#define S5L8930_DSIM_IRQ        40
#define S5L8930_GPIO_BASE       0xbfa00000
#define S5L8930_IOP_BASE        0x86300000
#define S5L8930_IOP_AUX_BASE    0xbf300000
/* line 3 of both vics is the soft interrupt doorbell between the cores */
#define S5L8930_IOP_DOORBELL_LINE 3
#define S5L8930_GPIO_IRQ        116
#define S5L8930_TIMER1_IRQ      5
#define S5L8930_SPI_BASE(n)     (0x82000000 + (n) * 0x100000)
#define S5L8930_SPI_IRQ(n)      (29 + (n))
#define S5L8930_NUM_SPI         5
#define S5L8930_UART_BASE(n)    (0x82500000 + (n) * 0x100000)
#define S5L8930_UART_IRQ(n)     (22 + (n))
#define S5L8930_NUM_UART        7
#define S5L8930_I2C_BASE(n)     (0x83200000 + (n) * 0x100000)
#define S5L8930_I2C_IRQ(n)      (19 + (n))
#define S5L8930_NUM_I2C         3
#define S5L8930_I2S_BASE(n)     (0x84500400 + (n) * 0x1000)
#define S5L8930_NUM_I2S         3
#define S5L8930_PMU_I2C_BUS     0
#define S5L8930_PMU_I2C_ADDR    0x74
#define S5L8930_PMU_GPIO_PIN    13
/* audio parts on i2c0, addresses from the n90 device tree */
#define S5L8930_AUDIO_I2C_BUS   0
#define S5L8930_MIKEY_I2C_ADDR  0x39
/* device tree /arm-io/i2c0/mikey interrupts, an event of the pmu */
#define S5L8930_MIKEY_PMU_EVENT 0x17
#define S5L8930_CODEC_I2C_ADDR  0x4a
/* lis331dlh accelerometer, device tree /arm-io/i2c2/accelerometer */
#define S5L8930_ACCEL_I2C_BUS   2
#define S5L8930_ACCEL_I2C_ADDR  0x19
/* sdio host of the bcm4329 wi-fi chip, device tree /arm-io/sdio */
#define S5L8930_SDIO_BASE       0x80000000
#define S5L8930_SDIO_IRQ        38
/* powervr sgx535, device tree /arm-io/sgx; it has its own mmu instead of a dart */
#define S5L8930_SGX_BASE        0x85100000
#define S5L8930_SGX_IRQ         47
/* msvdx video decoder, device tree /arm-io/vxd; it has its own mmu instead of a dart */
#define S5L8930_VXD_BASE        0x85000000
#define S5L8930_VXD_IRQ         48
/* m2 scaler, device tree /arm-io/scaler; it reads and writes through stream 2 of dart2 */
#define S5L8930_M2SCALER_BASE   0x89300000
#define S5L8930_M2SCALER_IRQ    11
#define S5L8930_M2SCALER_DART_SID 2

#define S5L8930_MAX_SHARED_IRQS 64

/* catch all windows sit below every real device model */
#define S5L8930_IOTRACE_PRIORITY (-1000)

enum {
    S5L8930_IOTRACE_LOW,
    S5L8930_IOTRACE_HIGH,
    S5L8930_IOTRACE_COUNT,
};

struct S5L8930State {
    DeviceState parent_obj;

    ARMCPU cpu;
    MemoryRegion rom;
    /* the iop, and the interrupt sources that feed both its vic and the application vic */
    DeviceState *iop;
    DeviceState *gpio;
    DeviceState *shared_split[S5L8930_MAX_SHARED_IRQS];
    int shared_line[S5L8930_MAX_SHARED_IRQS];
    int shared_count;
    MemoryRegion sram;
    MemoryRegion dram_alias;
    S5L8930IOTraceState iotrace[S5L8930_IOTRACE_COUNT];
    S5L8930PMGRState pmgr;
    S5L8930VICState vic;
    S5L8930ChipIDState chipid;
    S5L8930I2CState i2c[S5L8930_NUM_I2C];
    S5L8930DisplayPipeState displaypipe;
    /* dart[0] is dart1, dart[1] is dart2 */
    S5L8930DartState dart[S5L8930_NUM_DART];
    S5L8930CDMAState cdma;
    S5L8930FMIState fmi;
    S5L8930SPIState spi[S5L8930_NUM_SPI];
    S5L8930I2SState i2s[S5L8930_NUM_I2S];
    S5L8930SGXState sgx;
    S5L8930VXDState vxd;
    S5L8930M2ScalerState m2scaler;

    /* provided by the board so ram size stays a machine property */
    MemoryRegion *dram;
    char *skin_layout;
    /* host audio backend id for the speaker path (i2s0); NULL keeps it silent */
    char *audiodev;
    /* web remote port (0 for none) and the file holding its access code */
    uint16_t remote_port;
    char *remote_token_file;
};

/* loads the securerom image into the rom region; returns false and sets errp on failure */
/* returns the vic input line for a device tree interrupt number */
qemu_irq s5l8930_irq(S5L8930State *s, unsigned n);

bool s5l8930_load_securerom(S5L8930State *s, const char *filename, Error **errp);

#endif
