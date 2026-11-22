/*
 * fourscore s5l8930 h2fmi nand controller and the iphone 4 nand array
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_ARM_S5L8930_FMI_H
#define HW_ARM_S5L8930_FMI_H

#include "hw/core/sysbus.h"
#include "system/block-backend.h"
#include "hw/arm/s5l8930/cdma.h"
#include "qom/object.h"

#define TYPE_S5L8930_FMI "s5l8930-fmi"
OBJECT_DECLARE_SIMPLE_TYPE(S5L8930FMIState, S5L8930_FMI)

#define S5L8930_FMI_BUSES        2
#define S5L8930_FMI_BUS_SIZE     0x100000
#define S5L8930_FMI_PINS         8

/*
 * geometry of the emulated part (docs/nand-a4.md section 3.3): four samsung
 * EC D7 94 72 chips, two per bus on pins 0 and 1, 4152 blocks of 128 pages of
 * 8 kib. only 10 metadata bytes per page are visible through the controller.
 */
#define NAND_MAX_CHIPS_PER_BUS   4
#define NAND_CHIPS               (S5L8930_FMI_BUSES * NAND_MAX_CHIPS_PER_BUS)
#define NAND_BLOCKS              4152
#define NAND_PAGES_PER_BLOCK     128
#define NAND_PAGES_PER_CHIP      (NAND_BLOCKS * NAND_PAGES_PER_BLOCK)
#define NAND_PAGE_BYTES          8192
#define NAND_META_BYTES          10
#define NAND_SECTORS_PER_PAGE    (NAND_PAGE_BYTES / 1024)
#define NAND_ID_BYTES            8
/* boot pages hold 0x600 raw bytes, moved by pio as three 512 byte sectors */
#define NAND_BOOT_PAGE_BYTES     0x600
#define NAND_BOOT_SECTOR_BYTES   0x200

/*
 * backing file record per page: 1 flag byte (1 = programmed, anything else
 * erased, so a sparse hole is an erased page), 8192 data bytes, 12 metadata
 * bytes of which 10 are stored, 3 pad bytes. record (chip c, row r) sits at
 * (c * NAND_PAGES_PER_CHIP + r) * NAND_RECORD_BYTES. tools/fourscore_tools
 * writes the same layout.
 */
#define NAND_RECORD_BYTES        8208
#define NAND_RECORD_FLAG         0
#define NAND_RECORD_DATA         1
#define NAND_RECORD_META         (1 + NAND_PAGE_BYTES)
#define NAND_FLAG_PROGRAMMED     0x01

typedef enum {
    FMI_MODE_IDLE,
    FMI_MODE_ID,
    FMI_MODE_READ,
    FMI_MODE_WRITE,
} FMIMode;

typedef struct S5L8930FMIBus {
    struct S5L8930FMIState *fmi;
    int index;
    MemoryRegion iomem;
    qemu_irq irq;

    uint32_t page_cfg;
    uint32_t xfer_ctrl;
    uint32_t events;
    uint32_t event_en;
    uint32_t sector_cfg;
    uint32_t cmd_enable;
    uint32_t timing;
    uint32_t ce_mask;
    uint32_t trigger;
    uint32_t cmd;
    uint32_t addr0;
    uint32_t addr1;
    uint32_t naddr;
    uint32_t poll_delay;
    uint32_t poll_en;
    uint32_t done;
    uint32_t status_byte;
    uint32_t poll_cmp;
    uint32_t ecc_cfg;
    uint32_t ecc_summary;
    uint32_t reg_80014;

    FMIMode mode;
    int chip;              /* physical chip index of the latched page, or -1 */
    uint32_t row;
    /* row of the read command last sent to each pin; the driver starts reads on
     * several pins and then selects them one by one to pull the data out */
    uint32_t pin_row[NAND_MAX_CHIPS_PER_BUS];
    bool pin_row_valid[NAND_MAX_CHIPS_PER_BUS];
    uint8_t page[NAND_PAGE_BYTES];
    uint8_t meta[NAND_META_BYTES];
    uint32_t data_pos;
    uint32_t data_len;
    uint32_t meta_pos;
    uint32_t meta_len;
    bool xfer_active;
    uint32_t ecc_fifo[NAND_SECTORS_PER_PAGE];
    uint32_t ecc_pos;
    bool page_loaded;
    bool page_programmed;
    uint32_t boot_pos;
} S5L8930FMIBus;

struct S5L8930FMIState {
    SysBusDevice parent_obj;

    S5L8930FMIBus bus[S5L8930_FMI_BUSES];
    BlockBackend *blk;
    S5L8930CDMAState *cdma;
    uint8_t chip_id[NAND_ID_BYTES];
    /* reported id, byte 0 in the low bits, and how many pins per bus are populated */
    uint64_t chip_id_prop;
    uint8_t chips_per_bus;
    /* logs every register access; for bring up against new firmware */
    bool debug;
    bool trace_pages;
};

/* registers the data and metadata fifos of both buses with the dma engine */
void s5l8930_fmi_connect_cdma(S5L8930FMIState *s, S5L8930CDMAState *cdma);

#endif
