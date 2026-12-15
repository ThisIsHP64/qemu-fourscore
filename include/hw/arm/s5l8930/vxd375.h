/*
 * fourscore s5l8930 vxd375 (msvdx) video decoder
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_ARM_S5L8930_VXD375_H
#define HW_ARM_S5L8930_VXD375_H

#include "hw/core/sysbus.h"
#include "qom/object.h"

#define TYPE_S5L8930_VXD "s5l8930-vxd375"
OBJECT_DECLARE_SIMPLE_TYPE(S5L8930VXDState, S5L8930_VXD)

/* the device tree window is 1 mb; the driver touches only the first 16 kb */
#define S5L8930_VXD_SIZE        0x100000
#define S5L8930_VXD_REG_SIZE    0x4000
#define S5L8930_VXD_REGS        (S5L8930_VXD_REG_SIZE / 4)

/* shared ram between the host and the firmware, ring offsets count words from its start */
#define VXD_COMMS_BASE          0x2000
#define VXD_COMMS_END           0x3000

/* decode side state (vxd375-render.c), not migrated: decoding restarts at the next idr picture */
typedef struct VXDRenderState VXDRenderState;

struct S5L8930VXDState {
    SysBusDevice parent_obj;

    MemoryRegion iomem;
    qemu_irq irq;
    uint32_t regs[S5L8930_VXD_REGS];
    /* raw interrupt status (0x608); the enable register 0x610 decides what reaches the line */
    uint32_t int_status;
    /* the firmware is "running" between the start write and the next reset */
    bool running;
    /* counters for the debugger and the tests */
    uint32_t kicks;
    uint32_t messages;
    uint32_t renders;
    uint32_t replies_dropped;
    uint32_t pictures;
    uint32_t decode_errors;
    VXDRenderState *render;
    /* command buffer capture (vxd375-dump.c), off unless the dump property names a file */
    char *dump_path;
    uint32_t dump_chase;
    FILE *dump_file;
    bool dump_failed;
};

/* the core's own mmu: two level, 4 kb pages, page directory physical address in 0x694 */
bool s5l8930_vxd_translate(uint32_t pd, uint32_t dva, hwaddr *pa);
/* reads through the mmu of page directory pd; returns the bytes read before the first unmapped page */
uint32_t s5l8930_vxd_read(uint32_t pd, uint32_t dva, void *buf, uint32_t len);
/* writes through the same mmu; returns the bytes written before the first unmapped page */
uint32_t s5l8930_vxd_write(uint32_t pd, uint32_t dva, const void *buf, uint32_t len);
/*
 * reads kernel virtual memory through the cpu's current translation; used for the in-kernel
 * decoder object that the vxd kernel patch places in word 3 of each render message. returns the
 * bytes read before the first unmapped page
 */
uint32_t s5l8930_vxd_read_kernel(uint32_t va, void *buf, uint32_t len);

/* decodes the picture a render message describes into its output surface (vxd375-render.c) */
void s5l8930_vxd_render(S5L8930VXDState *s, const uint32_t *msg, uint32_t words);
/* drops the host decoder and every picture it holds */
void s5l8930_vxd_render_reset(S5L8930VXDState *s);

/* appends a to-firmware message and the memory its command buffer points at to the dump file */
void s5l8930_vxd_dump_message(S5L8930VXDState *s, const uint32_t *msg, uint32_t words);
void s5l8930_vxd_dump_close(S5L8930VXDState *s);

#endif
