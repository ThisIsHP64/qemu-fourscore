/*
 * fourscore s5l8930 samsung mipi dsi master with the iphone 4 "pinot" panel
 *
 * register layout and handshakes follow openiboot plat-a4/mipi_dsim.c and its
 * hardware/mipi_dsim.h. the link has no timing: pll lock, lane stop state and
 * hs ready are reported as soon as firmware requests them. the attached panel
 * answers generic read requests with its id block, which the boot chain uses to
 * pick gamma tables and the power on sequence.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "qemu/fifo32.h"
#include "migration/vmstate.h"
#include "hw/core/irq.h"
#include "hw/core/sysbus.h"
#include "hw/core/qdev-properties.h"
#include "qom/object.h"

#define TYPE_S5L8930_DSIM "s5l8930-dsim"
OBJECT_DECLARE_SIMPLE_TYPE(S5L8930DSIMState, S5L8930_DSIM)

#define DSIM_SIZE        0x1000
#define DSIM_REGS        (0x60 / 4)

#define DSIM_STATUS      0x00
#define DSIM_CLKCTRL     0x08
#define DSIM_ESCMODE     0x14
#define DSIM_INTSRC      0x2c
#define DSIM_INTMSK      0x30
#define DSIM_PKTHDR      0x34
#define DSIM_PAYLOAD     0x38
#define DSIM_RXFIFO      0x3c
#define DSIM_FIFOCTRL    0x44
#define DSIM_PLLCTRL     0x4c

#define STATUS_DATA_STOP_ALL 0xf
#define STATUS_STOP          (1u << 8)
#define STATUS_ULPS          (1u << 9)
#define STATUS_DATA_ULPS_ALL (0xfu << 4)
#define STATUS_HS_READY      (1u << 10)
#define ESC_ULPS_ENTER       ((1u << 1) | (1u << 3))
#define ESC_ULPS_EXIT        ((1u << 0) | (1u << 2))
#define STATUS_SWRST         (1u << 20)
#define STATUS_PLL_STABLE    (1u << 31)
#define CLKCTRL_HS_CLK       (1u << 31)
#define PLLCTRL_ENABLE       (1u << 23)
#define FIFOCTRL_TX_EMPTY    (1u << 22)
#define FIFOCTRL_RX_EMPTY    (1u << 24)
#define INTSRC_RX_DATA_DONE  (1u << 18)

/* dsi data types the boot chain issues to read from the panel */
#define DT_GENERIC_READ_1    0x14
#define DT_DCS_READ          0x06
#define DT_LONG_READ_RESP    0x1a

#define PANEL_ID_BYTES       15
#define RX_FIFO_WORDS        16

struct S5L8930DSIMState {
    SysBusDevice parent_obj;

    MemoryRegion iomem;
    qemu_irq irq;
    uint32_t regs[DSIM_REGS];
    Fifo32 rx;
    uint8_t panel_id[PANEL_ID_BYTES];
    uint64_t panel_id_prop;
};

static void dsim_update_irq(S5L8930DSIMState *s)
{
    qemu_set_irq(s->irq, (s->regs[DSIM_INTSRC / 4] & ~s->regs[DSIM_INTMSK / 4]) != 0);
}

/* queues a long read response: header word, then the payload packed little endian */
static void dsim_respond(S5L8930DSIMState *s, const uint8_t *data, unsigned len)
{
    fifo32_reset(&s->rx);
    fifo32_push(&s->rx, DT_LONG_READ_RESP | (len << 8));
    for (unsigned i = 0; i < len; i += 4) {
        uint32_t w = 0;

        for (unsigned j = 0; j < 4 && i + j < len; j++) {
            w |= (uint32_t)data[i + j] << (8 * j);
        }
        fifo32_push(&s->rx, w);
    }
    s->regs[DSIM_INTSRC / 4] |= INTSRC_RX_DATA_DONE;
    dsim_update_irq(s);
}

static void dsim_packet(S5L8930DSIMState *s, uint32_t hdr)
{
    uint8_t dt = hdr & 0xff;

    if (dt == DT_GENERIC_READ_1 || dt == DT_DCS_READ) {
        dsim_respond(s, s->panel_id, PANEL_ID_BYTES);
    }
}

static uint64_t dsim_read(void *opaque, hwaddr offset, unsigned size)
{
    S5L8930DSIMState *s = opaque;
    uint32_t v;

    switch (offset) {
    case DSIM_STATUS:
        /* lanes sit in ulps while entry is requested and exit is not, else in stop state */
        if ((s->regs[DSIM_ESCMODE / 4] & ESC_ULPS_ENTER) &&
            !(s->regs[DSIM_ESCMODE / 4] & ESC_ULPS_EXIT)) {
            v = STATUS_ULPS | STATUS_DATA_ULPS_ALL | STATUS_SWRST;
        } else {
            v = STATUS_DATA_STOP_ALL | STATUS_STOP | STATUS_SWRST;
        }
        if (s->regs[DSIM_CLKCTRL / 4] & CLKCTRL_HS_CLK) {
            v |= STATUS_HS_READY;
        }
        if (s->regs[DSIM_PLLCTRL / 4] & PLLCTRL_ENABLE) {
            v |= STATUS_PLL_STABLE;
        }
        return v;
    case DSIM_FIFOCTRL:
        return s->regs[offset / 4] | FIFOCTRL_TX_EMPTY |
               (fifo32_is_empty(&s->rx) ? FIFOCTRL_RX_EMPTY : 0);
    case DSIM_RXFIFO:
        return fifo32_is_empty(&s->rx) ? 0 : fifo32_pop(&s->rx);
    default:
        if (offset < DSIM_REGS * 4) {
            return s->regs[offset / 4];
        }
        qemu_log_mask(LOG_UNIMP, "s5l8930-dsim: read 0x%03" HWADDR_PRIx "\n", offset);
        return 0;
    }
}

static void dsim_write(void *opaque, hwaddr offset, uint64_t value, unsigned size)
{
    S5L8930DSIMState *s = opaque;
    uint32_t v = value;

    switch (offset) {
    case DSIM_INTSRC:
        s->regs[offset / 4] &= ~v;
        dsim_update_irq(s);
        return;
    case DSIM_INTMSK:
        s->regs[offset / 4] = v;
        dsim_update_irq(s);
        return;
    case DSIM_PKTHDR:
        dsim_packet(s, v);
        return;
    case DSIM_PAYLOAD:
        /* long writes carry panel init sequences; the emulated panel needs none */
        return;
    default:
        if (offset < DSIM_REGS * 4) {
            s->regs[offset / 4] = v;
            return;
        }
        qemu_log_mask(LOG_UNIMP, "s5l8930-dsim: write 0x%03" HWADDR_PRIx " = 0x%08x\n",
                      offset, v);
    }
}

static const MemoryRegionOps dsim_ops = {
    .read = dsim_read,
    .write = dsim_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};

static void dsim_reset_hold(Object *obj, ResetType type)
{
    S5L8930DSIMState *s = S5L8930_DSIM(obj);

    memset(s->regs, 0, sizeof(s->regs));
    fifo32_reset(&s->rx);
}

static void dsim_realize(DeviceState *dev, Error **errp)
{
    S5L8930DSIMState *s = S5L8930_DSIM(dev);

    /* the first 8 id bytes come from the property; the rest of the block reads zero */
    memset(s->panel_id, 0, sizeof(s->panel_id));
    for (int i = 0; i < 8; i++) {
        s->panel_id[i] = s->panel_id_prop >> (8 * i);
    }
}

static void dsim_init(Object *obj)
{
    S5L8930DSIMState *s = S5L8930_DSIM(obj);

    memory_region_init_io(&s->iomem, obj, &dsim_ops, s, "s5l8930-dsim", DSIM_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->iomem);
    sysbus_init_irq(SYS_BUS_DEVICE(obj), &s->irq);
    fifo32_create(&s->rx, RX_FIFO_WORDS);
}

static void dsim_finalize(Object *obj)
{
    fifo32_destroy(&S5L8930_DSIM(obj)->rx);
}

static const Property dsim_properties[] = {
    /*
     * panel id block, byte 0 in the low bits. bytes 0 and 1 form the high half of
     * the id; byte 3 bit 3 selects a black default colour; byte 5 is backlight cal.
     */
    DEFINE_PROP_UINT64("panel-id", S5L8930DSIMState, panel_id_prop, 0x000080000bc401a2ULL),
};

static const VMStateDescription dsim_vmstate = {
    .name = TYPE_S5L8930_DSIM,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32_ARRAY(regs, S5L8930DSIMState, DSIM_REGS),
        VMSTATE_FIFO32(rx, S5L8930DSIMState),
        VMSTATE_END_OF_LIST()
    },
};

static void dsim_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    ResettableClass *rc = RESETTABLE_CLASS(klass);

    dc->realize = dsim_realize;
    rc->phases.hold = dsim_reset_hold;
    device_class_set_props(dc, dsim_properties);
    dc->vmsd = &dsim_vmstate;
    dc->user_creatable = false;
}

static const TypeInfo dsim_info = {
    .name = TYPE_S5L8930_DSIM,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(S5L8930DSIMState),
    .instance_init = dsim_init,
    .instance_finalize = dsim_finalize,
    .class_init = dsim_class_init,
};

static void dsim_register_types(void)
{
    type_register_static(&dsim_info);
}

type_init(dsim_register_types)
