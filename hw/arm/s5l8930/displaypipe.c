/*
 * fourscore s5l8930 display pipe (clcd) scanout
 *
 * the display pipe composites up to two windows from dram onto the 640x960
 * panel. per window registers, as programmed by iboot and by openiboot's
 * plat-a4/clcd.c createWindow():
 *   +0x40 control: bit 0 enable, bits 11:8 format (0 xrgb8888, 4 rgb565)
 *   +0x44 framebuffer physical address
 *   +0x48 stride in bytes (low 6 bits are flags)
 *   +0x60 size: width << 16 | height
 * window a lives at 0x4000 and window b at 0x5000. everything else (timing,
 * blend and underrun colour) is stored but does not affect the emulated panel.
 * the panel is redrawn from guest memory on every refresh; dirty tracking is a
 * performance phase concern. scanout reads through the system bus, as the real
 * dma engine does.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "qapi/error.h"
#include "migration/vmstate.h"
#include "hw/core/irq.h"
#include "system/address-spaces.h"
#include "ui/pixel_ops.h"
#include "hw/arm/s5l8930/displaypipe.h"

#define WIN_BASE(n)     (0x4000 + (n) * 0x1000)
#define WIN_CTRL        0x40
#define WIN_ADDR        0x44
#define WIN_STRIDE      0x48
#define WIN_SIZE        0x60
#define WIN_ENABLE      (1u << 0)
#define WIN_FMT_SHIFT   8
#define WIN_FMT_MASK    0xf
#define WIN_FMT_XRGB    0
#define WIN_FMT_RGB565  4
#define NUM_WINDOWS     2

static uint32_t dp_reg(S5L8930DisplayPipeState *s, hwaddr off)
{
    return s->regs[off / 4];
}

static void dp_draw_window(S5L8930DisplayPipeState *s, int n, DisplaySurface *ds)
{
    hwaddr base = WIN_BASE(n);
    uint32_t ctrl = dp_reg(s, base + WIN_CTRL);
    uint32_t fmt = (ctrl >> WIN_FMT_SHIFT) & WIN_FMT_MASK;
    uint32_t addr = dp_reg(s, base + WIN_ADDR);
    uint32_t stride = dp_reg(s, base + WIN_STRIDE) & ~0x3fu;
    uint32_t size = dp_reg(s, base + WIN_SIZE);
    uint32_t w = MIN(size >> 16, N90_PANEL_WIDTH);
    uint32_t h = MIN(size & 0xffff, N90_PANEL_HEIGHT);
    unsigned bpp = fmt == WIN_FMT_RGB565 ? 2 : 4;
    uint8_t *dst = surface_data(ds);
    int dst_stride = surface_stride(ds);

    if (!(ctrl & WIN_ENABLE) || !w || !h || !addr) {
        return;
    }
    if (fmt != WIN_FMT_XRGB && fmt != WIN_FMT_RGB565) {
        qemu_log_mask(LOG_UNIMP, "s5l8930-displaypipe: window %d format %u\n", n, fmt);
        return;
    }
    if (stride < w * bpp) {
        stride = w * bpp;
    }
    for (uint32_t y = 0; y < h; y++) {
        uint32_t *out = (uint32_t *)(dst + y * dst_stride);

        if (address_space_read(&address_space_memory, addr + (hwaddr)y * stride,
                               MEMTXATTRS_UNSPECIFIED, s->scratch, w * bpp) != MEMTX_OK) {
            qemu_log_mask(LOG_GUEST_ERROR, "s5l8930-displaypipe: bad framebuffer 0x%08x\n",
                          addr);
            return;
        }
        if (bpp == 4) {
            memcpy(out, s->scratch, w * 4);
        } else {
            for (uint32_t x = 0; x < w; x++) {
                uint16_t p = lduw_le_p(s->scratch + 2 * x);
                uint8_t r = (p >> 11) << 3, g = ((p >> 5) & 0x3f) << 2, b = (p & 0x1f) << 3;

                out[x] = rgb_to_pixel32(r, g, b);
            }
        }
    }
}

static bool dp_update_display(void *opaque)
{
    S5L8930DisplayPipeState *s = opaque;
    DisplaySurface *ds = qemu_console_surface(s->con);

    if (surface_width(ds) != N90_PANEL_WIDTH || surface_height(ds) != N90_PANEL_HEIGHT) {
        qemu_console_resize(s->con, N90_PANEL_WIDTH, N90_PANEL_HEIGHT);
        ds = qemu_console_surface(s->con);
    }
    memset(surface_data(ds), 0, surface_stride(ds) * N90_PANEL_HEIGHT);
    for (int n = 0; n < NUM_WINDOWS; n++) {
        dp_draw_window(s, n, ds);
    }
    qemu_console_update(s->con, 0, 0, N90_PANEL_WIDTH, N90_PANEL_HEIGHT);
    return true;
}

static const GraphicHwOps dp_gfx_ops = {
    .gfx_update = dp_update_display,
};

static uint64_t dp_read(void *opaque, hwaddr offset, unsigned size)
{
    return S5L8930_DISPLAYPIPE(opaque)->regs[offset / 4];
}

static void dp_write(void *opaque, hwaddr offset, uint64_t value, unsigned size)
{
    S5L8930_DISPLAYPIPE(opaque)->regs[offset / 4] = value;
}

static const MemoryRegionOps dp_ops = {
    .read = dp_read,
    .write = dp_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = {
        .min_access_size = 4,
        .max_access_size = 4,
    },
};

/*
 * clcd timing generator (openiboot plat-a4/clcd.c): 0x00 bit 8 is a self clearing
 * reset; 0x50 bit 0 enables scanout and bit 1 reports that scanout has stopped.
 */
#define CLCD_CTRL         0x00
#define CLCD_CTRL_RESET   (1u << 8)
#define CLCD_VIDCON       0x50
#define CLCD_VIDCON_EN    (1u << 0)
#define CLCD_VIDCON_IDLE  (1u << 1)

static uint64_t clcd_read(void *opaque, hwaddr offset, unsigned size)
{
    S5L8930DisplayPipeState *s = opaque;
    uint32_t v = s->clcd_regs[offset / 4];

    switch (offset) {
    case CLCD_CTRL:
        return v & ~CLCD_CTRL_RESET;
    case CLCD_VIDCON:
        return (v & ~CLCD_VIDCON_IDLE) | ((v & CLCD_VIDCON_EN) ? 0 : CLCD_VIDCON_IDLE);
    default:
        return v;
    }
}

static void clcd_write(void *opaque, hwaddr offset, uint64_t value, unsigned size)
{
    S5L8930_DISPLAYPIPE(opaque)->clcd_regs[offset / 4] = value;
}

static const MemoryRegionOps clcd_ops = {
    .read = clcd_read,
    .write = clcd_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = {
        .min_access_size = 4,
        .max_access_size = 4,
    },
};

static void dp_reset_hold(Object *obj, ResetType type)
{
    S5L8930DisplayPipeState *s = S5L8930_DISPLAYPIPE(obj);

    memset(s->regs, 0, sizeof(s->regs));
    memset(s->clcd_regs, 0, sizeof(s->clcd_regs));
}

static void dp_realize(DeviceState *dev, Error **errp)
{
    S5L8930DisplayPipeState *s = S5L8930_DISPLAYPIPE(dev);

    s->scratch = g_malloc(N90_PANEL_WIDTH * 4);
    s->con = qemu_graphic_console_create(dev, 0, &dp_gfx_ops, s);
    qemu_console_resize(s->con, N90_PANEL_WIDTH, N90_PANEL_HEIGHT);
}

static void dp_unrealize(DeviceState *dev)
{
    S5L8930DisplayPipeState *s = S5L8930_DISPLAYPIPE(dev);

    g_free(s->scratch);
    s->scratch = NULL;
}

static void dp_init(Object *obj)
{
    S5L8930DisplayPipeState *s = S5L8930_DISPLAYPIPE(obj);

    memory_region_init_io(&s->iomem, obj, &dp_ops, s, "s5l8930-displaypipe",
                          S5L8930_DISPLAYPIPE_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->iomem);
    memory_region_init_io(&s->clcd_iomem, obj, &clcd_ops, s, "s5l8930-clcd",
                          S5L8930_CLCD_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->clcd_iomem);
    sysbus_init_irq(SYS_BUS_DEVICE(obj), &s->irq);
}

static const VMStateDescription dp_vmstate = {
    .name = TYPE_S5L8930_DISPLAYPIPE,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32_ARRAY(regs, S5L8930DisplayPipeState, S5L8930_DISPLAYPIPE_REGS),
        VMSTATE_UINT32_ARRAY(clcd_regs, S5L8930DisplayPipeState, S5L8930_CLCD_REGS),
        VMSTATE_END_OF_LIST()
    },
};

static void dp_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    ResettableClass *rc = RESETTABLE_CLASS(klass);

    dc->realize = dp_realize;
    dc->unrealize = dp_unrealize;
    rc->phases.hold = dp_reset_hold;
    dc->vmsd = &dp_vmstate;
    dc->user_creatable = false;
}

static const TypeInfo dp_info = {
    .name = TYPE_S5L8930_DISPLAYPIPE,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(S5L8930DisplayPipeState),
    .instance_init = dp_init,
    .class_init = dp_class_init,
};

static void dp_register_types(void)
{
    type_register_static(&dp_info);
}

type_init(dp_register_types)
