/*
 * fourscore s5l8930 (apple a4) system on chip
 *
 * the a4 is a single cortex-a8 that boots from a 64k mask rom at address zero.
 * device models are added here as the securerom, iboot and xnu demand them; any
 * io window without a model falls through to the iotrace catch all.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qapi/error.h"
#include "qemu/module.h"
#include "qemu/error-report.h"
#include "qemu/datadir.h"
#include "hw/core/qdev-properties.h"
#include "hw/core/split-irq.h"
#include "hw/core/loader.h"
#include "system/address-spaces.h"
#include "hw/arm/s5l8930/s5l8930.h"
#include "system/system.h"
#include "system/reset.h"
#include "hw/arm/s5l8930/sdhci.h"
#include "hw/arm/s5l8930/sdio-card.h"
#include "hw/arm/s5l8930/bcm4329.h"
#include "hw/arm/s5l8930/multitouch-n1.h"
#include "hw/arm/s5l8930/skin.h"
#include "hw/arm/s5l8930/remote.h"
#include "hw/arm/s5l8930/lis331dlh.h"
#include "hw/ssi/ssi.h"
#include "chardev/char.h"

static const struct {
    const char *name;
    hwaddr base;
    uint64_t size;
} s5l8930_iotrace_windows[S5L8930_IOTRACE_COUNT] = {
    [S5L8930_IOTRACE_LOW] = { "io-low", S5L8930_IO_LOW_BASE, S5L8930_IO_LOW_SIZE },
    [S5L8930_IOTRACE_HIGH] = { "io-high", S5L8930_IO_HIGH_BASE, S5L8930_IO_HIGH_SIZE },
};

static void s5l8930_init(Object *obj)
{
    S5L8930State *s = S5L8930(obj);

    object_initialize_child(obj, "cpu", &s->cpu,
                            ARM_CPU_TYPE_NAME("cortex-a8"));
    for (int i = 0; i < S5L8930_IOTRACE_COUNT; i++) {
        object_initialize_child(obj, s5l8930_iotrace_windows[i].name,
                                &s->iotrace[i], TYPE_S5L8930_IOTRACE);
    }
    object_initialize_child(obj, "pmgr", &s->pmgr, TYPE_S5L8930_PMGR);
    object_initialize_child(obj, "vic", &s->vic, TYPE_S5L8930_VIC);
    object_initialize_child(obj, "chipid", &s->chipid, TYPE_S5L8930_CHIPID);
    object_property_add_alias(obj, "ecid", OBJECT(&s->chipid), "ecid");
    for (int i = 0; i < S5L8930_NUM_I2C; i++) {
        g_autofree char *name = g_strdup_printf("i2c%d", i);

        object_initialize_child(obj, name, &s->i2c[i], TYPE_S5L8930_I2C);
    }
    for (int i = 0; i < S5L8930_NUM_DART; i++) {
        g_autofree char *name = g_strdup_printf("dart%d", i + 1);

        object_initialize_child(obj, name, &s->dart[i], TYPE_S5L8930_DART);
    }
    object_initialize_child(obj, "displaypipe", &s->displaypipe,
                            TYPE_S5L8930_DISPLAYPIPE);
    object_initialize_child(obj, "cdma", &s->cdma, TYPE_S5L8930_CDMA);
    object_initialize_child(obj, "fmi", &s->fmi, TYPE_S5L8930_FMI);
    object_initialize_child(obj, "sgx", &s->sgx, TYPE_S5L8930_SGX);
    object_initialize_child(obj, "vxd", &s->vxd, TYPE_S5L8930_VXD);
    object_initialize_child(obj, "m2scaler", &s->m2scaler, TYPE_S5L8930_M2SCALER);
    object_property_add_alias(obj, "nand-drive", OBJECT(&s->fmi), "drive");
    object_property_add_alias(obj, "preset-clocks", OBJECT(&s->pmgr), "preset-clocks");
    for (int i = 0; i < S5L8930_NUM_SPI; i++) {
        g_autofree char *name = g_strdup_printf("spi%d", i);

        object_initialize_child(obj, name, &s->spi[i], TYPE_S5L8930_SPI);
    }
    for (int i = 0; i < S5L8930_NUM_I2S; i++) {
        g_autofree char *name = g_strdup_printf("i2s%d", i);

        object_initialize_child(obj, name, &s->i2s[i], TYPE_S5L8930_I2S);
    }
}

/*
 * connects a device's interrupt output to its line on the application vic and keeps a copy for
 * the iop's vic, which shares the peripheral lines; the iop side is bound once the iop exists
 */
static void s5l8930_connect_shared_irq(S5L8930State *s, SysBusDevice *src, int out, int line)
{
    DeviceState *split = qdev_new(TYPE_SPLIT_IRQ);
    g_autofree char *name = g_strdup_printf("shared-irq%d", s->shared_count);

    assert(s->shared_count < S5L8930_MAX_SHARED_IRQS);
    qdev_prop_set_uint32(split, "num-lines", 2);
    object_property_add_child(OBJECT(s), name, OBJECT(split));
    qdev_realize_and_unref(split, NULL, &error_abort);
    qdev_connect_gpio_out(split, 0, s5l8930_irq(s, line));
    sysbus_connect_irq(src, out, qdev_get_gpio_in(split, 0));
    s->shared_split[s->shared_count] = split;
    s->shared_line[s->shared_count] = line;
    s->shared_count++;
}

static bool s5l8930_map(SysBusDevice *sbd, hwaddr base, Error **errp)
{
    if (!sysbus_realize(sbd, errp)) {
        return false;
    }
    sysbus_mmio_map(sbd, 0, base);
    return true;
}

static void s5l8930_realize(DeviceState *dev, Error **errp)
{
    S5L8930State *s = S5L8930(dev);
    MemoryRegion *sysmem = get_system_memory();

    if (!s->dram) {
        error_setg(errp, "s5l8930: dram link not set");
        return;
    }

    /* the rom vector table branches to absolute low addresses, so lovecs is required */
    if (!object_property_set_bool(OBJECT(&s->cpu), "reset-hivecs", false, errp)) {
        return;
    }
    if (!qdev_realize(DEVICE(&s->cpu), NULL, errp)) {
        return;
    }

    if (!memory_region_init_rom(&s->rom, OBJECT(dev), "securerom",
                                S5L8930_ROM_SIZE, errp)) {
        return;
    }
    memory_region_add_subregion(sysmem, S5L8930_ROM_BASE, &s->rom);

    if (!memory_region_init_ram(&s->sram, OBJECT(dev), "sram",
                                S5L8930_SRAM_SIZE, errp)) {
        return;
    }
    memory_region_add_subregion(sysmem, S5L8930_SRAM_BASE, &s->sram);
    memory_region_add_subregion(sysmem, S5L8930_DRAM_BASE, s->dram);
    memory_region_init_alias(&s->dram_alias, OBJECT(dev), "dram-alias", s->dram, 0,
                             memory_region_size(s->dram));
    memory_region_add_subregion(sysmem, S5L8930_DRAM_ALIAS_BASE, &s->dram_alias);

    for (int i = 0; i < S5L8930_IOTRACE_COUNT; i++) {
        SysBusDevice *sbd = SYS_BUS_DEVICE(&s->iotrace[i]);

        qdev_prop_set_string(DEVICE(sbd), "name", s5l8930_iotrace_windows[i].name);
        qdev_prop_set_uint64(DEVICE(sbd), "size", s5l8930_iotrace_windows[i].size);
        if (!sysbus_realize(sbd, errp)) {
            return;
        }
        sysbus_mmio_map_overlap(sbd, 0, s5l8930_iotrace_windows[i].base,
                                S5L8930_IOTRACE_PRIORITY);
    }

    if (!s5l8930_map(SYS_BUS_DEVICE(&s->chipid), S5L8930_CHIPID_BASE, errp)) {
        return;
    }
    /* the pmgr's perf state must agree with the fused bin or iboot panics */
    qdev_prop_set_uint8(DEVICE(&s->pmgr), "perf-level",
                        s5l8930_chipid_perf_bin(&s->chipid));
    if (!s5l8930_map(SYS_BUS_DEVICE(&s->pmgr), S5L8930_PMGR_BASE, errp)) {
        return;
    }
    s5l8930_connect_shared_irq(s, SYS_BUS_DEVICE(&s->pmgr), 0, S5L8930_TIMER0_IRQ);
    s5l8930_connect_shared_irq(s, SYS_BUS_DEVICE(&s->pmgr), 1, S5L8930_TIMER1_IRQ);
    if (!s5l8930_map(SYS_BUS_DEVICE(&s->vic), S5L8930_VIC_BASE, errp)) {
        return;
    }
    sysbus_connect_irq(SYS_BUS_DEVICE(&s->vic), 0,
                       qdev_get_gpio_in(DEVICE(&s->cpu), ARM_CPU_IRQ));
    sysbus_connect_irq(SYS_BUS_DEVICE(&s->vic), 1,
                       qdev_get_gpio_in(DEVICE(&s->cpu), ARM_CPU_FIQ));

    if (!s5l8930_map(SYS_BUS_DEVICE(&s->sgx), S5L8930_SGX_BASE, errp)) {
        return;
    }
    sysbus_connect_irq(SYS_BUS_DEVICE(&s->sgx), 0, s5l8930_irq(s, S5L8930_SGX_IRQ));

    if (!s5l8930_map(SYS_BUS_DEVICE(&s->vxd), S5L8930_VXD_BASE, errp)) {
        return;
    }
    sysbus_connect_irq(SYS_BUS_DEVICE(&s->vxd), 0, s5l8930_irq(s, S5L8930_VXD_IRQ));

    for (int i = 0; i < S5L8930_NUM_SPI; i++) {
        if (!s5l8930_map(SYS_BUS_DEVICE(&s->spi[i]), S5L8930_SPI_BASE(i), errp)) {
            return;
        }
        sysbus_connect_irq(SYS_BUS_DEVICE(&s->spi[i]), 0,
                           s5l8930_irq(s, S5L8930_SPI_IRQ(i)));
    }

    /*
     * the audio engine never starts while the i2s interfaces read back idle.
     * i2s0 carries the cs42l61 codec (speaker and headphones), so it alone
     * gets the host audio backend
     */
    if (s->audiodev &&
        !object_property_set_str(OBJECT(&s->i2s[0]), "audiodev", s->audiodev, errp)) {
        return;
    }
    /* ios programs the i2s0 bit clock into pmgr +0x104 (44.1 khz x 64, 22.05 khz for voice control) */
    if (!object_property_set_link(OBJECT(&s->i2s[0]), "pmgr", OBJECT(&s->pmgr), errp) ||
        !object_property_set_uint(OBJECT(&s->i2s[0]), "rate-reg", S5L8930_I2S0_BCLK_REG, errp)) {
        return;
    }
    for (int i = 0; i < S5L8930_NUM_I2S; i++) {
        if (!s5l8930_map(SYS_BUS_DEVICE(&s->i2s[i]), S5L8930_I2S_BASE(i), errp)) {
            return;
        }
    }

    for (int i = 0; i < S5L8930_NUM_I2C; i++) {
        if (!s5l8930_map(SYS_BUS_DEVICE(&s->i2c[i]), S5L8930_I2C_BASE(i), errp)) {
            return;
        }
        sysbus_connect_irq(SYS_BUS_DEVICE(&s->i2c[i]), 0,
                           s5l8930_irq(s, S5L8930_I2C_IRQ(i)));
    }
    for (int i = 0; i < S5L8930_NUM_DART; i++) {
        if (!s5l8930_map(SYS_BUS_DEVICE(&s->dart[i]), S5L8930_DART_BASE(i + 1), errp)) {
            return;
        }
    }
    /* scanout fetches through the clcd stream of dart2, as the panel dma does */
    object_property_set_link(OBJECT(&s->displaypipe), "dart",
                             OBJECT(&s->dart[S5L8930_CLCD_DART]), &error_abort);
    qdev_prop_set_uint32(DEVICE(&s->displaypipe), "dart-sid", S5L8930_CLCD_DART_SID);
    object_property_set_link(OBJECT(&s->displaypipe), "dram", OBJECT(s->dram), &error_abort);
    if (!s5l8930_map(SYS_BUS_DEVICE(&s->displaypipe), S5L8930_DISPLAYPIPE_BASE, errp)) {
        return;
    }
    sysbus_mmio_map(SYS_BUS_DEVICE(&s->displaypipe), 1, S5L8930_CLCD_BASE);
    object_property_set_link(OBJECT(&s->m2scaler), "dart",
                             OBJECT(&s->dart[S5L8930_CLCD_DART]), &error_abort);
    qdev_prop_set_uint32(DEVICE(&s->m2scaler), "dart-sid", S5L8930_M2SCALER_DART_SID);
    if (!s5l8930_map(SYS_BUS_DEVICE(&s->m2scaler), S5L8930_M2SCALER_BASE, errp)) {
        return;
    }
    sysbus_connect_irq(SYS_BUS_DEVICE(&s->m2scaler), 0, s5l8930_irq(s, S5L8930_M2SCALER_IRQ));
    sysbus_connect_irq(SYS_BUS_DEVICE(&s->displaypipe), 0,
                       s5l8930_irq(s, S5L8930_DISPLAYPIPE_IRQ));
    sysbus_connect_irq(SYS_BUS_DEVICE(&s->displaypipe), 1,
                       s5l8930_irq(s, S5L8930_CLCD_IRQ));

    {
        DeviceState *dsim = qdev_new("s5l8930-dsim");

        object_property_add_child(OBJECT(dev), "dsim", OBJECT(dsim));
        if (!sysbus_realize_and_unref(SYS_BUS_DEVICE(dsim), errp)) {
            return;
        }
        sysbus_mmio_map(SYS_BUS_DEVICE(dsim), 0, S5L8930_DSIM_BASE);
        sysbus_connect_irq(SYS_BUS_DEVICE(dsim), 0, s5l8930_irq(s, S5L8930_DSIM_IRQ));
    }

    {
        DeviceState *gpio = qdev_new("s5l8930-gpio");

        object_property_add_child(OBJECT(dev), "gpio", OBJECT(gpio));
        if (!sysbus_realize_and_unref(SYS_BUS_DEVICE(gpio), errp)) {
            return;
        }
        sysbus_mmio_map(SYS_BUS_DEVICE(gpio), 0, S5L8930_GPIO_BASE);
        sysbus_connect_irq(SYS_BUS_DEVICE(gpio), 0, s5l8930_irq(s, S5L8930_GPIO_IRQ));
        s->gpio = gpio;
    }
    {
        /*
         * the touch controller sits on spi1. its chip select is gpio 49, its
         * interrupt gpio 21 and its reset gpio 20 (device tree multi-touch node).
         * the skin below owns the host pointer and feeds it
         */
        DeviceState *touch = qdev_new(TYPE_MULTITOUCH_N1);
        I2CSlave *accel;
        DeviceState *skin;
        const SkinLayout *layout;

        object_property_add_child(OBJECT(dev), "multitouch", OBJECT(touch));
        if (!ssi_realize_and_unref(touch, s->spi[1].bus, errp)) {
            return;
        }
        qdev_connect_gpio_out_named(touch, "irq", 0,
                                    qdev_get_gpio_in_named(s->gpio, "pin", 21));
        qdev_connect_gpio_out_named(s->gpio, "pin-out", 49,
                                    qdev_get_gpio_in_named(touch, SSI_GPIO_CS, 0));
        qdev_connect_gpio_out_named(s->gpio, "pin-out", 20,
                                    qdev_get_gpio_in_named(touch, "reset", 0));
        /* the sensor scans once per display frame, so finger moves arrive one per frame */
        qdev_connect_gpio_out_named(DEVICE(&s->displaypipe), "vblank", 0,
                                    qdev_get_gpio_in_named(touch, "scan", 0));

        /*
         * the accelerometer is what ios turns its interface by; the skin tells it how the host
         * has turned the device. its interrupt lines (gpio 36, 38) only carry shake events, which
         * the model never raises, so they stay unconnected and idle
         */
        accel = i2c_slave_create_simple(s->i2c[S5L8930_ACCEL_I2C_BUS].bus, TYPE_LIS331DLH,
                                        S5L8930_ACCEL_I2C_ADDR);

        /* the device frame: clicks on the panel touch it, clicks on drawn buttons press gpio port 0 */
        skin = qdev_new(TYPE_FOURSCORE_SKIN);
        object_property_add_child(OBJECT(dev), "skin", OBJECT(skin));
        if (s->skin_layout) {
            qdev_prop_set_string(skin, "layout", s->skin_layout);
        }
        object_property_set_link(OBJECT(skin), "touch", OBJECT(touch), &error_abort);
        object_property_set_link(OBJECT(skin), "display", OBJECT(&s->displaypipe), &error_abort);
        object_property_set_link(OBJECT(skin), "accel", OBJECT(accel), &error_abort);
        if (!qdev_realize_and_unref(skin, NULL, errp)) {
            return;
        }
        qemu_register_resettable(OBJECT(skin));
        for (int n = 0; n < SKIN_BUTTON_COUNT; n++) {
            qdev_connect_gpio_out_named(skin, "button", n,
                                        qdev_get_gpio_in_named(s->gpio, "button", n));
        }
        layout = fourscore_skin_layout(FOURSCORE_SKIN(skin));
        s5l8930_displaypipe_set_frame(&s->displaypipe, layout->pixels, layout->width, layout->height,
                                      layout->screen.x, layout->screen.y);

        /* the web remote drives the same skin, so its touches and buttons meet the mouse's there */
        if (s->remote_port) {
            DeviceState *remote;

            if (!object_class_by_name(TYPE_FOURSCORE_REMOTE)) {
                error_setg(errp, "this qemu was built without the web remote (libjpeg was not found)");
                return;
            }
            remote = qdev_new(TYPE_FOURSCORE_REMOTE);
            object_property_add_child(OBJECT(dev), "remote", OBJECT(remote));
            qdev_prop_set_uint16(remote, "port", s->remote_port);
            qdev_prop_set_string(remote, "token-file", s->remote_token_file);
            object_property_set_link(OBJECT(remote), "skin", OBJECT(skin), &error_abort);
            object_property_set_link(OBJECT(remote), "display", OBJECT(&s->displaypipe), &error_abort);
            if (!qdev_realize_and_unref(remote, NULL, errp)) {
                return;
            }
        }
    }
    {
        DeviceState *iop = qdev_new("s5l8930-iop");

        object_property_add_child(OBJECT(dev), "iop", OBJECT(iop));
        object_property_set_link(OBJECT(iop), "dram", OBJECT(s->dram), &error_abort);
        if (!sysbus_realize_and_unref(SYS_BUS_DEVICE(iop), errp)) {
            return;
        }
        sysbus_mmio_map(SYS_BUS_DEVICE(iop), 0, S5L8930_IOP_BASE);
        s->iop = iop;
    }

    if (!s5l8930_map(SYS_BUS_DEVICE(&s->cdma), S5L8930_CDMA_BASE, errp)) {
        return;
    }
    sysbus_mmio_map(SYS_BUS_DEVICE(&s->cdma), 1, S5L8930_CDMA_AES_BASE);
    for (int n = 0; n < S5L8930_CDMA_CHANNELS; n++) {
        s5l8930_connect_shared_irq(s, SYS_BUS_DEVICE(&s->cdma), n, S5L8930_CDMA_IRQ_BASE + n);
    }

    if (!sysbus_realize(SYS_BUS_DEVICE(&s->fmi), errp)) {
        return;
    }
    for (int i = 0; i < S5L8930_FMI_BUSES; i++) {
        sysbus_mmio_map(SYS_BUS_DEVICE(&s->fmi), i, S5L8930_FMI_BASE(i));
        s5l8930_connect_shared_irq(s, SYS_BUS_DEVICE(&s->fmi), i, S5L8930_FMI_IRQ(i));
    }
    s5l8930_fmi_connect_cdma(&s->fmi, &s->cdma);
    /* only the touch controller's spi1 moves bulk data by dma on this board */
    s5l8930_spi_connect_cdma(&s->spi[1], &s->cdma, S5L8930_SPI_BASE(1));
    for (int i = 0; i < S5L8930_NUM_I2S; i++) {
        s5l8930_i2s_connect_cdma(&s->i2s[i], &s->cdma, S5L8930_I2S_BASE(i));
    }

    /*
     * the wi-fi chip is the only card on the sdio host; the iop firmware drives the
     * host and streams data through cdma, and the card has no bus, so it joins the
     * reset tree on its own
     */
    {
        DeviceState *wlan = qdev_new(TYPE_BCM4329);
        DeviceState *sdhci = qdev_new(TYPE_S5L8930_SDHCI);
        NICInfo *nd = qemu_find_nic_info(TYPE_BCM4329, true, NULL);

        /*
         * a -nic or -net nic option bridges the chip to that backend; the chip keeps
         * its own mac, because the device tree already told the driver which one it has
         */
        if (nd) {
            if (nd->netdev) {
                qdev_prop_set_netdev(wlan, "netdev", nd->netdev);
            }
            nd->instantiated = 1;
        }
        object_property_add_child(OBJECT(dev), "wlan", OBJECT(wlan));
        if (!qdev_realize_and_unref(wlan, NULL, errp)) {
            return;
        }
        qemu_register_resettable(OBJECT(wlan));
        object_property_add_child(OBJECT(dev), "sdhci", OBJECT(sdhci));
        object_property_set_link(OBJECT(sdhci), "card", OBJECT(wlan), &error_abort);
        if (!s5l8930_map(SYS_BUS_DEVICE(sdhci), S5L8930_SDIO_BASE, errp)) {
            return;
        }
        qdev_connect_gpio_out_named(wlan, S5L8930_SDIO_CARD_IRQ, 0,
                                    qdev_get_gpio_in_named(sdhci, S5L8930_SDIO_CARD_IRQ, 0));
        s5l8930_connect_shared_irq(s, SYS_BUS_DEVICE(sdhci), 0, S5L8930_SDIO_IRQ);
        s5l8930_sdhci_connect_cdma(S5L8930_SDHCI(sdhci), &s->cdma, S5L8930_SDIO_BASE);
    }

    /* the pmu is soldered to i2c0 on every a4 board, so the soc owns it */
    {
        I2CSlave *pmu = i2c_slave_create_simple(s->i2c[S5L8930_PMU_I2C_BUS].bus,
                                                "d1815-pmu", S5L8930_PMU_I2C_ADDR);
        I2CSlave *mikey;

        /* the device tree wires the pmu interrupt to gpio pin 13 */
        qdev_connect_gpio_out_named(DEVICE(pmu), "irq", 0,
                                    qdev_get_gpio_in_named(s->gpio, "pin",
                                                           S5L8930_PMU_GPIO_PIN));

        /*
         * the headset controller must acknowledge its reset, otherwise it never
         * publishes and the codec driver that references it stalls before
         * probing. its interrupt is a pmu event.
         */
        mikey = i2c_slave_create_simple(s->i2c[S5L8930_AUDIO_I2C_BUS].bus,
                                        "cd3282-mikey", S5L8930_MIKEY_I2C_ADDR);
        qdev_connect_gpio_out_named(DEVICE(mikey), "irq", 0,
                                    qdev_get_gpio_in_named(DEVICE(pmu), "event",
                                                           S5L8930_MIKEY_PMU_EVENT));
    }
    i2c_slave_create_simple(s->i2c[S5L8930_AUDIO_I2C_BUS].bus, "cs42l61-codec",
                            S5L8930_CODEC_I2C_ADDR);

    /*
     * apple's uart shares the samsung register layout but reports interrupts through
     * utrstat flags, so it has its own model; uart0 is the debug console iboot and xnu
     * print to.
     */
    for (int i = 0; i < S5L8930_NUM_UART; i++) {
        g_autofree char *name = g_strdup_printf("uart%d", i);
        DeviceState *uart = qdev_new(TYPE_S5L8930_UART);
        SysBusDevice *sbd = SYS_BUS_DEVICE(uart);

        object_property_add_child(OBJECT(dev), name, OBJECT(uart));
        qdev_prop_set_chr(uart, "chardev", serial_hd(i));
        qdev_prop_set_uint32(uart, "channel", i);
        if (!sysbus_realize_and_unref(sbd, errp)) {
            return;
        }
        sysbus_mmio_map(sbd, 0, S5L8930_UART_BASE(i));
        sysbus_connect_irq(sbd, 0, s5l8930_irq(s, S5L8930_UART_IRQ(i)));
    }

    /* every shared peripheral line now also reaches the iop's interrupt controller */
    for (int i = 0; i < s->shared_count; i++) {
        qdev_connect_gpio_out(s->shared_split[i], 1,
                              qdev_get_gpio_in_named(s->iop, "vic", s->shared_line[i]));
    }
}

qemu_irq s5l8930_irq(S5L8930State *s, unsigned n)
{
    g_assert(n < S5L8930_VIC_IRQS);
    return qdev_get_gpio_in(DEVICE(&s->vic), n);
}

bool s5l8930_load_securerom(S5L8930State *s, const char *filename, Error **errp)
{
    g_autofree char *path = qemu_find_file(QEMU_FILE_TYPE_BIOS, filename);
    g_autofree uint8_t *data = NULL;
    gsize len = 0;
    g_autoptr(GError) gerr = NULL;

    if (!path) {
        error_setg(errp, "securerom image '%s' not found", filename);
        return false;
    }
    if (!g_file_get_contents(path, (gchar **)&data, &len, &gerr)) {
        error_setg(errp, "cannot read securerom '%s': %s", path, gerr->message);
        return false;
    }
    /* a short or oversized dump means the wrong file, and booting it would only mislead */
    if (len != S5L8930_ROM_SIZE) {
        error_setg(errp, "securerom '%s' is %zu bytes, expected %u", path,
                   (size_t)len, S5L8930_ROM_SIZE);
        return false;
    }
    if (!memmem(data, len, "SecureROM for s5l8930", 21)) {
        error_setg(errp, "'%s' is not an s5l8930 securerom", path);
        return false;
    }
    rom_add_blob_fixed("securerom", data, len, S5L8930_ROM_BASE);
    return true;
}

static const Property s5l8930_properties[] = {
    DEFINE_PROP_LINK("dram", S5L8930State, dram, TYPE_MEMORY_REGION,
                     MemoryRegion *),
    /* device frame layout (json) the console shows around the panel; empty for the bare panel */
    DEFINE_PROP_STRING("skin-layout", S5L8930State, skin_layout),
    DEFINE_PROP_STRING("audiodev", S5L8930State, audiodev),
    DEFINE_PROP_UINT16("remote-port", S5L8930State, remote_port, 0),
    DEFINE_PROP_STRING("remote-token-file", S5L8930State, remote_token_file),
};

static void s5l8930_class_init(ObjectClass *oc, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(oc);

    dc->realize = s5l8930_realize;
    device_class_set_props(dc, s5l8930_properties);
    /* the soc owns global address space mappings, so only one may exist */
    dc->user_creatable = false;
}

static const TypeInfo s5l8930_type_info = {
    .name = TYPE_S5L8930,
    .parent = TYPE_DEVICE,
    .instance_size = sizeof(S5L8930State),
    .instance_init = s5l8930_init,
    .class_init = s5l8930_class_init,
};

static void s5l8930_register_types(void)
{
    type_register_static(&s5l8930_type_info);
}

type_init(s5l8930_register_types)
