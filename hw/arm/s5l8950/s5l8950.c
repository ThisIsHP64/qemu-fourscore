/*
 * fourscore s5l8950x (apple a6) soc
 *
 * addresses and interrupt numbers are the ones in the iphone 5 device tree of ios 7.0.6. the uart, spi,
 * gpio, and cdma blocks kept the registers they have in the a4, so those models are shared.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qapi/error.h"
#include "exec/cpu-common.h"
#include "hw/arm/s5l8930/uart.h"
#include "hw/arm/s5l8930/input.h"
#include "hw/arm/s5l8930/multitouch-n1.h"
#include "hw/arm/s5l8950/lis3dsh.h"
#include "hw/arm/s5l8950/s5l8950.h"
#include "hw/core/irq.h"
#include "hw/core/qdev-properties.h"
#include "hw/core/qdev-properties-system.h"
#include "qobject/qlist.h"
#include "system/address-spaces.h"
#include "system/system.h"

static void s5l8950_init(Object *obj)
{
    S5L8950State *s = S5L8950(obj);

    for (int i = 0; i < S5L8950_NUM_CPUS; i++) {
        g_autofree char *name = g_strdup_printf("cpu%d", i);

        object_initialize_child(obj, name, &s->cpu[i], ARM_CPU_TYPE_NAME("apple-swift"));
    }
    object_initialize_child(obj, "io", &s->iotrace, TYPE_S5L8930_IOTRACE);
    object_initialize_child(obj, "aic", &s->aic, TYPE_S5L8950_AIC);
    object_initialize_child(obj, "pmgr", &s->pmgr, TYPE_S5L8950_PMGR);
    object_initialize_child(obj, "iop", &s->iop, TYPE_S5L8950_IOP);
    object_initialize_child(obj, "ae2", &s->ae2, TYPE_S5L8950_AE2);
    for (int i = 0; i < S5L8950_NUM_I2S; i++) {
        g_autofree char *name = g_strdup_printf("i2s%d", i);

        object_initialize_child(obj, name, &s->i2s[i], TYPE_S5L8930_I2S);
    }
    for (int i = 0; i < S5L8950_NUM_MCA; i++) {
        g_autofree char *name = g_strdup_printf("mca%d", i);

        object_initialize_child(obj, name, &s->mca[i], TYPE_S5L8950_MCA);
    }
    object_initialize_child(obj, "i2s-switch", &s->i2s_switch, TYPE_S5L8950_REGS);
    object_initialize_child(obj, "ehci", &s->ehci, TYPE_S5L8950_EHCI);
    object_initialize_child(obj, "cdma", &s->cdma, TYPE_S5L8930_CDMA);
    object_initialize_child(obj, "fmi", &s->fmi, TYPE_S5L8950_FMI);
    object_property_add_alias(obj, "nand-drive", OBJECT(&s->fmi), "drive");
    for (int i = 0; i < S5L8950_NUM_SPI; i++) {
        g_autofree char *name = g_strdup_printf("spi%d", i);

        object_initialize_child(obj, name, &s->spi[i], TYPE_S5L8930_SPI);
    }
    for (int i = 0; i < S5L8950_NUM_I2C; i++) {
        g_autofree char *name = g_strdup_printf("i2c%d", i);

        object_initialize_child(obj, name, &s->i2c[i], TYPE_S5L8950_I2C);
    }
    object_initialize_child(obj, "displaypipe", &s->displaypipe, TYPE_S5L8930_DISPLAYPIPE);
    object_property_add_alias(obj, "panel-width", OBJECT(&s->displaypipe), "panel-width");
    object_property_add_alias(obj, "panel-height", OBJECT(&s->displaypipe), "panel-height");
    object_initialize_child(obj, "sgx", &s->sgx, TYPE_S5L8950_SGX);
    object_initialize_child(obj, "vxd", &s->vxd, TYPE_S5L8930_VXD);
    object_initialize_child(obj, "dart-nrt", &s->dart_nrt, TYPE_S5L8930_DART);
    for (int i = 0; i < S5L8950_NUM_SCALERS; i++) {
        g_autofree char *name = g_strdup_printf("scaler%d", i);

        object_initialize_child(obj, name, &s->scaler[i], TYPE_S5L8930_M2SCALER);
    }
    object_initialize_child(obj, "clcd-window", &s->clcd_window, TYPE_S5L8950_REGS);
    object_initialize_child(obj, "dsim-phy", &s->dsim_phy, TYPE_S5L8950_REGS);
    object_initialize_child(obj, "dwi", &s->dwi, TYPE_S5L8950_REGS);
}

/*
 * pins with a pull up on the board: data and clock of the three i2c buses. the i2c driver reads them before
 * its first transfer and gives up on a bus that is held low.
 */
static const uint8_t s5l8950_pull_ups[] = { 58, 59, 60, 61, 88, 89 };

static bool s5l8950_map(SysBusDevice *sbd, hwaddr base, Error **errp)
{
    if (!sysbus_realize(sbd, errp)) {
        return false;
    }
    sysbus_mmio_map(sbd, 0, base);
    return true;
}

static bool s5l8950_realize_cpus(S5L8950State *s, Error **errp)
{
    for (int i = 0; i < S5L8950_NUM_CPUS; i++) {
        DeviceState *cpu = DEVICE(&s->cpu[i]);

        qdev_prop_set_uint64(cpu, "cntfrq", S5L8950_TIMEBASE_HZ);
        /* the kernel starts every core but the first through the power manager */
        if (!object_property_set_bool(OBJECT(cpu), "start-powered-off", i != 0, errp) ||
            !qdev_realize(cpu, NULL, errp)) {
            return false;
        }
        /* the kernel runs each core on its own virtual timer, which does not pass through the aic */
        qdev_connect_gpio_out(cpu, GTIMER_VIRT, qdev_get_gpio_in(cpu, ARM_CPU_FIQ));
    }
    return true;
}

static bool s5l8950_map_regs(S5L8950RegsState *regs, const char *name, hwaddr base, Error **errp)
{
    qdev_prop_set_string(DEVICE(regs), "name", name);
    return s5l8950_map(SYS_BUS_DEVICE(regs), base, errp);
}

static bool s5l8950_realize_display(S5L8950State *s, Error **errp)
{
    SysBusDevice *pipe = SYS_BUS_DEVICE(&s->displaypipe);
    DeviceState *dsim = qdev_new("s5l8930-dsim");

    qdev_prop_set_bit(DEVICE(pipe), "s5l8950", true);
    object_property_set_link(OBJECT(pipe), "dram", OBJECT(s->dram), &error_abort);
    object_property_add_child(OBJECT(s), "dsim", OBJECT(dsim));
    if (!sysbus_realize_and_unref(SYS_BUS_DEVICE(dsim), errp)) {
        return false;
    }
    sysbus_mmio_map(SYS_BUS_DEVICE(dsim), 0, S5L8950_DSIM_BASE);
    sysbus_connect_irq(SYS_BUS_DEVICE(dsim), 0, s5l8950_irq(s, S5L8950_DSIM_IRQ));

    if (!s5l8950_map(pipe, S5L8950_DISPLAYPIPE_BASE, errp)) {
        return false;
    }
    sysbus_mmio_map(pipe, 1, S5L8950_CLCD_BASE);
    sysbus_connect_irq(pipe, 0, s5l8950_irq(s, S5L8950_DISPLAYPIPE_IRQ));
    sysbus_connect_irq(pipe, 1, s5l8950_irq(s, S5L8950_CLCD_IRQ));

    qdev_prop_set_uint32(DEVICE(&s->dwi), "go-registers", S5L8950_DWI_GO);
    return s5l8950_map_regs(&s->clcd_window, "s5l8950-clcd-window", S5L8950_CLCD_WINDOW_BASE, errp) &&
           s5l8950_map_regs(&s->dsim_phy, "s5l8950-dsim-phy", S5L8950_DSIM_PHY_BASE, errp) &&
           s5l8950_map_regs(&s->dwi, "s5l8950-dwi", S5L8950_DWI_BASE, errp);
}

static bool s5l8950_create_input(S5L8950State *s, Error **errp)
{
    /* ios turns its interface by the accelerometer, and the skin tells the chip how the phone is held */
    I2CSlave *accel = i2c_slave_create_simple(s->i2c[S5L8950_ACCEL_I2C].bus, TYPE_LIS3DSH, S5L8950_ACCEL_ADDR);
    const FourscoreInputConfig input = {
        .display = &s->displaypipe,
        .gpio = s->gpio,
        .accel = OBJECT(accel),
        .touch_bus = s->spi[S5L8950_TOUCH_SPI].bus,
        .touch_family = MULTITOUCH_N1_FAMILY_N42,
        .touch_cs_pin = S5L8950_TOUCH_CS_PIN,
        .touch_irq_pin = S5L8950_TOUCH_IRQ_PIN,
        .touch_reset_pin = S5L8950_TOUCH_RESET_PIN,
        .skin_layout = s->skin_layout,
        .remote_port = s->remote_port,
        .remote_token_file = s->remote_token_file,
    };

    qdev_connect_gpio_out_named(DEVICE(accel), "int1", 0,
                                qdev_get_gpio_in_named(s->gpio, "pin", S5L8950_ACCEL_IRQ_PIN));
    return fourscore_input_create(OBJECT(s), &input, errp);
}

/* comes after the iop, because the order of the cores is their number. this one does not use the interrupt controller */
static bool s5l8950_realize_ae2(S5L8950State *s, Error **errp)
{
    static const hwaddr base[] = {
        [AE2_REGION_MCS] = S5L8950_AE2_MCS_BASE,
        [AE2_REGION_HOST_IRQ] = S5L8950_AE2_HOST_IRQ_BASE,
        [AE2_REGION_ACS] = S5L8950_AE2_ACS_BASE,
        [AE2_REGION_WGT] = S5L8950_AE2_WGT_BASE,
        [AE2_REGION_SRAM] = S5L8950_AE2_SRAM_BASE,
        [AE2_REGION_CORE_IRQ] = S5L8950_AE2_CORE_IRQ_BASE,
        [AE2_REGION_TIMER] = S5L8950_AE2_TIMER_BASE,
    };
    SysBusDevice *sbd = SYS_BUS_DEVICE(&s->ae2);

    object_property_set_link(OBJECT(sbd), "dram", OBJECT(s->dram), &error_abort);
    if (!sysbus_realize(sbd, errp)) {
        return false;
    }
    for (int i = 0; i < ARRAY_SIZE(base); i++) {
        sysbus_mmio_map(sbd, i, base[i]);
    }
    for (int i = 0; i < ARRAY_SIZE(s->ae2.side[AE2_SIDE_HOST].out); i++) {
        sysbus_connect_irq(sbd, i, s5l8950_irq(s, S5L8950_AE2_IRQ(i)));
    }
    return true;
}

static bool s5l8950_realize_audio(S5L8950State *s, Error **errp)
{
    /* the speaker's amplifier is on mca0. the codec on i2s0 has the earpiece, the headphones, and the microphone */
    if (s->audiodev && (!object_property_set_str(OBJECT(&s->mca[0]), "audiodev", s->audiodev, errp) ||
                        !object_property_set_str(OBJECT(&s->i2s[0]), "audiodev", s->audiodev, errp))) {
        return false;
    }
    for (int i = 0; i < S5L8950_NUM_I2S; i++) {
        if (!s5l8950_map(SYS_BUS_DEVICE(&s->i2s[i]), S5L8950_I2S_BASE(i), errp)) {
            return false;
        }
        s5l8930_i2s_connect_cdma(&s->i2s[i], &s->cdma, S5L8950_I2S_BASE(i));
    }
    for (int i = 0; i < S5L8950_NUM_MCA; i++) {
        object_property_set_link(OBJECT(&s->mca[i]), "pmgr", OBJECT(&s->pmgr), &error_abort);
        qdev_prop_set_uint32(DEVICE(&s->mca[i]), "nco", i ? S5L8950_MCA1_NCO : S5L8950_MCA0_NCO);
        if (!s5l8950_map(SYS_BUS_DEVICE(&s->mca[i]), S5L8950_MCA_BASE(i), errp)) {
            return false;
        }
        s5l8950_mca_connect_cdma(&s->mca[i], &s->cdma, S5L8950_MCA_BASE(i));
    }
    return s5l8950_map_regs(&s->i2s_switch, "s5l8950-i2s-switch", S5L8950_I2S_SWITCH_BASE, errp);
}

static void s5l8950_realize(DeviceState *dev, Error **errp)
{
    S5L8950State *s = S5L8950(dev);
    MemoryRegion *sysmem = get_system_memory();
    SysBusDevice *sbd;
    QList *pull_ups;
    hwaddr fmi_base[S5L8950_FMI_BUSES];

    if (!s->dram) {
        error_setg(errp, "s5l8950: dram link not set");
        return;
    }
    if (!s5l8950_realize_cpus(s, errp)) {
        return;
    }

    memory_region_add_subregion(sysmem, S5L8950_DRAM_BASE, s->dram);
    memory_region_init_alias(&s->reset_page, OBJECT(dev), "reset-page", s->dram, 0,
                             S5L8950_RESET_PAGE_SIZE);
    memory_region_add_subregion(sysmem, S5L8950_RESET_PAGE, &s->reset_page);

    sbd = SYS_BUS_DEVICE(&s->iotrace);
    qdev_prop_set_string(DEVICE(sbd), "name", "io");
    qdev_prop_set_uint64(DEVICE(sbd), "size", S5L8950_IO_SIZE);
    if (!sysbus_realize(sbd, errp)) {
        return;
    }
    sysbus_mmio_map_overlap(sbd, 0, S5L8950_IO_BASE, S5L8950_IOTRACE_PRIORITY);

    if (!s5l8950_map(SYS_BUS_DEVICE(&s->pmgr), S5L8950_PMGR_BASE, errp) ||
        !s5l8950_map(SYS_BUS_DEVICE(&s->aic), S5L8950_AIC_BASE, errp)) {
        return;
    }
    for (int i = 0; i < S5L8950_NUM_CPUS; i++) {
        sysbus_connect_irq(SYS_BUS_DEVICE(&s->aic), i,
                           qdev_get_gpio_in(DEVICE(&s->cpu[i]), ARM_CPU_IRQ));
    }

    object_property_set_link(OBJECT(&s->iop), "dram", OBJECT(s->dram), &error_abort);
    if (!s5l8950_map(SYS_BUS_DEVICE(&s->iop), S5L8950_IOP_BASE, errp)) {
        return;
    }
    sysbus_connect_irq(SYS_BUS_DEVICE(&s->aic), S5L8950_IOP_CORE,
                       qdev_get_gpio_in(DEVICE(&s->iop.core.cpu), ARM_CPU_IRQ));
    qdev_connect_gpio_out_named(DEVICE(&s->aic), "fiq", S5L8950_IOP_CORE,
                                qdev_get_gpio_in(DEVICE(&s->iop.core.cpu), ARM_CPU_FIQ));

    if (!s5l8950_realize_ae2(s, errp)) {
        return;
    }

    if (!s5l8950_realize_audio(s, errp)) {
        return;
    }
    if (!s5l8950_map(SYS_BUS_DEVICE(&s->ehci), S5L8950_EHCI_BASE, errp)) {
        return;
    }
    sysbus_connect_irq(SYS_BUS_DEVICE(&s->ehci), 0, s5l8950_irq(s, S5L8950_EHCI_IRQ));

    /* channel 0 is the engine's global page and the last channel has no interrupt line */
    qdev_prop_set_uint32(DEVICE(&s->cdma), "channels", S5L8930_CDMA_MAX_CHANNELS);
    qdev_prop_set_bit(DEVICE(&s->cdma), "halted-status", true);
    if (!s5l8950_map(SYS_BUS_DEVICE(&s->cdma), S5L8950_CDMA_BASE, errp)) {
        return;
    }
    sysbus_mmio_map(SYS_BUS_DEVICE(&s->cdma), 1, S5L8950_CDMA_AES_BASE);
    for (int n = 1; n < S5L8930_CDMA_MAX_CHANNELS - 1; n++) {
        sysbus_connect_irq(SYS_BUS_DEVICE(&s->cdma), n, s5l8950_irq(s, S5L8950_CDMA_IRQ_BASE + n));
    }

    if (!sysbus_realize(SYS_BUS_DEVICE(&s->fmi), errp)) {
        return;
    }
    for (int i = 0; i < S5L8950_FMI_BUSES; i++) {
        fmi_base[i] = S5L8950_FMI_BASE(i);
        sysbus_mmio_map(SYS_BUS_DEVICE(&s->fmi), i, fmi_base[i]);
        sysbus_connect_irq(SYS_BUS_DEVICE(&s->fmi), i, s5l8950_irq(s, S5L8950_FMI_IRQ(i)));
    }
    s5l8950_fmi_connect_cdma(&s->fmi, &s->cdma, fmi_base);

    for (int i = 0; i < S5L8950_NUM_SPI; i++) {
        if (!s5l8950_map(SYS_BUS_DEVICE(&s->spi[i]), S5L8950_SPI_BASE(i), errp)) {
            return;
        }
        sysbus_connect_irq(SYS_BUS_DEVICE(&s->spi[i]), 0, s5l8950_irq(s, S5L8950_SPI_IRQ(i)));
        s5l8930_spi_connect_cdma(&s->spi[i], &s->cdma, S5L8950_SPI_BASE(i));
    }

    for (int i = 0; i < S5L8950_NUM_I2C; i++) {
        if (!s5l8950_map(SYS_BUS_DEVICE(&s->i2c[i]), S5L8950_I2C_BASE(i), errp)) {
            return;
        }
        sysbus_connect_irq(SYS_BUS_DEVICE(&s->i2c[i]), 0, s5l8950_irq(s, S5L8950_I2C_IRQ(i)));
    }

    if (!s5l8950_realize_display(s, errp)) {
        return;
    }
    if (!s5l8950_map(SYS_BUS_DEVICE(&s->sgx), S5L8950_SGX_BASE, errp)) {
        return;
    }
    sysbus_connect_irq(SYS_BUS_DEVICE(&s->sgx), 0, s5l8950_irq(s, S5L8950_SGX_IRQ));

    qdev_prop_set_bit(DEVICE(&s->vxd), "vxd390", true);
    if (!s5l8950_map(SYS_BUS_DEVICE(&s->vxd), S5L8950_VXD_BASE, errp)) {
        return;
    }
    sysbus_connect_irq(SYS_BUS_DEVICE(&s->vxd), 0, s5l8950_irq(s, S5L8950_VXD_IRQ));

    if (!s5l8950_map(SYS_BUS_DEVICE(&s->dart_nrt), S5L8950_DART_NRT_BASE, errp)) {
        return;
    }
    for (int i = 0; i < S5L8950_NUM_SCALERS; i++) {
        DeviceState *scaler = DEVICE(&s->scaler[i]);

        object_property_set_link(OBJECT(scaler), "dart", OBJECT(&s->dart_nrt), &error_abort);
        qdev_prop_set_uint32(scaler, "dart-sid", S5L8950_SCALER_DART_SID);
        qdev_prop_set_uint32(scaler, "version", S5L8950_SCALER_VERSION);
        if (!s5l8950_map(SYS_BUS_DEVICE(scaler), S5L8950_SCALER_BASE(i), errp)) {
            return;
        }
        sysbus_connect_irq(SYS_BUS_DEVICE(scaler), 0, s5l8950_irq(s, S5L8950_SCALER_IRQ(i)));
    }

    pull_ups = qlist_new();
    for (int i = 0; i < ARRAY_SIZE(s5l8950_pull_ups); i++) {
        qlist_append_int(pull_ups, s5l8950_pull_ups[i]);
    }
    s->gpio = qdev_new("s5l8930-gpio");
    qdev_prop_set_array(s->gpio, "pull-ups", pull_ups);
    object_property_add_child(OBJECT(dev), "gpio", OBJECT(s->gpio));
    qdev_prop_set_uint32(s->gpio, "ic-groups", S5L8950_GPIO_GROUPS);
    qdev_prop_set_bit(s->gpio, "ringer-active-low", true);
    /* the kernel is entered directly, so nobody has to hold the power button for iboot */
    qdev_prop_set_uint32(s->gpio, "boot-hold-ms", 0);
    if (!sysbus_realize_and_unref(SYS_BUS_DEVICE(s->gpio), errp)) {
        return;
    }
    sysbus_mmio_map(SYS_BUS_DEVICE(s->gpio), 0, S5L8950_GPIO_BASE);
    sysbus_connect_irq(SYS_BUS_DEVICE(s->gpio), 0, s5l8950_irq(s, S5L8950_GPIO_IRQ));
    if (!s5l8950_create_input(s, errp)) {
        return;
    }

    for (int i = 0; i < S5L8950_NUM_UART; i++) {
        g_autofree char *name = g_strdup_printf("uart%d", i);
        DeviceState *uart = qdev_new(TYPE_S5L8930_UART);

        object_property_add_child(OBJECT(dev), name, OBJECT(uart));
        /* the first -serial is the console, whichever port the board puts it on */
        if (i == S5L8950_CONSOLE_UART) {
            qdev_prop_set_chr(uart, "chardev", serial_hd(0));
        }
        qdev_prop_set_uint32(uart, "channel", i);
        if (!sysbus_realize_and_unref(SYS_BUS_DEVICE(uart), errp)) {
            return;
        }
        sysbus_mmio_map(SYS_BUS_DEVICE(uart), 0, S5L8950_UART_BASE(i));
        sysbus_connect_irq(SYS_BUS_DEVICE(uart), 0, s5l8950_irq(s, S5L8950_UART_IRQ(i)));
    }
}

qemu_irq s5l8950_irq(S5L8950State *s, unsigned n)
{
    g_assert(n < S5L8950_AIC_IRQS);
    return qdev_get_gpio_in(DEVICE(&s->aic), n);
}

static const Property s5l8950_properties[] = {
    DEFINE_PROP_LINK("dram", S5L8950State, dram, TYPE_MEMORY_REGION, MemoryRegion *),
    /* device frame layout (json) the console shows around the panel; empty for the bare panel */
    DEFINE_PROP_STRING("skin-layout", S5L8950State, skin_layout),
    DEFINE_PROP_UINT16("remote-port", S5L8950State, remote_port, 0),
    DEFINE_PROP_STRING("remote-token-file", S5L8950State, remote_token_file),
    DEFINE_PROP_STRING("audiodev", S5L8950State, audiodev),
};

static void s5l8950_class_init(ObjectClass *oc, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(oc);

    dc->realize = s5l8950_realize;
    device_class_set_props(dc, s5l8950_properties);
    /* the soc owns global address space mappings, so only one may exist */
    dc->user_creatable = false;
}

static const TypeInfo s5l8950_type_info = {
    .name = TYPE_S5L8950,
    .parent = TYPE_DEVICE,
    .instance_size = sizeof(S5L8950State),
    .instance_init = s5l8950_init,
    .class_init = s5l8950_class_init,
};

static void s5l8950_register_types(void)
{
    type_register_static(&s5l8950_type_info);
}

type_init(s5l8950_register_types)
