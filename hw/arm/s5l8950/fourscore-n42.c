/*
 * fourscore n42ap board: iphone 5 (iPhone5,2)
 *
 * the board wires up what is outside the soc: 1g of dram, the pmu, and the boot image. the kernel starts directly
 * from a bundle built by fourscore-tools kernel-prep --device iphone5, standing in for iboot:
 *   -M fourscore-n42,boot-bundle=<file>
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qapi/error.h"
#include "qapi/visitor.h"
#include "qemu/error-report.h"
#include "qemu/units.h"
#include "hw/arm/fourscore-bundle.h"
#include "hw/arm/machines-qom.h"
#include "hw/arm/s5l8950/bcm4334.h"
#include "hw/arm/s5l8950/lm3534.h"
#include "hw/arm/s5l8950/pmu-d1972.h"
#include "hw/arm/s5l8950/s5l8950.h"
#include "hw/core/boards.h"
#include "hw/core/qdev-properties.h"
#include "hw/core/qdev-properties-system.h"
#include "hw/i2c/i2c.h"
#include "hw/ssi/ssi.h"
#include "hw/usb/usb.h"
#include "net/net.h"
#include "system/block-backend.h"
#include "system/blockdev.h"
#include "system/qtest.h"
#include "system/reset.h"

#define N42_DRAM_SIZE       (1 * GiB)
#define N42_CORES           (S5L8950_NUM_CPUS + 2)
#define N42_PANEL_WIDTH     640
#define N42_PANEL_HEIGHT    1136

#define N42_PMU_ADDR        0x74
#define N42_BACKLIGHT_ADDR  0x63
#define N42_AMP_ADDR        0x40
#define N42_TRISTAR_ADDR    0x1a
#define N42_CODEC_SPI       3
/* soc gpio pins, port * 8 + pin: the interrupt of the pmu, the line that feeds its watchdog, and a chip select */
#define N42_PIN_PMU_IRQ     6
#define N42_PIN_KEEPACT     19
#define N42_PIN_CODEC_CS    87
/* the ready lines of the wi-fi chip, and the one it wakes the host with */
#define N42_PIN_WLAN_HOST_READY   54
#define N42_PIN_WLAN_DEVICE_READY 57
#define N42_PIN_WLAN_REMOTE_WAKE  200
#define N42_WLAN_USB_PORT   "4"
/* the pmu gpio that holds the wi-fi chip in reset while low */
#define N42_PMU_GPIO_WLAN_RESET   10

#define TYPE_FOURSCORE_N42_MACHINE MACHINE_TYPE_NAME("fourscore-n42")
OBJECT_DECLARE_SIMPLE_TYPE(FourscoreN42MachineState, FOURSCORE_N42_MACHINE)

struct FourscoreN42MachineState {
    MachineState parent_obj;

    S5L8950State *soc;
    char *boot_bundle;
    char *skin;
    char *remote_token_file;
    uint16_t remote_port;
    FourscoreBundle bundle;
};

static void n42_cpu_reset(void *opaque)
{
    FourscoreN42MachineState *m = opaque;

    for (int i = 0; i < S5L8950_NUM_CPUS; i++) {
        cpu_reset(CPU(&m->soc->cpu[i]));
    }
    /* like iboot's handoff: svc mode, interrupts masked, mmu off, and boot_args in r0 */
    m->soc->cpu[0].env.regs[0] = m->bundle.r0;
    /* the kernel enables the timer before it can take the interrupt, so the deadline must not have passed */
    m->soc->cpu[0].env.cp15.c14_timer[GTIMER_VIRT].cval = INT64_MAX;
    cpu_set_pc(CPU(&m->soc->cpu[0]), m->bundle.entry);
}

static DeviceState *n42_connect_pmu(S5L8950State *soc)
{
    DeviceState *pmu = DEVICE(i2c_slave_create_simple(soc->i2c[0].bus, TYPE_D1972_PMU, N42_PMU_ADDR));

    qdev_connect_gpio_out_named(pmu, "irq", 0,
                                qdev_get_gpio_in_named(soc->gpio, "pin", N42_PIN_PMU_IRQ));
    qdev_connect_gpio_out_named(soc->gpio, "pin-out", N42_PIN_KEEPACT,
                                qdev_get_gpio_in_named(pmu, "keepact", 0));
    return pmu;
}

static void n42_connect_audio(S5L8950State *soc)
{
    DeviceState *codec = qdev_new(TYPE_CS42L65);
    I2CSlave *amp = i2c_slave_new(TYPE_CS35L19, N42_AMP_ADDR);

    object_property_set_link(OBJECT(codec), "port", OBJECT(&soc->i2s[0]), &error_abort);
    ssi_realize_and_unref(codec, soc->spi[N42_CODEC_SPI].bus, &error_fatal);
    qdev_connect_gpio_out_named(soc->gpio, "pin-out", N42_PIN_CODEC_CS,
                                qdev_get_gpio_in_named(codec, SSI_GPIO_CS, 0));
    object_property_set_link(OBJECT(amp), "port", OBJECT(&soc->mca[0]), &error_abort);
    i2c_slave_realize_and_unref(amp, soc->i2c[0].bus, &error_fatal);
}

static void n42_connect_wlan(S5L8950State *soc, DeviceState *pmu)
{
    USBDevice *usb = USB_DEVICE(qdev_new(TYPE_BCM4334));
    DeviceState *wlan = DEVICE(usb);
    NICInfo *nd = qemu_find_nic_info(TYPE_BCM4334, true, NULL);

    /* the chip keeps its own mac, because the device tree already told the driver which one it has */
    if (nd) {
        if (nd->netdev) {
            qdev_prop_set_netdev(wlan, "netdev", nd->netdev);
        }
        nd->instantiated = 1;
    }
    qdev_prop_set_string(wlan, "port", N42_WLAN_USB_PORT);
    usb_realize_and_unref(usb, &SYS_BUS_EHCI(&soc->ehci)->ehci.bus, &error_fatal);
    qdev_connect_gpio_out_named(pmu, "gpio", N42_PMU_GPIO_WLAN_RESET,
                                qdev_get_gpio_in_named(wlan, BCM4334_RESET, 0));
    qdev_connect_gpio_out_named(soc->gpio, "pin-out", N42_PIN_WLAN_HOST_READY,
                                qdev_get_gpio_in_named(wlan, BCM4334_HOST_READY, 0));
    qdev_connect_gpio_out_named(wlan, BCM4334_DEVICE_READY, 0,
                                qdev_get_gpio_in_named(soc->gpio, "line", N42_PIN_WLAN_DEVICE_READY));
    qdev_connect_gpio_out_named(wlan, BCM4334_REMOTE_WAKE, 0,
                                qdev_get_gpio_in_named(soc->gpio, "line", N42_PIN_WLAN_REMOTE_WAKE));
}

static void fourscore_n42_init(MachineState *machine)
{
    FourscoreN42MachineState *m = FOURSCORE_N42_MACHINE(machine);
    DriveInfo *dinfo;
    DeviceState *pmu;

    if (machine->ram_size != N42_DRAM_SIZE) {
        error_report("fourscore-n42: the a6 has exactly 1024 MiB of dram");
        exit(EXIT_FAILURE);
    }

    m->soc = S5L8950(object_new(TYPE_S5L8950));
    object_property_add_child(OBJECT(machine), "soc", OBJECT(m->soc));
    object_unref(OBJECT(m->soc));
    object_property_set_link(OBJECT(m->soc), "dram", OBJECT(machine->ram), &error_abort);
    /* the nand image is attached with -drive if=mtd,file=<image>,format=raw */
    dinfo = drive_get(IF_MTD, 0, 0);
    if (dinfo) {
        qdev_prop_set_drive_err(DEVICE(m->soc), "nand-drive", blk_by_legacy_dinfo(dinfo), &error_fatal);
    }
    qdev_prop_set_uint32(DEVICE(m->soc), "panel-width", N42_PANEL_WIDTH);
    qdev_prop_set_uint32(DEVICE(m->soc), "panel-height", N42_PANEL_HEIGHT);
    if (m->skin) {
        qdev_prop_set_string(DEVICE(m->soc), "skin-layout", m->skin);
    }
    if (m->remote_port) {
        if (!m->remote_token_file) {
            error_report("fourscore-n42: remote-port needs remote-token-file");
            exit(EXIT_FAILURE);
        }
        qdev_prop_set_uint16(DEVICE(m->soc), "remote-port", m->remote_port);
        qdev_prop_set_string(DEVICE(m->soc), "remote-token-file", m->remote_token_file);
    }
    if (machine->audiodev) {
        qdev_prop_set_string(DEVICE(m->soc), "audiodev", machine->audiodev);
    }
    qdev_realize(DEVICE(m->soc), NULL, &error_fatal);
    pmu = n42_connect_pmu(m->soc);
    i2c_slave_create_simple(m->soc->i2c[0].bus, TYPE_LM3534, N42_BACKLIGHT_ADDR);
    i2c_slave_create_simple(m->soc->i2c[0].bus, TYPE_THS7383, N42_TRISTAR_ADDR);
    n42_connect_audio(m->soc);
    n42_connect_wlan(m->soc, pmu);

    if (!m->boot_bundle) {
        /* qtest drives registers directly and never executes guest code */
        if (qtest_enabled()) {
            return;
        }
        error_report("fourscore-n42: pass boot-bundle=<file>");
        exit(EXIT_FAILURE);
    }
    fourscore_bundle_load(m->boot_bundle, S5L8950_DRAM_BASE, N42_DRAM_SIZE, N42_PANEL_WIDTH,
                          N42_PANEL_HEIGHT, &m->bundle, &error_fatal);
    if (m->bundle.fb_width) {
        s5l8930_displaypipe_set_boot_fb(&m->soc->displaypipe, m->bundle.fb_base, m->bundle.fb_width,
                                        m->bundle.fb_height, m->bundle.fb_stride);
    }
    qemu_register_reset(n42_cpu_reset, m);
}

static char *n42_get_boot_bundle(Object *obj, Error **errp)
{
    return g_strdup(FOURSCORE_N42_MACHINE(obj)->boot_bundle);
}

static void n42_set_boot_bundle(Object *obj, const char *value, Error **errp)
{
    FourscoreN42MachineState *m = FOURSCORE_N42_MACHINE(obj);

    g_free(m->boot_bundle);
    m->boot_bundle = g_strdup(value);
}

static char *n42_get_skin(Object *obj, Error **errp)
{
    return g_strdup(FOURSCORE_N42_MACHINE(obj)->skin);
}

static void n42_set_skin(Object *obj, const char *value, Error **errp)
{
    FourscoreN42MachineState *m = FOURSCORE_N42_MACHINE(obj);

    g_free(m->skin);
    m->skin = g_strdup(value);
}

static char *n42_get_remote_token_file(Object *obj, Error **errp)
{
    return g_strdup(FOURSCORE_N42_MACHINE(obj)->remote_token_file);
}

static void n42_set_remote_token_file(Object *obj, const char *value, Error **errp)
{
    FourscoreN42MachineState *m = FOURSCORE_N42_MACHINE(obj);

    g_free(m->remote_token_file);
    m->remote_token_file = g_strdup(value);
}

static void n42_get_remote_port(Object *obj, Visitor *v, const char *name, void *opaque, Error **errp)
{
    visit_type_uint16(v, name, &FOURSCORE_N42_MACHINE(obj)->remote_port, errp);
}

static void n42_set_remote_port(Object *obj, Visitor *v, const char *name, void *opaque, Error **errp)
{
    visit_type_uint16(v, name, &FOURSCORE_N42_MACHINE(obj)->remote_port, errp);
}

static void fourscore_n42_finalize(Object *obj)
{
    g_free(FOURSCORE_N42_MACHINE(obj)->boot_bundle);
    g_free(FOURSCORE_N42_MACHINE(obj)->skin);
    g_free(FOURSCORE_N42_MACHINE(obj)->remote_token_file);
}

static void fourscore_n42_class_init(ObjectClass *oc, const void *data)
{
    MachineClass *mc = MACHINE_CLASS(oc);

    mc->desc = "Fourscore iPhone 5 (n42ap, Apple A6 / S5L8950X)";
    mc->init = fourscore_n42_init;
    mc->default_cpu_type = ARM_CPU_TYPE_NAME("apple-swift");
    machine_add_audiodev_property(mc);
    mc->default_ram_size = N42_DRAM_SIZE;
    mc->default_ram_id = "dram";
    /* the soc creates its cores itself; the count, which includes the two helper cores, sizes tcg's threads */
    mc->min_cpus = N42_CORES;
    mc->max_cpus = N42_CORES;
    mc->default_cpus = N42_CORES;

    object_class_property_add_str(oc, "boot-bundle", n42_get_boot_bundle, n42_set_boot_bundle);
    object_class_property_set_description(oc, "boot-bundle",
        "kernel boot bundle from fourscore-tools kernel-prep, started instead of the securerom");
    object_class_property_add_str(oc, "skin", n42_get_skin, n42_set_skin);
    object_class_property_set_description(oc, "skin",
        "device frame layout (json) shown around the screen; its buttons take mouse clicks");
    object_class_property_add(oc, "remote-port", "uint16", n42_get_remote_port, n42_set_remote_port,
                              NULL, NULL);
    object_class_property_set_description(oc, "remote-port",
        "port of the web remote that drives the phone from another phone's browser; 0 for none");
    object_class_property_add_str(oc, "remote-token-file", n42_get_remote_token_file,
                                  n42_set_remote_token_file);
    object_class_property_set_description(oc, "remote-token-file",
        "file (mode 0600) holding the web remote's access code");
}

static const TypeInfo fourscore_n42_info = {
    .name = TYPE_FOURSCORE_N42_MACHINE,
    .parent = TYPE_MACHINE,
    .instance_size = sizeof(FourscoreN42MachineState),
    .instance_finalize = fourscore_n42_finalize,
    .class_init = fourscore_n42_class_init,
    .interfaces = arm_machine_interfaces,
};

static void fourscore_n42_register_types(void)
{
    type_register_static(&fourscore_n42_info);
}

type_init(fourscore_n42_register_types)
