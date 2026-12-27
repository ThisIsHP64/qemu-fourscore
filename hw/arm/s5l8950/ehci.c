/*
 * fourscore s5l8950x usb host controller: a standard ehci with four root ports
 *
 * port 1 is unused, 2 is the baseband, and 4 is the wi-fi chip, both over hsic (the ports of /arm-io/usb-complex/
 * usb-ehci in the device tree). synopsys' own registers from +0x90 on are not modelled.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/module.h"
#include "hw/arm/s5l8950/s5l8950.h"

#define EHCI_ROOT_PORTS 4

static void s5l8950_ehci_class_init(ObjectClass *klass, const void *data)
{
    SysBusEHCIClass *k = SYS_BUS_EHCI_CLASS(klass);

    k->capsbase = 0;
    k->opregbase = 0x10;
    k->portnr = EHCI_ROOT_PORTS;
}

static const TypeInfo s5l8950_ehci_info = {
    .name = TYPE_S5L8950_EHCI,
    .parent = TYPE_SYS_BUS_EHCI,
    .class_init = s5l8950_ehci_class_init,
};

static void s5l8950_ehci_register_types(void)
{
    type_register_static(&s5l8950_ehci_info);
}

type_init(s5l8950_ehci_register_types)
