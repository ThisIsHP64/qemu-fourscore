/*
 * fourscore s5l8950x apple interrupt controller, revision 1
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_ARM_S5L8950_AIC_H
#define HW_ARM_S5L8950_AIC_H

#include "hw/core/sysbus.h"
#include "qom/object.h"

#define TYPE_S5L8950_AIC "s5l8950-aic"
OBJECT_DECLARE_SIMPLE_TYPE(S5L8950AICState, S5L8950_AIC)

#define S5L8950_AIC_SIZE    0x10000
#define S5L8950_AIC_IRQS    192
#define S5L8950_AIC_WORDS   (S5L8950_AIC_IRQS / 32)
#define S5L8950_AIC_CPUS    2

struct S5L8950AICState {
    SysBusDevice parent_obj;

    MemoryRegion iomem;
    qemu_irq cpu_irq[S5L8950_AIC_CPUS];

    uint32_t config;
    /* input lines, software requests, and masks (1 is masked), one bit per interrupt */
    uint32_t line[S5L8950_AIC_WORDS];
    uint32_t sw[S5L8950_AIC_WORDS];
    uint32_t mask[S5L8950_AIC_WORDS];
    uint32_t target[S5L8950_AIC_IRQS];
    /* per core: interrupts between processors pending and masked, and the local timer's setup words */
    uint32_t ipi_pending[S5L8950_AIC_CPUS];
    uint32_t ipi_mask[S5L8950_AIC_CPUS];
    uint32_t local_config[S5L8950_AIC_CPUS];
    uint32_t local_mask[S5L8950_AIC_CPUS];
};

#endif
