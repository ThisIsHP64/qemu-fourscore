/*
 * fourscore s5l8950x helper core, see the header
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/units.h"
#include "qapi/error.h"
#include "hw/arm/s5l8950/helper-core.h"
#include "hw/arm/s5l8950/s5l8950.h"
#include "system/address-spaces.h"
#include "system/qtest.h"
#include "target/arm/arm-powerctl.h"

#define SPACE_SIZE        (4 * GiB)
#define FIRMWARE_WINDOW   (1 * MiB)
#define FIRMWARE_PRIORITY 10

bool s5l8950_helper_core_map(S5L8950HelperCore *core, uint32_t base)
{
    uint64_t dram_size = memory_region_size(core->dram);
    bool valid = base >= S5L8950_DRAM_BASE && base - S5L8950_DRAM_BASE <= dram_size - FIRMWARE_WINDOW;

    if (valid) {
        memory_region_set_alias_offset(&core->firmware, base - S5L8950_DRAM_BASE);
    }
    memory_region_set_enabled(&core->firmware, valid);
    return valid;
}

void s5l8950_helper_core_run(S5L8950HelperCore *core, bool run)
{
    /* qtest runs no guest code, so there is no cpu thread to switch */
    if (qtest_enabled()) {
        return;
    }
    if (run) {
        arm_set_cpu_on_and_reset(arm_cpu_mp_affinity(&core->cpu));
    } else {
        arm_set_cpu_off(arm_cpu_mp_affinity(&core->cpu));
    }
}

void s5l8950_helper_core_init(S5L8950HelperCore *core, Object *owner)
{
    object_initialize_child(owner, "core", &core->cpu, ARM_CPU_TYPE_NAME("cortex-a9"));
    memory_region_init(&core->space, owner, "helper-core-space", SPACE_SIZE);
}

bool s5l8950_helper_core_realize(S5L8950HelperCore *core, DeviceState *owner, int index, Error **errp)
{
    Object *cpu = OBJECT(&core->cpu);

    if (!core->dram) {
        error_setg(errp, "%s: dram link not set", object_get_typename(OBJECT(owner)));
        return false;
    }
    memory_region_init_alias(&core->sysmem_alias, OBJECT(owner), "helper-core-sysmem", get_system_memory(), 0,
                             SPACE_SIZE);
    memory_region_add_subregion(&core->space, 0, &core->sysmem_alias);
    memory_region_init_alias(&core->firmware, OBJECT(owner), "helper-core-firmware", core->dram, 0,
                             FIRMWARE_WINDOW);
    memory_region_set_enabled(&core->firmware, false);
    memory_region_add_subregion_overlap(&core->space, 0, &core->firmware, FIRMWARE_PRIORITY);

    if (!object_property_set_bool(cpu, "reset-hivecs", false, errp) ||
        !object_property_set_bool(cpu, "start-powered-off", true, errp) ||
        !object_property_set_link(cpu, "memory", OBJECT(&core->space), errp) ||
        !qdev_realize(DEVICE(&core->cpu), NULL, errp)) {
        return false;
    }
    /* the interrupt controller tells the cores apart by this number */
    if (CPU(&core->cpu)->cpu_index != index) {
        error_setg(errp, "%s: realized as core %d", object_get_typename(OBJECT(owner)),
                   CPU(&core->cpu)->cpu_index);
        return false;
    }
    return true;
}
