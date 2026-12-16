/*
 * fourscore n90ap board: iphone 4 (gsm, iPhone3,1)
 *
 * the board wires up what is outside the soc: 512m of dram and the boot image.
 * two boot modes exist:
 *   -bios <securerom>            cold boot from the mask rom, exactly like silicon
 *   -M fourscore-n90,stage=<img> start a decrypted later stage (llb, ibss, ibec,
 *                                iboot) directly, which skips the rom usb path
 *   -M fourscore-n90,boot-bundle=<file>
 *                                start the kernel directly from a bundle built by
 *                                fourscore-tools kernel-prep, standing in for iboot
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qapi/error.h"
#include "qemu/error-report.h"
#include "qemu/units.h"
#include "hw/core/boards.h"
#include "hw/core/loader.h"
#include "hw/arm/machines-qom.h"
#include "system/qtest.h"
#include "system/reset.h"
#include "target/arm/cpu.h"
#include "qapi/visitor.h"
#include "system/blockdev.h"
#include "system/block-backend.h"
#include "hw/core/qdev-properties-system.h"
#include "hw/arm/s5l8930/s5l8930.h"

#define N90_DRAM_SIZE (512 * MiB)

/* every iboot family image starts with a vector table whose reset slot is base + 0x40 */
#define STAGE_RESET_SLOT   0x20
#define STAGE_ENTRY_OFFSET 0x40
#define STAGE_BANNER       0x200

#define TYPE_FOURSCORE_N90_MACHINE MACHINE_TYPE_NAME("fourscore-n90")
OBJECT_DECLARE_SIMPLE_TYPE(FourscoreN90MachineState, FOURSCORE_N90_MACHINE)

struct FourscoreN90MachineState {
    MachineState parent_obj;

    S5L8930State *soc;
    char *stage;
    char *boot_bundle;
    char *skin;
    /* web remote port (0 for none) and the file with its access code */
    uint16_t remote_port;
    char *remote_token_file;
    uint32_t entry;
    /* first argument register at entry, the kernel's boot_args pointer */
    uint32_t entry_r0;
    uint64_t ecid;
};

/* boot bundle container, see tools/fourscore_tools/kernelboot.py */
#define BUNDLE_MAGIC        "FSBT"
#define BUNDLE_VERSION      1
#define BUNDLE_HEADER_BYTES 20
#define BUNDLE_SEGMENT_BYTES 8
#define BUNDLE_MAX_SEGMENTS 64

/* boot_args layout (kernelboot.py): 6 word video block at offset 20, then base, display, stride, w, h, depth */
#define BOOT_ARGS_BYTES      320
#define BOOT_ARGS_VIDEO      20
#define BOOT_VIDEO_BASE      0
#define BOOT_VIDEO_STRIDE    8
#define BOOT_VIDEO_WIDTH     12
#define BOOT_VIDEO_HEIGHT    16
#define BOOT_VIDEO_DEPTH     20
#define BOOT_VIDEO_XRGB_BITS 32

/*
 * iboot refuses to run ("this unit is not supported") unless bits 15:10 of the
 * high ecid word exceed 16, so the synthetic default has to satisfy that.
 * it is fixed so runs are reproducible; override it per virtual device.
 */
#define N90_DEFAULT_ECID 0x0000a3d1c5c0e004ULL
#define N90_ECID_HI_UNIT_SHIFT 10
#define N90_ECID_HI_UNIT_MASK  0x3f
#define N90_ECID_HI_UNIT_MIN   17

static void n90_cpu_reset(void *opaque)
{
    FourscoreN90MachineState *m = opaque;
    CPUState *cs = CPU(&m->soc->cpu);

    cpu_reset(cs);
    /* a bundle boot enters like iboot's handoff: svc mode, interrupts masked, mmu off */
    ARM_CPU(cs)->env.regs[0] = m->entry_r0;
    cpu_set_pc(cs, m->entry);
}

static bool n90_in_dram(uint64_t addr, uint64_t len)
{
    return addr >= S5L8930_DRAM_BASE && len <= N90_DRAM_SIZE &&
           addr - S5L8930_DRAM_BASE <= N90_DRAM_SIZE - len;
}

/* reads the video block of the boot_args segment; only a sane xrgb8888 mode inside dram is shown */
static void n90_parse_boot_fb(FourscoreN90MachineState *m, const uint8_t *args)
{
    const uint8_t *video = args + BOOT_ARGS_VIDEO;
    uint32_t base = ldl_le_p(video + BOOT_VIDEO_BASE);
    uint32_t stride = ldl_le_p(video + BOOT_VIDEO_STRIDE);
    uint32_t width = ldl_le_p(video + BOOT_VIDEO_WIDTH);
    uint32_t height = ldl_le_p(video + BOOT_VIDEO_HEIGHT);
    uint32_t depth = ldl_le_p(video + BOOT_VIDEO_DEPTH);

    if (!base || depth != BOOT_VIDEO_XRGB_BITS || width == 0 || height == 0 ||
        width > N90_PANEL_WIDTH || height > N90_PANEL_HEIGHT || stride < width * 4 ||
        !n90_in_dram(base, (uint64_t)stride * height)) {
        return;
    }
    s5l8930_displaypipe_set_boot_fb(&m->soc->displaypipe, base, width, height, stride);
}

/* loads every segment of a kernel-prep bundle and arms the reset hook; all fields are untrusted */
static bool n90_load_bundle(FourscoreN90MachineState *m, Error **errp)
{
    g_autofree uint8_t *data = NULL;
    g_autoptr(GError) gerr = NULL;
    gsize len = 0;
    uint32_t entry, r0, count;
    uint64_t data_off;

    if (!g_file_get_contents(m->boot_bundle, (gchar **)&data, &len, &gerr)) {
        error_setg(errp, "cannot read boot bundle '%s': %s", m->boot_bundle, gerr->message);
        return false;
    }
    if (len < BUNDLE_HEADER_BYTES || memcmp(data, BUNDLE_MAGIC, 4) ||
        ldl_le_p(data + 4) != BUNDLE_VERSION) {
        error_setg(errp, "'%s' is not a fourscore boot bundle (run fourscore-tools kernel-prep)",
                   m->boot_bundle);
        return false;
    }
    entry = ldl_le_p(data + 8);
    r0 = ldl_le_p(data + 12);
    count = ldl_le_p(data + 16);
    if (count == 0 || count > BUNDLE_MAX_SEGMENTS ||
        BUNDLE_HEADER_BYTES + (uint64_t)count * BUNDLE_SEGMENT_BYTES > len) {
        error_setg(errp, "boot bundle has a bad segment table");
        return false;
    }
    if (!n90_in_dram(entry, 4) || !n90_in_dram(r0, 4)) {
        error_setg(errp, "boot bundle entry 0x%08x or argument 0x%08x lies outside dram", entry, r0);
        return false;
    }
    data_off = BUNDLE_HEADER_BYTES + (uint64_t)count * BUNDLE_SEGMENT_BYTES;
    for (uint32_t i = 0; i < count; i++) {
        const uint8_t *rec = data + BUNDLE_HEADER_BYTES + i * BUNDLE_SEGMENT_BYTES;
        uint32_t phys = ldl_le_p(rec);
        uint32_t seg_len = ldl_le_p(rec + 4);
        g_autofree char *name = NULL;

        if (!n90_in_dram(phys, seg_len) || seg_len > len - data_off) {
            error_setg(errp, "boot bundle segment %u (0x%08x, %u bytes) is out of range",
                       i, phys, seg_len);
            return false;
        }
        if (seg_len) {
            name = g_strdup_printf("bundle%u", i);
            rom_add_blob_fixed(name, data + data_off, seg_len, phys);
        }
        if (phys == r0 && seg_len >= BOOT_ARGS_BYTES) {
            n90_parse_boot_fb(m, data + data_off);
        }
        data_off += seg_len;
    }
    m->entry = entry;
    m->entry_r0 = r0;
    qemu_register_reset(n90_cpu_reset, m);
    return true;
}

static bool n90_load_stage(FourscoreN90MachineState *m, Error **errp)
{
    g_autofree uint8_t *data = NULL;
    g_autoptr(GError) gerr = NULL;
    gsize len = 0;
    uint32_t base;

    if (!g_file_get_contents(m->stage, (gchar **)&data, &len, &gerr)) {
        error_setg(errp, "cannot read stage '%s': %s", m->stage, gerr->message);
        return false;
    }
    if (len < STAGE_BANNER + 0x40 || memcmp(data + STAGE_BANNER + 0x80, "iBoot-", 6)) {
        error_setg(errp, "'%s' is not a decrypted iboot family image "
                   "(run fourscore-tools extract first)", m->stage);
        return false;
    }
    base = ldl_le_p(data + STAGE_RESET_SLOT) - STAGE_ENTRY_OFFSET;
    /* the image must land wholly inside dram or sram, otherwise it is not an n90 image */
    if (!((base >= S5L8930_DRAM_BASE && base + len <= S5L8930_DRAM_BASE + N90_DRAM_SIZE) ||
          (base >= S5L8930_SRAM_BASE && base + len <= S5L8930_SRAM_BASE + S5L8930_SRAM_SIZE))) {
        error_setg(errp, "stage '%s' links at 0x%08x, outside dram and sram",
                   m->stage, base);
        return false;
    }
    rom_add_blob_fixed("stage", data, len, base);
    m->entry = base;
    qemu_register_reset(n90_cpu_reset, m);
    return true;
}

static void fourscore_n90_init(MachineState *machine)
{
    FourscoreN90MachineState *m = FOURSCORE_N90_MACHINE(machine);
    MachineClass *mc = MACHINE_GET_CLASS(machine);

    if (machine->ram_size != mc->default_ram_size) {
        error_report("fourscore-n90: the a4 has exactly 512 MiB of dram");
        exit(EXIT_FAILURE);
    }

    m->soc = S5L8930(object_new(TYPE_S5L8930));
    object_property_add_child(OBJECT(machine), "soc", OBJECT(m->soc));
    object_unref(OBJECT(m->soc));
    object_property_set_link(OBJECT(m->soc), "dram", OBJECT(machine->ram),
                             &error_abort);
    if ((((m->ecid >> 32) >> N90_ECID_HI_UNIT_SHIFT) & N90_ECID_HI_UNIT_MASK) <
        N90_ECID_HI_UNIT_MIN) {
        warn_report("fourscore-n90: ecid 0x%016" PRIx64 " has a high word "
                    "field (bits 47:42) of at most 16; iboot will halt with "
                    "'this unit is not supported'", m->ecid);
    }
    object_property_set_uint(OBJECT(m->soc), "ecid", m->ecid, &error_abort);
    if (m->skin) {
        object_property_set_str(OBJECT(m->soc), "skin-layout", m->skin, &error_abort);
    }
    if (machine->audiodev) {
        object_property_set_str(OBJECT(m->soc), "audiodev", machine->audiodev, &error_abort);
    }
    if (m->remote_port) {
        if (!m->remote_token_file) {
            error_report("fourscore-n90: remote-port needs remote-token-file");
            exit(EXIT_FAILURE);
        }
        object_property_set_uint(OBJECT(m->soc), "remote-port", m->remote_port, &error_abort);
        object_property_set_str(OBJECT(m->soc), "remote-token-file", m->remote_token_file,
                                &error_abort);
    }
    /* a later stage expects the clock tree llb would have programmed */
    object_property_set_bool(OBJECT(m->soc), "preset-clocks",
                             m->stage != NULL || m->boot_bundle != NULL, &error_abort);
    /* the nand image is attached with -drive if=mtd,file=<image>,format=raw */
    {
        DriveInfo *dinfo = drive_get(IF_MTD, 0, 0);

        if (dinfo) {
            qdev_prop_set_drive_err(DEVICE(m->soc), "nand-drive",
                                    blk_by_legacy_dinfo(dinfo), &error_fatal);
        }
    }
    qdev_realize(DEVICE(m->soc), NULL, &error_fatal);

    /* qtest drives registers directly and never executes guest code */
    if (qtest_enabled()) {
        return;
    }
    /* with a stage image the securerom is optional; without it the rom region reads as zero */
    if (machine->firmware) {
        s5l8930_load_securerom(m->soc, machine->firmware, &error_fatal);
    }
    if (m->stage && m->boot_bundle) {
        error_report("fourscore-n90: stage and boot-bundle are mutually exclusive");
        exit(EXIT_FAILURE);
    }
    if (m->stage) {
        n90_load_stage(m, &error_fatal);
    } else if (m->boot_bundle) {
        n90_load_bundle(m, &error_fatal);
    } else if (!machine->firmware) {
        error_report("fourscore-n90: pass -bios <securerom>, stage=<image> or boot-bundle=<file>");
        exit(EXIT_FAILURE);
    }
}

static char *n90_get_stage(Object *obj, Error **errp)
{
    return g_strdup(FOURSCORE_N90_MACHINE(obj)->stage);
}

static void n90_set_stage(Object *obj, const char *value, Error **errp)
{
    FourscoreN90MachineState *m = FOURSCORE_N90_MACHINE(obj);

    g_free(m->stage);
    m->stage = g_strdup(value);
}

static char *n90_get_boot_bundle(Object *obj, Error **errp)
{
    return g_strdup(FOURSCORE_N90_MACHINE(obj)->boot_bundle);
}

static void n90_set_boot_bundle(Object *obj, const char *value, Error **errp)
{
    FourscoreN90MachineState *m = FOURSCORE_N90_MACHINE(obj);

    g_free(m->boot_bundle);
    m->boot_bundle = g_strdup(value);
}

static char *n90_get_skin(Object *obj, Error **errp)
{
    return g_strdup(FOURSCORE_N90_MACHINE(obj)->skin);
}

static void n90_set_skin(Object *obj, const char *value, Error **errp)
{
    FourscoreN90MachineState *m = FOURSCORE_N90_MACHINE(obj);

    g_free(m->skin);
    m->skin = g_strdup(value);
}

static char *n90_get_remote_token_file(Object *obj, Error **errp)
{
    return g_strdup(FOURSCORE_N90_MACHINE(obj)->remote_token_file);
}

static void n90_set_remote_token_file(Object *obj, const char *value, Error **errp)
{
    FourscoreN90MachineState *m = FOURSCORE_N90_MACHINE(obj);

    g_free(m->remote_token_file);
    m->remote_token_file = g_strdup(value);
}

static void n90_get_remote_port(Object *obj, Visitor *v, const char *name,
                                void *opaque, Error **errp)
{
    visit_type_uint16(v, name, &FOURSCORE_N90_MACHINE(obj)->remote_port, errp);
}

static void n90_set_remote_port(Object *obj, Visitor *v, const char *name,
                                void *opaque, Error **errp)
{
    visit_type_uint16(v, name, &FOURSCORE_N90_MACHINE(obj)->remote_port, errp);
}

static void n90_get_ecid(Object *obj, Visitor *v, const char *name,
                         void *opaque, Error **errp)
{
    visit_type_uint64(v, name, &FOURSCORE_N90_MACHINE(obj)->ecid, errp);
}

static void n90_set_ecid(Object *obj, Visitor *v, const char *name,
                         void *opaque, Error **errp)
{
    visit_type_uint64(v, name, &FOURSCORE_N90_MACHINE(obj)->ecid, errp);
}

static void fourscore_n90_instance_init(Object *obj)
{
    FOURSCORE_N90_MACHINE(obj)->ecid = N90_DEFAULT_ECID;
}

static void fourscore_n90_finalize(Object *obj)
{
    g_free(FOURSCORE_N90_MACHINE(obj)->stage);
    g_free(FOURSCORE_N90_MACHINE(obj)->boot_bundle);
    g_free(FOURSCORE_N90_MACHINE(obj)->skin);
    g_free(FOURSCORE_N90_MACHINE(obj)->remote_token_file);
}

static void fourscore_n90_class_init(ObjectClass *oc, const void *data)
{
    MachineClass *mc = MACHINE_CLASS(oc);

    mc->desc = "Fourscore iPhone 4 GSM (n90ap, Apple A4 / S5L8930)";
    mc->init = fourscore_n90_init;
    mc->default_cpu_type = ARM_CPU_TYPE_NAME("cortex-a8");
    mc->default_ram_size = N90_DRAM_SIZE;
    mc->default_ram_id = "dram";
    /* the application core plus the iop core; the soc creates both, the count sizes tcg's threads */
    mc->min_cpus = 2;
    mc->max_cpus = 2;
    mc->default_cpus = 2;
    machine_add_audiodev_property(mc);

    object_class_property_add_str(oc, "stage", n90_get_stage, n90_set_stage);
    object_class_property_set_description(oc, "stage",
        "decrypted llb/ibss/ibec/iboot image to start instead of the securerom");
    object_class_property_add_str(oc, "boot-bundle", n90_get_boot_bundle, n90_set_boot_bundle);
    object_class_property_set_description(oc, "boot-bundle",
        "kernel boot bundle from fourscore-tools kernel-prep, started instead of the securerom");
    object_class_property_add_str(oc, "skin", n90_get_skin, n90_set_skin);
    object_class_property_set_description(oc, "skin",
        "device frame layout (json) shown around the screen; its buttons take mouse clicks");
    object_class_property_add(oc, "remote-port", "uint16", n90_get_remote_port, n90_set_remote_port,
                              NULL, NULL);
    object_class_property_set_description(oc, "remote-port",
        "port of the web remote that drives the phone from another phone's browser; 0 for none");
    object_class_property_add_str(oc, "remote-token-file", n90_get_remote_token_file,
                                  n90_set_remote_token_file);
    object_class_property_set_description(oc, "remote-token-file",
        "file (mode 0600) holding the web remote's access code");
    object_class_property_add(oc, "ecid", "uint64", n90_get_ecid, n90_set_ecid,
                              NULL, NULL);
    object_class_property_set_description(oc, "ecid",
        "unique chip id of this virtual device (never a real device's)");
}

static const TypeInfo fourscore_n90_info = {
    .name = TYPE_FOURSCORE_N90_MACHINE,
    .parent = TYPE_MACHINE,
    .instance_size = sizeof(FourscoreN90MachineState),
    .instance_init = fourscore_n90_instance_init,
    .instance_finalize = fourscore_n90_finalize,
    .class_init = fourscore_n90_class_init,
    .interfaces = arm_machine_interfaces,
};

static void fourscore_n90_register_types(void)
{
    type_register_static(&fourscore_n90_info);
}

type_init(fourscore_n90_register_types)
