/*
 * fourscore boot bundle loader, shared by the phone machines
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qapi/error.h"
#include "qemu/bswap.h"
#include "hw/core/loader.h"
#include "hw/arm/fourscore-bundle.h"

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

static bool bundle_in_dram(hwaddr base, uint64_t size, uint64_t addr, uint64_t len)
{
    return addr >= base && len <= size && addr - base <= size - len;
}

/* reads the video block of the boot_args segment; only a sane xrgb8888 mode inside dram is reported */
static void bundle_parse_fb(FourscoreBundle *bundle, const uint8_t *args, hwaddr dram_base,
                            uint64_t dram_size, uint32_t panel_width, uint32_t panel_height)
{
    const uint8_t *video = args + BOOT_ARGS_VIDEO;
    uint32_t base = ldl_le_p(video + BOOT_VIDEO_BASE);
    uint32_t stride = ldl_le_p(video + BOOT_VIDEO_STRIDE);
    uint32_t width = ldl_le_p(video + BOOT_VIDEO_WIDTH);
    uint32_t height = ldl_le_p(video + BOOT_VIDEO_HEIGHT);
    uint32_t depth = ldl_le_p(video + BOOT_VIDEO_DEPTH);

    if (!base || depth != BOOT_VIDEO_XRGB_BITS || width == 0 || height == 0 ||
        width > panel_width || height > panel_height || stride < width * 4 ||
        !bundle_in_dram(dram_base, dram_size, base, (uint64_t)stride * height)) {
        return;
    }
    bundle->fb_base = base;
    bundle->fb_width = width;
    bundle->fb_height = height;
    bundle->fb_stride = stride;
}

typedef struct BundleRange {
    uint64_t start;
    uint64_t end;
} BundleRange;

static int bundle_compare_ranges(const void *a, const void *b)
{
    const BundleRange *x = a, *y = b;

    return x->start < y->start ? -1 : x->start > y->start;
}

/*
 * zeroes the gaps between the segments below boot_args on every reset, as iboot does. they hold the
 * kernel's zero filled data, and a kernel that finds the values of the last boot there hangs
 */
static void bundle_clear_gaps(BundleRange *ranges, uint32_t count, uint64_t boot_args)
{
    uint64_t end;

    qsort(ranges, count, sizeof(*ranges), bundle_compare_ranges);
    end = ranges[0].start;
    for (uint32_t i = 0; i < count && ranges[i].start <= boot_args; i++) {
        if (ranges[i].start > end) {
            g_autofree char *name = g_strdup_printf("bundle-zero%u", i);
            g_autofree uint8_t *zeros = g_malloc0(ranges[i].start - end);

            rom_add_blob_fixed(name, zeros, ranges[i].start - end, end);
        }
        end = MAX(end, ranges[i].end);
    }
}

bool fourscore_bundle_load(const char *path, hwaddr dram_base, uint64_t dram_size,
                           uint32_t panel_width, uint32_t panel_height,
                           FourscoreBundle *bundle, Error **errp)
{
    g_autofree uint8_t *data = NULL;
    g_autoptr(GError) gerr = NULL;
    gsize len = 0;
    uint32_t count;
    uint64_t data_off;
    BundleRange ranges[BUNDLE_MAX_SEGMENTS];

    memset(bundle, 0, sizeof(*bundle));
    if (!g_file_get_contents(path, (gchar **)&data, &len, &gerr)) {
        error_setg(errp, "cannot read boot bundle '%s': %s", path, gerr->message);
        return false;
    }
    if (len < BUNDLE_HEADER_BYTES || memcmp(data, BUNDLE_MAGIC, 4) ||
        ldl_le_p(data + 4) != BUNDLE_VERSION) {
        error_setg(errp, "'%s' is not a fourscore boot bundle (run fourscore-tools kernel-prep)",
                   path);
        return false;
    }
    bundle->entry = ldl_le_p(data + 8);
    bundle->r0 = ldl_le_p(data + 12);
    count = ldl_le_p(data + 16);
    if (count == 0 || count > BUNDLE_MAX_SEGMENTS ||
        BUNDLE_HEADER_BYTES + (uint64_t)count * BUNDLE_SEGMENT_BYTES > len) {
        error_setg(errp, "boot bundle has a bad segment table");
        return false;
    }
    if (!bundle_in_dram(dram_base, dram_size, bundle->entry, 4) ||
        !bundle_in_dram(dram_base, dram_size, bundle->r0, 4)) {
        error_setg(errp, "boot bundle entry 0x%08x or argument 0x%08x lies outside dram",
                   bundle->entry, bundle->r0);
        return false;
    }
    data_off = BUNDLE_HEADER_BYTES + (uint64_t)count * BUNDLE_SEGMENT_BYTES;
    for (uint32_t i = 0; i < count; i++) {
        const uint8_t *rec = data + BUNDLE_HEADER_BYTES + i * BUNDLE_SEGMENT_BYTES;
        uint32_t phys = ldl_le_p(rec);
        uint32_t seg_len = ldl_le_p(rec + 4);
        g_autofree char *name = NULL;

        if (!bundle_in_dram(dram_base, dram_size, phys, seg_len) || seg_len > len - data_off) {
            error_setg(errp, "boot bundle segment %u (0x%08x, %u bytes) is out of range",
                       i, phys, seg_len);
            return false;
        }
        ranges[i] = (BundleRange){ phys, (uint64_t)phys + seg_len };
        if (seg_len) {
            name = g_strdup_printf("bundle%u", i);
            rom_add_blob_fixed(name, data + data_off, seg_len, phys);
        }
        if (phys == bundle->r0 && seg_len >= BOOT_ARGS_BYTES) {
            bundle_parse_fb(bundle, data + data_off, dram_base, dram_size, panel_width, panel_height);
        }
        data_off += seg_len;
    }
    bundle_clear_gaps(ranges, count, bundle->r0);
    return true;
}
