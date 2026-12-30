/*
 * fourscore boot bundle: kernel, device tree, and boot_args laid out by fourscore-tools
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_ARM_FOURSCORE_BUNDLE_H
#define HW_ARM_FOURSCORE_BUNDLE_H

#include "exec/hwaddr.h"

typedef struct FourscoreBundle {
    /* physical entry point and the boot_args pointer it takes in r0 */
    uint32_t entry;
    uint32_t r0;
    /* boot framebuffer named by boot_args, always xrgb8888; the width is zero when there is none */
    uint32_t fb_base;
    uint32_t fb_width;
    uint32_t fb_height;
    uint32_t fb_stride;
} FourscoreBundle;

/*
 * registers every segment of the bundle as a rom blob, so a reset loads it again, and the
 * gaps between those of the kernel as zeros. everything in the file is checked against the dram range given,
 * and a framebuffer larger than the panel is ignored
 */
bool fourscore_bundle_load(const char *path, hwaddr dram_base, uint64_t dram_size,
                           uint32_t panel_width, uint32_t panel_height,
                           FourscoreBundle *bundle, Error **errp);

#endif
