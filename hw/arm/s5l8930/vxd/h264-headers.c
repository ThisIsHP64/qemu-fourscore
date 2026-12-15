/*
 * fourscore vxd375: h.264 parameter sets rebuilt from the kernel's parsed copies
 *
 * the field layouts are those the 9b208 kext's parsers fill (sps 0x8045c538, pps 0x8045c07c,
 * scaling lists 0x8045a034); see vxd/h264-headers.h and docs/vxd375.md.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "h264-headers.h"

#define NAL_SPS             0x67    /* nal_ref_idc 3, type 7 */
#define NAL_PPS             0x68    /* nal_ref_idc 3, type 8 */
#define RBSP_MAX            0x1000u

const uint8_t vxd_h264_zigzag4x4[16] = {
    0, 1, 4, 8, 5, 2, 3, 6, 9, 12, 13, 10, 7, 11, 14, 15,
};

const uint8_t vxd_h264_zigzag8x8[64] = {
    0, 1, 8, 16, 9, 2, 3, 10, 17, 24, 32, 25, 18, 11, 4, 5,
    12, 19, 26, 33, 40, 48, 41, 34, 27, 20, 13, 6, 7, 14, 21, 28,
    35, 42, 49, 56, 57, 50, 43, 36, 29, 22, 15, 23, 30, 37, 44, 51,
    58, 59, 52, 45, 38, 31, 39, 46, 53, 60, 61, 54, 47, 55, 62, 63,
};

typedef struct BitWriter {
    uint8_t buf[RBSP_MAX];
    size_t bits;
    bool bad;
} BitWriter;

static uint32_t kword(const uint8_t *k, size_t off)
{
    return (uint32_t)k[off] | (uint32_t)k[off + 1] << 8 | (uint32_t)k[off + 2] << 16 |
           (uint32_t)k[off + 3] << 24;
}

static int32_t ksigned(const uint8_t *k, size_t off)
{
    return (int32_t)kword(k, off);
}

static void put_bits(BitWriter *w, uint32_t value, unsigned count)
{
    while (count--) {
        size_t byte = w->bits >> 3;

        if (byte >= RBSP_MAX) {
            w->bad = true;
            return;
        }
        if (!(w->bits & 7)) {
            w->buf[byte] = 0;
        }
        if ((value >> count) & 1) {
            w->buf[byte] |= 0x80 >> (w->bits & 7);
        }
        w->bits++;
    }
}

static void put_flag(BitWriter *w, uint32_t value)
{
    put_bits(w, value ? 1 : 0, 1);
}

/* exp-golomb: codeNum + 1 written with as many leading zeros as it has bits after the first */
static void put_ue(BitWriter *w, uint32_t value)
{
    uint64_t v = (uint64_t)value + 1;
    unsigned len = 0;

    while ((v >> len) > 1) {
        len++;
    }
    if (len > 31) {
        w->bad = true;
        return;
    }
    put_bits(w, 0, len);
    put_bits(w, (uint32_t)v, len + 1);
}

static void put_se(BitWriter *w, int32_t value)
{
    if (value == INT32_MIN) {
        w->bad = true;
        return;
    }
    put_ue(w, value > 0 ? 2u * (uint32_t)value - 1 : 2u * (uint32_t)-value);
}

/* field values the kernel bounds itself; checked again so a stale or torn structure fails cleanly */
static uint32_t bounded(BitWriter *w, uint32_t value, uint32_t max)
{
    if (value > max) {
        w->bad = true;
    }
    return value;
}

/*
 * one scaling list from the kernel's raster copy back into delta coding along the zig-zag scan.
 * a list that selected its default (delta to 0 at the first coefficient) is written that way again
 */
static void put_scaling_list(BitWriter *w, const uint8_t *list, const uint8_t *scan, unsigned size,
                             bool use_default)
{
    int last = 8;

    if (use_default) {
        put_se(w, -8);
        return;
    }
    for (unsigned j = 0; j < size; j++) {
        int value = list[scan[j]];
        int delta = value - last;

        if (!value) {
            w->bad = true;
            return;
        }
        /* the decoder wraps nextScale modulo 256, so any delta folds into a signed byte */
        delta = ((delta + 128) & 0xff) - 128;
        put_se(w, delta);
        last = value;
    }
}

static void put_scaling_lists(BitWriter *w, const uint8_t *k, unsigned count, size_t present,
                              size_t lists4, size_t lists8, size_t defaults)
{
    for (unsigned i = 0; i < count; i++) {
        bool on = k[present + i] != 0;

        put_flag(w, on);
        if (!on) {
            continue;
        }
        if (i < 6) {
            put_scaling_list(w, k + lists4 + i * 16, vxd_h264_zigzag4x4, 16, k[defaults + i] != 0);
        } else {
            put_scaling_list(w, k + lists8 + (i - 6) * 64, vxd_h264_zigzag8x8, 64, k[defaults + i] != 0);
        }
    }
}

/*
 * a vui with nothing but the bitstream restriction, or none. aspect, timing and hrd only matter
 * for display and buffering, which the kernel does itself
 */
static void put_vui(BitWriter *w, const uint8_t *k)
{
    bool restricted = kword(k, VXD_KSPS_VUI_PRESENT) && kword(k, VXD_KSPS_VUI_RESTRICTION);

    put_flag(w, restricted);
    if (!restricted) {
        return;
    }
    /* aspect ratio, overscan, video signal, chroma location, timing, nal and vcl hrd: absent */
    put_bits(w, 0, 7);
    put_flag(w, 0);         /* pic_struct_present_flag */
    put_flag(w, 1);         /* bitstream_restriction_flag */
    put_flag(w, kword(k, VXD_KSPS_VUI_MV_OVER_BOUNDS));
    put_ue(w, bounded(w, kword(k, VXD_KSPS_VUI_MAX_BYTES), 16));
    put_ue(w, bounded(w, kword(k, VXD_KSPS_VUI_MAX_BITS), 16));
    put_ue(w, bounded(w, kword(k, VXD_KSPS_VUI_MV_LEN_H), 16));
    put_ue(w, bounded(w, kword(k, VXD_KSPS_VUI_MV_LEN_V), 16));
    put_ue(w, bounded(w, kword(k, VXD_KSPS_VUI_NUM_REORDER), 16));
    put_ue(w, bounded(w, kword(k, VXD_KSPS_VUI_MAX_DEC_BUF), 16));
}

static bool high_profile(uint32_t profile)
{
    switch (profile) {
    case 100: case 110: case 122: case 244: case 44: case 83: case 86: case 118: case 128:
    case 138: case 139: case 134: case 135:
        return true;
    default:
        return false;
    }
}

/* rbsp_trailing_bits, then the nal header and emulation prevention into out */
static size_t finish_nal(BitWriter *w, uint8_t header, uint8_t *out, size_t cap)
{
    size_t len, n = 0;
    unsigned zeros = 0;

    put_bits(w, 1, 1);
    while (w->bits & 7) {
        put_bits(w, 0, 1);
    }
    if (w->bad || cap < 1) {
        return 0;
    }
    len = w->bits >> 3;
    out[n++] = header;
    for (size_t i = 0; i < len; i++) {
        if (zeros >= 2 && w->buf[i] <= 3) {
            if (n >= cap) {
                return 0;
            }
            out[n++] = 3;
            zeros = 0;
        }
        if (n >= cap) {
            return 0;
        }
        out[n++] = w->buf[i];
        zeros = w->buf[i] ? 0 : zeros + 1;
    }
    return n;
}

size_t vxd_h264_sps_nal(const uint8_t *k, uint8_t *out, size_t cap)
{
    BitWriter w = { .bits = 0 };
    uint32_t profile = kword(k, VXD_KSPS_PROFILE_IDC);
    uint32_t poc_type;

    if (!kword(k, VXD_KSPS_VALID)) {
        return 0;
    }
    put_bits(&w, bounded(&w, profile, 0xff), 8);
    for (unsigned i = 0; i < 4; i++) {
        put_flag(&w, kword(k, VXD_KSPS_CONSTRAINT0 + 4 * i));
    }
    put_bits(&w, bounded(&w, kword(k, VXD_KSPS_CONSTRAINT_REST), 0xf), 4);
    put_bits(&w, bounded(&w, kword(k, VXD_KSPS_LEVEL_IDC), 0xff), 8);
    put_ue(&w, bounded(&w, kword(k, VXD_KSPS_SPS_ID), 31));
    if (high_profile(profile)) {
        uint32_t chroma = bounded(&w, kword(k, VXD_KSPS_CHROMA_FORMAT_IDC), 3);
        bool scaling = kword(k, VXD_KSPS_SCALING_PRESENT) != 0;

        put_ue(&w, chroma);
        if (chroma == 3) {
            put_flag(&w, kword(k, VXD_KSPS_SEPARATE_PLANES));
        }
        put_ue(&w, bounded(&w, kword(k, VXD_KSPS_BIT_DEPTH_LUMA), 6));
        put_ue(&w, bounded(&w, kword(k, VXD_KSPS_BIT_DEPTH_CHROMA), 6));
        put_flag(&w, kword(k, VXD_KSPS_QPPRIME_BYPASS));
        put_flag(&w, scaling);
        if (scaling) {
            /* the kernel keeps eight lists, 4:4:4 would need twelve */
            if (chroma == 3) {
                return 0;
            }
            put_scaling_lists(&w, k, 8, VXD_KSPS_LIST_PRESENT, VXD_KSPS_LISTS_4X4, VXD_KSPS_LISTS_8X8,
                              VXD_KSPS_LIST_DEFAULT);
        }
    }
    put_ue(&w, bounded(&w, kword(k, VXD_KSPS_LOG2_MAX_FRAME_NUM), 12));
    poc_type = bounded(&w, kword(k, VXD_KSPS_POC_TYPE), 2);
    put_ue(&w, poc_type);
    if (poc_type == 0) {
        put_ue(&w, bounded(&w, kword(k, VXD_KSPS_LOG2_MAX_POC_LSB), 12));
    } else if (poc_type == 1) {
        uint32_t cycle = bounded(&w, kword(k, VXD_KSPS_POC_CYCLE_LEN), 255);

        put_flag(&w, kword(k, VXD_KSPS_DELTA_ALWAYS_ZERO));
        put_se(&w, ksigned(k, VXD_KSPS_OFFSET_NON_REF));
        put_se(&w, ksigned(k, VXD_KSPS_OFFSET_TOP_BOTTOM));
        put_ue(&w, cycle);
        for (uint32_t i = 0; i < cycle && !w.bad; i++) {
            put_se(&w, ksigned(k, VXD_KSPS_OFFSET_REF_FRAME + 4 * i));
        }
    }
    put_ue(&w, bounded(&w, kword(k, VXD_KSPS_MAX_NUM_REF_FRAMES), 16));
    put_flag(&w, kword(k, VXD_KSPS_GAPS_ALLOWED));
    put_ue(&w, bounded(&w, kword(k, VXD_KSPS_WIDTH_MBS), 0x1ff));
    put_ue(&w, bounded(&w, kword(k, VXD_KSPS_HEIGHT_MAP_UNITS), 0x1ff));
    put_flag(&w, kword(k, VXD_KSPS_FRAME_MBS_ONLY));
    if (!kword(k, VXD_KSPS_FRAME_MBS_ONLY)) {
        put_flag(&w, kword(k, VXD_KSPS_MB_ADAPTIVE));
    }
    put_flag(&w, kword(k, VXD_KSPS_DIRECT_8X8));
    put_flag(&w, kword(k, VXD_KSPS_CROPPING));
    if (kword(k, VXD_KSPS_CROPPING)) {
        for (unsigned i = 0; i < 4; i++) {
            put_ue(&w, bounded(&w, kword(k, VXD_KSPS_CROP_LEFT + 4 * i), 0x1fff));
        }
    }
    put_vui(&w, k);
    return finish_nal(&w, NAL_SPS, out, cap);
}

size_t vxd_h264_pps_nal(const uint8_t *k, uint8_t *out, size_t cap)
{
    BitWriter w = { .bits = 0 };
    bool t8x8 = kword(k, VXD_KPPS_TRANSFORM_8X8) != 0;
    bool scaling = kword(k, VXD_KPPS_SCALING_PRESENT) != 0;
    int32_t chroma_offset = ksigned(k, VXD_KPPS_CHROMA_QP_OFFSET);
    int32_t second_offset = ksigned(k, VXD_KPPS_SECOND_CHROMA_QP);

    put_ue(&w, bounded(&w, kword(k, VXD_KPPS_PPS_ID), 255));
    put_ue(&w, bounded(&w, kword(k, VXD_KPPS_SPS_ID), 31));
    put_flag(&w, kword(k, VXD_KPPS_ENTROPY_MODE));
    put_flag(&w, kword(k, VXD_KPPS_BOTTOM_FIELD_POC));
    /* slice groups (fmo) are refused by the kernel's parser, so a valid structure has none */
    put_ue(&w, bounded(&w, kword(k, VXD_KPPS_SLICE_GROUPS), 0));
    put_ue(&w, bounded(&w, kword(k, VXD_KPPS_NUM_REF_IDX_L0), 31));
    put_ue(&w, bounded(&w, kword(k, VXD_KPPS_NUM_REF_IDX_L1), 31));
    put_flag(&w, kword(k, VXD_KPPS_WEIGHTED_PRED));
    put_bits(&w, bounded(&w, kword(k, VXD_KPPS_WEIGHTED_BIPRED), 2), 2);
    put_se(&w, ksigned(k, VXD_KPPS_PIC_INIT_QP));
    put_se(&w, ksigned(k, VXD_KPPS_PIC_INIT_QS));
    put_se(&w, chroma_offset);
    put_flag(&w, kword(k, VXD_KPPS_DEBLOCK_CONTROL));
    put_flag(&w, kword(k, VXD_KPPS_CONSTRAINED_INTRA));
    put_flag(&w, kword(k, VXD_KPPS_REDUNDANT_PIC_CNT));
    /* the high profile tail is only needed when it says something the defaults do not */
    if (t8x8 || scaling || second_offset != chroma_offset) {
        put_flag(&w, t8x8);
        put_flag(&w, scaling);
        if (scaling) {
            put_scaling_lists(&w, k, 6 + 2 * t8x8, VXD_KPPS_LIST_PRESENT, VXD_KPPS_LISTS_4X4,
                              VXD_KPPS_LISTS_8X8, VXD_KPPS_LIST_DEFAULT);
        }
        put_se(&w, second_offset);
    }
    return finish_nal(&w, NAL_PPS, out, cap);
}
