/*
 * fourscore vxd375: h.264 parameter sets rebuilt from the kernel's parsed copies
 *
 * AppleVXD375 parses each sequence and picture parameter set into its own structures and never
 * hands the raw units to the core. the emulated decoder reads those structures (through the
 * decoder object the vxd kernel patch passes in every render message) and writes them back out
 * as nal units for the host decoder. of the vui only the bitstream restriction is carried over:
 * the reorder depth decides how long the host decoder holds pictures back, and it has to match
 * the kernel's, which shows a picture only once that many later ones are decoded.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_ARM_S5L8930_VXD_H264_HEADERS_H
#define HW_ARM_S5L8930_VXD_H264_HEADERS_H

#include <stddef.h>
#include <stdint.h>

/* sizes of the kernel's allocations (0x8045c642 and 0x8045c0d4 in the 9b208 kext) */
#define VXD_H264_KSPS_SIZE      0x968u
#define VXD_H264_KPPS_SIZE      0x1b0u

/* kernel sps fields, all u32 unless marked */
#define VXD_KSPS_VALID              0x000
#define VXD_KSPS_PROFILE_IDC        0x004
#define VXD_KSPS_CONSTRAINT0        0x008   /* constraint_set0..3 flags, one word each */
#define VXD_KSPS_CONSTRAINT_REST    0x018   /* constraint_set4, 5 and reserved_zero_2bits, 4 bits */
#define VXD_KSPS_LEVEL_IDC          0x01c
#define VXD_KSPS_SPS_ID             0x020
#define VXD_KSPS_CHROMA_FORMAT_IDC  0x024
#define VXD_KSPS_SEPARATE_PLANES    0x028
#define VXD_KSPS_BIT_DEPTH_LUMA     0x02c   /* minus 8 */
#define VXD_KSPS_BIT_DEPTH_CHROMA   0x030   /* minus 8 */
#define VXD_KSPS_QPPRIME_BYPASS     0x034
#define VXD_KSPS_SCALING_PRESENT    0x038
#define VXD_KSPS_LIST_PRESENT       0x03c   /* u8 [8] */
#define VXD_KSPS_LISTS_4X4          0x044   /* u8 [6][16], raster order */
#define VXD_KSPS_LISTS_8X8          0x0a4   /* u8 [2][64], raster order */
#define VXD_KSPS_LIST_DEFAULT       0x124   /* u8 [8], use default list */
#define VXD_KSPS_LOG2_MAX_FRAME_NUM 0x12c   /* minus 4 */
#define VXD_KSPS_POC_TYPE           0x130
#define VXD_KSPS_LOG2_MAX_POC_LSB   0x134   /* minus 4 */
#define VXD_KSPS_DELTA_ALWAYS_ZERO  0x138
#define VXD_KSPS_OFFSET_NON_REF     0x13c   /* signed */
#define VXD_KSPS_OFFSET_TOP_BOTTOM  0x140   /* signed */
#define VXD_KSPS_POC_CYCLE_LEN      0x144
#define VXD_KSPS_OFFSET_REF_FRAME   0x148   /* s32 [255] */
#define VXD_KSPS_MAX_NUM_REF_FRAMES 0x548
#define VXD_KSPS_GAPS_ALLOWED       0x54c
#define VXD_KSPS_WIDTH_MBS          0x550   /* minus 1 */
#define VXD_KSPS_HEIGHT_MAP_UNITS   0x554   /* minus 1 */
#define VXD_KSPS_FRAME_MBS_ONLY     0x558
#define VXD_KSPS_MB_ADAPTIVE        0x55c
#define VXD_KSPS_DIRECT_8X8         0x560
#define VXD_KSPS_CROPPING           0x564
#define VXD_KSPS_CROP_LEFT          0x568   /* then right, top, bottom */
#define VXD_KSPS_VUI_PRESENT        0x578
/* the vui structure follows at 0x57c (parser 0x8045a29c); only its reorder limits are carried */
#define VXD_KSPS_VUI_RESTRICTION    0x920   /* bitstream_restriction_flag */
#define VXD_KSPS_VUI_MV_OVER_BOUNDS 0x924
#define VXD_KSPS_VUI_MAX_BYTES      0x928   /* max_bytes_per_pic_denom */
#define VXD_KSPS_VUI_MAX_BITS       0x92c   /* max_bits_per_mb_denom */
#define VXD_KSPS_VUI_MV_LEN_V       0x930   /* log2_max_mv_length_vertical */
#define VXD_KSPS_VUI_MV_LEN_H       0x934   /* log2_max_mv_length_horizontal */
#define VXD_KSPS_VUI_NUM_REORDER    0x938   /* max_num_reorder_frames */
#define VXD_KSPS_VUI_MAX_DEC_BUF    0x93c   /* max_dec_frame_buffering */

/* kernel pps fields */
#define VXD_KPPS_PPS_ID             0x004
#define VXD_KPPS_SPS_ID             0x008
#define VXD_KPPS_ENTROPY_MODE       0x00c
#define VXD_KPPS_BOTTOM_FIELD_POC   0x010
#define VXD_KPPS_SLICE_GROUPS       0x014   /* minus 1, the kernel rejects anything but 0 */
#define VXD_KPPS_NUM_REF_IDX_L0     0x08c   /* minus 1 */
#define VXD_KPPS_NUM_REF_IDX_L1     0x090   /* minus 1 */
#define VXD_KPPS_WEIGHTED_PRED      0x094
#define VXD_KPPS_WEIGHTED_BIPRED    0x098
#define VXD_KPPS_PIC_INIT_QP        0x09c   /* minus 26, signed */
#define VXD_KPPS_PIC_INIT_QS        0x0a0   /* minus 26, signed */
#define VXD_KPPS_CHROMA_QP_OFFSET   0x0a4   /* signed */
#define VXD_KPPS_DEBLOCK_CONTROL    0x0a8
#define VXD_KPPS_CONSTRAINED_INTRA  0x0ac
#define VXD_KPPS_REDUNDANT_PIC_CNT  0x0b0
#define VXD_KPPS_TRANSFORM_8X8      0x0b4
#define VXD_KPPS_SCALING_PRESENT    0x0b8
#define VXD_KPPS_LIST_PRESENT       0x0bc   /* u8 [8] */
#define VXD_KPPS_LISTS_4X4          0x0c4   /* u8 [6][16] */
#define VXD_KPPS_LISTS_8X8          0x124   /* u8 [2][64] */
#define VXD_KPPS_LIST_DEFAULT       0x1a4   /* u8 [8] */
#define VXD_KPPS_SECOND_CHROMA_QP   0x1ac   /* signed */

/*
 * writes the sequence parameter set held in the kernel structure ksps (VXD_H264_KSPS_SIZE bytes)
 * as a nal unit, header byte included, emulation prevented, no start code. returns the length,
 * or 0 when a field is out of range or out is too small
 */
size_t vxd_h264_sps_nal(const uint8_t *ksps, uint8_t *out, size_t cap);
/* the same for a picture parameter set structure (VXD_H264_KPPS_SIZE bytes) */
size_t vxd_h264_pps_nal(const uint8_t *kpps, uint8_t *out, size_t cap);

/* the scan orders the kernel stores scaling lists against (frame zig-zag) */
extern const uint8_t vxd_h264_zigzag4x4[16];
extern const uint8_t vxd_h264_zigzag8x8[64];

#endif
