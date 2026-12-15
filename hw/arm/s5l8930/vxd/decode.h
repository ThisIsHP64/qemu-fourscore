/*
 * fourscore vxd375: host side picture decoding (libavcodec)
 *
 * the emulated core hands each coded picture to libavcodec together with a tag naming its output
 * surface, and gets that picture back before the call returns, in decode order as the hardware
 * produces it. libavcodec's own output comes in display order, held back by a reorder depth that
 * need not match the kernel's: a surface filled from it could be shown before its picture arrived
 * (green, or a stale frame) or overwritten by an older one. so the picture is taken from the
 * buffer libavcodec decoded it into, the moment its packet is done. without libavcodec at build
 * time every call fails and the surfaces keep their contents.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_ARM_S5L8930_VXD_DECODE_H
#define HW_ARM_S5L8930_VXD_DECODE_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

typedef enum VXDCodec {
    VXD_CODEC_H264,
} VXDCodec;

typedef struct VXDDecoder VXDDecoder;

/* a decoded 8 bit 4:2:0 picture at its coded size, planes valid only during the callback */
typedef struct VXDPicture {
    int width;
    int height;
    const uint8_t *plane[3];
    int stride[3];
} VXDPicture;

/* called with the picture of the packet just submitted, under that packet's tag */
typedef void VXDPictureFn(void *opaque, uint64_t tag, const VXDPicture *pic);

/* false when the emulator was built without libavcodec */
bool vxd_decoder_available(void);
/* NULL when unavailable or the codec cannot be opened */
VXDDecoder *vxd_decoder_new(VXDCodec codec);
void vxd_decoder_free(VXDDecoder *d);
/*
 * submits one coded picture, given as nal units each preceded by a 00 00 00 01 start code, and
 * calls fn with its decoded picture before returning (not when the packet held no picture, such
 * as parameter sets alone). returns false when the decoder refused the data
 */
bool vxd_decoder_decode(VXDDecoder *d, const uint8_t *data, size_t len, uint64_t tag,
                        VXDPictureFn *fn, void *opaque);
/* drops every held picture and reference, for a stream restart */
void vxd_decoder_reset(VXDDecoder *d);

#endif
