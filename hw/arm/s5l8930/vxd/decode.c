/*
 * fourscore vxd375: host side picture decoding (libavcodec)
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "decode.h"

#ifdef CONFIG_VXD_AVCODEC

#include <libavcodec/avcodec.h>
#include <libavutil/frame.h>
#include <libavutil/log.h>
#include <libavutil/pixfmt.h>

struct VXDDecoder {
    AVCodecContext *ctx;
    AVPacket *pkt;
    AVFrame *frame;
    uint8_t *buf;
    size_t cap;
    /* the picture buffer libavcodec took last, while decoding the current packet */
    VXDPicture alloc;
    int alloc_format;
    bool allocated;
};

/*
 * every picture is decoded into a buffer taken here, and the last one taken while a packet decodes is that
 * packet's own picture (gap and concealment frames come before it). noting it lets a picture leave in decode
 * order, the moment its packet is done, as the hardware writes it
 */
static int vxd_get_buffer(AVCodecContext *ctx, AVFrame *f, int flags)
{
    VXDDecoder *d = ctx->opaque;
    int ret = avcodec_default_get_buffer2(ctx, f, flags);

    if (ret == 0) {
        d->alloc.width = f->width;
        d->alloc.height = f->height;
        for (int i = 0; i < 3; i++) {
            d->alloc.plane[i] = f->data[i];
            d->alloc.stride[i] = f->linesize[i];
        }
        d->alloc_format = f->format;
        d->allocated = true;
    }
    return ret;
}

bool vxd_decoder_available(void)
{
    return true;
}

VXDDecoder *vxd_decoder_new(VXDCodec codec)
{
    const AVCodec *c = avcodec_find_decoder(codec == VXD_CODEC_H264 ? AV_CODEC_ID_H264 : AV_CODEC_ID_NONE);
    VXDDecoder *d;

    if (!c) {
        return NULL;
    }
    /* a damaged or cut stream is the guest's business; the decoder's complaints would flood stderr */
    av_log_set_level(AV_LOG_FATAL);
    d = calloc(1, sizeof(*d));
    if (!d) {
        return NULL;
    }
    d->ctx = avcodec_alloc_context3(c);
    d->pkt = av_packet_alloc();
    d->frame = av_frame_alloc();
    if (!d->ctx || !d->pkt || !d->frame) {
        vxd_decoder_free(d);
        return NULL;
    }
    /* frame threading would finish a packet's picture on another thread, after the call returns */
    d->ctx->thread_count = 1;
    d->ctx->opaque = d;
    d->ctx->get_buffer2 = vxd_get_buffer;
    /* the output surface holds the coded size, cropping is the display side's business */
    d->ctx->apply_cropping = 0;
    /* the largest picture of level 5.1, so that a made up parameter set cannot claim the host's memory */
    d->ctx->max_pixels = 36864 * 16 * 16;
    if (avcodec_open2(d->ctx, c, NULL) < 0) {
        vxd_decoder_free(d);
        return NULL;
    }
    return d;
}

void vxd_decoder_free(VXDDecoder *d)
{
    if (!d) {
        return;
    }
    av_frame_free(&d->frame);
    av_packet_free(&d->pkt);
    avcodec_free_context(&d->ctx);
    free(d->buf);
    free(d);
}

bool vxd_decoder_decode(VXDDecoder *d, const uint8_t *data, size_t len, uint64_t tag,
                        VXDPictureFn *fn, void *opaque)
{
    int ret;

    if (!d || !len || len > INT32_MAX - AV_INPUT_BUFFER_PADDING_SIZE) {
        return false;
    }
    /* libavcodec reads past the end of a packet, so it gets a padded copy */
    if (d->cap < len + AV_INPUT_BUFFER_PADDING_SIZE) {
        uint8_t *grown = realloc(d->buf, len + AV_INPUT_BUFFER_PADDING_SIZE);

        if (!grown) {
            return false;
        }
        d->buf = grown;
        d->cap = len + AV_INPUT_BUFFER_PADDING_SIZE;
    }
    memcpy(d->buf, data, len);
    memset(d->buf + len, 0, AV_INPUT_BUFFER_PADDING_SIZE);
    av_packet_unref(d->pkt);
    d->pkt->data = d->buf;
    d->pkt->size = (int)len;
    d->pkt->pts = (int64_t)tag;
    d->allocated = false;
    /* without frame threads the whole packet is decoded, deblocked and concealed before this returns */
    ret = avcodec_send_packet(d->ctx, d->pkt);
    d->pkt->data = NULL;
    d->pkt->size = 0;
    if (ret < 0) {
        return false;
    }
    /* the decoder still holds the picture as its current one, so it is read before any output is let go */
    if (d->allocated && (d->alloc_format == AV_PIX_FMT_YUV420P || d->alloc_format == AV_PIX_FMT_YUVJ420P)) {
        fn(opaque, tag, &d->alloc);
    }
    /* pictures in display order are of no further use: each already left with its own packet */
    while (avcodec_receive_frame(d->ctx, d->frame) == 0) {
        av_frame_unref(d->frame);
    }
    return true;
}

void vxd_decoder_reset(VXDDecoder *d)
{
    if (d) {
        avcodec_flush_buffers(d->ctx);
    }
}

#else

bool vxd_decoder_available(void)
{
    return false;
}

VXDDecoder *vxd_decoder_new(VXDCodec codec)
{
    return NULL;
}

void vxd_decoder_free(VXDDecoder *d)
{
}

bool vxd_decoder_decode(VXDDecoder *d, const uint8_t *data, size_t len, uint64_t tag,
                        VXDPictureFn *fn, void *opaque)
{
    return false;
}

void vxd_decoder_reset(VXDDecoder *d)
{
}

#endif
