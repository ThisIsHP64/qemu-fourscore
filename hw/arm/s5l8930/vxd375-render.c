/*
 * fourscore s5l8930 vxd375: decoding the pictures render messages describe
 *
 * the real firmware replays the kernel's register streams into the core's entropy and pixel
 * pipelines. this model reads the same streams for three things only and lets libavcodec do the
 * decoding (docs/vxd375.md, "decoding"):
 *   - the bitstream records the stream names, which point into the shared input buffer just past
 *     the start of each slice nal unit; the avcc length in front of the unit gives the whole unit,
 *   - the picture setup run (display size, coded size, operating mode, luma and chroma base
 *     addresses), which names the output surface and its row stride,
 *   - word 3 of the message: with the vxd kernel patch it is the in-kernel decoder object, whose
 *     current sequence and picture parameter sets (+0x17c, +0x180) are rebuilt as nal units.
 * decoded pictures go to the surface their render message named, as nv12 at the stride the
 * operating mode selects.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "hw/arm/s5l8930/vxd375.h"
#include "vxd/decode.h"
#include "vxd/h264-headers.h"

/* records the stream refers to by (address >> 4): type word, flags | size, ..., address at +0x18 */
#define VXD_REC_WORDS           8
#define VXD_REC_TYPE_STREAM     0x00000000u
#define VXD_REC_TYPE_BITSTREAM  0x20000000u
#define VXD_REC_SIZE(w)         ((w) & 0xffffu)
/* a bitstream chunk of 64 KiB or more still carries this size: the core reads on past it */
#define VXD_REC_SIZE_CLAMPED    0xffffu
#define VXD_REC_ADDR            6
#define VXD_CMD_MASK            0xf0000000u
#define VXD_CMD_BITSTREAM_REF   0xa0000000u
/* the longest command stream accepted, in words; the kernel's are a few hundred */
#define VXD_STREAM_MAX_WORDS    0x4000u
/* how far before a bitstream pointer the nal unit may start */
#define VXD_NAL_LOOKBACK        64u
#define VXD_NAL_MAX             (8u << 20)
#define VXD_SLICES_MAX          64u
/* a render message's page directory word carries flags in its low bits */
#define VXD_PD_MASK             0xfffff000u

/* render message words */
#define VXD_RENDER_PD           1
#define VXD_RENDER_CMDBUF       2
#define VXD_RENDER_DECODER      3
#define VXD_RENDER_OPMODE       5
#define VXD_RENDER_FLAGS        7
#define VXD_RENDER_LAST         0x4000u

/* operating mode (msvdx cmds) */
#define VXD_OPMODE_CODEC(m)     (((m) >> 16) & 7)
#define VXD_OPMODE_STRIDE(m)    (((m) >> 24) & 7)
#define VXD_OPMODE_EXT_STRIDE   (1u << 28)
#define VXD_CODEC_MODE_H264     1

/* decoder object fields the kernel keeps the active parameter sets in */
#define VXD_DECODER_SPS         0x17c
#define VXD_DECODER_PPS         0x180

/* tags of pictures inside libavcodec; it holds at most the dpb size (16) plus one */
#define VXD_TARGETS             64u
#define VXD_PARAMS_MAX          2048u

typedef struct VXDTarget {
    uint64_t tag;
    bool valid;
    uint32_t pd;
    uint32_t luma;
    uint32_t chroma;
    uint32_t stride;
    uint32_t width;
    uint32_t height;
} VXDTarget;

struct VXDRenderState {
    VXDDecoder *decoder;
    bool unavailable_logged;
    bool no_patch_logged;
    /* the parameter sets last given to the decoder, start codes included */
    uint8_t params[VXD_PARAMS_MAX];
    size_t params_len;
    /* slices of the picture being gathered, annex b */
    GByteArray *pending;
    VXDTarget pending_target;
    uint64_t next_tag;
    VXDTarget targets[VXD_TARGETS];
};

/* the operating mode's row stride index, as the kernel picks it from the surface width (0x80465904) */
static const uint32_t vxd_stride_bytes[8] = { 352, 768, 1280, 1920, 512, 1024, 2048, 4096 };

static bool vxd_read_words(uint32_t pd, uint32_t dva, uint32_t *words, uint32_t count)
{
    if (s5l8930_vxd_read(pd, dva, words, count * 4) != count * 4) {
        return false;
    }
    for (uint32_t i = 0; i < count; i++) {
        words[i] = le32_to_cpu(words[i]);
    }
    return true;
}

static bool vxd_read_kernel_word(uint32_t va, uint32_t *value)
{
    if (s5l8930_vxd_read_kernel(va, value, 4) != 4) {
        return false;
    }
    *value = le32_to_cpu(*value);
    return true;
}

/*
 * the picture setup run: display size, coded size (equal, each (height - 1) << 12 | (width - 1)),
 * the message's operating mode, luma, chroma
 */
static bool vxd_find_target(const uint32_t *w, uint32_t n, uint32_t opmode, uint32_t pd, VXDTarget *t)
{
    for (uint32_t i = 0; i + 4 < n; i++) {
        if (w[i] && w[i] == w[i + 1] && w[i + 2] == opmode && w[i + 3] && w[i + 4]) {
            t->pd = pd;
            t->width = (w[i] & 0xfff) + 1;
            t->height = ((w[i] >> 12) & 0xfff) + 1;
            t->luma = w[i + 3];
            t->chroma = w[i + 4];
            t->stride = vxd_stride_bytes[VXD_OPMODE_STRIDE(opmode)];
            return t->width <= t->stride;
        }
    }
    return false;
}

static void vxd_append_unit(GByteArray *out, const uint8_t *unit, size_t len)
{
    static const uint8_t start[4] = { 0, 0, 0, 1 };

    g_byte_array_append(out, start, sizeof(start));
    g_byte_array_append(out, unit, len);
}

/* a coded slice (nal types 1 to 5) with the forbidden bit clear, as the first byte of a unit */
static bool vxd_slice_header(uint32_t pd, uint32_t start)
{
    uint8_t h;

    return s5l8930_vxd_read(pd, start, &h, 1) == 1 && !(h & 0x80) && (h & 0x1f) >= 1 && (h & 0x1f) <= 5;
}

/*
 * the nal unit around one or more bitstream records: the unit starts at the first record or a few
 * bytes before it (the kernel parsed that much of its header) and its avcc length, just ahead of
 * it, ends it exactly where one of the records ends. a record of the clamped size only says the unit runs
 * at least that far, so there the unit may end past it, and its first byte must then read as a
 * slice header for the length in front of it to be trusted. returns the number of records it
 * covers, 0 if none fits
 */
static uint32_t vxd_recover_nal(uint32_t pd, const uint32_t (*recs)[2], uint32_t count, GByteArray *out)
{
    uint32_t addr = recs[0][0];

    for (uint32_t back = 0; back <= VXD_NAL_LOOKBACK && back + 4 <= addr; back++) {
        uint32_t start = addr - back, be;
        uint32_t len;

        if (s5l8930_vxd_read(pd, start - 4, &be, 4) != 4) {
            continue;
        }
        len = be32_to_cpu(be);
        if (len <= back || len > VXD_NAL_MAX) {
            continue;
        }
        for (uint32_t j = 0; j < count; j++) {
            uint32_t end = recs[j][0] + recs[j][1];
            bool fits = end == start + len ||
                        (recs[j][1] == VXD_REC_SIZE_CLAMPED && start + len > end && vxd_slice_header(pd, start));

            if (fits) {
                g_autofree uint8_t *unit = g_malloc(len);

                if (s5l8930_vxd_read(pd, start, unit, len) != len) {
                    return 0;
                }
                vxd_append_unit(out, unit, len);
                return j + 1;
            }
        }
    }
    return 0;
}

/* appends every slice the stream's bitstream records carry; false when one could not be recovered */
static bool vxd_gather_slices(uint32_t pd, const uint32_t *w, uint32_t n, GByteArray *out)
{
    uint32_t recs[VXD_SLICES_MAX][2];
    uint32_t count = 0;

    for (uint32_t i = 0; i < n && count < VXD_SLICES_MAX; i++) {
        uint32_t rec[VXD_REC_WORDS];

        if ((w[i] & VXD_CMD_MASK) != VXD_CMD_BITSTREAM_REF ||
            !vxd_read_words(pd, (w[i] & ~VXD_CMD_MASK) << 4, rec, VXD_REC_WORDS) ||
            rec[0] != VXD_REC_TYPE_BITSTREAM || !VXD_REC_SIZE(rec[1])) {
            continue;
        }
        recs[count][0] = rec[VXD_REC_ADDR];
        recs[count][1] = VXD_REC_SIZE(rec[1]);
        count++;
    }
    for (uint32_t i = 0; i < count;) {
        uint32_t used = vxd_recover_nal(pd, &recs[i], count - i, out);

        if (!used) {
            return false;
        }
        i += used;
    }
    return count > 0;
}

/* the active parameter sets as units with start codes; false when they cannot be read */
static bool vxd_build_params(uint32_t decoder, uint8_t *out, size_t *len)
{
    g_autofree uint8_t *ksps = g_malloc(VXD_H264_KSPS_SIZE);
    g_autofree uint8_t *kpps = g_malloc(VXD_H264_KPPS_SIZE);
    uint32_t sps, pps;
    size_t n;

    if (!vxd_read_kernel_word(decoder + VXD_DECODER_SPS, &sps) ||
        !vxd_read_kernel_word(decoder + VXD_DECODER_PPS, &pps) || !sps || !pps ||
        s5l8930_vxd_read_kernel(sps, ksps, VXD_H264_KSPS_SIZE) != VXD_H264_KSPS_SIZE ||
        s5l8930_vxd_read_kernel(pps, kpps, VXD_H264_KPPS_SIZE) != VXD_H264_KPPS_SIZE) {
        return false;
    }
    memcpy(out, "\0\0\0\1", 4);
    n = vxd_h264_sps_nal(ksps, out + 4, VXD_PARAMS_MAX / 2 - 4);
    if (!n) {
        return false;
    }
    *len = 4 + n;
    memcpy(out + *len, "\0\0\0\1", 4);
    n = vxd_h264_pps_nal(kpps, out + *len + 4, VXD_PARAMS_MAX / 2 - 4);
    if (!n) {
        return false;
    }
    *len += 4 + n;
    return true;
}

/* writes a decoded picture to the surface its tag recorded, as nv12 */
static void vxd_store_picture(void *opaque, uint64_t tag, const VXDPicture *pic)
{
    S5L8930VXDState *s = opaque;
    VXDTarget *t = &s->render->targets[tag % VXD_TARGETS];
    uint32_t width, height;
    g_autofree uint8_t *row = NULL;
    bool ok = true;

    if (!t->valid || t->tag != tag) {
        return;
    }
    t->valid = false;
    width = MIN((uint32_t)pic->width, t->stride);
    height = MIN((uint32_t)pic->height, t->height);
    row = g_malloc(t->stride);
    for (uint32_t y = 0; y < height && ok; y++) {
        ok = s5l8930_vxd_write(t->pd, t->luma + y * t->stride, pic->plane[0] + y * pic->stride[0], width) == width;
    }
    for (uint32_t y = 0; y < height / 2 && ok; y++) {
        const uint8_t *u = pic->plane[1] + y * pic->stride[1];
        const uint8_t *v = pic->plane[2] + y * pic->stride[2];

        for (uint32_t x = 0; x < width / 2; x++) {
            row[2 * x] = u[x];
            row[2 * x + 1] = v[x];
        }
        ok = s5l8930_vxd_write(t->pd, t->chroma + y * t->stride, row, width & ~1u) == (width & ~1u);
    }
    if (ok) {
        s->pictures++;
    } else {
        qemu_log_mask(LOG_GUEST_ERROR, "s5l8930-vxd375: output surface 0x%08x not mapped\n", t->luma);
    }
}

/* hands the gathered picture to the decoder under a fresh tag */
static void vxd_flush_pending(S5L8930VXDState *s)
{
    VXDRenderState *r = s->render;
    uint64_t tag;

    if (!r->pending->len) {
        return;
    }
    tag = r->next_tag++;
    r->targets[tag % VXD_TARGETS] = r->pending_target;
    r->targets[tag % VXD_TARGETS].tag = tag;
    r->targets[tag % VXD_TARGETS].valid = true;
    if (!vxd_decoder_decode(r->decoder, r->pending->data, r->pending->len, tag, vxd_store_picture, s)) {
        s->decode_errors++;
        r->targets[tag % VXD_TARGETS].valid = false;
    }
    g_byte_array_set_size(r->pending, 0);
}

static VXDRenderState *vxd_render_state(S5L8930VXDState *s)
{
    if (!s->render) {
        s->render = g_new0(VXDRenderState, 1);
        s->render->pending = g_byte_array_new();
    }
    return s->render;
}

void s5l8930_vxd_render(S5L8930VXDState *s, const uint32_t *msg, uint32_t words)
{
    VXDRenderState *r = vxd_render_state(s);
    uint32_t pd, opmode, rec[VXD_REC_WORDS], n;
    g_autofree uint32_t *stream = NULL;
    uint8_t params[VXD_PARAMS_MAX];
    size_t params_len = 0;
    VXDTarget target = { 0 };
    g_autoptr(GByteArray) slices = g_byte_array_new();

    if (words <= VXD_RENDER_FLAGS) {
        return;
    }
    pd = msg[VXD_RENDER_PD] & VXD_PD_MASK;
    opmode = msg[VXD_RENDER_OPMODE];
    if (VXD_OPMODE_CODEC(opmode) != VXD_CODEC_MODE_H264) {
        return;
    }
    if (!vxd_decoder_available()) {
        if (!r->unavailable_logged) {
            qemu_log_mask(LOG_UNIMP, "s5l8930-vxd375: built without libavcodec, pictures are not decoded\n");
            r->unavailable_logged = true;
        }
        return;
    }
    if (!msg[VXD_RENDER_DECODER]) {
        if (!r->no_patch_logged) {
            qemu_log_mask(LOG_GUEST_ERROR, "s5l8930-vxd375: render message carries no decoder object, "
                          "the kernel lacks the vxd patch (kernel-patch --vxd-decoder-context)\n");
            r->no_patch_logged = true;
        }
        return;
    }
    /* the message names a stream record; the record names the register stream itself */
    if (!vxd_read_words(pd, msg[VXD_RENDER_CMDBUF], rec, VXD_REC_WORDS) || rec[0] != VXD_REC_TYPE_STREAM) {
        s->decode_errors++;
        return;
    }
    n = MIN(VXD_REC_SIZE(rec[1]), VXD_STREAM_MAX_WORDS);
    stream = g_new(uint32_t, n ? n : 1);
    if (!n || !vxd_read_words(pd, rec[VXD_REC_ADDR], stream, n) ||
        (opmode & VXD_OPMODE_EXT_STRIDE) || !vxd_find_target(stream, n, opmode, pd, &target) ||
        !vxd_gather_slices(pd, stream, n, slices) ||
        !vxd_build_params(msg[VXD_RENDER_DECODER], params, &params_len)) {
        s->decode_errors++;
        return;
    }
    if (!r->decoder) {
        r->decoder = vxd_decoder_new(VXD_CODEC_H264);
        r->params_len = 0;
        if (!r->decoder) {
            s->decode_errors++;
            return;
        }
    }
    /* a picture's slices may arrive in several messages, all naming the same output surface */
    if (r->pending->len && r->pending_target.luma != target.luma) {
        vxd_flush_pending(s);
    }
    if (!r->pending->len) {
        r->pending_target = target;
        if (params_len != r->params_len || memcmp(params, r->params, params_len)) {
            g_byte_array_append(r->pending, params, params_len);
            memcpy(r->params, params, params_len);
            r->params_len = params_len;
        }
    }
    g_byte_array_append(r->pending, slices->data, slices->len);
    if (msg[VXD_RENDER_FLAGS] & VXD_RENDER_LAST) {
        vxd_flush_pending(s);
    }
}

void s5l8930_vxd_render_reset(S5L8930VXDState *s)
{
    if (!s->render) {
        return;
    }
    vxd_decoder_free(s->render->decoder);
    g_byte_array_free(s->render->pending, true);
    g_free(s->render);
    s->render = NULL;
}
