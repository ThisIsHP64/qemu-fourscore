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
 * the vxd390 (docs/iphone5/vxd390.md) names the same three in fewer steps: its message points at the
 * register stream itself, which holds each slice's address and whole length and the row stride.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/main-loop.h"
#include "qemu/rcu.h"
#include "qemu/thread.h"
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

/* the same for the vxd390, whose page directory is the one the driver gave the core's mmu */
#define VXD390_RENDER_SIZE      1
#define VXD390_RENDER_CMDBUF    2
#define VXD390_RENDER_DECODER   3
#define VXD390_RENDER_OPMODE    4
#define VXD390_RENDER_WORDS(w)  ((w) >> 16)

/*
 * vxd390 stream words: a run of registers is 0x50000000 | count << 16 | first register. a slice is
 * 0xb0000001, the bit its data starts at, its length, then 0xa0000000 | length and its address
 */
#define VXD390_RUN_MASK         0xf000ffffu
#define VXD390_RUN_COUNT(w)     (((w) >> 16) & 0xfffu)
#define VXD390_RUN_PICTURE      0x50001000u
#define VXD390_RUN_STRIDE       0x5000103cu
#define VXD390_SLICE            0xb0000001u
#define VXD390_STRIDE_MAX       4096u
/* the address skips whole words of the slice header, which weight tables make long */
#define VXD390_NAL_LOOKBACK     2048u

/* operating mode (msvdx cmds) */
#define VXD_OPMODE_CODEC(m)     (((m) >> 16) & 7)
#define VXD_OPMODE_STRIDE(m)    (((m) >> 24) & 7)
#define VXD_OPMODE_EXT_STRIDE   (1u << 28)
#define VXD_CODEC_MODE_H264     1

/* decoder object fields the kernel keeps the active parameter sets in */
#define VXD_DECODER_SPS         0x17c
#define VXD_DECODER_PPS         0x180
#define VXD390_DECODER_SPS      0x184
#define VXD390_DECODER_PPS      0x188

/* one coded picture, far above what level 5.1 allows, and pictures waiting for the worker */
#define VXD_PICTURE_MAX         (32u * 1024 * 1024)
#define VXD_JOBS_MAX            16u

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

/* an access unit in annex b with the surface it decodes into */
typedef struct VXDPacket {
    GByteArray *data;
    VXDTarget target;
} VXDPacket;

/* packets being decoded, and what came of them */
typedef struct VXDRun {
    VXDRenderState *r;
    uint32_t pictures;
    uint32_t errors;
    int64_t us;
} VXDRun;

/* a message handed to the worker: its packets, and the reply that follows them */
typedef struct VXDJob {
    GQueue *packets;
    uint32_t fence;
    VXDRun run;
} VXDJob;

struct VXDWorker {
    QemuThread thread;
    QemuMutex lock;
    QemuCond work;
    QemuCond idle;
    /* jobs waiting, and jobs finished whose replies the bottom half has yet to post */
    GQueue *q;
    GQueue *done;
    bool running;
    bool quit;
    QEMUBH *bh;
    VXDCompleteFn *complete;
};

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
    /* pictures gathered by the message at hand */
    GQueue *ready;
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

/* the picture setup and row stride runs of a vxd390 stream */
static bool vxd390_find_target(const uint32_t *w, uint32_t n, uint32_t opmode, uint32_t pd, VXDTarget *t)
{
    bool picture = false;

    t->stride = 0;
    for (uint32_t i = 0; i < n; i++) {
        uint32_t left = n - i - 1;

        if ((w[i] & VXD390_RUN_MASK) == VXD390_RUN_PICTURE && VXD390_RUN_COUNT(w[i]) >= 5 && left >= 5 &&
            !picture && w[i + 3] == opmode) {
            t->pd = pd;
            t->width = (w[i + 1] & 0xfff) + 1;
            t->height = ((w[i + 1] >> 12) & 0xfff) + 1;
            t->luma = w[i + 4];
            t->chroma = w[i + 5];
            picture = t->luma && t->chroma;
        } else if ((w[i] & VXD390_RUN_MASK) == VXD390_RUN_STRIDE && VXD390_RUN_COUNT(w[i]) >= 2 && left >= 2 &&
                   !t->stride) {
            t->stride = w[i + 2];
        }
    }
    return picture && t->stride <= VXD390_STRIDE_MAX && t->width <= t->stride;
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
static uint32_t vxd_recover_nal_within(uint32_t pd, const uint32_t (*recs)[2], uint32_t count, uint32_t lookback,
                                       GByteArray *out)
{
    uint32_t addr = recs[0][0];

    for (uint32_t back = 0; back <= lookback && back + 4 <= addr; back++) {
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

static uint32_t vxd_recover_nal(uint32_t pd, const uint32_t (*recs)[2], uint32_t count, GByteArray *out)
{
    return vxd_recover_nal_within(pd, recs, count, VXD_NAL_LOOKBACK, out);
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

/* the same for a vxd390 stream, where each slice runs from its address to exactly its end */
static bool vxd390_gather_slices(uint32_t pd, const uint32_t *w, uint32_t n, GByteArray *out)
{
    bool found = false;

    for (uint32_t i = 0; i + 4 < n; i++) {
        uint32_t rec[1][2];

        if (w[i] != VXD390_SLICE || (w[i + 3] & VXD_CMD_MASK) != VXD_CMD_BITSTREAM_REF) {
            continue;
        }
        rec[0][0] = w[i + 4];
        rec[0][1] = w[i + 3] & ~VXD_CMD_MASK;
        if (!rec[0][1] || rec[0][1] > VXD_NAL_MAX || !vxd_recover_nal_within(pd, rec, 1, VXD390_NAL_LOOKBACK, out)) {
            return false;
        }
        if (out->len > VXD_PICTURE_MAX) {
            return false;
        }
        found = true;
        i += 4;
    }
    return found;
}

/* the active parameter sets as units with start codes; false when they cannot be read */
static bool vxd_build_params(uint32_t decoder, uint32_t sps_field, uint32_t pps_field, uint8_t *out,
                             size_t *len)
{
    g_autofree uint8_t *ksps = g_malloc(VXD_H264_KSPS_SIZE);
    g_autofree uint8_t *kpps = g_malloc(VXD_H264_KPPS_SIZE);
    uint32_t sps, pps;
    size_t n;

    if (!vxd_read_kernel_word(decoder + sps_field, &sps) ||
        !vxd_read_kernel_word(decoder + pps_field, &pps) || !sps || !pps ||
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
    VXDRun *run = opaque;
    VXDTarget *t = &run->r->targets[tag % VXD_TARGETS];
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
        run->pictures++;
    } else {
        qemu_log_mask(LOG_GUEST_ERROR, "s5l8930-vxd375: output surface 0x%08x not mapped\n", t->luma);
    }
}

/* decodes one access unit into its surface; the only code that uses the decoder and the target table */
static void vxd_run_packet(VXDRun *run, const VXDPacket *p)
{
    VXDRenderState *r = run->r;
    uint64_t tag = r->next_tag++;
    VXDTarget *t = &r->targets[tag % VXD_TARGETS];

    *t = p->target;
    t->tag = tag;
    t->valid = true;
    if (!vxd_decoder_decode(r->decoder, p->data->data, p->data->len, tag, vxd_store_picture, run)) {
        run->errors++;
        t->valid = false;
    }
}

/* the gathered picture becomes a packet, ready to be decoded */
static void vxd_flush_pending(VXDRenderState *r)
{
    VXDPacket *p;

    if (!r->pending->len) {
        return;
    }
    p = g_new(VXDPacket, 1);
    p->data = r->pending;
    p->target = r->pending_target;
    r->pending = g_byte_array_new();
    g_queue_push_tail(r->ready, p);
}

static VXDRenderState *vxd_render_state(S5L8930VXDState *s)
{
    if (!s->render) {
        s->render = g_new0(VXDRenderState, 1);
        s->render->pending = g_byte_array_new();
        s->render->ready = g_queue_new();
    }
    return s->render;
}

/* what a render message asks for, whichever core it was written for */
typedef struct VXDRequest {
    uint32_t pd;
    uint32_t opmode;
    uint32_t decoder;
    uint32_t cmdbuf;
    bool last;
} VXDRequest;

/* reads the vxd375's register stream through the record its message names, and what it says */
static bool vxd_read_request(const VXDRequest *q, VXDTarget *target, GByteArray *slices)
{
    uint32_t rec[VXD_REC_WORDS], n;
    g_autofree uint32_t *stream = NULL;

    if (!vxd_read_words(q->pd, q->cmdbuf, rec, VXD_REC_WORDS) || rec[0] != VXD_REC_TYPE_STREAM) {
        return false;
    }
    n = MIN(VXD_REC_SIZE(rec[1]), VXD_STREAM_MAX_WORDS);
    stream = g_new(uint32_t, n ? n : 1);
    return n && vxd_read_words(q->pd, rec[VXD_REC_ADDR], stream, n) && !(q->opmode & VXD_OPMODE_EXT_STRIDE) &&
           vxd_find_target(stream, n, q->opmode, q->pd, target) && vxd_gather_slices(q->pd, stream, n, slices);
}

static bool vxd390_read_request(const VXDRequest *q, uint32_t words, VXDTarget *target, GByteArray *slices)
{
    uint32_t n = MIN(words, VXD_STREAM_MAX_WORDS);
    g_autofree uint32_t *stream = g_new(uint32_t, n ? n : 1);

    return n && vxd_read_words(q->pd, q->cmdbuf, stream, n) &&
           vxd390_find_target(stream, n, q->opmode, q->pd, target) && vxd390_gather_slices(q->pd, stream, n, slices);
}

/* gathers what a render message describes; pictures it finishes go to the ready queue */
static void vxd_gather(S5L8930VXDState *s, const uint32_t *msg, uint32_t words)
{
    VXDRenderState *r = vxd_render_state(s);
    uint8_t params[VXD_PARAMS_MAX];
    size_t params_len = 0;
    VXDRequest q;
    VXDTarget target = { 0 };
    g_autoptr(GByteArray) slices = g_byte_array_new();

    if (words <= (s->vxd390 ? VXD390_RENDER_OPMODE : VXD_RENDER_FLAGS)) {
        return;
    }
    if (s->vxd390) {
        q = (VXDRequest) {
            .pd = s5l8930_vxd_page_directory(s),
            .opmode = msg[VXD390_RENDER_OPMODE],
            .decoder = msg[VXD390_RENDER_DECODER],
            .cmdbuf = msg[VXD390_RENDER_CMDBUF],
            .last = msg[VXD390_RENDER_SIZE] & VXD_RENDER_LAST,
        };
    } else {
        q = (VXDRequest) {
            .pd = msg[VXD_RENDER_PD] & VXD_PD_MASK,
            .opmode = msg[VXD_RENDER_OPMODE],
            .decoder = msg[VXD_RENDER_DECODER],
            .cmdbuf = msg[VXD_RENDER_CMDBUF],
            .last = msg[VXD_RENDER_FLAGS] & VXD_RENDER_LAST,
        };
    }
    if (VXD_OPMODE_CODEC(q.opmode) != VXD_CODEC_MODE_H264) {
        return;
    }
    if (!vxd_decoder_available()) {
        if (!r->unavailable_logged) {
            qemu_log_mask(LOG_UNIMP, "s5l8930-vxd375: built without libavcodec, pictures are not decoded\n");
            r->unavailable_logged = true;
        }
        return;
    }
    if (!q.decoder) {
        if (!r->no_patch_logged) {
            qemu_log_mask(LOG_GUEST_ERROR, "s5l8930-vxd375: render message carries no decoder object, "
                          "the kernel lacks the vxd patch (kernel-patch --%s-decoder-context)\n",
                          s->vxd390 ? "vxd390" : "vxd");
            r->no_patch_logged = true;
        }
        return;
    }
    if (!(s->vxd390 ? vxd390_read_request(&q, VXD390_RENDER_WORDS(msg[VXD390_RENDER_SIZE]), &target, slices)
                    : vxd_read_request(&q, &target, slices)) ||
        !vxd_build_params(q.decoder, s->vxd390 ? VXD390_DECODER_SPS : VXD_DECODER_SPS,
                          s->vxd390 ? VXD390_DECODER_PPS : VXD_DECODER_PPS, params, &params_len)) {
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
        vxd_flush_pending(r);
    }
    if (!r->pending->len) {
        r->pending_target = target;
        if (params_len != r->params_len || memcmp(params, r->params, params_len)) {
            g_byte_array_append(r->pending, params, params_len);
            memcpy(r->params, params, params_len);
            r->params_len = params_len;
        }
    }
    if (slices->len > VXD_PICTURE_MAX || r->pending->len > VXD_PICTURE_MAX - slices->len) {
        /* the parameter sets may have gone with it, so the next picture brings them again */
        g_byte_array_set_size(r->pending, 0);
        r->params_len = 0;
        s->decode_errors++;
        return;
    }
    g_byte_array_append(r->pending, slices->data, slices->len);
    if (q.last) {
        vxd_flush_pending(r);
    }
}

static void vxd_packet_free(gpointer data)
{
    VXDPacket *p = data;

    g_byte_array_free(p->data, true);
    g_free(p);
}

static void vxd_run_packets(VXDRun *run, GQueue *packets)
{
    int64_t start = g_get_monotonic_time();
    VXDPacket *p;

    while ((p = g_queue_pop_head(packets))) {
        vxd_run_packet(run, p);
        vxd_packet_free(p);
    }
    run->us = g_get_monotonic_time() - start;
}

static void vxd_count_run(S5L8930VXDState *s, const VXDRun *run)
{
    s->pictures += run->pictures;
    s->decode_errors += run->errors;
    s->decode_us += run->us;
}

/* the bottom half: counts what the worker finished and, with reply set, answers its messages in order */
static void vxd_deliver(S5L8930VXDState *s, bool reply)
{
    VXDWorker *w = s->worker;

    for (;;) {
        VXDJob *job;

        qemu_mutex_lock(&w->lock);
        job = g_queue_pop_head(w->done);
        qemu_mutex_unlock(&w->lock);
        if (!job) {
            return;
        }
        vxd_count_run(s, &job->run);
        if (reply) {
            w->complete(s, job->fence);
        }
        g_queue_free(job->packets);
        g_free(job);
    }
}

static void vxd_done_bh(void *opaque)
{
    vxd_deliver(opaque, true);
}

static void *vxd_worker_thread(void *opaque)
{
    VXDWorker *w = opaque;

    rcu_register_thread();
    qemu_mutex_lock(&w->lock);
    for (;;) {
        VXDJob *job;

        while (g_queue_is_empty(w->q) && !w->quit) {
            qemu_cond_wait(&w->work, &w->lock);
        }
        job = g_queue_pop_head(w->q);
        if (!job) {
            break;
        }
        w->running = true;
        qemu_mutex_unlock(&w->lock);
        vxd_run_packets(&job->run, job->packets);
        qemu_mutex_lock(&w->lock);
        w->running = false;
        g_queue_push_tail(w->done, job);
        qemu_cond_broadcast(&w->idle);
        qemu_bh_schedule(w->bh);
    }
    qemu_mutex_unlock(&w->lock);
    rcu_unregister_thread();
    return NULL;
}

void s5l8930_vxd_worker_start(S5L8930VXDState *s, VXDCompleteFn *complete)
{
    VXDWorker *w = g_new0(VXDWorker, 1);

    qemu_mutex_init(&w->lock);
    qemu_cond_init(&w->work);
    qemu_cond_init(&w->idle);
    w->q = g_queue_new();
    w->done = g_queue_new();
    w->complete = complete;
    w->bh = qemu_bh_new_guarded(vxd_done_bh, s, &DEVICE(s)->mem_reentrancy_guard);
    s->worker = w;
    qemu_thread_create(&w->thread, "vxd-decode", vxd_worker_thread, w, QEMU_THREAD_JOINABLE);
}

void s5l8930_vxd_worker_drain(S5L8930VXDState *s, bool reply)
{
    VXDWorker *w = s->worker;

    if (!w) {
        return;
    }
    /* safe with the bql held: the worker reaches nothing but ram, so it never asks for that lock */
    qemu_mutex_lock(&w->lock);
    while (!g_queue_is_empty(w->q) || w->running) {
        qemu_cond_wait(&w->idle, &w->lock);
    }
    qemu_mutex_unlock(&w->lock);
    vxd_deliver(s, reply);
}

void s5l8930_vxd_worker_stop(S5L8930VXDState *s)
{
    VXDWorker *w = s->worker;

    if (!w) {
        return;
    }
    s5l8930_vxd_worker_drain(s, false);
    qemu_mutex_lock(&w->lock);
    w->quit = true;
    qemu_cond_signal(&w->work);
    qemu_mutex_unlock(&w->lock);
    qemu_thread_join(&w->thread);
    qemu_bh_delete(w->bh);
    g_queue_free(w->q);
    g_queue_free(w->done);
    qemu_cond_destroy(&w->work);
    qemu_cond_destroy(&w->idle);
    qemu_mutex_destroy(&w->lock);
    g_free(w);
    s->worker = NULL;
}

bool s5l8930_vxd_defer(S5L8930VXDState *s, uint32_t fence)
{
    VXDWorker *w = s->worker;
    GQueue *ready = s->render ? s->render->ready : NULL;
    bool busy;
    VXDJob *job;

    if (!w) {
        return false;
    }
    qemu_mutex_lock(&w->lock);
    /* a guest that never waits for its answers must not fill the host's memory */
    while (g_queue_get_length(w->q) >= VXD_JOBS_MAX) {
        qemu_cond_wait(&w->idle, &w->lock);
    }
    busy = w->running || !g_queue_is_empty(w->q) || !g_queue_is_empty(w->done);
    if (!busy && (!ready || g_queue_is_empty(ready))) {
        qemu_mutex_unlock(&w->lock);
        return false;
    }
    job = g_new0(VXDJob, 1);
    job->fence = fence;
    job->run.r = s->render;
    job->packets = ready ? ready : g_queue_new();
    if (ready) {
        s->render->ready = g_queue_new();
    }
    g_queue_push_tail(w->q, job);
    qemu_cond_signal(&w->work);
    qemu_mutex_unlock(&w->lock);
    return true;
}

void s5l8930_vxd_render(S5L8930VXDState *s, const uint32_t *msg, uint32_t words)
{
    VXDRun run = { 0 };

    vxd_gather(s, msg, words);
    if (s->worker || !s->render) {
        return;
    }
    run.r = s->render;
    vxd_run_packets(&run, s->render->ready);
    vxd_count_run(s, &run);
}

void s5l8930_vxd_render_reset(S5L8930VXDState *s)
{
    s5l8930_vxd_worker_drain(s, false);
    if (!s->render) {
        return;
    }
    vxd_decoder_free(s->render->decoder);
    g_byte_array_free(s->render->pending, true);
    g_queue_free_full(s->render->ready, vxd_packet_free);
    g_free(s->render);
    s->render = NULL;
}
