/*
 * fourscore vxd375: h.264 parameter set rebuild and host decode
 *
 * the parser here fills the kernel's structure layouts the way AppleVXD375's parsers do, so a
 * stream's own parameter sets can stand in for what the guest kernel would hold. the rebuilt
 * units must parse back to the same fields, and decoding with them must give the same pictures
 * as decoding with the originals.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "../../hw/arm/s5l8930/vxd/h264-headers.h"
#include "../../hw/arm/s5l8930/vxd/decode.h"
#include "vxd-h264-fixtures.h"

#ifdef CONFIG_VXD_AVCODEC
#include <libavcodec/avcodec.h>
#include <libavutil/frame.h>
#endif

#define VUI_BASE    0x57c

typedef struct Reader {
    uint8_t rbsp[4096];
    size_t len;
    size_t bit;
    bool bad;
} Reader;

typedef struct Nal {
    const uint8_t *data;
    size_t len;
} Nal;

static void reader_init(Reader *r, const uint8_t *nal, size_t len)
{
    unsigned zeros = 0;

    r->len = 0;
    r->bit = 0;
    r->bad = false;
    /* skip the header byte, drop emulation prevention bytes */
    for (size_t i = 1; i < len && r->len < sizeof(r->rbsp); i++) {
        if (zeros >= 2 && nal[i] == 3) {
            zeros = 0;
            continue;
        }
        r->rbsp[r->len++] = nal[i];
        zeros = nal[i] ? 0 : zeros + 1;
    }
}

static uint32_t rd_bits(Reader *r, unsigned n)
{
    uint32_t v = 0;

    while (n--) {
        if (r->bit >= r->len * 8) {
            r->bad = true;
            return 0;
        }
        v = v << 1 | ((r->rbsp[r->bit >> 3] >> (7 - (r->bit & 7))) & 1);
        r->bit++;
    }
    return v;
}

static uint32_t rd_ue(Reader *r)
{
    unsigned zeros = 0;

    while (!rd_bits(r, 1)) {
        if (r->bad || ++zeros > 31) {
            r->bad = true;
            return 0;
        }
    }
    return (uint32_t)((1ull << zeros) - 1 + rd_bits(r, zeros));
}

static int32_t rd_se(Reader *r)
{
    uint32_t k = rd_ue(r);

    return k & 1 ? (int32_t)((k + 1) / 2) : -(int32_t)(k / 2);
}

static bool more_rbsp_data(Reader *r)
{
    size_t last = r->len * 8;

    /* the stop bit is the last set bit of the payload */
    while (last > 0 && !((r->rbsp[(last - 1) >> 3] >> (7 - ((last - 1) & 7))) & 1)) {
        last--;
    }
    return last > 0 && r->bit < last - 1;
}

static void put32(uint8_t *k, size_t off, uint32_t v)
{
    k[off] = v;
    k[off + 1] = v >> 8;
    k[off + 2] = v >> 16;
    k[off + 3] = v >> 24;
}

/* the kernel's scaling list storage (0x8045a034): raster order, the last value repeats after a 0 */
static void rd_scaling_list(Reader *r, uint8_t *list, const uint8_t *scan, unsigned size, uint8_t *use_default)
{
    int last = 8, next = 8;

    for (unsigned j = 0; j < size; j++) {
        if (next) {
            next = (last + rd_se(r) + 256) % 256;
            *use_default = j == 0 && next == 0;
        }
        list[scan[j]] = next ? next : last;
        last = list[scan[j]];
    }
}

static void rd_scaling_lists(Reader *r, uint8_t *k, unsigned count, size_t present, size_t lists4,
                             size_t lists8, size_t defaults)
{
    for (unsigned i = 0; i < count; i++) {
        k[present + i] = rd_bits(r, 1);
        if (!k[present + i]) {
            continue;
        }
        if (i < 6) {
            rd_scaling_list(r, k + lists4 + 16 * i, vxd_h264_zigzag4x4, 16, k + defaults + i);
        } else {
            rd_scaling_list(r, k + lists8 + 64 * (i - 6), vxd_h264_zigzag8x8, 64, k + defaults + i);
        }
    }
}

static void rd_hrd(Reader *r)
{
    uint32_t count = rd_ue(r);

    rd_bits(r, 8);
    for (uint32_t i = 0; i <= count && !r->bad; i++) {
        rd_ue(r);
        rd_ue(r);
        rd_bits(r, 1);
    }
    rd_bits(r, 20);
}

static void rd_vui(Reader *r, uint8_t *k)
{
    bool nal_hrd, vcl_hrd;

    if (rd_bits(r, 1) && rd_bits(r, 8) == 255) {
        rd_bits(r, 32);
    }
    if (rd_bits(r, 1)) {
        rd_bits(r, 1);
    }
    if (rd_bits(r, 1)) {
        rd_bits(r, 4);
        if (rd_bits(r, 1)) {
            rd_bits(r, 24);
        }
    }
    if (rd_bits(r, 1)) {
        rd_ue(r);
        rd_ue(r);
    }
    if (rd_bits(r, 1)) {
        rd_bits(r, 32);
        rd_bits(r, 32);
        rd_bits(r, 1);
    }
    nal_hrd = rd_bits(r, 1);
    if (nal_hrd) {
        rd_hrd(r);
    }
    vcl_hrd = rd_bits(r, 1);
    if (vcl_hrd) {
        rd_hrd(r);
    }
    if (nal_hrd || vcl_hrd) {
        rd_bits(r, 1);
    }
    rd_bits(r, 1);
    put32(k, VXD_KSPS_VUI_RESTRICTION, rd_bits(r, 1));
    if (k[VXD_KSPS_VUI_RESTRICTION]) {
        put32(k, VXD_KSPS_VUI_MV_OVER_BOUNDS, rd_bits(r, 1));
        put32(k, VXD_KSPS_VUI_MAX_BYTES, rd_ue(r));
        put32(k, VXD_KSPS_VUI_MAX_BITS, rd_ue(r));
        put32(k, VXD_KSPS_VUI_MV_LEN_H, rd_ue(r));
        put32(k, VXD_KSPS_VUI_MV_LEN_V, rd_ue(r));
        put32(k, VXD_KSPS_VUI_NUM_REORDER, rd_ue(r));
        put32(k, VXD_KSPS_VUI_MAX_DEC_BUF, rd_ue(r));
    }
}

/* fills a kernel sps structure from an sps nal unit the way the kext's parser does */
static bool parse_sps(const uint8_t *nal, size_t len, uint8_t *k)
{
    Reader r;
    uint32_t profile, poc_type;

    reader_init(&r, nal, len);
    memset(k, 0, VXD_H264_KSPS_SIZE);
    put32(k, VXD_KSPS_VALID, 1);
    profile = rd_bits(&r, 8);
    put32(k, VXD_KSPS_PROFILE_IDC, profile);
    for (unsigned i = 0; i < 4; i++) {
        put32(k, VXD_KSPS_CONSTRAINT0 + 4 * i, rd_bits(&r, 1));
    }
    put32(k, VXD_KSPS_CONSTRAINT_REST, rd_bits(&r, 4));
    put32(k, VXD_KSPS_LEVEL_IDC, rd_bits(&r, 8));
    put32(k, VXD_KSPS_SPS_ID, rd_ue(&r));
    put32(k, VXD_KSPS_CHROMA_FORMAT_IDC, 1);
    if (profile == 100 || profile == 110 || profile == 122 || profile == 144) {
        uint32_t chroma = rd_ue(&r);

        put32(k, VXD_KSPS_CHROMA_FORMAT_IDC, chroma);
        if (chroma == 3) {
            put32(k, VXD_KSPS_SEPARATE_PLANES, rd_bits(&r, 1));
        }
        put32(k, VXD_KSPS_BIT_DEPTH_LUMA, rd_ue(&r));
        put32(k, VXD_KSPS_BIT_DEPTH_CHROMA, rd_ue(&r));
        put32(k, VXD_KSPS_QPPRIME_BYPASS, rd_bits(&r, 1));
        put32(k, VXD_KSPS_SCALING_PRESENT, rd_bits(&r, 1));
        if (k[VXD_KSPS_SCALING_PRESENT]) {
            rd_scaling_lists(&r, k, 8, VXD_KSPS_LIST_PRESENT, VXD_KSPS_LISTS_4X4, VXD_KSPS_LISTS_8X8,
                             VXD_KSPS_LIST_DEFAULT);
        }
    }
    put32(k, VXD_KSPS_LOG2_MAX_FRAME_NUM, rd_ue(&r));
    poc_type = rd_ue(&r);
    put32(k, VXD_KSPS_POC_TYPE, poc_type);
    if (poc_type == 0) {
        put32(k, VXD_KSPS_LOG2_MAX_POC_LSB, rd_ue(&r));
    } else if (poc_type == 1) {
        uint32_t cycle;

        put32(k, VXD_KSPS_DELTA_ALWAYS_ZERO, rd_bits(&r, 1));
        put32(k, VXD_KSPS_OFFSET_NON_REF, rd_se(&r));
        put32(k, VXD_KSPS_OFFSET_TOP_BOTTOM, rd_se(&r));
        cycle = rd_ue(&r);
        put32(k, VXD_KSPS_POC_CYCLE_LEN, cycle);
        for (uint32_t i = 0; i < cycle && i < 255; i++) {
            put32(k, VXD_KSPS_OFFSET_REF_FRAME + 4 * i, rd_se(&r));
        }
    }
    put32(k, VXD_KSPS_MAX_NUM_REF_FRAMES, rd_ue(&r));
    put32(k, VXD_KSPS_GAPS_ALLOWED, rd_bits(&r, 1));
    put32(k, VXD_KSPS_WIDTH_MBS, rd_ue(&r));
    put32(k, VXD_KSPS_HEIGHT_MAP_UNITS, rd_ue(&r));
    put32(k, VXD_KSPS_FRAME_MBS_ONLY, rd_bits(&r, 1));
    if (!k[VXD_KSPS_FRAME_MBS_ONLY]) {
        put32(k, VXD_KSPS_MB_ADAPTIVE, rd_bits(&r, 1));
    }
    put32(k, VXD_KSPS_DIRECT_8X8, rd_bits(&r, 1));
    put32(k, VXD_KSPS_CROPPING, rd_bits(&r, 1));
    if (k[VXD_KSPS_CROPPING]) {
        for (unsigned i = 0; i < 4; i++) {
            put32(k, VXD_KSPS_CROP_LEFT + 4 * i, rd_ue(&r));
        }
    }
    put32(k, VXD_KSPS_VUI_PRESENT, rd_bits(&r, 1));
    if (k[VXD_KSPS_VUI_PRESENT]) {
        rd_vui(&r, k);
    }
    return !r.bad;
}

static bool parse_pps(const uint8_t *nal, size_t len, uint8_t *k)
{
    Reader r;

    reader_init(&r, nal, len);
    memset(k, 0, VXD_H264_KPPS_SIZE);
    put32(k, VXD_KPPS_PPS_ID, rd_ue(&r));
    put32(k, VXD_KPPS_SPS_ID, rd_ue(&r));
    put32(k, VXD_KPPS_ENTROPY_MODE, rd_bits(&r, 1));
    put32(k, VXD_KPPS_BOTTOM_FIELD_POC, rd_bits(&r, 1));
    put32(k, VXD_KPPS_SLICE_GROUPS, rd_ue(&r));
    put32(k, VXD_KPPS_NUM_REF_IDX_L0, rd_ue(&r));
    put32(k, VXD_KPPS_NUM_REF_IDX_L1, rd_ue(&r));
    put32(k, VXD_KPPS_WEIGHTED_PRED, rd_bits(&r, 1));
    put32(k, VXD_KPPS_WEIGHTED_BIPRED, rd_bits(&r, 2));
    put32(k, VXD_KPPS_PIC_INIT_QP, rd_se(&r));
    put32(k, VXD_KPPS_PIC_INIT_QS, rd_se(&r));
    put32(k, VXD_KPPS_CHROMA_QP_OFFSET, rd_se(&r));
    put32(k, VXD_KPPS_DEBLOCK_CONTROL, rd_bits(&r, 1));
    put32(k, VXD_KPPS_CONSTRAINED_INTRA, rd_bits(&r, 1));
    put32(k, VXD_KPPS_REDUNDANT_PIC_CNT, rd_bits(&r, 1));
    memcpy(k + VXD_KPPS_SECOND_CHROMA_QP, k + VXD_KPPS_CHROMA_QP_OFFSET, 4);
    if (more_rbsp_data(&r)) {
        put32(k, VXD_KPPS_TRANSFORM_8X8, rd_bits(&r, 1));
        put32(k, VXD_KPPS_SCALING_PRESENT, rd_bits(&r, 1));
        if (k[VXD_KPPS_SCALING_PRESENT]) {
            rd_scaling_lists(&r, k, 6 + 2 * k[VXD_KPPS_TRANSFORM_8X8], VXD_KPPS_LIST_PRESENT,
                             VXD_KPPS_LISTS_4X4, VXD_KPPS_LISTS_8X8, VXD_KPPS_LIST_DEFAULT);
        }
        put32(k, VXD_KPPS_SECOND_CHROMA_QP, rd_se(&r));
    }
    return !r.bad;
}

/* the units of an annex b stream, start codes removed */
static size_t split_nals(const uint8_t *d, size_t len, Nal *out, size_t max)
{
    size_t n = 0;

    for (size_t i = 0; i + 3 <= len; i++) {
        if (d[i] == 0 && d[i + 1] == 0 && d[i + 2] == 1) {
            if (n) {
                out[n - 1].len = (i > 0 && d[i - 1] == 0 ? i - 1 : i) - (size_t)(out[n - 1].data - d);
            }
            g_assert_cmpuint(n, <, max);
            out[n].data = d + i + 3;
            n++;
            i += 2;
        }
    }
    if (n) {
        out[n - 1].len = len - (size_t)(out[n - 1].data - d);
    }
    return n;
}

/* the fields the rebuilt units carry: all but the vui, of which only the restriction */
static void assert_same_sps(const uint8_t *a, const uint8_t *b)
{
    g_assert_cmpmem(a, VUI_BASE, b, VUI_BASE);
    if (a[VXD_KSPS_VUI_PRESENT] && a[VXD_KSPS_VUI_RESTRICTION]) {
        g_assert_cmpmem(a + VXD_KSPS_VUI_RESTRICTION, VXD_KSPS_VUI_MAX_DEC_BUF + 4 - VXD_KSPS_VUI_RESTRICTION,
                        b + VXD_KSPS_VUI_RESTRICTION, VXD_KSPS_VUI_MAX_DEC_BUF + 4 - VXD_KSPS_VUI_RESTRICTION);
    }
}

static void roundtrip_sps(const uint8_t *k)
{
    uint8_t nal[1024], back[VXD_H264_KSPS_SIZE];
    size_t len = vxd_h264_sps_nal(k, nal, sizeof(nal));

    g_assert_cmpuint(len, >, 1);
    g_assert_cmphex(nal[0], ==, 0x67);
    g_assert_true(parse_sps(nal, len, back));
    assert_same_sps(k, back);
}

static void roundtrip_pps(const uint8_t *k)
{
    uint8_t nal[1024], back[VXD_H264_KPPS_SIZE];
    size_t len = vxd_h264_pps_nal(k, nal, sizeof(nal));

    g_assert_cmpuint(len, >, 1);
    g_assert_cmphex(nal[0], ==, 0x68);
    g_assert_true(parse_pps(nal, len, back));
    g_assert_cmpmem(k, VXD_H264_KPPS_SIZE, back, VXD_H264_KPPS_SIZE);
}

static void test_fixture_roundtrip(void)
{
    for (size_t f = 0; f < G_N_ELEMENTS(vxd_fixtures); f++) {
        Nal nals[256];
        size_t n = split_nals(vxd_fixtures[f].data, vxd_fixtures[f].len, nals, G_N_ELEMENTS(nals));
        unsigned sps = 0, pps = 0;

        for (size_t i = 0; i < n; i++) {
            uint8_t ksps[VXD_H264_KSPS_SIZE], kpps[VXD_H264_KPPS_SIZE];

            if ((nals[i].data[0] & 0x1f) == 7) {
                g_assert_true(parse_sps(nals[i].data, nals[i].len, ksps));
                roundtrip_sps(ksps);
                sps++;
            } else if ((nals[i].data[0] & 0x1f) == 8) {
                g_assert_true(parse_pps(nals[i].data, nals[i].len, kpps));
                roundtrip_pps(kpps);
                pps++;
            }
        }
        g_assert_cmpuint(sps, >, 0);
        g_assert_cmpuint(pps, >, 0);
    }
}

/* the paths x264 never takes: sequence scaling lists, poc type 1, fields, cropping */
static void test_synthetic_sps(void)
{
    uint8_t k[VXD_H264_KSPS_SIZE] = { 0 };
    static const int32_t offsets[3] = { -4, 7, -129 };

    put32(k, VXD_KSPS_VALID, 1);
    put32(k, VXD_KSPS_PROFILE_IDC, 100);
    put32(k, VXD_KSPS_CONSTRAINT0 + 4, 1);
    put32(k, VXD_KSPS_LEVEL_IDC, 40);
    put32(k, VXD_KSPS_SPS_ID, 3);
    put32(k, VXD_KSPS_CHROMA_FORMAT_IDC, 1);
    put32(k, VXD_KSPS_SCALING_PRESENT, 1);
    /* list 0 custom with a wrap past 255, list 1 its default, list 6 a custom 8x8 */
    k[VXD_KSPS_LIST_PRESENT] = 1;
    for (unsigned i = 0; i < 16; i++) {
        k[VXD_KSPS_LISTS_4X4 + i] = i == 5 ? 250 : 4 + 3 * i;
    }
    k[VXD_KSPS_LIST_PRESENT + 1] = 1;
    k[VXD_KSPS_LIST_DEFAULT + 1] = 1;
    memset(k + VXD_KSPS_LISTS_4X4 + 16, 8, 16);
    k[VXD_KSPS_LIST_PRESENT + 6] = 1;
    for (unsigned i = 0; i < 64; i++) {
        k[VXD_KSPS_LISTS_8X8 + i] = 6 + (i * 7) % 60;
    }
    put32(k, VXD_KSPS_LOG2_MAX_FRAME_NUM, 5);
    put32(k, VXD_KSPS_POC_TYPE, 1);
    put32(k, VXD_KSPS_OFFSET_NON_REF, (uint32_t)-2);
    put32(k, VXD_KSPS_OFFSET_TOP_BOTTOM, 1);
    put32(k, VXD_KSPS_POC_CYCLE_LEN, 3);
    for (unsigned i = 0; i < 3; i++) {
        put32(k, VXD_KSPS_OFFSET_REF_FRAME + 4 * i, (uint32_t)offsets[i]);
    }
    put32(k, VXD_KSPS_MAX_NUM_REF_FRAMES, 4);
    put32(k, VXD_KSPS_WIDTH_MBS, 79);
    put32(k, VXD_KSPS_HEIGHT_MAP_UNITS, 22);
    put32(k, VXD_KSPS_MB_ADAPTIVE, 1);
    put32(k, VXD_KSPS_DIRECT_8X8, 1);
    put32(k, VXD_KSPS_CROPPING, 1);
    put32(k, VXD_KSPS_CROP_LEFT + 12, 4);
    put32(k, VXD_KSPS_VUI_PRESENT, 1);
    put32(k, VXD_KSPS_VUI_RESTRICTION, 1);
    put32(k, VXD_KSPS_VUI_MV_OVER_BOUNDS, 1);
    put32(k, VXD_KSPS_VUI_MV_LEN_H, 11);
    put32(k, VXD_KSPS_VUI_MV_LEN_V, 9);
    put32(k, VXD_KSPS_VUI_NUM_REORDER, 2);
    put32(k, VXD_KSPS_VUI_MAX_DEC_BUF, 4);
    roundtrip_sps(k);
}

static void test_rejects_bad_fields(void)
{
    uint8_t k[VXD_H264_KSPS_SIZE] = { 0 }, p[VXD_H264_KPPS_SIZE] = { 0 }, nal[64];

    /* an sps the kernel never marked valid, then one with a poc type past 2 */
    g_assert_cmpuint(vxd_h264_sps_nal(k, nal, sizeof(nal)), ==, 0);
    put32(k, VXD_KSPS_VALID, 1);
    put32(k, VXD_KSPS_PROFILE_IDC, 77);
    put32(k, VXD_KSPS_POC_TYPE, 3);
    g_assert_cmpuint(vxd_h264_sps_nal(k, nal, sizeof(nal)), ==, 0);
    put32(k, VXD_KSPS_POC_TYPE, 2);
    g_assert_cmpuint(vxd_h264_sps_nal(k, nal, sizeof(nal)), >, 0);
    /* a buffer too small for the unit */
    g_assert_cmpuint(vxd_h264_sps_nal(k, nal, 3), ==, 0);
    /* slice groups */
    put32(p, VXD_KPPS_SLICE_GROUPS, 1);
    g_assert_cmpuint(vxd_h264_pps_nal(p, nal, sizeof(nal)), ==, 0);
}

typedef struct Decoded {
    GHashTable *md5;    /* tag -> md5 of the picture */
    int width, height;
} Decoded;

static void collect(void *opaque, uint64_t tag, const VXDPicture *pic)
{
    Decoded *d = opaque;
    GChecksum *sum = g_checksum_new(G_CHECKSUM_MD5);

    for (int y = 0; y < pic->height; y++) {
        g_checksum_update(sum, pic->plane[0] + y * pic->stride[0], pic->width);
    }
    for (int c = 1; c < 3; c++) {
        for (int y = 0; y < pic->height / 2; y++) {
            g_checksum_update(sum, pic->plane[c] + y * pic->stride[c], pic->width / 2);
        }
    }
    d->width = pic->width;
    d->height = pic->height;
    g_hash_table_insert(d->md5, GUINT_TO_POINTER((guint)tag), g_strdup(g_checksum_get_string(sum)));
    g_checksum_free(sum);
}

static void append_unit(GByteArray *pkt, const uint8_t *data, size_t len)
{
    static const uint8_t start[4] = { 0, 0, 0, 1 };

    g_byte_array_append(pkt, start, 4);
    g_byte_array_append(pkt, data, len);
}

/*
 * decodes a fixture one picture per call, with its own parameter sets or the rebuilt ones in
 * their place; returns the number of pictures submitted
 */
static unsigned decode_fixture(const VXDFixture *fx, bool rebuilt, Decoded *out)
{
    VXDDecoder *dec = vxd_decoder_new(VXD_CODEC_H264);
    GByteArray *pkt = g_byte_array_new();
    Nal nals[256];
    size_t n = split_nals(fx->data, fx->len, nals, G_N_ELEMENTS(nals));
    unsigned pictures = 0;

    g_assert_nonnull(dec);
    for (size_t i = 0; i < n; i++) {
        unsigned type = nals[i].data[0] & 0x1f;

        if (type == 7 || type == 8) {
            if (rebuilt) {
                uint8_t k[VXD_H264_KSPS_SIZE], unit[1024];
                size_t len;

                if (type == 7) {
                    g_assert_true(parse_sps(nals[i].data, nals[i].len, k));
                    len = vxd_h264_sps_nal(k, unit, sizeof(unit));
                } else {
                    g_assert_true(parse_pps(nals[i].data, nals[i].len, k));
                    len = vxd_h264_pps_nal(k, unit, sizeof(unit));
                }
                g_assert_cmpuint(len, >, 0);
                append_unit(pkt, unit, len);
            } else {
                append_unit(pkt, nals[i].data, nals[i].len);
            }
        } else if (type == 1 || type == 5) {
            append_unit(pkt, nals[i].data, nals[i].len);
            g_assert_true(vxd_decoder_decode(dec, pkt->data, pkt->len, pictures, collect, out));
            g_byte_array_set_size(pkt, 0);
            pictures++;
        }
    }
    g_byte_array_free(pkt, true);
    vxd_decoder_free(dec);
    return pictures;
}

#ifdef CONFIG_VXD_AVCODEC
/*
 * the fixture through plain libavcodec, pictures collected in its display order by the packet number they
 * were submitted under and drained at the end: what each packet's picture must be
 */
static void reference_decode(const VXDFixture *fx, Decoded *out)
{
    const AVCodec *c = avcodec_find_decoder(AV_CODEC_ID_H264);
    AVCodecContext *ctx = avcodec_alloc_context3(c);
    AVPacket *pkt = av_packet_alloc();
    AVFrame *frame = av_frame_alloc();
    GByteArray *data = g_byte_array_new();
    Nal nals[256];
    size_t n = split_nals(fx->data, fx->len, nals, G_N_ELEMENTS(nals));
    int64_t pictures = 0;

    ctx->thread_count = 1;
    ctx->apply_cropping = 0;
    g_assert_cmpint(avcodec_open2(ctx, c, NULL), ==, 0);
    for (size_t i = 0; i <= n; i++) {
        unsigned type = i < n ? nals[i].data[0] & 0x1f : 0;

        if (i < n) {
            append_unit(data, nals[i].data, nals[i].len);
            if (type != 1 && type != 5) {
                continue;
            }
            g_byte_array_append(data, (const uint8_t[AV_INPUT_BUFFER_PADDING_SIZE]){ 0 },
                                AV_INPUT_BUFFER_PADDING_SIZE);
            pkt->data = data->data;
            pkt->size = (int)(data->len - AV_INPUT_BUFFER_PADDING_SIZE);
            pkt->pts = pictures++;
            g_assert_cmpint(avcodec_send_packet(ctx, pkt), ==, 0);
            g_byte_array_set_size(data, 0);
        } else {
            g_assert_cmpint(avcodec_send_packet(ctx, NULL), ==, 0);
        }
        while (avcodec_receive_frame(ctx, frame) == 0) {
            VXDPicture pic = { frame->width, frame->height };

            for (int k = 0; k < 3; k++) {
                pic.plane[k] = frame->data[k];
                pic.stride[k] = frame->linesize[k];
            }
            collect(out, (uint64_t)frame->pts, &pic);
            av_frame_unref(frame);
        }
    }
    g_byte_array_free(data, true);
    av_frame_free(&frame);
    av_packet_free(&pkt);
    avcodec_free_context(&ctx);
}
#endif

static void test_decode_with_rebuilt_headers(void)
{
    if (!vxd_decoder_available()) {
        g_test_skip("built without libavcodec");
        return;
    }
    for (size_t f = 0; f < G_N_ELEMENTS(vxd_fixtures); f++) {
        Decoded a = { g_hash_table_new_full(NULL, NULL, NULL, g_free) };
        Decoded b = { g_hash_table_new_full(NULL, NULL, NULL, g_free) };
        unsigned pictures = decode_fixture(&vxd_fixtures[f], false, &a);
        GHashTableIter it;
        gpointer key, value;

        g_assert_cmpuint(decode_fixture(&vxd_fixtures[f], true, &b), ==, pictures);
        /* every picture leaves with its own packet, none held back by the reorder depth */
        g_assert_cmpuint(g_hash_table_size(a.md5), ==, pictures);
        g_assert_cmpuint(g_hash_table_size(b.md5), ==, pictures);
        /* the output is the coded size, 64x48 */
        g_assert_cmpint(b.width, ==, 64);
        g_assert_cmpint(b.height, ==, 48);
        g_hash_table_iter_init(&it, a.md5);
        while (g_hash_table_iter_next(&it, &key, &value)) {
            g_assert_cmpstr(g_hash_table_lookup(b.md5, key), ==, value);
        }
#ifdef CONFIG_VXD_AVCODEC
        {
            /* and each is the finished picture of that packet, b-frame neighbours included */
            Decoded ref = { g_hash_table_new_full(NULL, NULL, NULL, g_free) };

            reference_decode(&vxd_fixtures[f], &ref);
            g_assert_cmpuint(g_hash_table_size(ref.md5), ==, pictures);
            g_hash_table_iter_init(&it, ref.md5);
            while (g_hash_table_iter_next(&it, &key, &value)) {
                g_assert_cmpstr(g_hash_table_lookup(a.md5, key), ==, value);
            }
            g_hash_table_destroy(ref.md5);
        }
#endif
        g_hash_table_destroy(a.md5);
        g_hash_table_destroy(b.md5);
    }
}

static void test_decode_refuses_garbage(void)
{
    static const uint8_t junk[] = { 0, 0, 0, 1, 0x65, 0xff, 0xff, 0xff };
    VXDDecoder *dec;
    Decoded d = { g_hash_table_new_full(NULL, NULL, NULL, g_free) };

    if (!vxd_decoder_available()) {
        g_assert_null(vxd_decoder_new(VXD_CODEC_H264));
        g_assert_false(vxd_decoder_decode(NULL, junk, sizeof(junk), 0, collect, &d));
        g_hash_table_destroy(d.md5);
        return;
    }
    dec = vxd_decoder_new(VXD_CODEC_H264);
    /* a slice with no parameter sets yields no picture, whether or not it is refused */
    vxd_decoder_decode(dec, junk, sizeof(junk), 0, collect, &d);
    g_assert_cmpuint(g_hash_table_size(d.md5), ==, 0);
    g_assert_false(vxd_decoder_decode(dec, junk, 0, 0, collect, &d));
    vxd_decoder_reset(dec);
    vxd_decoder_free(dec);
    g_hash_table_destroy(d.md5);
}

int main(int argc, char **argv)
{
    g_test_init(&argc, &argv, NULL);
    g_test_add_func("/vxd-h264/fixture-roundtrip", test_fixture_roundtrip);
    g_test_add_func("/vxd-h264/synthetic-sps", test_synthetic_sps);
    g_test_add_func("/vxd-h264/rejects-bad-fields", test_rejects_bad_fields);
    g_test_add_func("/vxd-h264/decode-with-rebuilt-headers", test_decode_with_rebuilt_headers);
    g_test_add_func("/vxd-h264/decode-refuses-garbage", test_decode_refuses_garbage);
    return g_test_run();
}
