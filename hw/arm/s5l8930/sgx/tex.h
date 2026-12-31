/*
 * texture unit of the sgx535 software renderer: decodes the textures a render samples (formats, layouts,
 * mip chains, cube faces) and samples them with the filter and wrap modes of their control words.
 *
 * the control words are the 535's own (docs/sgx535.md "Phase 7"): T0 wrap, filter and mip fields (the stride
 * of a linear texture), T1 format, layout and size, T2 the base address, T3 the sample's half.
 * results are what the 535 returns into the pa or temporary registers: one register of bytes for the 8 bit
 * per channel formats (B, G, R, A from byte 0, whatever order memory holds), the raw bits for the f16 and
 * f32 formats, the raw two channel and one channel values for formats 0x07 and 0x00 (format 0x00 with T0
 * b30 is gl's luminance: the unit replicates the byte into b, g and r)
 */
#ifndef HW_ARM_S5L8930_SGX_TEX_H
#define HW_ARM_S5L8930_SGX_TEX_H

#include <pthread.h>
#include "sgx-core.h"
#include "sgx-mem.h"
#include "twiddle.h"
#include "usse-exec.h"

#define TEX_MAX_LEVELS 13
#define TEX_MAX_FACES 6

enum {
    TEXFMT_8 = 0x00, TEXFMT_ARGB4444 = 0x02, TEXFMT_ARGB1555 = 0x04, TEXFMT_RGB565 = 0x05, TEXFMT_88 = 0x07,
    TEXFMT_F16 = 0x0b, TEXFMT_BGRA8888 = 0x0c, TEXFMT_RGBA8888 = 0x0d, TEXFMT_F16X2 = 0x11, TEXFMT_F32 = 0x12,
    TEXFMT_DXT1 = 0x14, TEXFMT_DXT3 = 0x15, TEXFMT_DXT5 = 0x16, TEXFMT_PVRTC2 = 0x17, TEXFMT_PVRTC4 = 0x18,
    TEXFMT_PVRTCII2 = 0x19, TEXFMT_PVRTCII4 = 0x1a, TEXFMT_ETC1 = 0x1b, TEXFMT_YUY2 = 0x1c, TEXFMT_UYVY = 0x1d,
    /* sgx543 formats, numbered outside the 535's codes: the first channel lowest */
    TEXFMT_F16X4 = 0x20, TEXFMT_F32X2 = 0x21,
};

enum { TEXLAYOUT_TWIDDLED = 0, TEXLAYOUT_1 = 1, TEXLAYOUT_CUBE = 2, TEXLAYOUT_LINEAR = 3, TEXLAYOUT_SURFACE = 4 };

typedef struct SGXTexture {
    bool rgba;                   /* an sgx543 texture: red in byte 0, channels picked by its swizzle */
    uint8_t lane[4];             /* what r, g, b and a take: a stored channel from the lowest bits up, or a constant */
    uint8_t float_bits, chans;   /* an sgx543 float texture: 16 or 32, and the channels a sample gives. else 0 */
    uint32_t words[4];
    uint32_t format, layout, address;
    uint32_t width, height;      /* level 0 */
    uint32_t pitch;              /* texels per row of a linear or surface texture */
    uint32_t levels, faces;
    bool filterable;             /* bytes that filter per channel; false for the raw float formats */
    bool replicate;              /* T0 b30 on format 0x00: the byte fills b, g and r (gl luminance) */
    bool min_linear, mag_linear, mip_linear, mipmapped;
    uint32_t wrap_s, wrap_t, wrap_r;  /* 0 repeat, 1 mirrored repeat, 2 clamp to edge, 3 mirror once */
    float lod_bias;
    uint32_t *data[TEX_MAX_FACES][TEX_MAX_LEVELS];  /* decoded texels: a word each, or sgx_tex_texel_words */
    uint64_t serial;  /* unique to this decode for the life of the process, unlike the address of the struct */
} SGXTexture;

/* the words of one decoded texel */
static inline uint32_t sgx_tex_texel_words(const SGXTexture *t)
{
    return t->format == TEXFMT_F16X4 || t->format == TEXFMT_F32X2 ? 2 : 1;
}

#define TEX_CACHE_MAX 1024

/*
 * decoded textures kept between renders, keyed by their image words and a hash of the bytes they were decoded
 * from: a render reads a texture's bytes anyway, and hashing them is far cheaper than decoding them again, so a
 * guest that rewrites a texture simply misses. entries a render holds are never evicted under it
 */
typedef struct SGXTexStore SGXTexStore;

/* limit is the decoded bytes kept beyond what running renders hold */
SGXTexStore *sgx_tex_store_new(size_t limit);
void sgx_tex_store_free(SGXTexStore *s);
/* decodes saved by the store so far, and decodes done */
void sgx_tex_store_counts(SGXTexStore *s, uint64_t *hits, uint64_t *misses);

/* what one sgx543 render may decode. a guest can point many large textures at the same few pages, so its own
 * memory does not bound this. ios needs a few screens, far below it */
#define TEX543_BUDGET ((size_t)512 << 20)

/* the decoded textures of one render keyed by their control words. lookups take no lock: entries are only
 * appended and the count is published after the entry, so the pixel threads can decode a texture that only
 * a dependent sample names (an smp reads its words from registers) */
typedef struct SGXTexCache {
    SGXTexture *tex[TEX_CACHE_MAX];
    uint32_t count;
    pthread_mutex_t lock;
    SGXCore core;
    const SGXMem *mem;
    SGXTexStore *store;  /* NULL keeps the decodes to this render */
    size_t budget;       /* bytes the sgx543's textures may still decode to */
} SGXTexCache;

void sgx_tex_cache_init(SGXTexCache *c, const SGXMem *mem, SGXCore core, SGXTexStore *store);
void sgx_tex_cache_free(SGXTexCache *c);

/* the decoded texture of four control words, decoding it on first use; null when it cannot be decoded,
 * with the reason in err */
const SGXTexture *sgx_tex_get(SGXTexCache *c, const uint32_t words[4], char *err, size_t errlen);

/* log2 of a positive finite x, bit for bit the same as the gpu pixel stage's */
float sgx_tex_log2f(float x);

/* samples like the hardware's texture unit; out gets the result registers, count how many */
bool sgx_tex_sample(const SGXTexture *t, const USSESampleRequest *req, uint32_t out[4], uint32_t *count);

/* decoders exposed for the unit tests: a pvrtc texture of w x h texels into bgra words */
void sgx_tex_decode_pvrtc(const uint8_t *src, uint32_t w, uint32_t h, bool two_bpp, uint32_t *out);
void sgx_tex_decode_etc1_block(const uint8_t block[8], uint32_t out[16]);

#endif
