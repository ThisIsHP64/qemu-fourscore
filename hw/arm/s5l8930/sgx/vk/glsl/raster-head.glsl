/*
 * gpu pixel stage of the sgx535 renderer, part 1 of 3: the buffers of a render and the texture unit. a port of
 * isp.c, tsp.c and tex.c sgx_tex_sample; the host (vk/vk-stage.c) fills the buffers in the layouts below.
 *
 * one invocation is one pixel of a 16 x 16 tile; four consecutive subgroup invocations form a 2x2 quad (bit 0
 * of the lane is x, bit 1 is y), the way the c pixel stage runs a quad in lock step. a dispatch is one segment
 * of a draw: each workgroup takes a tile and walks the primitives binned to it in submission order.
 *
 * every value that decides a pixel is computed with the same ieee operations as the c code: precise keeps the
 * compiler from fusing or reordering them, the edge functions are exact 64 bit integers, everything else is
 * single precision, and every float division goes through usse_div
 */

layout(local_size_x = 256) in;

const uint TILE = 16u;

/* the frame (bgra, row 0 first), the depth (f32 bits) and the isp word of each pixel: stencil in b0-7, the
 * visible bit in b8 */
layout(std430, binding = 0) buffer Frame { uint frame[]; };
layout(std430, binding = 1) buffer Depth { uint depth[]; };
layout(std430, binding = 2) buffer Isp { uint ispbuf[]; };

/* a primitive as isp_setup leaves it (render-internal.h PrimSetup), packed by vk-stage.c */
struct PrimRec {
    int64_t ec[3];
    int ea[3];       /* e_i = ea X + eb Y + ec at X, Y in 1/256 pixel */
    int eb[3];
    float inv_area;
    float bias;
    float rw[3];     /* 1 / w of each vertex */
    int x0, y0, x1, y1;
    uint v0, v1, v2, provoking;
    uint flags;  /* b0-2 top left edges, b3 group, b4 facing, b5 always front, b6 point, b7 flat depth, b8 affine */
    uint draw;
    uint pad;
};
layout(std430, binding = 3) readonly buffer Prims { PrimRec prims[]; };

/* vertices: window x, y, z, clip w, the point sprite coordinate, then the varyings (o4 onwards) as far as any draw
 * reads them, pc.vstride words in all */
const uint V_VAR = 6u;
const uint MAX_VARYINGS = 60u;
layout(std430, binding = 4) readonly buffer Verts { float verts[]; };

/* draw records, DSTRIDE words each */
const uint DSTRIDE = 256u;
const uint DR_ISP = 0u;        /* isp words of group 0 then group 1 */
const uint DR_FLAGS = 6u;      /* b0-2 pass type, b3 has sa, b4 point size output */
const uint DR_SETOFF = 8u;     /* the output sets' first output and size */
const uint DR_SETSIZE = 16u;
const uint DR_COLOUR0 = 24u;   /* the colour block's first output, 0xffffffff for none */
const uint DR_NSMP = 25u;      /* entries of the smp texture table */
const uint DR_TEXSLOT = 32u;   /* the texture slot of each tsp entry that samples */
//@535
const uint DR_SMP = 48u;       /* smp texture table: words 0 to 2 and the slot, 16 entries */
//@543
const uint DR_SMP = 48u;       /* smp texture table: words 0 to 2, then the slot with word 3 b28-31, 16 entries */
//@end
const uint DR_SA = 128u;       /* the secondary program's result */
layout(std430, binding = 5) readonly buffer Draws { uint draws[]; };

/* per draw error words first (a bit per usse status), then the tiles of each dispatch (x | y << 16, offset of
 * its primitive list, length) and the lists */
layout(std430, binding = 6) buffer Bins { uint bins[]; };

/*
 * textures: TEXD words of descriptor per slot from word 0 (width, height, levels, flags, wrap s, wrap t, lod
 * bias, then the texel offset of every face and level), the decoded texels after them
 */
const uint TEXD = 88u;
const uint TEX_MAX_LEVELS = 13u;
const uint TF_FILTERABLE = 1u, TF_MIN_LINEAR = 2u, TF_MAG_LINEAR = 4u, TF_MIP_LINEAR = 8u, TF_MIPMAPPED = 16u,
           TF_CUBE = 32u;
//@543
const uint TF_FLOAT = 64u;  /* half float texels, or 32 bit ones with TF_F32. descriptor word 7 then holds what r, g, b
                             * and a take, 4 bits each: 0 to 3 a stored channel, 4 zero and 5 one, and from bit 16
                             * how many of them a sample gives. more than two halves and two floats take two words */
const uint TF_F32 = 128u;
//@end
layout(std430, binding = 7) readonly buffer Tex { uint tex[]; };

layout(push_constant) uniform Push {
    uint draw;
    uint tiles;   /* word of the dispatch's first tile in bins */
    uint width;   /* the frame */
    uint height;
    float scale;  /* frame pixels per viewport pixel */
    uint vstride; /* words of a vertex */
} pc;

/* from the usse library, which comes after this part */
float usse_div(float a, float b);
//@543
float usse_f16_to_f32(uint h);
//@end

/*
 * an int64 to float rounded to nearest even, as the host's conversion does; spelled out in integers so the
 * result does not depend on how a driver lowers the 64 bit conversion. |v| stays below 2^62 here
 */
float i64_to_f32(int64_t v)
{
    if (v == 0l) {
        return 0.0;
    }
    uint sign = v < 0l ? 0x80000000u : 0u;
    uint64_t m = uint64_t(v < 0l ? -v : v);
    uint hi = uint(m >> 32), lo = uint(m);
    int msb = hi != 0u ? 32 + findMSB(hi) : findMSB(lo);
    uint sig;

    if (msb <= 23) {
        sig = lo << uint(23 - msb);
    } else {
        int sh = msb - 23;
        uint64_t q = m >> sh, rem = m & ((uint64_t(1) << sh) - uint64_t(1)), half_ = uint64_t(1) << (sh - 1);

        if (rem > half_ || (rem == half_ && (q & uint64_t(1)) != uint64_t(0))) {
            q++;
        }
        if (q == uint64_t(1u << 24)) {
            q >>= 1;
            msb++;
        }
        sig = uint(q);
    }
    return uintBitsToFloat(sign | uint(msb + 127) << 23 | (sig & 0x7fffffu));
}

/* a float to int as the host's conversion gives it: out of range and nan become INT_MIN (x86 cvttss2si) */
int host_f2i(float f)
{
    return f >= -2147483648.0 && f < 2147483648.0 ? int(f) : int(0x80000000u);
}

/* i modulo size, never negative; written without negative operands, whose % glsl leaves undefined */
int pos_mod(int i, int size)
{
    return i >= 0 ? i % size : (size - 1) - ((-1 - i) % size);
}

/* tex.c wrap_coord */
int wrap_coord(int i, int size, uint mode)
{
    switch (mode) {
    case 0u:
        return pos_mod(i, size);
    case 1u: {
        int period = 2 * size, m = pos_mod(i, period);

        return m < size ? m : period - 1 - m;
    }
    case 3u:
        i = i < 0 ? -1 - i : i;
        return i >= size ? size - 1 : i;
    default:
        return i < 0 ? 0 : (i >= size ? size - 1 : i);
    }
}

uint tex_dim(uint v, uint level)
{
    return (v >> level) != 0u ? v >> level : 1u;
}

uint tex_fetch(uint d, uint face, uint level, int x, int y)
{
    uint w = tex_dim(tex[d], level), h = tex_dim(tex[d + 1u], level);

    x = wrap_coord(x, int(w), tex[d + 4u]);
    y = wrap_coord(y, int(h), tex[d + 5u]);
    return tex[tex[d + 8u + face * TEX_MAX_LEVELS + level] + uint(y) * w + uint(x)];
}

//@543
/* tex.c fetch_floats */
void tex_fetch_floats(uint d, uint face, uint level, int x, int y, out float res[4])
{
    uint w = tex_dim(tex[d], level), h = tex_dim(tex[d + 1u], level), lanes = tex[d + 7u], at;

    x = wrap_coord(x, int(w), tex[d + 4u]);
    y = wrap_coord(y, int(h), tex[d + 5u]);
    bool wide = (tex[d + 3u] & TF_F32) != 0u;

    at = tex[d + 8u + face * TEX_MAX_LEVELS + level] +
         (lanes >> 16 > (wide ? 1u : 2u) ? 2u : 1u) * (uint(y) * w + uint(x));
    for (uint c = 0u; c < 4u; c++) {
        uint lane = lanes >> (4u * c) & 0xfu;

        if (lane > 3u) {
            res[c] = lane == 5u ? 1.0 : 0.0;
        } else {
            res[c] = wide ? uintBitsToFloat(tex[at + lane])
                          : usse_f16_to_f32(tex[at + (lane >> 1)] >> (16u * (lane & 1u)) & 0xffffu);
        }
    }
}

/* the float part of tex.c sample_level */
void sample_level_floats(uint d, uint face, uint level, float fx, float fy, bool linear, out float res[4])
{
    if (!linear) {
        tex_fetch_floats(d, face, level, host_f2i(floor(fx)), host_f2i(floor(fy)), res);
        return;
    }
    precise float bx = fx - 0.5;
    precise float by = fy - 0.5;
    precise float ax = bx - floor(bx);
    precise float ay = by - floor(by);
    int x0 = host_f2i(floor(bx)), y0 = host_f2i(floor(by));
    float t00[4], t10[4], t01[4], t11[4];

    tex_fetch_floats(d, face, level, x0, y0, t00);
    tex_fetch_floats(d, face, level, x0 + 1, y0, t10);
    tex_fetch_floats(d, face, level, x0, y0 + 1, t01);
    tex_fetch_floats(d, face, level, x0 + 1, y0 + 1, t11);
    for (int c = 0; c < 4; c++) {
        precise float a = t00[c] * (1.0 - ax) + t10[c] * ax;
        precise float b = t01[c] * (1.0 - ax) + t11[c] * ax;
        precise float v = a * (1.0 - ay) + b * ay;

        res[c] = v;
    }
}

//@end
/* tex.c sample_level: nearest, or bilinear per byte channel */
void sample_level(uint d, uint face, uint level, float s, float tt, bool linear, out float res[4], out uint raw)
{
    uint w = tex_dim(tex[d], level), h = tex_dim(tex[d + 1u], level);
    precise float fx = s * float(w);
    precise float fy = tt * float(h);

//@543
    if ((tex[d + 3u] & TF_FLOAT) != 0u) {
        raw = 0u;
        sample_level_floats(d, face, level, fx, fy, linear, res);
        return;
    }
//@end
    if (!linear || (tex[d + 3u] & TF_FILTERABLE) == 0u) {
        uint v = tex_fetch(d, face, level, host_f2i(floor(fx)), host_f2i(floor(fy)));

        raw = v;
        for (int c = 0; c < 4; c++) {
            res[c] = float(v >> (8 * c) & 0xffu);
        }
        return;
    }
    precise float gx = fx - 0.5;
    precise float gy = fy - 0.5;
    int x0 = host_f2i(floor(gx)), y0 = host_f2i(floor(gy));
    precise float ax = gx - float(x0);
    precise float ay = gy - float(y0);
    uint t00 = tex_fetch(d, face, level, x0, y0), t10 = tex_fetch(d, face, level, x0 + 1, y0);
    uint t01 = tex_fetch(d, face, level, x0, y0 + 1), t11 = tex_fetch(d, face, level, x0 + 1, y0 + 1);

    raw = t00;
    for (int c = 0; c < 4; c++) {
        precise float a = float(t00 >> (8 * c) & 0xffu) * (1.0 - ax) + float(t10 >> (8 * c) & 0xffu) * ax;
        precise float b = float(t01 >> (8 * c) & 0xffu) * (1.0 - ax) + float(t11 >> (8 * c) & 0xffu) * ax;
        precise float v = a * (1.0 - ay) + b * ay;

        res[c] = v;
    }
}

/* tex.c cube_face: gl's major axis rule, faces +x -x +y -y +z -z */
uint cube_face(vec3 dir, out float s, out float t, out float major)
{
    float ax = abs(dir.x), ay = abs(dir.y), az = abs(dir.z), sc, tc, ma;
    uint face;

    if (ax >= ay && ax >= az) {
        face = dir.x >= 0.0 ? 0u : 1u;
        ma = ax;
        sc = dir.x >= 0.0 ? -dir.z : dir.z;
        tc = -dir.y;
    } else if (ay >= az) {
        face = dir.y >= 0.0 ? 2u : 3u;
        ma = ay;
        sc = dir.x;
        tc = dir.y >= 0.0 ? dir.z : -dir.z;
    } else {
        face = dir.z >= 0.0 ? 4u : 5u;
        ma = az;
        sc = dir.z >= 0.0 ? dir.x : -dir.x;
        tc = -dir.y;
    }
    ma = ma == 0.0 ? 1.0 : ma;
    precise float s1 = usse_div(sc, ma) + 1.0;
    precise float t1 = usse_div(tc, ma) + 1.0;
    s = s1 * 0.5;
    t = t1 * 0.5;
    major = ma;
    return face;
}

/* tex.c sgx_tex_log2f, operation for operation with the same constants as float bits */
const uint LOG2_INVC[16] = uint[16](
    0x3f783e10u, 0x3f6a0ea1u, 0x3f5d67c9u, 0x3f520d21u, 0x3f47ce0cu, 0x3f3e82fau, 0x3f360b61u, 0x3f2e4c41u,
    0x3f272f05u, 0x3f20a0a1u, 0x3f1a90e8u, 0x3f14f209u, 0x3f0fb824u, 0x3f0ad8f3u, 0x3f064b8au, 0x3f020821u);
const uint LOG2_LOGC[16] = uint[16](
    0x3cfc14c8u, 0x3db78694u, 0x3e14aa96u, 0x3e4a92d4u, 0x3e7dc8c6u, 0x3e974716u, 0x3eae8dedu, 0x3ec4d19du,
    0x3eda27bdu, 0x3eeea34fu, 0x3f012a95u, 0x3f0aa61fu, 0x3f13caf0u, 0x3f1c9f07u, 0x3f2527c4u, 0x3f2d6a01u);
const uint LOG2_LN2INV = 0x3fb8aa3bu;
const uint LN1P_COEF[5] = uint[5](0x3f800000u, 0xbf000000u, 0x3eaaaaabu, 0xbe800000u, 0x3e4ccccdu);

float tex_log2f(float x)
{
    uint b = floatBitsToUint(x);
    int e;

    if ((b >> 23) == 0u) {
        precise float n = x * 8388608.0;

        b = floatBitsToUint(n);
        e = int(b >> 23) - 150;
    } else {
        e = int(b >> 23) - 127;
    }
    uint frac = b & 0x7fffffu;

    if (frac == 0u) {
        return float(e);
    }
    uint j = frac >> 19;
    float m = uintBitsToFloat(frac | 0x3f800000u);
    precise float z = m * uintBitsToFloat(LOG2_INVC[j]) - 1.0;
    precise float p = uintBitsToFloat(LN1P_COEF[4]);

    for (int n = 3; n >= 0; n--) {
        p = p * z + uintBitsToFloat(LN1P_COEF[n]);
    }
    precise float r = float(e) + (uintBitsToFloat(LOG2_LOGC[j]) + p * z) * uintBitsToFloat(LOG2_LN2INV);
    return r;
}

//@535
/* tex.c sgx_tex_sample on the texture in slot; grad as the request carries it */
//@543
/* tex.c sgx_tex_sample on the texture in slot; grad as the request carries it. raw asks for a float per channel on
 * this core. its false is a half float texture sampled in its native format, which is not modelled */
//@end
bool tex_sample(uint slot, uint dim, vec3 coord, int lod_mode, float lod, float grad[6], bool has_grad, bool raw,
                out uint res[4], out uint count)
{
    uint d = slot * TEXD, flags = tex[d + 3u], levels = tex[d + 2u];
    float s = coord.x, tt = dim >= 2u ? coord.y : 0.5, scale = 1.0;
    precise float lambda = 0.0;
    uint face = 0u, rawv = 0u;
    float c0[4], c1[4];
    bool linear;

    res = uint[4](0u, 0u, 0u, 0u);
    count = 1u;
    if ((flags & TF_CUBE) != 0u) {
        float major;

        face = cube_face(coord, s, tt, major);
        scale = usse_div(0.5, major);
    }
    bool lod_matters = ((flags & TF_MIPMAPPED) != 0u && levels > 1u) ||
                       ((flags & TF_MIN_LINEAR) != 0u) != ((flags & TF_MAG_LINEAR) != 0u);

    if (lod_mode == 2) {
        lambda = lod;
    } else if (has_grad && lod_matters) {
        precise float ax = grad[0] * scale * float(tex[d]);
        precise float ay = grad[1] * scale * float(tex[d + 1u]);
        precise float bx = grad[3] * scale * float(tex[d]);
        precise float by = grad[4] * scale * float(tex[d + 1u]);
        precise float dx2 = ax * ax + ay * ay;
        precise float dy2 = bx * bx + by * by;
        float rho2 = dx2 > dy2 ? dx2 : dy2;

        if (!(rho2 > 0.0)) {
            lambda = -1000.0;
        } else if (isinf(rho2)) {
            lambda = 1000.0;
        } else {
            precise float half_log = 0.5 * tex_log2f(rho2);
            lambda = half_log;
        }
    }
    precise float extra = uintBitsToFloat(tex[d + 6u]) + (lod_mode == 1 ? lod : 0.0);
    lambda = lambda + extra;
    linear = lambda <= 0.0 ? (flags & TF_MAG_LINEAR) != 0u : (flags & TF_MIN_LINEAR) != 0u;
//@535
    if (raw) {
        linear = false;
        lambda = 0.0;
    }
//@end
    uint lv0 = 0u, lv1 = 0u;
    int nlevels = 1;
    float f = 0.0;

    if (!((flags & TF_MIPMAPPED) == 0u || lambda <= 0.0 || levels == 1u)) {
        if ((flags & TF_MIP_LINEAR) == 0u) {
            precise float dl = ceil(lambda + 0.5) - 1.0;

            lv0 = dl < 0.0 ? 0u : (dl > float(levels - 1u) ? levels - 1u : uint(dl));
        } else {
            precise float ff = lambda - floor(lambda);

            lv0 = uint(floor(lambda));
            lv0 = lv0 > levels - 1u ? levels - 1u : lv0;
            lv1 = lv0 + 1u > levels - 1u ? levels - 1u : lv0 + 1u;
            f = ff;
            nlevels = 2;
        }
    }
    /* one call site: the compiler copies a whole texel filter into each */
    for (int i = 0; i < nlevels; i++) {
        float ci[4];

        sample_level(d, face, i == 0 ? lv0 : lv1, s, tt, linear, ci, rawv);
        for (int c = 0; c < 4; c++) {
            if (i == 0) {
                c0[c] = ci[c];
            } else {
                c1[c] = ci[c];
            }
        }
    }
    if (nlevels == 2) {
        for (int c = 0; c < 4; c++) {
            precise float v = c0[c] * (1.0 - f) + c1[c] * f;

            c0[c] = v;
        }
    }
//@543
    if (raw) {
        for (int c = 0; c < 4; c++) {
            res[c] = floatBitsToUint((flags & TF_FLOAT) != 0u ? c0[c] : usse_div(c0[c], 255.0));
        }
        count = (flags & TF_FLOAT) != 0u ? tex[d + 7u] >> 16 : 4u;
        return true;
    }
    if ((flags & TF_FLOAT) != 0u) {
        res[0] = floatBitsToUint(c0[0]);
        res[1] = floatBitsToUint(c0[1]);
        count = tex[d + 7u] >> 16;
        return (flags & TF_F32) != 0u;
    }
//@end
    if ((flags & TF_FILTERABLE) == 0u) {
        res[0] = rawv;
    } else {
        for (int c = 0; c < 4; c++) {
            precise float v = c0[c] + 0.5;

            res[0] |= uint(v < 0.0 ? 0.0 : (v > 255.0 ? 255.0 : v)) << uint(8 * c);
        }
    }
    return true;
}

/*
 * smp: the texture whose words 0 to 2 match the request (as sgx_tex_get finds it) from the draw's table, which
 * the host filled from the sa words the program's smp operands name. a miss fails the sample and the host
 * renders again on the cpu. the gradients of a 4x render span a sample, so they are scaled to the resolved
 * pixel like tsp_sample does
 */
bool usse_texture_sample(uint state[4], uint dim, vec3 coord, int lod_mode, float lod, float grad[6],
                         bool has_grad, bool raw, out uint res[4], out uint count)
{
    uint base = pc.draw * DSTRIDE, n = draws[base + DR_NSMP];

    res = uint[4](0u, 0u, 0u, 0u);
    count = 0u;
    for (uint i = 0u; i < n; i++) {
        uint e = base + DR_SMP + 4u * i;

//@535
        if (draws[e] == state[0] && draws[e + 1u] == state[1] && draws[e + 2u] == state[2]) {
//@543
        /* bits 28 to 30 of word 3 order the channels */
        if (draws[e] == state[0] && draws[e + 1u] == state[1] && draws[e + 2u] == state[2] &&
            ((draws[e + 3u] ^ state[3]) & 0x70000000u) == 0u) {
            if (raw && (state[3] >> 31) == 0u &&
                (tex[(draws[e + 3u] & 0x0fffffffu) * TEXD + 3u] & TF_FLOAT) == 0u) {
                return false;  /* only a normalized or float texture converts */
            }
//@end
            if (has_grad && pc.scale != 1.0) {
                for (int k = 0; k < 6; k++) {
                    precise float g = grad[k] * pc.scale;

                    grad[k] = g;
                }
            }
//@535
            return tex_sample(draws[e + 3u], dim, coord, lod_mode, lod, grad, has_grad, raw, res, count);
//@543
            return tex_sample(draws[e + 3u] & 0x0fffffffu, dim, coord, lod_mode, lod, grad, has_grad, raw, res,
                              count);
//@end
        }
    }
    return false;
}
