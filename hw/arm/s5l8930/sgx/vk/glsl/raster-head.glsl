/*
 * gpu pixel stage of the sgx535 renderer, part 1 of 3: the buffers of a render and the texture unit. a port of
 * isp.c, tsp.c and tex.c sgx_tex_sample; the host (vk/vk-stage.c) fills the buffers in the layouts below.
 *
 * one invocation is one pixel of a 16 x 16 tile; four consecutive subgroup invocations form a 2x2 quad (bit 0
 * of the lane is x, bit 1 is y), the way the c pixel stage runs a quad in lock step. a dispatch is one segment
 * of a draw: each workgroup takes a tile and walks the primitives binned to it in submission order.
 *
 * every value that decides a pixel is computed with the same ieee operations as the c code: precise keeps the
 * compiler from fusing or reordering them, doubles carry the edge, depth and attribute maths, and the one
 * float division of the texture unit goes through usse_div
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
    double ea[3];
    double eb[3];
    double ec[3];
    double area;
    double bias;
    double pad;
    int x0, y0, x1, y1;
    uint v0, v1, v2, provoking;
    uint flags;  /* b0-2 top left edges, b3 group, b4 facing, b5 always front, b6 point */
    uint draw;
    uint pad2[6];
};
layout(std430, binding = 3) readonly buffer Prims { PrimRec prims[]; };

/* vertices: window x, y, z, clip w, the point sprite coordinate, then the varyings (o4 onwards) */
const uint VSTRIDE = 68u;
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
const uint DR_SMP = 48u;       /* smp texture table: words 0 to 2 and the slot, 16 entries */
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
layout(std430, binding = 7) readonly buffer Tex { uint tex[]; };

layout(push_constant) uniform Push {
    uint draw;
    uint tiles;   /* word of the dispatch's first tile in bins */
    uint width;   /* the frame */
    uint height;
    float scale;  /* frame pixels per viewport pixel */
} pc;

/* from the usse library, which comes after this part */
float usse_div(float a, float b);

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

/* tex.c sample_level: nearest, or bilinear per byte channel */
void sample_level(uint d, uint face, uint level, float s, float tt, bool linear, out float res[4], out uint raw)
{
    uint w = tex_dim(tex[d], level), h = tex_dim(tex[d + 1u], level);
    precise float fx = s * float(w);
    precise float fy = tt * float(h);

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

/* tex.c sgx_tex_log2, operation for operation with the same constants */
const double LN1P_COEF[12] = double[12](
    1.0LF, -0.5LF, 0.33333333333333331LF, -0.25LF,
    0.20000000000000001LF, -0.16666666666666666LF, 0.14285714285714285LF, -0.125LF,
    0.1111111111111111LF, -0.10000000000000001LF, 0.090909090909090912LF, -0.083333333333333329LF);
const double LOG2_INVC[16] = double[16](
    0.96969696969696972LF, 0.91428571428571426LF, 0.86486486486486491LF, 0.82051282051282048LF,
    0.78048780487804881LF, 0.7441860465116279LF, 0.71111111111111114LF, 0.68085106382978722LF,
    0.65306122448979587LF, 0.62745098039215685LF, 0.60377358490566035LF, 0.58181818181818179LF,
    0.56140350877192979LF, 0.5423728813559322LF, 0.52459016393442626LF, 0.50793650793650791LF);
const double LOG2_LOGC[16] = double[16](
    0.03077165866675366LF, 0.089612158689687166LF, 0.14518200984449783LF, 0.19782574332991992LF,
    0.24783616390458121LF, 0.2954642128938359LF, 0.34092658697059319LF, 0.38441169891033206LF,
    0.42608439531090014LF, 0.46608972992459924LF, 0.50455601075239531LF, 0.54159728243274441LF,
    0.57731536503482361LF, 0.61180154110599294LF, 0.6451379613735847LF, 0.67739882359180614LF);

double tex_log2(double x)
{
    int e;
    precise double m = frexp(x, e) * 2.0LF;
    precise double p = 0.0LF;

    e--;
    if (m == 1.0LF) {
        return double(e);
    }
    int j = int((m - 1.0LF) * 16.0LF);
    precise double z = m * LOG2_INVC[j] - 1.0LF;
    for (int n = 11; n >= 0; n--) {
        p = p * z + LN1P_COEF[n];
    }
    precise double r = double(e) + (LOG2_LOGC[j] + p * z) * 1.4426950408889634LF;
    return r;
}

/* tex.c sgx_tex_sample on the texture in slot; grad as the request carries it */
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
    if (lod_mode == 2) {
        lambda = lod;
    } else if (has_grad) {
        precise float ax = grad[0] * scale * float(tex[d]);
        precise float ay = grad[1] * scale * float(tex[d + 1u]);
        precise float bx = grad[3] * scale * float(tex[d]);
        precise float by = grad[4] * scale * float(tex[d + 1u]);
        precise double dx2 = double(ax) * double(ax) + double(ay) * double(ay);
        precise double dy2 = double(bx) * double(bx) + double(by) * double(by);
        double rho2 = dx2 > dy2 ? dx2 : dy2;

        if (!(rho2 > 0.0LF)) {
            lambda = -1000.0;
        } else if (isinf(rho2)) {
            lambda = 1000.0;
        } else {
            precise double half_log = 0.5LF * tex_log2(rho2);
            lambda = float(half_log);
        }
    }
    precise float extra = uintBitsToFloat(tex[d + 6u]) + (lod_mode == 1 ? lod : 0.0);
    lambda = lambda + extra;
    linear = lambda <= 0.0 ? (flags & TF_MAG_LINEAR) != 0u : (flags & TF_MIN_LINEAR) != 0u;
    if (raw) {
        linear = false;
        lambda = 0.0;
    }
    if ((flags & TF_MIPMAPPED) == 0u || lambda <= 0.0 || levels == 1u) {
        sample_level(d, face, 0u, s, tt, linear, c0, rawv);
    } else if ((flags & TF_MIP_LINEAR) == 0u) {
        precise float dl = ceil(lambda + 0.5) - 1.0;
        uint level = dl < 0.0 ? 0u : (dl > float(levels - 1u) ? levels - 1u : uint(dl));

        sample_level(d, face, level, s, tt, linear, c0, rawv);
    } else {
        uint l0 = uint(floor(lambda)), l1;
        precise float f = lambda - floor(lambda);

        l0 = l0 > levels - 1u ? levels - 1u : l0;
        l1 = l0 + 1u > levels - 1u ? levels - 1u : l0 + 1u;
        sample_level(d, face, l0, s, tt, linear, c0, rawv);
        sample_level(d, face, l1, s, tt, linear, c1, rawv);
        for (int c = 0; c < 4; c++) {
            precise float v = c0[c] * (1.0 - f) + c1[c] * f;

            c0[c] = v;
        }
    }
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

        if (draws[e] == state[0] && draws[e + 1u] == state[1] && draws[e + 2u] == state[2]) {
            if (has_grad && pc.scale != 1.0) {
                for (int k = 0; k < 6; k++) {
                    precise float g = grad[k] * pc.scale;

                    grad[k] = g;
                }
            }
            return tex_sample(draws[e + 3u], dim, coord, lod_mode, lod, grad, has_grad, raw, res, count);
        }
    }
    return false;
}
