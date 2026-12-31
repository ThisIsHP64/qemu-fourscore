/*
 * gpu pixel stage, part 2 of 3: the tsp's iterated and sampled inputs of a pixel program (tsp.c
 * tsp_fill_quad). the host generates tsp_fill() from these calls with the draw's entries as constants, so
 * every pa register the iterators write has a constant number
 */

const uint SRC_COLOUR0 = 0xau;
const uint SRC_POSITION = 0xdu;
const uint SRC_DEPTH_PLANE = 0xeu;
const uint ITER_F32 = 0u, ITER_F16 = 1u, ITER_C10 = 2u, ITER_U8 = 3u;

/* the primitive this lane shades: its vertices (wound as setup left them), the flat one, its draw, the lane's
 * screen weights and what perspective correction needs (tsp.c weights) */
uint tsp_v[3];
uint tsp_flat;
uint tsp_draw;
bool tsp_sprite_set0;
float tsp_l[3];
float tsp_rw[3];
bool tsp_affine;
float tsp_iw, tsp_inv_iw;

/* tsp.c weights, once per lane and primitive */
void tsp_begin(uint pi, float l[3])
{
    tsp_l = l;
    tsp_rw = prims[pi].rw;
    tsp_affine = (prims[pi].flags >> 8 & 1u) != 0u;
    precise float iw = l[0] * tsp_rw[0] + l[1] * tsp_rw[1] + l[2] * tsp_rw[2];

    tsp_iw = iw;
    tsp_inv_iw = tsp_affine || iw == 0.0 ? 0.0 : usse_div(1.0, iw);
}

float vtx(uint v, uint k)
{
    return verts[v * pc.vstride + k];
}

/* tsp.c source: component k of an output set at vertex v */
float tsp_source(uint src, bool sprite, uint v, uint k)
{
    uint base = tsp_draw * DSTRIDE, off, size;

    if (sprite && k < 2u) {
        return vtx(v, 4u + k);
    }
    if (src == SRC_COLOUR0) {
        off = draws[base + DR_COLOUR0];
        size = 4u;
    } else {
        off = draws[base + DR_SETOFF + src];
        size = draws[base + DR_SETSIZE + src];
    }
    if (k >= size || off + k - 4u >= MAX_VARYINGS) {
        return k == 3u ? 1.0 : 0.0;
    }
    return vtx(v, V_VAR + off + k - 4u);
}

/* tsp.c interp: affine when the vertices' w are equal, perspective correct otherwise, or the provoking
 * vertex's for a flat input */
float tsp_interp(uint src, bool is_flat, bool sprite, uint k)
{
    if (is_flat) {
        return tsp_source(src, sprite, tsp_flat, k);
    }
    float a0 = tsp_source(src, sprite, tsp_v[0], k), a1 = tsp_source(src, sprite, tsp_v[1], k),
          a2 = tsp_source(src, sprite, tsp_v[2], k);

    if (tsp_affine) {
        precise float r = tsp_l[0] * a0 + tsp_l[1] * a1 + tsp_l[2] * a2;
        return r;
    }
    if (tsp_iw == 0.0) {
        return 0.0;
    }
    precise float p0 = a0 * tsp_rw[0];
    precise float p1 = a1 * tsp_rw[1];
    precise float p2 = a2 * tsp_rw[2];
    precise float r = (tsp_l[0] * p0 + tsp_l[1] * p1 + tsp_l[2] * p2) * tsp_inv_iw;
    return r;
}

uint tsp_c10(float v)
{
    precise float val = v * 255.0 + 0.5;

    return val < 0.0 ? 0u : (val > 510.0 ? 510u : uint(val));
}

uint tsp_u8(float v)
{
    precise float val = v * 255.0 + 0.5;

    return val < 0.0 ? 0u : (val > 255.0 ? 255u : uint(val));
}

/* tsp.c depth_plane: a, b and c of z = a x + b y + c through the window depths */
void tsp_depth_plane(out float o[4])
{
    float xa = vtx(tsp_v[0], 0u), ya = vtx(tsp_v[0], 1u), za = vtx(tsp_v[0], 2u);
    precise float x1 = vtx(tsp_v[1], 0u) - xa;
    precise float y1 = vtx(tsp_v[1], 1u) - ya;
    precise float z1 = vtx(tsp_v[1], 2u) - za;
    precise float x2 = vtx(tsp_v[2], 0u) - xa;
    precise float y2 = vtx(tsp_v[2], 1u) - ya;
    precise float z2 = vtx(tsp_v[2], 2u) - za;
    precise float det = x1 * y2 - x2 * y1;
    precise float an = z1 * y2 - z2 * y1;
    precise float bn = x1 * z2 - x2 * z1;

    o[0] = det != 0.0 ? usse_div(an, det) : 0.0;
    o[1] = det != 0.0 ? usse_div(bn, det) : 0.0;
    precise float c = za - o[0] * xa - o[1] * ya;
    o[2] = c;
    o[3] = 1.0;
}

/* tsp.c position: the pixel's corner in viewport pixels, the depth and 1 / w */
void tsp_position(out float o[4])
{
    precise float x = tsp_l[0] * vtx(tsp_v[0], 0u) + tsp_l[1] * vtx(tsp_v[1], 0u) + tsp_l[2] * vtx(tsp_v[2], 0u);
    precise float y = tsp_l[0] * vtx(tsp_v[0], 1u) + tsp_l[1] * vtx(tsp_v[1], 1u) + tsp_l[2] * vtx(tsp_v[2], 1u);
    precise float z = tsp_l[0] * vtx(tsp_v[0], 2u) + tsp_l[1] * vtx(tsp_v[1], 2u) + tsp_l[2] * vtx(tsp_v[2], 2u);

    o[0] = floor(usse_div(x, pc.scale));
    o[1] = floor(usse_div(y, pc.scale));
    o[2] = z;
    o[3] = tsp_iw;
}

void tsp_put(uint reg, uint value)
{
    file_store(BANK_PA, int(reg), value);
}

/* tsp.c iterate: one iterated entry into pa from reg */
void tsp_iterate(uint src, uint comps, uint fmt, bool is_flat, bool sprite, uint reg)
{
    float val[4] = float[4](0.0, 0.0, 0.0, 0.0);

    if (src == SRC_DEPTH_PLANE || src == SRC_POSITION) {
        if (src == SRC_DEPTH_PLANE) {
            tsp_depth_plane(val);
        } else {
            tsp_position(val);
        }
        for (uint k = 0u; k < comps; k++) {
            tsp_put(reg + k, floatBitsToUint(val[k]));
        }
        return;
    }
    for (uint k = 0u; k < comps; k++) {
        val[k] = tsp_interp(src, is_flat, sprite, k);
    }
    switch (fmt) {
    case ITER_U8:
        tsp_put(reg, tsp_u8(val[2]) | tsp_u8(val[1]) << 8 | tsp_u8(val[0]) << 16 |
                     (comps > 3u ? tsp_u8(val[3]) : 255u) << 24);
        return;
    case ITER_C10:
//@535
        tsp_put(reg, (comps > 2u ? tsp_c10(val[2]) : 0u) | (comps > 1u ? tsp_c10(val[1]) << 10 : 0u) |
                     tsp_c10(val[0]) << 20);
//@543
        /* x is in the low channel: this core keeps the order and its pbe swaps */
        tsp_put(reg, tsp_c10(val[0]) | (comps > 1u ? tsp_c10(val[1]) << 10 : 0u) |
                     (comps > 2u ? tsp_c10(val[2]) << 20 : 0u) | (comps > 3u ? tsp_c10(val[3]) << 30 : 0u));
//@end
        if (comps >= 4u) {
//@535
            tsp_put(reg + 1u, tsp_c10(val[3]));
//@543
            tsp_put(reg + 1u, tsp_c10(val[3]) >> 2);
//@end
        }
        return;
    case ITER_F16:
        for (uint k = 0u; k < comps; k += 2u) {
            uint lo = usse_f32_to_f16(val[k], true);
            uint hi = k + 1u < comps ? usse_f32_to_f16(val[k + 1u], true) : 0u;

            tsp_put(reg + k / 2u, lo | hi << 16);
        }
        return;
    default:
        for (uint k = 0u; k < comps; k++) {
            tsp_put(reg + k, floatBitsToUint(val[k]));
        }
        return;
    }
}

/*
 * tsp.c tsp_fill_quad's samples: the coordinate from an output set, divided by its last component when
 * projected, the gradients from the quad's neighbours (a sample apart in a 4x render, scaled to the resolved
 * pixel) and one result register. every lane of the quad runs this, helpers included
 */
//@535
void tsp_sample_entry(uint entry, uint coord_set, uint ccomps, bool projected, uint dim, uint reg)
//@543
/* format: 0 the texel's own, 2 half floats, 3 floats, in regs registers */
void tsp_sample_entry(uint entry, uint coord_set, uint ccomps, bool projected, uint dim, uint format, uint regs,
                      uint reg)
//@end
{
    bool sprite = tsp_sprite_set0 && coord_set == 0u;
    float c[4] = float[4](0.0, 0.0, 0.0, 1.0);
    uint lane = usse_lane();
    bool left = (lane & 1u) == 0u, top = (lane & 2u) == 0u;
    float grad[6];
    uint res[4], count;

    for (uint k = 0u; k < ccomps; k++) {
        c[k] = tsp_interp(coord_set, false, sprite, k);
    }
    if (projected && ccomps > 1u) {
        float q = c[ccomps - 1u];

        for (uint k = 0u; k + 1u < ccomps; k++) {
            c[k] = q != 0.0 ? usse_div(c[k], q) : 0.0;
        }
    }
    vec3 coord = vec3(c[0], c[1], c[2]);

    for (uint k = 0u; k < 3u; k++) {
        float h = quad_hf(coord[k]), v = quad_vf(coord[k]);
        float xa = left ? coord[k] : h, xb = left ? h : coord[k];
        float ya = top ? coord[k] : v, yb = top ? v : coord[k];
        precise float gx = (xb - xa) * pc.scale;
        precise float gy = (yb - ya) * pc.scale;

        grad[k] = gx;
        grad[3u + k] = gy;
    }
//@535
    tex_sample(draws[tsp_draw * DSTRIDE + DR_TEXSLOT + entry], dim, coord, 0, 0.0, grad, true, false, res, count);
    tsp_put(reg, res[0]);
//@543
    if (!tex_sample(draws[tsp_draw * DSTRIDE + DR_TEXSLOT + entry], dim, coord, 0, 0.0, grad, true, format != 0u, res,
                    count)) {
        usse_fail(USSE_ERR_SAMPLE);
        return;
    }
    if (format == 2u) {
        for (uint k = 0u; k < regs; k++) {
            tsp_put(reg + k, usse_f32_to_f16(uintBitsToFloat(res[2u * k]), true) |
                             usse_f32_to_f16(uintBitsToFloat(res[2u * k + 1u]), true) << 16);
        }
        return;
    }
    for (uint k = 0u; k < regs; k++) {
        tsp_put(reg + k, res[k]);
    }
//@end
}
