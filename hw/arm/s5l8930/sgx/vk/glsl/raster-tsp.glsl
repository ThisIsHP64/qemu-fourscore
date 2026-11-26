/*
 * gpu pixel stage, part 2 of 3: the tsp's iterated and sampled inputs of a pixel program (tsp.c
 * tsp_fill_quad). the host generates tsp_fill() from these calls with the draw's entries as constants, so
 * every pa register the iterators write has a constant number
 */

const uint SRC_COLOUR0 = 0xau;
const uint SRC_POSITION = 0xdu;
const uint SRC_DEPTH_PLANE = 0xeu;
const uint ITER_F32 = 0u, ITER_F16 = 1u, ITER_C10 = 2u, ITER_U8 = 3u;

/* the primitive this lane shades: its vertices (wound as setup left them), the flat one, its draw and the
 * lane's perspective weights */
uint tsp_v[3];
uint tsp_flat;
uint tsp_draw;
bool tsp_sprite_set0;
double tsp_l[3];

double vtx(uint v, uint k)
{
    return double(verts[v * VSTRIDE + k]);
}

/* tsp.c source: component k of an output set at vertex v */
double tsp_source(uint src, bool sprite, uint v, uint k)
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
        return k == 3u ? 1.0LF : 0.0LF;
    }
    return vtx(v, V_VAR + off + k - 4u);
}

/* tsp.c interp: perspective correct at the lane's weights, or the provoking vertex's for a flat input */
double tsp_interp(uint src, bool is_flat, bool sprite, uint k)
{
    if (is_flat) {
        return tsp_source(src, sprite, tsp_flat, k);
    }
    double w0 = vtx(tsp_v[0], 3u), w1 = vtx(tsp_v[1], 3u), w2 = vtx(tsp_v[2], 3u);
    precise double iw = tsp_l[0] / w0 + tsp_l[1] / w1 + tsp_l[2] / w2;

    if (iw == 0.0LF) {
        return 0.0LF;
    }
    precise double sum = tsp_l[0] * tsp_source(src, sprite, tsp_v[0], k) / w0 +
                         tsp_l[1] * tsp_source(src, sprite, tsp_v[1], k) / w1 +
                         tsp_l[2] * tsp_source(src, sprite, tsp_v[2], k) / w2;
    precise double r = sum / iw;
    return r;
}

uint tsp_c10(double v)
{
    precise double val = v * 255.0LF + 0.5LF;

    return val < 0.0LF ? 0u : (val > 510.0LF ? 510u : uint(val));
}

uint tsp_u8(double v)
{
    precise double val = v * 255.0LF + 0.5LF;

    return val < 0.0LF ? 0u : (val > 255.0LF ? 255u : uint(val));
}

/* tsp.c depth_plane: a, b and c of z = a x + b y + c through the window depths */
void tsp_depth_plane(out double o[4])
{
    double xa = vtx(tsp_v[0], 0u), ya = vtx(tsp_v[0], 1u), za = vtx(tsp_v[0], 2u);
    precise double x1 = vtx(tsp_v[1], 0u) - xa;
    precise double y1 = vtx(tsp_v[1], 1u) - ya;
    precise double z1 = vtx(tsp_v[1], 2u) - za;
    precise double x2 = vtx(tsp_v[2], 0u) - xa;
    precise double y2 = vtx(tsp_v[2], 1u) - ya;
    precise double z2 = vtx(tsp_v[2], 2u) - za;
    precise double det = x1 * y2 - x2 * y1;
    precise double a = (z1 * y2 - z2 * y1) / det;
    precise double b = (x1 * z2 - x2 * z1) / det;

    o[0] = det != 0.0LF ? a : 0.0LF;
    o[1] = det != 0.0LF ? b : 0.0LF;
    precise double c = za - o[0] * xa - o[1] * ya;
    o[2] = c;
    o[3] = 1.0LF;
}

/* tsp.c position: the pixel's corner in viewport pixels, the depth and 1 / w */
void tsp_position(out double o[4])
{
    double s = double(pc.scale);
    precise double x = tsp_l[0] * vtx(tsp_v[0], 0u) + tsp_l[1] * vtx(tsp_v[1], 0u) + tsp_l[2] * vtx(tsp_v[2], 0u);
    precise double y = tsp_l[0] * vtx(tsp_v[0], 1u) + tsp_l[1] * vtx(tsp_v[1], 1u) + tsp_l[2] * vtx(tsp_v[2], 1u);
    precise double z = tsp_l[0] * vtx(tsp_v[0], 2u) + tsp_l[1] * vtx(tsp_v[1], 2u) + tsp_l[2] * vtx(tsp_v[2], 2u);
    precise double iw = tsp_l[0] / vtx(tsp_v[0], 3u) + tsp_l[1] / vtx(tsp_v[1], 3u) + tsp_l[2] / vtx(tsp_v[2], 3u);
    precise double xs = x / s;
    precise double ys = y / s;

    o[0] = floor(xs);
    o[1] = floor(ys);
    o[2] = z;
    o[3] = iw;
}

void tsp_put(uint reg, uint value)
{
    file_store(BANK_PA, int(reg), value);
}

/* tsp.c iterate: one iterated entry into pa from reg */
void tsp_iterate(uint src, uint comps, uint fmt, bool is_flat, bool sprite, uint reg)
{
    double val[4] = double[4](0.0LF, 0.0LF, 0.0LF, 0.0LF);

    if (src == SRC_DEPTH_PLANE || src == SRC_POSITION) {
        if (src == SRC_DEPTH_PLANE) {
            tsp_depth_plane(val);
        } else {
            tsp_position(val);
        }
        for (uint k = 0u; k < comps; k++) {
            tsp_put(reg + k, floatBitsToUint(float(val[k])));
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
        tsp_put(reg, (comps > 2u ? tsp_c10(val[2]) : 0u) | (comps > 1u ? tsp_c10(val[1]) << 10 : 0u) |
                     tsp_c10(val[0]) << 20);
        if (comps >= 4u) {
            tsp_put(reg + 1u, tsp_c10(val[3]));
        }
        return;
    case ITER_F16:
        for (uint k = 0u; k < comps; k += 2u) {
            uint lo = usse_f32_to_f16(float(val[k]), true);
            uint hi = k + 1u < comps ? usse_f32_to_f16(float(val[k + 1u]), true) : 0u;

            tsp_put(reg + k / 2u, lo | hi << 16);
        }
        return;
    default:
        for (uint k = 0u; k < comps; k++) {
            tsp_put(reg + k, floatBitsToUint(float(val[k])));
        }
        return;
    }
}

/*
 * tsp.c tsp_fill_quad's samples: the coordinate from an output set, divided by its last component when
 * projected, the gradients from the quad's neighbours (a sample apart in a 4x render, scaled to the resolved
 * pixel) and one result register. every lane of the quad runs this, helpers included
 */
void tsp_sample_entry(uint entry, uint coord_set, uint ccomps, bool projected, uint dim, uint reg)
{
    bool sprite = tsp_sprite_set0 && coord_set == 0u;
    double c[4] = double[4](0.0LF, 0.0LF, 0.0LF, 1.0LF);
    uint lane = usse_lane();
    bool left = (lane & 1u) == 0u, top = (lane & 2u) == 0u;
    float grad[6];
    uint res[4], count;

    for (uint k = 0u; k < ccomps; k++) {
        c[k] = tsp_interp(coord_set, false, sprite, k);
    }
    if (projected && ccomps > 1u) {
        double q = c[ccomps - 1u];

        for (uint k = 0u; k + 1u < ccomps; k++) {
            precise double v = c[k] / q;

            c[k] = q != 0.0LF ? v : 0.0LF;
        }
    }
    vec3 coord = vec3(float(c[0]), float(c[1]), float(c[2]));

    for (uint k = 0u; k < 3u; k++) {
        float h = quad_hf(coord[k]), v = quad_vf(coord[k]);
        float xa = left ? coord[k] : h, xb = left ? h : coord[k];
        float ya = top ? coord[k] : v, yb = top ? v : coord[k];
        precise float gx = (xb - xa) * pc.scale;
        precise float gy = (yb - ya) * pc.scale;

        grad[k] = gx;
        grad[3u + k] = gy;
    }
    tex_sample(draws[tsp_draw * DSTRIDE + DR_TEXSLOT + entry], dim, coord, 0, 0.0, grad, true, false, res, count);
    tsp_put(reg, res[0]);
}
