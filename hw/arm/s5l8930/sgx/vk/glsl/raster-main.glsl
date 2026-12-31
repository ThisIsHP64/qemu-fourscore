/*
 * gpu pixel stage, part 3 of 3: isp.c isp_raster_setup for every primitive binned to the tile, in order. the
 * host defines RASTER_SHADE 1 with the draw's tsp_fill() and usse_run_program() before this part, or 0 for a
 * draw that never runs its program (visibility objects, depth only without a discard)
 */

const uint PASS_DISCARD = 2u, PASS_VIEWPORT = 3u, PASS_PUNCH = 4u, PASS_DEPTH_ONLY = 5u;

bool isp_compare(uint func, float a, float b)
{
    switch (func) {
    case 0u: return false;
    case 1u: return a < b;
    case 2u: return a == b;
    case 3u: return a <= b;
    case 4u: return a > b;
    case 5u: return a != b;
    case 6u: return a >= b;
    default: return true;
    }
}

/* isp.c stencil_op on an 8 bit stencil value */
uint stencil_op(uint s, uint op, uint ref, uint write_mask)
{
    uint v = s;

    switch (op) {
    case 1u: v = 0u; break;
    case 2u: v = ref; break;
    case 3u: v = v < 255u ? v + 1u : 255u; break;
    case 4u: v = v > 0u ? v - 1u : 0u; break;
    case 5u: v = ~v; break;
    case 6u: v = v + 1u; break;
    case 7u: v = v - 1u; break;
    default: return s;
    }
    return ((s & ~write_mask) | (v & write_mask)) & 0xffu;
}

/* isp.c colour_mask: the bytes ispb lets through */
uint colour_mask(uint ispa, uint ispb)
{
//@535
    uint m = ispb >> 4 & 0xfu;
//@543
    uint m = ispb >> 12 & 0xfu;
//@end

    if (m == 0u && (ispa >> 21 & 1u) == 0u) {
        m = 0xfu;
    }
    return ((m & 2u) != 0u ? 0xffu : 0u) | ((m & 4u) != 0u ? 0xff00u : 0u) | ((m & 8u) != 0u ? 0xff0000u : 0u) |
           ((m & 1u) != 0u ? 0xff000000u : 0u);
}

void main()
{
    uint t = pc.tiles + 3u * (gl_WorkGroupID.y * gl_NumWorkGroups.x + gl_WorkGroupID.x);
    uint txy = bins[t], list = bins[t + 1u], count = bins[t + 2u];
    uint inv = gl_SubgroupID * gl_SubgroupSize + gl_SubgroupInvocationID;
    uint q = inv >> 2, lane = inv & 3u;
    int x = int((txy & 0xffffu) * TILE + (q & 7u) * 2u + (lane & 1u));
    int y = int((txy >> 16) * TILE + (q >> 3) * 2u + (lane >> 1));
    bool in_frame = uint(x) < pc.width && uint(y) < pc.height;
    uint pix = in_frame ? uint(y) * pc.width + uint(x) : 0u;
    uint base = pc.draw * DSTRIDE, dflags = draws[base + DR_FLAGS], pass = dflags & 7u;
    bool can_kill = pass == PASS_DISCARD || pass == PASS_PUNCH || pass == PASS_DEPTH_ONLY;
    /* the pixel centre in 1/256 pixel */
    int64_t px = int64_t(x) * 256l + 128l, py = int64_t(y) * 256l + 128l;
    uint written = 0u;
    int qx = x & ~1, qy = y & ~1;

    for (uint k = 0u; k < count; k++) {
        uint pi = bins[list + k];

        if (qx + 2 <= prims[pi].x0 || qx >= prims[pi].x1 || qy + 2 <= prims[pi].y0 || qy >= prims[pi].y1) {
            continue;
        }
        uint flags = prims[pi].flags, group = flags >> 3 & 1u;
        uint ispa = draws[base + DR_ISP + 3u * group], ispb = draws[base + DR_ISP + 3u * group + 1u];
        uint ispc = draws[base + DR_ISP + 3u * group + 2u];
        bool inside = x >= prims[pi].x0 && x < prims[pi].x1 && y >= prims[pi].y0 && y < prims[pi].y1;
        int64_t e[3];
        float l[3];

        for (int i = 0; i < 3; i++) {
            e[i] = int64_t(prims[pi].ea[i]) * px + int64_t(prims[pi].eb[i]) * py + prims[pi].ec[i];
            if (e[i] < 0l || (e[i] == 0l && (flags >> i & 1u) == 0u)) {
                inside = false;
            }
        }
        /* a quad with no covered pixel writes nothing */
        if (!quad_any(inside && in_frame)) {
            continue;
        }
        /* every lane's weights, outside the primitive too: helper lanes feed their quad's gradients */
        for (int i = 0; i < 3; i++) {
            precise float b = i64_to_f32(e[i]) * prims[pi].inv_area;

            l[i] = b;
        }
        if (pass == PASS_VIEWPORT) {
            /* ispc b25-27: 1 sets the visible bit under the object, 0 resets it */
            if (inside && in_frame) {
                ispbuf[pix] = (ispbuf[pix] & 0xffu) | ((ispc >> 25 & 7u) == 1u ? 0x100u : 0u);
            }
            continue;
        }

        bool stencil_on = (ispa >> 8 & 1u) != 0u, depth_write = (ispa >> 20 & 1u) == 0u;
        uint depth_func = ispa >> 22 & 7u, ref = ispa & 0xffu;
        uint s_wmask = ispc & 0xffu, s_cmask = ispc >> 8 & 0xffu, s_func = ispc >> 25 & 7u;
        bool colour = pass != PASS_DEPTH_ONLY && (ispa >> 21 & 1u) == 0u;
        bool shade = colour || can_kill;
        bool live = false;
        float z = 0.0;

        if (inside && in_frame && (ispbuf[pix] & 0x100u) != 0u) {
            uint v0 = prims[pi].v0, v1 = prims[pi].v1, v2 = prims[pi].v2;
            float z0 = verts[v0 * pc.vstride + 2u], z1 = verts[v1 * pc.vstride + 2u], z2 = verts[v2 * pc.vstride + 2u];
            precise float zflat = z0 + prims[pi].bias;
            precise float zz = l[0] * z0 + l[1] * z1 + l[2] * z2 + prims[pi].bias;
            uint word = ispbuf[pix], s = word & 0xffu;

            zz = (flags >> 7 & 1u) != 0u ? zflat : zz;
            z = zz < 0.0 ? 0.0 : (zz > 1.0 ? 1.0 : zz);
            if (stencil_on && !isp_compare(s_func, float(ref & s_cmask), float(s & s_cmask))) {
                ispbuf[pix] = (word & ~0xffu) | stencil_op(s, ispc >> 22 & 7u, ref, s_wmask);
            } else if (!isp_compare(depth_func, z, uintBitsToFloat(depth[pix]))) {
                if (stencil_on) {
                    ispbuf[pix] = (word & ~0xffu) | stencil_op(s, ispc >> 19 & 7u, ref, s_wmask);
                }
            } else {
                live = true;
            }
        }
        if (!quad_any(live)) {
            continue;
        }
        bool killed = false;
        uint o0 = 0u;

        if (shade) {
#if RASTER_SHADE
            usse_state_init();
            usse_helper = !live;
            usse_facing = flags >> 4 & 1u;
            if ((dflags & 8u) != 0u) {
                for (uint i = 0u; i < uint(USSE_FILE); i++) {
                    file_store(BANK_SA, int(i), draws[base + DR_SA + i]);
                }
            }
            if (in_frame) {
                file_store(BANK_O, 0, frame[pix]);
            }
            tsp_v[0] = prims[pi].v0;
            tsp_v[1] = prims[pi].v1;
            tsp_v[2] = prims[pi].v2;
            tsp_flat = prims[pi].provoking;
            tsp_draw = pc.draw;
            tsp_sprite_set0 = (flags >> 6 & 1u) != 0u && (dflags & 16u) != 0u;
            tsp_begin(pi, l);
            tsp_fill();
            usse_run_program();
            if (quad_any(usse_status != USSE_OK)) {
                /* the host draws the whole render again on the cpu, which reports the error itself */
                if (usse_status != USSE_OK) {
                    atomicOr(bins[2u * pc.draw], 1u << usse_status);
                }
                return;
            }
            killed = usse_killed;
            o0 = file_load(BANK_O, 0);
#else
            /* a draw that needs its program never comes here without one */
            atomicOr(bins[2u * pc.draw], 1u << 31);
            return;
#endif
        }
        if (live && !(shade && can_kill && killed)) {
            uint word = ispbuf[pix];

            if (stencil_on) {
                ispbuf[pix] = (word & ~0xffu) | stencil_op(word & 0xffu, ispc >> 16 & 7u, ref, s_wmask);
            }
            if (depth_write) {
                depth[pix] = floatBitsToUint(z);
            }
            if (colour) {
                uint wmask = colour_mask(ispa, ispb);

                frame[pix] = (frame[pix] & ~wmask) | (o0 & wmask);
                written++;
            }
        }
    }
    written = subgroupAdd(written);
    if (subgroupElect() && written != 0u) {
        atomicAdd(bins[2u * pc.draw + 1u], written);
    }
}
