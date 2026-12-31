/*
 * usse control flow, local memory, derivatives, texture samples and the run loop for the gpu interpreter: a
 * port of usse-flow.c.
 *
 * with USSE_QUAD_MODE a pixel runs as one lane of a 2x2 quad of consecutive subgroup invocations (bit 0 of
 * the quad lane is x, bit 1 is y, as the c lanes 0 top left to 3 bottom right). the quad steps in lock
 * step like usse_run_quad: each iteration the lowest pc of the quad's running lanes goes next, so every
 * lane of the quad reaches the same instruction word and the quad shuffles of derivatives and samples run
 * in quad uniform control flow. without it every invocation is a lone instance (derivatives 0, samples at
 * level 0).
 *
 * the includer provides, before this file: usse_fetch(index) for the program's words, the program header
 * globals below, and usse_texture_sample() for smp
 */

const uint STEP_LIMIT = 65536u;
const uint USSE_NONE = 0xffffffffu;

uint usse_prog_count;      /* instructions in the program window */
uint usse_prog_entry;      /* index of the first instruction */
uint usse_prog_phase1;     /* index of the doutu's second phase, USSE_NONE for none */
uint usse_prog_code_base;  /* the task's USE code base (origin of ba and phas.i targets) */
uint usse_prog_base_va;    /* device address of instruction 0 */

uint usse_pc;
bool usse_done;
uint usse_link;
uint usse_next_phase;
bool usse_has_next_phase;
uint usse_emits;
uint usse_last_emit_target;
uint usse_emit_word_count;
bool usse_helper;          /* runs only for its neighbours' derivatives: never stores to memory */

#ifndef USSE_SCRATCH_N
#define USSE_SCRATCH_N 0
#endif
#if USSE_SCRATCH_N > 0
uint usse_scratch_addr[USSE_SCRATCH_N];
uint usse_scratch_val[USSE_SCRATCH_N];
#endif
uint usse_scratch_count;

#ifdef USSE_QUAD_MODE
uint usse_lane()
{
    return gl_SubgroupInvocationID & 3u;
}

uint quad_h(uint v) { return subgroupQuadSwapHorizontal(v); }
uint quad_v(uint v) { return subgroupQuadSwapVertical(v); }
uint quad_d(uint v) { return subgroupQuadSwapDiagonal(v); }
float quad_hf(float v) { return subgroupQuadSwapHorizontal(v); }
float quad_vf(float v) { return subgroupQuadSwapVertical(v); }
bool quad_any(bool b)
{
    uint v = b ? 1u : 0u;

    return (v | quad_h(v) | quad_v(v) | quad_d(v)) != 0u;
}
#endif

bool usse_insn_is_end(uvec2 w)
{
    uint op = hi_bits(w, 27, 31);

//@543
    /* the vector classes, most of which use bit h18 for an operand */
    if (op <= 0x07u) {
        /* a conditional move extends a bank with it */
        return (op == 0x03u || op == 0x06u || (op == 0x07u && hi_bits(w, 14, 15) == 0u)) && h1(w, 18);
    }
//@end
    switch (op) {
    case 0x07u: case 0x09u: case 0x0fu: case 0x1bu: case 0x1cu: case 0x1du: case 0x1eu:
        return false;
    case 0x08u:
        return h1(w, 18);
    case 0x1fu: {
        uint group = hi_bits(w, 20, 22);

        if (group == 0u) {
            return hi_bits(w, 6, 8) == 5u && h1(w, 18);
        }
        if (group == 1u) {
            return false;
        }
        if ((group & 3u) == 2u) {
            uint sub = hi_bits(w, 24, 26);

            return (sub == 3u || sub == 4u) && h1(w, 18);
        }
        if ((group & 3u) == 3u) {
            return h1(w, 18);
        }
        return group == 4u && hi_bits(w, 24, 26) == 2u && h1(w, 19);
    }
    default:
        return h1(w, 18);
    }
}

uint absolute_target(uvec2 w)
{
    return usse_prog_code_base + lo_bits(w, 0, 17) * 8u;
}

uint target_index(uint addr)
{
    if (addr < usse_prog_base_va || (addr - usse_prog_base_va) / 8u >= usse_prog_count) {
        return usse_prog_count;
    }
    return (addr - usse_prog_base_va) / 8u;
}

bool alpha_test(uint func, uint a, uint ref)
{
    switch (func & 7u) {
    case 0u: return false;
    case 1u: return a < ref;
    case 2u: return a == ref;
    case 3u: return a <= ref;
    case 4u: return a > ref;
    case 5u: return a != ref;
    case 6u: return a >= ref;
    default: return true;
    }
}

/* hw 1f: the special class; next is the index of the instruction to run after this one */
void usse_exec_special(uvec2 w, inout uint next)
{
    uint group = hi_bits(w, 20, 22), op = hi_bits(w, 24, 26);

    if (group == 0u) {
        uint flow = hi_bits(w, 6, 8);

        if (flow == 5u || (flow == 0u && h1(w, 19))) {
            return;
        }
//@543
        if (flow <= 1u && lo_bits(w, 20, 21) != 0u) {
            usse_fail(USSE_ERR_UNSUPPORTED);  /* branches on any or all lanes of the quad */
            return;
        }
//@end
        if (!usse_pred3(op)) {
            return;
        }
        switch (flow) {
        case 0u:
        case 1u: {
            uint target = flow == 0u ? target_index(absolute_target(w))
                                     : usse_pc + uint(sign_extend_bits(lo_bits(w, 0, 17), 18));

            if (h1(w, 9)) {
                usse_link = usse_pc + 1u;
            }
            next = target;
            return;
        }
        case 2u:
            next = usse_link;
            return;
        case 3u: {
            uint v;

            if (!usse_read(usse_decode_src(w, 1, true), 0, v)) {
                usse_fail(USSE_ERR_REGISTER);
                return;
            }
            usse_link = v;
            return;
        }
        case 4u:
            if (!usse_write(usse_decode_dst(w, false), 0, usse_link)) {
                usse_fail(USSE_ERR_REGISTER);
            }
            return;
        default:
            usse_fail(USSE_ERR_UNSUPPORTED);
            return;
        }
    }
    if (group == 1u) {
        if (h1(w, 19) && op <= 3u) {
            usse_fail(USSE_ERR_UNSUPPORTED);
            return;
        }
        switch (op) {
        case 2u: {
            for (int i = 0; i < 4; i++) {
                uint value = lo_bits(w, 24 - 8 * i, 31 - 8 * i);

                usse_moe_swizzle[i] = h1(w, 3 - i);
                if (usse_moe_swizzle[i]) {
                    usse_moe_swz[i] = value;
                } else {
                    usse_moe_inc[i] = sign_extend_bits(value, 8);
                }
            }
            return;
        }
        case 3u:
        case 4u: {
            uint v[4] = uint[4](hi_bits(w, 4, 15), lo_bits(w, 24, 31) | hi_bits(w, 0, 3) << 8, lo_bits(w, 12, 23),
                                lo_bits(w, 0, 11));

            for (int i = 0; i < 4; i++) {
                if (op == 3u) {
                    usse_moe_base[i] = v[i];
                } else {
                    usse_moe_base[i] += uint(sign_extend_bits(v[i], 12));
                }
            }
            return;
        }
        case 5u:
            usse_fc_efo_f16 = l1(w, 0);
            usse_fc_c10 = l1(w, 8);
            return;
        default:
            usse_fail(USSE_ERR_UNSUPPORTED);
            return;
        }
    }
    if ((group & 3u) == 2u) {
        switch (op) {
        case 0u: case 1u: case 2u: case 5u:
            return;
        case 3u:
            usse_emits++;
            usse_last_emit_target = hi_bits(w, 14, 15);
//@535
            if (usse_last_emit_target == 0u && usse_emit_word_count + 2u <= 16u) {
                uint v0, v1;

                if (!usse_read(usse_decode_src0(w, 19), 0, v0) || !usse_read(usse_decode_src(w, 1, true), 0, v1)) {
                    usse_fail(USSE_ERR_REGISTER);
                    return;
                }
                usse_emit_word_count += 2u;
            }
//@543
            if (usse_last_emit_target == 0u && usse_emit_word_count + 6u <= 16u) {
                usse2_emit(w);
                usse_emit_word_count += 6u;
            }
//@end
            return;
        case 4u: {
            Operand dst = usse_decode_dst(w, true);
            uint imm = lo_bits(w, 0, 20) | hi_bits(w, 4, 8) << 21 | hi_bits(w, 12, 17) << 26;

            if (!usse_pred3(hi_bits(w, 9, 11))) {
                return;
            }
            if (dst.bank == BANK_BAD) {
                usse_fail(USSE_ERR_UNSUPPORTED);
                return;
            }
            if (!usse_write(dst, 0, imm)) {
                usse_fail(USSE_ERR_REGISTER);
            }
            return;
        }
        default:
            usse_fail(USSE_ERR_UNSUPPORTED);
            return;
        }
    }
//@535
    if ((group & 3u) == 3u) {
        switch (op) {
        case 0u:
            return;
        case 1u: {
            Operand dst = usse_decode_dst(w, false), src = usse_decode_src0(w, 19);
            uint colour, alpha_word;
            bool pass_;

            if (!usse_read(src, 0, colour) || !usse_read(usse_decode_src(w, 2, true), 0, alpha_word)) {
                usse_fail(USSE_ERR_REGISTER);
                return;
            }
            pass_ = usse_pred2(hi_bits(w, 9, 10)) && alpha_test(alpha_word >> 13, colour >> 24, alpha_word >> 24);
            if (!usse_write(dst, 0, colour)) {
                usse_fail(USSE_ERR_REGISTER);
                return;
            }
            if (h1(w, 6)) {
                usse_p[hi_bits(w, 7, 8)] = pass_;
            }
            if (!pass_) {
                usse_killed = true;
            }
            return;
        }
        case 3u:
            if (!usse_pred2(hi_bits(w, 9, 10))) {
                usse_killed = true;
            }
            return;
        default:
            usse_fail(USSE_ERR_UNSUPPORTED);
            return;
        }
    }
//@543
    if ((group & 3u) == 3u) {
        /* kill */
        if (op == 1u && hi_bits(w, 11, 19) == 0u && hi_bits(w, 2, 8) == 0u && lo_bits(w, 28, 31) == 0xfu) {
            usse_killed = usse_pred2(hi_bits(w, 9, 10));
            return;
        }
        /* gl's discard, atst8 with the alpha test word in src1 */
        if (op == 1u && hi_bits(w, 3, 8) == 4u && hi_bits(w, 11, 17) == 0u && !h1(w, 19)) {
            uint colour, alpha_word;

            if (!usse_read(usse_decode_src0(w, -1), 0, colour) ||
                !usse_read(usse_decode_src(w, 1, false), 0, alpha_word) ||
                !usse_write(usse_decode_dst(w, false), 0, colour)) {
                usse_fail(USSE_ERR_REGISTER);
                return;
            }
            if (!usse_pred2(hi_bits(w, 9, 10)) || !alpha_test(alpha_word >> 13, colour >> 24, alpha_word >> 24)) {
                usse_killed = true;
            }
            return;
        }
        usse_fail(USSE_ERR_UNSUPPORTED);
        return;
    }
//@end
    if (group == 4u && op == 2u) {
        if (h1(w, 18) && lo_bits(w, 0, 17) != 0u) {
            usse_next_phase = target_index(absolute_target(w));
            usse_has_next_phase = true;
        }
        return;
    }
    usse_fail(USSE_ERR_UNSUPPORTED);
}

uint ldst_unit(uint size)
{
    return size == 1u ? 2u : (size == 2u ? 1u : 4u);
}

/* local memory (am 1) only: the gpu has no view of guest memory, so global loads and stores are left to
 * the cpu (the host never sends a program with them, and a stray one reports unsupported) */
bool mem_load(uint am, uint addr, uint unit, out uint res)
{
    uint dword = 0u, shift = (addr & 3u) * 8u;

    res = 0u;
    if (am != 1u) {
        usse_fail(USSE_ERR_UNSUPPORTED);
        return true;
    }
#if USSE_SCRATCH_N > 0
    for (uint i = 0u; i < usse_scratch_count; i++) {
        if (usse_scratch_addr[i] == (addr & ~3u)) {
            dword = usse_scratch_val[i];
        }
    }
#else
    usse_fail(USSE_ERR_VARIANT);
#endif
    res = unit == 4u ? dword : (dword >> shift) & (unit == 2u ? 0xffffu : 0xffu);
    return true;
}

bool mem_store(uint am, uint addr, uint unit, uint value)
{
    uint shift = (addr & 3u) * 8u, mask = unit == 4u ? 0xffffffffu : (unit == 2u ? 0xffffu : 0xffu) << shift;

    if (am != 1u) {
        usse_fail(USSE_ERR_UNSUPPORTED);
        return true;
    }
#if USSE_SCRATCH_N > 0
    for (uint i = 0u; i < usse_scratch_count; i++) {
        if (usse_scratch_addr[i] == (addr & ~3u)) {
            usse_scratch_val[i] = (usse_scratch_val[i] & ~mask) | (value << shift & mask);
            return true;
        }
    }
    if (usse_scratch_count >= USSE_SCRATCH_N) {
        return false;
    }
    usse_scratch_addr[usse_scratch_count] = addr & ~3u;
    usse_scratch_val[usse_scratch_count] = value << shift & mask;
    usse_scratch_count++;
#else
    usse_fail(USSE_ERR_VARIANT);
#endif
    return true;
}

Operand ldst_base(uvec2 w)
{
    uint b = hi_bits(w, 2, 2) | hi_bits(w, 18, 18) << 1;

    return usse_reg(b == 0u ? BANK_R : (b == 1u ? BANK_PA : (b == 2u ? BANK_O : BANK_SA)), lo_bits(w, 14, 20));
}

/* hw 1d ld */
void usse_exec_ld(uvec2 w)
{
    Operand dst = usse_reg(h1(w, 7) ? BANK_PA : BANK_R, lo_bits(w, 21, 27));
    Operand off = usse_decode_src(w, 1, true);
    uint am = hi_bits(w, 10, 11), unit = ldst_unit(hi_bits(w, 4, 5)), count = hi_bits(w, 12, 15) + 1u, base, o;

    if (h1(w, 22)) {
        usse_fail(USSE_ERR_UNSUPPORTED);
        return;
    }
    if (!usse_pred3(hi_bits(w, 24, 26))) {
        return;
    }
    if (hi_bits(w, 4, 5) == 3u || off.bank == BANK_BAD) {
        usse_fail(USSE_ERR_UNSUPPORTED);
        return;
    }
    if (!usse_read(ldst_base(w), 0, base) || !usse_read(off, 0, o)) {
        usse_fail(USSE_ERR_REGISTER);
        return;
    }
    if (h1(w, 8)) {
        o++;
    }
    bool go = true;

    for (uint n = 0u; n < count; n++) {
        uint v;

        if (go) {
            if (!mem_load(am, base + unit * (o + n + 1u), unit, v)) {
                usse_fail(USSE_ERR_FETCH);
                go = false;
            } else if (!usse_write(dst, int(n), v)) {
                usse_fail(USSE_ERR_REGISTER);
                go = false;
            }
        }
    }
}

/* hw 1e st */
void usse_exec_st(uvec2 w)
{
    Operand off = usse_decode_src(w, 1, true), data = usse_decode_src(w, 2, true);
    uint am = hi_bits(w, 10, 11), unit = ldst_unit(hi_bits(w, 4, 5)), count = hi_bits(w, 12, 15) + 1u, base, o;

    if (!usse_pred3(hi_bits(w, 24, 26))) {
        return;
    }
    if (hi_bits(w, 4, 5) == 3u || off.bank == BANK_BAD || data.bank == BANK_BAD) {
        usse_fail(USSE_ERR_UNSUPPORTED);
        return;
    }
    if (!usse_read(ldst_base(w), 0, base) || !usse_read(off, 0, o)) {
        usse_fail(USSE_ERR_REGISTER);
        return;
    }
    if (h1(w, 8)) {
        o++;
    }
    bool go = true;

    for (uint n = 0u; n < count; n++) {
        uint v;

        if (go) {
            if (!usse_read(data, int(n), v)) {
                usse_fail(USSE_ERR_REGISTER);
                go = false;
            } else if (!mem_store(am, base + unit * (o + n + 1u), unit, v)) {
                usse_fail(USSE_ERR_FETCH);
                go = false;
            }
        }
    }
}

//@535
/*
 * hw 4: fdsx / fdsy. the derivative is the right (lower) lane's value minus the left (upper) one's; every
 * lane of the quad reads its own register and the shuffles hand the pair over, whether or not the lane
 * itself runs this instruction (runs_here), as the c version reads the other lanes' states
 */
void usse_exec_deriv(uvec2 w, bool runs_here)
{
    bool fmt = h1(w, 22), dy = h1(w, 9);
    Operand dst = usse_decode_dst(w, true), src = usse_decode_src(w, 1, true);
    Repeat rep = usse_float_repeat(w);
    float res[4] = float[4](0.0, 0.0, 0.0, 0.0);
    bool runs = runs_here && usse_pred3(hi_bits(w, 24, 26));

    if (fmt) {
        src = usse_format_f16(src);
    }
    if (dst.bank == BANK_BAD || src.bank == BANK_BAD || rep.count > 4u) {
        if (runs_here) {
            usse_fail(USSE_ERR_UNSUPPORTED);
        }
        return;
    }
    for (uint n = 0u; n < 4u; n++) {
        if (n < rep.count && (rep.mask >> n & 1u) != 0u) {
            float v;
            int off = usse_repeat_offset(rep, 2, n);
            bool ok = usse_read_float(src, off, v);

            v = h1(w, 6) ? abs(v) : v;
#ifdef USSE_QUAD_MODE
            {
                uint lane = usse_lane();
                float other = dy ? quad_vf(v) : quad_hf(v);
                uint okn = dy ? quad_v(ok ? 1u : 0u) : quad_h(ok ? 1u : 0u);
                bool first = dy ? (lane & 2u) == 0u : (lane & 1u) == 0u;
                float va = first ? v : other, vb = first ? other : v;
                precise float d = vb - va;

                if (runs && (!ok || okn == 0u)) {
                    usse_fail(USSE_ERR_REGISTER);
                }
                res[n] = h1(w, 5) ? -d : d;
            }
#else
            res[n] = 0.0;
#endif
        }
    }
    if (!runs || usse_status != USSE_OK) {
        return;
    }
    bool go = true;

    for (uint n = 0u; n < rep.count; n++) {
        if (go && (rep.mask >> n & 1u) != 0u &&
            !usse_write(dst, usse_repeat_offset(rep, 0, n), write_f32(res[n]))) {
            usse_fail(USSE_ERR_REGISTER);
            go = false;
        }
    }
}

bool smp_coord(uvec2 w, uint ncomp, out vec3 res)
{
    uint b = hi_bits(w, 2, 2) | hi_bits(w, 18, 18) << 1;
    Operand op = usse_reg(b == 0u ? BANK_R : (b == 1u ? BANK_PA : (b == 2u ? BANK_O : BANK_SA)), lo_bits(w, 14, 20));

    bool ok = true;

    res = vec3(0.0);
    for (uint i = 0u; i < ncomp; i++) {
        uint v;

        if (!ok) {
            v = 0u;
        } else if (h1(w, 3)) {
            ok = usse_read(op, int(i / 2u), v);
            res[i] = usse_f16_to_f32(v >> (16u * (i & 1u)) & 0xffffu);
        } else if (h1(w, 4)) {
            ok = usse_read(op, 0, v);
            float c = usse_c10_unit(sign_extend_bits(v >> (10u * i) & 0x3ffu, 10));
            res[i] = c;
        } else {
            ok = usse_read(op, int(i), v);
            res[i] = read_f32(v);
        }
    }
    return ok;
}

/* hw 1c: smp. with no lod source the level comes from the quad's coordinates */
void usse_exec_smp(uvec2 w, bool runs_here)
{
    uint dim = hi_bits(w, 10, 11) + 1u, lod_mode = hi_bits(w, 8, 9), ret = hi_bits(w, 14, 15);
    uint ncomp = dim > 3u ? 3u : dim;
    Operand dst = usse_reg(h1(w, 7) ? BANK_PA : BANK_R, lo_bits(w, 21, 27));
    Operand state = usse_decode_src(w, 1, true), lod = usse_decode_src(w, 2, true);
    vec3 coord;
    bool have;

    if (dim > 3u || ret == 2u || state.bank == BANK_BAD || (lod_mode != 0u && lod.bank == BANK_BAD)) {
        if (runs_here) {
            usse_fail(USSE_ERR_UNSUPPORTED);
        }
        return;
    }
    /* lanes outside the running group still give their coordinates, a failed read only from the group errs */
    have = smp_coord(w, ncomp, coord);
    if (runs_here && !have) {
        usse_fail(USSE_ERR_REGISTER);
        return;
    }
    float grad[6] = float[6](0.0, 0.0, 0.0, 0.0, 0.0, 0.0);
    bool has_grad = false;
#ifdef USSE_QUAD_MODE
    {
        uint lane = usse_lane();
        uint hv = quad_h(have ? 1u : 0u), vv = quad_v(have ? 1u : 0u);
        vec3 ch = vec3(quad_hf(coord.x), quad_hf(coord.y), quad_hf(coord.z));
        vec3 cv = vec3(quad_vf(coord.x), quad_vf(coord.y), quad_vf(coord.z));
        bool left = (lane & 1u) == 0u, top = (lane & 2u) == 0u;

        if (lod_mode == 0u && have && hv != 0u && vv != 0u) {
            /* one subtraction of the right (lower) value minus the left (upper) one, as the c version: two
             * mirrored subtractions behind a select may come out as one negated, which turns +0 into -0 */
            for (uint c = 0u; c < ncomp; c++) {
                float x0 = left ? coord[c] : ch[c], x1 = left ? ch[c] : coord[c];
                float y0 = top ? coord[c] : cv[c], y1 = top ? cv[c] : coord[c];
                precise float gx = x1 - x0;
                precise float gy = y1 - y0;

                grad[c] = gx;
                grad[3u + c] = gy;
            }
            has_grad = true;
        }
    }
#endif
    if (!runs_here || !usse_pred3(hi_bits(w, 24, 26))) {
        return;
    }
    uint words[4];
    float lodv = 0.0;

    bool go = true;

    for (int i = 0; i < 4; i++) {
        words[i] = 0u;
        if (go && !usse_read(state, i, words[i])) {
            go = false;
        }
    }
    if (!go) {
        usse_fail(USSE_ERR_REGISTER);
        return;
    }
    if (lod_mode == 1u || lod_mode == 2u) {
        if (!usse_read_float(lod, 0, lodv)) {
            usse_fail(USSE_ERR_REGISTER);
            return;
        }
    } else if (lod_mode == 3u) {
        float g[6];

        for (uint i = 0u; i < 6u; i++) {
            g[i] = 0.0;
        }
        for (uint i = 0u; i < 2u * ncomp; i++) {
            if (go && !usse_read_float(lod, int(i), g[i])) {
                go = false;
            }
        }
        if (!go) {
            usse_fail(USSE_ERR_REGISTER);
            return;
        }
        for (uint c = 0u; c < ncomp; c++) {
            grad[c] = g[2u * c];
            grad[3u + c] = g[2u * c + 1u];
        }
        has_grad = true;
    }
    uint res[4];
    uint count;

    if (!usse_texture_sample(words, dim, coord, int(lod_mode), lodv, grad, has_grad, ret == 1u, res, count)) {
        usse_fail(USSE_ERR_SAMPLE);
        return;
    }
    /* a constant bound: count is only known at run time, and a loop the compiler cannot unroll would index
     * the register files and move them to scratch memory */
    for (uint i = 0u; i < 4u; i++) {
        if (go && i < count && !usse_write(dst, int(i), res[i])) {
            usse_fail(USSE_ERR_REGISTER);
            go = false;
        }
    }
}

//@543
/*
 * the derivative forms of hw 01 and 02: the right (lower) lane's value minus the left (upper) one's. every lane of
 * the quad reads its own register and the shuffles hand the pair over, whether or not the lane itself runs this
 * instruction (runs_here), as the c version reads the other lanes' states
 */
void usse_exec_deriv(uvec2 w, bool runs_here)
{
    uint mask = hi_bits(w, 7, 10);
    VecOp dst, s1, s2;
    float v[4], res[4] = float[4](0.0, 0.0, 0.0, 0.0);
    bool run;

    usse2_decode_nmad(w, dst, s1, s2);
    if (!usse2_pred_vec(hi_bits(w, 24, 26), run)) {
        if (runs_here) {
            usse_fail(USSE_ERR_UNSUPPORTED);
        }
        return;
    }
    run = run && runs_here;
#ifdef USSE_QUAD_MODE
    {
        bool dy = lo_bits(w, 12, 14) == 4u, ok = usse2_read(s1, 0, mask, v);
        uint okn = dy ? quad_v(ok ? 1u : 0u) : quad_h(ok ? 1u : 0u);
        bool first = (usse_lane() & (dy ? 2u : 1u)) == 0u;

        for (int i = 0; i < 4; i++) {
            float other = dy ? quad_vf(v[i]) : quad_hf(v[i]);
            float va = first ? v[i] : other, vb = first ? other : v[i];
            precise float d = vb - va;

            res[i] = d;
        }
        if (run && (!ok || okn == 0u)) {
            usse_fail(USSE_ERR_REGISTER);
            return;
        }
    }
#endif
    if (run && !usse2_write(dst, 0, mask, res)) {
        usse_fail(USSE_ERR_REGISTER);
    }
}

/* hw 1c: smp. the result is the texel's own format, or one float per channel. with no lod source the level comes
 * from the quad's coordinates */
void usse_exec_smp(uvec2 w, bool runs_here)
{
    const uint formats[4] = uint[4](VF_F32, VF_F16, VF_C10, VF_O8);
    uint dim = hi_bits(w, 10, 11) + 1u, lod_mode = hi_bits(w, 8, 9), conv = hi_bits(w, 14, 15);
    uint cfmt = hi_bits(w, 3, 4), ncomp = min(dim, 3u), cmask = (1u << ncomp) - 1u;
    VecOp src = usse2_src0(lo_bits(w, 14, 20), hi_bits(w, 2, 2), h1(w, 18), true, 8u, formats[cfmt]);
    VecOp state = usse2_src12(lo_bits(w, 7, 13), lo_bits(w, 30, 31), h1(w, 17), true, 8u, VF_F32);
    VecOp lod = usse2_src12(lo_bits(w, 0, 6), lo_bits(w, 28, 29), h1(w, 16), true, 8u, formats[cfmt]);
    VecOp dst = usse2_dst(lo_bits(w, 21, 27), h1(w, 7) ? 2u : 0u, false, false, 7u, conv == 2u ? VF_F16 : VF_F32);
    float coord[4], grad[6] = float[6](0.0, 0.0, 0.0, 0.0, 0.0, 0.0), lodv = 0.0;
    bool have, has_grad = false, go = true;
    uint words[4], res[4], count;

    /* gather and level queries (h5-6), and the conversion nothing is known to use */
    if (dim > 3u || conv == 1u || cfmt == 3u || hi_bits(w, 5, 6) != 0u || state.bank > BANK_SA || state.gpi) {
        if (runs_here) {
            usse_fail(USSE_ERR_UNSUPPORTED);
        }
        return;
    }
    /* lanes outside the running group still give their coordinates, a failed read only from the group errs */
    have = usse2_read(src, 0, cmask, coord);
#ifdef USSE_QUAD_MODE
    if (lod_mode == 0u) {
        uint lane = usse_lane();
        uint hv = quad_h(have ? 1u : 0u), vv = quad_v(have ? 1u : 0u);
        bool left = (lane & 1u) == 0u, top = (lane & 2u) == 0u;

        has_grad = have && hv != 0u && vv != 0u;
        /* one subtraction of the right (lower) value minus the left (upper) one, so equal ones give +0 */
        for (uint c = 0u; c < 3u; c++) {
            float ch = quad_hf(coord[c]), cv = quad_vf(coord[c]);
            float x0 = left ? coord[c] : ch, x1 = left ? ch : coord[c];
            float y0 = top ? coord[c] : cv, y1 = top ? cv : coord[c];
            precise float gx = x1 - x0;
            precise float gy = y1 - y0;

            grad[c] = has_grad ? gx : 0.0;
            grad[3u + c] = has_grad ? gy : 0.0;
        }
    }
#endif
    if (runs_here && !have) {
        usse_fail(USSE_ERR_REGISTER);
        return;
    }
    if (!runs_here || !usse_pred3(hi_bits(w, 24, 26))) {
        return;
    }
    for (uint i = 0u; i < 4u; i++) {
        words[i] = 0u;
        if (go && !usse2_read_bits(state, 0, i, words[i])) {
            go = false;
        }
    }
    if (!go) {
        usse_fail(USSE_ERR_REGISTER);
        return;
    }
    if (lod_mode == 1u || lod_mode == 2u) {
        float v[4];

        if (!usse2_read(lod, 0, 1u, v)) {
            usse_fail(USSE_ERR_REGISTER);
            return;
        }
        lodv = v[0];
    } else if (lod_mode == 3u) {
        float g[4];

        if (ncomp != 2u) {
            usse_fail(USSE_ERR_UNSUPPORTED);
            return;
        }
        if (!usse2_read(lod, 0, 0xfu, g)) {
            usse_fail(USSE_ERR_REGISTER);
            return;
        }
        grad = float[6](g[0], g[1], 0.0, g[2], g[3], 0.0);
        has_grad = true;
    }
    if (!usse_texture_sample(words, dim, vec3(coord[0], coord[1], coord[2]), int(lod_mode), lodv, grad, has_grad,
                             conv != 0u, res, count)) {
        usse_fail(USSE_ERR_SAMPLE);
        return;
    }
    /* a constant bound: count is only known at run time, see the note on loops in usse-core.glsl */
    for (uint i = 0u; i < 4u; i++) {
        if (go && i < count) {
            go = conv != 0u ? usse2_write_chan(dst, 0, i, uintBitsToFloat(res[i]))
                            : usse2_write_bits(dst, 0, i, res[i]);
            if (!go) {
                usse_fail(USSE_ERR_REGISTER);
            }
        }
    }
}

//@end
/* one instruction of one instance, except the quad aware classes */
void usse_exec_one(uvec2 w, inout uint next)
{
    uint op = hi_bits(w, 27, 31);

//@535
    switch (op) {
    case 0x00u: case 0x02u: case 0x03u: usse_exec_float(w, op); break;
    case 0x01u: usse_exec_scalar(w); break;
    case 0x05u: usse_exec_move(w); break;
    case 0x06u: usse_exec_fmad16(w); break;
    case 0x07u: usse_exec_efo(w); break;
    case 0x08u: usse_exec_pck(w); break;
    case 0x09u: usse_exec_test(w, false); break;
    case 0x0fu: usse_exec_test(w, true); break;
    case 0x0au: case 0x0bu: case 0x0cu: case 0x0du: case 0x0eu: usse_exec_bitwise(w, op); break;
    case 0x10u: usse_exec_sop2(w); break;
    case 0x11u: usse_exec_sop3(w); break;
    case 0x12u: usse_exec_sopwm(w); break;
    case 0x13u: case 0x19u: usse_exec_ima8(w); break;
    case 0x14u: usse_exec_ima16(w); break;
    case 0x15u: usse_exec_imae(w); break;
    case 0x18u: usse_exec_dot(w); break;
    case 0x1au: usse_exec_ima32(w); break;
    case 0x1bu: usse_exec_fdual(w); break;
    case 0x1du: usse_exec_ld(w); break;
    case 0x1eu: usse_exec_st(w); break;
    case 0x1fu: usse_exec_special(w, next); break;
//@543
    switch (op) {
    case 0x00u: usse2_exec_vmad2(w); break;
    case 0x01u: case 0x02u: usse2_exec_vnmad(w); break;
    case 0x03u: usse2_exec_vmad(w); break;
    case 0x04u: case 0x05u: usse2_exec_vdual(w); break;
    case 0x06u: usse2_exec_vcomp(w); break;
    case 0x07u: usse2_exec_vmov(w); break;
    case 0x08u: usse2_exec_vpck(w); break;
    case 0x09u: usse2_exec_vtst(w, false); break;
    case 0x0fu: usse2_exec_vtst(w, true); break;
    case 0x0au: case 0x0bu: case 0x0cu: case 0x0du: usse_exec_bitwise(w, op); break;
    case 0x10u: usse_exec_sop2(w); break;
    case 0x11u: usse_exec_sop3(w); break;
    case 0x12u: usse_exec_sopwm(w); break;
    case 0x13u: usse_exec_ima8(w); break;
    case 0x14u: usse_exec_ima16(w); break;
    case 0x15u: usse_exec_imae(w); break;
    case 0x18u: usse_exec_dot(w); break;
    case 0x19u: usse_exec_ima8(w); break;
    case 0x1au: usse_exec_ima32(w); break;
    case 0x1du: usse_exec_ld(w); break;
    case 0x1eu: usse_exec_st(w); break;
    case 0x1fu: usse_exec_special(w, next); break;
//@end
    default: usse_fail(USSE_ERR_UNSUPPORTED); break;
    }
}

void usse_advance(uvec2 w, uint next)
{
    if (usse_killed) {
        usse_done = true;
        return;
    }
    if (next != USSE_NONE) {
        usse_pc = next;
        return;
    }
    if (usse_insn_is_end(w)) {
        if (usse_has_next_phase) {
            usse_pc = usse_next_phase;
            usse_has_next_phase = false;
            return;
        }
        usse_done = true;
        return;
    }
    usse_pc++;
}

/* a task starts at its entry with the second phase its doutu named, if any, queued */
void usse_run_begin()
{
    usse_pc = usse_prog_entry;
    usse_done = false;
    usse_link = 0u;
    usse_has_next_phase = usse_prog_phase1 != USSE_NONE;
    usse_next_phase = usse_has_next_phase ? usse_prog_phase1 : 0u;
    usse_emits = 0u;
    usse_last_emit_target = 0u;
    usse_emit_word_count = 0u;
    usse_scratch_count = 0u;
}

/*
 * the instruction the quad runs next: the lowest pc of its running lanes. stop says the quad is finished,
 * because every lane is done or an error in any lane ended it (the c quad runner returns at the first
 * failing lane)
 */
uint usse_next_pc(out bool stop)
{
    uint mine = usse_done || usse_status != USSE_OK ? USSE_NONE : usse_pc;
#ifdef USSE_QUAD_MODE
    uint qpc = min(min(mine, quad_h(mine)), min(quad_v(mine), quad_d(mine)));
    bool failed = quad_any(usse_status != USSE_OK);
#else
    uint qpc = mine;
    bool failed = usse_status != USSE_OK;
#endif

    stop = qpc == USSE_NONE || failed;
    return qpc;
}

#ifndef USSE_NO_INTERPRETER
/* runs the program from its entry, reading its words through usse_fetch; usse_status says how it ended */
void usse_run()
{
    uint steps = 0u;

    usse_run_begin();
    for (;;) {
        bool stop, runs_here;
        uint qpc = usse_next_pc(stop);
        uvec2 w;
        uint op;

        if (stop) {
            return;
        }
        runs_here = !usse_done && usse_pc == qpc;
        if (qpc >= usse_prog_count) {
            if (runs_here) {
                usse_fail(USSE_ERR_FETCH);
            }
            return;
        }
        if (++steps > STEP_LIMIT) {
            if (runs_here) {
                usse_fail(USSE_ERR_LIMIT);
            }
            return;
        }
        w = usse_fetch(qpc);
        op = hi_bits(w, 27, 31);
//@535
        if (op == 0x04u || op == 0x1cu) {
            if (op == 0x04u) {
//@543
        if (usse2_is_deriv(w) || op == 0x1cu) {
            if (op != 0x1cu) {
//@end
                usse_exec_deriv(w, runs_here);
            } else {
                usse_exec_smp(w, runs_here);
            }
            if (runs_here && usse_status == USSE_OK) {
                usse_advance(w, USSE_NONE);
            }
            continue;
        }
        if (runs_here) {
            uint next = USSE_NONE;

            usse_exec_one(w, next);
            if (usse_status == USSE_OK) {
                usse_advance(w, next);
            }
        }
    }
}
#endif
