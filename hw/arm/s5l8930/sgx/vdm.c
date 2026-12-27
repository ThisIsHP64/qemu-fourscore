/*
 * vdm stage of the sgx535 software renderer: walks the control stream, runs the state programs into the
 * ta state and the vertex constants, and sets up each draw (see render-internal.h)
 */
#include <stdlib.h>
#include "pds-exec.h"
#include "render-internal.h"

#define VDM_END 0xc0000000u
#define VDM_MAX_WORDS 0x4000

uint32_t usse_task_address(const SGXRenderJob *job, uint32_t w0)
{
    return job->code_base[w0 & 0xf] + (job->core == SGX_CORE_543 ? sgx543_doutu_offset(w0) : sgx_doutu_offset(w0));
}

/* phase_va 0 for a task without a second phase */
/* programs stay allocated until the render ends, so a pointer handed out stays valid after the unlock */
static const USSEProgram *load_phases_locked(Renderer *r, uint32_t w0, uint32_t phase_va)
{
    ProgramCache *c = &r->programs;
    uint32_t va = usse_task_address(r->job, w0), base = r->job->code_base[w0 & 0xf];
    USSEProgram *prog;

    for (uint32_t i = 0; i < c->count; i++) {
        if (c->ent[i].va == va && c->ent[i].code_base == base && c->ent[i].phase_va == phase_va) {
            return c->ent[i].prog;
        }
    }
    if (c->count == c->cap) {
        uint32_t cap = c->cap ? c->cap * 2 : 32;
        void *n = realloc(c->ent, cap * sizeof(*c->ent));

        if (!n) {
            return NULL;
        }
        c->ent = n;
        c->cap = cap;
    }
    prog = malloc(sizeof(*prog));
    if (!prog || usse_program_load(prog, r->mem, r->job->core == SGX_CORE_543, base, va, phase_va) != USSE_OK) {
        free(prog);
        return NULL;
    }
    c->ent[c->count].va = va;
    c->ent[c->count].code_base = base;
    c->ent[c->count].phase_va = phase_va;
    c->ent[c->count].prog = prog;
    c->count++;
    return prog;
}

static const USSEProgram *load_phases(Renderer *r, uint32_t w0, uint32_t phase_va)
{
    const USSEProgram *prog;

    pthread_mutex_lock(&r->programs.lock);
    prog = load_phases_locked(r, w0, phase_va);
    pthread_mutex_unlock(&r->programs.lock);
    return prog;
}

const USSEProgram *load_program(Renderer *r, uint32_t w0, uint32_t w1)
{
    uint32_t phase_va = 0;

    if (r->job->core == SGX_CORE_535 && w1 & 1) {
        phase_va = r->job->code_base[w0 & 0xf] + sgx_doutu_phase_offset(w0, w1);
    }
    return load_phases(r, w0, phase_va);
}

/* a state task that emits to the ta carries a ta state block; any other task (a nop) only
 * receives constants for the vertex programs */
static bool program_emits_to_ta(const USSEProgram *prog)
{
    for (uint32_t i = 0; i < prog->count; i++) {
        uint64_t w = prog->insn[i];

        if ((w >> 59) == 0x1f && ((w >> 52) & 3) == 2 && ((w >> 56) & 7) == 3 && ((w >> 46) & 3) == 1) {
            return true;
        }
    }
    return false;
}

/* the groups of a ta state block in header bit order (STATE.md section 3; the 535 captures agree on the
 * groups they use: 0x1 0x2 0x4 0x40 0x80 0x100 0x200 0x400 0x800 0x1000 0x4000) */
static const struct { uint32_t bit; int words; } ta_groups[] = {
    { 0x1, 1 }, { 0x2, 1 }, { 0x4, 1 }, { 0x8, 1 }, { 0x10, 1 }, { 0x20, 1 }, { 0x40, 3 }, { 0x80, 2 },
    { 0x100, 6 }, { 0x200, 1 }, { 0x400, 1 }, { 0x800, 1 }, { 0x1000, 1 }, { 0x4000, 2 },
};

static bool read_ta_state(Renderer *r, uint32_t addr)
{
    uint32_t header, pos = addr + 4;
    TaState *ta = &r->ta;

    if (!sgx_mem_read32(r->mem, addr, &header) || header >> 16) {
        return false;
    }
    for (size_t i = 0; i < sizeof(ta_groups) / sizeof(ta_groups[0]); i++) {
        uint32_t w[6];

        if (!(header & ta_groups[i].bit)) {
            continue;
        }
        if (!sgx_mem_read(r->mem, pos, w, ta_groups[i].words * 4)) {
            return false;
        }
        pos += ta_groups[i].words * 4;
        switch (ta_groups[i].bit) {
        case 0x1:
        case 0x2:
        case 0x4:
            ta->isp[0][ta_groups[i].bit >> 1] = w[0];
            break;
        case 0x8:
            ta->isp[1][0] = w[0];
            break;
        case 0x10:
            ta->isp[1][1] = w[0];
            break;
        case 0x20:
            ta->isp[1][2] = w[0];
            break;
        case 0x40:
            memcpy(ta->pds, w, sizeof(ta->pds));
            break;
        case 0x80:
            memcpy(ta->region, w, sizeof(ta->region));
            break;
        case 0x100:
            for (int k = 0; k < 6; k++) {
                ta->viewport[k] = as_float(w[k]);
            }
            break;
        case 0x400:
            ta->output_select = w[0];
            break;
        case 0x800:
            ta->wclamp = as_float(w[0]);
            break;
        case 0x1000:
            ta->mte = w[0];
            break;
        case 0x4000:
            ta->tsp[0] = w[0];
            ta->tsp[1] = w[1];
            break;
        default:
            break;
        }
    }
    return true;
}

/*
 * a constants entry's task runs over the vertex sa store once its dmas land: the es2 compiler packs mediump
 * uniforms as f16 pairs and its task unpacks them in place (pck.f32.f16 pa9, pa7), while ca's tasks are nops.
 * as in the pixel secondary, pa names the sa store inside the task, so a word written through either bank wins
 */
static void run_constants_task(Renderer *r, const USSEProgram *task)
{
    USSEState st;
    USSEStatus s;

    usse_state_init(&st);
    st.env = &r->env;
    memcpy(st.sa, r->sa, sizeof(st.sa));
    memcpy(st.pa, r->sa, sizeof(st.pa));
    s = usse_run(&st, task);
    if (s != USSE_OK) {
        note_error(r, "vertex constants usse: %s (insn %u word %016llx)", usse_status_name(s), st.fault_pc,
                   (unsigned long long)st.fault_word);
        return;
    }
    for (uint32_t i = 0; i < USSE_REGS; i++) {
        r->sa[i] = st.pa[i] != r->sa[i] && st.sa[i] == r->sa[i] ? st.pa[i] : st.sa[i];
    }
}

static void handle_state_entry(Renderer *r, uint32_t word, uint32_t info)
{
    PDSResult res;
    const USSEProgram *task = NULL;
    uint32_t task_w0 = 0, task_w1 = 0;
    bool have_dma = false, have_task = false;

    if (!pds_run(r->mem, r->job->core, (word & 0x0fffffffu) << 4, vdm_state_data_words(r->job->core, info), 0, 0,
                 &res)) {
        note_error(r, "state program at %#x did not run", (word & 0x0fffffffu) << 4);
        return;
    }
    for (uint32_t i = 0; i < res.count; i++) {
        if (res.ev[i].dest == PDS_DOUTD) {
            have_dma = true;
        } else if (res.ev[i].dest == PDS_DOUTU) {
            task_w0 = res.ev[i].w[0];
            task_w1 = res.ev[i].w[1];
            have_task = true;
        }
    }
    if (!have_dma || !have_task || !(task = load_program(r, task_w0, task_w1))) {
        return;
    }
    for (uint32_t i = 0; i < res.count; i++) {
        uint32_t dma_addr = res.ev[i].w[0], dma_ctrl = res.ev[i].w[1], header;

        if (res.ev[i].dest != PDS_DOUTD) {
            continue;
        }
        /* a constants block can end in an emit of its first dwords too, so a ta state also needs a
         * header word whose high half is clear (the constants start with floats) */
        if (program_emits_to_ta(task) && sgx_mem_read32(r->mem, dma_addr, &header) && !(header >> 16)) {
            /* a ta state entry carries one block */
            if (!read_ta_state(r, dma_addr)) {
                note_error(r, "ta state block at %#x unreadable", dma_addr);
            }
            return;
        } else {
            /* constants entries may carry several blocks, each into the sa register its control word names */
            uint32_t n = (dma_ctrl & 0xff) + 1, reg = dma_ctrl >> 8 & DOUTD_REG_MASK;

            if (reg + n <= USSE_REGS) {
                sgx_mem_read(r->mem, dma_addr, &r->sa[reg], n * 4);
            }
        }
    }
    if (!program_emits_to_ta(task)) {
        run_constants_task(r, task);
    }
}

/* the draw's pixel rectangle: the frame, cut down by the region clip's tiles (pixel sized tiles of 16, or 32 on
 * the sgx543, which a 4x render scales with its frame) */
static void clip_rect(const Renderer *r, int clip[4])
{
    uint32_t r0 = r->ta.region[0], r1 = r->ta.region[1];
    int tile = (int)((r->job->core == SGX_CORE_543 ? TILE_543 : TILE) * r->scale);

    clip[0] = 0;
    clip[1] = 0;
    clip[2] = (int)r->fb->width;
    clip[3] = (int)r->fb->height;
    if (r0 >> 31) {
        int x0 = (int)(r0 >> 16 & 0x7fff) * tile, x1 = ((int)(r0 & 0x7fff) + 1) * tile;
        int y0 = (int)(r1 >> 16 & 0x7fff) * tile, y1 = ((int)(r1 & 0x7fff) + 1) * tile;

        clip[0] = x0 > clip[0] ? x0 : clip[0];
        clip[1] = y0 > clip[1] ? y0 : clip[1];
        clip[2] = x1 < clip[2] ? x1 : clip[2];
        clip[3] = y1 < clip[3] ? y1 : clip[3];
    }
}

uint32_t draw_begin(Renderer *r)
{
    DrawState *ds;
    uint32_t id;

    r->stats->draws++;
    if (r->ndraws == r->cap_draws) {
        uint32_t cap = r->cap_draws ? r->cap_draws * 2 : 64;
        DrawState *n = realloc(r->draws, cap * sizeof(*n));

        if (!n) {
            note_error(r, "out of memory for draw %u", r->ndraws);
            r->stats->skipped_draws++;
            return UINT32_MAX;
        }
        r->draws = n;
        r->cap_draws = cap;
    }
    id = r->ndraws++;
    ds = &r->draws[id];
    memset(ds, 0, sizeof(*ds));
    memcpy(ds->isp, r->ta.isp, sizeof(ds->isp));
    /* the second group counts only when both groups' ispa ask for two sided stencil */
    ds->two_sided = (ds->isp[0][0] >> 11 & 1) && (ds->isp[1][0] >> 11 & 1);
    ds->pass = ds->isp[0][0] >> 25 & 7;
    ds->cull = r->ta.mte & 3;
    ds->screen_space = r->ta.mte >> 16 & 1;
    clip_rect(r, ds->clip);
    tsp_layout(&r->ta, &ds->layout);
    if (tsp_draw_shades(ds)) {
        /* the sgx543's colour mask. the driver masks in the shader too, and every capture has all four channels */
        if (r->job->core == SGX_CORE_543 && !(ds->isp[0][0] >> 21 & 1) && (ds->isp[0][1] >> 12 & 0xf) != 0xf) {
            note_error(r, "colour mask %#x is not modelled", ds->isp[0][1] >> 12 & 0xf);
            ds->pix.failed = true;
        } else {
            tsp_resolve(r, ds);
        }
    }
    if (ds->pix.failed) {
        r->stats->skipped_draws++;
    }
    return id;
}

static void handle_draw(Renderer *r, const uint32_t w[6])
{
    uint32_t id = draw_begin(r);

    if (id == UINT32_MAX || r->draws[id].pix.failed) {
        return;
    }
    if (!vertex_assemble(r, id, w)) {
        r->stats->skipped_draws++;
        r->draws[id].pix.failed = true;
    }
}

bool vdm_walk(Renderer *r)
{
    uint32_t pos = r->job->vdm_start;

    while (pos - r->job->vdm_start < VDM_MAX_WORDS * 4) {
        uint32_t word;

        if (!sgx_mem_read32(r->mem, pos, &word)) {
            break;
        }
        if (word == VDM_END) {
            return true;
        }
        if (word >> 28 == 4 || word >> 28 == 6) {
            uint32_t info;

            if (word >> 28 == 4) {
                if (!sgx_mem_read32(r->mem, pos + 4, &info)) {
                    break;
                }
                handle_state_entry(r, word, info);
            }
            pos += 8;
        } else if (word >> 31) {
            uint32_t w[6];

            if (!sgx_mem_read(r->mem, pos, w, sizeof(w))) {
                break;
            }
            handle_draw(r, w);
            pos += 24;
        } else {
            note_error(r, "unknown vdm word %08x", word);
            break;
        }
    }
    return false;
}
