#include <stdlib.h>
#include <string.h>
#include "job.h"
#include "pbe.h"
#include "pds-exec.h"
#include "usse-exec.h"

/* the bound on pixel event rows keeps a corrupt command block from reading far past the program */
#define MAX_PIXEL_ROWS 16

/* runs one end of tile candidate and returns how many pbe words it emitted (0 on any failure) */
static uint32_t end_of_tile_words(const SGXMem *mem, SGXCore core, uint32_t code_base, uint32_t code_va,
                                  uint32_t words[USSE_EMIT_LOG])
{
    USSEProgram *prog = malloc(sizeof(*prog));
    USSEState st;
    uint32_t n = 0;

    if (!prog || usse_program_load(prog, mem, core == SGX_CORE_543, code_base, code_va, 0) != USSE_OK) {
        free(prog);
        return 0;
    }
    usse_state_init(&st);
    if (usse_run(&st, prog) == USSE_OK) {
        n = st.emit_word_count;
        memcpy(words, st.emit_words, n * sizeof(words[0]));
    }
    free(prog);
    return n;
}

/* the most words any end of tile program of a pixel event emits, as in the python tools. 0 when none is found */
static uint32_t pixel_event_words(const SGXMem *mem, SGXCore core, const uint32_t code_base[SGX_CODE_BASES],
                                  uint32_t event, uint32_t rows, uint32_t best_words[USSE_EMIT_LOG])
{
    PDSResult pds;
    uint32_t words[USSE_EMIT_LOG], best = 0;

    if (!event || !rows || rows > MAX_PIXEL_ROWS || !pds_scan_douts(mem, core, event, rows * 4, PDS_DOUTU, &pds)) {
        return 0;
    }
    for (uint32_t i = 0; i < pds.count; i++) {
        uint32_t w0 = pds.ev[i].w[0], base = code_base[w0 & 0xf];
        uint32_t code = base + (core == SGX_CORE_543 ? sgx543_doutu_offset(w0) : sgx_doutu_offset(w0));
        uint32_t n = end_of_tile_words(mem, core, base, code, words);

        /* the sgx543's second task emits as many words, all of them 0 */
        if (n > best && (core == SGX_CORE_535 || words[0])) {
            best = n;
            memcpy(best_words, words, n * sizeof(words[0]));
        }
    }
    return best;
}

bool sgx_job_pixel_event(const SGXMem *mem, const uint32_t code_base[SGX_CODE_BASES], uint32_t event,
                         uint32_t rows, uint32_t pbe[4])
{
    uint32_t words[USSE_EMIT_LOG];

    if (pixel_event_words(mem, SGX_CORE_535, code_base, event, rows, words) < SGX_PBE_WORDS) {
        return false;
    }
    memcpy(pbe, words, SGX_PBE_WORDS * sizeof(pbe[0]));
    return pbe[3] != 0;
}

/*
 * the sgx543's six words, from its driver's _SetupPBESidebandWords and a captured swap buffer: 0 b16 always, b20 red
 * and blue swap places (the fragment has red in byte 0), b24 four half floats, b26 blocked, b27 twiddled, b28-31 the format, 1 the address
 * and rotation, 2 half the pitch minus one, 4 and 5 the 535's words 0 and 1
 */
const char *sgx543_convert_pbe(const uint32_t words[SGX543_PBE_WORDS], uint32_t pbe[4])
{
    uint32_t w0 = words[0], half_pitch = words[2];

    /* b25 dithers a store to 16 bits, which the back end does not. b17-19, b21-23: formats never captured */
    if (w0 & 0x00ee0000u || words[3] || half_pitch > 0x3ff) {
        return "end of tile state in a form that is not modelled";
    }
    pbe[0] = words[4];
    pbe[1] = words[5];
    pbe[2] = (w0 & 0xfc000000u) | half_pitch << 16 | 1u << 15 | SGX_PBE_FRAME_RGBA |
             (w0 >> 20 & 1 ? SGX_PBE_MEMORY_BGRA : 0) | (w0 >> 24 & 1 ? SGX_PBE_HALVES : 0);
    pbe[3] = words[1];
    return pbe[3] & ~3u ? NULL : "end of tile state without a target";
}

/* the details block's depth and stencil words as the 535's, whose buffers have the same layout */
static bool sgx543_read_zls(const SGXMem *mem, uint32_t details, SGXZls *z)
{
    uint32_t base, ctl, depth, stencil, bg;

    if (!sgx_mem_read32(mem, details + SGX543_DETAILS_BASE, &base) ||
        !sgx_mem_read32(mem, details + SGX543_DETAILS_ZLS_CTL, &ctl) ||
        !sgx_mem_read32(mem, details + SGX543_DETAILS_ZLS_DEPTH, &depth) ||
        !sgx_mem_read32(mem, details + SGX543_DETAILS_ZLS_STENCIL, &stencil) ||
        !sgx_mem_read32(mem, details + SGX543_DETAILS_BG_DEPTH, &bg)) {
        return false;
    }
    memcpy(&z->bg_depth, &bg, sizeof(bg));
    if (!(z->bg_depth >= 0.0f && z->bg_depth <= 1.0f)) {
        z->bg_depth = 1.0f;
    }
    if (ctl && base) {
        z->ctl = SGX_ZLS_ON | (ctl & SGX543_ZLS_DEPTH_LOAD ? SGX_ZLS_DEPTH_LOAD : 0) |
                 (ctl & SGX543_ZLS_STENCIL_LOAD ? SGX_ZLS_STENCIL_LOAD : 0) |
                 (ctl & SGX543_ZLS_STENCIL_STORE ? SGX_ZLS_STENCIL_STORE : 0);
        z->depth_dropped = !(ctl & SGX543_ZLS_DEPTH_STORE);
        z->depth = base + (depth & ~3u);
        z->stencil = stencil & 1 ? base + (stencil & ~3u) : 0;
    }
    return true;
}

bool sgx543_job_from_packet(const SGXMem *mem, uint32_t packet, const uint32_t code_base_regs[SGX_CODE_BASES],
                            SGXRenderJob *job, const char **why)
{
    uint32_t details, event, rows, samples, words[USSE_EMIT_LOG];

    memset(job, 0, sizeof(*job));
    job->core = SGX_CORE_543;
    job->kind = SGX_JOB_RENDER;
    for (int i = 0; i < SGX_CODE_BASES; i++) {
        job->code_base[i] = sgx543_code_base_address(code_base_regs[i]);
    }
    *why = "no vdm stream or end of tile state";
    if (!sgx_mem_read32(mem, packet + SGX543_PACKET_VDM_WORD, &job->vdm_start) || !job->vdm_start ||
        !sgx_mem_read32(mem, packet + SGX543_PACKET_DETAILS_WORD, &details) || !details ||
        !sgx_mem_read32(mem, details + SGX543_DETAILS_PIXEL_EVENT, &event) ||
        !sgx_mem_read32(mem, details + SGX543_DETAILS_PIXEL_ROWS, &rows) ||
        !sgx_mem_read32(mem, details + SGX543_DETAILS_SAMPLES, &samples) ||
        !sgx543_read_zls(mem, details, &job->zls) ||
        pixel_event_words(mem, SGX_CORE_543, job->code_base, event, rows, words) < SGX543_PBE_WORDS) {
        return false;
    }
    if (samples && samples != 2) {
        *why = "a multisampling mode that is not modelled";
        return false;
    }
    job->scale = samples ? 2 : 1;
    *why = sgx543_convert_pbe(words, job->pbe);
    return !*why;
}

bool sgx_job_from_packet(const SGXMem *mem, uint32_t packet, const uint32_t code_base_regs[SGX_CODE_BASES],
                         SGXRenderJob *job)
{
    uint32_t cmd, event, rows;

    memset(job, 0, sizeof(*job));
    job->kind = SGX_JOB_RENDER;
    job->scale = 1;
    for (int i = 0; i < SGX_CODE_BASES; i++) {
        job->code_base[i] = sgx_code_base_address(code_base_regs[i]);
    }
    if (!sgx_mem_read32(mem, packet + SGX_PACKET_VDM_WORD, &job->vdm_start) || !job->vdm_start ||
        !sgx_mem_read32(mem, packet + SGX_PACKET_CMD_WORD, &cmd) || !cmd ||
        !sgx_mem_read32(mem, cmd + SGX_CMD_PIXEL_EVENT, &event) ||
        !sgx_mem_read32(mem, cmd + SGX_CMD_PIXEL_ROWS, &rows) ||
        !sgx_job_pixel_event(mem, job->code_base, event, rows, job->pbe)) {
        return false;
    }
    sgx_job_read_cmd(mem, cmd, job);
    return sgx_job_width(job) > 0 && sgx_job_height(job) > 0;
}

/* the words of a transfer packet that both cores have in common, and its pixel event */
static bool read_transfer(const SGXMem *mem, uint32_t packet, uint32_t tile, SGXRenderJob *job, uint32_t *event,
                          uint32_t *rows)
{
    uint32_t bg, depth, stream, base, last;

    job->kind = SGX_JOB_TRANSFER;
    job->scale = 1;
    job->zls.bg_depth = 1.0f;
    if (!sgx_mem_read32(mem, packet + SGX_XFER_BG, &bg) || !sgx_mem_read32(mem, packet + SGX_XFER_BG_DEPTH, &depth) ||
        !sgx_mem_read32(mem, packet + SGX_XFER_STREAM, &stream) || !sgx_mem_read32(mem, packet + SGX_XFER_BASE, &base) ||
        !sgx_mem_read32(mem, packet + SGX_XFER_PIXEL_EVENT, event) ||
        !sgx_mem_read32(mem, packet + SGX_XFER_PIXEL_ROWS, rows) ||
        !sgx_mem_read32(mem, packet + SGX_XFER_LAST_TILE, &last)) {
        return false;
    }
    base &= 0xfff00000u;
    job->xfer_bg = bg >> 25 & 1 ? base + ((bg & 0x01ffffffu) << 4) : 0;
    job->xfer_stream = stream ? base + stream : 0;
    memcpy(&job->xfer_depth, &depth, sizeof(depth));
    if (!(job->xfer_depth >= 0.0f && job->xfer_depth <= 1.0f)) {
        job->xfer_depth = 1.0f;
    }
    job->frame_w = ((last >> 16 & 0xfff) + 1) * tile;
    job->frame_h = ((last & 0xfff) + 1) * tile;
    return true;
}

/* the tile grid covers the pbe's clip rounded up to tiles, or twice it when the pbe downscales */
static bool finish_transfer(SGXRenderJob *job)
{
    if (job->frame_w < sgx_job_width(job) || job->frame_h < sgx_job_height(job)) {
        return false;
    }
    if (sgx_job_downscale(job) == 1) {
        job->frame_w = job->frame_h = 0;
    }
    return job->xfer_bg || job->xfer_stream;
}

bool sgx_job_from_transfer(const SGXMem *mem, uint32_t packet, const uint32_t code_base_regs[SGX_CODE_BASES],
                           SGXRenderJob *job)
{
    uint32_t event, rows;

    memset(job, 0, sizeof(*job));
    for (int i = 0; i < SGX_CODE_BASES; i++) {
        job->code_base[i] = sgx_code_base_address(code_base_regs[i]);
    }
    return read_transfer(mem, packet, 16, job, &event, &rows) &&
           sgx_job_pixel_event(mem, job->code_base, event, rows, job->pbe) && finish_transfer(job);
}

/*
 * the frame of an sgx543 transfer: the background's corners are in its pixels, so a resolve's reach twice the target.
 * the tile grid alone does not tell, as its 32 pixel steps make a small copy look like one and hide an odd size
 */
static void sgx543_transfer_frame(const SGXMem *mem, SGXRenderJob *job)
{
    uint32_t w = sgx_job_width(job), h = sgx_job_height(job), left_top, right, bottom;

    if (!job->xfer_bg || !sgx_mem_read32(mem, job->xfer_bg + SGX_XFER_BG_CORNERS, &left_top) ||
        !sgx_mem_read32(mem, job->xfer_bg + SGX_XFER_BG_CORNERS + 8, &right) ||
        !sgx_mem_read32(mem, job->xfer_bg + SGX_XFER_BG_CORNERS + 16, &bottom)) {
        return;
    }
    if ((right >> 16) >= (left_top >> 16) + 16 * 2 * w && (bottom & 0xffff) >= (left_top & 0xffff) + 16 * 2 * h) {
        job->frame_w = 2 * w;
        job->frame_h = 2 * h;
    } else {
        job->frame_w = w;
        job->frame_h = h;
    }
}

bool sgx543_job_from_transfer(const SGXMem *mem, uint32_t packet, const uint32_t code_base_regs[SGX_CODE_BASES],
                              SGXRenderJob *job, const char **why)
{
    uint32_t event, rows, words[USSE_EMIT_LOG];

    memset(job, 0, sizeof(*job));
    job->core = SGX_CORE_543;
    for (int i = 0; i < SGX_CODE_BASES; i++) {
        job->code_base[i] = sgx543_code_base_address(code_base_regs[i]);
    }
    *why = "transfer without end of tile state";
    if (!read_transfer(mem, packet, 32, job, &event, &rows) ||
        pixel_event_words(mem, SGX_CORE_543, job->code_base, event, rows, words) < SGX543_PBE_WORDS) {
        return false;
    }
    *why = sgx543_convert_pbe(words, job->pbe);
    if (*why) {
        return false;
    }
    if (job->frame_w >= sgx_job_width(job) && job->frame_h >= sgx_job_height(job)) {
        sgx543_transfer_frame(mem, job);
    }
    if (!finish_transfer(job)) {
        *why = "transfer without anything to draw, or with a frame smaller than its target";
        return false;
    }
    return true;
}
