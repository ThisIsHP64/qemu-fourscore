#include <stdlib.h>
#include <string.h>
#include "job.h"
#include "pds-exec.h"
#include "usse-exec.h"

/* the bound on pixel event rows keeps a corrupt command block from reading far past the program */
#define MAX_PIXEL_ROWS 16

/* runs one end of tile candidate and returns how many pbe words it emitted (0 on any failure) */
static uint32_t end_of_tile_words(const SGXMem *mem, uint32_t code_base, uint32_t code_va,
                                  uint32_t words[USSE_EMIT_LOG])
{
    USSEProgram *prog = malloc(sizeof(*prog));
    USSEState st;
    uint32_t n = 0;

    if (!prog || usse_program_load(prog, mem, code_base, code_va, 0) != USSE_OK) {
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

bool sgx_job_pixel_event(const SGXMem *mem, const uint32_t code_base[SGX_CODE_BASES], uint32_t event,
                         uint32_t rows, uint32_t pbe[4])
{
    PDSResult pds;
    uint32_t words[USSE_EMIT_LOG], best_words[USSE_EMIT_LOG], best = 0;

    if (!event || !rows || rows > MAX_PIXEL_ROWS || !pds_scan_douts(mem, event, rows * 4, PDS_DOUTU, &pds)) {
        return false;
    }
    /* the task with the most emitted words is the end of tile program, as in the python tools */
    for (uint32_t i = 0; i < pds.count; i++) {
        uint32_t base = code_base[pds.ev[i].w[0] & 0xf];
        uint32_t n = end_of_tile_words(mem, base, base + sgx_doutu_offset(pds.ev[i].w[0]), words);

        if (n > best) {
            best = n;
            memcpy(best_words, words, n * sizeof(words[0]));
        }
    }
    if (best < SGX_PBE_WORDS) {
        return false;
    }
    memcpy(pbe, best_words, SGX_PBE_WORDS * sizeof(pbe[0]));
    return pbe[3] != 0;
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

bool sgx_job_from_transfer(const SGXMem *mem, uint32_t packet, const uint32_t code_base_regs[SGX_CODE_BASES],
                           SGXRenderJob *job)
{
    uint32_t bg, depth, stream, base, event, rows, last;

    memset(job, 0, sizeof(*job));
    job->kind = SGX_JOB_TRANSFER;
    job->scale = 1;
    job->zls.bg_depth = 1.0f;
    for (int i = 0; i < SGX_CODE_BASES; i++) {
        job->code_base[i] = sgx_code_base_address(code_base_regs[i]);
    }
    if (!sgx_mem_read32(mem, packet + SGX_XFER_BG, &bg) || !sgx_mem_read32(mem, packet + SGX_XFER_BG_DEPTH, &depth) ||
        !sgx_mem_read32(mem, packet + SGX_XFER_STREAM, &stream) || !sgx_mem_read32(mem, packet + SGX_XFER_BASE, &base) ||
        !sgx_mem_read32(mem, packet + SGX_XFER_PIXEL_EVENT, &event) ||
        !sgx_mem_read32(mem, packet + SGX_XFER_PIXEL_ROWS, &rows) ||
        !sgx_mem_read32(mem, packet + SGX_XFER_LAST_TILE, &last) ||
        !sgx_job_pixel_event(mem, job->code_base, event, rows, job->pbe)) {
        return false;
    }
    base &= 0xfff00000u;
    job->xfer_bg = bg >> 25 & 1 ? base + ((bg & 0x01ffffffu) << 4) : 0;
    job->xfer_stream = stream ? base + stream : 0;
    memcpy(&job->xfer_depth, &depth, sizeof(depth));
    if (!(job->xfer_depth >= 0.0f && job->xfer_depth <= 1.0f)) {
        job->xfer_depth = 1.0f;
    }
    job->frame_w = ((last >> 16 & 0xfff) + 1) * 16;
    job->frame_h = ((last & 0xfff) + 1) * 16;
    /* the tile grid covers the pbe's clip rounded up to tiles, or twice it when the pbe downscales */
    if (job->frame_w < sgx_job_width(job) || job->frame_h < sgx_job_height(job)) {
        return false;
    }
    if (sgx_job_downscale(job) == 1) {
        job->frame_w = job->frame_h = 0;
    }
    return job->xfer_bg || job->xfer_stream;
}
