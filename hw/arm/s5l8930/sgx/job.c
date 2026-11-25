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

    if (!prog || usse_program_load(prog, mem, code_base, code_va) != USSE_OK) {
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

bool sgx_job_from_packet(const SGXMem *mem, uint32_t packet, const uint32_t code_base_regs[SGX_CODE_BASES],
                         SGXRenderJob *job)
{
    uint32_t cmd, event, rows, best = 0;
    PDSResult pds;
    uint32_t words[USSE_EMIT_LOG], pbe[USSE_EMIT_LOG];

    memset(job, 0, sizeof(*job));
    for (int i = 0; i < SGX_CODE_BASES; i++) {
        job->code_base[i] = sgx_code_base_address(code_base_regs[i]);
    }
    if (!sgx_mem_read32(mem, packet + SGX_PACKET_VDM_WORD, &job->vdm_start) || !job->vdm_start ||
        !sgx_mem_read32(mem, packet + SGX_PACKET_CMD_WORD, &cmd) || !cmd ||
        !sgx_mem_read32(mem, cmd + SGX_CMD_PIXEL_EVENT, &event) || !event ||
        !sgx_mem_read32(mem, cmd + SGX_CMD_PIXEL_ROWS, &rows) || !rows || rows > MAX_PIXEL_ROWS) {
        return false;
    }
    if (!pds_scan_douts(mem, event, rows * 4, PDS_DOUTU, &pds)) {
        return false;
    }
    /* the task with the most emitted words is the end of tile program, as in the python tools */
    for (uint32_t i = 0; i < pds.count; i++) {
        uint32_t n;

        uint32_t base = job->code_base[pds.ev[i].w[0] & 0xf];

        n = end_of_tile_words(mem, base, base + (pds.ev[i].w[0] >> 4 & 0x1fff), words);
        if (n > best) {
            best = n;
            memcpy(pbe, words, n * sizeof(pbe[0]));
        }
    }
    if (best < SGX_PBE_WORDS) {
        return false;
    }
    memcpy(job->pbe, pbe, sizeof(job->pbe));
    return job->pbe[3] != 0 && sgx_job_width(job) > 0 && sgx_job_height(job) > 0;
}
