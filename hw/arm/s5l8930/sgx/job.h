/*
 * derives a renderer job from a render packet of the sgx535 host interface: the vdm stream, the usse
 * code bases and the end of tile state (frame size and target surface) the pixel event program
 * hands to the pixel back end. mirrors export_job in tools/fourscore_tools/sgxdraw.py.
 */
#ifndef HW_ARM_S5L8930_SGX_JOB_H
#define HW_ARM_S5L8930_SGX_JOB_H

#include "render.h"

/* packet words that lead to the render's programs */
#define SGX_PACKET_CMD_WORD 0x4c
#define SGX_PACKET_VDM_WORD 0x25c
/* 3d command block words: the pixel event pds program and its data size in rows of four dwords */
#define SGX_CMD_PIXEL_EVENT 0x54
#define SGX_CMD_PIXEL_ROWS 0x58
/* a pixel event must yield this many words (pbe words 0 to 3) */
#define SGX_PBE_WORDS 4

/* the sgx543's packet and its render details block (packet word 0x50) */
#define SGX543_PACKET_DETAILS_WORD 0x50
#define SGX543_PACKET_VDM_WORD 0xd4
#define SGX543_DETAILS_BASE 0x14           /* the heap the depth and stencil offsets count from */
#define SGX543_DETAILS_SAMPLES 0x20        /* 2 at 4x multisampling, else 0 */
#define SGX543_DETAILS_ZLS_CTL 0x6c        /* 0 without a depth buffer */
#define SGX543_DETAILS_ZLS_DEPTH 0x70
#define SGX543_DETAILS_ZLS_STENCIL 0x78    /* b0 set when there is one */
#define SGX543_DETAILS_BG_DEPTH 0x80
#define SGX543_DETAILS_PIXEL_EVENT 0x9c
#define SGX543_DETAILS_PIXEL_ROWS 0xa0
#define SGX543_PBE_WORDS 6

/*
 * zls control bits, from the gl probe on ios 7: 15100c stores the depth, 15500e loads and stores it, 17100c and 17700e
 * are the same with a stencil, 15101c at 4x multisampling
 */
#define SGX543_ZLS_STENCIL_LOAD (1u << 13)
#define SGX543_ZLS_DEPTH_LOAD (1u << 14)
#define SGX543_ZLS_STENCIL_STORE (1u << 17)
#define SGX543_ZLS_DEPTH_STORE (1u << 18)  /* clear when the app gives the depth up after the frame */

/* converts a use code base register value to the device address it selects */
static inline uint32_t sgx_code_base_address(uint32_t reg)
{
    return (reg & 0x01ffffffu) << 7;
}

static inline uint32_t sgx543_code_base_address(uint32_t reg)
{
    return (reg & 0x03ffffffu) << 6;
}

/*
 * the sgx543's end of tile state as the four words of the 535, which the pixel back end reads. NULL on success, else
 * what the back end cannot store
 */
const char *sgx543_convert_pbe(const uint32_t words[SGX543_PBE_WORDS], uint32_t pbe[4]);

/*
 * fills job from the packet at the given device address. code_base_regs are the sixteen
 * use code base register values. returns false when the vdm stream or the end of tile state cannot be
 * found, which leaves job unspecified.
 */
bool sgx_job_from_packet(const SGXMem *mem, uint32_t packet, const uint32_t code_base_regs[SGX_CODE_BASES],
                         SGXRenderJob *job);
bool sgx543_job_from_packet(const SGXMem *mem, uint32_t packet, const uint32_t code_base_regs[SGX_CODE_BASES],
                            SGXRenderJob *job, const char **why);
/* the same for a transfer packet, which the sgx543 gives the words of the 535's */
bool sgx543_job_from_transfer(const SGXMem *mem, uint32_t packet, const uint32_t code_base_regs[SGX_CODE_BASES],
                              SGXRenderJob *job, const char **why);

#endif
