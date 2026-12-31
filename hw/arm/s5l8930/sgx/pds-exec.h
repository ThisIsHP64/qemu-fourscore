/*
 * pds (programmable data sequencer) interpreter for the sgx535
 *
 * runs a pds program to completion and reports what its dout instructions would send. encoding
 * and data layout follow tools/fourscore_tools/pds.py: eight ds0 words, then the ds1 words, code
 * at the next 16 byte boundary. the sgx543 has the same instructions but lays its data out in pairs (two ds0
 * words, two ds1 words), packs the fields of a dout closer together, and reads mul16's stride from a whole word
 */
#ifndef HW_ARM_S5L8930_SGX_PDS_EXEC_H
#define HW_ARM_S5L8930_SGX_PDS_EXEC_H

#include "sgx-core.h"
#include "sgx-mem.h"

#define PDS_DOUTI 2
#define PDS_DOUTD 3
#define PDS_DOUTT 4
#define PDS_DOUTU 5
#define PDS_DOUTA 6
#define PDS_SAMPLE_NATIVE 0
#define PDS_SAMPLE_F16 2
#define PDS_SAMPLE_F32 3
#define PDS_MAX_EVENTS 32
#define PDS_CODE_BYTES 0x100

typedef struct PDSEvent {
    uint32_t dest;    /* PDS_DOUTx */
    bool x2;          /* the form that carries a third word (doutd address offset) */
    uint32_t w[4];    /* the four source words in swizzle order */
    uint32_t format;  /* sgx543 doutt: the sample's format (PDS_SAMPLE_x). douti: registers it fills, less one */
} PDSEvent;

typedef struct PDSResult {
    PDSEvent ev[PDS_MAX_EVENTS];
    uint32_t count;
} PDSResult;

typedef struct PDSState {
    SGXCore core;
    uint32_t ds0[0x40];
    uint32_t ds1[0x40];
    uint32_t in[2];
    bool p0;
} PDSState;

/* a program as read from memory, to run once per input without reading it again */
typedef struct PDSProgram {
    PDSState state;  /* the data segment as loaded */
    uint32_t code[PDS_CODE_BYTES / 4];
    uint32_t ncode, data_words;
} PDSProgram;

/* false when the program at addr cannot be read */
bool pds_prepare(const SGXMem *mem, SGXCore core, uint32_t addr, uint32_t data_words, PDSProgram *prog);

/* runs a prepared program. false when it uses an unknown instruction or does not halt. any number of threads may
 * run the same program at once */
bool pds_execute(const PDSProgram *prog, uint32_t in0, uint32_t in1, PDSResult *out);

/* runs the program at addr; data_words is the data segment size in dwords. false when the program
 * cannot be read, uses an unknown instruction or does not halt */
bool pds_run(const SGXMem *mem, SGXCore core, uint32_t addr, uint32_t data_words, uint32_t in0, uint32_t in1,
             PDSResult *out);

/* every dout to dest in the program's straight line code, whatever its condition, with the values the data
 * segment holds as loaded. a pixel event pds program picks its task from inputs the host sets, so the
 * tasks it can start are found statically. false when the program cannot be read */
bool pds_scan_douts(const SGXMem *mem, SGXCore core, uint32_t addr, uint32_t data_words, uint32_t dest,
                    PDSResult *out);

#endif
