/*
 * fourscore powervr sgx packet capture, shared by the graphics cores of both phones (hw/arm/s5l8930/sgx-dump.c)
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#ifndef HW_ARM_S5L8930_SGX_DUMP_H
#define HW_ARM_S5L8930_SGX_DUMP_H

#include "exec/hwaddr.h"

#define SGX_DUMP_KIND_RENDER    1
#define SGX_DUMP_KIND_TRANSFER  2
#define SGX_DUMP_CODE_BASES     16

typedef struct SGXDump {
    char *path;
    /* how many levels of pointers to follow, and how much to copy at each target */
    uint32_t depth;
    uint32_t chase;
    FILE *file;
    bool failed;
    /* the last sgx mmu mapping written, to write it again only when it changes */
    GArray *map;
    /* device page (| 1) -> crc32c of the usse code page content last written */
    GHashTable *pages;
    uint32_t bases[SGX_DUMP_CODE_BASES];
    uint32_t *regs;
} SGXDump;

typedef struct SGXDumpPacket {
    uint32_t pd;
    uint32_t kind;
    uint32_t kick;
    uint32_t packet;
    uint32_t size;
    const uint32_t *bases;       /* the USE_CODE_BASE registers */
    bool code;                   /* write the code pages behind them (sgx535 register layout only) */
    bool full;                   /* write every mapped page */
    const uint32_t *regs;        /* the core's registers, or null to leave them out */
    uint32_t nregs;
} SGXDumpPacket;

/* appends a drained packet and the memory it points at to the dump file, if one is set */
void sgx_dump_packet(SGXDump *d, const SGXDumpPacket *p);
void sgx_dump_close(SGXDump *d);

#endif
