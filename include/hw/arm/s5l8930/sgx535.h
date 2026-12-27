/*
 * fourscore s5l8930 powervr sgx535 graphics core
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_ARM_S5L8930_SGX535_H
#define HW_ARM_S5L8930_SGX535_H

#include "hw/arm/s5l8930/sgx-dump.h"
#include "hw/arm/s5l8930/sgx-host.h"
#include "hw/arm/s5l8930/sgx-worker.h"
#include "hw/core/sysbus.h"
#include "qom/object.h"

#define TYPE_S5L8930_SGX "s5l8930-sgx535"
OBJECT_DECLARE_SIMPLE_TYPE(S5L8930SGXState, S5L8930_SGX)

#define S5L8930_SGX_SIZE        0x1000
#define S5L8930_SGX_REGS        (S5L8930_SGX_SIZE / 4)
/* page directory of the core's mmu (EUR_CR_BIF_DIR_LIST_BASE0) */
#define S5L8930_SGX_DIR_LIST_BASE0  0xc84

struct S5L8930SGXState {
    SysBusDevice parent_obj;

    MemoryRegion iomem;
    qemu_irq irq;
    uint32_t regs[S5L8930_SGX_REGS];
    /* raw event bits; the host enable registers decide which of them reach the irq line */
    uint32_t event_status;
    uint32_t event_status2;
    /*
     * device address of the driver's root block, found from the kick page on the first kick and
     * kept while it still points at itself. zero while unknown.
     */
    uint32_t root;
    /* counters for the debugger and the tests */
    uint32_t kicks;
    uint32_t commands;
    uint32_t stamps;
    uint32_t slots;
    uint32_t renders;
    uint32_t transfers;
    /* software renderer (sgx/render.c): draws made, draws it could not make, renders that went wrong */
    uint32_t draws;
    uint32_t draws_skipped;
    uint32_t render_errors;
    uint32_t slow_renders;  /* renders logged as slow, so a stalling scene does not flood the log */
    uint64_t render_us;
    bool render;
    uint32_t render_threads;
    SGXHost host;
    /*
     * render-async: one worker thread runs the kicked commands in order. its lock guards the power down
     * hand-off; the job counters above have the worker as their only writer while it runs. jobs_pending (bql)
     * counts commands queued whose completion has not been reported yet
     */
    bool render_async;
    SGXWorker worker;
    bool power_pending;
    uint32_t power_pd, power_hostctl;
    uint32_t jobs_pending;
    /* packet capture (sgx-dump.c), off unless the dump property names a file */
    SGXDump dump;
    uint32_t dump_full;
    uint32_t dump_full_min;
};

#endif
