/*
 * fourscore s5l8950 powervr sgx543mp3 graphics core
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_ARM_S5L8950_SGX543_H
#define HW_ARM_S5L8950_SGX543_H

#include "hw/arm/s5l8930/sgx-dump.h"
#include "hw/arm/s5l8930/sgx-host.h"
#include "hw/arm/s5l8930/sgx-worker.h"
#include "hw/core/sysbus.h"
#include "qom/object.h"

#define TYPE_S5L8950_SGX "s5l8950-sgx543"
OBJECT_DECLARE_SIMPLE_TYPE(S5L8950SGXState, S5L8950_SGX)

#define S5L8950_SGX_CORES       3
/* a broadcast bank, the master's, and one for each core */
#define S5L8950_SGX_BANKS       (2 + S5L8950_SGX_CORES)
#define S5L8950_SGX_BANK_SIZE   0x4000
#define S5L8950_SGX_BANK_REGS   (S5L8950_SGX_BANK_SIZE / 4)
/* the device tree's window has room for a fourth core, which this chip does not have */
#define S5L8950_SGX_SIZE        0x18000
/* the driver makes three queues for each of its three priorities */
#define S5L8950_SGX_CHANNELS    9

typedef enum SGX543Kind { SGX543_RENDER = 1, SGX543_TRANSFER = 2 } SGX543Kind;

/* a queue of the driver's with packets that have not run yet */
typedef struct SGX543Channel {
    uint32_t context;  /* device address of the hardware context, 0 for a free entry */
    uint32_t kind;
    uint32_t pd;       /* the page directory of the context */
    uint32_t write;    /* the ring's write index at the last kick for this queue */
} SGX543Channel;

struct S5L8950SGXState {
    SysBusDevice parent_obj;

    MemoryRegion iomem;
    qemu_irq irq;
    uint32_t regs[S5L8950_SGX_BANKS][S5L8950_SGX_BANK_REGS];
    /* raw event bits; the host enable registers decide which of them reach the irq line */
    uint32_t event_status;
    uint32_t event_status2;
    /* device address of the driver's root block, zero while unknown */
    uint32_t root;
    /* stands in for the task counters that the driver watches for a sign of life */
    uint32_t tasks;
    /* counters for the debugger and the tests */
    uint32_t kicks;
    uint32_t commands;
    uint32_t renders;
    uint32_t transfers;
    uint32_t stamps;
    uint32_t bad_packets;
    /* queues whose next packet waits for a stamp. the worker writes it and a kick reads it */
    uint32_t blocked;
    /* items given to the worker whose completion has not been reported yet (bql) */
    uint32_t jobs_pending;

    /*
     * packet capture (sgx-dump.c), off unless the dump property names a file. dump-next is how many of the next
     * packets to capture, each with every mapped page, and can be set while the phone runs
     */
    SGXDump dump;
    uint32_t dump_next;

    /* the software renderer (hw/arm/s5l8930/sgx). off, jobs still complete but draw nothing */
    bool render;
    uint32_t render_threads;
    SGXHost host;
    /*
     * lets the worker prepare a render while the one before it is drawn. it can be set while the phone runs. overlapped
     * counts the renders prepared so, overlap_waits those of them that had to wait for the other's pixels
     */
    bool overlap;
    uint32_t overlapped, overlap_waits;
    /* the pages the render being finished will store, and the read index of its ring, which memory gets after them.
     * the worker's own */
    struct SGXPageSet *storing;
    uint32_t ahead_pd, ahead_context, ahead_read;
    /* its counters, written by the worker or its finishing thread, never by both at once */
    uint32_t render_errors, slow_renders;
    uint32_t draws, draws_skipped;
    uint64_t render_us;

    /* the worker's own while it runs */
    SGX543Channel channels[S5L8950_SGX_CHANNELS];

    /* runs jobs on a worker thread that completes them later, instead of inside the guest's kick */
    bool render_async;
    SGXWorker worker;
    /* power down hand-off from the worker, guarded by its lock */
    bool power_pending;
    uint32_t power_pd, power_hostctl, power_done;
};

#endif
