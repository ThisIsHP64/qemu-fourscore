/*
 * fourscore powervr sgx worker: one thread that runs queued commands in order, shared by the sgx535 and the
 * sgx543
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_ARM_S5L8930_SGX_WORKER_H
#define HW_ARM_S5L8930_SGX_WORKER_H

#include "hw/core/qdev.h"
#include "qemu/thread.h"

typedef struct SGXWorker {
    QemuThread thread;
    /* guards the queue, running, quit, and done, and whatever the owner hands from run to finished */
    QemuMutex lock;
    QemuCond work, idle;
    GQueue *q;
    bool started;
    bool running, quit;
    uint32_t done;
    QEMUBH *done_bh;
    /* runs one item on the thread, without the bql. the item is freed with g_free afterwards */
    void (*run)(void *opaque, void *item);
    /* called under the bql some time after count items were run */
    void (*finished)(void *opaque, uint32_t count);
    void *opaque;
} SGXWorker;

void sgx_worker_start(SGXWorker *w, DeviceState *dev, void (*run)(void *opaque, void *item),
                      void (*finished)(void *opaque, uint32_t count), void *opaque);

/* takes over item */
void sgx_worker_push(SGXWorker *w, void *item);

/*
 * waits until every queued item has run. the bql is let go meanwhile, since a job that touches mmio (only a
 * broken guest mapping does) takes it
 */
void sgx_worker_drain(SGXWorker *w);

/* forgets completions that finished() has not been told of */
void sgx_worker_cancel(SGXWorker *w);

/* runs what is queued to its end and joins the thread */
void sgx_worker_stop(SGXWorker *w);

#endif
