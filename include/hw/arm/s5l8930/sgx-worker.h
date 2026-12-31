/*
 * fourscore powervr sgx worker: one thread that runs queued commands in order, shared by the sgx535 and the
 * sgx543, and an optional second one that finishes the renders the first one began
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_ARM_S5L8930_SGX_WORKER_H
#define HW_ARM_S5L8930_SGX_WORKER_H

#include "hw/core/qdev.h"
#include "qemu/thread.h"

typedef struct SGXWorker {
    QemuThread thread;
    /* guards the queue, running, quit, done, and the finishing thread's fields, and whatever the owner hands from run
     * to finished */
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
    /* the finishing thread, only with sgx_worker_start_finisher. it holds at most one part of an item at a time */
    QemuThread finisher;
    QemuCond handed;
    bool has_finisher, finisher_quit;
    void *part;          /* what it works on, NULL when idle */
    uint32_t held;       /* items that have run but whose last part has not */
    void (*finish)(void *opaque, void *part);
} SGXWorker;

void sgx_worker_start(SGXWorker *w, DeviceState *dev, void (*run)(void *opaque, void *item),
                      void (*finished)(void *opaque, uint32_t count), void *opaque);

/*
 * adds a thread that runs finish, without the bql, on what run hands to sgx_worker_hand. an item counts as done once
 * the parts it handed over are finished, and finished() is also told of every part, with a count of 0 if its item is
 * still running. call it right after sgx_worker_start
 */
void sgx_worker_start_finisher(SGXWorker *w, void (*finish)(void *opaque, void *part));

/* from run only: waits for the part being finished, then hands over the next one, which finish frees */
void sgx_worker_hand(SGXWorker *w, void *part);

/* true while a part is being finished. only run can make it true, so false holds until run hands over another */
bool sgx_worker_finishing(SGXWorker *w);

/* from run, or a thread that works for it: waits until no part is being finished */
void sgx_worker_wait_finished(SGXWorker *w);

/* takes over item */
void sgx_worker_push(SGXWorker *w, void *item);

/*
 * waits until every queued item has run and is finished. the bql is let go meanwhile, since a job that touches mmio
 * (only a broken guest mapping does) takes it
 */
void sgx_worker_drain(SGXWorker *w);

/* forgets completions that finished() has not been told of */
void sgx_worker_cancel(SGXWorker *w);

/* runs what is queued to its end and joins the threads */
void sgx_worker_stop(SGXWorker *w);

#endif
