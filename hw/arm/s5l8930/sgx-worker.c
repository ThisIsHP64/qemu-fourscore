/*
 * fourscore powervr sgx worker, shared by the sgx535 and the sgx543
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/main-loop.h"
#include "qemu/rcu.h"
#include "hw/arm/s5l8930/sgx-worker.h"

static void sgx_worker_done(void *opaque)
{
    SGXWorker *w = opaque;
    uint32_t done;

    qemu_mutex_lock(&w->lock);
    done = w->done;
    w->done = 0;
    qemu_mutex_unlock(&w->lock);
    w->finished(w->opaque, done);
}

static void *sgx_worker_thread(void *opaque)
{
    SGXWorker *w = opaque;

    rcu_register_thread();
    qemu_mutex_lock(&w->lock);
    for (;;) {
        void *item;

        while (g_queue_is_empty(w->q) && !w->quit) {
            qemu_cond_wait(&w->work, &w->lock);
        }
        /* a quit still finishes what was queued, so no job is left half done */
        if (g_queue_is_empty(w->q)) {
            break;
        }
        item = g_queue_pop_head(w->q);
        w->running = true;
        qemu_mutex_unlock(&w->lock);
        w->run(w->opaque, item);
        g_free(item);
        qemu_mutex_lock(&w->lock);
        w->running = false;
        w->done++;
        if (g_queue_is_empty(w->q)) {
            qemu_cond_broadcast(&w->idle);
        }
        qemu_bh_schedule(w->done_bh);
    }
    qemu_mutex_unlock(&w->lock);
    rcu_unregister_thread();
    return NULL;
}

void sgx_worker_start(SGXWorker *w, DeviceState *dev, void (*run)(void *opaque, void *item),
                      void (*finished)(void *opaque, uint32_t count), void *opaque)
{
    w->run = run;
    w->finished = finished;
    w->opaque = opaque;
    w->quit = false;
    w->done = 0;
    qemu_mutex_init(&w->lock);
    qemu_cond_init(&w->work);
    qemu_cond_init(&w->idle);
    w->q = g_queue_new();
    w->done_bh = qemu_bh_new_guarded(sgx_worker_done, w, &dev->mem_reentrancy_guard);
    qemu_thread_create(&w->thread, "sgx-render", sgx_worker_thread, w, QEMU_THREAD_JOINABLE);
    w->started = true;
}

void sgx_worker_push(SGXWorker *w, void *item)
{
    qemu_mutex_lock(&w->lock);
    g_queue_push_tail(w->q, item);
    qemu_cond_signal(&w->work);
    qemu_mutex_unlock(&w->lock);
}

void sgx_worker_drain(SGXWorker *w)
{
    bool locked;

    if (!w->started) {
        return;
    }
    locked = bql_locked();
    if (locked) {
        bql_unlock();
    }
    qemu_mutex_lock(&w->lock);
    while (!g_queue_is_empty(w->q) || w->running) {
        qemu_cond_wait(&w->idle, &w->lock);
    }
    qemu_mutex_unlock(&w->lock);
    if (locked) {
        bql_lock();
    }
}

void sgx_worker_cancel(SGXWorker *w)
{
    if (!w->started) {
        return;
    }
    qemu_bh_cancel(w->done_bh);
    qemu_mutex_lock(&w->lock);
    w->done = 0;
    qemu_mutex_unlock(&w->lock);
}

void sgx_worker_stop(SGXWorker *w)
{
    if (!w->started) {
        return;
    }
    qemu_mutex_lock(&w->lock);
    w->quit = true;
    qemu_cond_signal(&w->work);
    qemu_mutex_unlock(&w->lock);
    qemu_thread_join(&w->thread);
    w->started = false;
    g_clear_pointer(&w->done_bh, qemu_bh_delete);
    g_queue_free(w->q);
    w->q = NULL;
    qemu_cond_destroy(&w->work);
    qemu_cond_destroy(&w->idle);
    qemu_mutex_destroy(&w->lock);
}
