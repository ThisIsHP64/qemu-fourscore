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
        /* a quit still runs what was queued, so no job is left half done */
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
        if (w->part) {
            w->held++;
        } else {
            w->done++;
            qemu_bh_schedule(w->done_bh);
        }
        if (g_queue_is_empty(w->q)) {
            qemu_cond_broadcast(&w->idle);
        }
    }
    qemu_mutex_unlock(&w->lock);
    rcu_unregister_thread();
    return NULL;
}

static void *sgx_worker_finisher(void *opaque)
{
    SGXWorker *w = opaque;

    rcu_register_thread();
    qemu_mutex_lock(&w->lock);
    for (;;) {
        while (!w->part && !w->finisher_quit) {
            qemu_cond_wait(&w->handed, &w->lock);
        }
        if (!w->part) {
            break;
        }
        qemu_mutex_unlock(&w->lock);
        w->finish(w->opaque, w->part);
        qemu_mutex_lock(&w->lock);
        w->part = NULL;
        w->done += w->held;
        w->held = 0;
        qemu_cond_broadcast(&w->idle);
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

void sgx_worker_start_finisher(SGXWorker *w, void (*finish)(void *opaque, void *part))
{
    w->finish = finish;
    w->finisher_quit = false;
    w->part = NULL;
    w->held = 0;
    qemu_cond_init(&w->handed);
    qemu_thread_create(&w->finisher, "sgx-finish", sgx_worker_finisher, w, QEMU_THREAD_JOINABLE);
    w->has_finisher = true;
}

void sgx_worker_hand(SGXWorker *w, void *part)
{
    qemu_mutex_lock(&w->lock);
    while (w->part) {
        qemu_cond_wait(&w->idle, &w->lock);
    }
    w->part = part;
    qemu_cond_signal(&w->handed);
    qemu_mutex_unlock(&w->lock);
}

bool sgx_worker_finishing(SGXWorker *w)
{
    bool busy;

    if (!w->started || !w->has_finisher) {
        return false;
    }
    qemu_mutex_lock(&w->lock);
    busy = w->part != NULL;
    qemu_mutex_unlock(&w->lock);
    return busy;
}

void sgx_worker_wait_finished(SGXWorker *w)
{
    if (!w->started || !w->has_finisher) {
        return;
    }
    qemu_mutex_lock(&w->lock);
    while (w->part) {
        qemu_cond_wait(&w->idle, &w->lock);
    }
    qemu_mutex_unlock(&w->lock);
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
    while (!g_queue_is_empty(w->q) || w->running || w->part) {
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
    if (w->has_finisher) {
        qemu_mutex_lock(&w->lock);
        w->finisher_quit = true;
        qemu_cond_signal(&w->handed);
        qemu_mutex_unlock(&w->lock);
        qemu_thread_join(&w->finisher);
        qemu_cond_destroy(&w->handed);
        w->has_finisher = false;
    }
    w->started = false;
    g_clear_pointer(&w->done_bh, qemu_bh_delete);
    g_queue_free(w->q);
    w->q = NULL;
    qemu_cond_destroy(&w->work);
    qemu_cond_destroy(&w->idle);
    qemu_mutex_destroy(&w->lock);
}
