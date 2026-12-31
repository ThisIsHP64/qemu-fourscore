/*
 * unit test of the sgx worker (hw/arm/s5l8930/sgx-worker.c) with its finishing thread: what is told when, and drain,
 * cancel, and stop with work in either stage
 */
#include "qemu/osdep.h"
#include "qapi/error.h"
#include "qemu/aio.h"
#include "qemu/main-loop.h"
#include "hw/arm/s5l8930/sgx-worker.h"

typedef struct Owner {
    SGXWorker w;
    DeviceState dev;
    QemuMutex lock;
    QemuCond changed;
    GString *log;            /* r: an item ran, f: a part was finished, in order, each with its number */
    bool hold;               /* finish waits until this is cleared */
    int finishing;
    uint32_t calls, reported;
} Owner;

typedef struct Item {
    int number;
    int parts;
} Item;

static void note(Owner *o, char what, int number)
{
    qemu_mutex_lock(&o->lock);
    g_string_append_printf(o->log, "%c%d ", what, number);
    qemu_cond_broadcast(&o->changed);
    qemu_mutex_unlock(&o->lock);
}

static void run(void *opaque, void *data)
{
    Owner *o = opaque;
    Item *item = data;

    note(o, 'r', item->number);
    for (int i = 0; i < item->parts; i++) {
        sgx_worker_hand(&o->w, g_memdup2(&item->number, sizeof(item->number)));
    }
}

static void finish(void *opaque, void *part)
{
    Owner *o = opaque;
    int number = *(int *)part;

    g_free(part);
    qemu_mutex_lock(&o->lock);
    o->finishing++;
    qemu_cond_broadcast(&o->changed);
    while (o->hold) {
        qemu_cond_wait(&o->changed, &o->lock);
    }
    qemu_mutex_unlock(&o->lock);
    note(o, 'f', number);
}

static void finished(void *opaque, uint32_t count)
{
    Owner *o = opaque;

    o->calls++;
    o->reported += count;
}

static Owner *owner_new(bool finisher)
{
    Owner *o = g_new0(Owner, 1);

    qemu_mutex_init(&o->lock);
    qemu_cond_init(&o->changed);
    o->log = g_string_new("");
    sgx_worker_start(&o->w, &o->dev, run, finished, o);
    if (finisher) {
        sgx_worker_start_finisher(&o->w, finish);
    }
    return o;
}

static void owner_free(Owner *o)
{
    g_string_free(o->log, true);
    qemu_mutex_destroy(&o->lock);
    qemu_cond_destroy(&o->changed);
    g_free(o);
}

static void push(Owner *o, int number, int parts)
{
    Item item = { .number = number, .parts = parts };

    sgx_worker_push(&o->w, g_memdup2(&item, sizeof(item)));
}

static void set_hold(Owner *o, bool hold)
{
    qemu_mutex_lock(&o->lock);
    o->hold = hold;
    qemu_cond_broadcast(&o->changed);
    qemu_mutex_unlock(&o->lock);
}

static void wait_log(Owner *o, const char *want)
{
    qemu_mutex_lock(&o->lock);
    while (!strstr(o->log->str, want)) {
        qemu_cond_wait(&o->changed, &o->lock);
    }
    qemu_mutex_unlock(&o->lock);
}

static void wait_finishing(Owner *o, int parts)
{
    qemu_mutex_lock(&o->lock);
    while (o->finishing < parts) {
        qemu_cond_wait(&o->changed, &o->lock);
    }
    qemu_mutex_unlock(&o->lock);
}

static void poll_main(void)
{
    while (aio_poll(qemu_get_aio_context(), false)) {
        ;
    }
}

static void test_without_finisher(void)
{
    Owner *o = owner_new(false);

    push(o, 1, 0);
    push(o, 2, 0);
    sgx_worker_drain(&o->w);
    g_assert_false(sgx_worker_finishing(&o->w));
    sgx_worker_wait_finished(&o->w);
    poll_main();
    g_assert_cmpstr(o->log->str, ==, "r1 r2 ");
    g_assert_cmpuint(o->reported, ==, 2);
    sgx_worker_stop(&o->w);
    owner_free(o);
}

/* the next item runs while the part of the one before is held, but nothing is reported until it is finished */
static void test_beside(void)
{
    Owner *o = owner_new(true);

    set_hold(o, true);
    push(o, 1, 1);
    push(o, 2, 1);
    push(o, 3, 1);
    wait_log(o, "r2");
    wait_finishing(o, 1);
    g_assert_true(sgx_worker_finishing(&o->w));
    poll_main();
    g_assert_cmpuint(o->calls, ==, 0);
    qemu_mutex_lock(&o->lock);
    /* the third waits for the second to hand its part over */
    g_assert_cmpstr(o->log->str, ==, "r1 r2 ");
    qemu_mutex_unlock(&o->lock);
    set_hold(o, false);
    sgx_worker_drain(&o->w);
    g_assert_false(sgx_worker_finishing(&o->w));
    poll_main();
    g_assert_cmpuint(o->reported, ==, 3);
    g_assert_nonnull(strstr(o->log->str, "f3"));
    g_assert_true(strstr(o->log->str, "f1") < strstr(o->log->str, "f2"));
    g_assert_true(strstr(o->log->str, "f2") < strstr(o->log->str, "f3"));
    sgx_worker_stop(&o->w);
    owner_free(o);
}

/* an item with several parts counts once */
static void test_many_parts(void)
{
    Owner *o = owner_new(true);

    push(o, 1, 5);
    push(o, 2, 0);
    push(o, 3, 2);
    sgx_worker_drain(&o->w);
    poll_main();
    g_assert_cmpuint(o->reported, ==, 3);
    g_assert_cmpint(o->finishing, ==, 7);
    sgx_worker_stop(&o->w);
    owner_free(o);
}

static void *release_soon(void *opaque)
{
    g_usleep(20000);
    set_hold(opaque, false);
    return NULL;
}

/* one part held on the finishing thread, one item waiting to hand its part over, and one in the queue */
static Owner *busy(GThread **t)
{
    Owner *o = owner_new(true);

    set_hold(o, true);
    push(o, 1, 1);
    push(o, 2, 1);
    push(o, 3, 1);
    wait_log(o, "r2");
    wait_finishing(o, 1);
    *t = g_thread_new("release", release_soon, o);
    return o;
}

static void test_drain_cancel(void)
{
    GThread *t;
    Owner *o = busy(&t);

    sgx_worker_drain(&o->w);
    g_assert_cmpint(o->finishing, ==, 3);
    g_assert_nonnull(strstr(o->log->str, "f3"));
    sgx_worker_cancel(&o->w);
    poll_main();
    g_assert_cmpuint(o->calls, ==, 0);
    /* and it goes on afterwards */
    push(o, 4, 1);
    sgx_worker_drain(&o->w);
    poll_main();
    g_assert_cmpuint(o->reported, ==, 1);
    g_thread_join(t);
    sgx_worker_stop(&o->w);
    owner_free(o);
}

static void test_stop(void)
{
    GThread *t;
    Owner *o = busy(&t);

    sgx_worker_stop(&o->w);
    g_assert_cmpint(o->finishing, ==, 3);
    g_assert_nonnull(strstr(o->log->str, "f3"));
    g_thread_join(t);
    owner_free(o);
}

int main(int argc, char **argv)
{
    g_test_init(&argc, &argv, NULL);
    qemu_init_main_loop(&error_abort);
    g_test_add_func("/sgx/worker/without-finisher", test_without_finisher);
    g_test_add_func("/sgx/worker/beside", test_beside);
    g_test_add_func("/sgx/worker/many-parts", test_many_parts);
    g_test_add_func("/sgx/worker/drain-cancel", test_drain_cancel);
    g_test_add_func("/sgx/worker/stop", test_stop);
    return g_test_run();
}
