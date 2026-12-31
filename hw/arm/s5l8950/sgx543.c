/*
 * fourscore s5l8950 powervr sgx543mp3 graphics core
 *
 * as on the sgx535 (hw/arm/s5l8930/sgx535.c), apple's driver talks to a microkernel that runs on the core. this
 * model does not execute that program but keeps its contract with the host. addresses are those of the ios 7.0.6
 * driver, IMGSGX543RC2. docs/iphone5/sgx543.md has the details.
 *
 * the window holds banks of 16 kb: broadcast (a write reaches every core), master, then one for each core. the
 * microkernel runs on core 0.
 *
 *   root block (0x809bea58; page aligned, word 0 is its own device address)
 *     +0x04 host control block: word 0 bit 0 = microkernel running, word 1 = power status,
 *           +0x24 bit 0 = hardware recovery pending
 *     +0x08 command ring indices {write, read}, 8 bit values in 32 bit words
 *     +0xf4 command ring, 256 entries of {handler, cache control, data 0, data 1, 0, 0, 0, 0}
 *
 * a handler is (device address of the microkernel's code + offset of the routine) / 8. a render or transfer
 * command names (data 1) one of nine hardware contexts, each with a 64 kb packet ring of its own (0x809c0a4c):
 *
 *     +0x08 page directory, +0x0c packet ring, +0x10 its indices {write, read} in bytes
 *
 * a packet carries up to nine waits {address, value}, which hold it back until the stamp at each address has
 * reached its value, and a stamp to write once it is done. a held back packet stays in its ring and is looked at
 * again whenever another packet completes and on every kick.
 *
 * a render has two stages. the packet's waits and stamp are those of the geometry stage. the pixel stage has its own
 * in the render details, a block the packet names (0x809ba24a), and the driver counts it as a job of another queue.
 * here one step draws both, and it reads the vertices, which the guest may reuse once it sees the geometry stamp. so
 * the step takes place when both stages' waits are over. apart from the packet's own geometry stamp they only name
 * jobs submitted before, so this cannot lock up.
 *
 * the host overlaps two renders all the same: while one's pixels are drawn and stored on the worker's finishing thread,
 * the worker prepares the next. the guest sees none of it. a render's ring index and both its stamps are written, in
 * ring order, once its pixels are in memory, and a read of what is still to be stored waits (sgx/overlap.h).
 *
 * the driver moves a ring's write index before it fills the packet in (0x809c0cda), so only the index as it was
 * at the kick says which packets are whole.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "migration/vmstate.h"
#include "hw/arm/s5l8930/sgx-mmu.h"
#include "hw/arm/s5l8950/sgx543.h"
#include "hw/core/irq.h"
#include "hw/core/qdev-properties.h"
#include "../s5l8930/sgx/job.h"
#include "../s5l8930/sgx/overlap.h"

#define BANK_BROADCAST          0
#define BANK_MASTER             1
#define BANK_CORE(n)            (2 + (n))

/* registers of a bank. the master has the ones it shares with the cores at the same offsets */
#define SGX_CLKGATESTATUS       0x008
#define SGX_MASTER_CORE_ID      0x010
#define SGX_CORE_ID             0x020
#define SGX_MASTER_CLKGATESTATUS2 0x024
#define SGX_SOFT_RESET          0x080
#define SGX_EVENT_HOST_ENABLE2  0x110
#define SGX_EVENT_HOST_CLEAR2   0x114
#define SGX_EVENT_STATUS2       0x118
#define SGX_EVENT_STATUS        0x12c
#define SGX_EVENT_HOST_ENABLE   0x130
#define SGX_EVENT_HOST_CLEAR    0x134
#define SGX_USE_CODE_BASE0      0xa0c
#define SGX_USE_IDLE            0xaa4
#define SGX_USE_IDLE_SIGNATURE  0xaaaaaaaau
#define SGX_EVENT_KICKER        0xac4
#define SGX_EVENT_KICK          0xac8
#define SGX_USE_TASKS           0xb10
#define SGX_BIF_INT_STAT        0xc04
#define SGX_BIF_DIR_LIST_BASE0  0xc84
#define SGX_BIF_MEM_REQ_STAT    0xca8

/* id 0x119 with the number of cores in bits 8 to 11 */
#define SGX_CORE_ID_VALUE       (0x01190000u | S5L8950_SGX_CORES << 8)

#define SGX_EVENT_MASTER        (1u << 31)
#define SGX_EVENT_SW_EVENT      (1u << 14)

#define ROOT_SELF               0x00
#define ROOT_HOSTCTL            0x04
#define ROOT_CMD_INDEX          0x08
#define ROOT_CMD_RING           0xf4
/* the root block comes right before the blocks it names and the kick page */
#define ROOT_ALIGN              0x100u
#define ROOT_SCAN_PAGES         32

#define HOSTCTL_STATE           0x00
#define HOSTCTL_STATE_RUNNING   (1u << 0)
#define HOSTCTL_POWER           0x04
#define HOSTCTL_POWER_IDLE      (1u << 2)
#define HOSTCTL_POWER_OFF       (1u << 3)
#define HOSTCTL_POWER_NO_WORK   (1u << 5)
#define HOSTCTL_HWR             0x24
#define HOSTCTL_HWR_PENDING     (1u << 0)

#define CMD_ENTRIES             256
#define CMD_ENTRY_SIZE          32
#define CMD_DATA1               12

/*
 * where each routine starts in the microkernel's code (0x809be6c8). the code itself starts on a page, so the low
 * 12 bits of a handler's address tell which one it is wherever the code was loaded
 */
#define HANDLER_OFFSET(h)       ((h) << 3 & SGX_PAGE_MASK)
#define HANDLER_RENDER          (0x19e8 & SGX_PAGE_MASK)
#define HANDLER_POWER           (0x1630 & SGX_PAGE_MASK)
#define HANDLER_TRANSFER        (0x18c0 & SGX_PAGE_MASK)
#define HANDLER_RECOVERY        (0x1c10 & SGX_PAGE_MASK)
#define HANDLER_COUNTERS        (0x1c18 & SGX_PAGE_MASK)

#define POWER_CMD_OFF           1
#define POWER_CMD_IDLE          2

#define CONTEXT_PD              0x08
#define CONTEXT_RING            0x0c
#define CONTEXT_INDEX           0x10
#define JOB_RING_SIZE           0x10000u

/* render details */
#define DETAILS_STAMP           0x158
#define DETAILS_WAITS           0x160

typedef struct SGX543Layout {
    const char *name;
    uint32_t min_size;
    /* offsets of the packet's words */
    uint32_t size;
    uint32_t waits;       /* a count, then as many {address, value} pairs */
    uint32_t stamp;       /* address, then value */
    uint32_t stamp_flag;  /* renders only: word whose bit 0 says that there is a stamp */
} SGX543Layout;

/* 0x809c0c28 and 0x809c13e0. a transfer always has a stamp */
static const SGX543Layout sgx543_layouts[] = {
    [SGX543_RENDER] = { "render", 0x11c, 0x00, 0x70, 0x68, 0x64 },
    [SGX543_TRANSFER] = { "transfer", 0x10c, 0xa0, 0xb4, 0xac },
};

#define RENDER_FLAGS            0x04
#define RENDER_DETAILS          0x50
/* the driver splits some renders into several packets and gives each the stamp of the whole */
#define RENDER_FLAG_LAST        (1u << 1)

/* the largest frame the renderer accepts (the panel at 4x multisampling is 1280 x 2272) and how many failures are
 * logged */
#define SGX_RENDER_MAX_DIM      4096u
#define SGX_RENDER_LOG_LIMIT    8

/* host cpus a render leaves alone: two application cores, their helper cores, and the main loop with the sound */
#define CPUS_FOR_THE_PHONE 4

typedef enum SGX543ItemType {
    ITEM_JOB,    /* a kick for one queue */
    ITEM_SCAN,   /* a kick that may have ended a wait */
    ITEM_START,  /* the microkernel started, after the driver may have emptied the rings */
    ITEM_POWER,
} SGX543ItemType;

typedef struct SGX543Item {
    SGX543ItemType type;
    SGX543Channel channel;
    uint32_t pd, hostctl;
    uint32_t power_cmd;
} SGX543Item;

static uint32_t *sgx_core0(S5L8950SGXState *s, uint32_t reg)
{
    return &s->regs[BANK_CORE(0)][reg / 4];
}

static uint32_t sgx_pd(S5L8950SGXState *s)
{
    return *sgx_core0(s, SGX_BIF_DIR_LIST_BASE0) & ~SGX_PAGE_MASK;
}

static bool sgx_load(S5L8950SGXState *s, uint32_t dva, uint32_t *value)
{
    return sgx_mmu_load(sgx_pd(s), dva, value);
}

static void sgx_update_irq(S5L8950SGXState *s)
{
    bool level = (s->event_status & *sgx_core0(s, SGX_EVENT_HOST_ENABLE)) ||
                 (s->event_status2 & *sgx_core0(s, SGX_EVENT_HOST_ENABLE2));

    qemu_set_irq(s->irq, level);
}

static bool sgx_root_valid(S5L8950SGXState *s, uint32_t root)
{
    static const uint32_t links[] = { ROOT_HOSTCTL, ROOT_CMD_INDEX, ROOT_CMD_RING };
    uint32_t v;

    if (!sgx_load(s, root + ROOT_SELF, &v) || v != root) {
        return false;
    }
    for (size_t i = 0; i < ARRAY_SIZE(links); i++) {
        if (!sgx_load(s, root + links[i], &v) || !v || (v & (ROOT_ALIGN - 1))) {
            return false;
        }
    }
    return true;
}

static bool sgx_find_root(S5L8950SGXState *s)
{
    uint32_t kick = *sgx_core0(s, SGX_EVENT_KICKER) & ~SGX_PAGE_MASK;

    if (s->root && sgx_root_valid(s, s->root)) {
        return true;
    }
    s->root = 0;
    for (uint32_t back = ROOT_ALIGN; back <= ROOT_SCAN_PAGES * SGX_PAGE_SIZE && back <= kick; back += ROOT_ALIGN) {
        if (sgx_root_valid(s, kick - back)) {
            s->root = kick - back;
            return true;
        }
    }
    return false;
}

/*
 * true when every stamp of the wait list has arrived, or is the one that the caller is about to write (own, a stamp
 * record or 0). a wait nobody can end must not hold the queue forever
 */
static bool sgx_waits_over(uint32_t pd, uint32_t list, uint32_t own, const char *what)
{
    uint32_t count, addr, value, now, own_addr = 0, own_value = 0;

    if (own && (!sgx_mmu_load(pd, own, &own_addr) || !sgx_mmu_load(pd, own + 4, &own_value))) {
        own_addr = 0;
    }
    if (!sgx_mmu_load(pd, list, &count)) {
        qemu_log_mask(LOG_GUEST_ERROR, "s5l8950-sgx543: %s wait list 0x%08x not mapped\n", what, list);
        return true;
    }
    if (count > S5L8950_SGX_CHANNELS) {
        qemu_log_mask(LOG_GUEST_ERROR, "s5l8950-sgx543: %s with %u waits\n", what, count);
        count = S5L8950_SGX_CHANNELS;
    }
    for (uint32_t i = 0; i < count; i++) {
        uint32_t wait = list + 4 + i * 8;

        if (!sgx_mmu_load(pd, wait, &addr) || !sgx_mmu_load(pd, wait + 4, &value) ||
            !sgx_mmu_load(pd, addr, &now)) {
            qemu_log_mask(LOG_GUEST_ERROR, "s5l8950-sgx543: %s waits for an unmapped stamp\n", what);
            continue;
        }
        if (addr == own_addr) {
            now = own_value;
        }
        if ((int32_t)(now - value) < 0) {
            return false;
        }
    }
    return true;
}

static void sgx_write_stamp(S5L8950SGXState *s, uint32_t pd, uint32_t record, const char *what)
{
    uint32_t addr, value;

    if (!sgx_mmu_load(pd, record, &addr) || !sgx_mmu_load(pd, record + 4, &value) ||
        !sgx_mmu_store(pd, addr, value)) {
        qemu_log_mask(LOG_GUEST_ERROR, "s5l8950-sgx543: %s stamp 0x%08x not mapped\n", what, record);
        return;
    }
    s->stamps++;
}

static void sgx_capture_packet(S5L8950SGXState *s, const SGX543Channel *ch, uint32_t packet, uint32_t size)
{
    SGXDumpPacket p = {
        .pd = ch->pd, .kind = ch->kind == SGX543_RENDER ? SGX_DUMP_KIND_RENDER : SGX_DUMP_KIND_TRANSFER,
        .kick = s->kicks, .packet = packet, .size = size, .bases = sgx_core0(s, SGX_USE_CODE_BASE0), .full = true,
        .regs = s->regs[BANK_CORE(0)], .nregs = S5L8950_SGX_BANK_REGS,
    };

    if (qatomic_read(&s->dump_next)) {
        sgx_dump_packet(&s->dump, &p);
        qatomic_dec(&s->dump_next);
    }
}

typedef struct SGX543MemContext {
    uint32_t pd;
    uint64_t tlb[SGX_TLB_ENTRIES];
} SGX543MemContext;

static bool sgx_mem_read_cb(void *opaque, uint32_t dva, void *buf, size_t len)
{
    SGX543MemContext *c = opaque;

    return len <= UINT32_MAX && sgx_mmu_read(c->pd, c->tlb, dva, buf, len) == len;
}

static bool sgx_mem_write_cb(void *opaque, uint32_t dva, const void *buf, size_t len)
{
    SGX543MemContext *c = opaque;

    return len <= UINT32_MAX && sgx_mmu_write(c->pd, c->tlb, dva, buf, len) == len;
}

static void sgx_render_failed(S5L8950SGXState *s, uint32_t render, const char *why)
{
    /* a broken scene repeats every frame, so only the first few are worth a log line */
    if (++s->render_errors <= SGX_RENDER_LOG_LIMIT) {
        qemu_log_mask(LOG_GUEST_ERROR, "s5l8950-sgx543: render %u: %s\n", render, why);
    }
}

/*
 * host threads for a render when none are asked for. with one per host cpu they take turns with the phone's own cores,
 * and ios then misses the deadlines of its sound, which stops for 0.1 s each time
 */
static uint32_t sgx_default_threads(void)
{
    uint32_t cpus = g_get_num_processors();

    return cpus > 2 * CPUS_FOR_THE_PHONE ? cpus - CPUS_FOR_THE_PHONE : MAX(cpus / 2, 1);
}

/* a packet from the start of its front to its stamps. the worker makes it and either thread completes it */
typedef struct SGX543Render {
    S5L8950SGXState *s;
    SGX543MemContext ctx;
    SGXMem raw;
    SGXGuardMem guard;
    SGXRenderJob job;
    SGXRenderTask *task;     /* NULL when there is nothing to draw */
    const char *why;         /* why it cannot be drawn, NULL when it can */
    uint32_t number;         /* counts renders, for the log */
    int64_t us;              /* time spent on it so far */
    /* the guest's side: up to two stamp records and the ring's read index */
    uint32_t pd;
    uint32_t stamps[2];
    uint32_t index, read;
    const char *name;
} SGX543Render;

static bool sgx_page_cb(void *opaque, uint32_t dva, uint32_t *page)
{
    SGX543MemContext *c = opaque;
    hwaddr pa;

    if (!sgx_mmu_translate(c->pd, dva, &pa)) {
        return false;
    }
    *page = MIN(pa >> SGX_OVERLAP_PAGE_BITS, UINT32_MAX);
    return true;
}

static void sgx_wait_cb(void *opaque)
{
    S5L8950SGXState *s = opaque;

    sgx_worker_wait_finished(&s->worker);
}

/*
 * reads the job of a render or a transfer and runs its front. the packet completes either way: one that cannot be drawn
 * only costs the picture, never the guest's stamps
 */
static void sgx_begin_render(S5L8950SGXState *s, const SGX543Channel *ch, uint32_t packet, SGX543Render *r)
{
    const SGXMem *mem = &r->raw;
    uint32_t bases[SGX_CODE_BASES];
    int64_t start = g_get_monotonic_time();
    bool beside = sgx_worker_finishing(&s->worker);

    r->ctx.pd = ch->pd;
    r->raw = (SGXMem){ .opaque = &r->ctx, .read = sgx_mem_read_cb, .write = sgx_mem_write_cb };
    if (beside) {
        mem = sgx_guard_mem_init(&r->guard, &r->raw, sgx_page_cb, &r->ctx, s->storing, sgx_wait_cb, s);
    }
    /* the driver sets these while it starts the microkernel, before any job */
    for (int i = 0; i < SGX_CODE_BASES; i++) {
        bases[i] = qatomic_read(sgx_core0(s, SGX_USE_CODE_BASE0 + 4 * i));
    }
    if (!(ch->kind == SGX543_TRANSFER ? sgx543_job_from_transfer : sgx543_job_from_packet)(mem, packet, bases, &r->job,
                                                                                            &r->why)) {
        return;
    }
    r->why = NULL;
    for (int i = 0; i < SGX_BIF_TILES; i++) {
        r->job.bif[i] = qatomic_read(sgx_core0(s, SGX_BIF_TILE0_REG + 4 * i));
    }
    r->job.threads = s->render_threads ? s->render_threads : sgx_default_threads();
    sgx_host_attach(&s->host, &r->job);
    r->job.beside = beside;
    if (sgx_job_frame_width(&r->job) > SGX_RENDER_MAX_DIM || sgx_job_frame_height(&r->job) > SGX_RENDER_MAX_DIM) {
        r->why = "implausible frame size";
        return;
    }
    r->task = sgx_job_begin(&r->job, mem);
    if (!r->task) {
        r->why = "out of memory";
    }
    r->us = g_get_monotonic_time() - start;
}

/* draws and stores what sgx_begin_render prepared and tells the guest. on the finishing thread, or on the worker while
 * that one is idle, so the counters need no lock */
static void sgx_complete_render(void *opaque, void *data)
{
    S5L8950SGXState *s = opaque;
    SGX543Render *r = data;
    int64_t start = g_get_monotonic_time();

    if (r->task) {
        SGXRenderStats stats;
        const char *why;
        bool ended, ok = sgx_job_finish(r->task, &stats, &ended, &why);

        s->draws += stats.draws;
        s->draws_skipped += stats.skipped_draws;
        if (!ok) {
            sgx_render_failed(s, r->number, why);
        } else if (!ended || stats.errors) {
            sgx_render_failed(s, r->number, stats.errors ? stats.last_error : "vdm stream not walked to its end");
        }
        r->us += g_get_monotonic_time() - start;
        s->render_us += r->us;
        s->overlap_waits += r->job.beside && qatomic_read(&r->guard.hits);
        sgx_host_note_slow(TYPE_S5L8950_SGX, r->number, &r->job, &stats, r->us, &s->slow_renders);
        sgx_host_count(&s->host, &stats);
    } else if (r->why) {
        sgx_render_failed(s, r->number, r->why);
    }
    for (int i = 0; i < ARRAY_SIZE(r->stamps); i++) {
        if (r->stamps[i]) {
            sgx_write_stamp(s, r->pd, r->stamps[i], r->name);
        }
    }
    sgx_mmu_store(r->pd, r->index + 4, r->read);
    g_free(r);
}

/*
 * runs a packet whose waits are over and moves the ring's read index past it, to read. false when it has to wait. a
 * render's pixels may still be on their way when this returns
 */
static bool sgx_run_packet(S5L8950SGXState *s, const SGX543Channel *ch, const SGX543Layout *layout, uint32_t packet,
                           uint32_t size, uint32_t index, uint32_t read)
{
    uint32_t flags, has_stamp, details = 0;
    SGX543Render *r;
    bool overlap = false;

    if (ch->kind == SGX543_RENDER) {
        sgx_mmu_load(ch->pd, packet + RENDER_DETAILS, &details);
    }
    while (!sgx_waits_over(ch->pd, packet + layout->waits, 0, layout->name) ||
           (details && !sgx_waits_over(ch->pd, details + DETAILS_WAITS, packet + layout->stamp, "pixel"))) {
        /* the render being finished may be what it waits for */
        if (!sgx_worker_finishing(&s->worker)) {
            return false;
        }
        sgx_worker_wait_finished(&s->worker);
    }
    if (ch->kind == SGX543_TRANSFER) {
        sgx_worker_wait_finished(&s->worker);
    }
    r = g_new(SGX543Render, 1);
    *r = (SGX543Render){ .s = s, .pd = ch->pd, .index = index, .read = read, .name = layout->name };
    if (ch->kind == SGX543_TRANSFER) {
        s->transfers++;
        r->stamps[0] = packet + layout->stamp;
    } else {
        s->renders++;
        if (sgx_mmu_load(ch->pd, packet + RENDER_FLAGS, &flags) && (flags & RENDER_FLAG_LAST) &&
            sgx_mmu_load(ch->pd, packet + layout->stamp_flag, &has_stamp) && (has_stamp & 1)) {
            r->stamps[0] = packet + layout->stamp;
            r->stamps[1] = details + DETAILS_STAMP;
        }
    }
    r->number = s->renders;
    if (qatomic_read(&s->dump_next)) {
        /* a capture holds memory as the renders before it leave it */
        sgx_worker_wait_finished(&s->worker);
    }
    sgx_capture_packet(s, ch, packet, size);
    if (s->render) {
        sgx_begin_render(s, ch, packet, r);
    }
    sgx_worker_wait_finished(&s->worker);
    if (r->job.beside) {
        sgx_guard_mem_open(&r->guard);
        s->overlapped++;
    }
    if (qatomic_read(&s->overlap) && s->worker.started && r->task && ch->kind == SGX543_RENDER) {
        overlap = sgx_overlap_outputs(r->task, sgx_page_cb, &r->ctx, s->storing);
    }
    if (!overlap) {
        sgx_complete_render(s, r);
        return true;
    }
    s->ahead_pd = ch->pd;
    s->ahead_context = ch->context;
    s->ahead_read = read;
    sgx_worker_hand(&s->worker, r);
    return true;
}

/* runs the packets of a queue up to one that has to wait. true when at least one ran */
static bool sgx_run_channel(S5L8950SGXState *s, SGX543Channel *ch, bool *waiting)
{
    const SGX543Layout *layout = &sgx543_layouts[ch->kind];
    uint32_t data, index, read, size;
    bool ran = false, ahead = sgx_worker_finishing(&s->worker);

    *waiting = false;
    if (!sgx_mmu_load(ch->pd, ch->context + CONTEXT_RING, &data) ||
        !sgx_mmu_load(ch->pd, ch->context + CONTEXT_INDEX, &index) || !sgx_mmu_load(ch->pd, index + 4, &read)) {
        qemu_log_mask(LOG_GUEST_ERROR, "s5l8950-sgx543: %s context 0x%08x not mapped\n", layout->name, ch->context);
        return false;
    }
    /* memory does not have the index past a render that is still being finished. once it does, both are the same */
    if (ahead && s->ahead_context == ch->context && s->ahead_pd == ch->pd) {
        read = s->ahead_read;
    }
    read %= JOB_RING_SIZE;
    /* a packet never wraps, so every step moves forward; the bound only stops a corrupt ring */
    for (unsigned n = 0; read != ch->write && n < JOB_RING_SIZE / 4; n++) {
        uint32_t packet = data + read;

        if (!sgx_mmu_load(ch->pd, packet + layout->size, &size) || size < layout->min_size || size % 4 ||
            size > JOB_RING_SIZE - read) {
            qemu_log_mask(LOG_GUEST_ERROR, "s5l8950-sgx543: %s ring packet at 0x%04x size 0x%x\n", layout->name,
                          read, size);
            sgx_worker_wait_finished(&s->worker);
            s->bad_packets++;
            read = ch->write;
            sgx_mmu_store(ch->pd, index + 4, read);
            break;
        }
        if (!sgx_run_packet(s, ch, layout, packet, size, index, (read + size) % JOB_RING_SIZE)) {
            *waiting = true;
            break;
        }
        read = (read + size) % JOB_RING_SIZE;
        ran = true;
    }
    return ran;
}

/* runs what can run in every queue, over again while a finished packet may have ended the wait of another */
static void sgx_run_channels(S5L8950SGXState *s)
{
    uint32_t blocked;
    bool again;

    do {
        again = false;
        blocked = 0;
        for (int i = 0; i < S5L8950_SGX_CHANNELS; i++) {
            SGX543Channel *ch = &s->channels[i];
            bool waiting;

            if (!ch->context) {
                continue;
            }
            again |= sgx_run_channel(s, ch, &waiting);
            if (waiting) {
                blocked++;
            } else {
                ch->context = 0;
            }
        }
    } while (again && blocked);
    qatomic_set(&s->blocked, blocked);
}

static void sgx_add_channel(S5L8950SGXState *s, const SGX543Channel *channel)
{
    SGX543Channel *slot = NULL;

    for (int i = 0; i < S5L8950_SGX_CHANNELS; i++) {
        SGX543Channel *ch = &s->channels[i];

        if (ch->context == channel->context) {
            slot = ch;
            break;
        }
        if (!slot && !ch->context) {
            slot = ch;
        }
    }
    if (!slot) {
        qemu_log_mask(LOG_GUEST_ERROR, "s5l8950-sgx543: more than %d queues\n", S5L8950_SGX_CHANNELS);
        return;
    }
    *slot = *channel;
}

/* the driver may have emptied the rings while the core was off, so what waited is looked up again */
static void sgx_reload_channels(S5L8950SGXState *s)
{
    for (int i = 0; i < S5L8950_SGX_CHANNELS; i++) {
        SGX543Channel *ch = &s->channels[i];
        uint32_t index, write;

        if (!ch->context) {
            continue;
        }
        if (sgx_mmu_load(ch->pd, ch->context + CONTEXT_INDEX, &index) && sgx_mmu_load(ch->pd, index, &write)) {
            ch->write = write % JOB_RING_SIZE;
        } else {
            ch->context = 0;
        }
    }
}

/* the driver polls the power status, then the idle signature. runs under the bql */
static void sgx_power_ack(S5L8950SGXState *s, uint32_t pd, uint32_t hostctl, uint32_t done)
{
    uint32_t power = 0;

    *sgx_core0(s, SGX_USE_IDLE) = SGX_USE_IDLE_SIGNATURE;
    sgx_mmu_load(pd, hostctl + HOSTCTL_POWER, &power);
    sgx_mmu_store(pd, hostctl + HOSTCTL_POWER, power | done);
}

static void sgx_run_item(void *opaque, void *data)
{
    S5L8950SGXState *s = opaque;
    SGX543Item *item = data;
    uint32_t done;

    switch (item->type) {
    case ITEM_JOB:
        sgx_add_channel(s, &item->channel);
        sgx_run_channels(s);
        break;
    case ITEM_START:
        /* the rings may be new ones, which the index of an old render must not reach any more */
        sgx_worker_wait_finished(&s->worker);
        sgx_reload_channels(s);
        sgx_run_channels(s);
        break;
    case ITEM_SCAN:
        sgx_run_channels(s);
        break;
    case ITEM_POWER:
        sgx_worker_wait_finished(&s->worker);
        done = item->power_cmd == POWER_CMD_OFF ? HOSTCTL_POWER_OFF : HOSTCTL_POWER_IDLE;
        if (!s->blocked) {
            done |= HOSTCTL_POWER_NO_WORK;
        }
        if (!s->worker.started) {
            sgx_power_ack(s, item->pd, item->hostctl, done);
            break;
        }
        qemu_mutex_lock(&s->worker.lock);
        s->power_pd = item->pd;
        s->power_hostctl = item->hostctl;
        s->power_done = done;
        s->power_pending = true;
        qemu_mutex_unlock(&s->worker.lock);
        break;
    }
}

/* completions of the worker, under the bql */
static void sgx_items_finished(void *opaque, uint32_t count)
{
    S5L8950SGXState *s = opaque;
    uint32_t pd, hostctl, done;
    bool pending;

    qemu_mutex_lock(&s->worker.lock);
    pending = s->power_pending;
    pd = s->power_pd;
    hostctl = s->power_hostctl;
    done = s->power_done;
    s->power_pending = false;
    qemu_mutex_unlock(&s->worker.lock);
    if (pending) {
        sgx_power_ack(s, pd, hostctl, done);
    }
    s->jobs_pending -= MIN(count, s->jobs_pending);
    s->event_status |= SGX_EVENT_SW_EVENT;
    sgx_update_irq(s);
}

static void sgx_submit(S5L8950SGXState *s, SGX543Item *item)
{
    if (s->worker.started) {
        s->jobs_pending++;
        sgx_worker_push(&s->worker, g_memdup2(item, sizeof(*item)));
        return;
    }
    sgx_run_item(s, item);
    s->event_status |= SGX_EVENT_SW_EVENT;
    sgx_update_irq(s);
}

static void sgx_submit_job(S5L8950SGXState *s, SGX543Kind kind, uint32_t context)
{
    SGX543Item item = { .type = ITEM_JOB, .channel = { .context = context, .kind = kind } };
    uint32_t index;

    if (!context || !sgx_load(s, context + CONTEXT_PD, &item.channel.pd) ||
        !sgx_load(s, context + CONTEXT_INDEX, &index) || !sgx_load(s, index, &item.channel.write)) {
        qemu_log_mask(LOG_GUEST_ERROR, "s5l8950-sgx543: context 0x%08x not mapped\n", context);
        return;
    }
    item.channel.pd &= ~SGX_PAGE_MASK;
    item.channel.write %= JOB_RING_SIZE;
    sgx_submit(s, &item);
}

static void sgx_command(S5L8950SGXState *s, uint32_t hostctl, uint32_t entry)
{
    uint32_t handler, data1;

    if (!sgx_load(s, entry, &handler) || !sgx_load(s, entry + CMD_DATA1, &data1)) {
        return;
    }
    s->commands++;
    switch (HANDLER_OFFSET(handler)) {
    case HANDLER_RENDER:
    /* sent for each render queue once the core is back, in case it has packets left */
    case HANDLER_RECOVERY:
        sgx_submit_job(s, SGX543_RENDER, data1);
        break;
    case HANDLER_TRANSFER:
        sgx_submit_job(s, SGX543_TRANSFER, data1);
        break;
    case HANDLER_POWER:
        if (data1 == POWER_CMD_OFF || data1 == POWER_CMD_IDLE) {
            SGX543Item item = { .type = ITEM_POWER, .pd = sgx_pd(s), .hostctl = hostctl, .power_cmd = data1 };

            sgx_submit(s, &item);
        }
        break;
    case HANDLER_COUNTERS:
        /* picks what the performance counters count, and nothing reads them */
        break;
    default:
        qemu_log_mask(LOG_UNIMP, "s5l8950-sgx543: command handler 0x%x\n", handler);
        break;
    }
}

static void sgx_kick(S5L8950SGXState *s)
{
    uint32_t pd = sgx_pd(s), hostctl, index, ring, state, hwr, write, read;
    bool ran = false;

    s->kicks++;
    if (!sgx_find_root(s)) {
        qemu_log_mask(LOG_GUEST_ERROR, "s5l8950-sgx543: kick without a root block below 0x%08x\n",
                      *sgx_core0(s, SGX_EVENT_KICKER));
        return;
    }
    if (!sgx_load(s, s->root + ROOT_HOSTCTL, &hostctl) || !sgx_load(s, s->root + ROOT_CMD_INDEX, &index) ||
        !sgx_load(s, s->root + ROOT_CMD_RING, &ring) || !sgx_load(s, hostctl + HOSTCTL_STATE, &state) ||
        !sgx_load(s, hostctl + HOSTCTL_HWR, &hwr) || !sgx_load(s, index, &write) ||
        !sgx_load(s, index + 4, &read)) {
        qemu_log_mask(LOG_GUEST_ERROR, "s5l8950-sgx543: root block 0x%08x links unmapped\n", s->root);
        return;
    }
    /* the first kick after power up starts the microkernel, which the driver polls for */
    if (!(state & HOSTCTL_STATE_RUNNING)) {
        SGX543Item item = { .type = ITEM_START };

        *sgx_core0(s, SGX_USE_IDLE) = 0;
        sgx_submit(s, &item);
        ran = true;
        sgx_mmu_store(pd, hostctl + HOSTCTL_STATE, state | HOSTCTL_STATE_RUNNING);
    }
    if (hwr & HOSTCTL_HWR_PENDING) {
        sgx_mmu_store(pd, hostctl + HOSTCTL_HWR, hwr & ~HOSTCTL_HWR_PENDING);
    }
    write %= CMD_ENTRIES;
    read %= CMD_ENTRIES;
    while (read != write) {
        sgx_command(s, hostctl, ring + read * CMD_ENTRY_SIZE);
        read = (read + 1) % CMD_ENTRIES;
        ran = true;
    }
    sgx_mmu_store(pd, index + 4, read);
    if (!ran && qatomic_read(&s->blocked)) {
        SGX543Item item = { .type = ITEM_SCAN };

        sgx_submit(s, &item);
    }
}

static uint64_t sgx_read(void *opaque, hwaddr offset, unsigned size)
{
    S5L8950SGXState *s = opaque;
    uint32_t bank = offset / S5L8950_SGX_BANK_SIZE, reg = offset % S5L8950_SGX_BANK_SIZE;

    if (bank >= S5L8950_SGX_BANKS) {
        qemu_log_mask(LOG_GUEST_ERROR, "s5l8950-sgx543: read 0x%05" HWADDR_PRIx "\n", offset);
        return 0;
    }
    switch (reg) {
    case SGX_CLKGATESTATUS:
    case SGX_EVENT_KICK:
    case SGX_BIF_INT_STAT:
    case SGX_BIF_MEM_REQ_STAT:
        /* clocks are never gated and memory requests finish at once */
        return 0;
    case SGX_MASTER_CORE_ID:
        return bank == BANK_MASTER ? SGX_CORE_ID_VALUE : s->regs[bank][reg / 4];
    case SGX_CORE_ID:
        return bank == BANK_MASTER ? s->regs[bank][reg / 4] : SGX_CORE_ID_VALUE;
    case SGX_MASTER_CLKGATESTATUS2:
        return bank == BANK_MASTER ? 0 : s->regs[bank][reg / 4];
    case SGX_EVENT_STATUS:
        return s->event_status |
               ((s->event_status & *sgx_core0(s, SGX_EVENT_HOST_ENABLE)) ? SGX_EVENT_MASTER : 0);
    case SGX_EVENT_STATUS2:
        return s->event_status2;
    case SGX_USE_TASKS:
        /* the driver calls the microkernel hung when this stands still for two of its timer ticks (0x809b6108) */
        return s->tasks++;
    default:
        return s->regs[bank][reg / 4];
    }
}

static void sgx_store_reg(S5L8950SGXState *s, uint32_t bank, uint32_t reg, uint32_t value)
{
    s->regs[bank][reg / 4] = value;
    if (bank == BANK_BROADCAST) {
        for (int n = 0; n < S5L8950_SGX_CORES; n++) {
            s->regs[BANK_CORE(n)][reg / 4] = value;
        }
    }
}

static void sgx_write(void *opaque, hwaddr offset, uint64_t value, unsigned size)
{
    S5L8950SGXState *s = opaque;
    uint32_t bank = offset / S5L8950_SGX_BANK_SIZE, reg = offset % S5L8950_SGX_BANK_SIZE;

    /* the driver also sets up a fourth core, which this part does not have, on every start */
    if (bank >= S5L8950_SGX_BANKS) {
        return;
    }
    switch (reg) {
    case SGX_EVENT_STATUS:
    case SGX_EVENT_STATUS2:
        break;
    case SGX_EVENT_HOST_CLEAR:
        s->event_status &= ~value;
        sgx_update_irq(s);
        break;
    case SGX_EVENT_HOST_CLEAR2:
        s->event_status2 &= ~value;
        sgx_update_irq(s);
        break;
    case SGX_EVENT_HOST_ENABLE:
    case SGX_EVENT_HOST_ENABLE2:
        sgx_store_reg(s, bank, reg, value);
        sgx_update_irq(s);
        break;
    case SGX_EVENT_KICK:
        /* the microkernel runs on core 0 only */
        if ((value & 1) && (bank == BANK_CORE(0) || bank == BANK_BROADCAST)) {
            sgx_kick(s);
        }
        break;
    case SGX_SOFT_RESET:
    case SGX_BIF_DIR_LIST_BASE0:
        /* a reset or a new address space may move the shared structures */
        sgx_store_reg(s, bank, reg, value);
        s->root = 0;
        break;
    default:
        sgx_store_reg(s, bank, reg, value);
        break;
    }
}

static const MemoryRegionOps sgx_ops = {
    .read = sgx_read,
    .write = sgx_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = {
        .min_access_size = 4,
        .max_access_size = 4,
    },
};

static void sgx_reset_hold(Object *obj, ResetType type)
{
    S5L8950SGXState *s = S5L8950_SGX(obj);

    /* queued jobs belong to the guest that kicked them; they finish first, and their completion is dropped */
    sgx_worker_drain(&s->worker);
    sgx_worker_cancel(&s->worker);
    s->power_pending = false;
    s->jobs_pending = 0;
    memset(s->regs, 0, sizeof(s->regs));
    memset(s->channels, 0, sizeof(s->channels));
    s->event_status = 0;
    s->event_status2 = 0;
    s->root = 0;
    s->tasks = 0;
    s->kicks = 0;
    s->commands = 0;
    s->renders = 0;
    s->transfers = 0;
    s->stamps = 0;
    s->bad_packets = 0;
    s->blocked = 0;
    s->render_errors = 0;
    s->slow_renders = 0;
    s->draws = 0;
    s->draws_skipped = 0;
    s->render_us = 0;
    s->overlapped = 0;
    s->overlap_waits = 0;
    sgx_host_reset_counters(&s->host);
}

static void sgx_reset_exit(Object *obj, ResetType type)
{
    sgx_update_irq(S5L8950_SGX(obj));
}

static bool sgx_get_overlap(Object *obj, Error **errp)
{
    return qatomic_read(&S5L8950_SGX(obj)->overlap);
}

static void sgx_set_overlap(Object *obj, bool value, Error **errp)
{
    qatomic_set(&S5L8950_SGX(obj)->overlap, value);
}

static void sgx_init(Object *obj)
{
    S5L8950SGXState *s = S5L8950_SGX(obj);

    s->overlap = true;

    memory_region_init_io(&s->iomem, obj, &sgx_ops, s, TYPE_S5L8950_SGX, S5L8950_SGX_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->iomem);
    sysbus_init_irq(SYS_BUS_DEVICE(obj), &s->irq);
    object_property_add_uint32_ptr(obj, "root", &s->root, OBJ_PROP_FLAG_READ);
    object_property_add_uint32_ptr(obj, "kicks", &s->kicks, OBJ_PROP_FLAG_READ);
    object_property_add_uint32_ptr(obj, "commands", &s->commands, OBJ_PROP_FLAG_READ);
    object_property_add_uint32_ptr(obj, "renders", &s->renders, OBJ_PROP_FLAG_READ);
    object_property_add_uint32_ptr(obj, "transfers", &s->transfers, OBJ_PROP_FLAG_READ);
    object_property_add_uint32_ptr(obj, "stamps", &s->stamps, OBJ_PROP_FLAG_READ);
    object_property_add_uint32_ptr(obj, "bad-packets", &s->bad_packets, OBJ_PROP_FLAG_READ);
    object_property_add_uint32_ptr(obj, "blocked", &s->blocked, OBJ_PROP_FLAG_READ);
    object_property_add_uint32_ptr(obj, "jobs-pending", &s->jobs_pending, OBJ_PROP_FLAG_READ);
    object_property_add_uint32_ptr(obj, "render-errors", &s->render_errors, OBJ_PROP_FLAG_READ);
    object_property_add_uint32_ptr(obj, "draws", &s->draws, OBJ_PROP_FLAG_READ);
    object_property_add_uint32_ptr(obj, "draws-skipped", &s->draws_skipped, OBJ_PROP_FLAG_READ);
    object_property_add_uint64_ptr(obj, "render-us", &s->render_us, OBJ_PROP_FLAG_READ);
    object_property_add_uint32_ptr(obj, "overlapped", &s->overlapped, OBJ_PROP_FLAG_READ);
    object_property_add_uint32_ptr(obj, "overlap-waits", &s->overlap_waits, OBJ_PROP_FLAG_READ);
    object_property_add_bool(obj, "overlap", sgx_get_overlap, sgx_set_overlap);
    sgx_host_add_counters(&s->host, obj);
    object_property_add_uint32_ptr(obj, "dump-next", &s->dump_next, OBJ_PROP_FLAG_READWRITE);
}

static void sgx_realize(DeviceState *dev, Error **errp)
{
    S5L8950SGXState *s = S5L8950_SGX(dev);

    if (!sgx_host_open(&s->host, TYPE_S5L8950_SGX, errp)) {
        return;
    }
    if (s->render_async) {
        s->storing = g_new0(SGXPageSet, 1);
        sgx_worker_start(&s->worker, dev, sgx_run_item, sgx_items_finished, s);
        sgx_worker_start_finisher(&s->worker, sgx_complete_render);
    }
}

static void sgx_unrealize(DeviceState *dev)
{
    S5L8950SGXState *s = S5L8950_SGX(dev);

    sgx_worker_stop(&s->worker);
    g_clear_pointer(&s->storing, g_free);
    sgx_dump_close(&s->dump);
    sgx_host_close(&s->host);
}

/* a snapshot holds no queue, so every item has run before the state is taken */
static int sgx_pre_save(void *opaque)
{
    S5L8950SGXState *s = opaque;

    sgx_worker_drain(&s->worker);
    return 0;
}

static int sgx_post_load(void *opaque, int version_id)
{
    S5L8950SGXState *s = opaque;

    for (int i = 0; i < S5L8950_SGX_CHANNELS; i++) {
        if (s->channels[i].context && s->channels[i].kind != SGX543_RENDER &&
            s->channels[i].kind != SGX543_TRANSFER) {
            return -EINVAL;
        }
        s->channels[i].write %= JOB_RING_SIZE;
    }
    return 0;
}

static const VMStateDescription sgx_channel_vmstate = {
    .name = TYPE_S5L8950_SGX "-channel",
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32(context, SGX543Channel),
        VMSTATE_UINT32(kind, SGX543Channel),
        VMSTATE_UINT32(pd, SGX543Channel),
        VMSTATE_UINT32(write, SGX543Channel),
        VMSTATE_END_OF_LIST()
    },
};

static const VMStateDescription sgx_vmstate = {
    .name = TYPE_S5L8950_SGX,
    .version_id = 1,
    .minimum_version_id = 1,
    .pre_save = sgx_pre_save,
    .post_load = sgx_post_load,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32_2DARRAY(regs, S5L8950SGXState, S5L8950_SGX_BANKS, S5L8950_SGX_BANK_REGS),
        VMSTATE_UINT32(event_status, S5L8950SGXState),
        VMSTATE_UINT32(event_status2, S5L8950SGXState),
        VMSTATE_UINT32(root, S5L8950SGXState),
        VMSTATE_UINT32(tasks, S5L8950SGXState),
        VMSTATE_UINT32(blocked, S5L8950SGXState),
        VMSTATE_STRUCT_ARRAY(channels, S5L8950SGXState, S5L8950_SGX_CHANNELS, 1, sgx_channel_vmstate,
                             SGX543Channel),
        VMSTATE_END_OF_LIST()
    },
};

static const Property sgx_properties[] = {
    DEFINE_PROP_BOOL("render", S5L8950SGXState, render, true),
    /* host threads for a render, 0 to leave some cpus to the phone */
    DEFINE_PROP_UINT32("render-threads", S5L8950SGXState, render_threads, 0),
    DEFINE_PROP_BOOL("render-async", S5L8950SGXState, render_async, true),
    DEFINE_SGX_HOST_PROPERTIES(S5L8950SGXState, host),
    DEFINE_PROP_STRING("dump", S5L8950SGXState, dump.path),
    DEFINE_PROP_UINT32("dump-depth", S5L8950SGXState, dump.depth, 2),
    DEFINE_PROP_UINT32("dump-chase", S5L8950SGXState, dump.chase, 0x200),
};

static void sgx_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    ResettableClass *rc = RESETTABLE_CLASS(klass);

    rc->phases.hold = sgx_reset_hold;
    rc->phases.exit = sgx_reset_exit;
    dc->vmsd = &sgx_vmstate;
    dc->realize = sgx_realize;
    dc->unrealize = sgx_unrealize;
    dc->user_creatable = false;
    device_class_set_props(dc, sgx_properties);
}

static const TypeInfo sgx_info = {
    .name = TYPE_S5L8950_SGX,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(S5L8950SGXState),
    .instance_init = sgx_init,
    .class_init = sgx_class_init,
};

static void sgx_register_types(void)
{
    type_register_static(&sgx_info);
}

type_init(sgx_register_types)
