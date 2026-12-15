/*
 * fourscore s5l8930 powervr sgx535 graphics core
 *
 * the register layout is the one of the gpl sgx ddk (sgx535defs.h). apple's kext (IMGSGX535 63.24)
 * talks to a microkernel that runs on the core's usse; this model does not execute that program but
 * stands in for it at the level of its contract with the host, as reversed in docs/sgx535.md:
 *
 *   root block (page aligned, word 0 is its own device address)
 *     +0x04 host control block: word 0 bit 0 = microkernel running, word 1 bit 3 = powered down,
 *           +0x24 bit 0 = hardware recovery pending
 *     +0x08 command ring indices {write, read}, 8 bit values in 32 bit words
 *     +0x64 command ring, 256 entries of {handler, arg0, arg1, arg2, 0, 0, 0, 0}
 *   the kick page (EVENT_KICKER) is allocated right after these, so the root is found by scanning
 *   down from it, and the root's self pointer confirms the find.
 *
 * a kick (EVENT_KICK) drains the command ring. render and transfer commands point (arg2) at a
 * packet whose +0x0c/+0x10 words are the device addresses of a 64 kb packet ring and its
 * {write, read} indices; each packet carries stamp records {value, device address}. the value is the
 * stamp before the job (the kext captures fSubmitStamp - 1 and increments it afterwards), so a
 * finished job stores value + 1, like the pending and complete op counts of the gpl ddk. no drawing happens yet, so the records are applied at
 * once, which is what moves the kext's completed stamp forward. every kick then raises the
 * software event (EVENT_STATUS bit 14) on irq 47.
 *
 * render jobs also reference one of eight 0x1a0 byte command slots the kext rotates through. a slot
 * is marked busy (+0x19c = 1) when filled and the kext spins until the microkernel releases it; its
 * +0x94 word holds the device address of that busy word. a packet word that points at such a slot
 * (its +0x94 equals its own address + 0x19c) is therefore released by storing 0 there.
 *
 * with render-async (the default) the kick only takes the commands off the ring; renders, transfers and
 * power downs run in order on one worker thread, which completes each job (slots, stamps, ring index) when it
 * has been drawn and then raises the software event again, like the core finishing a job on its own time.
 * every command carries the mmu, code base and bif registers of its kick, so later register writes cannot
 * change a job that is already queued.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/error-report.h"
#include "qemu/log.h"
#include "qemu/main-loop.h"
#include "qemu/module.h"
#include "qemu/thread.h"
#include "qapi/error.h"
#include "qapi/visitor.h"
#include "migration/vmstate.h"
#include "system/address-spaces.h"
#include "hw/core/irq.h"
#include "hw/core/qdev-properties.h"
#include "hw/arm/s5l8930/sgx535.h"
#include "sgx/job.h"
#include "sgx/pbe.h"
#include "sgx/tex.h"
#ifdef CONFIG_SGX_VULKAN
#include "sgx/vk/vk-pixel.h"
#endif

#define SGX_CLKGATESTATUS       0x004
#define SGX_SOFT_RESET          0x080
#define SGX_EVENT_HOST_ENABLE2  0x110
#define SGX_EVENT_HOST_CLEAR2   0x114
#define SGX_EVENT_STATUS2       0x118
#define SGX_EVENT_STATUS        0x12c
#define SGX_EVENT_HOST_ENABLE   0x130
#define SGX_EVENT_HOST_CLEAR    0x134
/* apple's microkernel scratch register; it holds this pattern once the core has gone idle */
#define SGX_USE_IDLE            0xaa4
#define SGX_USE_IDLE_SIGNATURE  0xaaaaaaaau
#define SGX_USE_CODE_BASE0      0xa0c
#define SGX_EVENT_KICKER        0xac4
#define SGX_EVENT_KICK          0xac8
#define SGX_BIF_DIR_LIST_BASE0  S5L8930_SGX_DIR_LIST_BASE0
#define SGX_BIF_MEM_REQ_STAT    0xca8

#define SGX_EVENT_MASTER        (1u << 31)
#define SGX_EVENT_SW_EVENT      (1u << 14)

#define SGX_PAGE_SIZE           0x1000u
#define SGX_PAGE_MASK           (SGX_PAGE_SIZE - 1)
#define SGX_PDE_VALID           (1u << 0)
#define SGX_PDE_PAGE_SIZE_MASK  0xeu
#define SGX_PTE_VALID           (1u << 0)

/* root block words */
#define ROOT_SELF               0x00
#define ROOT_HOSTCTL            0x04
#define ROOT_CMD_INDEX          0x08
#define ROOT_CMD_RING           0x64
/* the kext allocates with this granularity, so candidate roots sit on it */
#define ROOT_ALIGN              0x100u
#define ROOT_SCAN_PAGES         32

/* host control block words */
#define HOSTCTL_STATE           0x00
#define HOSTCTL_STATE_RUNNING   (1u << 0)
#define HOSTCTL_POWER           0x04
#define HOSTCTL_POWER_DOWN_ACK  (1u << 3)
#define HOSTCTL_HWR             0x24
#define HOSTCTL_HWR_PENDING     (1u << 0)

#define CMD_ENTRIES             256
#define CMD_ENTRY_SIZE          32

/* handler selectors are microkernel code labels the kext stores at init; only their identity matters */
#define HANDLER_RENDER          0xf0
#define HANDLER_POWER_DOWN      0x83
#define HANDLER_TRANSFER        0xce
#define HANDLER_RECOVERY        0x132

/* words of the packet that arg2 of a render or transfer command points at */
#define JOB_RING_DATA           0x0c
#define JOB_RING_INDEX          0x10
#define JOB_RING_SIZE           0x10000u
#define JOB_RECORD_MAX          2

/* command slot words, see the header comment */
#define SLOT_RELEASE_PTR        0x94
#define SLOT_BUSY               0x19c

/* the largest frame the renderer accepts (the iphone 4 panel is 640 x 960) and how many failures are logged */
#define SGX_RENDER_MAX_DIM      2048u
#define SGX_RENDER_LOG_LIMIT    8
/* a render this long (microseconds) is logged with its time split, since longer ones make the kext call the core hung */
#define SGX_SLOW_RENDER_US      100000
/* decoded texture bytes kept between renders: a few screens of full size layers */
#define SGX_TEX_STORE_LIMIT     (256u << 20)

typedef struct SGXRingLayout {
    const char *name;
    uint32_t kind;
    /* packet word holding the packet's size in the ring */
    uint32_t size;
    /* packet word holding the number of stamp records, which follow it as {value, address} pairs */
    uint32_t count;
} SGXRingLayout;

static const SGXRingLayout sgx_render_ring = {
    "render", S5L8930_SGX_KIND_RENDER, 0x00, 0x90
};
static const SGXRingLayout sgx_transfer_ring = {
    "transfer", S5L8930_SGX_KIND_TRANSFER, 0x68, 0x70
};

/*
 * a job reads and writes guest memory in many small pieces (tile rows, texture levels, stream words), and each
 * would walk the two level page table again. the job keeps its translations in a direct mapped cache of words
 * {device page, valid bit, physical page}, single words so the render threads can share it without a lock
 */
#define SGX_TLB_ENTRIES 64
#define SGX_TLB_VALID   (1ull << 32)

static bool sgx_tlb_lookup(uint64_t *tlb, uint32_t dva, hwaddr *pa)
{
    uint64_t e = __atomic_load_n(&tlb[(dva >> 12) % SGX_TLB_ENTRIES], __ATOMIC_RELAXED);

    if ((e & SGX_TLB_VALID) && (uint32_t)(e >> 44) == dva >> 12) {
        *pa = (hwaddr)(e & 0xfffff) << 12 | (dva & SGX_PAGE_MASK);
        return true;
    }
    return false;
}

static void sgx_tlb_fill(uint64_t *tlb, uint32_t dva, hwaddr pa)
{
    uint64_t e = (uint64_t)(dva >> 12) << 44 | SGX_TLB_VALID | (pa >> 12 & 0xfffff);

    /* the cache packs 32 bit physical pages, which is all the soc's dram */
    if (pa >> 32 == 0) {
        __atomic_store_n(&tlb[(dva >> 12) % SGX_TLB_ENTRIES], e, __ATOMIC_RELAXED);
    }
}

/* a command as its kick found it, with the registers its job reads */
typedef struct SGXCommand {
    uint32_t handler, arg2, hostctl;
    uint32_t pd;
    /* the job ring's write index at the kick: packets past it came with a later kick and its registers */
    uint32_t ring_write;
    /* translations the job's memory accesses made, see sgx_tlb_lookup */
    uint64_t tlb[SGX_TLB_ENTRIES];
    uint32_t bases[SGX_CODE_BASES];
    uint32_t bif[SGX_BIF_TILES];
} SGXCommand;

static uint32_t sgx_pd(S5L8930SGXState *s)
{
    return s->regs[SGX_BIF_DIR_LIST_BASE0 / 4] & ~SGX_PAGE_MASK;
}

/* the mmu walk of a given page directory; the worker passes the one of its command's kick */
static bool sgx_translate_pd(uint32_t pd, uint32_t dva, hwaddr *pa)
{
    uint32_t pde, pte;
    MemTxResult res;

    if (!pd) {
        return false;
    }
    pde = address_space_ldl_le(&address_space_memory, pd + (dva >> 22) * 4,
                               MEMTXATTRS_UNSPECIFIED, &res);
    /* the kext only builds 4 kb page tables, so larger page sizes are treated as unmapped */
    if (res != MEMTX_OK || !(pde & SGX_PDE_VALID) || (pde & SGX_PDE_PAGE_SIZE_MASK)) {
        return false;
    }
    pte = address_space_ldl_le(&address_space_memory,
                               (pde & ~SGX_PAGE_MASK) + ((dva >> 12) & 0x3ff) * 4,
                               MEMTXATTRS_UNSPECIFIED, &res);
    if (res != MEMTX_OK || !(pte & SGX_PTE_VALID)) {
        return false;
    }
    *pa = (pte & ~SGX_PAGE_MASK) | (dva & SGX_PAGE_MASK);
    return true;
}

bool s5l8930_sgx_translate(S5L8930SGXState *s, uint32_t dva, hwaddr *pa)
{
    return sgx_translate_pd(sgx_pd(s), dva, pa);
}

static bool sgx_translate_cached(uint32_t pd, uint64_t *tlb, uint32_t dva, hwaddr *pa)
{
    if (!tlb) {
        return sgx_translate_pd(pd, dva, pa);
    }
    if (sgx_tlb_lookup(tlb, dva, pa)) {
        return true;
    }
    if (!sgx_translate_pd(pd, dva, pa)) {
        return false;
    }
    sgx_tlb_fill(tlb, dva, *pa);
    return true;
}

static uint32_t sgx_read_pd(uint32_t pd, uint64_t *tlb, uint32_t dva, void *buf, uint32_t len)
{
    uint32_t done = 0;

    while (done < len) {
        uint32_t chunk = MIN(len - done, SGX_PAGE_SIZE - ((dva + done) & SGX_PAGE_MASK));
        hwaddr pa;

        if (!sgx_translate_cached(pd, tlb, dva + done, &pa) ||
            address_space_read(&address_space_memory, pa, MEMTXATTRS_UNSPECIFIED,
                               (uint8_t *)buf + done, chunk) != MEMTX_OK) {
            break;
        }
        done += chunk;
    }
    return done;
}

uint32_t s5l8930_sgx_read(S5L8930SGXState *s, uint32_t dva, void *buf, uint32_t len)
{
    return sgx_read_pd(sgx_pd(s), NULL, dva, buf, len);
}

static uint32_t sgx_write_pd(uint32_t pd, uint64_t *tlb, uint32_t dva, const void *buf, uint32_t len)
{
    uint32_t done = 0;

    while (done < len) {
        uint32_t chunk = MIN(len - done, SGX_PAGE_SIZE - ((dva + done) & SGX_PAGE_MASK));
        hwaddr pa;

        if (!sgx_translate_cached(pd, tlb, dva + done, &pa) ||
            address_space_write(&address_space_memory, pa, MEMTXATTRS_UNSPECIFIED,
                                (const uint8_t *)buf + done, chunk) != MEMTX_OK) {
            break;
        }
        done += chunk;
    }
    return done;
}

uint32_t s5l8930_sgx_write(S5L8930SGXState *s, uint32_t dva, const void *buf, uint32_t len)
{
    return sgx_write_pd(sgx_pd(s), NULL, dva, buf, len);
}

static bool sgx_load_pd(uint32_t pd, uint32_t dva, uint32_t *value)
{
    hwaddr pa;
    MemTxResult res;

    if (!sgx_translate_pd(pd, dva, &pa)) {
        return false;
    }
    *value = address_space_ldl_le(&address_space_memory, pa, MEMTXATTRS_UNSPECIFIED, &res);
    return res == MEMTX_OK;
}

static bool sgx_store_pd(uint32_t pd, uint32_t dva, uint32_t value)
{
    hwaddr pa;
    MemTxResult res;

    if (!sgx_translate_pd(pd, dva, &pa)) {
        qemu_log_mask(LOG_GUEST_ERROR, "s5l8930-sgx535: store to unmapped device address 0x%08x\n",
                      dva);
        return false;
    }
    address_space_stl_le(&address_space_memory, pa, value, MEMTXATTRS_UNSPECIFIED, &res);
    return res == MEMTX_OK;
}

static bool sgx_load(S5L8930SGXState *s, uint32_t dva, uint32_t *value)
{
    return sgx_load_pd(sgx_pd(s), dva, value);
}

static bool sgx_store(S5L8930SGXState *s, uint32_t dva, uint32_t value)
{
    return sgx_store_pd(sgx_pd(s), dva, value);
}

static void sgx_update_irq(S5L8930SGXState *s)
{
    bool level = (s->event_status & s->regs[SGX_EVENT_HOST_ENABLE / 4]) ||
                 (s->event_status2 & s->regs[SGX_EVENT_HOST_ENABLE2 / 4]);

    qemu_set_irq(s->irq, level);
}

static bool sgx_root_valid(S5L8930SGXState *s, uint32_t root)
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

static bool sgx_find_root(S5L8930SGXState *s)
{
    uint32_t kick = s->regs[SGX_EVENT_KICKER / 4] & ~SGX_PAGE_MASK;

    if (s->root && sgx_root_valid(s, s->root)) {
        return true;
    }
    s->root = 0;
    for (uint32_t back = ROOT_ALIGN; back <= ROOT_SCAN_PAGES * SGX_PAGE_SIZE && back <= kick;
         back += ROOT_ALIGN) {
        if (sgx_root_valid(s, kick - back)) {
            s->root = kick - back;
            return true;
        }
    }
    return false;
}

static bool sgx_mem_read_cb(void *opaque, uint32_t dva, void *buf, size_t len)
{
    SGXCommand *c = opaque;

    return len <= UINT32_MAX && sgx_read_pd(c->pd, c->tlb, dva, buf, len) == len;
}

static bool sgx_mem_write_cb(void *opaque, uint32_t dva, const void *buf, size_t len)
{
    SGXCommand *c = opaque;

    return len <= UINT32_MAX && sgx_write_pd(c->pd, c->tlb, dva, buf, len) == len;
}

static void sgx_render_failed(S5L8930SGXState *s, const char *why)
{
    s->render_errors++;
    /* a broken scene repeats every frame, so only the first few are worth a log line */
    if (s->render_errors <= SGX_RENDER_LOG_LIMIT) {
        qemu_log_mask(LOG_GUEST_ERROR, "s5l8930-sgx535: render %u: %s\n", s->renders, why);
    }
}

/*
 * a render that holds the worker long enough for the kext to call the core hung, with where its time went,
 * so a stall can be traced to the stage (and the device) that caused it
 */
static void sgx_note_slow_render(S5L8930SGXState *s, const SGXRenderJob *job, const SGXRenderStats *st,
                                 int64_t us)
{
    if (us < SGX_SLOW_RENDER_US || s->slow_renders++ >= SGX_RENDER_LOG_LIMIT) {
        return;
    }
    info_report("s5l8930-sgx535: render %u took %" PRId64 " ms on a %ux%u target: front %" PRIu64
                " pixel %" PRIu64 " (gpu %" PRIu64 ": plan %" PRIu64 " save %" PRIu64 " copy %" PRIu64
                " wait %" PRIu64 ") io %" PRIu64 " ms; %u draws, %u on the gpu, %u fallback, %u reruns, "
                "%u pixels",
                s->renders, us / 1000, sgx_job_frame_width(job), sgx_job_frame_height(job),
                st->front_us / 1000, st->pixel_us / 1000, st->gpu_us / 1000, st->plan_us / 1000,
                st->save_us / 1000, st->copy_us / 1000, st->wait_us / 1000, st->io_us / 1000, st->draws,
                st->gpu_draws, st->cpu_fallback_draws, st->gpu_reruns, st->pixels);
}

/*
 * draws a render or transfer packet into its target surface with the software renderer. the job completes
 * either way: a packet that cannot be drawn only costs the picture, never the guest's stamps.
 */
static void sgx_render_packet(S5L8930SGXState *s, SGXCommand *c, uint32_t packet, int kind)
{
    SGXMem mem = { .opaque = c, .read = sgx_mem_read_cb, .write = sgx_mem_write_cb };
    SGXRenderJob job;
    SGXRenderStats stats;
    const char *why;
    bool ended, ok;
    int64_t start = g_get_monotonic_time();

    if (!s->render) {
        return;
    }
    ok = kind == S5L8930_SGX_KIND_RENDER ? sgx_job_from_packet(&mem, packet, c->bases, &job)
                                         : sgx_job_from_transfer(&mem, packet, c->bases, &job);
    if (!ok) {
        sgx_render_failed(s, kind == S5L8930_SGX_KIND_RENDER ? "no vdm stream or end of tile state"
                                                             : "transfer without objects or end of tile state");
        return;
    }
    job.threads = s->render_threads;
    job.gpu = s->gpu;
    job.texstore = s->texstore;
    memcpy(job.bif, c->bif, sizeof(job.bif));
    if (sgx_job_frame_width(&job) > SGX_RENDER_MAX_DIM || sgx_job_frame_height(&job) > SGX_RENDER_MAX_DIM) {
        sgx_render_failed(s, "implausible frame size");
        return;
    }
    ok = sgx_job_execute(&job, &mem, &stats, &ended, &why);
    s->draws += stats.draws;
    s->draws_skipped += stats.skipped_draws;
    if (!ok) {
        sgx_render_failed(s, why);
    } else if (!ended || stats.errors) {
        sgx_render_failed(s, stats.errors ? stats.last_error : "vdm stream not walked to its end");
    }
    sgx_note_slow_render(s, &job, &stats, g_get_monotonic_time() - start);
    s->render_us += g_get_monotonic_time() - start;
    s->gpu_us += stats.gpu_us;
    s->front_us += stats.front_us;
    s->io_us += stats.io_us;
    s->gpu_draws += stats.gpu_draws;
    s->cpu_fallback_draws += stats.cpu_fallback_draws;
    s->cpu_unsupported_draws += stats.cpu_unsupported_draws;
    s->gpu_reruns += stats.gpu_reruns;
}

static void sgx_apply_records(S5L8930SGXState *s, const SGXCommand *c, uint32_t packet,
                              const SGXRingLayout *layout)
{
    uint32_t count, value, addr;

    if (!sgx_load_pd(c->pd, packet + layout->count, &count)) {
        return;
    }
    if (count > JOB_RECORD_MAX) {
        qemu_log_mask(LOG_GUEST_ERROR, "s5l8930-sgx535: %s packet with %u stamp records\n",
                      layout->name, count);
        count = JOB_RECORD_MAX;
    }
    for (uint32_t i = 0; i < count; i++) {
        uint32_t rec = packet + layout->count + 4 + i * 8;

        if (sgx_load_pd(c->pd, rec, &value) && sgx_load_pd(c->pd, rec + 4, &addr) &&
            sgx_store_pd(c->pd, addr, value + 1)) {
            s->stamps++;
        }
    }
}

/* releases every command slot a finished packet points at */
static void sgx_release_slots(S5L8930SGXState *s, const SGXCommand *c, uint32_t packet, uint32_t size)
{
    uint32_t word, link;

    for (uint32_t off = 0; off < size; off += 4) {
        if (!sgx_load_pd(c->pd, packet + off, &word) || !word || (word & 3) ||
            !sgx_load_pd(c->pd, word + SLOT_RELEASE_PTR, &link) || link != word + SLOT_BUSY) {
            continue;
        }
        if (sgx_store_pd(c->pd, link, 0)) {
            s->slots++;
        }
    }
}

/* consumes every packet the host has queued on a job ring, completing each one */
static void sgx_drain_job_ring(S5L8930SGXState *s, SGXCommand *c, const SGXRingLayout *layout)
{
    uint32_t job = c->arg2, data, index, write, read, size;

    if (!sgx_load_pd(c->pd, job + JOB_RING_DATA, &data) || !sgx_load_pd(c->pd, job + JOB_RING_INDEX, &index) ||
        !sgx_load_pd(c->pd, index + 4, &read)) {
        qemu_log_mask(LOG_GUEST_ERROR, "s5l8930-sgx535: %s job 0x%08x not mapped\n",
                      layout->name, job);
        return;
    }
    write = c->ring_write % JOB_RING_SIZE;
    read %= JOB_RING_SIZE;
    /* a packet never wraps, so every step moves forward; the bound only stops a corrupt ring */
    for (unsigned n = 0; read != write && n < JOB_RING_SIZE / 4; n++) {
        uint32_t packet = data + read;

        if (!sgx_load_pd(c->pd, packet + layout->size, &size) || !size || size % 4 ||
            size > JOB_RING_SIZE - read) {
            qemu_log_mask(LOG_GUEST_ERROR, "s5l8930-sgx535: %s ring packet at 0x%04x size 0x%x\n",
                          layout->name, read, size);
            read = write;
            break;
        }
        if (layout->kind == S5L8930_SGX_KIND_RENDER) {
            s->renders++;
        } else {
            s->transfers++;
        }
        /* captured before completion, while slots and records still hold the host's values (the dump turns
         * the worker off, so this runs on the kick with the registers it snapshots) */
        s5l8930_sgx_dump_packet(s, layout->kind, packet, size);
        sgx_render_packet(s, c, packet, layout->kind);
        sgx_release_slots(s, c, packet, size);
        sgx_apply_records(s, c, packet, layout);
        read = (read + size) % JOB_RING_SIZE;
    }
    sgx_store_pd(c->pd, index + 4, read);
}

/* the host waits for the power down acknowledge bit, then for the idle signature; runs under the bql */
static void sgx_power_down_ack(S5L8930SGXState *s, const SGXCommand *c)
{
    uint32_t power = 0;

    sgx_load_pd(c->pd, c->hostctl + HOSTCTL_POWER, &power);
    sgx_store_pd(c->pd, c->hostctl + HOSTCTL_POWER, power | HOSTCTL_POWER_DOWN_ACK);
    s->regs[SGX_USE_IDLE / 4] = SGX_USE_IDLE_SIGNATURE;
}

/* runs a queued command to its end; on the worker a power down only hands its acknowledge to the bh */
static void sgx_command_run(S5L8930SGXState *s, SGXCommand *c, bool worker)
{
    switch (c->handler) {
    case HANDLER_RENDER:
        sgx_drain_job_ring(s, c, &sgx_render_ring);
        break;
    case HANDLER_TRANSFER:
        sgx_drain_job_ring(s, c, &sgx_transfer_ring);
        break;
    case HANDLER_POWER_DOWN:
        if (worker) {
            qemu_mutex_lock(&s->q_lock);
            s->power_pd = c->pd;
            s->power_hostctl = c->hostctl;
            s->power_pending = true;
            qemu_mutex_unlock(&s->q_lock);
        } else {
            sgx_power_down_ack(s, c);
        }
        break;
    }
}

/* completions of the worker, under the bql: the power down acknowledge and the software event */
static void sgx_done_bh(void *opaque)
{
    S5L8930SGXState *s = opaque;
    SGXCommand power = { .handler = HANDLER_POWER_DOWN };
    bool pending;
    uint32_t done;

    qemu_mutex_lock(&s->q_lock);
    pending = s->power_pending;
    power.pd = s->power_pd;
    power.hostctl = s->power_hostctl;
    s->power_pending = false;
    done = s->q_done;
    s->q_done = 0;
    qemu_mutex_unlock(&s->q_lock);
    if (pending) {
        sgx_power_down_ack(s, &power);
    }
    s->jobs_pending -= MIN(done, s->jobs_pending);
    s->event_status |= SGX_EVENT_SW_EVENT;
    sgx_update_irq(s);
}

static void *sgx_worker(void *opaque)
{
    S5L8930SGXState *s = opaque;

    qemu_mutex_lock(&s->q_lock);
    for (;;) {
        SGXCommand *c;

        while (g_queue_is_empty(s->q) && !s->q_quit) {
            qemu_cond_wait(&s->q_work, &s->q_lock);
        }
        /* a quit still finishes what was queued, so no job is left half done */
        if (g_queue_is_empty(s->q)) {
            break;
        }
        c = g_queue_pop_head(s->q);
        s->q_running = true;
        qemu_mutex_unlock(&s->q_lock);
        sgx_command_run(s, c, true);
        g_free(c);
        qemu_mutex_lock(&s->q_lock);
        s->q_running = false;
        s->q_done++;
        if (g_queue_is_empty(s->q)) {
            qemu_cond_broadcast(&s->q_idle);
        }
        qemu_bh_schedule(s->done_bh);
    }
    qemu_mutex_unlock(&s->q_lock);
    return NULL;
}

/*
 * waits until the worker has finished every queued command. the bql is let go meanwhile, since a job that
 * touches mmio (only a broken guest mapping does) takes it
 */
static void sgx_async_drain(S5L8930SGXState *s)
{
    bool locked;

    if (!s->worker_started) {
        return;
    }
    locked = bql_locked();
    if (locked) {
        bql_unlock();
    }
    qemu_mutex_lock(&s->q_lock);
    while (!g_queue_is_empty(s->q) || s->q_running) {
        qemu_cond_wait(&s->q_idle, &s->q_lock);
    }
    qemu_mutex_unlock(&s->q_lock);
    if (locked) {
        bql_lock();
    }
}

static void sgx_command(S5L8930SGXState *s, uint32_t hostctl, uint32_t entry)
{
    SGXCommand c = { .hostctl = hostctl, .pd = sgx_pd(s) };

    if (!sgx_load(s, entry, &c.handler) || !sgx_load(s, entry + 12, &c.arg2)) {
        return;
    }
    s->commands++;
    switch (c.handler) {
    case HANDLER_RENDER:
    case HANDLER_TRANSFER:
    case HANDLER_POWER_DOWN:
        if (c.handler != HANDLER_POWER_DOWN) {
            uint32_t index;

            if (!sgx_load(s, c.arg2 + JOB_RING_INDEX, &index) || !sgx_load(s, index, &c.ring_write)) {
                qemu_log_mask(LOG_GUEST_ERROR, "s5l8930-sgx535: job 0x%08x not mapped\n", c.arg2);
                break;
            }
        }
        for (int i = 0; i < SGX_CODE_BASES; i++) {
            c.bases[i] = s->regs[SGX_USE_CODE_BASE0 / 4 + i];
        }
        for (int i = 0; i < SGX_BIF_TILES; i++) {
            c.bif[i] = s->regs[SGX_BIF_TILE0_REG / 4 + i];
        }
        if (!s->worker_started) {
            sgx_command_run(s, &c, false);
            break;
        }
        s->jobs_pending++;
        qemu_mutex_lock(&s->q_lock);
        g_queue_push_tail(s->q, g_memdup2(&c, sizeof(c)));
        qemu_cond_signal(&s->q_work);
        qemu_mutex_unlock(&s->q_lock);
        break;
    case HANDLER_RECOVERY:
        /* nothing was lost, since every job completes after it is kicked */
        break;
    default:
        qemu_log_mask(LOG_UNIMP, "s5l8930-sgx535: command handler 0x%x\n", c.handler);
        break;
    }
}

static void sgx_kick(S5L8930SGXState *s)
{
    uint32_t hostctl, index, ring, state, hwr, write, read;

    s->kicks++;
    if (!sgx_find_root(s)) {
        qemu_log_mask(LOG_GUEST_ERROR, "s5l8930-sgx535: kick without a root block below 0x%08x\n",
                      s->regs[SGX_EVENT_KICKER / 4]);
        return;
    }
    if (!sgx_load(s, s->root + ROOT_HOSTCTL, &hostctl) ||
        !sgx_load(s, s->root + ROOT_CMD_INDEX, &index) ||
        !sgx_load(s, s->root + ROOT_CMD_RING, &ring) ||
        !sgx_load(s, hostctl + HOSTCTL_STATE, &state) || !sgx_load(s, hostctl + HOSTCTL_HWR, &hwr) ||
        !sgx_load(s, index, &write) || !sgx_load(s, index + 4, &read)) {
        qemu_log_mask(LOG_GUEST_ERROR, "s5l8930-sgx535: root block 0x%08x links unmapped\n",
                      s->root);
        return;
    }
    /* the first kick after power up boots the microkernel, which the host polls for */
    if (!(state & HOSTCTL_STATE_RUNNING)) {
        s->regs[SGX_USE_IDLE / 4] = 0;
        sgx_store(s, hostctl + HOSTCTL_STATE, state | HOSTCTL_STATE_RUNNING);
    }
    if (hwr & HOSTCTL_HWR_PENDING) {
        sgx_store(s, hostctl + HOSTCTL_HWR, hwr & ~HOSTCTL_HWR_PENDING);
    }
    write %= CMD_ENTRIES;
    read %= CMD_ENTRIES;
    while (read != write) {
        sgx_command(s, hostctl, ring + read * CMD_ENTRY_SIZE);
        read = (read + 1) % CMD_ENTRIES;
    }
    sgx_store(s, index + 4, read);
    s->event_status |= SGX_EVENT_SW_EVENT;
    sgx_update_irq(s);
}

static uint64_t sgx_read(void *opaque, hwaddr offset, unsigned size)
{
    S5L8930SGXState *s = opaque;

    switch (offset) {
    case SGX_CLKGATESTATUS:
    case SGX_BIF_MEM_REQ_STAT:
    case SGX_EVENT_KICK:
        /* clocks are never gated and memory requests finish at once */
        return 0;
    case SGX_EVENT_STATUS:
        return s->event_status |
               ((s->event_status & s->regs[SGX_EVENT_HOST_ENABLE / 4]) ? SGX_EVENT_MASTER : 0);
    case SGX_EVENT_STATUS2:
        return s->event_status2;
    default:
        return s->regs[offset / 4];
    }
}

static void sgx_write(void *opaque, hwaddr offset, uint64_t value, unsigned size)
{
    S5L8930SGXState *s = opaque;

    switch (offset) {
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
        s->regs[offset / 4] = value;
        sgx_update_irq(s);
        break;
    case SGX_EVENT_KICK:
        if (value & 1) {
            sgx_kick(s);
        }
        break;
    case SGX_SOFT_RESET:
    case SGX_BIF_DIR_LIST_BASE0:
        /* a reset or a new address space may move the shared structures */
        s->regs[offset / 4] = value;
        s->root = 0;
        break;
    default:
        s->regs[offset / 4] = value;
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
    S5L8930SGXState *s = S5L8930_SGX(obj);

    /* queued jobs belong to the guest that kicked them; they finish first, and their completion is dropped */
    sgx_async_drain(s);
    if (s->done_bh) {
        qemu_bh_cancel(s->done_bh);
    }
    s->power_pending = false;
    s->q_done = 0;
    s->jobs_pending = 0;
    memset(s->regs, 0, sizeof(s->regs));
    s->event_status = 0;
    s->event_status2 = 0;
    s->root = 0;
    s->kicks = 0;
    s->commands = 0;
    s->stamps = 0;
    s->slots = 0;
    s->renders = 0;
    s->transfers = 0;
    s->draws = 0;
    s->draws_skipped = 0;
    s->render_errors = 0;
    s->slow_renders = 0;
    s->render_us = 0;
    s->gpu_us = 0;
    s->front_us = 0;
    s->io_us = 0;
    s->gpu_draws = 0;
    s->cpu_fallback_draws = 0;
    s->cpu_unsupported_draws = 0;
    s->gpu_reruns = 0;
}

static void sgx_reset_exit(Object *obj, ResetType type)
{
    sgx_update_irq(S5L8930_SGX(obj));
}

/* the gpu's fragment program pipelines as ready/failed/pending, empty without a gpu pixel stage */
static void sgx_get_gpu_programs(Object *obj, Visitor *v, const char *name, void *opaque, Error **errp)
{
    S5L8930SGXState *s = S5L8930_SGX(obj);
    g_autofree char *text = NULL;

#ifdef CONFIG_SGX_VULKAN
    if (s->gpu) {
        uint32_t ready, failed, pending;

        sgx_vk_pixel_compile_counts(s->gpu, &ready, &failed, &pending);
        text = g_strdup_printf("%u/%u/%u", ready, failed, pending);
    }
#endif
    if (!text) {
        text = g_strdup("");
    }
    visit_type_str(v, name, &text, errp);
}

/* texture decodes the store saved and decodes it made, as hits/misses */
static void sgx_get_texture_decodes(Object *obj, Visitor *v, const char *name, void *opaque, Error **errp)
{
    S5L8930SGXState *s = S5L8930_SGX(obj);
    uint64_t hits = 0, misses = 0;
    g_autofree char *text = NULL;

    if (s->texstore) {
        sgx_tex_store_counts(s->texstore, &hits, &misses);
    }
    text = g_strdup_printf("%" PRIu64 "/%" PRIu64, hits, misses);
    visit_type_str(v, name, &text, errp);
}

static void sgx_init(Object *obj)
{
    S5L8930SGXState *s = S5L8930_SGX(obj);

    memory_region_init_io(&s->iomem, obj, &sgx_ops, s, TYPE_S5L8930_SGX, S5L8930_SGX_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->iomem);
    sysbus_init_irq(SYS_BUS_DEVICE(obj), &s->irq);
    object_property_add_uint32_ptr(obj, "kicks", &s->kicks, OBJ_PROP_FLAG_READ);
    object_property_add_uint32_ptr(obj, "commands", &s->commands, OBJ_PROP_FLAG_READ);
    object_property_add_uint32_ptr(obj, "stamps", &s->stamps, OBJ_PROP_FLAG_READ);
    object_property_add_uint32_ptr(obj, "slots", &s->slots, OBJ_PROP_FLAG_READ);
    object_property_add_uint32_ptr(obj, "renders", &s->renders, OBJ_PROP_FLAG_READ);
    object_property_add_uint32_ptr(obj, "transfers", &s->transfers, OBJ_PROP_FLAG_READ);
    object_property_add_uint32_ptr(obj, "root", &s->root, OBJ_PROP_FLAG_READ);
    object_property_add_uint32_ptr(obj, "draws", &s->draws, OBJ_PROP_FLAG_READ);
    object_property_add_uint32_ptr(obj, "draws-skipped", &s->draws_skipped, OBJ_PROP_FLAG_READ);
    object_property_add_uint32_ptr(obj, "render-errors", &s->render_errors, OBJ_PROP_FLAG_READ);
    object_property_add_uint64_ptr(obj, "render-us", &s->render_us, OBJ_PROP_FLAG_READ);
    object_property_add_uint64_ptr(obj, "gpu-us", &s->gpu_us, OBJ_PROP_FLAG_READ);
    object_property_add_uint64_ptr(obj, "front-us", &s->front_us, OBJ_PROP_FLAG_READ);
    object_property_add_uint64_ptr(obj, "io-us", &s->io_us, OBJ_PROP_FLAG_READ);
    object_property_add_uint32_ptr(obj, "gpu-draws", &s->gpu_draws, OBJ_PROP_FLAG_READ);
    object_property_add_uint32_ptr(obj, "cpu-fallback-draws", &s->cpu_fallback_draws, OBJ_PROP_FLAG_READ);
    object_property_add_uint32_ptr(obj, "cpu-unsupported-draws", &s->cpu_unsupported_draws, OBJ_PROP_FLAG_READ);
    object_property_add_uint32_ptr(obj, "gpu-reruns", &s->gpu_reruns, OBJ_PROP_FLAG_READ);
    object_property_add_uint32_ptr(obj, "jobs-pending", &s->jobs_pending, OBJ_PROP_FLAG_READ);
    object_property_add(obj, "gpu-programs", "string", sgx_get_gpu_programs, NULL, NULL, NULL);
    object_property_add(obj, "texture-decodes", "string", sgx_get_texture_decodes, NULL, NULL, NULL);
}

/* opens the gpu pixel stage when asked for; without a usable device the renders stay on the cpu */
static bool sgx_open_renderer(S5L8930SGXState *s, Error **errp)
{
    if (!s->renderer || strcmp(s->renderer, "cpu") == 0) {
        return true;
    }
    if (strcmp(s->renderer, "vulkan") != 0) {
        error_setg(errp, "s5l8930-sgx535: renderer must be cpu or vulkan, not \"%s\"", s->renderer);
        return false;
    }
#ifdef CONFIG_SGX_VULKAN
    char err[256];

    s->gpu = sgx_vk_pixel_new(s->render_device, s->render_cache, err, sizeof(err));
    if (s->gpu) {
        info_report("s5l8930-sgx535: gpu pixel stage on %s", sgx_vk_pixel_device(s->gpu));
    } else {
        warn_report("s5l8930-sgx535: no gpu pixel stage (%s), rendering on the cpu", err);
    }
#else
    warn_report("s5l8930-sgx535: built without vulkan and shaderc, rendering on the cpu");
#endif
    return true;
}

static void sgx_realize(DeviceState *dev, Error **errp)
{
    S5L8930SGXState *s = S5L8930_SGX(dev);

    if (!sgx_open_renderer(s, errp)) {
        return;
    }
    s->texstore = sgx_tex_store_new(SGX_TEX_STORE_LIMIT);
    /* the packet capture reads the registers at the moment of each packet, so it keeps jobs on the kick */
    if (!s->render_async || s->dump_path) {
        return;
    }
    qemu_mutex_init(&s->q_lock);
    qemu_cond_init(&s->q_work);
    qemu_cond_init(&s->q_idle);
    s->q = g_queue_new();
    s->done_bh = qemu_bh_new_guarded(sgx_done_bh, s, &dev->mem_reentrancy_guard);
    qemu_thread_create(&s->worker, "sgx-render", sgx_worker, s, QEMU_THREAD_JOINABLE);
    s->worker_started = true;
}

/* a snapshot holds no queue, so every kicked job is complete in guest memory before the state is taken */
static int sgx_pre_save(void *opaque)
{
    sgx_async_drain(opaque);
    return 0;
}

static const VMStateDescription sgx_vmstate = {
    .name = TYPE_S5L8930_SGX,
    .version_id = 3,
    .minimum_version_id = 3,
    .pre_save = sgx_pre_save,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32_ARRAY(regs, S5L8930SGXState, S5L8930_SGX_REGS),
        VMSTATE_UINT32(event_status, S5L8930SGXState),
        VMSTATE_UINT32(event_status2, S5L8930SGXState),
        VMSTATE_UINT32(root, S5L8930SGXState),
        VMSTATE_UINT32(kicks, S5L8930SGXState),
        VMSTATE_UINT32(commands, S5L8930SGXState),
        VMSTATE_UINT32(stamps, S5L8930SGXState),
        VMSTATE_UINT32(slots, S5L8930SGXState),
        VMSTATE_UINT32(renders, S5L8930SGXState),
        VMSTATE_UINT32(transfers, S5L8930SGXState),
        VMSTATE_UINT32(draws, S5L8930SGXState),
        VMSTATE_UINT32(draws_skipped, S5L8930SGXState),
        VMSTATE_UINT32(render_errors, S5L8930SGXState),
        VMSTATE_UINT64(render_us, S5L8930SGXState),
        VMSTATE_END_OF_LIST()
    },
};

static void sgx_unrealize(DeviceState *dev)
{
    S5L8930SGXState *s = S5L8930_SGX(dev);

    if (s->worker_started) {
        qemu_mutex_lock(&s->q_lock);
        s->q_quit = true;
        qemu_cond_signal(&s->q_work);
        qemu_mutex_unlock(&s->q_lock);
        qemu_thread_join(&s->worker);
        s->worker_started = false;
        g_clear_pointer(&s->done_bh, qemu_bh_delete);
        g_queue_free(s->q);
        s->q = NULL;
        qemu_cond_destroy(&s->q_work);
        qemu_cond_destroy(&s->q_idle);
        qemu_mutex_destroy(&s->q_lock);
    }
    s5l8930_sgx_dump_close(s);
    sgx_tex_store_free(s->texstore);
    s->texstore = NULL;
#ifdef CONFIG_SGX_VULKAN
    sgx_vk_pixel_free(s->gpu);
#endif
    s->gpu = NULL;
}

static const Property sgx_properties[] = {
    DEFINE_PROP_STRING("dump", S5L8930SGXState, dump_path),
    /* pointer levels followed from each packet, and bytes captured per pointer target */
    DEFINE_PROP_UINT32("dump-depth", S5L8930SGXState, dump_depth, 2),
    DEFINE_PROP_UINT32("dump-chase", S5L8930SGXState, dump_chase, 0x200),
    /* every n'th render (counted from 1) also gets a snapshot of all mapped pages; 0 = never */
    DEFINE_PROP_UINT32("dump-full", S5L8930SGXState, dump_full, 0),
    DEFINE_PROP_UINT32("dump-full-min", S5L8930SGXState, dump_full_min, 0),
    /* draws every render packet with the software renderer; off completes jobs without pixels */
    DEFINE_PROP_BOOL("render", S5L8930SGXState, render, true),
    /* worker threads of the pixel stage, 0 = one per host cpu */
    DEFINE_PROP_UINT32("render-threads", S5L8930SGXState, render_threads, 0),
    /* runs kicked jobs on a worker thread that completes them later, instead of inside the guest's kick */
    DEFINE_PROP_BOOL("render-async", S5L8930SGXState, render_async, true),
    /* cpu or vulkan: the gpu pixel stage, with draws whose pipeline is still compiling left to the cpu. the cpu
     * stays the default until the gpu stage has been checked live */
    DEFINE_PROP_STRING("renderer", S5L8930SGXState, renderer),
    DEFINE_PROP_STRING("render-device", S5L8930SGXState, render_device),
    DEFINE_PROP_STRING("render-cache", S5L8930SGXState, render_cache),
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
    .name = TYPE_S5L8930_SGX,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(S5L8930SGXState),
    .instance_init = sgx_init,
    .class_init = sgx_class_init,
};

static void sgx_register_types(void)
{
    type_register_static(&sgx_info);
}

type_init(sgx_register_types)
