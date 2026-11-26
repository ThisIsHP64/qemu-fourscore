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
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/error-report.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "qapi/error.h"
#include "qapi/visitor.h"
#include "migration/vmstate.h"
#include "system/address-spaces.h"
#include "hw/core/irq.h"
#include "hw/core/qdev-properties.h"
#include "hw/arm/s5l8930/sgx535.h"
#include "sgx/job.h"
#include "sgx/pbe.h"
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

bool s5l8930_sgx_translate(S5L8930SGXState *s, uint32_t dva, hwaddr *pa)
{
    uint32_t pd = s->regs[SGX_BIF_DIR_LIST_BASE0 / 4] & ~SGX_PAGE_MASK;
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

uint32_t s5l8930_sgx_read(S5L8930SGXState *s, uint32_t dva, void *buf, uint32_t len)
{
    uint32_t done = 0;

    while (done < len) {
        uint32_t chunk = MIN(len - done, SGX_PAGE_SIZE - ((dva + done) & SGX_PAGE_MASK));
        hwaddr pa;

        if (!s5l8930_sgx_translate(s, dva + done, &pa) ||
            address_space_read(&address_space_memory, pa, MEMTXATTRS_UNSPECIFIED,
                               (uint8_t *)buf + done, chunk) != MEMTX_OK) {
            break;
        }
        done += chunk;
    }
    return done;
}

uint32_t s5l8930_sgx_write(S5L8930SGXState *s, uint32_t dva, const void *buf, uint32_t len)
{
    uint32_t done = 0;

    while (done < len) {
        uint32_t chunk = MIN(len - done, SGX_PAGE_SIZE - ((dva + done) & SGX_PAGE_MASK));
        hwaddr pa;

        if (!s5l8930_sgx_translate(s, dva + done, &pa) ||
            address_space_write(&address_space_memory, pa, MEMTXATTRS_UNSPECIFIED,
                                (const uint8_t *)buf + done, chunk) != MEMTX_OK) {
            break;
        }
        done += chunk;
    }
    return done;
}

static bool sgx_load(S5L8930SGXState *s, uint32_t dva, uint32_t *value)
{
    hwaddr pa;
    MemTxResult res;

    if (!s5l8930_sgx_translate(s, dva, &pa)) {
        return false;
    }
    *value = address_space_ldl_le(&address_space_memory, pa, MEMTXATTRS_UNSPECIFIED, &res);
    return res == MEMTX_OK;
}

static bool sgx_store(S5L8930SGXState *s, uint32_t dva, uint32_t value)
{
    hwaddr pa;
    MemTxResult res;

    if (!s5l8930_sgx_translate(s, dva, &pa)) {
        qemu_log_mask(LOG_GUEST_ERROR, "s5l8930-sgx535: store to unmapped device address 0x%08x\n",
                      dva);
        return false;
    }
    address_space_stl_le(&address_space_memory, pa, value, MEMTXATTRS_UNSPECIFIED, &res);
    return res == MEMTX_OK;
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
    return len <= UINT32_MAX && s5l8930_sgx_read(opaque, dva, buf, len) == len;
}

static bool sgx_mem_write_cb(void *opaque, uint32_t dva, const void *buf, size_t len)
{
    return len <= UINT32_MAX && s5l8930_sgx_write(opaque, dva, buf, len) == len;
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
 * draws a render or transfer packet into its target surface with the software renderer. the job completes
 * either way: a packet that cannot be drawn only costs the picture, never the guest's stamps.
 */
static void sgx_render_packet(S5L8930SGXState *s, uint32_t packet, int kind)
{
    SGXMem mem = { .opaque = s, .read = sgx_mem_read_cb, .write = sgx_mem_write_cb };
    uint32_t bases[SGX_CODE_BASES];
    SGXRenderJob job;
    SGXRenderStats stats;
    const char *why;
    bool ended, ok;
    int64_t start = g_get_monotonic_time();

    if (!s->render) {
        return;
    }
    for (int i = 0; i < SGX_CODE_BASES; i++) {
        bases[i] = s->regs[SGX_USE_CODE_BASE0 / 4 + i];
    }
    ok = kind == S5L8930_SGX_KIND_RENDER ? sgx_job_from_packet(&mem, packet, bases, &job)
                                         : sgx_job_from_transfer(&mem, packet, bases, &job);
    if (!ok) {
        sgx_render_failed(s, kind == S5L8930_SGX_KIND_RENDER ? "no vdm stream or end of tile state"
                                                             : "transfer without objects or end of tile state");
        return;
    }
    job.threads = s->render_threads;
    job.gpu = s->gpu;
    for (int i = 0; i < SGX_BIF_TILES; i++) {
        job.bif[i] = s->regs[SGX_BIF_TILE0_REG / 4 + i];
    }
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
    s->render_us += g_get_monotonic_time() - start;
    s->gpu_us += stats.gpu_us;
    s->gpu_draws += stats.gpu_draws;
    s->cpu_fallback_draws += stats.cpu_fallback_draws;
    s->cpu_unsupported_draws += stats.cpu_unsupported_draws;
    s->gpu_reruns += stats.gpu_reruns;
}

static void sgx_apply_records(S5L8930SGXState *s, uint32_t packet, const SGXRingLayout *layout)
{
    uint32_t count, value, addr;

    if (!sgx_load(s, packet + layout->count, &count)) {
        return;
    }
    if (count > JOB_RECORD_MAX) {
        qemu_log_mask(LOG_GUEST_ERROR, "s5l8930-sgx535: %s packet with %u stamp records\n",
                      layout->name, count);
        count = JOB_RECORD_MAX;
    }
    for (uint32_t i = 0; i < count; i++) {
        uint32_t rec = packet + layout->count + 4 + i * 8;

        if (sgx_load(s, rec, &value) && sgx_load(s, rec + 4, &addr) && sgx_store(s, addr, value + 1)) {
            s->stamps++;
        }
    }
}

/* releases every command slot a finished packet points at */
static void sgx_release_slots(S5L8930SGXState *s, uint32_t packet, uint32_t size)
{
    uint32_t word, link;

    for (uint32_t off = 0; off < size; off += 4) {
        if (!sgx_load(s, packet + off, &word) || !word || (word & 3) ||
            !sgx_load(s, word + SLOT_RELEASE_PTR, &link) || link != word + SLOT_BUSY) {
            continue;
        }
        if (sgx_store(s, link, 0)) {
            s->slots++;
        }
    }
}

/* consumes every packet the host has queued on a job ring, completing each one */
static void sgx_drain_job_ring(S5L8930SGXState *s, uint32_t job, const SGXRingLayout *layout)
{
    uint32_t data, index, write, read, size;

    if (!sgx_load(s, job + JOB_RING_DATA, &data) || !sgx_load(s, job + JOB_RING_INDEX, &index) ||
        !sgx_load(s, index, &write) || !sgx_load(s, index + 4, &read)) {
        qemu_log_mask(LOG_GUEST_ERROR, "s5l8930-sgx535: %s job 0x%08x not mapped\n",
                      layout->name, job);
        return;
    }
    write %= JOB_RING_SIZE;
    read %= JOB_RING_SIZE;
    /* a packet never wraps, so every step moves forward; the bound only stops a corrupt ring */
    for (unsigned n = 0; read != write && n < JOB_RING_SIZE / 4; n++) {
        uint32_t packet = data + read;

        if (!sgx_load(s, packet + layout->size, &size) || !size || size % 4 ||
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
        /* captured before completion, while slots and records still hold the host's values */
        s5l8930_sgx_dump_packet(s, layout->kind, packet, size);
        sgx_render_packet(s, packet, layout->kind);
        sgx_release_slots(s, packet, size);
        sgx_apply_records(s, packet, layout);
        read = (read + size) % JOB_RING_SIZE;
    }
    sgx_store(s, index + 4, read);
}

static void sgx_command(S5L8930SGXState *s, uint32_t hostctl, uint32_t entry)
{
    uint32_t handler = 0, arg2 = 0, power = 0;

    if (!sgx_load(s, entry, &handler) || !sgx_load(s, entry + 12, &arg2)) {
        return;
    }
    s->commands++;
    switch (handler) {
    case HANDLER_RENDER:
        sgx_drain_job_ring(s, arg2, &sgx_render_ring);
        break;
    case HANDLER_TRANSFER:
        sgx_drain_job_ring(s, arg2, &sgx_transfer_ring);
        break;
    case HANDLER_POWER_DOWN:
        /* the host waits for the acknowledge bit, then for the idle signature */
        sgx_load(s, hostctl + HOSTCTL_POWER, &power);
        sgx_store(s, hostctl + HOSTCTL_POWER, power | HOSTCTL_POWER_DOWN_ACK);
        s->regs[SGX_USE_IDLE / 4] = SGX_USE_IDLE_SIGNATURE;
        break;
    case HANDLER_RECOVERY:
        /* nothing was lost, since every job completes when it is kicked */
        break;
    default:
        qemu_log_mask(LOG_UNIMP, "s5l8930-sgx535: command handler 0x%x\n", handler);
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
    s->render_us = 0;
    s->gpu_us = 0;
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
    object_property_add_uint32_ptr(obj, "gpu-draws", &s->gpu_draws, OBJ_PROP_FLAG_READ);
    object_property_add_uint32_ptr(obj, "cpu-fallback-draws", &s->cpu_fallback_draws, OBJ_PROP_FLAG_READ);
    object_property_add_uint32_ptr(obj, "cpu-unsupported-draws", &s->cpu_unsupported_draws, OBJ_PROP_FLAG_READ);
    object_property_add_uint32_ptr(obj, "gpu-reruns", &s->gpu_reruns, OBJ_PROP_FLAG_READ);
    object_property_add(obj, "gpu-programs", "string", sgx_get_gpu_programs, NULL, NULL, NULL);
}

/* opens the gpu pixel stage when asked for; without a usable device the renders stay on the cpu */
static void sgx_realize(DeviceState *dev, Error **errp)
{
    S5L8930SGXState *s = S5L8930_SGX(dev);

    if (!s->renderer || strcmp(s->renderer, "cpu") == 0) {
        return;
    }
    if (strcmp(s->renderer, "vulkan") != 0) {
        error_setg(errp, "s5l8930-sgx535: renderer must be cpu or vulkan, not \"%s\"", s->renderer);
        return;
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
}

static const VMStateDescription sgx_vmstate = {
    .name = TYPE_S5L8930_SGX,
    .version_id = 3,
    .minimum_version_id = 3,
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

    s5l8930_sgx_dump_close(s);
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
