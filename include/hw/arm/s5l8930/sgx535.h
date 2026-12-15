/*
 * fourscore s5l8930 powervr sgx535 graphics core
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_ARM_S5L8930_SGX535_H
#define HW_ARM_S5L8930_SGX535_H

#include "hw/core/sysbus.h"
#include "qemu/thread.h"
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
    /*
     * pixel stage back end: "cpu" or "vulkan" (sgx/vk/), the vulkan device ("auto", "cpu" or part of a name)
     * and the file that keeps compiled pipelines between runs. a device that does not open leaves the cpu
     */
    char *renderer;
    char *render_device;
    char *render_cache;
    struct SGXVkPixel *gpu;
    /* decoded textures kept between renders (sgx/tex.c), so an unchanged texture is not decoded every frame */
    struct SGXTexStore *texstore;
    uint64_t gpu_us;
    /* microseconds of the renders' front end (stream walk, vertex programs, texture lookup) and target, depth
     * and stencil loads and stores */
    uint64_t front_us, io_us;
    /* draws the gpu pixel stage drew, left to the cpu (and of those, ones it cannot take at all), and stages it
     * drew again on the cpu after an error */
    uint32_t gpu_draws, cpu_fallback_draws, cpu_unsupported_draws, gpu_reruns;
    /*
     * render-async: one worker thread runs the kicked commands in order. q_lock guards the queue, q_running,
     * q_quit, q_done and the power down hand-off; the job counters above have the worker as their only writer
     * while it runs. jobs_pending (bql) counts commands queued whose completion the bh has not seen yet
     */
    bool render_async;
    bool worker_started;
    QemuThread worker;
    QemuMutex q_lock;
    QemuCond q_work, q_idle;
    GQueue *q;
    bool q_running, q_quit;
    uint32_t q_done;
    QEMUBH *done_bh;
    bool power_pending;
    uint32_t power_pd, power_hostctl;
    uint32_t jobs_pending;
    /* packet capture (sgx535-dump.c), off unless the dump property names a file */
    char *dump_path;
    uint32_t dump_depth;
    uint32_t dump_chase;
    uint32_t dump_full;
    uint32_t dump_full_min;
    FILE *dump_file;
    /* the last sgx mmu mapping written to the dump, to write it again only when it changes */
    GArray *dump_map;
    /* device page (| 1) -> crc32c of the usse code page content last written to the dump */
    GHashTable *dump_pages;
    /* USE_CODE_BASE values last written to the dump */
    uint32_t dump_bases[16];
    bool dump_failed;
};

#define S5L8930_SGX_KIND_RENDER     1
#define S5L8930_SGX_KIND_TRANSFER   2

/*
 * resolves a device address through the core's own mmu (directory list base 0, two levels of 4 kb
 * pages). returns false for an unmapped address.
 */
bool s5l8930_sgx_translate(S5L8930SGXState *s, uint32_t dva, hwaddr *pa);

/* copies len bytes at a device address; returns how many were read before an unmapped page */
uint32_t s5l8930_sgx_read(S5L8930SGXState *s, uint32_t dva, void *buf, uint32_t len);

/* copies len bytes to a device address; returns how many were written before an unmapped page */
uint32_t s5l8930_sgx_write(S5L8930SGXState *s, uint32_t dva, const void *buf, uint32_t len);

/* appends a drained packet and the memory it points at to the dump file, if one is set */
void s5l8930_sgx_dump_packet(S5L8930SGXState *s, uint32_t kind, uint32_t packet, uint32_t size);
void s5l8930_sgx_dump_close(S5L8930SGXState *s);

#endif
