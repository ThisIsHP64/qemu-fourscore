/*
 * fourscore s5l8930 m2 scaler (AppleM2ScalerCSCDriver): surface to surface scale, rotate and
 * colour conversion through dart2
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_ARM_S5L8930_M2SCALER_H
#define HW_ARM_S5L8930_M2SCALER_H

#include "hw/core/sysbus.h"
#include "qom/object.h"
#include "qemu/thread.h"
#include "hw/arm/s5l8930/dart.h"

#define TYPE_S5L8930_M2SCALER "s5l8930-m2scaler"
OBJECT_DECLARE_SIMPLE_TYPE(S5L8930M2ScalerState, S5L8930_M2SCALER)

/* the device tree window is 1 mb; the driver maps and touches only the first page */
#define S5L8930_M2SCALER_SIZE       0x100000
#define S5L8930_M2SCALER_REG_SIZE   0x1000
#define S5L8930_M2SCALER_REGS       (S5L8930_M2SCALER_REG_SIZE / 4)

struct S5L8930M2ScalerState {
    SysBusDevice parent_obj;

    MemoryRegion iomem;
    qemu_irq irq;
    S5L8930DartState *dart;
    uint32_t dart_sid;
    /* what the version register answers; 0 where the block has none */
    uint32_t version;
    uint32_t regs[S5L8930_M2SCALER_REGS];
    /* jobs run and jobs that named a layout the model does not convert */
    uint32_t jobs;
    uint32_t jobs_skipped;
    /* written by the worker, which logs the first skipped job only */
    bool skip_logged;

    /* jobs run on one worker thread in start order; q_done and q_skipped hand results to the bh */
    QemuThread worker;
    QemuMutex q_lock;
    QemuCond q_work;
    QemuCond q_idle;
    GQueue *q;
    bool q_running;
    bool q_quit;
    bool worker_started;
    uint32_t q_done;
    uint32_t q_skipped;
    QEMUBH *done_bh;
};

#endif
