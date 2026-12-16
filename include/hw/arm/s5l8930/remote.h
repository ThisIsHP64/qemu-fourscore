/*
 * fourscore web remote: drive the phone from another phone's browser on the home network
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#ifndef HW_ARM_S5L8930_REMOTE_H
#define HW_ARM_S5L8930_REMOTE_H

#include "hw/core/qdev.h"
#include "qemu/queue.h"
#include "qemu/thread.h"
#include "qemu/timer.h"
#include "qom/object.h"

typedef struct FourscoreSkinState FourscoreSkinState;
typedef struct S5L8930DisplayPipeState S5L8930DisplayPipeState;
typedef struct QIONetListener QIONetListener;
typedef struct RemoteClient RemoteClient;

#define TYPE_FOURSCORE_REMOTE "fourscore-remote"
OBJECT_DECLARE_SIMPLE_TYPE(FourscoreRemoteState, FOURSCORE_REMOTE)

struct FourscoreRemoteState {
    DeviceState parent_obj;

    /* listening port and the file holding the access code; the code itself never sits on the command line */
    uint16_t port;
    char *token_file;
    uint8_t quality;
    FourscoreSkinState *skin;
    S5L8930DisplayPipeState *display;

    uint8_t token[128];
    size_t token_len;
    QIONetListener *listener;
    QLIST_HEAD(, RemoteClient) clients;
    unsigned n_clients;
    /* the one page that drives the phone, and a count that tells its frames from an earlier one's */
    RemoteClient *controller;
    uint64_t controller_gen;

    /*
     * frame pipeline. dirty: the panel changed since the last picture left. in_flight: a picture is
     * being encoded, sent or shown and the page has not acked it yet, so a slow phone skips pictures
     * rather than queueing them
     */
    bool dirty, in_flight;
    QemuThread worker;
    bool worker_started;
    QemuMutex lock;
    QemuCond cond;
    QEMUBH *done_bh;
    /* fields below are shared with the worker and guarded by lock */
    bool stop;
    uint32_t *job_pixels;
    uint32_t job_rotation;
    uint64_t job_gen;
    bool job_ready, encoding;
    /* an encode finished and waits for the bottom half; result is NULL when it failed */
    bool result_ready;
    GByteArray *result;
    uint64_t result_gen;
};

#endif
