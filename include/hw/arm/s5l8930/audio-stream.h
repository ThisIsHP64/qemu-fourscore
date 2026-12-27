/*
 * fourscore audio stream: what the audio ports of the a4 and the a6 have in common
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_ARM_S5L8930_AUDIO_STREAM_H
#define HW_ARM_S5L8930_AUDIO_STREAM_H

#include "hw/arm/s5l8930/cdma.h"
#include "migration/vmstate.h"
#include "qemu/audio.h"
#include "qemu/timer.h"

/*
 * bytes buffered between the dma engine and the host, ~93 ms of 44.1 khz stereo: twice what the guest may send ahead,
 * so the host can lag a while without drops, and receive always has room for what transmit clocks in one burst
 */
#define S5L8930_AUDIO_FIFO_SIZE 16384

#define S5L8930_AUDIO_MIN_RATE  8000
#define S5L8930_AUDIO_MAX_RATE  192000

typedef struct S5L8930AudioFifo {
    uint8_t buf[S5L8930_AUDIO_FIFO_SIZE];
    uint32_t size;
    uint32_t head;
    uint32_t len;
} S5L8930AudioFifo;

/* a gain of one */
#define S5L8930_AUDIO_UNITY     (1u << 16)

/* what the registers of a port ask for; a rate out of range or a zero keeps what the stream has */
typedef struct S5L8930AudioFormat {
    uint32_t rate;
    /* of a transmitted frame */
    unsigned channels;
    unsigned sample_bytes;
    /* bytes of a received frame */
    unsigned rx_frame;
} S5L8930AudioFormat;

typedef struct S5L8930AudioStreamOps {
    S5L8930AudioFormat (*format)(void *opaque);
    /* received frames are 16 bit stereo from the host's microphone; otherwise they are silence */
    bool microphone;
} S5L8930AudioStreamOps;

typedef struct S5L8930AudioStream {
    const S5L8930AudioStreamOps *ops;
    void *opaque;
    const char *name;
    char *mic_name;
    S5L8930CDMAState *cdma;

    /*
     * transmit path: cdma pushes into the fifo, the host side drains it. the guest is paced by
     * the virtual clock at the programmed rate (tx_start_ns, tx_pushed), not by host draining
     */
    S5L8930AudioFifo tx;
    bool tx_on;
    /* what the samples are multiplied by on their way to the host, S5L8930_AUDIO_UNITY for one */
    uint32_t gain;
    int64_t tx_start_ns;
    uint64_t tx_pushed;
    QEMUTimer *pace_timer;
    /* receive path: the codec side fills the fifo, cdma pulls from it */
    S5L8930AudioFifo rx;
    bool rx_on;
    /* host microphone samples waiting for the word clock; host data, so not migrated */
    S5L8930AudioFifo mic;
    /* the microphone feeds the clock only once it has a backlog (see stream_rx_fill) */
    bool mic_primed;

    AudioBackend *audio_be;
    SWVoiceOut *voice;
    SWVoiceIn *voice_in;
    /* the rate while the registers hold none, and the format the voices have now */
    uint32_t default_rate;
    S5L8930AudioFormat format;
    /* without an audiodev virtual clock timers move samples at the sample rate */
    QEMUTimer *sink_timer;
    int64_t sink_last_ns;
    QEMUTimer *source_timer;
    int64_t source_last_ns;
} S5L8930AudioStream;

void s5l8930_audio_stream_init(S5L8930AudioStream *s, const S5L8930AudioStreamOps *ops, void *opaque);
void s5l8930_audio_stream_finalize(S5L8930AudioStream *s);
bool s5l8930_audio_stream_realize(S5L8930AudioStream *s, const char *name, Error **errp);
void s5l8930_audio_stream_unrealize(S5L8930AudioStream *s);
/* sets how loud the host plays the port, up to S5L8930_AUDIO_UNITY */
void s5l8930_audio_stream_set_gain(S5L8930AudioStream *s, uint32_t gain);
/* empties the fifos and stops both directions */
void s5l8930_audio_stream_reset(S5L8930AudioStream *s);

/* start and stop playing and recording */
void s5l8930_audio_stream_set_tx(S5L8930AudioStream *s, bool on);
void s5l8930_audio_stream_set_rx(S5L8930AudioStream *s, bool on);

/* the ends of the fifos the dma engine uses, as its peripheral callbacks; opaque is the stream */
size_t s5l8930_audio_stream_push(void *opaque, const uint8_t *buf, size_t len);
size_t s5l8930_audio_stream_pull(void *opaque, uint8_t *buf, size_t len);

/* restarts what a loaded state had running; fails when the state is damaged */
int s5l8930_audio_stream_post_load(S5L8930AudioStream *s, bool tx, bool rx);
extern const VMStateDescription vmstate_s5l8930_audio_stream;

#endif
