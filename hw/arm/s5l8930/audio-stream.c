/*
 * fourscore audio stream: what the audio ports of the a4 and the a6 have in common
 *
 * a port's registers and its frames differ between the i2s and the mca ones. this is the part behind them: the
 * fifos the dma engine fills and empties, the word clock, and the host's speaker and microphone.
 *
 * playback: the fifo takes one lead of samples ahead, then exactly the programmed rate of the virtual clock, moved
 * every millisecond, as the hardware's word clock would. ios times its input reads from the progress of these
 * transfers, so letting the host's bursty draining pace them made recordings splice by a few hundred samples many
 * times a second. the host audio voice (or, without an audiodev, a timer running at the sample rate) drains the fifo
 * on its own; when it falls a whole fifo behind, the oldest samples are dropped.
 *
 * recording mirrors it: receive is clocked by transmit while that runs (see stream_rx_clock), and by a timer at the
 * sample rate otherwise, never by the bursts of the host microphone: ios reads its input where the progress of the
 * transfer says the samples are, and found silence there when a burst came late. the host capture stream is only open
 * while receive runs, so the microphone is in use exactly while the guest records.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/error-report.h"
#include "qapi/error.h"
#include "migration/vmstate.h"
#include "hw/arm/s5l8930/audio-stream.h"

/* how often the word clock moves the dma engine; ~44 frames at 44.1 khz */
#define PACE_PERIOD_NS  (1 * SCALE_MS)
/* the guest may run this far ahead of its word clock, ~46 ms at 44.1 khz */
#define TX_LEAD_FRAMES  2048
/* half the microphone fifo, ~46 ms at 44.1 khz: more than one host burst */
#define MIC_PREFILL     (S5L8930_AUDIO_FIFO_SIZE / 2)
#define TIMER_PERIOD_NS (10 * SCALE_MS)

static size_t fifo_free(const S5L8930AudioFifo *f)
{
    return f->size - f->len;
}

/* removes up to len bytes from the fifo into buf (NULL discards) and returns the count */
static size_t fifo_take(S5L8930AudioFifo *f, uint8_t *buf, size_t len)
{
    size_t done = 0;

    len = MIN(len, f->len);
    while (done < len) {
        size_t run = MIN(len - done, f->size - f->head);

        if (buf) {
            memcpy(buf + done, f->buf + f->head, run);
        }
        f->head = (f->head + run) % f->size;
        f->len -= run;
        done += run;
    }
    return done;
}

/* appends up to len bytes of buf (NULL appends silence) and returns the count that fit */
static size_t fifo_put(S5L8930AudioFifo *f, const uint8_t *buf, size_t len)
{
    size_t done = 0;

    len = MIN(len, fifo_free(f));
    while (done < len) {
        uint32_t tail = (f->head + f->len) % f->size;
        size_t run = MIN(len - done, f->size - tail);

        if (buf) {
            memcpy(f->buf + tail, buf + done, run);
        } else {
            memset(f->buf + tail, 0, run);
        }
        f->len += run;
        done += run;
    }
    return done;
}

static size_t stream_tx_frame(const S5L8930AudioStream *s)
{
    return s->format.channels * s->format.sample_bytes;
}

static void stream_kick(S5L8930AudioStream *s)
{
    if (s->cdma) {
        s5l8930_cdma_kick(s->cdma);
    }
}

/* moves up to len bytes from one fifo to another and returns the count */
static size_t fifo_move(S5L8930AudioFifo *to, S5L8930AudioFifo *from, size_t len)
{
    uint8_t chunk[256];
    size_t done = 0;

    len = MIN(len, MIN(from->len, fifo_free(to)));
    while (done < len) {
        size_t run = fifo_take(from, chunk, MIN(len - done, sizeof(chunk)));

        fifo_put(to, chunk, run);
        done += run;
    }
    return done;
}

/*
 * clocks len bytes into the receive fifo, from the microphone or else silent.
 *
 * the host hands over microphone and speaker samples in separate bursts, out of
 * phase with each other, so the microphone backlog swings around zero; filling
 * every short moment with silence chopped recordings into grains. the
 * microphone therefore waits for a backlog of MIC_PREFILL before it feeds
 * the clock, and only an actual shortfall makes it wait again.
 */
static void stream_rx_fill(S5L8930AudioStream *s, size_t len)
{
    size_t from_mic = 0;

    len = MIN(len, fifo_free(&s->rx));
    if (s->voice_in && !s->mic_primed && s->mic.len >= MIC_PREFILL) {
        s->mic_primed = true;
    }
    if (s->mic_primed) {
        from_mic = fifo_move(&s->rx, &s->mic,
                             QEMU_ALIGN_DOWN(MIN(len, s->mic.len), s->format.rx_frame));
        if (from_mic < len) {
            s->mic_primed = false;
        }
    }
    fifo_put(&s->rx, NULL, len - from_mic);
}

/*
 * transmit and receive share the interface's word clock, and applecdma points
 * both channels at the same ring pages: iokit clips output into a slot ahead of
 * the transmit position, and the received word lands there only after it has
 * been sent. so while transmit runs, every frame it moves clocks exactly one
 * received frame (from the host microphone, silence when it has none yet),
 * which keeps the receive channel behind the transmit channel as on hardware.
 * running receive on a clock of its own let it overtake transmit, and the
 * speaker then played the fresh microphone samples.
 */
static void stream_rx_clock(S5L8930AudioStream *s, size_t tx_len)
{
    if (s->rx_on) {
        stream_rx_fill(s, tx_len * s->format.rx_frame / stream_tx_frame(s));
    }
}

/* bytes the guest may still push: one fifo ahead of the word clock while it runs */
static size_t stream_tx_credit(S5L8930AudioStream *s)
{
    uint64_t allowed = TX_LEAD_FRAMES * stream_tx_frame(s);

    if (s->tx_on) {
        int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
        uint64_t frames = muldiv64(MAX(now - s->tx_start_ns, 0), s->format.rate, NANOSECONDS_PER_SECOND);

        allowed += frames * stream_tx_frame(s);
    }
    return allowed > s->tx_pushed ? allowed - s->tx_pushed : 0;
}

size_t s5l8930_audio_stream_push(void *opaque, const uint8_t *buf, size_t len)
{
    S5L8930AudioStream *s = opaque;
    size_t got = MIN(len, stream_tx_credit(s));
    size_t free = fifo_free(&s->tx);

    if (got > free) {
        size_t over = QEMU_ALIGN_UP(got - free, stream_tx_frame(s));

        fifo_take(&s->tx, NULL, MIN(over, (size_t)s->tx.len));
    }
    got = fifo_put(&s->tx, buf, got);
    s->tx_pushed += got;
    stream_rx_clock(s, got);
    return got;
}

static void stream_follow_format(S5L8930AudioStream *s);

static void stream_pace_tick(void *opaque)
{
    S5L8930AudioStream *s = opaque;

    stream_follow_format(s);
    stream_kick(s);
    timer_mod(s->pace_timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + PACE_PERIOD_NS);
}

size_t s5l8930_audio_stream_pull(void *opaque, uint8_t *buf, size_t len)
{
    S5L8930AudioStream *s = opaque;

    return fifo_take(&s->rx, buf, len);
}

/* frames of the sample clock elapsed since *last, advancing *last by exactly that many */
static uint64_t stream_clock_frames(S5L8930AudioStream *s, int64_t now, int64_t *last)
{
    uint64_t frames = muldiv64(now - *last, s->format.rate, NANOSECONDS_PER_SECOND);

    *last += muldiv64(frames, NANOSECONDS_PER_SECOND, s->format.rate);
    return frames;
}

/* copies the oldest samples of the transmit fifo with the gain applied; the fifo keeps them */
static size_t stream_tx_peek(S5L8930AudioStream *s, uint8_t *to, size_t len)
{
    size_t bytes = s->format.sample_bytes;

    len = QEMU_ALIGN_DOWN(MIN(len, s->tx.size - s->tx.head), bytes);
    for (size_t i = 0; i < len; i += bytes) {
        const uint8_t *from = s->tx.buf + s->tx.head + i;

        if (bytes == 4) {
            stl_le_p(to + i, (int64_t)(int32_t)ldl_le_p(from) * s->gain / S5L8930_AUDIO_UNITY);
        } else {
            stw_le_p(to + i, (int64_t)(int16_t)lduw_le_p(from) * s->gain / S5L8930_AUDIO_UNITY);
        }
    }
    return len;
}

/* host voice callback: free is how many bytes the backend can take right now */
static void stream_audio_out_cb(void *opaque, int free)
{
    S5L8930AudioStream *s = opaque;
    size_t avail = MIN((size_t)MAX(free, 0), s->tx.len);

    while (avail) {
        uint8_t chunk[1024];
        size_t run = stream_tx_peek(s, chunk, MIN(avail, sizeof(chunk)));
        size_t wrote = audio_be_write(s->audio_be, s->voice, chunk, run);

        if (!wrote) {
            break;
        }
        fifo_take(&s->tx, NULL, wrote);
        avail -= wrote;
    }
    stream_kick(s);
}

/* host capture callback: avail is how many recorded bytes the backend holds */
static void stream_audio_in_cb(void *opaque, int avail)
{
    S5L8930AudioStream *s = opaque;
    size_t left = MAX(avail, 0);

    if (!s->voice_in) {
        return;
    }
    /*
     * when the guest falls behind the microphone, drop the oldest samples so
     * the backlog never grows into latency
     */
    if (left > fifo_free(&s->mic)) {
        size_t over = QEMU_ALIGN_UP(left - fifo_free(&s->mic), s->format.rx_frame);

        fifo_take(&s->mic, NULL, over);
    }
    while (left && fifo_free(&s->mic)) {
        uint32_t tail = (s->mic.head + s->mic.len) % s->mic.size;
        size_t run = MIN(left, MIN(fifo_free(&s->mic), s->mic.size - tail));
        size_t got = audio_be_read(s->audio_be, s->voice_in, s->mic.buf + tail, run);

        if (!got) {
            break;
        }
        s->mic.len += got;
        left -= MIN(left, got);
    }
}

static void stream_sink_tick(void *opaque)
{
    S5L8930AudioStream *s = opaque;
    int64_t now;
    uint64_t frames;

    stream_follow_format(s);
    now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    frames = stream_clock_frames(s, now, &s->sink_last_ns);

    if (frames) {
        fifo_take(&s->tx, NULL, MIN(frames * stream_tx_frame(s), (uint64_t)s->tx.len));
        stream_kick(s);
    }
    timer_mod(s->sink_timer, now + TIMER_PERIOD_NS);
}

static void stream_source_tick(void *opaque)
{
    S5L8930AudioStream *s = opaque;
    int64_t now;
    uint64_t frames;

    stream_follow_format(s);
    now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    frames = stream_clock_frames(s, now, &s->source_last_ns);

    if (frames) {
        stream_rx_fill(s, MIN(frames * s->format.rx_frame, (uint64_t)s->rx.size));
        stream_kick(s);
    }
    timer_mod(s->source_timer, now + PACE_PERIOD_NS);
}

/* receive needs a clock of its own only while transmit is idle; otherwise transmit clocks it */
static void stream_update_source(S5L8930AudioStream *s)
{
    bool want = s->rx_on && !s->tx_on;

    if (want && !timer_pending(s->source_timer)) {
        s->source_last_ns = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
        timer_mod(s->source_timer, s->source_last_ns + PACE_PERIOD_NS);
    } else if (!want) {
        timer_del(s->source_timer);
    }
}

static void stream_mic_open(S5L8930AudioStream *s);
static void stream_mic_close(S5L8930AudioStream *s);

static bool stream_open_voice(S5L8930AudioStream *s)
{
    struct audsettings as = {
        .freq = s->format.rate,
        .nchannels = s->format.channels,
        .fmt = s->format.sample_bytes == 4 ? AUDIO_FORMAT_S32 : AUDIO_FORMAT_S16,
    };

    /* an open voice is reconfigured in place, so the host stream follows a new format */
    s->voice = audio_be_open_out(s->audio_be, s->voice, s->name, s, stream_audio_out_cb, &as);
    return s->voice != NULL;
}

/* called as a stream starts and on every clock tick: moves the voices and timers to the programmed format */
static void stream_follow_format(S5L8930AudioStream *s)
{
    S5L8930AudioFormat format = s->ops->format(s->opaque);
    bool mic = s->voice_in != NULL;

    /* registers that hold no usable rate or frame leave the stream at the default one */
    if (format.rate < S5L8930_AUDIO_MIN_RATE || format.rate > S5L8930_AUDIO_MAX_RATE) {
        format.rate = s->default_rate;
    }
    if (!format.channels) {
        format.channels = s->format.channels;
        format.sample_bytes = s->format.sample_bytes;
    }
    if (!format.rx_frame) {
        format.rx_frame = s->format.rx_frame;
    }
    if (format.rate == s->format.rate && format.channels == s->format.channels &&
        format.sample_bytes == s->format.sample_bytes && format.rx_frame == s->format.rx_frame) {
        return;
    }
    s->format = format;
    if (s->voice) {
        if (!stream_open_voice(s)) {
            warn_report_once("%s: cannot reopen the host audio voice at %u hz", s->name, format.rate);
        } else if (s->tx_on) {
            /* a reopened voice starts idle */
            audio_be_set_active_out(s->audio_be, s->voice, true);
        }
    }
    if (mic) {
        stream_mic_close(s);
        stream_mic_open(s);
    }
    /* frame counting restarts at the new rate */
    s->sink_last_ns = s->source_last_ns = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    s->tx_start_ns = s->sink_last_ns;
    s->tx_pushed = s->tx.len;
}

void s5l8930_audio_stream_set_tx(S5L8930AudioStream *s, bool on)
{
    if (on == s->tx_on) {
        return;
    }
    s->tx_on = on;
    if (on) {
        stream_follow_format(s);
        /* what the fifo took before the start counts against the lead */
        s->tx_start_ns = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
        s->tx_pushed = s->tx.len;
        timer_mod(s->pace_timer, s->tx_start_ns + PACE_PERIOD_NS);
    } else {
        timer_del(s->pace_timer);
        s->tx_pushed = 0;
        /* a stopped interface drops what it had queued, like the hardware fifo flush */
        fifo_take(&s->tx, NULL, s->tx.len);
    }
    if (s->voice) {
        audio_be_set_active_out(s->audio_be, s->voice, on);
    } else if (on) {
        s->sink_last_ns = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
        timer_mod(s->sink_timer, s->sink_last_ns + TIMER_PERIOD_NS);
    } else {
        timer_del(s->sink_timer);
    }
    stream_update_source(s);
    if (!on) {
        /* the flush freed the whole fifo, so a channel stalled on it can move on */
        stream_kick(s);
    }
}

/*
 * the host capture stream exists only while the guest records, so the desktop
 * shows the microphone in use exactly then
 */
static void stream_mic_open(S5L8930AudioStream *s)
{
    struct audsettings as = {
        .freq = s->format.rate,
        .nchannels = 2,
        .fmt = AUDIO_FORMAT_S16,
    };

    if (!s->audio_be || !s->ops->microphone || s->voice_in) {
        return;
    }
    s->voice_in = audio_be_open_in(s->audio_be, NULL, s->mic_name, s, stream_audio_in_cb, &as);
    if (!s->voice_in) {
        warn_report_once("%s: cannot open the host microphone, recording silence", s->name);
        return;
    }
    audio_be_set_active_in(s->audio_be, s->voice_in, true);
}

static void stream_mic_close(S5L8930AudioStream *s)
{
    if (s->voice_in) {
        audio_be_close_in(s->audio_be, s->voice_in);
        s->voice_in = NULL;
    }
    fifo_take(&s->mic, NULL, s->mic.len);
    s->mic_primed = false;
}

void s5l8930_audio_stream_set_rx(S5L8930AudioStream *s, bool on)
{
    if (on == s->rx_on) {
        return;
    }
    s->rx_on = on;
    if (on) {
        stream_follow_format(s);
        stream_mic_open(s);
    } else {
        stream_mic_close(s);
        /* stale samples must not open the next recording */
        fifo_take(&s->rx, NULL, s->rx.len);
    }
    stream_update_source(s);
}

void s5l8930_audio_stream_set_gain(S5L8930AudioStream *s, uint32_t gain)
{
    s->gain = MIN(gain, S5L8930_AUDIO_UNITY);
}

void s5l8930_audio_stream_reset(S5L8930AudioStream *s)
{
    s->tx.head = s->tx.len = 0;
    s->rx.head = s->rx.len = 0;
    s->mic.head = s->mic.len = 0;
    /* forces the voices or timers off to match the cleared port */
    s->tx_on = true;
    s->rx_on = true;
    s5l8930_audio_stream_set_tx(s, false);
    s5l8930_audio_stream_set_rx(s, false);
}

void s5l8930_audio_stream_init(S5L8930AudioStream *s, const S5L8930AudioStreamOps *ops, void *opaque)
{
    s->ops = ops;
    s->opaque = opaque;
    s->gain = S5L8930_AUDIO_UNITY;
    s->tx.size = S5L8930_AUDIO_FIFO_SIZE;
    s->rx.size = S5L8930_AUDIO_FIFO_SIZE;
    s->mic.size = S5L8930_AUDIO_FIFO_SIZE;
    s->pace_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, stream_pace_tick, s);
    s->sink_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, stream_sink_tick, s);
    s->source_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, stream_source_tick, s);
}

void s5l8930_audio_stream_finalize(S5L8930AudioStream *s)
{
    timer_free(s->pace_timer);
    timer_free(s->sink_timer);
    timer_free(s->source_timer);
    g_free(s->mic_name);
}

bool s5l8930_audio_stream_realize(S5L8930AudioStream *s, const char *name, Error **errp)
{
    if (s->default_rate < S5L8930_AUDIO_MIN_RATE || s->default_rate > S5L8930_AUDIO_MAX_RATE) {
        error_setg(errp, "%s: sample-rate %u out of range", name, s->default_rate);
        return false;
    }
    s->name = name;
    s->mic_name = g_strdup_printf("%s-mic", name);
    s->format = (S5L8930AudioFormat) {
        .rate = s->default_rate, .channels = 2, .sample_bytes = 2, .rx_frame = 4,
    };
    /* only a port given an audiodev talks to the host; the others run on timers */
    if (!s->audio_be) {
        return true;
    }
    if (!audio_be_check(&s->audio_be, errp)) {
        return false;
    }
    if (!stream_open_voice(s)) {
        error_setg(errp, "%s: cannot open the host audio voice", name);
        return false;
    }
    return true;
}

void s5l8930_audio_stream_unrealize(S5L8930AudioStream *s)
{
    stream_mic_close(s);
    if (s->voice) {
        audio_be_close_out(s->audio_be, s->voice);
        s->voice = NULL;
    }
}

static bool fifo_valid(const S5L8930AudioFifo *f)
{
    return f->head < f->size && f->len <= f->size;
}

int s5l8930_audio_stream_post_load(S5L8930AudioStream *s, bool tx, bool rx)
{
    if (!fifo_valid(&s->tx) || !fifo_valid(&s->rx)) {
        return -EINVAL;
    }
    /* the voices restart at the rate ios last programmed */
    s->format.rate = s->default_rate;
    s->tx_on = !tx;
    s->rx_on = !rx;
    s5l8930_audio_stream_set_tx(s, tx);
    s5l8930_audio_stream_set_rx(s, rx);
    return 0;
}

const VMStateDescription vmstate_s5l8930_audio_stream = {
    .name = "s5l8930-audio-stream",
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_BUFFER(tx.buf, S5L8930AudioStream),
        VMSTATE_UINT32(tx.head, S5L8930AudioStream),
        VMSTATE_UINT32(tx.len, S5L8930AudioStream),
        VMSTATE_INT64(sink_last_ns, S5L8930AudioStream),
        VMSTATE_BUFFER(rx.buf, S5L8930AudioStream),
        VMSTATE_UINT32(rx.head, S5L8930AudioStream),
        VMSTATE_UINT32(rx.len, S5L8930AudioStream),
        VMSTATE_INT64(source_last_ns, S5L8930AudioStream),
        VMSTATE_END_OF_LIST()
    },
};
