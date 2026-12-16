/*
 * fourscore s5l8930 i2s controller
 *
 * the ios 5.1.1 AppleSamsungI2S kext (kernelcache 0x80a55000) resets an
 * interface by writing 0x20, 0x30 or 0x34 to the clock control register at
 * offset 0 (and 0x300 to offset 0x410 in one mode), then polls control bit 1
 * every 10 us, forever if it never sets. that bit is therefore hardware status
 * for "interface running". the remaining configuration (txcon +0x04, rxcon
 * +0x30, +0x40, +0x410) is written and read back, so it is a register file.
 *
 * playback: the driver starts transmit by writing 6 (enable | dma request) to
 * txcom (+0x08) and stops it with 0. cdma channel 26 streams 16 bit stereo
 * samples into the transmit fifo at +0x10 (device tree i2s0 dma-channels). the
 * fifo takes one fifo of samples ahead, then exactly the programmed rate of the
 * virtual clock, moved every millisecond, as the hardware's word clock would.
 * ios times its input reads from the progress of these transfers, so letting
 * the host's bursty draining pace them made recordings splice by a few hundred
 * samples many times a second. the host audio voice (or, without an audiodev, a
 * timer running at the sample rate) drains the fifo on its own; when it falls a
 * whole fifo behind, the oldest samples are dropped.
 * the sample rate is not visible in the i2s registers: ios writes the bit clock
 * of the interface to a pmgr word (rate-reg), 64 bit clocks per frame. that word
 * drives the clock directly, so a stream follows it while it runs: unity games
 * drop a running stream to 24 khz without restarting it. each start and every
 * clock tick reads it, and a new rate reopens the host voices.
 * the sample-rate property covers controllers without that word.
 *
 * recording mirrors it: the driver's stop path clears rxcom (+0x34) next to
 * txcom, each behind its own direction flag, and cdma channel 27 pulls 16 bit
 * stereo from the receive fifo at +0x38. both channels share the ring pages,
 * so receive is clocked by transmit while it runs (see i2s_rx_clock), by the
 * host microphone or a silence timer otherwise. the host capture stream is
 * only opened while rxcom runs, so the microphone is in use exactly while the
 * guest records.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/error-report.h"
#include "qemu/module.h"
#include "qapi/error.h"
#include "migration/vmstate.h"
#include "hw/core/qdev-properties.h"
#include "hw/arm/s5l8930/i2s.h"

#define I2S_CONTROL         0x00
#define I2S_CONTROL_RUNNING (1u << 1)
#define I2S_TXCOM           0x08
#define I2S_RXCOM           0x34
#define I2S_COM_ENABLE      (1u << 1)
#define I2S_COM_DMA         (1u << 2)

#define I2S_FRAME_BYTES     4
/* how often the word clock moves the dma engine; ~44 frames at 44.1 khz */
#define I2S_PACE_PERIOD_NS  (1 * SCALE_MS)
/* the guest may run one transmit fifo ahead of its word clock */
#define I2S_TX_LEAD         S5L8930_I2S_FIFO_SIZE
/* half the microphone fifo, ~46 ms at 44.1 khz: more than one host burst */
#define I2S_MIC_PREFILL     (S5L8930_I2S_RX_FIFO_SIZE / 2)
#define I2S_BITS_PER_FRAME  64
#define I2S_MIN_RATE        8000
#define I2S_MAX_RATE        192000
#define I2S_TIMER_PERIOD_NS (10 * SCALE_MS)

static bool i2s_com_enabled(S5L8930I2SState *s, hwaddr com)
{
    uint32_t want = I2S_COM_ENABLE | I2S_COM_DMA;

    return (s->regs[com / 4] & want) == want;
}

static size_t i2s_fifo_free(const S5L8930I2SFifo *f)
{
    return f->size - f->len;
}

/* removes up to len bytes from the fifo into buf (NULL discards) and returns the count */
static size_t i2s_fifo_take(S5L8930I2SFifo *f, uint8_t *buf, size_t len)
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
static size_t i2s_fifo_put(S5L8930I2SFifo *f, const uint8_t *buf, size_t len)
{
    size_t done = 0;

    len = MIN(len, i2s_fifo_free(f));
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

static void i2s_kick(S5L8930I2SState *s)
{
    if (s->cdma) {
        s5l8930_cdma_kick(s->cdma);
    }
}

/* moves up to len bytes from one fifo to another and returns the count */
static size_t i2s_fifo_move(S5L8930I2SFifo *to, S5L8930I2SFifo *from, size_t len)
{
    uint8_t chunk[256];
    size_t done = 0;

    len = MIN(len, MIN(from->len, i2s_fifo_free(to)));
    while (done < len) {
        size_t run = i2s_fifo_take(from, chunk, MIN(len - done, sizeof(chunk)));

        i2s_fifo_put(to, chunk, run);
        done += run;
    }
    return done;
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
 *
 * the host hands over microphone and speaker samples in separate bursts, out of
 * phase with each other, so the microphone backlog swings around zero; filling
 * every short moment with silence chopped recordings into grains. the
 * microphone therefore waits for a backlog of I2S_MIC_PREFILL before it feeds
 * the clock, and only an actual shortfall makes it wait again.
 */
static void i2s_rx_clock(S5L8930I2SState *s, size_t len)
{
    size_t from_mic = 0;

    if (!s->rx_on) {
        return;
    }
    len = MIN(len, i2s_fifo_free(&s->rx));
    if (s->voice_in && !s->mic_primed && s->mic.len >= I2S_MIC_PREFILL) {
        s->mic_primed = true;
    }
    if (s->mic_primed) {
        from_mic = i2s_fifo_move(&s->rx, &s->mic,
                                 QEMU_ALIGN_DOWN(MIN(len, s->mic.len), I2S_FRAME_BYTES));
        if (from_mic < len) {
            s->mic_primed = false;
        }
    }
    i2s_fifo_put(&s->rx, NULL, len - from_mic);
}

/* bytes the guest may still push: one fifo ahead of the word clock while it runs */
static size_t i2s_tx_credit(S5L8930I2SState *s)
{
    uint64_t allowed = I2S_TX_LEAD;

    if (s->tx_on) {
        int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
        uint64_t frames = muldiv64(MAX(now - s->tx_start_ns, 0), s->rate, NANOSECONDS_PER_SECOND);

        allowed += frames * I2S_FRAME_BYTES;
    }
    return allowed > s->tx_pushed ? allowed - s->tx_pushed : 0;
}

static size_t i2s_dma_push(void *opaque, const uint8_t *buf, size_t len)
{
    S5L8930I2SState *s = opaque;
    size_t got = MIN(len, i2s_tx_credit(s));
    size_t free = i2s_fifo_free(&s->tx);

    if (got > free) {
        size_t over = QEMU_ALIGN_UP(got - free, I2S_FRAME_BYTES);

        i2s_fifo_take(&s->tx, NULL, MIN(over, (size_t)s->tx.len));
    }
    got = i2s_fifo_put(&s->tx, buf, got);
    s->tx_pushed += got;
    i2s_rx_clock(s, got);
    return got;
}

static void i2s_follow_rate(S5L8930I2SState *s);

static void i2s_pace_tick(void *opaque)
{
    S5L8930I2SState *s = opaque;

    i2s_follow_rate(s);
    i2s_kick(s);
    timer_mod(s->pace_timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + I2S_PACE_PERIOD_NS);
}

static size_t i2s_dma_pull(void *opaque, uint8_t *buf, size_t len)
{
    S5L8930I2SState *s = opaque;

    return i2s_fifo_take(&s->rx, buf, len);
}

/* frames of the sample clock elapsed since *last, advancing *last by exactly that many */
static uint64_t i2s_clock_frames(S5L8930I2SState *s, int64_t now, int64_t *last)
{
    uint64_t frames = muldiv64(now - *last, s->rate, NANOSECONDS_PER_SECOND);

    *last += muldiv64(frames, NANOSECONDS_PER_SECOND, s->rate);
    return frames;
}

/* host voice callback: free is how many bytes the backend can take right now */
static void i2s_audio_out_cb(void *opaque, int free)
{
    S5L8930I2SState *s = opaque;
    size_t avail = MIN((size_t)MAX(free, 0), s->tx.len);

    while (avail) {
        size_t run = MIN(avail, s->tx.size - s->tx.head);
        size_t wrote = audio_be_write(s->audio_be, s->voice, s->tx.buf + s->tx.head, run);

        if (!wrote) {
            break;
        }
        i2s_fifo_take(&s->tx, NULL, wrote);
        avail -= wrote;
    }
    i2s_kick(s);
}

/* host capture callback: avail is how many recorded bytes the backend holds */
static void i2s_audio_in_cb(void *opaque, int avail)
{
    S5L8930I2SState *s = opaque;
    size_t left = MAX(avail, 0);

    if (!s->voice_in) {
        return;
    }
    /*
     * when the guest falls behind the microphone, drop the oldest samples so
     * the backlog never grows into latency
     */
    if (left > i2s_fifo_free(&s->mic)) {
        size_t over = QEMU_ALIGN_UP(left - i2s_fifo_free(&s->mic), I2S_FRAME_BYTES);

        i2s_fifo_take(&s->mic, NULL, over);
    }
    while (left && i2s_fifo_free(&s->mic)) {
        uint32_t tail = (s->mic.head + s->mic.len) % s->mic.size;
        size_t run = MIN(left, MIN(i2s_fifo_free(&s->mic), s->mic.size - tail));
        size_t got = audio_be_read(s->audio_be, s->voice_in, s->mic.buf + tail, run);

        if (!got) {
            break;
        }
        s->mic.len += got;
        left -= MIN(left, got);
    }
    /* with transmit idle the microphone itself is the word clock */
    if (s->rx_on && !s->tx_on) {
        i2s_fifo_move(&s->rx, &s->mic, s->mic.len);
        i2s_kick(s);
    }
}

static void i2s_sink_tick(void *opaque)
{
    S5L8930I2SState *s = opaque;
    int64_t now;
    uint64_t frames;

    i2s_follow_rate(s);
    now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    frames = i2s_clock_frames(s, now, &s->sink_last_ns);

    if (frames) {
        i2s_fifo_take(&s->tx, NULL, MIN(frames * I2S_FRAME_BYTES, (uint64_t)s->tx.len));
        i2s_kick(s);
    }
    timer_mod(s->sink_timer, now + I2S_TIMER_PERIOD_NS);
}

static void i2s_source_tick(void *opaque)
{
    S5L8930I2SState *s = opaque;
    int64_t now;
    uint64_t frames;

    i2s_follow_rate(s);
    now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    frames = i2s_clock_frames(s, now, &s->source_last_ns);

    if (frames) {
        /* with no host microphone the guest records silence at the real rate */
        i2s_fifo_put(&s->rx, NULL, MIN(frames * I2S_FRAME_BYTES, (uint64_t)s->rx.size));
        i2s_kick(s);
    }
    timer_mod(s->source_timer, now + I2S_TIMER_PERIOD_NS);
}

/*
 * receive needs a clock of its own only while transmit is idle and there is no
 * host microphone to pace it; otherwise transmit or the microphone clocks it
 */
static void i2s_update_source(S5L8930I2SState *s)
{
    bool want = s->rx_on && !s->tx_on && !s->voice_in;

    if (want && !timer_pending(s->source_timer)) {
        s->source_last_ns = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
        timer_mod(s->source_timer, s->source_last_ns + I2S_TIMER_PERIOD_NS);
    } else if (!want) {
        timer_del(s->source_timer);
    }
}

static void i2s_mic_open(S5L8930I2SState *s);
static void i2s_mic_close(S5L8930I2SState *s);

static bool i2s_open_voice(S5L8930I2SState *s)
{
    struct audsettings as = {
        .freq = s->rate,
        .nchannels = 2,
        .fmt = AUDIO_FORMAT_S16,
    };

    /* an open voice is reconfigured in place, so the host stream follows a new rate */
    s->voice = audio_be_open_out(s->audio_be, s->voice, "s5l8930-i2s", s, i2s_audio_out_cb, &as);
    return s->voice != NULL;
}

/* the rate ios programmed for this interface, or the fixed one without a clock word */
static uint32_t i2s_programmed_rate(S5L8930I2SState *s)
{
    uint32_t bclk, rate;

    if (!s->pmgr || !s->rate_reg) {
        return s->sample_rate;
    }
    bclk = s5l8930_pmgr_reg(s->pmgr, s->rate_reg);
    rate = bclk / I2S_BITS_PER_FRAME;
    if (rate < I2S_MIN_RATE || rate > I2S_MAX_RATE) {
        return s->sample_rate;
    }
    return rate;
}

/* called as a stream starts and on every clock tick: moves the voices and timers to the programmed rate */
static void i2s_follow_rate(S5L8930I2SState *s)
{
    uint32_t rate = i2s_programmed_rate(s);
    bool mic = s->voice_in != NULL;

    if (rate == s->rate) {
        return;
    }
    s->rate = rate;
    if (s->voice) {
        if (!i2s_open_voice(s)) {
            warn_report_once("s5l8930-i2s: cannot reopen the host audio voice at %u hz", rate);
        } else if (s->tx_on) {
            /* a reopened voice starts idle */
            audio_be_set_active_out(s->audio_be, s->voice, true);
        }
    }
    if (mic) {
        i2s_mic_close(s);
        i2s_mic_open(s);
    }
    /* frame counting restarts at the new rate */
    s->sink_last_ns = s->source_last_ns = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    s->tx_start_ns = s->sink_last_ns;
    s->tx_pushed = s->tx.len;
}

/* starts or stops draining the transmit fifo to follow txcom */
static void i2s_update_tx(S5L8930I2SState *s)
{
    bool on = i2s_com_enabled(s, I2S_TXCOM);

    if (on == s->tx_on) {
        return;
    }
    s->tx_on = on;
    if (on) {
        i2s_follow_rate(s);
        /* what the fifo took before the start counts against the lead */
        s->tx_start_ns = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
        s->tx_pushed = s->tx.len;
        timer_mod(s->pace_timer, s->tx_start_ns + I2S_PACE_PERIOD_NS);
    } else {
        timer_del(s->pace_timer);
        s->tx_pushed = 0;
        /* a stopped interface drops what it had queued, like the hardware fifo flush */
        i2s_fifo_take(&s->tx, NULL, s->tx.len);
    }
    if (s->voice) {
        audio_be_set_active_out(s->audio_be, s->voice, on);
    } else if (on) {
        s->sink_last_ns = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
        timer_mod(s->sink_timer, s->sink_last_ns + I2S_TIMER_PERIOD_NS);
    } else {
        timer_del(s->sink_timer);
    }
    i2s_update_source(s);
    if (!on) {
        /* the flush freed the whole fifo, so a channel stalled on it can move on */
        i2s_kick(s);
    }
}

/*
 * the host capture stream exists only while the guest records, so the desktop
 * shows the microphone in use exactly then
 */
static void i2s_mic_open(S5L8930I2SState *s)
{
    struct audsettings as = {
        .freq = s->rate,
        .nchannels = 2,
        .fmt = AUDIO_FORMAT_S16,
    };

    if (!s->audio_be || s->voice_in) {
        return;
    }
    s->voice_in = audio_be_open_in(s->audio_be, NULL, "s5l8930-i2s-mic", s, i2s_audio_in_cb, &as);
    if (!s->voice_in) {
        warn_report_once("s5l8930-i2s: cannot open the host microphone, recording silence");
        return;
    }
    audio_be_set_active_in(s->audio_be, s->voice_in, true);
}

static void i2s_mic_close(S5L8930I2SState *s)
{
    if (s->voice_in) {
        audio_be_close_in(s->audio_be, s->voice_in);
        s->voice_in = NULL;
    }
    i2s_fifo_take(&s->mic, NULL, s->mic.len);
    s->mic_primed = false;
}

/* starts or stops filling the receive fifo (and the host microphone) to follow rxcom */
static void i2s_update_rx(S5L8930I2SState *s)
{
    bool on = i2s_com_enabled(s, I2S_RXCOM);

    if (on == s->rx_on) {
        return;
    }
    s->rx_on = on;
    if (on) {
        i2s_follow_rate(s);
        i2s_mic_open(s);
    } else {
        i2s_mic_close(s);
        /* stale samples must not open the next recording */
        i2s_fifo_take(&s->rx, NULL, s->rx.len);
    }
    i2s_update_source(s);
}

static uint64_t i2s_read(void *opaque, hwaddr offset, unsigned size)
{
    S5L8930I2SState *s = opaque;
    uint32_t v = s->regs[offset / 4];

    if (offset == S5L8930_I2S_RXDATA) {
        /* programmed i/o out of the fifo; the driver uses dma, but keep it consistent */
        uint8_t sample[4] = { 0 };

        i2s_fifo_take(&s->rx, sample, sizeof(sample));
        v = ldl_le_p(sample);
        i2s_kick(s);
    }
    /* the interface reports running as soon as any mode has been programmed */
    if (offset == I2S_CONTROL && (v & ~I2S_CONTROL_RUNNING)) {
        v |= I2S_CONTROL_RUNNING;
    }
    qemu_log_mask(LOG_UNIMP, "s5l8930-i2s: read  0x%03" HWADDR_PRIx " = 0x%08x\n",
                  offset, v);
    return v;
}

static void i2s_write(void *opaque, hwaddr offset, uint64_t value, unsigned size)
{
    S5L8930I2SState *s = opaque;

    qemu_log_mask(LOG_UNIMP, "s5l8930-i2s: write 0x%03" HWADDR_PRIx " = 0x%08" PRIx64 "\n",
                  offset, value);
    if (offset == S5L8930_I2S_TXDATA) {
        /* programmed i/o into the fifo; the driver uses dma, but keep it consistent */
        uint8_t sample[4];

        stl_le_p(sample, value);
        i2s_dma_push(s, sample, sizeof(sample));
        return;
    }
    if (offset == S5L8930_I2S_RXDATA) {
        /* the receive fifo is filled by the codec side only */
        return;
    }
    /* the running bit is status, never stored from the host side */
    if (offset == I2S_CONTROL) {
        value &= ~I2S_CONTROL_RUNNING;
    }
    s->regs[offset / 4] = value;
    if (offset == I2S_TXCOM) {
        i2s_update_tx(s);
    } else if (offset == I2S_RXCOM) {
        i2s_update_rx(s);
    }
}

static const MemoryRegionOps i2s_ops = {
    .read = i2s_read,
    .write = i2s_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = {
        .min_access_size = 4,
        .max_access_size = 4,
    },
};

void s5l8930_i2s_connect_cdma(S5L8930I2SState *s, S5L8930CDMAState *cdma, hwaddr base)
{
    S5L8930CDMAPeripheral tx = {
        .fifo_addr = base + S5L8930_I2S_TXDATA,
        .push = i2s_dma_push,
        .opaque = s,
    };
    S5L8930CDMAPeripheral rx = {
        .fifo_addr = base + S5L8930_I2S_RXDATA,
        .pull = i2s_dma_pull,
        .opaque = s,
    };

    s->cdma = cdma;
    s5l8930_cdma_register_peripheral(cdma, &tx);
    s5l8930_cdma_register_peripheral(cdma, &rx);
}

static void i2s_reset_hold(Object *obj, ResetType type)
{
    S5L8930I2SState *s = S5L8930_I2S(obj);

    memset(s->regs, 0, sizeof(s->regs));
    s->tx.head = s->tx.len = 0;
    s->rx.head = s->rx.len = 0;
    s->mic.head = s->mic.len = 0;
    /* forces the voices or timers off to match the cleared txcom and rxcom */
    s->tx_on = true;
    s->rx_on = true;
    i2s_update_tx(s);
    i2s_update_rx(s);
}

static void i2s_init(Object *obj)
{
    S5L8930I2SState *s = S5L8930_I2S(obj);

    memory_region_init_io(&s->iomem, obj, &i2s_ops, s, "s5l8930-i2s", S5L8930_I2S_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->iomem);
    /* one fifo of lead plus room for the host to lag a while without drops */
    s->tx.size = S5L8930_I2S_RX_FIFO_SIZE;
    s->pace_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, i2s_pace_tick, s);
    s->rx.size = S5L8930_I2S_RX_FIFO_SIZE;
    /* room for the prefill plus a host burst on top of it */
    s->mic.size = S5L8930_I2S_RX_FIFO_SIZE;

    s->sink_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, i2s_sink_tick, s);
    s->source_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, i2s_source_tick, s);
}

static void i2s_finalize(Object *obj)
{
    S5L8930I2SState *s = S5L8930_I2S(obj);

    timer_free(s->pace_timer);
    timer_free(s->sink_timer);
    timer_free(s->source_timer);
}

static void i2s_realize(DeviceState *dev, Error **errp)
{
    S5L8930I2SState *s = S5L8930_I2S(dev);
    if (s->sample_rate < I2S_MIN_RATE || s->sample_rate > I2S_MAX_RATE) {
        error_setg(errp, "s5l8930-i2s: sample-rate %u out of range", s->sample_rate);
        return;
    }
    s->rate = s->sample_rate;
    /* only a controller given an audiodev talks to the host; the others run on timers */
    if (!s->audio_be) {
        return;
    }
    if (!audio_be_check(&s->audio_be, errp)) {
        return;
    }
    if (!i2s_open_voice(s)) {
        error_setg(errp, "s5l8930-i2s: cannot open the host audio voice");
    }
}

static void i2s_unrealize(DeviceState *dev)
{
    S5L8930I2SState *s = S5L8930_I2S(dev);

    i2s_mic_close(s);
    if (s->voice) {
        audio_be_close_out(s->audio_be, s->voice);
        s->voice = NULL;
    }
}

static bool i2s_fifo_valid(const S5L8930I2SFifo *f)
{
    return f->head < f->size && f->len <= f->size;
}

static int i2s_post_load(void *opaque, int version_id)
{
    S5L8930I2SState *s = opaque;

    if (!i2s_fifo_valid(&s->tx) || !i2s_fifo_valid(&s->rx)) {
        return -EINVAL;
    }
    /* the voices restart at the rate ios last programmed */
    s->rate = s->sample_rate;
    /* tx_on and rx_on mirror txcom and rxcom; recompute them so voices and timers follow */
    s->tx_on = !i2s_com_enabled(s, I2S_TXCOM);
    s->rx_on = !i2s_com_enabled(s, I2S_RXCOM);
    i2s_update_tx(s);
    i2s_update_rx(s);
    return 0;
}

static const VMStateDescription i2s_vmstate = {
    .name = TYPE_S5L8930_I2S,
    .version_id = 4,
    .minimum_version_id = 1,
    .post_load = i2s_post_load,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32_ARRAY(regs, S5L8930I2SState, S5L8930_I2S_SIZE / 4),
        /* versions 2 and 3 used only the first S5L8930_I2S_FIFO_SIZE bytes of the transmit fifo */
        VMSTATE_STATIC_BUFFER(tx.buf, S5L8930I2SState, 2, NULL, 0, S5L8930_I2S_FIFO_SIZE),
        VMSTATE_BUFFER_START_MIDDLE_V(tx.buf, S5L8930I2SState, S5L8930_I2S_FIFO_SIZE, 4),
        VMSTATE_UINT32_V(tx.head, S5L8930I2SState, 2),
        VMSTATE_UINT32_V(tx.len, S5L8930I2SState, 2),
        VMSTATE_INT64_V(sink_last_ns, S5L8930I2SState, 2),
        VMSTATE_BUFFER_V(rx.buf, S5L8930I2SState, 3),
        VMSTATE_UINT32_V(rx.head, S5L8930I2SState, 3),
        VMSTATE_UINT32_V(rx.len, S5L8930I2SState, 3),
        VMSTATE_INT64_V(source_last_ns, S5L8930I2SState, 3),
        VMSTATE_END_OF_LIST()
    },
};

static const Property i2s_properties[] = {
    DEFINE_AUDIO_PROPERTIES(S5L8930I2SState, audio_be),
    DEFINE_PROP_UINT32("sample-rate", S5L8930I2SState, sample_rate, 44100),
    DEFINE_PROP_LINK("pmgr", S5L8930I2SState, pmgr, TYPE_S5L8930_PMGR, S5L8930PMGRState *),
    DEFINE_PROP_UINT32("rate-reg", S5L8930I2SState, rate_reg, 0),
};

static void i2s_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    ResettableClass *rc = RESETTABLE_CLASS(klass);

    rc->phases.hold = i2s_reset_hold;
    dc->realize = i2s_realize;
    dc->unrealize = i2s_unrealize;
    dc->vmsd = &i2s_vmstate;
    device_class_set_props(dc, i2s_properties);
    dc->user_creatable = false;
}

static const TypeInfo i2s_info = {
    .name = TYPE_S5L8930_I2S,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(S5L8930I2SState),
    .instance_init = i2s_init,
    .instance_finalize = i2s_finalize,
    .class_init = i2s_class_init,
};

static void i2s_register_types(void)
{
    type_register_static(&i2s_info);
}

type_init(i2s_register_types)
