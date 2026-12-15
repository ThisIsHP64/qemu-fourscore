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
 * fifo here only accepts what fits, and the host audio voice (or, without an
 * audiodev, a timer running at the sample rate) drains it and kicks the dma
 * engine, so the guest is paced by the audio clock exactly like on hardware.
 * the sample rate is not visible in the i2s registers (mclk comes from pmgr),
 * hence the sample-rate property.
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
 */
static void i2s_rx_clock(S5L8930I2SState *s, size_t len)
{
    size_t from_mic;

    if (!s->rx_on) {
        return;
    }
    len = MIN(len, i2s_fifo_free(&s->rx));
    from_mic = i2s_fifo_move(&s->rx, &s->mic, QEMU_ALIGN_DOWN(MIN(len, s->mic.len), I2S_FRAME_BYTES));
    i2s_fifo_put(&s->rx, NULL, len - from_mic);
}

static size_t i2s_dma_push(void *opaque, const uint8_t *buf, size_t len)
{
    S5L8930I2SState *s = opaque;
    size_t got = i2s_fifo_put(&s->tx, buf, len);

    i2s_rx_clock(s, got);
    return got;
}

static size_t i2s_dma_pull(void *opaque, uint8_t *buf, size_t len)
{
    S5L8930I2SState *s = opaque;

    return i2s_fifo_take(&s->rx, buf, len);
}

/* frames of the sample clock elapsed since *last, advancing *last by exactly that many */
static uint64_t i2s_clock_frames(S5L8930I2SState *s, int64_t now, int64_t *last)
{
    uint64_t frames = muldiv64(now - *last, s->sample_rate, NANOSECONDS_PER_SECOND);

    *last += muldiv64(frames, NANOSECONDS_PER_SECOND, s->sample_rate);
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
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    uint64_t frames = i2s_clock_frames(s, now, &s->sink_last_ns);

    if (frames) {
        i2s_fifo_take(&s->tx, NULL, MIN(frames * I2S_FRAME_BYTES, (uint64_t)s->tx.len));
        i2s_kick(s);
    }
    timer_mod(s->sink_timer, now + I2S_TIMER_PERIOD_NS);
}

static void i2s_source_tick(void *opaque)
{
    S5L8930I2SState *s = opaque;
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    uint64_t frames = i2s_clock_frames(s, now, &s->source_last_ns);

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

/* starts or stops draining the transmit fifo to follow txcom */
static void i2s_update_tx(S5L8930I2SState *s)
{
    bool on = i2s_com_enabled(s, I2S_TXCOM);

    if (on == s->tx_on) {
        return;
    }
    s->tx_on = on;
    if (!on) {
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
        .freq = s->sample_rate,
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
    s->tx.size = S5L8930_I2S_FIFO_SIZE;
    s->rx.size = S5L8930_I2S_RX_FIFO_SIZE;
    s->mic.size = S5L8930_I2S_FIFO_SIZE;
    s->sink_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, i2s_sink_tick, s);
    s->source_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, i2s_source_tick, s);
}

static void i2s_finalize(Object *obj)
{
    S5L8930I2SState *s = S5L8930_I2S(obj);

    timer_free(s->sink_timer);
    timer_free(s->source_timer);
}

static void i2s_realize(DeviceState *dev, Error **errp)
{
    S5L8930I2SState *s = S5L8930_I2S(dev);
    struct audsettings as = {
        .freq = s->sample_rate,
        .nchannels = 2,
        .fmt = AUDIO_FORMAT_S16,
    };

    if (!s->sample_rate || s->sample_rate > 192000) {
        error_setg(errp, "s5l8930-i2s: sample-rate %u out of range", s->sample_rate);
        return;
    }
    /* only a controller given an audiodev talks to the host; the others run on timers */
    if (!s->audio_be) {
        return;
    }
    if (!audio_be_check(&s->audio_be, errp)) {
        return;
    }
    s->voice = audio_be_open_out(s->audio_be, NULL, "s5l8930-i2s", s, i2s_audio_out_cb, &as);
    if (!s->voice) {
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
    /* tx_on and rx_on mirror txcom and rxcom; recompute them so voices and timers follow */
    s->tx_on = !i2s_com_enabled(s, I2S_TXCOM);
    s->rx_on = !i2s_com_enabled(s, I2S_RXCOM);
    i2s_update_tx(s);
    i2s_update_rx(s);
    return 0;
}

static const VMStateDescription i2s_vmstate = {
    .name = TYPE_S5L8930_I2S,
    .version_id = 3,
    .minimum_version_id = 1,
    .post_load = i2s_post_load,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32_ARRAY(regs, S5L8930I2SState, S5L8930_I2S_SIZE / 4),
        /* the transmit fifo only ever uses its first S5L8930_I2S_FIFO_SIZE bytes */
        VMSTATE_STATIC_BUFFER(tx.buf, S5L8930I2SState, 2, NULL, 0, S5L8930_I2S_FIFO_SIZE),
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
