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
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "qapi/error.h"
#include "migration/vmstate.h"
#include "hw/core/qdev-properties.h"
#include "hw/arm/s5l8930/i2s.h"

#define I2S_CONTROL         0x00
#define I2S_CONTROL_RUNNING (1u << 1)
#define I2S_TXCOM           0x08
#define I2S_TXCOM_ENABLE    (1u << 1)
#define I2S_TXCOM_DMA       (1u << 2)

#define I2S_FRAME_BYTES     4
#define I2S_SINK_PERIOD_NS  (10 * SCALE_MS)

static bool i2s_tx_enabled(S5L8930I2SState *s)
{
    uint32_t want = I2S_TXCOM_ENABLE | I2S_TXCOM_DMA;

    return (s->regs[I2S_TXCOM / 4] & want) == want;
}

/* removes up to len bytes from the fifo into buf (NULL discards) and returns the count */
static size_t i2s_fifo_take(S5L8930I2SState *s, uint8_t *buf, size_t len)
{
    size_t done = 0;

    len = MIN(len, s->fifo_len);
    while (done < len) {
        size_t run = MIN(len - done, S5L8930_I2S_FIFO_SIZE - s->fifo_head);

        if (buf) {
            memcpy(buf + done, s->fifo + s->fifo_head, run);
        }
        s->fifo_head = (s->fifo_head + run) % S5L8930_I2S_FIFO_SIZE;
        s->fifo_len -= run;
        done += run;
    }
    return done;
}

static size_t i2s_dma_push(void *opaque, const uint8_t *buf, size_t len)
{
    S5L8930I2SState *s = opaque;
    size_t done = 0;

    len = MIN(len, S5L8930_I2S_FIFO_SIZE - s->fifo_len);
    while (done < len) {
        uint32_t tail = (s->fifo_head + s->fifo_len) % S5L8930_I2S_FIFO_SIZE;
        size_t run = MIN(len - done, S5L8930_I2S_FIFO_SIZE - tail);

        memcpy(s->fifo + tail, buf + done, run);
        s->fifo_len += run;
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

/* host voice callback: free is how many bytes the backend can take right now */
static void i2s_audio_out_cb(void *opaque, int free)
{
    S5L8930I2SState *s = opaque;
    size_t avail = MIN((size_t)MAX(free, 0), s->fifo_len);

    while (avail) {
        size_t run = MIN(avail, S5L8930_I2S_FIFO_SIZE - s->fifo_head);
        size_t wrote = audio_be_write(s->audio_be, s->voice, s->fifo + s->fifo_head, run);

        if (!wrote) {
            break;
        }
        i2s_fifo_take(s, NULL, wrote);
        avail -= wrote;
    }
    i2s_kick(s);
}

static void i2s_sink_tick(void *opaque)
{
    S5L8930I2SState *s = opaque;
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    uint64_t frames = muldiv64(now - s->sink_last_ns, s->sample_rate, NANOSECONDS_PER_SECOND);

    if (frames) {
        s->sink_last_ns += muldiv64(frames, NANOSECONDS_PER_SECOND, s->sample_rate);
        i2s_fifo_take(s, NULL, MIN(frames * I2S_FRAME_BYTES, (uint64_t)s->fifo_len));
        i2s_kick(s);
    }
    timer_mod(s->sink_timer, now + I2S_SINK_PERIOD_NS);
}

/* starts or stops draining the fifo to follow txcom */
static void i2s_update_tx(S5L8930I2SState *s)
{
    bool on = i2s_tx_enabled(s);

    if (on == s->tx_on) {
        return;
    }
    s->tx_on = on;
    if (!on) {
        /* a stopped interface drops what it had queued, like the hardware fifo flush */
        i2s_fifo_take(s, NULL, s->fifo_len);
    }
    if (s->voice) {
        audio_be_set_active_out(s->audio_be, s->voice, on);
    } else if (on) {
        s->sink_last_ns = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
        timer_mod(s->sink_timer, s->sink_last_ns + I2S_SINK_PERIOD_NS);
    } else {
        timer_del(s->sink_timer);
    }
    if (!on) {
        /* the flush freed the whole fifo, so a channel stalled on it can move on */
        i2s_kick(s);
    }
}

static uint64_t i2s_read(void *opaque, hwaddr offset, unsigned size)
{
    S5L8930I2SState *s = opaque;
    uint32_t v = s->regs[offset / 4];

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
    /* the running bit is status, never stored from the host side */
    if (offset == I2S_CONTROL) {
        value &= ~I2S_CONTROL_RUNNING;
    }
    s->regs[offset / 4] = value;
    if (offset == I2S_TXCOM) {
        i2s_update_tx(s);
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

    s->cdma = cdma;
    s5l8930_cdma_register_peripheral(cdma, &tx);
}

static void i2s_reset_hold(Object *obj, ResetType type)
{
    S5L8930I2SState *s = S5L8930_I2S(obj);

    memset(s->regs, 0, sizeof(s->regs));
    s->fifo_head = 0;
    s->fifo_len = 0;
    s->tx_on = true;
    /* forces the voice or sink timer off to match the cleared txcom */
    i2s_update_tx(s);
}

static void i2s_init(Object *obj)
{
    S5L8930I2SState *s = S5L8930_I2S(obj);

    memory_region_init_io(&s->iomem, obj, &i2s_ops, s, "s5l8930-i2s", S5L8930_I2S_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->iomem);
    s->sink_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, i2s_sink_tick, s);
}

static void i2s_finalize(Object *obj)
{
    timer_free(S5L8930_I2S(obj)->sink_timer);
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
    /* only a controller given an audiodev talks to the host; the others drain on a timer */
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

    if (s->voice) {
        audio_be_close_out(s->audio_be, s->voice);
        s->voice = NULL;
    }
}

static int i2s_post_load(void *opaque, int version_id)
{
    S5L8930I2SState *s = opaque;

    if (s->fifo_head >= S5L8930_I2S_FIFO_SIZE || s->fifo_len > S5L8930_I2S_FIFO_SIZE) {
        return -EINVAL;
    }
    /* tx_on mirrors txcom; recompute it so the voice or timer state follows */
    s->tx_on = !i2s_tx_enabled(s);
    i2s_update_tx(s);
    return 0;
}

static const VMStateDescription i2s_vmstate = {
    .name = TYPE_S5L8930_I2S,
    .version_id = 2,
    .minimum_version_id = 1,
    .post_load = i2s_post_load,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32_ARRAY(regs, S5L8930I2SState, S5L8930_I2S_SIZE / 4),
        VMSTATE_UINT8_ARRAY_V(fifo, S5L8930I2SState, S5L8930_I2S_FIFO_SIZE, 2),
        VMSTATE_UINT32_V(fifo_head, S5L8930I2SState, 2),
        VMSTATE_UINT32_V(fifo_len, S5L8930I2SState, 2),
        VMSTATE_INT64_V(sink_last_ns, S5L8930I2SState, 2),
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
