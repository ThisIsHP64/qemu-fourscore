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
 * samples into the transmit fifo at +0x10 (device tree i2s0 dma-channels).
 * recording mirrors it: the driver's stop path clears rxcom (+0x34) next to
 * txcom, each behind its own direction flag, and cdma channel 27 pulls 16 bit
 * stereo from the receive fifo at +0x38. the word clock and the host's side are
 * in audio-stream.c.
 *
 * the sample rate is not visible in the i2s registers: ios writes the bit clock
 * of the interface to a pmgr word (rate-reg), 64 bit clocks per frame. that word
 * drives the clock directly, so a stream follows it while it runs: unity games
 * drop a running stream to 24 khz without restarting it.
 * the sample-rate property covers controllers without that word.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "migration/vmstate.h"
#include "hw/core/qdev-properties.h"
#include "hw/arm/s5l8930/i2s.h"

#define I2S_CONTROL         0x00
#define I2S_CONTROL_RUNNING (1u << 1)
#define I2S_TXCOM           0x08
#define I2S_RXCOM           0x34
#define I2S_COM_ENABLE      (1u << 1)
#define I2S_COM_DMA         (1u << 2)

#define I2S_BITS_PER_FRAME  64
/* of the transmit fifo in saved states before version 4 */
#define I2S_OLD_FIFO_SIZE   (S5L8930_AUDIO_FIFO_SIZE / 2)

static bool i2s_com_enabled(S5L8930I2SState *s, hwaddr com)
{
    uint32_t want = I2S_COM_ENABLE | I2S_COM_DMA;

    return (s->regs[com / 4] & want) == want;
}

static S5L8930AudioFormat i2s_format(void *opaque)
{
    S5L8930I2SState *s = opaque;
    S5L8930AudioFormat format = { .channels = 2, .sample_bytes = 2, .rx_frame = 4 };

    if (s->pmgr && s->rate_reg) {
        format.rate = s5l8930_pmgr_reg(s->pmgr, s->rate_reg) / I2S_BITS_PER_FRAME;
    }
    return format;
}

static const S5L8930AudioStreamOps i2s_stream_ops = {
    .format = i2s_format,
    .microphone = true,
};

static uint64_t i2s_read(void *opaque, hwaddr offset, unsigned size)
{
    S5L8930I2SState *s = opaque;
    uint32_t v = s->regs[offset / 4];

    if (offset == S5L8930_I2S_RXDATA) {
        /* programmed i/o out of the fifo; the driver uses dma, but keep it consistent */
        uint8_t sample[4] = { 0 };

        s5l8930_audio_stream_pull(&s->stream, sample, sizeof(sample));
        v = ldl_le_p(sample);
        if (s->stream.cdma) {
            s5l8930_cdma_kick(s->stream.cdma);
        }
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
        s5l8930_audio_stream_push(&s->stream, sample, sizeof(sample));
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
        s5l8930_audio_stream_set_tx(&s->stream, i2s_com_enabled(s, I2S_TXCOM));
    } else if (offset == I2S_RXCOM) {
        s5l8930_audio_stream_set_rx(&s->stream, i2s_com_enabled(s, I2S_RXCOM));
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
        .push = s5l8930_audio_stream_push,
        .opaque = &s->stream,
    };
    S5L8930CDMAPeripheral rx = {
        .fifo_addr = base + S5L8930_I2S_RXDATA,
        .pull = s5l8930_audio_stream_pull,
        .opaque = &s->stream,
    };

    s->stream.cdma = cdma;
    s5l8930_cdma_register_peripheral(cdma, &tx);
    s5l8930_cdma_register_peripheral(cdma, &rx);
}

static void i2s_reset_hold(Object *obj, ResetType type)
{
    S5L8930I2SState *s = S5L8930_I2S(obj);

    memset(s->regs, 0, sizeof(s->regs));
    s5l8930_audio_stream_reset(&s->stream);
}

static void i2s_init(Object *obj)
{
    S5L8930I2SState *s = S5L8930_I2S(obj);

    memory_region_init_io(&s->iomem, obj, &i2s_ops, s, "s5l8930-i2s", S5L8930_I2S_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->iomem);
    s5l8930_audio_stream_init(&s->stream, &i2s_stream_ops, s);
}

static void i2s_finalize(Object *obj)
{
    s5l8930_audio_stream_finalize(&S5L8930_I2S(obj)->stream);
}

static void i2s_realize(DeviceState *dev, Error **errp)
{
    s5l8930_audio_stream_realize(&S5L8930_I2S(dev)->stream, TYPE_S5L8930_I2S, errp);
}

static void i2s_unrealize(DeviceState *dev)
{
    s5l8930_audio_stream_unrealize(&S5L8930_I2S(dev)->stream);
}

static int i2s_post_load(void *opaque, int version_id)
{
    S5L8930I2SState *s = opaque;

    return s5l8930_audio_stream_post_load(&s->stream, i2s_com_enabled(s, I2S_TXCOM),
                                          i2s_com_enabled(s, I2S_RXCOM));
}

static const VMStateDescription i2s_vmstate = {
    .name = TYPE_S5L8930_I2S,
    .version_id = 4,
    .minimum_version_id = 1,
    .post_load = i2s_post_load,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32_ARRAY(regs, S5L8930I2SState, S5L8930_I2S_SIZE / 4),
        /* versions 2 and 3 used only the first half of the transmit fifo */
        VMSTATE_STATIC_BUFFER(stream.tx.buf, S5L8930I2SState, 2, NULL, 0, I2S_OLD_FIFO_SIZE),
        VMSTATE_BUFFER_START_MIDDLE_V(stream.tx.buf, S5L8930I2SState, I2S_OLD_FIFO_SIZE, 4),
        VMSTATE_UINT32_V(stream.tx.head, S5L8930I2SState, 2),
        VMSTATE_UINT32_V(stream.tx.len, S5L8930I2SState, 2),
        VMSTATE_INT64_V(stream.sink_last_ns, S5L8930I2SState, 2),
        VMSTATE_BUFFER_V(stream.rx.buf, S5L8930I2SState, 3),
        VMSTATE_UINT32_V(stream.rx.head, S5L8930I2SState, 3),
        VMSTATE_UINT32_V(stream.rx.len, S5L8930I2SState, 3),
        VMSTATE_INT64_V(stream.source_last_ns, S5L8930I2SState, 3),
        VMSTATE_END_OF_LIST()
    },
};

static const Property i2s_properties[] = {
    DEFINE_AUDIO_PROPERTIES(S5L8930I2SState, stream.audio_be),
    DEFINE_PROP_UINT32("sample-rate", S5L8930I2SState, stream.default_rate, 44100),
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
