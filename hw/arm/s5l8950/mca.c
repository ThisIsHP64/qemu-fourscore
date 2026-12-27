/*
 * fourscore s5l8950x mca audio port
 *
 * the a6 has two: mca0 carries the reference port of the codec, which the speaker's amplifier shares, and mca1
 * carries call audio. register use comes from AppleAE2Audio in ios 7.0.6 (0x80bd3000):
 *   0x08  samples are right aligned by 32 less their bits: transmit in bits 5:0 and receive in 13:8
 *   0x0c  frame: bit 0 is set when this port makes the clocks, bits 11:8 are half the generator clocks per bit clock
 *         less 1, bits 16:12 the slots less 1, and bits 22:20 the slot width
 *   0x18  transmit: bit 0 runs it, bits 15:8 delay the first slot; 0x24 is the mask of the slots it fills
 *   0x2c  receive, with 0x38, likewise
 *   0x28  transmit fifo, and 0x3c the receive one
 *   0x40  frame, overflow, and underflow errors, cleared by writing them; none ever happens here
 *   0x44  resets the fifos: 1 both, 0x100 transmit, 0x200 receive; the driver waits for it to read 0
 * the samples of the filled slots follow each other in the fifos. the amplifier returns its voltage and current on the
 * receive slots, for the driver to work out how hot the speaker is; they read as silence, so it is never hot.
 *
 * while the port makes no clocks its rate is that of the part which does: the amplifier while the speaker plays.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qapi/error.h"
#include "qemu/module.h"
#include "hw/arm/s5l8950/mca.h"
#include "hw/core/qdev-properties.h"
#include "migration/vmstate.h"

#define MCA_FORMAT          0x08
#define FORMAT_TX_SHIFT(v)  ((v) & 0x3f)
#define FORMAT_RX_SHIFT(v)  (((v) >> 8) & 0x3f)
#define MCA_FRAME           0x0c
#define FRAME_MASTER        (1u << 0)
#define FRAME_DIVIDER(v)    (2 * ((((v) >> 8) & 0xf) + 1))
#define FRAME_SLOTS(v)      ((((v) >> 12) & 0x1f) + 1)
#define FRAME_WIDTH(v)      (((v) >> 20) & 0x7)
#define MCA_TX_CONFIG       0x18
#define MCA_TX_SLOTS        0x24
#define MCA_RX_CONFIG       0x2c
#define MCA_RX_SLOTS        0x38
#define CONFIG_ENABLE       (1u << 0)
#define MCA_STATUS          0x40
#define MCA_RESET           0x44
#define MCA_WORD_BITS       32

/* bits per slot by the code in the frame register */
static const uint8_t mca_slot_bits[] = { 8, 16, 20, 24, 32, 0, 0, 0 };

static unsigned mca_sample_bytes(unsigned shift)
{
    return MCA_WORD_BITS - MIN(shift, MCA_WORD_BITS) > 16 ? 4 : 2;
}

/* frames per second, or 0 when nothing has set a rate */
static uint32_t mca_rate(S5L8950MCAState *s)
{
    uint32_t frame = s->regs[MCA_FRAME / 4];
    unsigned clocks = FRAME_DIVIDER(frame) * FRAME_SLOTS(frame) * mca_slot_bits[FRAME_WIDTH(frame)];

    if (!(frame & FRAME_MASTER)) {
        return s->line_rate;
    }
    return clocks ? s5l8950_pmgr_nco_hz(s->pmgr, s->nco) / clocks : 0;
}

static S5L8930AudioFormat mca_format(void *opaque)
{
    S5L8950MCAState *s = opaque;
    uint32_t format = s->regs[MCA_FORMAT / 4];

    return (S5L8930AudioFormat) {
        .rate = mca_rate(s),
        /* the host plays one or two channels, and ios fills no more than that */
        .channels = MIN(ctpop32(s->regs[MCA_TX_SLOTS / 4]), 2),
        .sample_bytes = mca_sample_bytes(FORMAT_TX_SHIFT(format)),
        .rx_frame = ctpop32(s->regs[MCA_RX_SLOTS / 4]) * mca_sample_bytes(FORMAT_RX_SHIFT(format)),
    };
}

static const S5L8930AudioStreamOps mca_stream_ops = {
    .format = mca_format,
};

static uint64_t mca_read(void *opaque, hwaddr offset, unsigned size)
{
    S5L8950MCAState *s = opaque;

    if (offset == S5L8950_MCA_RXDATA) {
        uint8_t sample[4] = { 0 };

        s5l8930_audio_stream_pull(&s->stream, sample, sizeof(sample));
        return ldl_le_p(sample);
    }
    return s->regs[offset / 4];
}

static void mca_write(void *opaque, hwaddr offset, uint64_t value, unsigned size)
{
    S5L8950MCAState *s = opaque;

    switch (offset) {
    case S5L8950_MCA_TXDATA: {
        uint8_t sample[4];

        stl_le_p(sample, value);
        s5l8930_audio_stream_push(&s->stream, sample, sizeof(sample));
        return;
    }
    case S5L8950_MCA_RXDATA:
        return;
    case MCA_STATUS:
    case MCA_RESET:
        return;
    }
    s->regs[offset / 4] = value;
    if (offset == MCA_TX_CONFIG) {
        s5l8930_audio_stream_set_tx(&s->stream, value & CONFIG_ENABLE);
    } else if (offset == MCA_RX_CONFIG) {
        s5l8930_audio_stream_set_rx(&s->stream, value & CONFIG_ENABLE);
    }
}

static const MemoryRegionOps mca_ops = {
    .read = mca_read,
    .write = mca_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.min_access_size = 4,
    .valid.max_access_size = 4,
};

void s5l8950_mca_connect_cdma(S5L8950MCAState *s, S5L8930CDMAState *cdma, hwaddr base)
{
    S5L8930CDMAPeripheral tx = {
        .fifo_addr = base + S5L8950_MCA_TXDATA,
        .push = s5l8930_audio_stream_push,
        .opaque = &s->stream,
    };
    S5L8930CDMAPeripheral rx = {
        .fifo_addr = base + S5L8950_MCA_RXDATA,
        .pull = s5l8930_audio_stream_pull,
        .opaque = &s->stream,
    };

    s->stream.cdma = cdma;
    s5l8930_cdma_register_peripheral(cdma, &tx);
    s5l8930_cdma_register_peripheral(cdma, &rx);
}

void s5l8950_mca_set_gain(S5L8950MCAState *s, uint32_t gain)
{
    s->gain = gain;
    s5l8930_audio_stream_set_gain(&s->stream, gain);
}

void s5l8950_mca_set_line_rate(S5L8950MCAState *s, uint32_t rate)
{
    /* the stream takes a new rate up at its next tick */
    s->line_rate = rate;
}

static void mca_reset_hold(Object *obj, ResetType type)
{
    S5L8950MCAState *s = S5L8950_MCA(obj);

    memset(s->regs, 0, sizeof(s->regs));
    s->line_rate = 0;
    s5l8950_mca_set_gain(s, S5L8930_AUDIO_UNITY);
    s5l8930_audio_stream_reset(&s->stream);
}

static void mca_init(Object *obj)
{
    S5L8950MCAState *s = S5L8950_MCA(obj);

    memory_region_init_io(&s->iomem, obj, &mca_ops, s, TYPE_S5L8950_MCA, S5L8950_MCA_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->iomem);
    s5l8930_audio_stream_init(&s->stream, &mca_stream_ops, s);
}

static void mca_finalize(Object *obj)
{
    s5l8930_audio_stream_finalize(&S5L8950_MCA(obj)->stream);
}

static void mca_realize(DeviceState *dev, Error **errp)
{
    S5L8950MCAState *s = S5L8950_MCA(dev);

    if (!s->pmgr) {
        error_setg(errp, "s5l8950-mca: pmgr link not set");
        return;
    }
    s5l8930_audio_stream_realize(&s->stream, TYPE_S5L8950_MCA, errp);
}

static void mca_unrealize(DeviceState *dev)
{
    s5l8930_audio_stream_unrealize(&S5L8950_MCA(dev)->stream);
}

static int mca_post_load(void *opaque, int version_id)
{
    S5L8950MCAState *s = opaque;

    s5l8930_audio_stream_set_gain(&s->stream, s->gain);
    return s5l8930_audio_stream_post_load(&s->stream, s->regs[MCA_TX_CONFIG / 4] & CONFIG_ENABLE,
                                          s->regs[MCA_RX_CONFIG / 4] & CONFIG_ENABLE);
}

static const VMStateDescription mca_vmstate = {
    .name = TYPE_S5L8950_MCA,
    .version_id = 1,
    .minimum_version_id = 1,
    .post_load = mca_post_load,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32_ARRAY(regs, S5L8950MCAState, S5L8950_MCA_SIZE / 4),
        VMSTATE_UINT32(line_rate, S5L8950MCAState),
        VMSTATE_UINT32(gain, S5L8950MCAState),
        VMSTATE_STRUCT(stream, S5L8950MCAState, 1, vmstate_s5l8930_audio_stream, S5L8930AudioStream),
        VMSTATE_END_OF_LIST()
    },
};

static const Property mca_properties[] = {
    DEFINE_AUDIO_PROPERTIES(S5L8950MCAState, stream.audio_be),
    DEFINE_PROP_UINT32("sample-rate", S5L8950MCAState, stream.default_rate, 48000),
    DEFINE_PROP_LINK("pmgr", S5L8950MCAState, pmgr, TYPE_S5L8950_PMGR, S5L8950PMGRState *),
    DEFINE_PROP_UINT32("nco", S5L8950MCAState, nco, 0),
};

static void mca_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    dc->realize = mca_realize;
    dc->unrealize = mca_unrealize;
    dc->vmsd = &mca_vmstate;
    RESETTABLE_CLASS(klass)->phases.hold = mca_reset_hold;
    device_class_set_props(dc, mca_properties);
    dc->user_creatable = false;
}

static const TypeInfo mca_info = {
    .name = TYPE_S5L8950_MCA,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(S5L8950MCAState),
    .instance_init = mca_init,
    .instance_finalize = mca_finalize,
    .class_init = mca_class_init,
};

static void mca_register_types(void)
{
    type_register_static(&mca_info);
}

type_init(mca_register_types)
