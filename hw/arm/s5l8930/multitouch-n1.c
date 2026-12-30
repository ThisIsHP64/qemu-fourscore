/*
 * fourscore multitouch controller (N1, the zephyr family) on spi1, for both phones
 *
 * the model follows what the multitouch spi kext does on the wire, not the
 * chip internals. every exchange is one full duplex transfer framed by the chip
 * select gpio, and the chip answers a command during the transfer after it: the
 * bytes shifted out are the response to the previous command, kept in a one slot
 * latch, and the command that just ended decides what the latch holds next.
 *
 * after power up and after every reset the chip is in its rom (hbpp) mode. the
 * kext detects it, sends the firmware, a calibration sequence and an execute
 * command, and from then on the chip talks the sixteen byte e class protocol
 * that carries property reports and finger frames. the firmware itself is
 * accepted and dropped. finger frames are type 0x44 path reports that the kext
 * forwards untouched to userspace, which parses them.
 *
 * the host mouse stands in for one finger: the skin device (skin.c) owns the
 * pointer and hands over the presses that land on the panel, with the position
 * scaled onto the panel.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "qemu/timer.h"
#include "qapi/error.h"
#include "hw/core/irq.h"
#include "hw/core/qdev-properties.h"
#include "hw/core/resettable.h"
#include "hw/ssi/ssi.h"
#include "ui/input.h"
#include "hw/arm/s5l8930/multitouch-n1.h"

OBJECT_DECLARE_SIMPLE_TYPE(MultitouchN1State, MULTITOUCH_N1)

/* the firmware blob and its calibration data arrive as single transfers */
#define MT_CMD_MAX      0x20000
#define MT_LATCH_MAX    (0x1400 + 16)
#define MT_QUEUE_DEPTH  16
#define MT_FRAME_MAX    64
#define MT_REPEAT_MS    16

/* rom mode status words the driver compares against */
#define HBPP_FILL       0x18e1
#define HBPP_DATA_OK    0x4bc1
#define HBPP_CMD_OK     0x4ad1
#define HBPP_READ_ACK   0x4879

/* property report ids the kext reads while it caches the device description */
#define REPORT_FAMILY   0xd1
#define REPORT_GEOMETRY 0xd3
#define REPORT_SIZE     0xd9
#define REPORT_BUTTONS  0xd7
#define REPORT_REGIONS  0xd0
#define REPORT_REGION_PARAM 0xa1

#define FRAME_PATH      0x44
#define MT_HEADER_LEN   0x18
#define MT_FINGER_LEN   0x1c
/* a longer record, whose last word says how the touch began */
#define MT_FINGER_LEN_EDGE 0x1e
#define FINGER_FROM_EDGE_TIP 2
/* the diameter of the finger in 0.01 mm */
#define MT_CONTACT_SIZE 0x200
#define STAGE_MAKE      3
#define STAGE_TOUCH     4
#define STAGE_BREAK     5

/*
 * what user space knows about a sensor by its family id. it lays the grid of report d3 out with the
 * pitch below, in 1/100 mm as a fraction, and takes positions from the middle of the first cell to the
 * middle of the last, plus a margin of 42/256 of a cell at each end
 */
typedef struct MTSensor {
    uint8_t family;
    uint8_t rows;
    uint8_t cols;
    /* the version of the firmware the phone downloads, as bcd */
    uint16_t version;
    int x_pitch_num, x_pitch_den;
    int y_pitch_num, y_pitch_den;
    /* surface of report d9 in 0.01 mm */
    uint32_t width;
    uint32_t height;
    /* the chip reports touches that begin at an edge of the panel */
    bool reports_edge;
} MTSensor;

static const MTSensor mt_sensors[] = {
    { MULTITOUCH_N1_FAMILY_N90, 16, 11, 0x0001, 5600, 11, 3600, 7, 5000, 7500, false },
    { MULTITOUCH_N1_FAMILY_N42, 20, 10, 0x0264, 74900, 150, 40900, 92, 5000, 8900, true },
};

typedef enum MTMode {
    MT_ROM,
    MT_FIRMWARE,
} MTMode;

typedef struct MTFrame {
    uint8_t len;
    uint8_t data[MT_FRAME_MAX];
} MTFrame;

struct MultitouchN1State {
    SSIPeripheral parent_obj;

    qemu_irq irq;
    QEMUTimer *repeat;

    MTMode mode;
    uint8_t cmd[MT_CMD_MAX];
    uint32_t cmd_len;
    uint8_t latch[MT_LATCH_MAX];
    uint32_t latch_len;
    /* true while the latch only holds the idle packet, so a new frame may replace it */
    bool latch_idle;
    /* the last command, and whether the latch still holds its answer */
    uint8_t prev_cmd[2];
    bool reply_staged;
    int reset_level;

    MTFrame queue[MT_QUEUE_DEPTH];
    unsigned q_head;
    unsigned q_count;

    /* finger position over the panel, normalised to the input layer absolute range */
    int ptr_x;
    int ptr_y;
    uint8_t frame_no;
    bool touching;
    bool made;
    bool dirty;
    /* the current touch began at an edge of the panel */
    bool from_edge;
    /*
     * report moves once per scan, on the display's vertical blank, rather than once per batch of host
     * events. scanned is set by the first scan pulse; until then the host batches drive the reports
     */
    bool vblank_scan;
    bool scanned;

    uint32_t family_id;
    const MTSensor *sensor;
};

static uint16_t sum16(const uint8_t *p, size_t n)
{
    uint16_t sum = 0;

    while (n--) {
        sum += *p++;
    }
    return sum;
}

static void put_le16(uint8_t *p, uint16_t v)
{
    p[0] = v;
    p[1] = v >> 8;
}

static void put_le32(uint8_t *p, uint32_t v)
{
    put_le16(p, v);
    put_le16(p + 2, v >> 16);
}

/* a sixteen byte e class packet carries the sum of its first fourteen bytes at the end */
static void seal16(uint8_t *p)
{
    put_le16(p + 14, sum16(p, 14));
}

static void latch_set_rom_idle(MultitouchN1State *s)
{
    for (unsigned i = 0; i < 16; i += 2) {
        s->latch[i] = HBPP_FILL >> 8;
        s->latch[i + 1] = HBPP_FILL & 0xff;
    }
    s->latch_len = 16;
    s->latch_idle = true;
}

static void latch_set_status(MultitouchN1State *s, uint16_t status)
{
    latch_set_rom_idle(s);
    s->latch[0] = status >> 8;
    s->latch[1] = status;
    s->latch_idle = false;
}

/* the packet the get length command reads: how long the next frame is, zero when none */
static void latch_set_length_packet(MultitouchN1State *s)
{
    memset(s->latch, 0, 16);
    s->latch[0] = 0xea;
    if (s->q_count) {
        put_le16(s->latch + 1, s->queue[s->q_head].len + 2);
    }
    seal16(s->latch);
    s->latch_len = 16;
    s->latch_idle = true;
}

static void latch_set_idle(MultitouchN1State *s)
{
    if (s->mode == MT_ROM) {
        latch_set_rom_idle(s);
    } else {
        latch_set_length_packet(s);
    }
}

/* the frame transfer: a short header, the payload and the sum of the payload */
static void latch_set_frame(MultitouchN1State *s)
{
    const MTFrame *f = &s->queue[s->q_head];
    uint8_t *p = s->latch;

    p[0] = 0xea;
    p[1] = 0;
    put_le16(p + 2, f->len + 2);
    p[4] = -(uint8_t)sum16(p, 4);
    memcpy(p + 5, f->data, f->len);
    put_le16(p + 5 + f->len, sum16(f->data, f->len));
    s->latch_len = 5 + f->len + 2;
    s->latch_idle = false;
}

/* the interrupt is an edge: drop and raise so that every queued frame announces itself */
static void irq_pulse(MultitouchN1State *s)
{
    qemu_set_irq(s->irq, 0);
    qemu_set_irq(s->irq, 1);
}

static void queue_clear(MultitouchN1State *s)
{
    s->q_head = 0;
    s->q_count = 0;
    qemu_set_irq(s->irq, 0);
}

static void queue_push(MultitouchN1State *s, const uint8_t *data, uint8_t len)
{
    unsigned tail;

    if (s->mode != MT_FIRMWARE) {
        return;
    }
    if (s->q_count == MT_QUEUE_DEPTH) {
        /* a stale frame is worth less than the newest position */
        s->q_head = (s->q_head + 1) % MT_QUEUE_DEPTH;
        s->q_count--;
    }
    tail = (s->q_head + s->q_count) % MT_QUEUE_DEPTH;
    s->queue[tail].len = len;
    memcpy(s->queue[tail].data, data, len);
    s->q_count++;
    if (s->latch_idle) {
        latch_set_length_packet(s);
    }
    irq_pulse(s);
}

/* a pointer position over the panel on one sensor axis of n cells */
static int sensor_axis(int ptr, int cells, int pitch_num, int pitch_den)
{
    int margin = (pitch_num / pitch_den) * 42 >> 8;
    int span = (cells - 1) * pitch_num / pitch_den + 2 * margin;

    return (int64_t)ptr * span / INPUT_EVENT_ABS_MAX - margin;
}

/* whether a finger at the pointer reaches past an edge of the panel */
static bool finger_at_edge(MultitouchN1State *s)
{
    const MTSensor *g = s->sensor;
    int64_t x = (int64_t)s->ptr_x * g->width / INPUT_EVENT_ABS_MAX;
    int64_t y = (int64_t)s->ptr_y * g->height / INPUT_EVENT_ABS_MAX;

    return MIN(x, g->width - x) < MT_CONTACT_SIZE / 2 || MIN(y, g->height - y) < MT_CONTACT_SIZE / 2;
}

/*
 * one finger (or none) as a type 0x44 path report: a 0x18 byte header, then one
 * 0x1c or 0x1e byte record per finger. user space maps x and y onto bounds it derives from
 * the sensor grid below, so the position is scaled onto those bounds
 */
static void send_finger_frame(MultitouchN1State *s, int stage, bool with_finger)
{
    uint8_t f[MT_HEADER_LEN + MT_FINGER_LEN_EDGE] = { FRAME_PATH };
    uint32_t ts = qemu_clock_get_ms(QEMU_CLOCK_VIRTUAL) + 1;
    size_t len = MT_HEADER_LEN;
    size_t finger_len = s->sensor->reports_edge ? MT_FINGER_LEN_EDGE : MT_FINGER_LEN;

    f[1] = s->frame_no++;
    f[2] = MT_HEADER_LEN;
    f[3] = 2;
    put_le32(f + 4, ts);
    f[0x11] = finger_len;
    if (with_finger) {
        uint8_t *c = f + MT_HEADER_LEN;
        const MTSensor *g = s->sensor;
        int x = sensor_axis(s->ptr_x, g->cols, g->x_pitch_num, g->x_pitch_den);
        /* the sensor's y axis starts at the bottom edge of the screen */
        int y = sensor_axis(INPUT_EVENT_ABS_MAX - s->ptr_y, g->rows, g->y_pitch_num, g->y_pitch_den);

        f[0x10] = 1;
        c[0] = 1;
        c[1] = stage;
        c[2] = 1;
        put_le16(c + 4, x);
        put_le16(c + 6, y);
        /* major and minor axis about 5 mm, size and density well above zero */
        put_le16(c + 0xc, MT_CONTACT_SIZE);
        put_le16(c + 0xe, MT_CONTACT_SIZE);
        put_le16(c + 0x12, 0x100);
        put_le16(c + 0x14, 0x100);
        if (stage == STAGE_MAKE) {
            s->from_edge = finger_at_edge(s);
        }
        /* ios 7 opens control center and goes back a page only for a touch marked like this */
        if (g->reports_edge && s->from_edge) {
            put_le16(c + 0x1c, FINGER_FROM_EDGE_TIP);
        }
        len += finger_len;
    }
    queue_push(s, f, len);
}

/* the report body for a property id, or -1 when the chip has no such report */
static int report_data(MultitouchN1State *s, uint8_t id, uint8_t *out)
{
    switch (id) {
    case REPORT_FAMILY:
        out[0] = s->family_id;
        return 1;
    case REPORT_GEOMETRY:
        /* endianness, rows, columns and the firmware version as bcd */
        out[0] = 1;
        out[1] = s->sensor->rows;
        out[2] = s->sensor->cols;
        put_le16(out + 3, s->sensor->version);
        return 5;
    case REPORT_SIZE:
        put_le32(out, s->sensor->width);
        put_le32(out + 4, s->sensor->height);
        return 8;
    case REPORT_BUTTONS:
        out[0] = 0;
        return 1;
    case 0xbf:
    case REPORT_REGIONS:
    case REPORT_REGION_PARAM:
        /* the kext only stores these; a failed read would kill the device */
        memset(out, 0, 4);
        return 4;
    default:
        return -1;
    }
}

/* a rom mode command ended; the first bytes pick the command */
static void rom_command(MultitouchN1State *s)
{
    const uint8_t *c = s->cmd;
    uint32_t n = s->cmd_len;

    if (n < 2) {
        latch_set_rom_idle(s);
        return;
    }
    switch ((c[0] << 8) | c[1]) {
    case 0x1aa1:
        /* attention ack and the hbpp probe both want the idle pattern next */
        latch_set_rom_idle(s);
        return;
    case 0x18e1:
        /* a filler word in front of a data packet, which is acknowledged as a whole */
        if (n >= 4 && c[2] == 0x30 && c[3] == 0x01) {
            latch_set_status(s, HBPP_DATA_OK);
        } else {
            latch_set_rom_idle(s);
        }
        return;
    case 0x1e33:
        latch_set_status(s, HBPP_CMD_OK);
        return;
    case 0x1c73:
        /* register reads return zero, which keeps the calibration constants default */
        latch_set_rom_idle(s);
        s->latch[0] = HBPP_READ_ACK >> 8;
        s->latch[1] = HBPP_READ_ACK & 0xff;
        memset(s->latch + 2, 0, 4);
        s->latch_idle = false;
        return;
    case 0x1d53:
        s->mode = MT_FIRMWARE;
        queue_clear(s);
        latch_set_length_packet(s);
        return;
    case 0x19c1:
    case 0xee00:
    case 0x1f01:
        latch_set_rom_idle(s);
        return;
    default:
        qemu_log_mask(LOG_UNIMP, "multitouch-n1: rom command %02x %02x len %u\n",
                      c[0], c[1], n);
        latch_set_rom_idle(s);
        return;
    }
}

static void status_packet(MultitouchN1State *s)
{
    memset(s->latch, 0, 16);
    s->latch[0] = 0xe1;
    seal16(s->latch);
    s->latch_len = 16;
    s->latch_idle = false;
}

/* a firmware mode command ended */
static void firmware_command(MultitouchN1State *s)
{
    const uint8_t *c = s->cmd;
    uint8_t data[16];
    int len;

    if (s->cmd_len < 5) {
        qemu_log_mask(LOG_GUEST_ERROR, "multitouch-n1: short command, %u bytes\n",
                      s->cmd_len);
        latch_set_idle(s);
        return;
    }
    switch (c[0]) {
    case 0xe1:
        /* the status read collects the answer of the write before it */
        latch_set_idle(s);
        return;
    case 0xee:
        /* the ios 7 driver wakes the chip up before it talks to it */
        latch_set_idle(s);
        return;
    case 0xe4:
    case 0xe5:
        /* a control write is accepted and the status packet reports it */
        status_packet(s);
        return;
    case 0xe2:
        if (s->reply_staged && s->prev_cmd[0] == c[0]) {
            /* the second transfer of the pair only collects the answer */
            latch_set_idle(s);
            return;
        }
        memset(s->latch, 0, 16);
        s->latch[0] = 0xe2;
        s->latch[2] = 1;
        put_le16(s->latch + 3, MT_LATCH_MAX - 16);
        seal16(s->latch);
        s->latch_len = 16;
        s->latch_idle = false;
        return;
    case 0xe3:
        if (s->reply_staged && s->prev_cmd[0] == c[0] && s->prev_cmd[1] == c[1]) {
            latch_set_idle(s);
            return;
        }
        memset(s->latch, 0, 16);
        s->latch[0] = 0xe3;
        len = report_data(s, c[1], data);
        s->latch[2] = len < 0;
        put_le16(s->latch + 3, len < 0 ? 0 : len);
        seal16(s->latch);
        s->latch_len = 16;
        s->latch_idle = false;
        return;
    case 0xe6:
        /* the first stage asks, the second only collects the answer shifted out by it */
        if (c[2]) {
            latch_set_idle(s);
            return;
        }
        memset(s->latch, 0, 16);
        s->latch[0] = 0xe6;
        len = report_data(s, c[1], data);
        if (len > 11) {
            len = -1;
        }
        if (len > 0) {
            memcpy(s->latch + 3, data, len);
        }
        seal16(s->latch);
        s->latch_len = 16;
        s->latch_idle = false;
        return;
    case 0xea:
    case 0xeb:
        if (c[2]) {
            /* the frame has been read: drop it and announce the next one */
            if (s->q_count) {
                s->q_head = (s->q_head + 1) % MT_QUEUE_DEPTH;
                s->q_count--;
            }
            latch_set_length_packet(s);
            if (s->q_count) {
                irq_pulse(s);
            } else {
                qemu_set_irq(s->irq, 0);
            }
        } else if (s->q_count) {
            latch_set_frame(s);
        } else {
            latch_set_length_packet(s);
        }
        return;
    default:
        qemu_log_mask(LOG_UNIMP, "multitouch-n1: command %02x len %u\n", c[0],
                      s->cmd_len);
        latch_set_idle(s);
        return;
    }
}

static uint32_t mt_transfer(SSIPeripheral *dev, uint32_t val)
{
    MultitouchN1State *s = MULTITOUCH_N1(dev);
    uint32_t i = s->cmd_len;
    uint8_t out;

    if (i < MT_CMD_MAX) {
        s->cmd[i] = val;
        s->cmd_len++;
    }
    if (i < s->latch_len) {
        out = s->latch[i];
    } else if (s->mode == MT_ROM) {
        out = (i & 1) ? (HBPP_FILL & 0xff) : (HBPP_FILL >> 8);
    } else {
        out = 0;
    }
    return out;
}

/* chip select rises at the end of a transfer, which is when the command is complete */
static int mt_set_cs(SSIPeripheral *dev, bool level)
{
    MultitouchN1State *s = MULTITOUCH_N1(dev);

    if (!level) {
        s->cmd_len = 0;
        return 0;
    }
    if (s->cmd_len) {
        if (s->mode == MT_ROM) {
            rom_command(s);
        } else {
            firmware_command(s);
        }
        s->prev_cmd[0] = s->cmd[0];
        s->prev_cmd[1] = s->cmd[1];
        s->reply_staged = !s->latch_idle;
    }
    s->cmd_len = 0;
    return 0;
}

static void mt_return_to_rom(MultitouchN1State *s)
{
    s->mode = MT_ROM;
    s->cmd_len = 0;
    s->reply_staged = false;
    s->frame_no = 0;
    s->touching = false;
    s->made = false;
    s->dirty = false;
    timer_del(s->repeat);
    queue_clear(s);
    latch_set_rom_idle(s);
}

/*
 * the driver pulls the reset pin low to reset the chip and releases it by turning the
 * pin into a high z input, which the gpio block does not report as a level, so every
 * low drive is a reset
 */
static void mt_reset_line(void *opaque, int n, int level)
{
    MultitouchN1State *s = opaque;

    if (!level || s->reset_level != level) {
        mt_return_to_rom(s);
    }
    s->reset_level = level;
}

/* whether finger moves wait for the next scan pulse */
static bool mt_scan_driven(MultitouchN1State *s)
{
    return s->vblank_scan && s->scanned;
}

/* a held finger keeps reporting, as the real controller does at its scan rate */
static void mt_repeat(void *opaque)
{
    MultitouchN1State *s = opaque;

    /* once scans arrive they carry the held finger too */
    if (!s->touching || mt_scan_driven(s)) {
        return;
    }
    if (!s->q_count) {
        send_finger_frame(s, s->made ? STAGE_TOUCH : STAGE_MAKE, true);
        s->made = true;
    }
    timer_mod(s->repeat, qemu_clock_get_ms(QEMU_CLOCK_VIRTUAL) + MT_REPEAT_MS);
}

void multitouch_n1_move(DeviceState *dev, int x, int y)
{
    MultitouchN1State *s = MULTITOUCH_N1(dev);

    s->ptr_x = x;
    s->ptr_y = y;
    s->dirty = true;
}

void multitouch_n1_press(DeviceState *dev, bool down)
{
    MultitouchN1State *s = MULTITOUCH_N1(dev);

    if (down == s->touching) {
        return;
    }
    s->touching = down;
    s->dirty = true;
    if (!s->touching) {
        /* the lift is a break frame at the last position, then an empty frame */
        send_finger_frame(s, STAGE_BREAK, true);
        send_finger_frame(s, 0, false);
        s->made = false;
        s->dirty = false;
        timer_del(s->repeat);
    }
}

/*
 * one frame per batch of pointer events, however many axes it carried. the first contact goes out at
 * once so a tap follows the host exactly; later moves wait for the scan when one drives the chip
 */
void multitouch_n1_sync(DeviceState *dev)
{
    MultitouchN1State *s = MULTITOUCH_N1(dev);

    if (!s->dirty || (s->touching && s->made && mt_scan_driven(s))) {
        return;
    }
    s->dirty = false;
    if (s->touching) {
        send_finger_frame(s, s->made ? STAGE_TOUCH : STAGE_MAKE, true);
        if (!s->made) {
            s->made = true;
            if (!mt_scan_driven(s)) {
                timer_mod(s->repeat, qemu_clock_get_ms(QEMU_CLOCK_VIRTUAL) + MT_REPEAT_MS);
            }
        }
    }
}

/*
 * one scan of the sensor, pulsed on every vertical blank: a held finger reports its latest position,
 * so moves reach the guest evenly, one per frame, with evenly spaced timestamps
 */
static void mt_scan(void *opaque, int n, int level)
{
    MultitouchN1State *s = opaque;

    if (!level || !s->vblank_scan) {
        return;
    }
    s->scanned = true;
    if (!s->touching || !s->made) {
        return;
    }
    if (s->dirty || !s->q_count) {
        s->dirty = false;
        send_finger_frame(s, STAGE_TOUCH, true);
    }
}

static void mt_realize(SSIPeripheral *dev, Error **errp)
{
    MultitouchN1State *s = MULTITOUCH_N1(dev);

    for (int i = 0; i < ARRAY_SIZE(mt_sensors); i++) {
        if (mt_sensors[i].family == s->family_id) {
            s->sensor = &mt_sensors[i];
        }
    }
    if (!s->sensor) {
        error_setg(errp, "multitouch-n1: no sensor of family 0x%x", s->family_id);
        return;
    }
    s->repeat = timer_new_ms(QEMU_CLOCK_VIRTUAL, mt_repeat, s);
}

static void mt_unrealize(DeviceState *dev)
{
    MultitouchN1State *s = MULTITOUCH_N1(dev);

    timer_free(s->repeat);
}

static void mt_reset_hold(Object *obj, ResetType type)
{
    MultitouchN1State *s = MULTITOUCH_N1(obj);

    mt_return_to_rom(s);
    s->reset_level = -1;
}

static void mt_init(Object *obj)
{
    MultitouchN1State *s = MULTITOUCH_N1(obj);

    qdev_init_gpio_out_named(DEVICE(obj), &s->irq, "irq", 1);
    qdev_init_gpio_in_named(DEVICE(obj), mt_reset_line, "reset", 1);
    qdev_init_gpio_in_named(DEVICE(obj), mt_scan, "scan", 1);
    s->reset_level = -1;
}

static const Property mt_properties[] = {
    DEFINE_PROP_UINT32("family-id", MultitouchN1State, family_id, MULTITOUCH_N1_FAMILY_N90),
    DEFINE_PROP_BOOL("vblank-scan", MultitouchN1State, vblank_scan, true),
};

static void mt_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    SSIPeripheralClass *k = SSI_PERIPHERAL_CLASS(klass);

    k->realize = mt_realize;
    k->transfer = mt_transfer;
    k->set_cs = mt_set_cs;
    k->cs_polarity = SSI_CS_LOW;
    dc->unrealize = mt_unrealize;
    dc->user_creatable = false;
    RESETTABLE_CLASS(klass)->phases.hold = mt_reset_hold;
    device_class_set_props(dc, mt_properties);
}

static const TypeInfo mt_info = {
    .name = TYPE_MULTITOUCH_N1,
    .parent = TYPE_SSI_PERIPHERAL,
    .instance_size = sizeof(MultitouchN1State),
    .instance_init = mt_init,
    .class_init = mt_class_init,
};

static void mt_register_types(void)
{
    type_register_static(&mt_info);
}

type_init(mt_register_types)
