/*
 * fourscore bcm4334 wi-fi chip, usb (hsic) side
 *
 * a high level model like the bcm4329 of the iphone 4: the firmware download is accepted but never executed, and
 * bcm-wlan-fw.c plays the firmware. what AppleBCMWLANBusInterfaceHSIC of ios 7.0.6 expects:
 *
 * boot loader, vendor requests to the interface (0xc1):
 *   0 state     reply: state, bytes received. 0 waits for the trx header, 1 takes the image, 4 can run
 *   2 go        starts the image, same reply
 *   5 version   reply: chip and revision, or 0xa123 and 1 once the firmware runs
 *   0x10 to 0x12  register read of 1, 2, or 4 bytes; value and index hold the address. reply: request, address,
 *               length, and data, a word each
 * the image is a trx file on the bulk pipe, in pieces of 1500 bytes.
 *
 * running firmware, every message behind a 16 byte bus header:
 *   +0 flags    bit 15 set, channel in bits 14:12 (0 control, 1 interrupt, 2 data), header version 1 in the low bits
 *   +2 checksum complement of the ones' complement sum of the other seven halfwords
 *   +4 length   of the message with this header
 *   +6 sequence counted per channel
 * control messages travel in class requests to the interface (0x21 sends, 0xa1 fetches), and the interrupt pipe
 * tells the host when an answer is ready. events and ethernet frames use the bulk pipes.
 *
 * the bus is up only while both sides hold their ready line: the chip follows the host's. ios suspends the port and
 * stops the host controller when nothing moves, so the chip has a line of its own to ask for the bus.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/bswap.h"
#include "qemu/iov.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "qemu/timer.h"
#include "qemu/units.h"
#include "qapi/error.h"
#include "hw/arm/s5l8930/bcm-wlan-fw.h"
#include "hw/arm/s5l8950/bcm4334.h"
#include "hw/core/irq.h"
#include "hw/core/qdev-properties.h"
#include "hw/core/qdev-properties-system.h"
#include "hw/usb/usb.h"
#include "migration/vmstate.h"
#include "../../usb/desc.h"

OBJECT_DECLARE_SIMPLE_TYPE(BCM4334State, BCM4334)

#define EP_INTR_IN          1
#define EP_BULK_IN          2
#define EP_BULK_OUT         3
#define BULK_PACKET         512

/* boot loader */
#define DL_GETSTATE         0x00
#define DL_GO               0x02
#define DL_GETVER           0x05
#define DL_RDHW8            0x10
#define DL_RDHW32           0x12
#define DL_REPLY_LEN        8
#define DL_RDHW_REPLY_LEN   16

#define DL_WAITING          0
#define DL_READY            1
#define DL_BAD_HEADER       2
#define DL_RUNNABLE         4

#define TRX_MAGIC           0x30524448u     /* "HDR0" */
#define TRX_HEADER_LEN      28
/* a trx image is the firmware for 512 kb of chip ram and its settings */
#define TRX_MAX_LEN         (1 * MiB)

#define CHIP_ID             0x4334
#define CHIP_REV_B2         3
#define POSTBOOT_ID         0xa123
#define POSTBOOT_REV        1

/* the one time programmable memory and the two words that say which part of it describes the module, in bits */
#define OTP_BASE            0x18000800u
#define OTP_SIZE            0x200
#define OTP_FIRST_BIT       0x38
#define OTP_END_BIT         0x3a
#define OTP_DATA            0x80

/* bus header */
#define BUS_HDR             16
#define BUS_HDR_FLAGS       0x8001
#define BUS_CHAN_SHIFT      12
#define BUS_CHANNELS        3
#define BUS_CHAN_CTRL       0
#define BUS_CHAN_INTR       1
#define BUS_CHAN_DATA       2
/* the length field is 16 bits, and nothing the host sends comes near it */
#define BUS_MSG_MAX         16384

/* a cdc notification: response available */
#define CDC_NOTIFY_LEN      8

/* the chip takes a moment to answer the host's ready line */
#define READY_DELAY_MS      2
/* usb counts a bus without traffic for this long as suspended */
#define SUSPEND_MS          3

struct BCM4334State {
    USBDevice parent_obj;

    BCMWLANFw fw;
    qemu_irq device_ready;
    qemu_irq remote_wake;
    QEMUTimer *ready_timer;
    /* runs while something waits for the host, and raises the wake line when the bus stays quiet */
    QEMUTimer *wake_timer;
    bool host_ready;
    bool in_reset;

    uint8_t otp[OTP_SIZE];

    /* boot loader */
    uint32_t dl_state;
    uint32_t dl_received;
    uint32_t dl_total;
    uint8_t dl_header[TRX_HEADER_LEN];
    bool running;

    uint16_t tx_seq[BUS_CHANNELS];
    /* answers to control messages, and how many of them the host was not told about yet */
    GQueue responses;
    uint32_t notifications;
    /* events and ethernet frames, how much of the first one is sent, and whether an empty packet must end it */
    GQueue bulk_in;
    uint32_t bulk_in_pos;
    bool bulk_in_zlp;
    /* a message from the host that spans several usb packets */
    GByteArray *bulk_out;
};

#define DPRINTF(s, fmt, ...) do {                       \
        if ((s)->fw.debug) {                            \
            qemu_log("bcm4334: " fmt, ## __VA_ARGS__);  \
        }                                               \
    } while (0)

enum {
    STR_MANUFACTURER = 1,
    STR_PRODUCT,
    STR_SERIAL,
};

static const USBDescStrings bcm_strings = {
    [STR_MANUFACTURER] = "Broadcom",
    [STR_PRODUCT] = "BCM4334 802.11 Wireless",
    [STR_SERIAL] = "000000000001",
};

static const USBDescIface bcm_iface = {
    .bInterfaceNumber = 0,
    .bNumEndpoints = 3,
    .bInterfaceClass = USB_CLASS_VENDOR_SPEC,
    .bInterfaceSubClass = 2,
    .bInterfaceProtocol = 0xff,
    .eps = (USBDescEndpoint[]) {
        {
            .bEndpointAddress = USB_DIR_IN | EP_INTR_IN,
            .bmAttributes = USB_ENDPOINT_XFER_INT,
            .wMaxPacketSize = 64,
            .bInterval = 4,
        }, {
            .bEndpointAddress = USB_DIR_IN | EP_BULK_IN,
            .bmAttributes = USB_ENDPOINT_XFER_BULK,
            .wMaxPacketSize = BULK_PACKET,
        }, {
            .bEndpointAddress = USB_DIR_OUT | EP_BULK_OUT,
            .bmAttributes = USB_ENDPOINT_XFER_BULK,
            .wMaxPacketSize = BULK_PACKET,
        },
    },
};

static const USBDescDevice bcm_device = {
    .bcdUSB = 0x0200,
    .bDeviceClass = USB_CLASS_VENDOR_SPEC,
    .bMaxPacketSize0 = 64,
    .bNumConfigurations = 1,
    .confs = (USBDescConfig[]) {
        {
            .bNumInterfaces = 1,
            .bConfigurationValue = 1,
            .bmAttributes = USB_CFG_ATT_ONE | USB_CFG_ATT_WAKEUP,
            .bMaxPower = 50,
            .nif = 1,
            .ifs = &bcm_iface,
        },
    },
};

static const USBDesc bcm_desc = {
    .id = {
        .idVendor = 0x0a5c,
        .idProduct = 0xbd1a,
        .bcdDevice = 0x0003,
        .iManufacturer = STR_MANUFACTURER,
        .iProduct = STR_PRODUCT,
        .iSerialNumber = STR_SERIAL,
    },
    .high = &bcm_device,
    .str = bcm_strings,
};

/* otp */

/*
 * a card information structure with one version tuple. its strings pick the module's entry in the driver's
 * table: chip revision b2 in the first, and product n41 from vendor u in the second
 */
static void bcm_build_otp(uint8_t *otp)
{
    static const char *const strings[] = {
        "s=B2", "P=N41 V=u", "Broadcom", "BCM4334 802.11 Wireless",
    };
    uint8_t *tuple = otp + OTP_DATA;
    size_t len = 2;

    memset(otp, 0, OTP_SIZE);
    tuple[2] = 0x08;
    for (size_t i = 0; i < ARRAY_SIZE(strings); i++) {
        size_t n = strlen(strings[i]) + 1;

        memcpy(tuple + 2 + len, strings[i], n);
        len += n;
    }
    tuple[2 + len++] = 0xff;
    tuple[0] = 0x15;
    tuple[1] = len;
    tuple[2 + len] = 0xff;
    stw_le_p(otp + OTP_FIRST_BIT, OTP_DATA * 8);
    /* the host reads halfwords */
    stw_le_p(otp + OTP_END_BIT, ROUND_UP(OTP_DATA + 2 + len + 1, 2) * 8);
}

static uint32_t bcm_register_read(BCM4334State *s, uint32_t addr, unsigned size)
{
    if (addr >= OTP_BASE && addr - OTP_BASE <= OTP_SIZE - size) {
        return ldn_le_p(s->otp + (addr - OTP_BASE), size);
    }
    qemu_log_mask(LOG_UNIMP, "bcm4334: read of unmodelled register 0x%08x\n", addr);
    return 0;
}

/* messages to the host */

static uint16_t bcm_bus_checksum(const uint8_t *hdr)
{
    uint32_t sum = 0;

    for (int i = 0; i < BUS_HDR; i += 2) {
        if (i != 2) {
            sum += lduw_le_p(hdr + i);
        }
    }
    return ~(sum + (sum >> 16));
}

static GByteArray *bcm_frame(BCM4334State *s, unsigned chan, const uint8_t *payload, size_t len)
{
    GByteArray *f = g_byte_array_sized_new(BUS_HDR + len);
    uint8_t hdr[BUS_HDR] = { 0 };

    stw_le_p(hdr, BUS_HDR_FLAGS | chan << BUS_CHAN_SHIFT);
    stw_le_p(hdr + 4, BUS_HDR + len);
    stw_le_p(hdr + 6, s->tx_seq[chan]++);
    stw_le_p(hdr + 2, bcm_bus_checksum(hdr));
    g_byte_array_append(f, hdr, sizeof(hdr));
    g_byte_array_append(f, payload, len);
    return f;
}

static bool bcm_waiting(BCM4334State *s)
{
    return s->notifications || s->bulk_in_zlp || !g_queue_is_empty(&s->bulk_in);
}

static void bcm_wake_host(void *opaque)
{
    BCM4334State *s = opaque;

    if (USB_DEVICE(s)->attached && bcm_waiting(s)) {
        DPRINTF(s, "wakes the host\n");
        qemu_irq_raise(s->remote_wake);
    }
}

/* the bus moves, or there is nothing left to wake the host for */
static void bcm_bus_active(BCM4334State *s)
{
    qemu_irq_lower(s->remote_wake);
    if (bcm_waiting(s)) {
        timer_mod(s->wake_timer, qemu_clock_get_ms(QEMU_CLOCK_VIRTUAL) + SUSPEND_MS);
    } else {
        timer_del(s->wake_timer);
    }
}

static void bcm_send(void *opaque, uint8_t chan, const uint8_t *payload, size_t len)
{
    BCM4334State *s = opaque;
    USBDevice *dev = USB_DEVICE(s);

    if (chan == BCM_WLAN_CHAN_CTRL) {
        g_queue_push_tail(&s->responses, bcm_frame(s, BUS_CHAN_CTRL, payload, len));
        s->notifications++;
    } else {
        g_queue_push_tail(&s->bulk_in, bcm_frame(s, BUS_CHAN_DATA, payload, len));
    }
    if (dev->attached) {
        if (!timer_pending(s->wake_timer)) {
            timer_mod(s->wake_timer, qemu_clock_get_ms(QEMU_CLOCK_VIRTUAL) + SUSPEND_MS);
        }
        usb_wakeup(usb_ep_get(dev, USB_TOKEN_IN, chan == BCM_WLAN_CHAN_CTRL ? EP_INTR_IN : EP_BULK_IN), 0);
    }
}

static unsigned bcm_pending(void *opaque)
{
    BCM4334State *s = opaque;

    return g_queue_get_length(&s->bulk_in);
}

static const BCMWLANOps bcm_fw_ops = {
    .name = "bcm4334",
    .version = "wl0: Fourscore BCM4334 model version 6.10.58.0\n",
    .send = bcm_send,
    .pending = bcm_pending,
};

static void bcm_free_frame(gpointer p)
{
    g_byte_array_unref(p);
}

/* messages on their way are lost when the bus goes away */
static void bcm_flush(BCM4334State *s)
{
    g_queue_clear_full(&s->responses, bcm_free_frame);
    g_queue_clear_full(&s->bulk_in, bcm_free_frame);
    s->notifications = 0;
    s->bulk_in_pos = 0;
    s->bulk_in_zlp = false;
    g_byte_array_set_size(s->bulk_out, 0);
    memset(s->tx_seq, 0, sizeof(s->tx_seq));
    bcm_bus_active(s);
}

/* boot loader */

static void bcm_download(BCM4334State *s, const uint8_t *buf, size_t len)
{
    if (s->dl_received < TRX_HEADER_LEN) {
        size_t n = MIN(len, TRX_HEADER_LEN - s->dl_received);

        memcpy(s->dl_header + s->dl_received, buf, n);
        s->dl_received += n;
        buf += n;
        len -= n;
        if (s->dl_received < TRX_HEADER_LEN) {
            return;
        }
        s->dl_total = ldl_le_p(s->dl_header + 4);
        if (ldl_le_p(s->dl_header) != TRX_MAGIC || s->dl_total < TRX_HEADER_LEN || s->dl_total > TRX_MAX_LEN) {
            qemu_log_mask(LOG_GUEST_ERROR, "bcm4334: bad trx header, magic 0x%08x length %u\n",
                          ldl_le_p(s->dl_header), s->dl_total);
            s->dl_state = DL_BAD_HEADER;
            return;
        }
        s->dl_state = DL_READY;
        DPRINTF(s, "download of %u bytes\n", s->dl_total);
    }
    if (s->dl_state == DL_BAD_HEADER) {
        return;
    }
    s->dl_received += MIN(len, s->dl_total - s->dl_received);
    if (s->dl_received == s->dl_total) {
        s->dl_state = DL_RUNNABLE;
    }
}

static void bcm_go(BCM4334State *s)
{
    if (s->dl_state != DL_RUNNABLE) {
        qemu_log_mask(LOG_GUEST_ERROR, "bcm4334: started without an image\n");
        return;
    }
    DPRINTF(s, "firmware runs\n");
    s->running = true;
    bcm_wlan_fw_reset(&s->fw);
    bcm_flush(s);
}

/* messages from the host */

/* the message behind a bus header, or NULL if it does not check out */
static const uint8_t *bcm_unframe(const uint8_t *msg, size_t len, size_t *payload_len)
{
    size_t total;

    if (len < BUS_HDR) {
        qemu_log_mask(LOG_GUEST_ERROR, "bcm4334: message of %zu bytes has no bus header\n", len);
        return NULL;
    }
    total = lduw_le_p(msg + 4);
    if (lduw_le_p(msg + 2) != bcm_bus_checksum(msg) || total < BUS_HDR || total > len) {
        qemu_log_mask(LOG_GUEST_ERROR, "bcm4334: bad bus header, flags 0x%04x checksum 0x%04x length %zu of %zu\n",
                      lduw_le_p(msg), lduw_le_p(msg + 2), total, len);
        return NULL;
    }
    *payload_len = total - BUS_HDR;
    return msg + BUS_HDR;
}

static void bcm_bulk_out(BCM4334State *s, USBPacket *p)
{
    size_t len = p->iov.size;
    g_autofree uint8_t *buf = g_malloc(len);
    const uint8_t *payload;
    size_t total, payload_len;

    usb_packet_copy(p, buf, len);
    if (!s->running) {
        bcm_download(s, buf, len);
        return;
    }
    g_byte_array_append(s->bulk_out, buf, len);
    if (s->bulk_out->len >= BUS_HDR) {
        total = lduw_le_p(s->bulk_out->data + 4);
        /* a packet that is not full ends the message, complete or not */
        if (s->bulk_out->len < total && total <= BUS_MSG_MAX && len && len % BULK_PACKET == 0) {
            return;
        }
        payload = bcm_unframe(s->bulk_out->data, s->bulk_out->len, &payload_len);
        if (payload) {
            bcm_wlan_fw_tx_data(&s->fw, payload, payload_len);
        }
    } else if (s->bulk_out->len) {
        qemu_log_mask(LOG_GUEST_ERROR, "bcm4334: data message of %u bytes\n", s->bulk_out->len);
    }
    g_byte_array_set_size(s->bulk_out, 0);
}

static void bcm_bulk_in(BCM4334State *s, USBPacket *p)
{
    GByteArray *f = g_queue_peek_head(&s->bulk_in);
    size_t n;

    if (s->bulk_in_zlp) {
        s->bulk_in_zlp = false;
        return;
    }
    if (!f) {
        p->status = USB_RET_NAK;
        return;
    }
    n = MIN(p->iov.size, f->len - s->bulk_in_pos);
    usb_packet_copy(p, f->data + s->bulk_in_pos, n);
    s->bulk_in_pos += n;
    if (s->bulk_in_pos == f->len) {
        /* full packets to the end: without an empty one the host would add the next message to this one */
        s->bulk_in_zlp = n == p->iov.size && f->len % BULK_PACKET == 0;
        g_byte_array_unref(g_queue_pop_head(&s->bulk_in));
        s->bulk_in_pos = 0;
        bcm_wlan_fw_rx_drained(&s->fw);
    }
}

static void bcm_intr_in(BCM4334State *s, USBPacket *p)
{
    static const uint8_t response_available[CDC_NOTIFY_LEN] = { 0xa1, 0x01 };
    g_autoptr(GByteArray) f = NULL;

    if (!s->notifications) {
        p->status = USB_RET_NAK;
        return;
    }
    s->notifications--;
    f = bcm_frame(s, BUS_CHAN_INTR, response_available, sizeof(response_available));
    if (p->iov.size < f->len) {
        p->status = USB_RET_BABBLE;
        return;
    }
    usb_packet_copy(p, f->data, f->len);
}

static void bcm_handle_data(USBDevice *dev, USBPacket *p)
{
    BCM4334State *s = BCM4334(dev);

    if (p->pid == USB_TOKEN_OUT && p->ep->nr == EP_BULK_OUT) {
        bcm_bulk_out(s, p);
    } else if (p->pid == USB_TOKEN_IN && p->ep->nr == EP_BULK_IN) {
        bcm_bulk_in(s, p);
    } else if (p->pid == USB_TOKEN_IN && p->ep->nr == EP_INTR_IN) {
        bcm_intr_in(s, p);
    } else {
        p->status = USB_RET_STALL;
    }
    bcm_bus_active(s);
}

static void bcm_reply(USBPacket *p, uint8_t *data, int length, const void *reply, size_t len)
{
    len = MIN(len, (size_t)length);
    memcpy(data, reply, len);
    p->actual_length = len;
}

static void bcm_handle_control(USBDevice *dev, USBPacket *p, int request, int value, int index, int length,
                               uint8_t *data)
{
    BCM4334State *s = BCM4334(dev);
    uint8_t reply[DL_RDHW_REPLY_LEN] = { 0 };
    const uint8_t *payload;
    size_t payload_len;
    int cmd = request & 0xff;

    bcm_bus_active(s);
    if (usb_desc_handle_control(dev, p, request, value, index, length, data) >= 0) {
        return;
    }
    switch (request) {
    case ((USB_DIR_IN | USB_TYPE_VENDOR | USB_RECIP_INTERFACE) << 8) | DL_GO:
        bcm_go(s);
        /* fall through */
    case ((USB_DIR_IN | USB_TYPE_VENDOR | USB_RECIP_INTERFACE) << 8) | DL_GETSTATE:
        stl_le_p(reply, s->dl_state);
        stl_le_p(reply + 4, s->dl_received);
        bcm_reply(p, data, length, reply, DL_REPLY_LEN);
        return;
    case ((USB_DIR_IN | USB_TYPE_VENDOR | USB_RECIP_INTERFACE) << 8) | DL_GETVER:
        stl_le_p(reply, s->running ? POSTBOOT_ID : CHIP_ID);
        stl_le_p(reply + 4, s->running ? POSTBOOT_REV : CHIP_REV_B2);
        bcm_reply(p, data, length, reply, DL_REPLY_LEN);
        return;
    case (((USB_DIR_IN | USB_TYPE_VENDOR | USB_RECIP_INTERFACE) << 8) | DL_RDHW8) ...
         (((USB_DIR_IN | USB_TYPE_VENDOR | USB_RECIP_INTERFACE) << 8) | DL_RDHW32): {
        uint32_t addr = value | (uint32_t)index << 16;
        unsigned size = 1u << (cmd - DL_RDHW8);

        stl_le_p(reply, cmd);
        stl_le_p(reply + 4, addr);
        stl_le_p(reply + 8, size);
        stl_le_p(reply + 12, bcm_register_read(s, addr, size));
        DPRINTF(s, "register 0x%08x is 0x%x\n", addr, ldl_le_p(reply + 12));
        bcm_reply(p, data, length, reply, sizeof(reply));
        return;
    }
    case ClassInterfaceOutRequest:
        payload = s->running ? bcm_unframe(data, length, &payload_len) : NULL;
        if (!payload) {
            break;
        }
        bcm_wlan_fw_ioctl(&s->fw, payload, payload_len);
        return;
    case ClassInterfaceRequest: {
        g_autoptr(GByteArray) f = g_queue_pop_head(&s->responses);

        if (!f) {
            break;
        }
        bcm_reply(p, data, length, f->data, f->len);
        return;
    }
    default:
        qemu_log_mask(LOG_UNIMP, "bcm4334: request 0x%04x value 0x%04x index 0x%04x length %d\n",
                      request, value, index, length);
        break;
    }
    p->status = USB_RET_STALL;
}

/* a bus reset, which the running firmware survives */
static void bcm_handle_reset(USBDevice *dev)
{
    bcm_flush(BCM4334(dev));
}

/* lines */

static void bcm_ready_changed(void *opaque)
{
    BCM4334State *s = opaque;
    USBDevice *dev = USB_DEVICE(s);
    bool ready = s->host_ready && !s->in_reset;

    DPRINTF(s, "ready %d\n", ready);
    if (ready && !dev->attached) {
        usb_device_attach(dev, &error_abort);
    } else if (!ready && dev->attached) {
        usb_device_detach(dev);
        bcm_flush(s);
    }
    qemu_set_irq(s->device_ready, ready);
}

static void bcm_schedule_ready(BCM4334State *s)
{
    timer_mod(s->ready_timer, qemu_clock_get_ms(QEMU_CLOCK_VIRTUAL) + READY_DELAY_MS);
}

static void bcm_set_host_ready(void *opaque, int n, int level)
{
    BCM4334State *s = opaque;

    if (s->host_ready != !!level) {
        s->host_ready = level;
        bcm_schedule_ready(s);
    }
}

static void bcm_power_on(BCM4334State *s)
{
    s->dl_state = DL_WAITING;
    s->dl_received = 0;
    s->dl_total = 0;
    s->running = false;
    bcm_wlan_fw_reset(&s->fw);
    bcm_flush(s);
}

static void bcm_set_reset(void *opaque, int n, int level)
{
    BCM4334State *s = opaque;

    if (s->in_reset != !level) {
        DPRINTF(s, "reset line %d\n", level);
        s->in_reset = !level;
        bcm_power_on(s);
        bcm_schedule_ready(s);
    }
}

/* lifecycle */

static void bcm_reset_hold(Object *obj, ResetType type)
{
    BCM4334State *s = BCM4334(obj);
    USBDevice *dev = USB_DEVICE(obj);

    timer_del(s->ready_timer);
    s->host_ready = false;
    /* the pmu releases the chip once the host sets up the line */
    s->in_reset = true;
    if (dev->attached) {
        usb_device_detach(dev);
    }
    bcm_power_on(s);
}

static void bcm_realize(USBDevice *dev, Error **errp)
{
    BCM4334State *s = BCM4334(dev);
    Error *err = NULL;

    usb_desc_init(dev);
    bcm_build_otp(s->otp);
    g_queue_init(&s->responses);
    g_queue_init(&s->bulk_in);
    s->bulk_out = g_byte_array_new();
    s->ready_timer = timer_new_ms(QEMU_CLOCK_VIRTUAL, bcm_ready_changed, s);
    s->wake_timer = timer_new_ms(QEMU_CLOCK_VIRTUAL, bcm_wake_host, s);
    bcm_wlan_fw_realize(&s->fw, DEVICE(dev), &bcm_fw_ops, s, &err);
    if (err) {
        error_propagate(errp, err);
    }
}

static void bcm_unrealize(USBDevice *dev)
{
    BCM4334State *s = BCM4334(dev);

    bcm_wlan_fw_unrealize(&s->fw);
    bcm_flush(s);
    g_clear_pointer(&s->bulk_out, g_byte_array_unref);
    g_clear_pointer(&s->ready_timer, timer_free);
    g_clear_pointer(&s->wake_timer, timer_free);
}

static void bcm_init(Object *obj)
{
    BCM4334State *s = BCM4334(obj);
    DeviceState *dev = DEVICE(obj);

    /* the chip joins the bus when the host raises its ready line */
    USB_DEVICE(obj)->auto_attach = 0;
    qdev_init_gpio_in_named(dev, bcm_set_host_ready, BCM4334_HOST_READY, 1);
    qdev_init_gpio_in_named(dev, bcm_set_reset, BCM4334_RESET, 1);
    qdev_init_gpio_out_named(dev, &s->device_ready, BCM4334_DEVICE_READY, 1);
    qdev_init_gpio_out_named(dev, &s->remote_wake, BCM4334_REMOTE_WAKE, 1);
}

/* queued messages are transient and are not migrated */
static const VMStateDescription bcm_vmstate = {
    .name = TYPE_BCM4334,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_USB_DEVICE(parent_obj, BCM4334State),
        VMSTATE_STRUCT(fw, BCM4334State, 1, vmstate_bcm_wlan_fw, BCMWLANFw),
        VMSTATE_TIMER_PTR(ready_timer, BCM4334State),
        VMSTATE_BOOL(host_ready, BCM4334State),
        VMSTATE_BOOL(in_reset, BCM4334State),
        VMSTATE_UINT32(dl_state, BCM4334State),
        VMSTATE_UINT32(dl_received, BCM4334State),
        VMSTATE_UINT32(dl_total, BCM4334State),
        VMSTATE_UINT8_ARRAY(dl_header, BCM4334State, TRX_HEADER_LEN),
        VMSTATE_BOOL(running, BCM4334State),
        VMSTATE_UINT16_ARRAY(tx_seq, BCM4334State, BUS_CHANNELS),
        VMSTATE_END_OF_LIST()
    },
};

static const Property bcm_properties[] = {
    DEFINE_BCM_WLAN_PROPERTIES(BCM4334State, fw),
};

static void bcm_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    ResettableClass *rc = RESETTABLE_CLASS(klass);
    USBDeviceClass *uc = USB_DEVICE_CLASS(klass);

    rc->phases.hold = bcm_reset_hold;
    dc->vmsd = &bcm_vmstate;
    device_class_set_props(dc, bcm_properties);
    dc->user_creatable = false;
    uc->product_desc = "BCM4334 802.11 Wireless";
    uc->usb_desc = &bcm_desc;
    uc->realize = bcm_realize;
    uc->unrealize = bcm_unrealize;
    uc->handle_attach = usb_desc_attach;
    uc->handle_reset = bcm_handle_reset;
    uc->handle_control = bcm_handle_control;
    uc->handle_data = bcm_handle_data;
}

static const TypeInfo bcm_info = {
    .name = TYPE_BCM4334,
    .parent = TYPE_USB_DEVICE,
    .instance_size = sizeof(BCM4334State),
    .instance_init = bcm_init,
    .class_init = bcm_class_init,
};

static void bcm_register_types(void)
{
    type_register_static(&bcm_info);
}

type_init(bcm_register_types)
