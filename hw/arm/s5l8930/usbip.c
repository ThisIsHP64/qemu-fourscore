/*
 * fourscore usb/ip server: exports the emulated phone's usb device to the host
 *
 * implements the usb/ip 1.1.1 wire protocol (linux Documentation/usb/
 * usbip_protocol.rst) for exactly one exported device, busid "1-1". the host
 * attaches with `usbip attach -r 127.0.0.1 -b 1-1` and its vhci-hcd then sees
 * the phone as a real usb device, so usbmuxd, libimobiledevice and irecovery
 * work unchanged. the listener binds to loopback by default because anything
 * that can connect can drive the guest's usb stack.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/error-report.h"
#include "qemu/bswap.h"
#include "qapi/error.h"
#include "qapi/qapi-types-sockets.h"
#include "io/channel-socket.h"
#include "io/net-listener.h"
#include "hw/arm/s5l8930/usbip.h"

#define USBIP_VERSION        0x0111
#define OP_REQ_DEVLIST       0x8005
#define OP_REP_DEVLIST       0x0005
#define OP_REQ_IMPORT        0x8003
#define OP_REP_IMPORT        0x0003
#define CMD_SUBMIT           1
#define CMD_UNLINK           2
#define RET_SUBMIT           3
#define RET_UNLINK           4

#define OP_HDR_BYTES         8
#define BUSID_BYTES          32
#define PATH_BYTES           256
#define URB_HDR_BYTES        48
#define DEV_RECORD_BYTES     (PATH_BYTES + BUSID_BYTES + 24)
#define USB_SPEED_HIGH       3
#define USBIP_BUSNUM         1
#define USBIP_DEVNUM         2
/* a hostile or buggy client must not make the emulator allocate without bound */
#define USBIP_MAX_XFER       (1 << 20)

static const char usbip_busid[] = "1-1";

struct UsbipServer {
    QIONetListener *listener;
    QIOChannelSocket *client;
    guint watch;
    GByteArray *in;
    bool imported;

    const UsbipDeviceOps *ops;
    void *opaque;
    bool present;
    UsbipDeviceInfo info;
    QTAILQ_HEAD(, UsbipUrb) inflight;
};

static void put16(uint8_t *p, uint16_t v) { stw_be_p(p, v); }
static void put32(uint8_t *p, uint32_t v) { stl_be_p(p, v); }

UsbipUrb *usbip_urb_new_internal(uint8_t ep, bool dir_in, const uint8_t setup[8],
                                 uint32_t len,
                                 void (*done)(void *, UsbipUrb *, int), void *opaque)
{
    UsbipUrb *u = g_new0(UsbipUrb, 1);

    u->ep = ep;
    u->dir_in = dir_in;
    if (setup) {
        memcpy(u->setup, setup, 8);
    }
    u->len = len;
    u->data = g_malloc0(MAX(len, 1));
    u->internal = true;
    u->internal_done = done;
    u->internal_opaque = opaque;
    return u;
}

static void urb_free(UsbipUrb *u)
{
    g_free(u->data);
    g_free(u);
}

static void client_send(UsbipServer *s, const void *buf, size_t len)
{
    Error *err = NULL;

    if (!s->client) {
        return;
    }
    /* loopback writes of a few kilobytes never block for long, so a blocking write is fine */
    if (qio_channel_write_all(QIO_CHANNEL(s->client), buf, len, &err) < 0) {
        warn_report_err(err);
    }
}

static void dev_record(UsbipServer *s, uint8_t *p)
{
    memset(p, 0, DEV_RECORD_BYTES);
    snprintf((char *)p, PATH_BYTES, "/sys/devices/fourscore/usb1/%s", usbip_busid);
    snprintf((char *)p + PATH_BYTES, BUSID_BYTES, "%s", usbip_busid);
    p += PATH_BYTES + BUSID_BYTES;
    put32(p, USBIP_BUSNUM);
    put32(p + 4, USBIP_DEVNUM);
    put32(p + 8, USB_SPEED_HIGH);
    put16(p + 12, s->info.vendor);
    put16(p + 14, s->info.product);
    put16(p + 16, s->info.bcd_device);
    p[18] = s->info.dev_class;
    p[19] = s->info.dev_subclass;
    p[20] = s->info.dev_protocol;
    p[21] = s->info.config_value;
    p[22] = s->info.num_configs;
    p[23] = s->info.num_interfaces;
}

static void client_close(UsbipServer *s)
{
    UsbipUrb *u, *tmp;

    if (s->watch) {
        g_source_remove(s->watch);
        s->watch = 0;
    }
    if (s->client) {
        qio_channel_close(QIO_CHANNEL(s->client), NULL);
        object_unref(OBJECT(s->client));
        s->client = NULL;
    }
    g_byte_array_set_size(s->in, 0);
    s->imported = false;
    /* the device must forget host transfers before they are freed */
    QTAILQ_FOREACH_SAFE(u, &s->inflight, track, tmp) {
        if (!u->internal) {
            s->ops->unlink(s->opaque, u);
            QTAILQ_REMOVE(&s->inflight, u, track);
            urb_free(u);
        }
    }
}

void usbip_complete(UsbipServer *s, UsbipUrb *urb, int status)
{
    QTAILQ_REMOVE(&s->inflight, urb, track);
    if (urb->internal) {
        urb->internal_done(urb->internal_opaque, urb, status);
        urb_free(urb);
        return;
    }
    if (s->client && s->imported) {
        uint32_t data_len = urb->dir_in ? urb->actual : 0;
        g_autofree uint8_t *msg = g_malloc0(URB_HDR_BYTES + data_len);

        put32(msg, RET_SUBMIT);
        put32(msg + 4, urb->seqnum);
        put32(msg + 20, (uint32_t)status);
        put32(msg + 24, urb->actual);
        /* a real linux stub reports zero packets for non isochronous transfers */
        put32(msg + 32, 0);
        memcpy(msg + URB_HDR_BYTES, urb->data, data_len);
        client_send(s, msg, URB_HDR_BYTES + data_len);
    }
    urb_free(urb);
}

static void handle_submit(UsbipServer *s, const uint8_t *h, const uint8_t *payload)
{
    UsbipUrb *u = g_new0(UsbipUrb, 1);

    u->seqnum = ldl_be_p(h + 4);
    u->dir_in = ldl_be_p(h + 12) == 1;
    u->ep = ldl_be_p(h + 16) & 0xf;
    u->len = ldl_be_p(h + 24);
    memcpy(u->setup, h + 40, 8);
    u->data = g_malloc0(MAX(u->len, 1));
    if (!u->dir_in) {
        memcpy(u->data, payload, u->len);
    }
    QTAILQ_INSERT_TAIL(&s->inflight, u, track);
    if (!s->present) {
        usbip_complete(s, u, -ENODEV);
        return;
    }
    s->ops->submit(s->opaque, u);
}

static void handle_unlink(UsbipServer *s, const uint8_t *h)
{
    uint32_t seq = ldl_be_p(h + 4);
    uint32_t victim = ldl_be_p(h + 20);
    uint8_t msg[URB_HDR_BYTES] = { 0 };
    int status = 0;
    UsbipUrb *u;

    QTAILQ_FOREACH(u, &s->inflight, track) {
        if (!u->internal && u->seqnum == victim) {
            if (s->ops->unlink(s->opaque, u)) {
                QTAILQ_REMOVE(&s->inflight, u, track);
                urb_free(u);
                status = -ECONNRESET;
            }
            break;
        }
    }
    put32(msg, RET_UNLINK);
    put32(msg + 4, seq);
    put32(msg + 20, (uint32_t)status);
    client_send(s, msg, sizeof(msg));
}

/* consumes complete messages from the input buffer; returns false to drop the client */
static bool process_input(UsbipServer *s)
{
    for (;;) {
        uint8_t *b = s->in->data;
        size_t n = s->in->len;
        size_t used;

        if (!s->imported) {
            uint16_t code;

            if (n < OP_HDR_BYTES) {
                return true;
            }
            code = lduw_be_p(b + 2);
            if (code == OP_REQ_DEVLIST) {
                uint8_t msg[OP_HDR_BYTES + 4 + DEV_RECORD_BYTES + 4 * USBIP_MAX_INTERFACES];
                size_t len = OP_HDR_BYTES + 4;

                memset(msg, 0, sizeof(msg));
                put16(msg, USBIP_VERSION);
                put16(msg + 2, OP_REP_DEVLIST);
                put32(msg + 8, s->present ? 1 : 0);
                if (s->present) {
                    dev_record(s, msg + len);
                    len += DEV_RECORD_BYTES;
                    for (int i = 0; i < s->info.num_interfaces; i++) {
                        msg[len] = s->info.intf[i].cls;
                        msg[len + 1] = s->info.intf[i].subclass;
                        msg[len + 2] = s->info.intf[i].protocol;
                        len += 4;
                    }
                }
                client_send(s, msg, len);
                return false;
            }
            if (code == OP_REQ_IMPORT) {
                uint8_t msg[OP_HDR_BYTES + DEV_RECORD_BYTES] = { 0 };
                bool ok;

                if (n < OP_HDR_BYTES + BUSID_BYTES) {
                    return true;
                }
                ok = s->present &&
                     !strncmp((char *)b + OP_HDR_BYTES, usbip_busid, BUSID_BYTES);
                put16(msg, USBIP_VERSION);
                put16(msg + 2, OP_REP_IMPORT);
                put32(msg + 4, ok ? 0 : 1);
                if (ok) {
                    dev_record(s, msg + OP_HDR_BYTES);
                }
                client_send(s, msg, ok ? sizeof(msg) : OP_HDR_BYTES);
                g_byte_array_remove_range(s->in, 0, OP_HDR_BYTES + BUSID_BYTES);
                if (!ok) {
                    return false;
                }
                s->imported = true;
                continue;
            }
            qemu_log_mask(LOG_GUEST_ERROR, "usbip: unknown request 0x%04x\n", code);
            return false;
        }

        if (n < URB_HDR_BYTES) {
            return true;
        }
        switch (ldl_be_p(b)) {
        case CMD_SUBMIT: {
            uint32_t len = ldl_be_p(b + 24);
            bool in = ldl_be_p(b + 12) == 1;
            int32_t npkts = (int32_t)ldl_be_p(b + 32);

            if (len > USBIP_MAX_XFER || (npkts > 0)) {
                /* isochronous transfers are not used by the phone's usb functions */
                warn_report("usbip: rejecting transfer (len %u, iso packets %d)", len, npkts);
                return false;
            }
            used = URB_HDR_BYTES + (in ? 0 : len);
            if (n < used) {
                return true;
            }
            handle_submit(s, b, b + URB_HDR_BYTES);
            break;
        }
        case CMD_UNLINK:
            used = URB_HDR_BYTES;
            handle_unlink(s, b);
            break;
        default:
            qemu_log_mask(LOG_GUEST_ERROR, "usbip: unknown command 0x%x\n", ldl_be_p(b));
            return false;
        }
        g_byte_array_remove_range(s->in, 0, used);
    }
}

static gboolean client_readable(QIOChannel *ioc, GIOCondition cond, gpointer opaque)
{
    UsbipServer *s = opaque;
    uint8_t buf[16384];
    ssize_t r;

    r = qio_channel_read(ioc, (char *)buf, sizeof(buf), NULL);
    if (r == QIO_CHANNEL_ERR_BLOCK) {
        return G_SOURCE_CONTINUE;
    }
    if (r <= 0) {
        s->watch = 0;
        client_close(s);
        return G_SOURCE_REMOVE;
    }
    g_byte_array_append(s->in, buf, r);
    if (!process_input(s)) {
        s->watch = 0;
        client_close(s);
        return G_SOURCE_REMOVE;
    }
    return G_SOURCE_CONTINUE;
}

static void client_accept(QIONetListener *listener, QIOChannelSocket *sioc, gpointer opaque)
{
    UsbipServer *s = opaque;

    if (s->client) {
        /* one host attachment at a time, like a single physical cable */
        qio_channel_close(QIO_CHANNEL(sioc), NULL);
        return;
    }
    object_ref(OBJECT(sioc));
    s->client = sioc;
    qio_channel_set_blocking(QIO_CHANNEL(sioc), false, NULL);
    s->watch = qio_channel_add_watch(QIO_CHANNEL(sioc), G_IO_IN | G_IO_HUP | G_IO_ERR,
                                     client_readable, s, NULL);
}

void usbip_server_set_device(UsbipServer *s, const UsbipDeviceInfo *info)
{
    if (info) {
        s->info = *info;
        s->present = true;
        return;
    }
    s->present = false;
    /* an unplug drops the host's attachment, exactly as pulling the cable would */
    client_close(s);
}

UsbipServer *usbip_server_new(const char *host, uint16_t port,
                              const UsbipDeviceOps *ops, void *opaque,
                              Error **errp)
{
    UsbipServer *s = g_new0(UsbipServer, 1);
    SocketAddress addr = {
        .type = SOCKET_ADDRESS_TYPE_INET,
        .u.inet = {
            .host = (char *)host,
            .port = g_strdup_printf("%u", port),
        },
    };

    s->ops = ops;
    s->opaque = opaque;
    s->in = g_byte_array_new();
    QTAILQ_INIT(&s->inflight);
    s->listener = qio_net_listener_new();
    qio_net_listener_set_name(s->listener, "fourscore-usbip");
    if (qio_net_listener_open_sync(s->listener, &addr, 1, errp) < 0) {
        g_free(addr.u.inet.port);
        object_unref(OBJECT(s->listener));
        g_byte_array_free(s->in, true);
        g_free(s);
        return NULL;
    }
    g_free(addr.u.inet.port);
    qio_net_listener_set_client_func(s->listener, client_accept, s, NULL);
    return s;
}

void usbip_track_internal(UsbipServer *s, UsbipUrb *urb)
{
    QTAILQ_INSERT_TAIL(&s->inflight, urb, track);
}
