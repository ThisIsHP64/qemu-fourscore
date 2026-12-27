/*
 * fourscore web remote: drive the phone from another phone's browser on the home network
 *
 * the device serves a small page over plain http on its own port. the page opens a websocket back
 * to the same address, proves it knows the access code, and from then on:
 *   - every changed panel picture goes out as a jpeg, encoded on a worker thread so the main loop
 *     never waits on it. the page acks each one, and only then is the next sent, so a slow phone
 *     sees fewer pictures instead of older ones
 *   - touches, buttons and rotation requests come back and go through the skin, exactly where the
 *     host pointer's would
 *
 * what keeps it to the owner's phone:
 *   - peers outside private, link local and loopback addresses are dropped at accept
 *   - the access code comes from a file the launcher writes (mode 0600) and reaches the page in the
 *     link's fragment, which browsers never send in a request; the page sends it as its first message
 *     and the comparison takes the same time whatever it holds
 *   - the socket must be opened by a page from this server (origin check), so no other site a phone
 *     visits can talk to it
 *   - request heads, frames, client counts, output queues and handshake time are all bounded
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "qemu/osdep.h"
#include <setjmp.h>
#include <jpeglib.h>
#include "qapi/error.h"
#include "qemu/error-report.h"
#include "qemu/main-loop.h"
#include "qemu/module.h"
#include "io/channel-socket.h"
#include "io/net-listener.h"
#include "hw/core/qdev-properties.h"
#include "hw/arm/s5l8930/displaypipe.h"
#include "hw/arm/s5l8930/remote.h"
#include "hw/arm/s5l8930/skin.h"
#include "remote-proto.h"
#include "hw/arm/s5l8930/remote-page.h"

#ifndef JCS_EXTENSIONS
#error "the web remote needs libjpeg-turbo for its bgrx input"
#endif

#define REMOTE_MAX_CLIENTS 8
/* time a connection has to send its request, or its access code once upgraded */
#define REMOTE_HANDSHAKE_MS 5000
/* a page that stops reading is dropped instead of queueing pictures without end */
#define REMOTE_OUT_LIMIT (8 * 1024 * 1024)
/* websocket close codes that tell the page why it was let go, so it stops retrying */
#define REMOTE_CLOSE_BAD_CODE 4001
#define REMOTE_CLOSE_REPLACED 4002

#define REMOTE_CSP "default-src 'none'; script-src 'self'; style-src 'self' 'unsafe-inline'; " \
                   "img-src blob:; connect-src 'self' ws:; frame-ancestors 'none'; base-uri 'none'"

typedef enum RemoteClientPhase {
    RC_HTTP,
    RC_WS_AUTH,
    RC_WS_LIVE,
    RC_CLOSING,
} RemoteClientPhase;

/* what the input handlers ask of the connection they ran for */
typedef enum RemoteAction {
    RA_CONTINUE,
    RA_FLUSH_CLOSE,
    RA_CLOSE,
} RemoteAction;

struct RemoteClient {
    FourscoreRemoteState *s;
    QIOChannelSocket *sioc;
    guint in_watch, out_watch;
    QEMUTimer *deadline;
    RemoteClientPhase phase;
    uint8_t in[REMOTE_HTTP_MAX];
    size_t in_len;
    GByteArray *out;
    size_t out_off;
    QLIST_ENTRY(RemoteClient) next;
};

static void remote_try_send(FourscoreRemoteState *s);

/* the page that drove the phone is gone or going: nothing it held stays held */
static void remote_drop_controller(FourscoreRemoteState *s, RemoteClient *c)
{
    if (s->controller != c) {
        return;
    }
    s->controller = NULL;
    s->controller_gen++;
    s->in_flight = false;
    fourscore_skin_remote_release(s->skin);
}

static void client_free(RemoteClient *c)
{
    FourscoreRemoteState *s = c->s;

    remote_drop_controller(s, c);
    if (c->in_watch) {
        g_source_remove(c->in_watch);
    }
    if (c->out_watch) {
        g_source_remove(c->out_watch);
    }
    timer_free(c->deadline);
    qio_channel_close(QIO_CHANNEL(c->sioc), NULL);
    object_unref(OBJECT(c->sioc));
    g_byte_array_unref(c->out);
    QLIST_REMOVE(c, next);
    s->n_clients--;
    g_free(c);
}

static gboolean client_writable(QIOChannel *ioc, GIOCondition cond, gpointer opaque)
{
    RemoteClient *c = opaque;

    while (c->out_off < c->out->len) {
        ssize_t n = qio_channel_write(ioc, (char *)c->out->data + c->out_off, c->out->len - c->out_off,
                                      NULL);

        if (n == QIO_CHANNEL_ERR_BLOCK) {
            return G_SOURCE_CONTINUE;
        }
        if (n < 0) {
            c->out_watch = 0;
            client_free(c);
            return G_SOURCE_REMOVE;
        }
        c->out_off += n;
    }
    g_byte_array_set_size(c->out, 0);
    c->out_off = 0;
    c->out_watch = 0;
    if (c->phase == RC_CLOSING) {
        client_free(c);
    }
    return G_SOURCE_REMOVE;
}

static size_t client_pending(RemoteClient *c)
{
    return c->out->len - c->out_off;
}

static void client_queue(RemoteClient *c, const void *data, size_t len)
{
    /* drop what already went out once it is worth the move, so the buffer does not only grow */
    if (c->out_off >= 1024 * 1024) {
        g_byte_array_remove_range(c->out, 0, c->out_off);
        c->out_off = 0;
    }
    g_byte_array_append(c->out, data, len);
    if (!c->out_watch) {
        c->out_watch = qio_channel_add_watch(QIO_CHANNEL(c->sioc), G_IO_OUT, client_writable, c, NULL);
    }
}

static void client_ws_send(RemoteClient *c, uint8_t opcode, const void *data, size_t len)
{
    uint8_t head[REMOTE_WS_HEADER_MAX];

    client_queue(c, head, remote_ws_frame_header(head, opcode, len));
    if (len) {
        client_queue(c, data, len);
    }
}

/*
 * stops reading, lets what is queued drain and then closes; c may be freed on return. a peer that
 * never reads its last words is still dropped once the deadline passes
 */
static void client_close_soon(RemoteClient *c)
{
    remote_drop_controller(c->s, c);
    if (c->in_watch) {
        g_source_remove(c->in_watch);
        c->in_watch = 0;
    }
    c->phase = RC_CLOSING;
    timer_mod(c->deadline, qemu_clock_get_ms(QEMU_CLOCK_REALTIME) + REMOTE_HANDSHAKE_MS);
    if (!client_pending(c)) {
        client_free(c);
    }
}

/* ends the websocket with a close frame carrying code */
static void client_ws_close(RemoteClient *c, uint16_t code)
{
    uint8_t payload[2] = { code >> 8, code };

    client_ws_send(c, REMOTE_WS_OP_CLOSE, payload, sizeof(payload));
}

static void client_http_reply(RemoteClient *c, const char *status, const char *type, const char *body,
                              size_t len)
{
    g_autofree char *head = g_strdup_printf(
        "HTTP/1.1 %s\r\n"
        "Content-Type: %s\r\n"
        "Content-Length: %zu\r\n"
        "Cache-Control: no-store\r\n"
        "X-Content-Type-Options: nosniff\r\n"
        "X-Frame-Options: DENY\r\n"
        "Referrer-Policy: no-referrer\r\n"
        "Content-Security-Policy: " REMOTE_CSP "\r\n"
        "Connection: close\r\n"
        "\r\n", status, type, len);

    client_queue(c, head, strlen(head));
    if (len) {
        client_queue(c, body, len);
    }
}

static void client_http_error(RemoteClient *c, const char *status)
{
    client_http_reply(c, status, "text/plain; charset=utf-8", status, strlen(status));
}

/* the request head is complete or hopeless: answer it */
static RemoteAction client_http(RemoteClient *c)
{
    RemoteHttpRequest req;
    g_autofree char *accept = NULL;
    g_autofree char *reply = NULL;

    switch (remote_http_parse((const char *)c->in, c->in_len, &req)) {
    case REMOTE_HTTP_INCOMPLETE:
        return RA_CONTINUE;
    case REMOTE_HTTP_TOO_LARGE:
        client_http_error(c, "431 Request Header Fields Too Large");
        return RA_FLUSH_CLOSE;
    case REMOTE_HTTP_BAD:
        client_http_error(c, "400 Bad Request");
        return RA_FLUSH_CLOSE;
    case REMOTE_HTTP_OK:
        break;
    }
    if (!remote_host_is_address(req.host)) {
        client_http_error(c, "421 Misdirected Request");
        return RA_FLUSH_CLOSE;
    }
    if (!strcmp(req.path, "/")) {
        client_http_reply(c, "200 OK", "text/html; charset=utf-8", remote_page_index_html,
                          strlen(remote_page_index_html));
        return RA_FLUSH_CLOSE;
    }
    if (!strcmp(req.path, "/remote.js")) {
        client_http_reply(c, "200 OK", "text/javascript; charset=utf-8", remote_page_remote_js,
                          strlen(remote_page_remote_js));
        return RA_FLUSH_CLOSE;
    }
    if (strcmp(req.path, "/ws")) {
        client_http_error(c, "404 Not Found");
        return RA_FLUSH_CLOSE;
    }
    if (!req.upgrade) {
        client_http_error(c, "400 Bad Request");
        return RA_FLUSH_CLOSE;
    }
    if (!remote_origin_matches(req.origin, req.host)) {
        client_http_error(c, "403 Forbidden");
        return RA_FLUSH_CLOSE;
    }
    accept = remote_ws_accept_key(req.ws_key);
    reply = g_strdup_printf("HTTP/1.1 101 Switching Protocols\r\n"
                            "Upgrade: websocket\r\n"
                            "Connection: Upgrade\r\n"
                            "Sec-WebSocket-Accept: %s\r\n"
                            "\r\n", accept);
    client_queue(c, reply, strlen(reply));
    /* anything after the head is already websocket traffic */
    memmove(c->in, c->in + req.head_len, c->in_len - req.head_len);
    c->in_len -= req.head_len;
    c->phase = RC_WS_AUTH;
    /* the access code has its own full window from here */
    timer_mod(c->deadline, qemu_clock_get_ms(QEMU_CLOCK_REALTIME) + REMOTE_HANDSHAKE_MS);
    return RA_CONTINUE;
}

/* the page proved it knows the code: it becomes the one that drives the phone */
static void client_authorize(RemoteClient *c)
{
    FourscoreRemoteState *s = c->s;
    static const uint8_t ready = REMOTE_OUT_READY;

    if (s->controller) {
        RemoteClient *old = s->controller;

        client_ws_close(old, REMOTE_CLOSE_REPLACED);
        client_close_soon(old);
    }
    s->controller = c;
    s->controller_gen++;
    c->phase = RC_WS_LIVE;
    timer_del(c->deadline);
    client_ws_send(c, REMOTE_WS_OP_BINARY, &ready, 1);
    /* the new page has seen nothing yet, so it gets the current picture straight away */
    s->dirty = true;
    s->in_flight = false;
    remote_try_send(s);
}

static RemoteAction client_message(RemoteClient *c, const uint8_t *p, size_t len)
{
    FourscoreRemoteState *s = c->s;
    RemoteMsg m;

    if (!remote_msg_parse(p, len, s->display->panel_width, s->display->panel_height, &m)) {
        return RA_CLOSE;
    }
    switch (m.type) {
    case REMOTE_MSG_TOUCH:
        fourscore_skin_remote_touch(s->skin, m.arg != REMOTE_TOUCH_UP, m.x, m.y);
        break;
    case REMOTE_MSG_BUTTON:
        fourscore_skin_remote_button(s->skin, m.arg, m.down);
        break;
    case REMOTE_MSG_ROTATE:
        fourscore_skin_set_rotation(s->skin, m.arg);
        break;
    case REMOTE_MSG_ACK:
        s->in_flight = false;
        remote_try_send(s);
        break;
    }
    return RA_CONTINUE;
}

/* handles every whole frame buffered so far */
static RemoteAction client_ws(RemoteClient *c)
{
    for (;;) {
        RemoteWsFrame f;
        uint8_t *payload;
        size_t total;
        RemoteAction act = RA_CONTINUE;

        /* replies a peer never reads (pongs to a ping flood) must not pile up without end */
        if (client_pending(c) > REMOTE_OUT_LIMIT) {
            return RA_CLOSE;
        }
        switch (remote_ws_parse(c->in, c->in_len, REMOTE_WS_CLIENT_MAX, &f)) {
        case REMOTE_WS_NEED_MORE:
            return RA_CONTINUE;
        case REMOTE_WS_BAD:
            return RA_CLOSE;
        case REMOTE_WS_OK:
            break;
        }
        total = f.header_len + f.payload_len;
        if (c->in_len < total) {
            return RA_CONTINUE;
        }
        payload = c->in + f.header_len;
        remote_ws_unmask(payload, f.payload_len, f.mask);

        switch (f.opcode) {
        case REMOTE_WS_OP_CLOSE:
            client_ws_close(c, 1000);
            return RA_FLUSH_CLOSE;
        case REMOTE_WS_OP_PING:
            client_ws_send(c, REMOTE_WS_OP_PONG, payload, f.payload_len);
            break;
        case REMOTE_WS_OP_PONG:
            break;
        case REMOTE_WS_OP_TEXT:
            if (c->phase != RC_WS_AUTH) {
                return RA_CLOSE;
            }
            if (!remote_token_equal(payload, f.payload_len, c->s->token, c->s->token_len)) {
                client_ws_close(c, REMOTE_CLOSE_BAD_CODE);
                return RA_FLUSH_CLOSE;
            }
            client_authorize(c);
            break;
        case REMOTE_WS_OP_BINARY:
            if (c->phase != RC_WS_LIVE) {
                return RA_CLOSE;
            }
            act = client_message(c, payload, f.payload_len);
            break;
        }
        if (act != RA_CONTINUE) {
            return act;
        }
        memmove(c->in, c->in + total, c->in_len - total);
        c->in_len -= total;
    }
}

static gboolean client_readable(QIOChannel *ioc, GIOCondition cond, gpointer opaque)
{
    RemoteClient *c = opaque;
    RemoteAction act;
    ssize_t n;

    if (c->in_len == sizeof(c->in)) {
        /* unreachable while parsing keeps up, as no head or frame we accept fills the buffer */
        act = RA_CLOSE;
    } else {
        n = qio_channel_read(ioc, (char *)c->in + c->in_len, sizeof(c->in) - c->in_len, NULL);
        if (n == QIO_CHANNEL_ERR_BLOCK) {
            return G_SOURCE_CONTINUE;
        }
        if (n <= 0) {
            act = RA_CLOSE;
        } else {
            c->in_len += n;
            act = c->phase == RC_HTTP ? client_http(c) : client_ws(c);
        }
    }
    switch (act) {
    case RA_CONTINUE:
        return G_SOURCE_CONTINUE;
    case RA_FLUSH_CLOSE:
        /* this watch is the one dispatching, so it ends by returning rather than being removed */
        c->in_watch = 0;
        client_close_soon(c);
        return G_SOURCE_REMOVE;
    case RA_CLOSE:
    default:
        c->in_watch = 0;
        client_free(c);
        return G_SOURCE_REMOVE;
    }
}

static void client_deadline(void *opaque)
{
    RemoteClient *c = opaque;

    if (c->phase != RC_WS_LIVE) {
        client_free(c);
    }
}

static void remote_accept(QIONetListener *listener, QIOChannelSocket *sioc, gpointer opaque)
{
    FourscoreRemoteState *s = opaque;
    RemoteClient *c;

    if (!remote_addr_allowed((struct sockaddr *)&sioc->remoteAddr, sioc->remoteAddrLen) ||
        s->n_clients >= REMOTE_MAX_CLIENTS) {
        qio_channel_close(QIO_CHANNEL(sioc), NULL);
        return;
    }
    if (!qio_channel_set_blocking(QIO_CHANNEL(sioc), false, NULL)) {
        qio_channel_close(QIO_CHANNEL(sioc), NULL);
        return;
    }
    /* touches are a few bytes each and must not wait to be batched */
    qio_channel_set_delay(QIO_CHANNEL(sioc), false);
    qio_channel_set_name(QIO_CHANNEL(sioc), "fourscore-remote-client");

    c = g_new0(RemoteClient, 1);
    c->s = s;
    c->sioc = sioc;
    object_ref(OBJECT(sioc));
    c->out = g_byte_array_new();
    c->phase = RC_HTTP;
    c->deadline = timer_new_ms(QEMU_CLOCK_REALTIME, client_deadline, c);
    timer_mod(c->deadline, qemu_clock_get_ms(QEMU_CLOCK_REALTIME) + REMOTE_HANDSHAKE_MS);
    QLIST_INSERT_HEAD(&s->clients, c, next);
    s->n_clients++;
    c->in_watch = qio_channel_add_watch(QIO_CHANNEL(sioc), G_IO_IN | G_IO_HUP | G_IO_ERR,
                                        client_readable, c, NULL);
}

/* libjpeg reports errors by calling this, which must not return */
typedef struct RemoteJpegError {
    struct jpeg_error_mgr pub;
    jmp_buf jump;
} RemoteJpegError;

static void remote_jpeg_exit(j_common_ptr cinfo)
{
    longjmp(((RemoteJpegError *)cinfo->err)->jump, 1);
}

static void remote_jpeg_quiet(j_common_ptr cinfo)
{
}

static size_t remote_panel_pixels(FourscoreRemoteState *s)
{
    return (size_t)s->display->panel_width * s->display->panel_height;
}

/* one picture message: websocket header, picture header and the jpeg; NULL when encoding failed */
static GByteArray *remote_encode(const uint32_t *pixels, uint32_t width, uint32_t height, uint32_t rotation,
                                 int quality)
{
    struct jpeg_compress_struct cinfo;
    RemoteJpegError err;
    unsigned char *jpeg = NULL;
    unsigned long jpeg_len = 0;
    uint8_t ws[REMOTE_WS_HEADER_MAX], head[REMOTE_OUT_FRAME_HEADER];
    size_t ws_len;
    GByteArray *out;

    cinfo.err = jpeg_std_error(&err.pub);
    err.pub.error_exit = remote_jpeg_exit;
    err.pub.output_message = remote_jpeg_quiet;
    if (setjmp(err.jump)) {
        jpeg_destroy_compress(&cinfo);
        free(jpeg);
        return NULL;
    }
    jpeg_create_compress(&cinfo);
    jpeg_mem_dest(&cinfo, &jpeg, &jpeg_len);
    cinfo.image_width = width;
    cinfo.image_height = height;
    /* the panel is xrgb8888 words, which little endian memory holds as b, g, r, x */
    cinfo.input_components = 4;
    cinfo.in_color_space = JCS_EXT_BGRX;
    jpeg_set_defaults(&cinfo);
    jpeg_set_quality(&cinfo, quality, TRUE);
    cinfo.dct_method = JDCT_IFAST;
    jpeg_start_compress(&cinfo, TRUE);
    while (cinfo.next_scanline < cinfo.image_height) {
        JSAMPROW row = (JSAMPROW)(pixels + (size_t)cinfo.next_scanline * width);

        jpeg_write_scanlines(&cinfo, &row, 1);
    }
    jpeg_finish_compress(&cinfo);
    jpeg_destroy_compress(&cinfo);

    remote_frame_header(head, rotation, width, height);
    ws_len = remote_ws_frame_header(ws, REMOTE_WS_OP_BINARY, sizeof(head) + jpeg_len);
    out = g_byte_array_sized_new(ws_len + sizeof(head) + jpeg_len);
    g_byte_array_append(out, ws, ws_len);
    g_byte_array_append(out, head, sizeof(head));
    g_byte_array_append(out, jpeg, jpeg_len);
    free(jpeg);
    return out;
}

static void *remote_worker(void *opaque)
{
    FourscoreRemoteState *s = opaque;

    qemu_mutex_lock(&s->lock);
    while (!s->stop) {
        uint32_t rotation;
        uint64_t gen;
        GByteArray *out;

        if (!s->job_ready) {
            qemu_cond_wait(&s->cond, &s->lock);
            continue;
        }
        rotation = s->job_rotation;
        gen = s->job_gen;
        s->job_ready = false;
        s->encoding = true;
        qemu_mutex_unlock(&s->lock);

        /* job_pixels is left alone by the main loop while encoding is set */
        out = remote_encode(s->job_pixels, s->display->panel_width, s->display->panel_height, rotation,
                            s->quality);

        qemu_mutex_lock(&s->lock);
        s->encoding = false;
        s->result = out;
        s->result_gen = gen;
        s->result_ready = true;
        qemu_bh_schedule(s->done_bh);
    }
    qemu_mutex_unlock(&s->lock);
    return NULL;
}

/* a picture finished encoding: it goes to the page it was made for, if that one is still here */
static void remote_done(void *opaque)
{
    FourscoreRemoteState *s = opaque;
    RemoteClient *c = s->controller;
    GByteArray *out;
    uint64_t gen;

    qemu_mutex_lock(&s->lock);
    if (!s->result_ready) {
        qemu_mutex_unlock(&s->lock);
        return;
    }
    out = s->result;
    gen = s->result_gen;
    s->result = NULL;
    s->result_ready = false;
    qemu_mutex_unlock(&s->lock);

    if (c && gen == s->controller_gen) {
        if (!out) {
            /* nothing went out, so no ack will come; the next change tries again */
            s->in_flight = false;
        } else if (client_pending(c) > REMOTE_OUT_LIMIT) {
            client_free(c);
        } else {
            client_queue(c, out->data, out->len);
        }
    }
    if (out) {
        g_byte_array_unref(out);
    }
    remote_try_send(s);
}

/* hands the worker the current panel when a page wants one and the worker is free */
static void remote_try_send(FourscoreRemoteState *s)
{
    const uint32_t *panel;
    uint32_t rotation;

    if (!s->controller || s->in_flight || !s->dirty) {
        return;
    }
    panel = s5l8930_displaypipe_panel(s->display, &rotation);
    if (!panel) {
        return;
    }
    qemu_mutex_lock(&s->lock);
    if (s->job_ready || s->encoding || s->result_ready) {
        /* remote_done calls back here once the worker's current picture is dealt with */
        qemu_mutex_unlock(&s->lock);
        return;
    }
    memcpy(s->job_pixels, panel, remote_panel_pixels(s) * sizeof(uint32_t));
    s->job_rotation = rotation;
    s->job_gen = s->controller_gen;
    s->job_ready = true;
    qemu_cond_signal(&s->cond);
    qemu_mutex_unlock(&s->lock);
    s->dirty = false;
    s->in_flight = true;
}

static void remote_panel_changed(void *opaque)
{
    FourscoreRemoteState *s = opaque;

    s->dirty = true;
    remote_try_send(s);
}

/* reads the access code the launcher wrote; it must be private to the user and url safe */
static bool remote_load_token(FourscoreRemoteState *s, Error **errp)
{
    g_autofree char *text = NULL;
    g_autoptr(GError) gerr = NULL;
    GStatBuf st;
    size_t len;

    if (!s->token_file || !*s->token_file) {
        error_setg(errp, "fourscore-remote: token-file must name the access code file");
        return false;
    }
    if (g_stat(s->token_file, &st) < 0) {
        error_setg_errno(errp, errno, "fourscore-remote: cannot read %s", s->token_file);
        return false;
    }
    if (st.st_mode & 077) {
        error_setg(errp, "fourscore-remote: %s must be readable by its owner only (chmod 600)",
                   s->token_file);
        return false;
    }
    if (!g_file_get_contents(s->token_file, &text, NULL, &gerr)) {
        error_setg(errp, "fourscore-remote: cannot read %s: %s", s->token_file, gerr->message);
        return false;
    }
    g_strstrip(text);
    len = strlen(text);
    if (len < REMOTE_TOKEN_MIN || len > REMOTE_TOKEN_MAX || len > sizeof(s->token)) {
        error_setg(errp, "fourscore-remote: the access code in %s must be %d to %d characters",
                   s->token_file, REMOTE_TOKEN_MIN, REMOTE_TOKEN_MAX);
        return false;
    }
    for (size_t i = 0; i < len; i++) {
        if (!g_ascii_isalnum(text[i]) && text[i] != '-' && text[i] != '_') {
            error_setg(errp, "fourscore-remote: the access code in %s may only hold letters, digits, "
                       "'-' and '_'", s->token_file);
            return false;
        }
    }
    memcpy(s->token, text, len);
    s->token_len = len;
    return true;
}

static void remote_realize(DeviceState *dev, Error **errp)
{
    FourscoreRemoteState *s = FOURSCORE_REMOTE(dev);
    g_autofree char *port = NULL;
    SocketAddress addr = { .type = SOCKET_ADDRESS_TYPE_INET };
    Error *local_err = NULL;

    if (!s->port) {
        error_setg(errp, "fourscore-remote: port must be set");
        return;
    }
    if (!s->skin || !s->display) {
        error_setg(errp, "fourscore-remote: skin and display links must be set");
        return;
    }
    if (s->quality < 10 || s->quality > 95) {
        error_setg(errp, "fourscore-remote: quality must be 10 to 95");
        return;
    }
    if (!remote_load_token(s, errp)) {
        return;
    }

    port = g_strdup_printf("%u", s->port);
    addr.u.inet.host = (char *)"0.0.0.0";
    addr.u.inet.port = port;
    s->listener = qio_net_listener_new();
    qio_net_listener_set_name(s->listener, "fourscore-remote");
    if (qio_net_listener_open_sync(s->listener, &addr, REMOTE_MAX_CLIENTS, &local_err) < 0) {
        /* a busy port costs the remote, never the phone: it still boots for the window */
        warn_reportf_err(local_err, "fourscore-remote: cannot listen on port %u, the web remote is off: ",
                         s->port);
        object_unref(OBJECT(s->listener));
        s->listener = NULL;
        return;
    }
    qio_net_listener_set_client_func(s->listener, remote_accept, s, NULL);

    QLIST_INIT(&s->clients);
    s->job_pixels = g_new0(uint32_t, remote_panel_pixels(s));
    qemu_mutex_init(&s->lock);
    qemu_cond_init(&s->cond);
    s->done_bh = qemu_bh_new(remote_done, s);
    qemu_thread_create(&s->worker, "fourscore-remote", remote_worker, s, QEMU_THREAD_JOINABLE);
    s->worker_started = true;
    s5l8930_displaypipe_set_panel_notify(s->display, remote_panel_changed, s);
}

static void remote_unrealize(DeviceState *dev)
{
    FourscoreRemoteState *s = FOURSCORE_REMOTE(dev);

    if (s->display) {
        s5l8930_displaypipe_set_panel_notify(s->display, NULL, NULL);
    }
    while (!QLIST_EMPTY(&s->clients)) {
        client_free(QLIST_FIRST(&s->clients));
    }
    if (s->listener) {
        qio_net_listener_disconnect(s->listener);
        object_unref(OBJECT(s->listener));
        s->listener = NULL;
    }
    if (s->worker_started) {
        qemu_mutex_lock(&s->lock);
        s->stop = true;
        qemu_cond_signal(&s->cond);
        qemu_mutex_unlock(&s->lock);
        qemu_thread_join(&s->worker);
        s->worker_started = false;
        qemu_bh_delete(s->done_bh);
        if (s->result) {
            g_byte_array_unref(s->result);
            s->result = NULL;
        }
        qemu_cond_destroy(&s->cond);
        qemu_mutex_destroy(&s->lock);
    }
    g_free(s->job_pixels);
    s->job_pixels = NULL;
}

static const Property remote_properties[] = {
    DEFINE_PROP_UINT16("port", FourscoreRemoteState, port, 0),
    DEFINE_PROP_STRING("token-file", FourscoreRemoteState, token_file),
    DEFINE_PROP_UINT8("quality", FourscoreRemoteState, quality, 70),
    DEFINE_PROP_LINK("skin", FourscoreRemoteState, skin, TYPE_FOURSCORE_SKIN, FourscoreSkinState *),
    DEFINE_PROP_LINK("display", FourscoreRemoteState, display, TYPE_S5L8930_DISPLAYPIPE,
                     S5L8930DisplayPipeState *),
};

static void remote_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    dc->realize = remote_realize;
    dc->unrealize = remote_unrealize;
    device_class_set_props(dc, remote_properties);
    dc->user_creatable = false;
}

static const TypeInfo remote_info = {
    .name = TYPE_FOURSCORE_REMOTE,
    .parent = TYPE_DEVICE,
    .instance_size = sizeof(FourscoreRemoteState),
    .class_init = remote_class_init,
};

static void remote_register_types(void)
{
    type_register_static(&remote_info);
}

type_init(remote_register_types)
