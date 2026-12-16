/*
 * fourscore web remote: http request heads, websocket framing, page messages and the peer check
 *
 * nothing here touches a device or a socket, so every parser can be fed hostile bytes in a unit
 * test. each one bounds its reads by the length it is given and rejects what it does not expect.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "qemu/osdep.h"
#include <netinet/in.h>
#include <arpa/inet.h>
#include "remote-proto.h"

#define WS_GUID "258EAFA5-E914-47DA-95CA-C5AB0DC85B11"
/* buttons the skin drives: home, hold, volume up, volume down, ringer */
#define REMOTE_BUTTONS 5

/* copies a header value when it fits; a value too long to keep reads as absent */
static void copy_value(char *dst, size_t size, const char *src, size_t len)
{
    if (len >= size) {
        dst[0] = '\0';
        return;
    }
    memcpy(dst, src, len);
    dst[len] = '\0';
}

/* whether a comma separated header value lists token, compared without case */
static bool list_has_token(const char *value, size_t len, const char *token)
{
    size_t tlen = strlen(token), i = 0;

    while (i < len) {
        size_t start, end;

        while (i < len && (value[i] == ' ' || value[i] == '\t' || value[i] == ',')) {
            i++;
        }
        start = i;
        while (i < len && value[i] != ',') {
            i++;
        }
        end = i;
        while (end > start && (value[end - 1] == ' ' || value[end - 1] == '\t')) {
            end--;
        }
        if (end - start == tlen && !g_ascii_strncasecmp(value + start, token, tlen)) {
            return true;
        }
    }
    return false;
}

/* a websocket key is the base64 of exactly 16 bytes, which is always 24 characters */
static bool ws_key_valid(const char *key)
{
    size_t n = strlen(key);

    if (n != 24 || key[22] != '=' || key[23] != '=') {
        return false;
    }
    for (size_t i = 0; i < 22; i++) {
        if (!g_ascii_isalnum(key[i]) && key[i] != '+' && key[i] != '/') {
            return false;
        }
    }
    return true;
}

RemoteHttpStatus remote_http_parse(const char *buf, size_t len, RemoteHttpRequest *req)
{
    size_t scan = MIN(len, REMOTE_HTTP_MAX), head_end = 0, line_end, pos;
    bool upgrade_ws = false, conn_upgrade = false, version_13 = false;
    const char *sp1, *sp2, *path_end;

    memset(req, 0, sizeof(*req));
    for (size_t i = 0; i + 4 <= scan; i++) {
        if (!memcmp(buf + i, "\r\n\r\n", 4)) {
            head_end = i + 4;
            break;
        }
    }
    if (!head_end) {
        return len >= REMOTE_HTTP_MAX ? REMOTE_HTTP_TOO_LARGE : REMOTE_HTTP_INCOMPLETE;
    }
    req->head_len = head_end;
    /* a nul inside the head would cut the string helpers short of what the length says */
    if (memchr(buf, '\0', head_end)) {
        return REMOTE_HTTP_BAD;
    }

    /* request line: GET <target> HTTP/1.x */
    line_end = (const char *)g_strstr_len(buf, head_end, "\r\n") - buf;
    if (line_end < 14 || strncmp(buf, "GET ", 4)) {
        return REMOTE_HTTP_BAD;
    }
    sp1 = buf + 3;
    sp2 = memchr(sp1 + 1, ' ', line_end - 4);
    if (!sp2 || sp1[1] != '/') {
        return REMOTE_HTTP_BAD;
    }
    if (buf + line_end - (sp2 + 1) != 8 ||
        (strncmp(sp2 + 1, "HTTP/1.1", 8) && strncmp(sp2 + 1, "HTTP/1.0", 8))) {
        return REMOTE_HTTP_BAD;
    }
    path_end = sp1 + 1;
    while (path_end < sp2 && *path_end != '?' && *path_end != '#') {
        path_end++;
    }
    copy_value(req->path, sizeof(req->path), sp1 + 1, path_end - (sp1 + 1));

    /* header fields, one per line, up to the blank line */
    pos = line_end + 2;
    while (pos < head_end - 2) {
        const char *line = buf + pos, *colon, *value;
        size_t llen = (const char *)g_strstr_len(line, head_end - pos, "\r\n") - line;
        size_t nlen, vlen;

        colon = memchr(line, ':', llen);
        if (!colon || colon == line) {
            return REMOTE_HTTP_BAD;
        }
        nlen = colon - line;
        value = colon + 1;
        vlen = llen - nlen - 1;
        while (vlen && (*value == ' ' || *value == '\t')) {
            value++;
            vlen--;
        }
        while (vlen && (value[vlen - 1] == ' ' || value[vlen - 1] == '\t')) {
            vlen--;
        }
#define NAME_IS(s) (nlen == strlen(s) && !g_ascii_strncasecmp(line, s, nlen))
        if (NAME_IS("host")) {
            copy_value(req->host, sizeof(req->host), value, vlen);
        } else if (NAME_IS("origin")) {
            copy_value(req->origin, sizeof(req->origin), value, vlen);
        } else if (NAME_IS("upgrade")) {
            upgrade_ws = list_has_token(value, vlen, "websocket");
        } else if (NAME_IS("connection")) {
            conn_upgrade = list_has_token(value, vlen, "upgrade");
        } else if (NAME_IS("sec-websocket-version")) {
            version_13 = vlen == 2 && !strncmp(value, "13", 2);
        } else if (NAME_IS("sec-websocket-key")) {
            copy_value(req->ws_key, sizeof(req->ws_key), value, vlen);
        }
#undef NAME_IS
        pos += llen + 2;
    }
    req->upgrade = upgrade_ws && conn_upgrade && version_13 && ws_key_valid(req->ws_key);
    return REMOTE_HTTP_OK;
}

char *remote_ws_accept_key(const char *client_key)
{
    g_autoptr(GChecksum) sha = g_checksum_new(G_CHECKSUM_SHA1);
    guint8 digest[20];
    gsize digest_len = sizeof(digest);

    g_checksum_update(sha, (const guchar *)client_key, strlen(client_key));
    g_checksum_update(sha, (const guchar *)WS_GUID, strlen(WS_GUID));
    g_checksum_get_digest(sha, digest, &digest_len);
    return g_base64_encode(digest, digest_len);
}

bool remote_host_is_address(const char *host)
{
    char addr[64];
    const char *end, *port = NULL;
    uint8_t bin[16];
    size_t len;

    if (host[0] == '[') {
        end = strchr(host, ']');
        if (!end) {
            return false;
        }
        len = end - host - 1;
        host++;
        if (end[1] == ':') {
            port = end + 2;
        } else if (end[1]) {
            return false;
        }
    } else {
        end = strchr(host, ':');
        len = end ? (size_t)(end - host) : strlen(host);
        port = end ? end + 1 : NULL;
    }
    if (!len || len >= sizeof(addr)) {
        return false;
    }
    if (port) {
        size_t plen = strlen(port);

        if (!plen || plen > 5 || strspn(port, "0123456789") != plen) {
            return false;
        }
    }
    memcpy(addr, host, len);
    addr[len] = '\0';
    return inet_pton(AF_INET, addr, bin) == 1 || inet_pton(AF_INET6, addr, bin) == 1;
}

bool remote_origin_matches(const char *origin, const char *host)
{
    static const char scheme[] = "http://";

    if (!origin[0] || !host[0] || g_ascii_strncasecmp(origin, scheme, strlen(scheme))) {
        return false;
    }
    return !g_ascii_strcasecmp(origin + strlen(scheme), host);
}

size_t remote_ws_frame_header(uint8_t *out, uint8_t opcode, uint64_t payload_len)
{
    out[0] = 0x80 | (opcode & 0x0f);
    if (payload_len < 126) {
        out[1] = payload_len;
        return 2;
    }
    if (payload_len <= 0xffff) {
        out[1] = 126;
        out[2] = payload_len >> 8;
        out[3] = payload_len;
        return 4;
    }
    out[1] = 127;
    for (int i = 0; i < 8; i++) {
        out[2 + i] = payload_len >> (56 - 8 * i);
    }
    return 10;
}

RemoteWsStatus remote_ws_parse(const uint8_t *buf, size_t len, size_t max_payload, RemoteWsFrame *f)
{
    uint64_t plen;
    size_t ext;
    uint8_t opcode;

    if (len < 2) {
        return REMOTE_WS_NEED_MORE;
    }
    opcode = buf[0] & 0x0f;
    /* fin set, no extension bits, and no continuation: the page never fragments its messages */
    if ((buf[0] & 0xf0) != 0x80) {
        return REMOTE_WS_BAD;
    }
    if (opcode != REMOTE_WS_OP_TEXT && opcode != REMOTE_WS_OP_BINARY && opcode != REMOTE_WS_OP_CLOSE &&
        opcode != REMOTE_WS_OP_PING && opcode != REMOTE_WS_OP_PONG) {
        return REMOTE_WS_BAD;
    }
    /* rfc 6455 requires every client frame to be masked */
    if (!(buf[1] & 0x80)) {
        return REMOTE_WS_BAD;
    }
    plen = buf[1] & 0x7f;
    ext = plen == 126 ? 2 : plen == 127 ? 8 : 0;
    if (len < 2 + ext) {
        return REMOTE_WS_NEED_MORE;
    }
    if (ext) {
        plen = 0;
        for (size_t i = 0; i < ext; i++) {
            plen = (plen << 8) | buf[2 + i];
        }
    }
    if (plen > max_payload || ((opcode & 0x8) && plen > 125)) {
        return REMOTE_WS_BAD;
    }
    if (len < 2 + ext + 4) {
        return REMOTE_WS_NEED_MORE;
    }
    f->opcode = opcode;
    f->header_len = 2 + ext + 4;
    f->payload_len = plen;
    memcpy(f->mask, buf + 2 + ext, 4);
    return REMOTE_WS_OK;
}

void remote_ws_unmask(uint8_t *payload, size_t len, const uint8_t mask[4])
{
    for (size_t i = 0; i < len; i++) {
        payload[i] ^= mask[i & 3];
    }
}

static unsigned le16(const uint8_t *p)
{
    return p[0] | (p[1] << 8);
}

bool remote_msg_parse(const uint8_t *p, size_t len, unsigned panel_w, unsigned panel_h, RemoteMsg *m)
{
    memset(m, 0, sizeof(*m));
    if (!len) {
        return false;
    }
    m->type = p[0];
    switch (p[0]) {
    case REMOTE_MSG_TOUCH:
        if (len != 6 || p[1] > REMOTE_TOUCH_MOVE) {
            return false;
        }
        m->arg = p[1];
        m->x = le16(p + 2);
        m->y = le16(p + 4);
        return m->x < panel_w && m->y < panel_h;
    case REMOTE_MSG_BUTTON:
        if (len != 3 || p[1] >= REMOTE_BUTTONS || p[2] > 1) {
            return false;
        }
        m->arg = p[1];
        m->down = p[2];
        return true;
    case REMOTE_MSG_ROTATE:
        if (len != 2 || p[1] > 3) {
            return false;
        }
        m->arg = p[1] * 90;
        return true;
    case REMOTE_MSG_ACK:
        return len == 1;
    default:
        return false;
    }
}

void remote_frame_header(uint8_t out[REMOTE_OUT_FRAME_HEADER], unsigned rotation, unsigned w, unsigned h)
{
    out[0] = REMOTE_OUT_FRAME;
    out[1] = rotation / 90 % 4;
    out[2] = w;
    out[3] = w >> 8;
    out[4] = h;
    out[5] = h >> 8;
}

bool remote_token_equal(const uint8_t *a, size_t alen, const uint8_t *b, size_t blen)
{
    uint8_t diff = alen != blen;
    size_t n = MIN(alen, blen);

    /* the loop runs over the shorter length whatever the bytes are */
    for (size_t i = 0; i < n; i++) {
        diff |= a[i] ^ b[i];
    }
    return !diff;
}

static bool ipv4_allowed(uint32_t a)
{
    return (a >> 24) == 10 ||                 /* 10.0.0.0/8 */
           (a >> 20) == ((172 << 4) | 1) ||   /* 172.16.0.0/12 */
           (a >> 16) == ((192 << 8) | 168) || /* 192.168.0.0/16 */
           (a >> 16) == ((169 << 8) | 254) || /* 169.254.0.0/16 link local */
           (a >> 24) == 127;                  /* loopback */
}

bool remote_addr_allowed(const struct sockaddr *sa, socklen_t len)
{
    if (sa->sa_family == AF_INET && len >= (socklen_t)sizeof(struct sockaddr_in)) {
        const struct sockaddr_in *in = (const struct sockaddr_in *)sa;

        return ipv4_allowed(ntohl(in->sin_addr.s_addr));
    }
    if (sa->sa_family == AF_INET6 && len >= (socklen_t)sizeof(struct sockaddr_in6)) {
        const uint8_t *b = ((const struct sockaddr_in6 *)sa)->sin6_addr.s6_addr;
        static const uint8_t mapped[12] = { 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0xff, 0xff };
        static const uint8_t loop[16] = { [15] = 1 };

        if (!memcmp(b, mapped, sizeof(mapped))) {
            return ipv4_allowed(((uint32_t)b[12] << 24) | (b[13] << 16) | (b[14] << 8) | b[15]);
        }
        return !memcmp(b, loop, sizeof(loop)) ||
               (b[0] & 0xfe) == 0xfc ||                  /* fc00::/7 unique local */
               (b[0] == 0xfe && (b[1] & 0xc0) == 0x80);  /* fe80::/10 link local */
    }
    return false;
}
