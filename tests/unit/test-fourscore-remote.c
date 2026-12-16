/*
 * unit tests of the fourscore web remote's wire formats: request heads, websocket frames, page
 * messages and the home network check
 */
#include "qemu/osdep.h"
#include <netinet/in.h>
#include <arpa/inet.h>
#include "../../hw/arm/s5l8930/remote-proto.h"

#define UPGRADE_HEAD \
    "GET /ws HTTP/1.1\r\n" \
    "Host: 192.168.1.20:8064\r\n" \
    "Upgrade: websocket\r\n" \
    "Connection: keep-alive, Upgrade\r\n" \
    "Origin: http://192.168.1.20:8064\r\n" \
    "Sec-WebSocket-Key: dGhlIHNhbXBsZSBub25jZQ==\r\n" \
    "Sec-WebSocket-Version: 13\r\n" \
    "\r\n"

static RemoteHttpStatus parse_str(const char *s, RemoteHttpRequest *req)
{
    return remote_http_parse(s, strlen(s), req);
}

static void test_http_page(void)
{
    RemoteHttpRequest req;
    const char *head = "GET /remote.js?x=1 HTTP/1.1\r\nHost: a\r\n\r\ntrailing";

    g_assert_cmpint(parse_str(head, &req), ==, REMOTE_HTTP_OK);
    g_assert_cmpstr(req.path, ==, "/remote.js");
    g_assert_cmpstr(req.host, ==, "a");
    g_assert_false(req.upgrade);
    g_assert_cmpuint(req.head_len, ==, strlen(head) - strlen("trailing"));

    g_assert_cmpint(parse_str("GET / HTTP/1.0\r\n\r\n", &req), ==, REMOTE_HTTP_OK);
    g_assert_cmpstr(req.path, ==, "/");
}

static void test_http_upgrade(void)
{
    RemoteHttpRequest req;

    g_assert_cmpint(parse_str(UPGRADE_HEAD, &req), ==, REMOTE_HTTP_OK);
    g_assert_cmpstr(req.path, ==, "/ws");
    g_assert_true(req.upgrade);
    g_assert_cmpstr(req.ws_key, ==, "dGhlIHNhbXBsZSBub25jZQ==");
    g_assert_true(remote_origin_matches(req.origin, req.host));
}

static void test_http_upgrade_incomplete_headers(void)
{
    RemoteHttpRequest req;

    /* the version header is missing, so this is no upgrade the server accepts */
    g_assert_cmpint(parse_str("GET /ws HTTP/1.1\r\nUpgrade: websocket\r\nConnection: Upgrade\r\n"
                              "Sec-WebSocket-Key: dGhlIHNhbXBsZSBub25jZQ==\r\n\r\n", &req),
                    ==, REMOTE_HTTP_OK);
    g_assert_false(req.upgrade);
    /* a key that is not 16 bytes of base64 is refused too */
    g_assert_cmpint(parse_str("GET /ws HTTP/1.1\r\nUpgrade: websocket\r\nConnection: Upgrade\r\n"
                              "Sec-WebSocket-Version: 13\r\nSec-WebSocket-Key: short==\r\n\r\n", &req),
                    ==, REMOTE_HTTP_OK);
    g_assert_false(req.upgrade);
}

static void test_http_bad(void)
{
    RemoteHttpRequest req;
    static const char nul_head[] = "GET / HTTP/1.1\r\nHost: a\0b\r\n\r\n";

    g_assert_cmpint(parse_str("POST / HTTP/1.1\r\n\r\n", &req), ==, REMOTE_HTTP_BAD);
    g_assert_cmpint(parse_str("GET x HTTP/1.1\r\n\r\n", &req), ==, REMOTE_HTTP_BAD);
    g_assert_cmpint(parse_str("GET / HTTP/2.0\r\n\r\n", &req), ==, REMOTE_HTTP_BAD);
    g_assert_cmpint(parse_str("GET / HTTP/1.1 extra\r\n\r\n", &req), ==, REMOTE_HTTP_BAD);
    g_assert_cmpint(parse_str("GET / HTTP/1.1\r\nno colon here\r\n\r\n", &req), ==, REMOTE_HTTP_BAD);
    g_assert_cmpint(parse_str("GET / HTTP/1.1\r\n: empty name\r\n\r\n", &req), ==, REMOTE_HTTP_BAD);
    g_assert_cmpint(remote_http_parse(nul_head, sizeof(nul_head) - 1, &req), ==, REMOTE_HTTP_BAD);
}

static void test_http_incomplete_and_large(void)
{
    RemoteHttpRequest req;
    g_autofree char *big = g_malloc(REMOTE_HTTP_MAX + 10);

    g_assert_cmpint(parse_str("GET / HTTP/1.1\r\nHost: a\r\n", &req), ==, REMOTE_HTTP_INCOMPLETE);
    memset(big, 'a', REMOTE_HTTP_MAX + 10);
    g_assert_cmpint(remote_http_parse(big, REMOTE_HTTP_MAX - 1, &req), ==, REMOTE_HTTP_INCOMPLETE);
    g_assert_cmpint(remote_http_parse(big, REMOTE_HTTP_MAX + 10, &req), ==, REMOTE_HTTP_TOO_LARGE);
}

static void test_http_long_path(void)
{
    RemoteHttpRequest req;
    g_autoptr(GString) head = g_string_new("GET /");

    for (int i = 0; i < 100; i++) {
        g_string_append_c(head, 'p');
    }
    g_string_append(head, " HTTP/1.1\r\n\r\n");
    /* a path too long to keep reads as none, which the server answers with not found */
    g_assert_cmpint(parse_str(head->str, &req), ==, REMOTE_HTTP_OK);
    g_assert_cmpstr(req.path, ==, "");
}

static void test_accept_key(void)
{
    /* the worked example of rfc 6455 section 1.3 */
    g_autofree char *accept = remote_ws_accept_key("dGhlIHNhbXBsZSBub25jZQ==");

    g_assert_cmpstr(accept, ==, "s3pPLMBiTxaQ9kYGzzhZRbK+xOo=");
}

static void test_host_is_address(void)
{
    g_assert_true(remote_host_is_address("192.168.1.4:8064"));
    g_assert_true(remote_host_is_address("192.168.1.4"));
    g_assert_true(remote_host_is_address("[fe80::1]:8064"));
    g_assert_true(remote_host_is_address("[::1]"));
    g_assert_false(remote_host_is_address("evil.example:8064"));
    g_assert_false(remote_host_is_address("localhost:8064"));
    g_assert_false(remote_host_is_address("192.168.1.4:"));
    g_assert_false(remote_host_is_address("192.168.1.4:80a"));
    g_assert_false(remote_host_is_address("192.168.1.4:123456"));
    g_assert_false(remote_host_is_address("[fe80::1"));
    g_assert_false(remote_host_is_address("[fe80::1]x"));
    g_assert_false(remote_host_is_address(""));
}

static void test_origin(void)
{
    g_assert_true(remote_origin_matches("http://10.0.0.2:8064", "10.0.0.2:8064"));
    g_assert_true(remote_origin_matches("HTTP://Host:1", "host:1"));
    g_assert_false(remote_origin_matches("https://10.0.0.2:8064", "10.0.0.2:8064"));
    g_assert_false(remote_origin_matches("http://evil.example", "10.0.0.2:8064"));
    g_assert_false(remote_origin_matches("http://10.0.0.2:8064", "10.0.0.2:80"));
    g_assert_false(remote_origin_matches("", "10.0.0.2:8064"));
    g_assert_false(remote_origin_matches("null", "10.0.0.2:8064"));
}

static void test_frame_header_lengths(void)
{
    uint8_t h[REMOTE_WS_HEADER_MAX];

    g_assert_cmpuint(remote_ws_frame_header(h, REMOTE_WS_OP_BINARY, 125), ==, 2);
    g_assert_cmphex(h[0], ==, 0x82);
    g_assert_cmphex(h[1], ==, 125);
    g_assert_cmpuint(remote_ws_frame_header(h, REMOTE_WS_OP_BINARY, 126), ==, 4);
    g_assert_cmphex(h[1], ==, 126);
    g_assert_cmphex((h[2] << 8) | h[3], ==, 126);
    g_assert_cmpuint(remote_ws_frame_header(h, REMOTE_WS_OP_BINARY, 0x10000), ==, 10);
    g_assert_cmphex(h[1], ==, 127);
    g_assert_cmphex(h[7], ==, 1);
    g_assert_cmphex(h[8], ==, 0);
    g_assert_cmphex(h[9], ==, 0);
}

/* builds a masked client frame */
static size_t client_frame(uint8_t *out, uint8_t first, const uint8_t *payload, size_t len)
{
    static const uint8_t mask[4] = { 0x11, 0x22, 0x33, 0x44 };
    size_t n = 0;

    out[n++] = first;
    if (len < 126) {
        out[n++] = 0x80 | len;
    } else {
        out[n++] = 0x80 | 126;
        out[n++] = len >> 8;
        out[n++] = len;
    }
    memcpy(out + n, mask, 4);
    n += 4;
    for (size_t i = 0; i < len; i++) {
        out[n++] = payload[i] ^ mask[i & 3];
    }
    return n;
}

static void test_ws_parse_masked(void)
{
    uint8_t buf[512], payload[200];
    RemoteWsFrame f;
    size_t n;

    for (size_t i = 0; i < sizeof(payload); i++) {
        payload[i] = i;
    }
    n = client_frame(buf, 0x82, payload, 6);
    g_assert_cmpint(remote_ws_parse(buf, n, REMOTE_WS_CLIENT_MAX, &f), ==, REMOTE_WS_OK);
    g_assert_cmpuint(f.opcode, ==, REMOTE_WS_OP_BINARY);
    g_assert_cmpuint(f.header_len, ==, 6);
    g_assert_cmpuint(f.payload_len, ==, 6);
    remote_ws_unmask(buf + f.header_len, f.payload_len, f.mask);
    g_assert_cmpmem(buf + f.header_len, 6, payload, 6);

    /* the 16 bit length form */
    n = client_frame(buf, 0x81, payload, 200);
    g_assert_cmpint(remote_ws_parse(buf, n, REMOTE_WS_CLIENT_MAX, &f), ==, REMOTE_WS_OK);
    g_assert_cmpuint(f.header_len, ==, 8);
    g_assert_cmpuint(f.payload_len, ==, 200);
}

static void test_ws_parse_truncated(void)
{
    uint8_t buf[512], payload[200] = { 0 };
    RemoteWsFrame f;
    size_t n = client_frame(buf, 0x82, payload, 200);

    /* every prefix shorter than the header asks for more instead of reading past it */
    for (size_t len = 0; len < 8; len++) {
        g_assert_cmpint(remote_ws_parse(buf, len, REMOTE_WS_CLIENT_MAX, &f), ==, REMOTE_WS_NEED_MORE);
    }
    g_assert_cmpint(remote_ws_parse(buf, n, REMOTE_WS_CLIENT_MAX, &f), ==, REMOTE_WS_OK);
}

static void test_ws_parse_bad(void)
{
    uint8_t buf[512], payload[200] = { 0 };
    RemoteWsFrame f;
    size_t n;

    /* unmasked */
    buf[0] = 0x82;
    buf[1] = 1;
    g_assert_cmpint(remote_ws_parse(buf, 3, REMOTE_WS_CLIENT_MAX, &f), ==, REMOTE_WS_BAD);
    /* not final, so fragmented */
    n = client_frame(buf, 0x02, payload, 1);
    g_assert_cmpint(remote_ws_parse(buf, n, REMOTE_WS_CLIENT_MAX, &f), ==, REMOTE_WS_BAD);
    /* continuation */
    n = client_frame(buf, 0x80, payload, 1);
    g_assert_cmpint(remote_ws_parse(buf, n, REMOTE_WS_CLIENT_MAX, &f), ==, REMOTE_WS_BAD);
    /* reserved bit */
    n = client_frame(buf, 0xc2, payload, 1);
    g_assert_cmpint(remote_ws_parse(buf, n, REMOTE_WS_CLIENT_MAX, &f), ==, REMOTE_WS_BAD);
    /* unknown opcode */
    n = client_frame(buf, 0x83, payload, 1);
    g_assert_cmpint(remote_ws_parse(buf, n, REMOTE_WS_CLIENT_MAX, &f), ==, REMOTE_WS_BAD);
    /* larger than the limit */
    n = client_frame(buf, 0x82, payload, 200);
    g_assert_cmpint(remote_ws_parse(buf, n, 100, &f), ==, REMOTE_WS_BAD);
    /* a control frame over 125 bytes */
    n = client_frame(buf, 0x89, payload, 126);
    g_assert_cmpint(remote_ws_parse(buf, n, REMOTE_WS_CLIENT_MAX, &f), ==, REMOTE_WS_BAD);
    /* a 64 bit length far past the limit is refused before any payload arrives */
    buf[0] = 0x82;
    buf[1] = 0xff;
    memset(buf + 2, 0xff, 8);
    g_assert_cmpint(remote_ws_parse(buf, 10, REMOTE_WS_CLIENT_MAX, &f), ==, REMOTE_WS_BAD);
}

static void test_messages(void)
{
    RemoteMsg m;
    const uint8_t touch[] = { REMOTE_MSG_TOUCH, REMOTE_TOUCH_MOVE, 0x7f, 0x02, 0xbf, 0x03 };
    const uint8_t touch_out[] = { REMOTE_MSG_TOUCH, REMOTE_TOUCH_DOWN, 0x80, 0x02, 0x00, 0x00 };
    const uint8_t touch_phase[] = { REMOTE_MSG_TOUCH, 3, 0, 0, 0, 0 };
    const uint8_t button[] = { REMOTE_MSG_BUTTON, 4, 1 };
    const uint8_t button_bad[] = { REMOTE_MSG_BUTTON, 5, 1 };
    const uint8_t button_down_bad[] = { REMOTE_MSG_BUTTON, 0, 2 };
    const uint8_t rotate[] = { REMOTE_MSG_ROTATE, 3 };
    const uint8_t rotate_bad[] = { REMOTE_MSG_ROTATE, 4 };
    const uint8_t ack[] = { REMOTE_MSG_ACK };
    const uint8_t ack_long[] = { REMOTE_MSG_ACK, 0 };
    const uint8_t unknown[] = { 9 };

    g_assert_true(remote_msg_parse(touch, sizeof(touch), 640, 960, &m));
    g_assert_cmpint(m.type, ==, REMOTE_MSG_TOUCH);
    g_assert_cmpuint(m.arg, ==, REMOTE_TOUCH_MOVE);
    g_assert_cmpuint(m.x, ==, 639);
    g_assert_cmpuint(m.y, ==, 959);
    g_assert_false(remote_msg_parse(touch_out, sizeof(touch_out), 640, 960, &m));
    g_assert_false(remote_msg_parse(touch_phase, sizeof(touch_phase), 640, 960, &m));
    g_assert_false(remote_msg_parse(touch, sizeof(touch) - 1, 640, 960, &m));

    g_assert_true(remote_msg_parse(button, sizeof(button), 640, 960, &m));
    g_assert_cmpuint(m.arg, ==, 4);
    g_assert_true(m.down);
    g_assert_false(remote_msg_parse(button_bad, sizeof(button_bad), 640, 960, &m));
    g_assert_false(remote_msg_parse(button_down_bad, sizeof(button_down_bad), 640, 960, &m));

    g_assert_true(remote_msg_parse(rotate, sizeof(rotate), 640, 960, &m));
    g_assert_cmpuint(m.arg, ==, 270);
    g_assert_false(remote_msg_parse(rotate_bad, sizeof(rotate_bad), 640, 960, &m));

    g_assert_true(remote_msg_parse(ack, sizeof(ack), 640, 960, &m));
    g_assert_false(remote_msg_parse(ack_long, sizeof(ack_long), 640, 960, &m));
    g_assert_false(remote_msg_parse(unknown, sizeof(unknown), 640, 960, &m));
    g_assert_false(remote_msg_parse(unknown, 0, 640, 960, &m));
}

static void test_frame_header(void)
{
    uint8_t h[REMOTE_OUT_FRAME_HEADER];

    remote_frame_header(h, 270, 640, 960);
    g_assert_cmphex(h[0], ==, REMOTE_OUT_FRAME);
    g_assert_cmphex(h[1], ==, 3);
    g_assert_cmphex(h[2] | (h[3] << 8), ==, 640);
    g_assert_cmphex(h[4] | (h[5] << 8), ==, 960);
}

static void test_token(void)
{
    const uint8_t a[] = "abcdefghijklmnop";
    const uint8_t b[] = "abcdefghijklmnoq";

    g_assert_true(remote_token_equal(a, 16, a, 16));
    g_assert_false(remote_token_equal(a, 16, b, 16));
    g_assert_false(remote_token_equal(a, 16, a, 15));
    g_assert_false(remote_token_equal(a, 0, a, 16));
}

static bool v4_allowed(const char *addr)
{
    struct sockaddr_in in = { .sin_family = AF_INET };

    g_assert_cmpint(inet_pton(AF_INET, addr, &in.sin_addr), ==, 1);
    return remote_addr_allowed((struct sockaddr *)&in, sizeof(in));
}

static bool v6_allowed(const char *addr)
{
    struct sockaddr_in6 in6 = { .sin6_family = AF_INET6 };

    g_assert_cmpint(inet_pton(AF_INET6, addr, &in6.sin6_addr), ==, 1);
    return remote_addr_allowed((struct sockaddr *)&in6, sizeof(in6));
}

static void test_addresses(void)
{
    g_assert_true(v4_allowed("192.168.1.30"));
    g_assert_true(v4_allowed("10.20.30.40"));
    g_assert_true(v4_allowed("172.16.0.1"));
    g_assert_true(v4_allowed("172.31.255.255"));
    g_assert_true(v4_allowed("169.254.3.4"));
    g_assert_true(v4_allowed("127.0.0.1"));
    g_assert_false(v4_allowed("172.32.0.1"));
    g_assert_false(v4_allowed("172.15.255.255"));
    g_assert_false(v4_allowed("8.8.8.8"));
    g_assert_false(v4_allowed("100.64.0.1"));
    g_assert_false(v4_allowed("192.169.0.1"));

    g_assert_true(v6_allowed("::1"));
    g_assert_true(v6_allowed("fe80::1"));
    g_assert_true(v6_allowed("fd12:3456::1"));
    g_assert_true(v6_allowed("::ffff:192.168.0.5"));
    g_assert_false(v6_allowed("::ffff:8.8.8.8"));
    g_assert_false(v6_allowed("2001:db8::1"));
    g_assert_false(v6_allowed("fec0::1"));
}

int main(int argc, char **argv)
{
    g_test_init(&argc, &argv, NULL);
    g_test_add_func("/fourscore-remote/http/page", test_http_page);
    g_test_add_func("/fourscore-remote/http/upgrade", test_http_upgrade);
    g_test_add_func("/fourscore-remote/http/upgrade-incomplete", test_http_upgrade_incomplete_headers);
    g_test_add_func("/fourscore-remote/http/bad", test_http_bad);
    g_test_add_func("/fourscore-remote/http/incomplete-large", test_http_incomplete_and_large);
    g_test_add_func("/fourscore-remote/http/long-path", test_http_long_path);
    g_test_add_func("/fourscore-remote/ws/accept-key", test_accept_key);
    g_test_add_func("/fourscore-remote/ws/origin", test_origin);
    g_test_add_func("/fourscore-remote/http/host-is-address", test_host_is_address);
    g_test_add_func("/fourscore-remote/ws/header-lengths", test_frame_header_lengths);
    g_test_add_func("/fourscore-remote/ws/parse-masked", test_ws_parse_masked);
    g_test_add_func("/fourscore-remote/ws/parse-truncated", test_ws_parse_truncated);
    g_test_add_func("/fourscore-remote/ws/parse-bad", test_ws_parse_bad);
    g_test_add_func("/fourscore-remote/messages", test_messages);
    g_test_add_func("/fourscore-remote/frame-header", test_frame_header);
    g_test_add_func("/fourscore-remote/token", test_token);
    g_test_add_func("/fourscore-remote/addresses", test_addresses);
    return g_test_run();
}
