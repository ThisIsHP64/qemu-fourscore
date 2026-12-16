/*
 * fourscore web remote: the wire formats, kept free of device state so they can be unit tested
 *
 * a phone's browser loads a page over plain http, opens a websocket back to the same host and
 * port, and sends the access code as its first text message. from then on:
 *   - the page sends small binary messages: touches, buttons, rotation requests and frame acks
 *   - the server sends one binary message per picture: a 6 byte header and a jpeg
 *
 * all multi byte fields are little endian.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#ifndef HW_ARM_S5L8930_REMOTE_PROTO_H
#define HW_ARM_S5L8930_REMOTE_PROTO_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <sys/socket.h>

/* a request head beyond this is no browser of ours, so it is refused rather than buffered */
#define REMOTE_HTTP_MAX 8192
/* page messages are a few bytes; the access code is the longest at well under this */
#define REMOTE_WS_CLIENT_MAX 256
/* longest websocket frame header the server writes: 2 bytes plus a 64 bit length */
#define REMOTE_WS_HEADER_MAX 10
#define REMOTE_TOKEN_MIN 16
#define REMOTE_TOKEN_MAX 128

#define REMOTE_WS_OP_TEXT 0x1
#define REMOTE_WS_OP_BINARY 0x2
#define REMOTE_WS_OP_CLOSE 0x8
#define REMOTE_WS_OP_PING 0x9
#define REMOTE_WS_OP_PONG 0xa

typedef enum RemoteHttpStatus {
    REMOTE_HTTP_INCOMPLETE,
    REMOTE_HTTP_OK,
    REMOTE_HTTP_BAD,
    REMOTE_HTTP_TOO_LARGE,
} RemoteHttpStatus;

typedef struct RemoteHttpRequest {
    /* the path without any query; empty when the request named none we keep */
    char path[64];
    /* every header a websocket upgrade needs was present and right */
    bool upgrade;
    char ws_key[64];
    char origin[256];
    char host[256];
    /* bytes of the head including its blank line */
    size_t head_len;
} RemoteHttpRequest;

typedef enum RemoteWsStatus {
    REMOTE_WS_NEED_MORE,
    REMOTE_WS_OK,
    REMOTE_WS_BAD,
} RemoteWsStatus;

typedef struct RemoteWsFrame {
    uint8_t opcode;
    size_t header_len;
    size_t payload_len;
    uint8_t mask[4];
} RemoteWsFrame;

/* page to server message kinds, the first byte of each binary message */
typedef enum RemoteMsgType {
    REMOTE_MSG_TOUCH = 1,
    REMOTE_MSG_BUTTON = 2,
    REMOTE_MSG_ROTATE = 3,
    REMOTE_MSG_ACK = 4,
} RemoteMsgType;

typedef enum RemoteTouchPhase {
    REMOTE_TOUCH_UP = 0,
    REMOTE_TOUCH_DOWN = 1,
    REMOTE_TOUCH_MOVE = 2,
} RemoteTouchPhase;

/* server to page message kinds */
#define REMOTE_OUT_FRAME 1
#define REMOTE_OUT_READY 2
#define REMOTE_OUT_FRAME_HEADER 6

typedef struct RemoteMsg {
    RemoteMsgType type;
    /* touch: phase; button: button number; rotate: degrees */
    unsigned arg;
    /* button: pressed */
    bool down;
    /* touch: upright panel pixels */
    unsigned x, y;
} RemoteMsg;

/*
 * parses one request head from the start of buf. only GET is served, the head must end within
 * REMOTE_HTTP_MAX bytes, and anything malformed is BAD rather than guessed at
 */
RemoteHttpStatus remote_http_parse(const char *buf, size_t len, RemoteHttpRequest *req);

/* the Sec-WebSocket-Accept value for a client key (rfc 6455 section 4.2.2); free with g_free */
char *remote_ws_accept_key(const char *client_key);

/*
 * whether a Host header names this server by address ("192.168.1.4:8064", "[fe80::1]:8064"). a
 * name is refused, as a site could point its own name at this computer (dns rebinding) and then
 * pass the origin check with matching Origin and Host headers
 */
bool remote_host_is_address(const char *host);

/* whether the page that opened the socket came from this server and not some other site */
bool remote_origin_matches(const char *origin, const char *host);

/* writes an unfragmented, unmasked server frame header; returns its length */
size_t remote_ws_frame_header(uint8_t *out, uint8_t opcode, uint64_t payload_len);

/*
 * parses the header of one client frame. client frames must be masked and unfragmented, and
 * none may carry more than max_payload bytes; anything else is BAD and ends the connection
 */
RemoteWsStatus remote_ws_parse(const uint8_t *buf, size_t len, size_t max_payload, RemoteWsFrame *f);

/* undoes the client mask in place */
void remote_ws_unmask(uint8_t *payload, size_t len, const uint8_t mask[4]);

/* validates one binary page message against the panel size; false for anything malformed */
bool remote_msg_parse(const uint8_t *p, size_t len, unsigned panel_w, unsigned panel_h, RemoteMsg *m);

/* fills the header of a picture message; rotation in degrees */
void remote_frame_header(uint8_t out[REMOTE_OUT_FRAME_HEADER], unsigned rotation, unsigned w, unsigned h);

/* constant time comparison, so the time a wrong guess takes says nothing about the code */
bool remote_token_equal(const uint8_t *a, size_t alen, const uint8_t *b, size_t blen);

/* only home network peers may connect: private, link local and loopback addresses */
bool remote_addr_allowed(const struct sockaddr *sa, socklen_t len);

#endif
