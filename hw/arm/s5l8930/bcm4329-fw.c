/*
 * fourscore bcm4329 wi-fi chip, emulated dongle firmware
 *
 * the host driver (AppleBCMWLANCore, ios 5.1.1) talks to the firmware through
 * bcdc ioctls on sdpcm channel 0, receives firmware events on channel 1 and
 * exchanges ethernet frames on channel 2. this file plays the firmware: one
 * open access point is visible whenever a qemu netdev backs the chip, the
 * host can scan for it (iscan / iscanresults), join it (WLC_SET_SSID) and then
 * pass traffic, which is bridged to the netdev (normally slirp user mode
 * networking). layouts follow the broadcom dhd 4.218 wire formats the driver
 * was built against; the checks the driver makes are noted where they matter.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/bswap.h"
#include "qemu/cutils.h"
#include "qemu/main-loop.h"
#include "hw/arm/s5l8930/bcm4329.h"
#include "bcm4329-fw.h"

/* bcdc control header: cmd, len, flags (request id in 31:16), status */
#define BCDC_HDR        16
#define BCDC_FLAG_ERROR 0x01
#define BCDC_FLAG_SET   0x02
#define BCDC_MAX_LEN    8192

/* bdc data header: flags (protocol version in 7:4), priority, flags2 (interface), data offset in words */
#define BDC_HDR         4
#define BDC_PROTO_VER   2

/* ioctls */
#define WLC_GET_MAGIC     0
#define WLC_GET_VERSION   1
#define WLC_UP            2
#define WLC_DOWN          3
#define WLC_GET_RATE      12
#define WLC_GET_INFRA     19
#define WLC_SET_INFRA     20
#define WLC_GET_AUTH      21
#define WLC_SET_AUTH      22
#define WLC_GET_BSSID     23
#define WLC_GET_SSID      25
#define WLC_SET_SSID      26
#define WLC_GET_CHANNEL   29
#define WLC_SCAN          50
#define WLC_SCAN_RESULTS  51
#define WLC_DISASSOC      52
#define WLC_GET_PM        85
#define WLC_SET_PM        86
#define WLC_GET_RSSI      127
#define WLC_GET_WSEC      133
#define WLC_SET_WSEC      134
#define WLC_GET_BSS_INFO  136
#define WLC_GET_BANDLIST  140
#define WLC_GET_WPA_AUTH  164
#define WLC_SET_WPA_AUTH  165
#define WLC_GET_VAR       262
#define WLC_SET_VAR       263

#define WLC_IOCTL_MAGIC 0x14e46c77u
#define WLC_IOCTL_VER   1
#define WLC_BAND_2G     2

/* firmware events and their status codes */
#define WLC_E_SET_SSID       0
#define WLC_E_AUTH           3
#define WLC_E_ASSOC          7
#define WLC_E_DISASSOC       11
#define WLC_E_LINK           16
#define WLC_E_SCAN_COMPLETE  26
#define WLC_E_STATUS_SUCCESS     0
#define WLC_E_STATUS_NO_NETWORKS 3
#define WLC_EVENT_MSG_LINK   0x01
#define WLC_E_LINK_BCN_LOSS  1
#define WLC_E_LINK_DISASSOC  2

/* event frame: ethernet header, bcmeth header, then the 48 byte wl_event_msg (all big endian) */
#define ETH_HDR          14
#define ETH_P_BRCM       0x886c
#define BCMETH_HDR       10
#define BCMILCP_SUBTYPE_VENDOR_LONG 0x8001
#define BCMILCP_BCM_SUBTYPE_EVENT   1
#define WL_EVENT_MSG_LEN 48
#define WL_EVENT_MSG_VER 1

/* wl_bss_info version 109: 128 fixed bytes, the driver wants ie_offset > 123 */
#define WL_BSS_INFO_VER   109
#define WL_BSS_INFO_FIXED 128
#define WL_BSS_MAX        (WL_BSS_INFO_FIXED + 96)
/* wl_scan_results: buflen, version, count, then bss infos */
#define WL_SCAN_RESULTS_HDR 12
#define WL_SCAN_RESULTS_SUCCESS 0

/* chanspec for a 20 mhz 2.4 ghz channel with no sideband */
#define CHANSPEC_2G_20(ch) (0x2b00 | (ch))
#define NUM_2G_CHANNELS    11

#define AP_BSSID_INIT    { 0x02, 0x46, 0x53, 0x43, 0x00, 0xfe }
#define AP_RSSI          (-45)
#define AP_NOISE         (-92)
#define AP_BEACON_TU     100
/* ess, short preamble, short slot time: an open 802.11g access point */
#define AP_CAPABILITY    0x0421
/* 54 mbit/s in 500 kbit/s units */
#define AP_RATE          108
/* channels 1 to 11 are legal in every 2.4 ghz regulatory domain, at the fcc's 30 dbm cap */
#define AP_COUNTRY_CHANNELS  11
#define AP_COUNTRY_MAX_DBM   30

/* a scan and a join each take a little virtual time, as on air */
#define SCAN_TIME_MS     150
#define JOIN_TIME_MS     50
/* frames waiting for the host beyond this make the backend hold its packets */
#define RX_QUEUE_LIMIT   64
/* the largest ethernet frame passed up (1514 plus a vlan tag, with margin); sdpcm lengths are 16 bit */
#define RX_FRAME_MAX     2048

/* the 802.11b/g rate set of the access point, basic rates flagged with bit 7 */
static const uint8_t ap_rates[] = {
    0x82, 0x84, 0x8b, 0x96, 0x0c, 0x12, 0x18, 0x24, 0x30, 0x48, 0x60, 0x6c,
};
static const uint8_t ap_bssid[6] = AP_BSSID_INIT;
static const uint8_t brcm_oui[3] = { 0x00, 0x10, 0x18 };

static bool fw_has_backend(BCM4329State *s)
{
    return s->nic && qemu_get_queue(s->nic)->peer;
}

/* the access point is on the air only while there is a network to bridge it to */
static bool fw_ap_visible(BCM4329State *s)
{
    return fw_has_backend(s) && !qemu_get_queue(s->nic)->link_down;
}

static size_t fw_ap_ssid_len(BCM4329State *s)
{
    return MIN(strlen(s->ap_ssid), BCM4329_SSID_MAX);
}

/* events */

static bool fw_event_enabled(BCM4329State *s, uint32_t type)
{
    if (!s->event_mask_set) {
        return true;
    }
    if (type / 8 >= BCM4329_EVENT_MASK_LEN) {
        return false;
    }
    return s->event_mask[type / 8] & (1u << (type % 8));
}

static void fw_send_event(BCM4329State *s, uint32_t type, uint32_t status, uint32_t reason,
                          uint16_t flags, const uint8_t *addr)
{
    uint8_t f[BDC_HDR + ETH_HDR + BCMETH_HDR + WL_EVENT_MSG_LEN] = { 0 };
    uint8_t *p = f;

    if (!fw_event_enabled(s, type)) {
        BCM_DPRINTF(s, "event %u masked\n", type);
        return;
    }
    BCM_DPRINTF(s, "event %u status %u reason %u flags 0x%x\n", type, status, reason, flags);
    p[0] = BDC_PROTO_VER << 4;
    p += BDC_HDR;
    memcpy(p, s->mac.a, 6);
    memcpy(p + 6, s->mac.a, 6);
    stw_be_p(p + 12, ETH_P_BRCM);
    p += ETH_HDR;
    stw_be_p(p, BCMILCP_SUBTYPE_VENDOR_LONG);
    /* the length counts what follows the length field itself */
    stw_be_p(p + 2, BCMETH_HDR - 4 + WL_EVENT_MSG_LEN);
    memcpy(p + 5, brcm_oui, sizeof(brcm_oui));
    stw_be_p(p + 8, BCMILCP_BCM_SUBTYPE_EVENT);
    p += BCMETH_HDR;
    stw_be_p(p, WL_EVENT_MSG_VER);
    stw_be_p(p + 2, flags);
    stl_be_p(p + 4, type);
    stl_be_p(p + 8, status);
    stl_be_p(p + 12, reason);
    /* auth type 0 (open system) at +16, no event data at +20 */
    if (addr) {
        memcpy(p + 24, addr, 6);
    }
    bcm4329_queue_frame(s, SDPCM_CHAN_EVT, f, sizeof(f));
}

/* bss description */

static size_t fw_put_ie(uint8_t *p, uint8_t id, const uint8_t *body, uint8_t len)
{
    p[0] = id;
    p[1] = len;
    memcpy(p + 2, body, len);
    return 2 + len;
}

/* writes the access point's wl_bss_info (little endian) to out, which holds WL_BSS_MAX bytes */
static size_t fw_build_bss_info(BCM4329State *s, uint8_t *out)
{
    size_t ssid_len = fw_ap_ssid_len(s);
    uint8_t *ie = out + WL_BSS_INFO_FIXED;
    size_t ie_len = 0;
    uint8_t ch = s->ap_channel;
    uint8_t erp = 0;

    memset(out, 0, WL_BSS_MAX);
    stl_le_p(out, WL_BSS_INFO_VER);
    memcpy(out + 8, ap_bssid, 6);
    stw_le_p(out + 14, AP_BEACON_TU);
    stw_le_p(out + 16, AP_CAPABILITY);
    out[18] = ssid_len;
    memcpy(out + 19, s->ap_ssid, ssid_len);
    stl_le_p(out + 52, sizeof(ap_rates));
    memcpy(out + 56, ap_rates, sizeof(ap_rates));
    stw_le_p(out + 72, CHANSPEC_2G_20(ch));
    out[76] = 1;
    stw_le_p(out + 78, (uint16_t)AP_RSSI);
    out[80] = (uint8_t)AP_NOISE;
    out[88] = ch;

    ie_len += fw_put_ie(ie + ie_len, 0, (const uint8_t *)s->ap_ssid, ssid_len);
    ie_len += fw_put_ie(ie + ie_len, 1, ap_rates, 8);
    ie_len += fw_put_ie(ie + ie_len, 3, &ch, 1);
    /*
     * 802.11d country: setup assistant suggests the country the nearby access
     * points advertise when there is no sim to ask, as a real phone does at home
     */
    {
        uint8_t country[6] = {
            s->ap_country[0], s->ap_country[1], ' ', 1,
            MAX(AP_COUNTRY_CHANNELS, ch), AP_COUNTRY_MAX_DBM,
        };
        ie_len += fw_put_ie(ie + ie_len, 7, country, sizeof(country));
    }
    ie_len += fw_put_ie(ie + ie_len, 42, &erp, 1);
    ie_len += fw_put_ie(ie + ie_len, 50, ap_rates + 8, sizeof(ap_rates) - 8);

    stw_le_p(out + 116, WL_BSS_INFO_FIXED);
    stl_le_p(out + 120, ie_len);
    stw_le_p(out + 124, AP_RSSI - AP_NOISE);
    stl_le_p(out + 4, WL_BSS_INFO_FIXED + ie_len);
    return WL_BSS_INFO_FIXED + ie_len;
}

/*
 * writes a wl_scan_results (buflen, version, count, bss infos) into out of cap
 * bytes; the driver rejects buflen beyond what the reply carries, so a reply too
 * small for the bss reports none
 */
static uint32_t fw_build_scan_results(BCM4329State *s, uint8_t *out, uint32_t cap)
{
    uint8_t bss[WL_BSS_MAX];
    size_t bss_len = 0;
    uint32_t count = 0;

    if (cap < WL_SCAN_RESULTS_HDR) {
        return 0;
    }
    if (fw_ap_visible(s) && s->scan_state == BCM4329_SCAN_DONE) {
        bss_len = fw_build_bss_info(s, bss);
        if (WL_SCAN_RESULTS_HDR + bss_len <= cap) {
            memcpy(out + WL_SCAN_RESULTS_HDR, bss, bss_len);
            count = 1;
        } else {
            bss_len = 0;
        }
    }
    stl_le_p(out, WL_SCAN_RESULTS_HDR + bss_len);
    stl_le_p(out + 4, WL_BSS_INFO_VER);
    stl_le_p(out + 8, count);
    return WL_SCAN_RESULTS_HDR + bss_len;
}

/* scan */

static void fw_start_scan(BCM4329State *s)
{
    s->scan_state = BCM4329_SCAN_RUNNING;
    timer_mod(s->scan_timer, qemu_clock_get_ms(QEMU_CLOCK_VIRTUAL) + SCAN_TIME_MS);
}

static void fw_scan_done(void *opaque)
{
    BCM4329State *s = opaque;

    s->scan_state = BCM4329_SCAN_DONE;
    fw_send_event(s, WLC_E_SCAN_COMPLETE, WLC_E_STATUS_SUCCESS, 0, 0, NULL);
}

/* join */

static void fw_link_down(BCM4329State *s, uint32_t reason)
{
    bool was_up = s->link_state == BCM4329_LINK_UP;

    timer_del(s->join_timer);
    s->link_state = BCM4329_LINK_DOWN;
    if (was_up) {
        fw_send_event(s, WLC_E_LINK, WLC_E_STATUS_SUCCESS, reason, 0, ap_bssid);
    }
}

static void fw_start_join(BCM4329State *s, const uint8_t *ssid, uint32_t len)
{
    len = MIN(len, BCM4329_SSID_MAX);
    if (!len) {
        /* an empty ssid is the host's way of leaving the network */
        fw_link_down(s, WLC_E_LINK_DISASSOC);
        return;
    }
    memcpy(s->join_ssid, ssid, len);
    s->join_ssid_len = len;
    s->link_state = BCM4329_LINK_JOINING;
    timer_mod(s->join_timer, qemu_clock_get_ms(QEMU_CLOCK_VIRTUAL) + JOIN_TIME_MS);
}

static void fw_join_done(void *opaque)
{
    BCM4329State *s = opaque;
    bool match = fw_ap_visible(s) && s->join_ssid_len == fw_ap_ssid_len(s) &&
                 !memcmp(s->join_ssid, s->ap_ssid, s->join_ssid_len);

    if (s->link_state != BCM4329_LINK_JOINING) {
        return;
    }
    if (!match) {
        s->link_state = BCM4329_LINK_DOWN;
        fw_send_event(s, WLC_E_SET_SSID, WLC_E_STATUS_NO_NETWORKS, 0, 0, NULL);
        return;
    }
    /* the order an open system association reports in: auth, assoc, link up, then the join result */
    s->link_state = BCM4329_LINK_UP;
    fw_send_event(s, WLC_E_AUTH, WLC_E_STATUS_SUCCESS, 0, 0, ap_bssid);
    fw_send_event(s, WLC_E_ASSOC, WLC_E_STATUS_SUCCESS, 0, 0, ap_bssid);
    fw_send_event(s, WLC_E_LINK, WLC_E_STATUS_SUCCESS, 0, WLC_EVENT_MSG_LINK, ap_bssid);
    fw_send_event(s, WLC_E_SET_SSID, WLC_E_STATUS_SUCCESS, 0, 0, ap_bssid);
    qemu_bh_schedule(s->rx_flush_bh);
}

/* ioctls */

static bool fw_linked(BCM4329State *s)
{
    return s->link_state == BCM4329_LINK_UP;
}

static void fw_put_u32(uint8_t *data, uint32_t olen, uint32_t v)
{
    if (olen >= 4) {
        stl_le_p(data, v);
    }
}

static void fw_get_ssid(BCM4329State *s, uint8_t *data, uint32_t olen)
{
    uint8_t ssid[4 + BCM4329_SSID_MAX] = { 0 };

    if (fw_linked(s)) {
        stl_le_p(ssid, s->join_ssid_len);
        memcpy(ssid + 4, s->join_ssid, s->join_ssid_len);
    }
    memcpy(data, ssid, MIN(olen, sizeof(ssid)));
}

static void fw_get_bss_info(BCM4329State *s, uint8_t *data, uint32_t olen)
{
    uint8_t bss[WL_BSS_MAX];
    size_t len;

    /* a leading length word, then the bss info of the current association */
    if (!fw_linked(s) || olen < 4) {
        return;
    }
    len = fw_build_bss_info(s, bss);
    stl_le_p(data, olen);
    memcpy(data + 4, bss, MIN(len, olen - 4));
}

static void fw_get_channel(BCM4329State *s, uint8_t *data, uint32_t olen)
{
    uint32_t ch = fw_linked(s) ? s->ap_channel : 0;

    /* channel_info: hardware, target and scan channel */
    if (olen >= 12) {
        stl_le_p(data, ch);
        stl_le_p(data + 4, ch);
        stl_le_p(data + 8, 0);
    }
}

/* an iovar get: the request carries the name (and its parameters), the reply overwrites them */
static int32_t fw_iovar_get(BCM4329State *s, const char *name, uint8_t *out, uint32_t len)
{
    memset(out, 0, len);
    if (!strcmp(name, "cur_etheraddr")) {
        memcpy(out, s->mac.a, MIN(len, 6));
    } else if (!strcmp(name, "ver")) {
        pstrcpy((char *)out, len, BCM4329_FW_VERSION);
    } else if (!strcmp(name, "event_msgs")) {
        memcpy(out, s->event_mask, MIN(len, sizeof(s->event_mask)));
    } else if (!strcmp(name, "chanspec")) {
        fw_put_u32(out, len, CHANSPEC_2G_20(s->ap_channel));
    } else if (!strcmp(name, "chanspecs")) {
        /* a counted list of every 2.4 ghz channel the firmware supports */
        if (len >= 4 + 4 * NUM_2G_CHANNELS) {
            stl_le_p(out, NUM_2G_CHANNELS);
            for (int ch = 1; ch <= NUM_2G_CHANNELS; ch++) {
                stl_le_p(out + 4 * ch, CHANSPEC_2G_20(ch));
            }
        }
    } else if (!strcmp(name, "iscanresults")) {
        /* status word, then the scan results; a complete scan never reports partial */
        if (len >= 4) {
            stl_le_p(out, WL_SCAN_RESULTS_SUCCESS);
            fw_build_scan_results(s, out + 4, len - 4);
        }
    } else {
        qemu_log_mask(LOG_UNIMP, "bcm4329: iovar get '%s' answered with zeros\n", name);
    }
    return 0;
}

static void fw_iovar_set(BCM4329State *s, const char *name, const uint8_t *val, size_t len)
{
    if (!strcmp(name, "event_msgs")) {
        memcpy(s->event_mask, val, MIN(len, sizeof(s->event_mask)));
        s->event_mask_set = true;
    } else if (!strcmp(name, "iscan")) {
        fw_start_scan(s);
    } else if (!strcmp(name, "join")) {
        /* wl_extjoin_params starts with the wlc_ssid (length word, 32 bytes) */
        if (len >= 4) {
            fw_start_join(s, val + 4, MIN(ldl_le_p(val), len - 4));
        }
    }
}

/* an ioctl set: returns the bcme status */
static int32_t fw_ioctl_set(BCM4329State *s, uint32_t cmd, const uint8_t *in, size_t inlen)
{
    uint32_t v = inlen >= 4 ? ldl_le_p(in) : 0;

    switch (cmd) {
    case WLC_DOWN:
        fw_link_down(s, WLC_E_LINK_DISASSOC);
        s->scan_state = BCM4329_SCAN_IDLE;
        timer_del(s->scan_timer);
        break;
    case WLC_SET_INFRA:
        s->infra = v;
        break;
    case WLC_SET_AUTH:
        s->auth = v;
        break;
    case WLC_SET_WSEC:
        s->wsec = v;
        break;
    case WLC_SET_WPA_AUTH:
        s->wpa_auth = v;
        break;
    case WLC_SET_PM:
        s->pm = v;
        break;
    case WLC_SET_SSID:
        if (inlen >= 4) {
            fw_start_join(s, in + 4, MIN(v, inlen - 4));
        }
        break;
    case WLC_DISASSOC:
        if (fw_linked(s)) {
            fw_send_event(s, WLC_E_DISASSOC, WLC_E_STATUS_SUCCESS, 0, 0, ap_bssid);
        }
        fw_link_down(s, WLC_E_LINK_DISASSOC);
        break;
    case WLC_SCAN:
        fw_start_scan(s);
        break;
    default:
        break;
    }
    return 0;
}

/* an ioctl get: data holds the request's input on entry and the reply on return */
static int32_t fw_ioctl_get(BCM4329State *s, uint32_t cmd, uint8_t *data, uint32_t olen)
{
    switch (cmd) {
    case WLC_GET_MAGIC:
        fw_put_u32(data, olen, WLC_IOCTL_MAGIC);
        return 0;
    case WLC_GET_VERSION:
        fw_put_u32(data, olen, WLC_IOCTL_VER);
        return 0;
    default:
        break;
    }
    memset(data, 0, olen);
    switch (cmd) {
    case WLC_GET_RATE:
        fw_put_u32(data, olen, fw_linked(s) ? AP_RATE : 0);
        break;
    case WLC_GET_INFRA:
        fw_put_u32(data, olen, s->infra);
        break;
    case WLC_GET_AUTH:
        fw_put_u32(data, olen, s->auth);
        break;
    case WLC_GET_WSEC:
        fw_put_u32(data, olen, s->wsec);
        break;
    case WLC_GET_WPA_AUTH:
        fw_put_u32(data, olen, s->wpa_auth);
        break;
    case WLC_GET_PM:
        fw_put_u32(data, olen, s->pm);
        break;
    case WLC_GET_BSSID:
        if (fw_linked(s)) {
            memcpy(data, ap_bssid, MIN(olen, sizeof(ap_bssid)));
        }
        break;
    case WLC_GET_SSID:
        fw_get_ssid(s, data, olen);
        break;
    case WLC_GET_CHANNEL:
        fw_get_channel(s, data, olen);
        break;
    case WLC_GET_RSSI:
        fw_put_u32(data, olen, fw_linked(s) ? (uint32_t)AP_RSSI : 0);
        break;
    case WLC_GET_BSS_INFO:
        fw_get_bss_info(s, data, olen);
        break;
    case WLC_GET_BANDLIST:
        /* a count, then the bands */
        if (olen >= 8) {
            stl_le_p(data, 1);
            stl_le_p(data + 4, WLC_BAND_2G);
        }
        break;
    case WLC_SCAN_RESULTS:
        fw_build_scan_results(s, data, olen);
        break;
    default:
        break;
    }
    return 0;
}

void bcm4329_fw_ioctl(BCM4329State *s, const uint8_t *msg, size_t len)
{
    uint32_t cmd, olen, flags;
    g_autofree uint8_t *resp = NULL;
    const uint8_t *in = msg + BCDC_HDR;
    size_t inlen;
    uint8_t *data;
    int32_t status;

    if (len < BCDC_HDR) {
        qemu_log_mask(LOG_GUEST_ERROR, "bcm4329: short bcdc message (%zu bytes)\n", len);
        return;
    }
    cmd = ldl_le_p(msg);
    olen = MIN(ldl_le_p(msg + 4) & 0xffff, BCDC_MAX_LEN);
    flags = ldl_le_p(msg + 8);
    inlen = MIN(len - BCDC_HDR, (size_t)olen);
    resp = g_malloc0(BCDC_HDR + olen);
    data = resp + BCDC_HDR;
    /* the request data doubles as the input of a get (an iovar name, for example) */
    memcpy(data, in, inlen);

    if (cmd == WLC_GET_VAR || cmd == WLC_SET_VAR) {
        g_autofree char *name = g_strndup((const char *)in, inlen);
        size_t name_len = strlen(name) + 1;

        if (cmd == WLC_GET_VAR) {
            BCM_DPRINTF(s, "ioctl get_var '%s' len %u\n", name, olen);
            status = fw_iovar_get(s, name, data, olen);
        } else {
            BCM_DPRINTF(s, "ioctl set_var '%s' len %u\n", name, olen);
            fw_iovar_set(s, name, in + MIN(name_len, inlen), inlen - MIN(name_len, inlen));
            status = 0;
        }
    } else if (flags & BCDC_FLAG_SET) {
        BCM_DPRINTF(s, "ioctl %u set len %u\n", cmd, olen);
        status = fw_ioctl_set(s, cmd, in, inlen);
    } else {
        BCM_DPRINTF(s, "ioctl %u get len %u\n", cmd, olen);
        status = fw_ioctl_get(s, cmd, data, olen);
    }
    stl_le_p(resp, cmd);
    stl_le_p(resp + 4, olen);
    stl_le_p(resp + 8, (flags & ~BCDC_FLAG_ERROR) | (status ? BCDC_FLAG_ERROR : 0));
    stl_le_p(resp + 12, status);
    bcm4329_queue_frame(s, SDPCM_CHAN_CTRL, resp, BCDC_HDR + olen);
}

/* data path */

void bcm4329_fw_tx_data(BCM4329State *s, const uint8_t *bdc, size_t len)
{
    size_t off;

    if (len < BDC_HDR) {
        qemu_log_mask(LOG_GUEST_ERROR, "bcm4329: data frame of %zu bytes has no bdc header\n", len);
        return;
    }
    /* the data offset skips the signalling tlvs that may follow the header */
    off = BDC_HDR + 4 * (size_t)bdc[3];
    if (off + ETH_HDR > len) {
        qemu_log_mask(LOG_GUEST_ERROR, "bcm4329: data frame of %zu bytes, data offset %zu\n",
                      len, off);
        return;
    }
    if (!fw_linked(s) || !fw_has_backend(s)) {
        BCM_DPRINTF(s, "dropped data frame of %zu bytes, no link\n", len - off);
        return;
    }
    qemu_send_packet(qemu_get_queue(s->nic), bdc + off, len - off);
}

static bool fw_can_receive(NetClientState *nc)
{
    BCM4329State *s = qemu_get_nic_opaque(nc);

    return fw_linked(s) && g_queue_get_length(&s->rx_frames) < RX_QUEUE_LIMIT;
}

static ssize_t fw_receive(NetClientState *nc, const uint8_t *buf, size_t size)
{
    BCM4329State *s = qemu_get_nic_opaque(nc);
    g_autofree uint8_t *f = NULL;

    if (!fw_linked(s)) {
        /* nothing is associated, so the frame is lost on the air */
        return size;
    }
    if (size > RX_FRAME_MAX) {
        qemu_log_mask(LOG_GUEST_ERROR, "bcm4329: dropped oversized frame of %zu bytes from the backend\n",
                      size);
        return size;
    }
    if (g_queue_get_length(&s->rx_frames) >= RX_QUEUE_LIMIT) {
        /* the backend keeps the packet and retries once the host drains the queue */
        return 0;
    }
    f = g_malloc0(BDC_HDR + size);
    f[0] = BDC_PROTO_VER << 4;
    memcpy(f + BDC_HDR, buf, size);
    bcm4329_queue_frame(s, SDPCM_CHAN_DATA, f, BDC_HDR + size);
    return size;
}

static void fw_link_status_changed(NetClientState *nc)
{
    BCM4329State *s = qemu_get_nic_opaque(nc);

    /* a backend that goes away looks like the access point vanishing */
    if (nc->link_down && fw_linked(s)) {
        fw_link_down(s, WLC_E_LINK_BCN_LOSS);
    }
}

static NetClientInfo fw_net_info = {
    .type = NET_CLIENT_DRIVER_NIC,
    .size = sizeof(NICState),
    .can_receive = fw_can_receive,
    .receive = fw_receive,
    .link_status_changed = fw_link_status_changed,
};

static void fw_rx_flush(void *opaque)
{
    BCM4329State *s = opaque;

    if (s->nic) {
        qemu_flush_queued_packets(qemu_get_queue(s->nic));
    }
}

void bcm4329_fw_rx_drained(BCM4329State *s)
{
    /* deferred, so the backend never re-enters the frame queue while the host reads it */
    if (g_queue_get_length(&s->rx_frames) < RX_QUEUE_LIMIT) {
        qemu_bh_schedule(s->rx_flush_bh);
    }
}

/* lifecycle */

void bcm4329_fw_realize(BCM4329State *s, Error **errp)
{
    DeviceState *dev = DEVICE(s);

    if (!s->ap_ssid) {
        s->ap_ssid = g_strdup(BCM4329_DEFAULT_SSID);
    }
    if (!s->ap_ssid[0] || strlen(s->ap_ssid) > BCM4329_SSID_MAX) {
        error_setg(errp, "bcm4329: ap-ssid must be 1 to %d bytes", BCM4329_SSID_MAX);
        return;
    }
    if (!s->ap_country) {
        s->ap_country = g_strdup(BCM4329_DEFAULT_COUNTRY);
    }
    if (strlen(s->ap_country) != 2 || !g_ascii_isupper(s->ap_country[0]) ||
        !g_ascii_isupper(s->ap_country[1])) {
        error_setg(errp, "bcm4329: ap-country must be a two letter upper case iso 3166 code");
        return;
    }
    if (s->ap_channel < 1 || s->ap_channel > NUM_2G_CHANNELS) {
        error_setg(errp, "bcm4329: ap-channel must be 1 to %d", NUM_2G_CHANNELS);
        return;
    }
    s->scan_timer = timer_new_ms(QEMU_CLOCK_VIRTUAL, fw_scan_done, s);
    s->join_timer = timer_new_ms(QEMU_CLOCK_VIRTUAL, fw_join_done, s);
    s->rx_flush_bh = qemu_bh_new_guarded(fw_rx_flush, s, &dev->mem_reentrancy_guard);
    /* with no backend the chip has no access point to show, and no nic for qemu to warn about */
    if (!s->conf.peers.ncs[0]) {
        return;
    }
    /* the nic keeps the chip's own address, which the device tree reports to the driver too */
    s->conf.macaddr = s->mac;
    s->nic = qemu_new_nic(&fw_net_info, &s->conf, object_get_typename(OBJECT(s)), dev->id,
                          &dev->mem_reentrancy_guard, s);
    qemu_format_nic_info_str(qemu_get_queue(s->nic), s->mac.a);
}

void bcm4329_fw_unrealize(BCM4329State *s)
{
    if (s->nic) {
        qemu_del_nic(s->nic);
        s->nic = NULL;
    }
    g_clear_pointer(&s->rx_flush_bh, qemu_bh_delete);
    g_clear_pointer(&s->scan_timer, timer_free);
    g_clear_pointer(&s->join_timer, timer_free);
}

void bcm4329_fw_reset(BCM4329State *s)
{
    if (s->scan_timer) {
        timer_del(s->scan_timer);
        timer_del(s->join_timer);
    }
    memset(s->event_mask, 0, sizeof(s->event_mask));
    s->event_mask_set = false;
    s->infra = 1;
    s->auth = 0;
    s->wsec = 0;
    s->wpa_auth = 0;
    s->pm = 0;
    s->scan_state = BCM4329_SCAN_IDLE;
    s->link_state = BCM4329_LINK_DOWN;
    memset(s->join_ssid, 0, sizeof(s->join_ssid));
    s->join_ssid_len = 0;
}
