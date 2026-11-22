/*
 * fourscore s5l8930 synopsys dwc2 usb otg controller, device mode, dma mode
 *
 * the phone is always the usb device. register names and bit positions follow
 * the public dwc2 programming model (linux drivers/usb/dwc2/hw.h). firmware
 * runs the core in internal dma mode, so every transfer moves straight between
 * guest memory and a usb/ip transfer from the host:
 *  - a control transfer is fed to ep0 as setup, data and status stages, each
 *    waiting until firmware arms the matching endpoint;
 *  - bulk and interrupt transfers move whenever an endpoint is armed and a host
 *    transfer is queued for it.
 * the core powers up with soft disconnect clear, because iboot never writes
 * dctl: it only unmasks the usb reset and enum done interrupts once its device
 * stack is ready. so the model connects when it is both not soft disconnected
 * and the firmware wants the usb reset interrupt. it then plays a bus reset,
 * reads the device and configuration descriptors itself (as a hub driver would)
 * and publishes the device over usb/ip; setting soft disconnect or resetting
 * the core unplugs it again.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "qemu/error-report.h"
#include "qapi/error.h"
#include "hw/core/irq.h"
#include "hw/core/sysbus.h"
#include "hw/core/qdev-properties.h"
#include "system/address-spaces.h"
#include "system/dma.h"
#include "qom/object.h"
#include "hw/arm/s5l8930/usbip.h"

#define TYPE_S5L8930_OTG "s5l8930-otg"
OBJECT_DECLARE_SIMPLE_TYPE(S5L8930OTGState, S5L8930_OTG)

#define OTG_SIZE        0x10000
#define OTG_EPS         16

#define GOTGCTL         0x000
#define GAHBCFG         0x008
#define GRSTCTL         0x010
#define GINTSTS         0x014
#define GINTMSK         0x018
#define GSNPSID         0x040
#define GHWCFG1         0x044
#define GHWCFG2         0x048
#define GHWCFG3         0x04c
#define GHWCFG4         0x050
#define DCFG            0x800
#define DCTL            0x804
#define DSTS            0x808
#define DIEPMSK         0x810
#define DOEPMSK         0x814
#define DAINT           0x818
#define DAINTMSK        0x81c
#define DIEP_BASE       0x900
#define DOEP_BASE       0xb00
#define EP_STRIDE       0x20
#define EP_CTL          0x00
#define EP_INT          0x08
#define EP_TSIZ         0x10
#define EP_DMA          0x14
#define EP_TXFSTS       0x18

#define GAHBCFG_GLBL_INTR_EN (1u << 0)
#define GRSTCTL_CSFTRST      (1u << 0)
#define GRSTCTL_FLUSH        ((1u << 4) | (1u << 5))
#define GRSTCTL_AHBIDLE      (1u << 31)
#define GINTSTS_W1C          0xf0fffc0aU
#define GINTSTS_USBRST       (1u << 12)
#define GINTSTS_ENUMDONE     (1u << 13)
#define GINTSTS_IEPINT       (1u << 18)
#define GINTSTS_OEPINT       (1u << 19)
#define DCTL_SFTDISCON       (1u << 1)
#define DCTL_GNPINNAKSTS     (1u << 2)
#define DCTL_GOUTNAKSTS      (1u << 3)
#define DCTL_SGNPINNAK       (1u << 7)
#define DCTL_CGNPINNAK       (1u << 8)
#define DCTL_SGOUTNAK        (1u << 9)
#define DCTL_CGOUTNAK        (1u << 10)
#define EPCTL_EPENA          (1u << 31)
#define EPCTL_EPDIS          (1u << 30)
#define EPCTL_SNAK           (1u << 27)
#define EPCTL_CNAK           (1u << 26)
#define EPCTL_NAKSTS         (1u << 17)
#define EPINT_XFERCOMPL      (1u << 0)
#define EPINT_EPDISBLD       (1u << 1)
#define DOEPINT_SETUP        (1u << 3)
#define DOEPINT_STSPHSERCVD  (1u << 5)
#define DIEPINT_TXFEMP       (1u << 7)

/* identity and configuration of the core as the boot chain expects it: dedicated fifos, internal dma */
#define OTG_SNPSID          0x4f54281aU
#define OTG_HWCFG2          ((2u << 3) | (5u << 10))
#define OTG_HWCFG3          (0x1000u << 16)
#define OTG_HWCFG4          ((1u << 25) | (5u << 26))

#define USB_DIR_IN          0x80
#define USB_REQ_GET_DESCRIPTOR 6
#define USB_DT_DEVICE       1
#define USB_DT_CONFIG       2
#define USB_DT_INTERFACE    4
#define EP0_MPS_DEFAULT     64

typedef enum {
    CTRL_IDLE,
    CTRL_SETUP,
    CTRL_DATA_IN,
    CTRL_DATA_OUT,
    CTRL_STATUS_IN,
    CTRL_STATUS_OUT,
} CtrlStage;

typedef struct OTGEp {
    uint32_t ctl, intr, tsiz, dma;
} OTGEp;

typedef enum {
    PROBE_NONE,
    PROBE_DEVICE,
    PROBE_CONFIG_HDR,
    PROBE_CONFIG_FULL,
    PROBE_DONE,
} ProbeStage;

struct S5L8930OTGState {
    SysBusDevice parent_obj;

    MemoryRegion iomem;
    qemu_irq irq;
    uint32_t regs[OTG_SIZE / 4];
    OTGEp in[OTG_EPS];
    OTGEp out[OTG_EPS];

    bool connected;
    CtrlStage stage;
    UsbipUrb *ctrl;
    QTAILQ_HEAD(, UsbipUrb) ctrl_q;
    QTAILQ_HEAD(, UsbipUrb) in_q[OTG_EPS];
    QTAILQ_HEAD(, UsbipUrb) out_q[OTG_EPS];

    ProbeStage probe;
    uint16_t probe_cfg_len;
    UsbipDeviceInfo info;

    UsbipServer *usbip;
    bool debug;
    char *usbip_host;
    uint16_t usbip_port;
};

static uint32_t otg_reg(S5L8930OTGState *s, hwaddr off)
{
    return s->regs[off / 4];
}

static void otg_update_irq(S5L8930OTGState *s)
{
    uint32_t daint = 0;
    uint32_t sts;

    for (int n = 0; n < OTG_EPS; n++) {
        if (s->in[n].intr & otg_reg(s, DIEPMSK)) {
            daint |= 1u << n;
        }
        if (s->out[n].intr & otg_reg(s, DOEPMSK)) {
            daint |= 1u << (16 + n);
        }
    }
    s->regs[DAINT / 4] = daint;
    daint &= otg_reg(s, DAINTMSK);
    sts = otg_reg(s, GINTSTS) & ~(GINTSTS_IEPINT | GINTSTS_OEPINT);
    if (daint & 0xffff) {
        sts |= GINTSTS_IEPINT;
    }
    if (daint >> 16) {
        sts |= GINTSTS_OEPINT;
    }
    s->regs[GINTSTS / 4] = sts;
    qemu_set_irq(s->irq, (otg_reg(s, GAHBCFG) & GAHBCFG_GLBL_INTR_EN) &&
                         (sts & otg_reg(s, GINTMSK)));
}

static uint32_t ep_xfersize(int n, uint32_t tsiz)
{
    return n == 0 ? tsiz & 0x7f : tsiz & 0x7ffff;
}

static uint32_t ep_mps(int n, OTGEp *ep)
{
    static const uint32_t ep0_mps[4] = { 64, 32, 16, 8 };

    return n == 0 ? ep0_mps[ep->ctl & 3] : MAX(ep->ctl & 0x7ff, 1u);
}

static bool ep_armed(OTGEp *ep)
{
    return ep->ctl & EPCTL_EPENA;
}

static void ep_finish(OTGEp *ep, uint32_t left, uint32_t extra_int)
{
    ep->ctl &= ~(EPCTL_EPENA | EPCTL_EPDIS);
    ep->tsiz = (ep->tsiz & ~0x7ffffu) | left;
    /* the packet count reaches zero once the transfer is retired */
    ep->tsiz &= ~(0x3ffu << 19);
    ep->intr |= EPINT_XFERCOMPL | extra_int;
}

static void otg_complete(S5L8930OTGState *s, UsbipUrb *u, int status)
{
    if (s->usbip) {
        usbip_complete(s->usbip, u, status);
    } else if (u->internal) {
        u->internal_done(u->internal_opaque, u, status);
        g_free(u->data);
        g_free(u);
    }
}

static void otg_ctrl_next(S5L8930OTGState *s);

/* ep0: hand the setup packet to firmware once it has armed ep0 out */
static void otg_ctrl_try_setup(S5L8930OTGState *s)
{
    OTGEp *ep = &s->out[0];
    uint16_t wlength;

    if (s->stage != CTRL_SETUP || !ep_armed(ep)) {
        return;
    }
    dma_memory_write(&address_space_memory, ep->dma, s->ctrl->setup, 8,
                     MEMTXATTRS_UNSPECIFIED);
    ep->dma += 8;
    /* setup packets retire ep0 out with the setup bit rather than transfer complete */
    ep->ctl &= ~EPCTL_EPENA;
    ep->intr |= DOEPINT_SETUP;
    wlength = lduw_le_p(s->ctrl->setup + 6);
    if (!wlength) {
        s->stage = CTRL_STATUS_IN;
    } else if (s->ctrl->setup[0] & USB_DIR_IN) {
        s->stage = CTRL_DATA_IN;
    } else {
        s->stage = CTRL_DATA_OUT;
    }
}

static void otg_ctrl_try_in(S5L8930OTGState *s)
{
    OTGEp *ep = &s->in[0];
    uint32_t size, n;

    if (!ep_armed(ep)) {
        return;
    }
    size = ep_xfersize(0, ep->tsiz);
    if (s->stage == CTRL_DATA_IN) {
        n = MIN(size, s->ctrl->len - s->ctrl->actual);
        dma_memory_read(&address_space_memory, ep->dma, s->ctrl->data + s->ctrl->actual, n,
                        MEMTXATTRS_UNSPECIFIED);
        s->ctrl->actual += n;
        ep->dma += n;
        ep_finish(ep, size - n, 0);
        /* a short or zero length packet, or a full buffer, ends the data stage */
        if (s->ctrl->actual >= s->ctrl->len || size % ep_mps(0, ep) || !size) {
            s->stage = CTRL_STATUS_OUT;
            otg_complete(s, s->ctrl, 0);
            s->ctrl = NULL;
        }
    } else if (s->stage == CTRL_STATUS_IN) {
        ep_finish(ep, 0, 0);
        otg_complete(s, s->ctrl, 0);
        s->ctrl = NULL;
        s->stage = CTRL_IDLE;
        otg_ctrl_next(s);
    }
}

static void otg_ctrl_try_out(S5L8930OTGState *s)
{
    OTGEp *ep = &s->out[0];
    uint32_t size, n;

    if (!ep_armed(ep)) {
        return;
    }
    if (s->stage == CTRL_SETUP) {
        otg_ctrl_try_setup(s);
        return;
    }
    size = ep_xfersize(0, ep->tsiz);
    if (s->stage == CTRL_DATA_OUT) {
        n = MIN(size, s->ctrl->len - s->ctrl->actual);
        dma_memory_write(&address_space_memory, ep->dma, s->ctrl->data + s->ctrl->actual, n,
                         MEMTXATTRS_UNSPECIFIED);
        s->ctrl->actual += n;
        ep->dma += n;
        ep_finish(ep, size - n, 0);
        if (s->ctrl->actual >= s->ctrl->len) {
            s->stage = CTRL_STATUS_IN;
        }
    } else if (s->stage == CTRL_STATUS_OUT) {
        ep_finish(ep, size, DOEPINT_STSPHSERCVD);
        s->stage = CTRL_IDLE;
        otg_ctrl_next(s);
    }
}

static void otg_ctrl_next(S5L8930OTGState *s)
{
    if (s->stage != CTRL_IDLE || QTAILQ_EMPTY(&s->ctrl_q)) {
        return;
    }
    s->ctrl = QTAILQ_FIRST(&s->ctrl_q);
    QTAILQ_REMOVE(&s->ctrl_q, s->ctrl, next);
    s->stage = CTRL_SETUP;
    otg_ctrl_try_setup(s);
}

static void otg_bulk_try_in(S5L8930OTGState *s, int n)
{
    OTGEp *ep = &s->in[n];
    UsbipUrb *u;

    while (ep_armed(ep) && (u = QTAILQ_FIRST(&s->in_q[n]))) {
        uint32_t size = ep_xfersize(n, ep->tsiz);
        uint32_t take = MIN(size, u->len - u->actual);

        dma_memory_read(&address_space_memory, ep->dma, u->data + u->actual, take,
                        MEMTXATTRS_UNSPECIFIED);
        u->actual += take;
        ep->dma += take;
        size -= take;
        ep->tsiz = (ep->tsiz & ~0x7ffffu) | size;
        if (!size) {
            ep_finish(ep, 0, 0);
        }
        /* a firmware transfer ending, or a full host buffer, retires the host transfer */
        if (!size || u->actual >= u->len) {
            QTAILQ_REMOVE(&s->in_q[n], u, next);
            otg_complete(s, u, 0);
        }
    }
}

static void otg_bulk_try_out(S5L8930OTGState *s, int n)
{
    OTGEp *ep = &s->out[n];
    UsbipUrb *u;

    while (ep_armed(ep) && (u = QTAILQ_FIRST(&s->out_q[n]))) {
        uint32_t size = ep_xfersize(n, ep->tsiz);
        uint32_t give = MIN(size, u->len - u->actual);
        bool short_pkt;

        dma_memory_write(&address_space_memory, ep->dma, u->data + u->actual, give,
                         MEMTXATTRS_UNSPECIFIED);
        u->actual += give;
        ep->dma += give;
        size -= give;
        ep->tsiz = (ep->tsiz & ~0x7ffffu) | size;
        short_pkt = u->actual >= u->len && (u->len % ep_mps(n, ep) || !u->len);
        if (!size || short_pkt) {
            ep_finish(ep, size, 0);
        }
        if (u->actual >= u->len) {
            QTAILQ_REMOVE(&s->out_q[n], u, next);
            otg_complete(s, u, 0);
        }
    }
}

static void otg_kick(S5L8930OTGState *s)
{
    otg_ctrl_try_out(s);
    otg_ctrl_try_in(s);
    otg_ctrl_next(s);
    for (int n = 1; n < OTG_EPS; n++) {
        otg_bulk_try_in(s, n);
        otg_bulk_try_out(s, n);
    }
    otg_update_irq(s);
}

static void otg_submit(void *opaque, UsbipUrb *u)
{
    S5L8930OTGState *s = opaque;

    if (!s->connected) {
        otg_complete(s, u, -ENODEV);
        return;
    }
    if (u->ep == 0) {
        QTAILQ_INSERT_TAIL(&s->ctrl_q, u, next);
    } else if (u->dir_in) {
        QTAILQ_INSERT_TAIL(&s->in_q[u->ep], u, next);
    } else {
        QTAILQ_INSERT_TAIL(&s->out_q[u->ep], u, next);
    }
    otg_kick(s);
}

static bool otg_unlink(void *opaque, UsbipUrb *u)
{
    S5L8930OTGState *s = opaque;
    UsbipUrb *it;

    if (s->ctrl == u) {
        s->ctrl = NULL;
        s->stage = CTRL_IDLE;
        return true;
    }
    QTAILQ_FOREACH(it, &s->ctrl_q, next) {
        if (it == u) {
            QTAILQ_REMOVE(&s->ctrl_q, u, next);
            return true;
        }
    }
    for (int n = 0; n < OTG_EPS; n++) {
        QTAILQ_FOREACH(it, &s->in_q[n], next) {
            if (it == u) {
                QTAILQ_REMOVE(&s->in_q[n], u, next);
                return true;
            }
        }
        QTAILQ_FOREACH(it, &s->out_q[n], next) {
            if (it == u) {
                QTAILQ_REMOVE(&s->out_q[n], u, next);
                return true;
            }
        }
    }
    return false;
}

static const UsbipDeviceOps otg_usbip_ops = {
    .submit = otg_submit,
    .unlink = otg_unlink,
};

static void otg_probe_step(S5L8930OTGState *s);

static void otg_probe_done(void *opaque, UsbipUrb *u, int status)
{
    S5L8930OTGState *s = opaque;
    const uint8_t *d = u->data;

    if (status < 0 || !s->connected) {
        s->probe = PROBE_NONE;
        return;
    }
    switch (s->probe) {
    case PROBE_DEVICE:
        if (u->actual < 18) {
            s->probe = PROBE_NONE;
            return;
        }
        memset(&s->info, 0, sizeof(s->info));
        s->info.dev_class = d[4];
        s->info.dev_subclass = d[5];
        s->info.dev_protocol = d[6];
        s->info.vendor = lduw_le_p(d + 8);
        s->info.product = lduw_le_p(d + 10);
        s->info.bcd_device = lduw_le_p(d + 12);
        s->info.num_configs = d[17];
        s->probe = PROBE_CONFIG_HDR;
        break;
    case PROBE_CONFIG_HDR:
        if (u->actual < 9) {
            s->probe = PROBE_NONE;
            return;
        }
        s->info.config_value = d[5];
        s->probe = PROBE_CONFIG_FULL;
        s->probe_cfg_len = lduw_le_p(d + 2);
        break;
    case PROBE_CONFIG_FULL:
        for (uint32_t off = 0; off + 2 <= u->actual && d[off] >= 2; off += d[off]) {
            if (d[off + 1] == USB_DT_INTERFACE && off + 9 <= u->actual &&
                d[off + 3] == 0 && s->info.num_interfaces < USBIP_MAX_INTERFACES) {
                int i = s->info.num_interfaces++;

                s->info.intf[i].cls = d[off + 5];
                s->info.intf[i].subclass = d[off + 6];
                s->info.intf[i].protocol = d[off + 7];
            }
        }
        s->probe = PROBE_DONE;
        info_report("fourscore usb: device %04x:%04x connected, %d interface(s)%s",
                    s->info.vendor, s->info.product, s->info.num_interfaces,
                    s->usbip ? "; attach with `usbip attach -r 127.0.0.1 -b 1-1`" : "");
        if (s->usbip) {
            usbip_server_set_device(s->usbip, &s->info);
        }
        return;
    default:
        return;
    }
    otg_probe_step(s);
}

/* reads descriptors the way a hub driver does before the device is offered to the host */
static void otg_probe_step(S5L8930OTGState *s)
{
    uint8_t setup[8] = { USB_DIR_IN, USB_REQ_GET_DESCRIPTOR };
    uint16_t len = 0;
    UsbipUrb *u;

    switch (s->probe) {
    case PROBE_DEVICE:
        setup[3] = USB_DT_DEVICE;
        len = 18;
        break;
    case PROBE_CONFIG_HDR:
        setup[3] = USB_DT_CONFIG;
        len = 9;
        break;
    case PROBE_CONFIG_FULL:
        setup[3] = USB_DT_CONFIG;
        len = MIN(s->probe_cfg_len, 4096);
        break;
    default:
        return;
    }
    stw_le_p(setup + 6, len);
    u = usbip_urb_new_internal(0, true, setup, len, otg_probe_done, s);
    if (s->usbip) {
        usbip_track_internal(s->usbip, u);
    }
    otg_submit(s, u);
}

static void otg_drop_all(S5L8930OTGState *s)
{
    UsbipUrb *u;

    if (s->ctrl) {
        u = s->ctrl;
        s->ctrl = NULL;
        otg_complete(s, u, -ESHUTDOWN);
    }
    while ((u = QTAILQ_FIRST(&s->ctrl_q))) {
        QTAILQ_REMOVE(&s->ctrl_q, u, next);
        otg_complete(s, u, -ESHUTDOWN);
    }
    for (int n = 0; n < OTG_EPS; n++) {
        while ((u = QTAILQ_FIRST(&s->in_q[n]))) {
            QTAILQ_REMOVE(&s->in_q[n], u, next);
            otg_complete(s, u, -ESHUTDOWN);
        }
        while ((u = QTAILQ_FIRST(&s->out_q[n]))) {
            QTAILQ_REMOVE(&s->out_q[n], u, next);
            otg_complete(s, u, -ESHUTDOWN);
        }
    }
    s->stage = CTRL_IDLE;
}

static void otg_set_connected(S5L8930OTGState *s, bool on)
{
    if (on == s->connected) {
        return;
    }
    s->connected = on;
    if (on) {
        /* the host side resets the bus and enumerates at high speed */
        s->regs[GINTSTS / 4] |= GINTSTS_USBRST | GINTSTS_ENUMDONE;
        s->regs[DSTS / 4] = 0;
        s->probe = PROBE_DEVICE;
        otg_probe_step(s);
    } else {
        s->probe = PROBE_NONE;
        if (s->usbip) {
            usbip_server_set_device(s->usbip, NULL);
        }
        otg_drop_all(s);
    }
    otg_update_irq(s);
}

static uint64_t otg_read_reg(S5L8930OTGState *s, hwaddr off);

static uint64_t otg_read(void *opaque, hwaddr off, unsigned size)
{
    S5L8930OTGState *s = opaque;
    uint64_t v = otg_read_reg(s, off);

    if (s->debug) {
        qemu_log("otg: read  0x%03" HWADDR_PRIx " = 0x%08" PRIx64 "\n", off, v);
    }
    return v;
}

static uint64_t otg_read_reg(S5L8930OTGState *s, hwaddr off)
{

    if (off >= DIEP_BASE && off < DIEP_BASE + OTG_EPS * EP_STRIDE) {
        OTGEp *ep = &s->in[(off - DIEP_BASE) / EP_STRIDE];

        switch ((off - DIEP_BASE) % EP_STRIDE) {
        case EP_CTL: return ep->ctl;
        case EP_INT: return ep->intr | DIEPINT_TXFEMP;
        case EP_TSIZ: return ep->tsiz;
        case EP_DMA: return ep->dma;
        case EP_TXFSTS: return 0x400;
        default: return 0;
        }
    }
    if (off >= DOEP_BASE && off < DOEP_BASE + OTG_EPS * EP_STRIDE) {
        OTGEp *ep = &s->out[(off - DOEP_BASE) / EP_STRIDE];

        switch ((off - DOEP_BASE) % EP_STRIDE) {
        case EP_CTL: return ep->ctl;
        case EP_INT: return ep->intr;
        case EP_TSIZ: return ep->tsiz;
        case EP_DMA: return ep->dma;
        default: return 0;
        }
    }
    switch (off) {
    case GRSTCTL:
        return otg_reg(s, GRSTCTL) | GRSTCTL_AHBIDLE;
    case GSNPSID:
        return OTG_SNPSID;
    case GHWCFG1:
        return 0;
    case GHWCFG2:
        return OTG_HWCFG2;
    case GHWCFG3:
        return OTG_HWCFG3;
    case GHWCFG4:
        return OTG_HWCFG4;
    case DCTL: {
        uint32_t v = otg_reg(s, DCTL);

        /* global nak requests take effect immediately */
        v = (v & ~(DCTL_GNPINNAKSTS | DCTL_GOUTNAKSTS)) |
            ((v & DCTL_SGNPINNAK) ? DCTL_GNPINNAKSTS : 0) |
            ((v & DCTL_SGOUTNAK) ? DCTL_GOUTNAKSTS : 0);
        return v;
    }
    default:
        return otg_reg(s, off);
    }
}

/*
 * connect once firmware is ready for a bus reset and has not soft disconnected;
 * only soft disconnect or a core reset ever unplugs, so masking the interrupt
 * again later does not drop a device that is already enumerated
 */
static void otg_update_connection(S5L8930OTGState *s)
{
    if (otg_reg(s, DCTL) & DCTL_SFTDISCON) {
        otg_set_connected(s, false);
    } else if (otg_reg(s, GINTMSK) & GINTSTS_USBRST) {
        otg_set_connected(s, true);
    }
}

static void otg_core_reset(S5L8930OTGState *s)
{
    otg_set_connected(s, false);
    memset(s->regs, 0, sizeof(s->regs));
    memset(s->in, 0, sizeof(s->in));
    memset(s->out, 0, sizeof(s->out));
}

static void otg_write(void *opaque, hwaddr off, uint64_t value, unsigned size)
{
    S5L8930OTGState *s = opaque;
    uint32_t v = value;

    if (s->debug) {
        qemu_log("otg: write 0x%03" HWADDR_PRIx " = 0x%08x\n", off, v);
    }
    if (off >= DIEP_BASE && off < DIEP_BASE + OTG_EPS * EP_STRIDE) {
        OTGEp *ep = &s->in[(off - DIEP_BASE) / EP_STRIDE];

        switch ((off - DIEP_BASE) % EP_STRIDE) {
        case EP_CTL:
            if (v & EPCTL_EPDIS && ep_armed(ep)) {
                ep->ctl &= ~EPCTL_EPENA;
                ep->intr |= EPINT_EPDISBLD;
            }
            ep->ctl = (ep->ctl & EPCTL_EPENA) | (v & ~(EPCTL_EPDIS | EPCTL_SNAK | EPCTL_CNAK));
            if (v & EPCTL_SNAK) {
                ep->ctl |= EPCTL_NAKSTS;
            }
            if (v & EPCTL_CNAK) {
                ep->ctl &= ~EPCTL_NAKSTS;
            }
            break;
        case EP_INT: ep->intr &= ~v; break;
        case EP_TSIZ: ep->tsiz = v; break;
        case EP_DMA: ep->dma = v; break;
        default: break;
        }
        otg_kick(s);
        return;
    }
    if (off >= DOEP_BASE && off < DOEP_BASE + OTG_EPS * EP_STRIDE) {
        OTGEp *ep = &s->out[(off - DOEP_BASE) / EP_STRIDE];

        switch ((off - DOEP_BASE) % EP_STRIDE) {
        case EP_CTL:
            if (v & EPCTL_EPDIS && ep_armed(ep)) {
                ep->ctl &= ~EPCTL_EPENA;
                ep->intr |= EPINT_EPDISBLD;
            }
            ep->ctl = (ep->ctl & EPCTL_EPENA) | (v & ~(EPCTL_EPDIS | EPCTL_SNAK | EPCTL_CNAK));
            if (v & EPCTL_SNAK) {
                ep->ctl |= EPCTL_NAKSTS;
            }
            if (v & EPCTL_CNAK) {
                ep->ctl &= ~EPCTL_NAKSTS;
            }
            break;
        case EP_INT: ep->intr &= ~v; break;
        case EP_TSIZ: ep->tsiz = v; break;
        case EP_DMA: ep->dma = v; break;
        default: break;
        }
        otg_kick(s);
        return;
    }
    switch (off) {
    case GRSTCTL:
        if (v & GRSTCTL_CSFTRST) {
            otg_core_reset(s);
        }
        /* resets and fifo flushes complete instantly, so their bits never stay set */
        s->regs[GRSTCTL / 4] = v & ~(GRSTCTL_CSFTRST | GRSTCTL_FLUSH);
        break;
    case GINTSTS:
        s->regs[GINTSTS / 4] &= ~(v & GINTSTS_W1C);
        break;
    case DCTL:
        s->regs[DCTL / 4] = v & ~(DCTL_CGNPINNAK | DCTL_CGOUTNAK);
        if (v & DCTL_CGNPINNAK) {
            s->regs[DCTL / 4] &= ~DCTL_SGNPINNAK;
        }
        if (v & DCTL_CGOUTNAK) {
            s->regs[DCTL / 4] &= ~DCTL_SGOUTNAK;
        }
        otg_update_connection(s);
        break;
    case GINTMSK:
        s->regs[GINTMSK / 4] = v;
        otg_update_connection(s);
        break;
    case DAINT:
    case GSNPSID:
    case GHWCFG1:
    case GHWCFG2:
    case GHWCFG3:
    case GHWCFG4:
        break;
    default:
        if (off < OTG_SIZE) {
            s->regs[off / 4] = v;
        }
        break;
    }
    otg_kick(s);
}

static const MemoryRegionOps otg_ops = {
    .read = otg_read,
    .write = otg_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};

static void otg_reset_hold(Object *obj, ResetType type)
{
    otg_core_reset(S5L8930_OTG(obj));
}

static void otg_realize(DeviceState *dev, Error **errp)
{
    S5L8930OTGState *s = S5L8930_OTG(dev);

    QTAILQ_INIT(&s->ctrl_q);
    for (int n = 0; n < OTG_EPS; n++) {
        QTAILQ_INIT(&s->in_q[n]);
        QTAILQ_INIT(&s->out_q[n]);
    }
    if (s->usbip_port) {
        s->usbip = usbip_server_new(s->usbip_host ? s->usbip_host : "127.0.0.1",
                                    s->usbip_port, &otg_usbip_ops, s, errp);
        if (!s->usbip) {
            return;
        }
    }
}

static void otg_init(Object *obj)
{
    S5L8930OTGState *s = S5L8930_OTG(obj);

    memory_region_init_io(&s->iomem, obj, &otg_ops, s, "s5l8930-otg", OTG_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->iomem);
    sysbus_init_irq(SYS_BUS_DEVICE(obj), &s->irq);
}

static const Property otg_properties[] = {
    /* 0 keeps the device off the host; 3240 is the standard usb/ip port */
    DEFINE_PROP_UINT16("usbip-port", S5L8930OTGState, usbip_port, 0),
    DEFINE_PROP_STRING("usbip-host", S5L8930OTGState, usbip_host),
    DEFINE_PROP_BOOL("debug", S5L8930OTGState, debug, false),
};

static void otg_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    ResettableClass *rc = RESETTABLE_CLASS(klass);

    dc->realize = otg_realize;
    rc->phases.hold = otg_reset_hold;
    device_class_set_props(dc, otg_properties);
    dc->user_creatable = false;
}

static const TypeInfo otg_info = {
    .name = TYPE_S5L8930_OTG,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(S5L8930OTGState),
    .instance_init = otg_init,
    .class_init = otg_class_init,
};

static void otg_register_types(void)
{
    type_register_static(&otg_info);
}

type_init(otg_register_types)
