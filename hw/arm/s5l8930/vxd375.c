/*
 * fourscore s5l8930 vxd375 video decoder (imagination msvdx), high level firmware emulation
 *
 * AppleVXD375 drives the core the way intel's psb driver drives msvdx: it resets the core, dma
 * uploads a firmware image for the core's mtx risc, starts it and then talks to the firmware only
 * through two message rings in a shared ram at 0x2000..0x2fff of the register window. the firmware
 * is not run here; this model plays its part of the protocol instead (docs/vxd375.md):
 *   - starting the mtx (0x000 = 1) writes the ready signature and the two ring descriptors the
 *     driver polls for,
 *   - a kick (0x080 = 1) consumes the to-firmware messages and posts a completion for each one to
 *     the to-host ring, raising irq 48 through status bit 14.
 * the driver holds its work loop gate from sending until it sleeps on the completion, so a reply
 * posted inside the kick write cannot wake it before it starts waiting.
 *
 * the vxd390 of the s5l8950 (docs/iphone5/vxd390.md) speaks the same protocol. its fence sits in the
 * high half of the header word, a setup message with no reply follows the start, and the driver counts
 * one reply for every render message.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "qapi/error.h"
#include "migration/vmstate.h"
#include "hw/core/irq.h"
#include "hw/core/qdev-properties.h"
#include "system/address-spaces.h"
#include "hw/core/cpu.h"
#include "hw/arm/s5l8930/vxd375.h"

#define VXD_MTX_ENABLE          0x000
#define VXD_MTX_KICK            0x080
#define VXD_MTX_REG_RW_REQ      0x0fc
#define VXD_MTX_REG_RW_DONE     (1u << 31)
#define VXD_MTX_SOFT_RESET      0x200
#define VXD_MTX_DMA_DONE        0x348
#define VXD_DMA_COUNT           0x504
#define VXD_DMA_COUNT_GO        (1u << 16)
#define VXD_DMA_STATUS          0x50c
#define VXD_DMA_STATUS_DONE     (1u << 17)
#define VXD_CONTROL             0x600
#define VXD_CONTROL_RESET       (1u << 8)
#define VXD_INT_STATUS          0x608
#define VXD_INT_CLEAR           0x60c
#define VXD_INT_ENABLE          0x610
#define VXD_INT_MTX             (1u << 14)
#define VXD_MMU_DIR_BASE        0x694

/* shared ram words the firmware owns or answers */
#define VXD_FW_SIGNATURE        0x2fe0
#define VXD_FW_SIGNATURE_VALUE  0xa5a5a5a5u
#define VXD_TO_HOST_DESC        0x2fe4
#define VXD_TO_HOST_RD          0x2fe8
#define VXD_TO_HOST_WR          0x2fec
#define VXD_TO_FW_DESC          0x2ff0
#define VXD_TO_FW_RD            0x2ff4
#define VXD_TO_FW_BATCH_RD      0x2ff8
#define VXD_TO_FW_WR            0x2ffc

/*
 * ring placement is the firmware's choice: the driver reads it back after the start as byte
 * offset << 16 | size in words (0x80458d4a), and finds word i at shared ram + offset + 4 * i
 * (0x80458262). both rings sit at the bottom of the shared ram, well below the control words
 * from 0x2fd8 up
 */
#define VXD_TO_FW_OFF           0x000
#define VXD_TO_FW_WORDS         0x200
#define VXD_TO_HOST_OFF         0x800
#define VXD_TO_HOST_WORDS       0x100

/* message header: byte 0 size in bytes, byte 1 id */
#define VXD_MSG_SIZE(h)         ((h) & 0xff)
#define VXD_MSG_ID(h)           (((h) >> 8) & 0xff)
#define VXD_MSG_PADDING         0x00
#define VXD_MSG_SETUP           0x80
#define VXD_MSG_RENDER          0x81
#define VXD_MSG_DEBLOCK         0x83
#define VXD_MSG_COMPLETED       0xc0
/* the longest message the driver sends is 40 bytes; the header size byte caps any at 255 */
#define VXD_MSG_MAX_WORDS       64

#define VXD_PAGE_SIZE           0x1000u
#define VXD_PAGE_MASK           (VXD_PAGE_SIZE - 1)
#define VXD_PDE_VALID           1u
#define VXD_PTE_VALID           1u

static inline uint32_t vxd_reg(S5L8930VXDState *s, hwaddr offset)
{
    return s->regs[offset / 4];
}

static inline void vxd_set(S5L8930VXDState *s, hwaddr offset, uint32_t value)
{
    s->regs[offset / 4] = value;
}

static void vxd_update_irq(S5L8930VXDState *s)
{
    qemu_set_irq(s->irq, !!(s->int_status & vxd_reg(s, VXD_INT_ENABLE)));
}

uint32_t s5l8930_vxd_page_directory(S5L8930VXDState *s)
{
    return vxd_reg(s, VXD_MMU_DIR_BASE) & ~VXD_PAGE_MASK;
}

/* ram only: a surface or a table that the guest puts over a device must not reach that device */
static const MemTxAttrs vxd_dma_attrs = { .memory = 1 };

bool s5l8930_vxd_translate(uint32_t pd, uint32_t dva, hwaddr *pa)
{
    uint32_t pde, pte;
    MemTxResult res;

    pd &= ~VXD_PAGE_MASK;
    if (!pd) {
        return false;
    }
    pde = address_space_ldl_le(&address_space_memory, pd + (dva >> 22) * 4, vxd_dma_attrs,
                               &res);
    if (res != MEMTX_OK || !(pde & VXD_PDE_VALID)) {
        return false;
    }
    pte = address_space_ldl_le(&address_space_memory,
                               (pde & ~VXD_PAGE_MASK) + ((dva >> 12) & 0x3ff) * 4,
                               vxd_dma_attrs, &res);
    if (res != MEMTX_OK || !(pte & VXD_PTE_VALID)) {
        return false;
    }
    *pa = (pte & ~VXD_PAGE_MASK) | (dva & VXD_PAGE_MASK);
    return true;
}

uint32_t s5l8930_vxd_read(uint32_t pd, uint32_t dva, void *buf, uint32_t len)
{
    uint32_t done = 0;

    while (done < len) {
        uint32_t chunk = MIN(len - done, VXD_PAGE_SIZE - ((dva + done) & VXD_PAGE_MASK));
        hwaddr pa;

        if (!s5l8930_vxd_translate(pd, dva + done, &pa) ||
            address_space_read(&address_space_memory, pa, vxd_dma_attrs,
                               (uint8_t *)buf + done, chunk) != MEMTX_OK) {
            break;
        }
        done += chunk;
    }
    return done;
}

uint32_t s5l8930_vxd_write(uint32_t pd, uint32_t dva, const void *buf, uint32_t len)
{
    uint32_t done = 0;

    while (done < len) {
        uint32_t chunk = MIN(len - done, VXD_PAGE_SIZE - ((dva + done) & VXD_PAGE_MASK));
        hwaddr pa;

        if (!s5l8930_vxd_translate(pd, dva + done, &pa) ||
            address_space_write(&address_space_memory, pa, vxd_dma_attrs,
                                (const uint8_t *)buf + done, chunk) != MEMTX_OK) {
            break;
        }
        done += chunk;
    }
    return done;
}

uint32_t s5l8930_vxd_read_kernel(uint32_t va, void *buf, uint32_t len)
{
    /* the core that kicked is awake and in the kernel, which another one may not be */
    CPUState *cpu = current_cpu ? current_cpu : first_cpu;
    uint32_t done = 0;

    /* page by page, so an object that runs into an unmapped page still yields its mapped head */
    while (cpu && done < len) {
        uint32_t chunk = MIN(len - done, VXD_PAGE_SIZE - ((va + done) & VXD_PAGE_MASK));

        if (cpu_memory_rw_debug(cpu, va + done, (uint8_t *)buf + done, chunk, false) != 0) {
            break;
        }
        done += chunk;
    }
    return done;
}

/* ring word i of a ring at byte offset off in the shared ram */
static inline hwaddr vxd_ring_word(uint32_t off, uint32_t i)
{
    return VXD_COMMS_BASE + off + i * 4;
}

/* the firmware's ready state: what the driver polls for after starting the mtx */
static void vxd_firmware_start(S5L8930VXDState *s)
{
    s->running = true;
    vxd_set(s, VXD_TO_FW_DESC, VXD_TO_FW_OFF << 16 | VXD_TO_FW_WORDS);
    vxd_set(s, VXD_TO_HOST_DESC, VXD_TO_HOST_OFF << 16 | VXD_TO_HOST_WORDS);
    vxd_set(s, VXD_FW_SIGNATURE, VXD_FW_SIGNATURE_VALUE);
}

static void vxd_firmware_stop(S5L8930VXDState *s)
{
    /* the driver may reuse the surfaces from here on */
    s5l8930_vxd_worker_drain(s, false);
    s->running = false;
    s->int_status = 0;
}

/*
 * posts one message to the to-host ring. the driver drains word by word with wrap around, so a
 * message may straddle the end. a full ring drops the message: the driver only needs one reply
 * per submission to wake up
 */
static void vxd_post(S5L8930VXDState *s, const uint32_t *words, uint32_t count)
{
    uint32_t rd = vxd_reg(s, VXD_TO_HOST_RD), wr = vxd_reg(s, VXD_TO_HOST_WR);
    uint32_t used, i;

    if (rd >= VXD_TO_HOST_WORDS || wr >= VXD_TO_HOST_WORDS) {
        qemu_log_mask(LOG_GUEST_ERROR, "s5l8930-vxd375: to-host ring indices %u/%u out of range\n",
                      rd, wr);
        s->replies_dropped++;
        return;
    }
    used = (wr + VXD_TO_HOST_WORDS - rd) % VXD_TO_HOST_WORDS;
    if (VXD_TO_HOST_WORDS - 1 - used < count) {
        s->replies_dropped++;
    } else {
        for (i = 0; i < count; i++) {
            vxd_set(s, vxd_ring_word(VXD_TO_HOST_OFF, wr), words[i]);
            wr = (wr + 1) % VXD_TO_HOST_WORDS;
        }
        vxd_set(s, VXD_TO_HOST_WR, wr);
    }
    s->int_status |= VXD_INT_MTX;
    vxd_update_irq(s);
}

static void vxd_complete(S5L8930VXDState *s, uint32_t fence)
{
    const uint32_t reply[3] = { 12 | VXD_MSG_COMPLETED << 8, fence, 0 };
    const uint32_t reply390 = 4 | VXD_MSG_COMPLETED << 8 | fence << 16;

    if (s->vxd390) {
        vxd_post(s, &reply390, 1);
    } else {
        vxd_post(s, reply, ARRAY_SIZE(reply));
    }
}

/* answers now, or once the pictures before it are in guest memory */
static void vxd_finish(S5L8930VXDState *s, uint32_t fence)
{
    if (!s5l8930_vxd_defer(s, fence)) {
        vxd_complete(s, fence);
    }
}

static void vxd_handle_message(S5L8930VXDState *s, const uint32_t *msg, uint32_t words)
{
    uint32_t id = VXD_MSG_ID(msg[0]);

    s->messages++;
    s5l8930_vxd_dump_message(s, msg, words);
    if (s->vxd390) {
        if (id == VXD_MSG_SETUP) {
            return;
        }
        if (id == VXD_MSG_RENDER) {
            s->renders++;
            s5l8930_vxd_render(s, msg, words);
        }
        vxd_finish(s, msg[0] >> 16);
        return;
    }
    switch (id) {
    case VXD_MSG_RENDER:
        s->renders++;
        s5l8930_vxd_render(s, msg, words);
        vxd_finish(s, words > 4 ? msg[4] : 0);
        break;
    case VXD_MSG_DEBLOCK:
        vxd_finish(s, words > 2 ? msg[2] : 0);
        break;
    default:
        qemu_log_mask(LOG_UNIMP, "s5l8930-vxd375: message id 0x%02x (%u bytes) completed unread\n", id,
                      VXD_MSG_SIZE(msg[0]));
        vxd_finish(s, 0);
        break;
    }
}

/* consumes every to-firmware message between the read and write indices */
static void vxd_kick(S5L8930VXDState *s)
{
    uint32_t rd = vxd_reg(s, VXD_TO_FW_RD), wr = vxd_reg(s, VXD_TO_FW_WR);
    uint32_t msg[VXD_MSG_MAX_WORDS];

    s->kicks++;
    if (!s->running) {
        qemu_log_mask(LOG_GUEST_ERROR, "s5l8930-vxd375: kick while the firmware is stopped\n");
        return;
    }
    if (rd >= VXD_TO_FW_WORDS || wr >= VXD_TO_FW_WORDS) {
        qemu_log_mask(LOG_GUEST_ERROR, "s5l8930-vxd375: to-firmware ring indices %u/%u out of range\n",
                      rd, wr);
        return;
    }
    while (rd != wr) {
        uint32_t header = vxd_reg(s, vxd_ring_word(VXD_TO_FW_OFF, rd));
        uint32_t words = DIV_ROUND_UP(VXD_MSG_SIZE(header), 4);
        uint32_t i;

        if (VXD_MSG_ID(header) == VXD_MSG_PADDING) {
            /* padding fills the ring to its end; the next message starts at the beginning */
            rd = 0;
            continue;
        }
        if (!words) {
            qemu_log_mask(LOG_GUEST_ERROR, "s5l8930-vxd375: empty message 0x%08x, ring dropped\n", header);
            rd = wr;
            break;
        }
        for (i = 0; i < words; i++) {
            msg[i] = vxd_reg(s, vxd_ring_word(VXD_TO_FW_OFF, rd));
            rd = (rd + 1) % VXD_TO_FW_WORDS;
        }
        vxd_handle_message(s, msg, words);
    }
    vxd_set(s, VXD_TO_FW_RD, rd);
    vxd_set(s, VXD_TO_FW_BATCH_RD, rd);
}

static uint64_t vxd_read(void *opaque, hwaddr offset, unsigned size)
{
    S5L8930VXDState *s = opaque;

    if (offset >= S5L8930_VXD_REG_SIZE) {
        qemu_log_mask(LOG_UNIMP, "s5l8930-vxd375: read 0x%05" HWADDR_PRIx "\n", offset);
        return 0;
    }
    switch (offset) {
    case VXD_INT_STATUS:
        return s->int_status;
    case VXD_MTX_DMA_DONE:
        /* the firmware upload finishes as soon as it is started */
        return vxd_reg(s, offset) | 1;
    default:
        return vxd_reg(s, offset);
    }
}

static void vxd_write(void *opaque, hwaddr offset, uint64_t value, unsigned size)
{
    S5L8930VXDState *s = opaque;

    if (offset >= S5L8930_VXD_REG_SIZE) {
        qemu_log_mask(LOG_UNIMP, "s5l8930-vxd375: write 0x%05" HWADDR_PRIx " = 0x%08" PRIx64 "\n",
                      offset, value);
        return;
    }
    switch (offset) {
    case VXD_MTX_ENABLE:
        vxd_set(s, offset, value);
        if (value & 1) {
            vxd_firmware_start(s);
        }
        break;
    case VXD_MTX_KICK:
        if (value & 1) {
            vxd_kick(s);
        }
        break;
    case VXD_MTX_REG_RW_REQ:
        /* mtx register accesses complete at once; reads return 0 */
        vxd_set(s, offset, value | VXD_MTX_REG_RW_DONE);
        break;
    case VXD_MTX_SOFT_RESET:
        if (value & 1) {
            vxd_firmware_stop(s);
            vxd_update_irq(s);
        }
        vxd_set(s, offset, 0);
        break;
    case VXD_DMA_COUNT:
        vxd_set(s, offset, value);
        if (value & VXD_DMA_COUNT_GO) {
            vxd_set(s, VXD_DMA_STATUS, vxd_reg(s, VXD_DMA_STATUS) | VXD_DMA_STATUS_DONE);
        }
        break;
    case VXD_CONTROL:
        /* the soft reset bit clears itself once the core is reset */
        if (value & VXD_CONTROL_RESET) {
            vxd_firmware_stop(s);
            vxd_update_irq(s);
        }
        vxd_set(s, offset, value & ~VXD_CONTROL_RESET);
        break;
    case VXD_INT_STATUS:
        break;
    case VXD_INT_CLEAR:
        s->int_status &= ~value;
        vxd_update_irq(s);
        break;
    case VXD_INT_ENABLE:
        vxd_set(s, offset, value);
        vxd_update_irq(s);
        break;
    default:
        vxd_set(s, offset, value);
        break;
    }
}

static const MemoryRegionOps vxd_ops = {
    .read = vxd_read,
    .write = vxd_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = {
        .min_access_size = 4,
        .max_access_size = 4,
    },
};

static void vxd_reset_hold(Object *obj, ResetType type)
{
    S5L8930VXDState *s = S5L8930_VXD(obj);

    memset(s->regs, 0, sizeof(s->regs));
    s->int_status = 0;
    s->running = false;
    s->kicks = 0;
    s->messages = 0;
    s->renders = 0;
    s->replies_dropped = 0;
    s->pictures = 0;
    s->decode_errors = 0;
    s->decode_us = 0;
    s5l8930_vxd_render_reset(s);
}

static void vxd_reset_exit(Object *obj, ResetType type)
{
    vxd_update_irq(S5L8930_VXD(obj));
}

static void vxd_init(Object *obj)
{
    S5L8930VXDState *s = S5L8930_VXD(obj);

    memory_region_init_io(&s->iomem, obj, &vxd_ops, s, TYPE_S5L8930_VXD, S5L8930_VXD_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->iomem);
    sysbus_init_irq(SYS_BUS_DEVICE(obj), &s->irq);
    object_property_add_uint32_ptr(obj, "kicks", &s->kicks, OBJ_PROP_FLAG_READ);
    object_property_add_uint32_ptr(obj, "messages", &s->messages, OBJ_PROP_FLAG_READ);
    object_property_add_uint32_ptr(obj, "renders", &s->renders, OBJ_PROP_FLAG_READ);
    object_property_add_uint32_ptr(obj, "replies-dropped", &s->replies_dropped, OBJ_PROP_FLAG_READ);
    object_property_add_uint32_ptr(obj, "pictures", &s->pictures, OBJ_PROP_FLAG_READ);
    object_property_add_uint32_ptr(obj, "decode-errors", &s->decode_errors, OBJ_PROP_FLAG_READ);
    object_property_add_uint64_ptr(obj, "decode-us", &s->decode_us, OBJ_PROP_FLAG_READ);
}

static void vxd_realize(DeviceState *dev, Error **errp)
{
    s5l8930_vxd_worker_start(S5L8930_VXD(dev), vxd_complete);
}

static void vxd_unrealize(DeviceState *dev)
{
    s5l8930_vxd_worker_stop(S5L8930_VXD(dev));
    s5l8930_vxd_dump_close(S5L8930_VXD(dev));
    s5l8930_vxd_render_reset(S5L8930_VXD(dev));
}

/* a snapshot has no room for work in progress, so it is finished and answered first */
static int vxd_pre_save(void *opaque)
{
    s5l8930_vxd_worker_drain(opaque, true);
    return 0;
}

static const VMStateDescription vxd_vmstate = {
    .name = TYPE_S5L8930_VXD,
    .version_id = 1,
    .minimum_version_id = 1,
    .pre_save = vxd_pre_save,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32_ARRAY(regs, S5L8930VXDState, S5L8930_VXD_REGS),
        VMSTATE_UINT32(int_status, S5L8930VXDState),
        VMSTATE_BOOL(running, S5L8930VXDState),
        VMSTATE_UINT32(kicks, S5L8930VXDState),
        VMSTATE_UINT32(messages, S5L8930VXDState),
        VMSTATE_UINT32(renders, S5L8930VXDState),
        VMSTATE_UINT32(replies_dropped, S5L8930VXDState),
        VMSTATE_END_OF_LIST()
    },
};

static const Property vxd_properties[] = {
    DEFINE_PROP_BOOL("vxd390", S5L8930VXDState, vxd390, false),
    DEFINE_PROP_STRING("dump", S5L8930VXDState, dump_path),
    /* bytes captured at each device address a message or its command buffer names */
    DEFINE_PROP_UINT32("dump-chase", S5L8930VXDState, dump_chase, 0x1000),
};

static void vxd_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    ResettableClass *rc = RESETTABLE_CLASS(klass);

    rc->phases.hold = vxd_reset_hold;
    rc->phases.exit = vxd_reset_exit;
    dc->vmsd = &vxd_vmstate;
    dc->realize = vxd_realize;
    dc->unrealize = vxd_unrealize;
    dc->user_creatable = false;
    device_class_set_props(dc, vxd_properties);
}

static const TypeInfo vxd_info = {
    .name = TYPE_S5L8930_VXD,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(S5L8930VXDState),
    .instance_init = vxd_init,
    .class_init = vxd_class_init,
};

static void vxd_register_types(void)
{
    type_register_static(&vxd_info);
}

type_init(vxd_register_types)
