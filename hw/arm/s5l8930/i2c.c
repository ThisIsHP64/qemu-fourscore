/*
 * fourscore s5l8930 i2c controller
 *
 * apple's own register based i2c engine, derived from the iboot 1219.62.16
 * driver (controller table at iboot 0x3b180, transfer at 0x9608, irq at 0x9738).
 * all registers are byte wide:
 *   0x00 slave address (7 bit)    0x10 register sub address
 *   0x08 timing                   0x14 control
 *   0x0c status, write 1 clear    0x18 data byte count
 *   0x20 data fifo                0x24 command
 * command 5 writes the sub address followed by the queued data bytes; command 4
 * writes the sub address then reads count bytes back with a repeated start.
 * the engine finishes instantly and raises its irq; firmware never observes the
 * bus timing, only the completion and nak status bits. iboot polls bit 0 while the
 * ios AppleS5L8920XI2CController interrupt handler only accepts bit 4 as the end
 * of a transfer (bit 5 is a nak), so a successful transfer sets both.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "migration/vmstate.h"
#include "hw/core/irq.h"
#include "hw/core/qdev-properties.h"
#include "hw/arm/s5l8930/i2c.h"

#define I2C_ADDR      0x00
#define I2C_TIMING    0x08
#define I2C_STATUS    0x0c
#define I2C_SUBADDR   0x10
#define I2C_CONTROL   0x14
#define I2C_COUNT     0x18
#define I2C_DATA      0x20
#define I2C_COMMAND   0x24

#define CMD_READ      4
#define CMD_WRITE     5

#define STATUS_DONE   (1u << 0)
#define STATUS_XFER   (1u << 4)
#define STATUS_NAK    (1u << 5)
#define STATUS_EVENTS 0x37

static void i2c_update_irq(S5L8930I2CState *s)
{
    qemu_set_irq(s->irq, (s->status & STATUS_EVENTS) != 0);
}

/* bytes are a copy of the tx fifo for writes and the received bytes for reads */
static void i2c_log_transfer(S5L8930I2CState *s, uint8_t cmd, bool nak,
                             const uint8_t *data, uint32_t len)
{
    const char *name = object_get_canonical_path_component(OBJECT(s));
    g_autoptr(GString) bytes = g_string_new(NULL);

    for (uint32_t i = 0; i < len; i++) {
        g_string_append_printf(bytes, " %02x", data[i]);
    }
    qemu_log("%s: %s addr 0x%02x reg 0x%02x%s%s\n", name ? name : "i2c",
             cmd == CMD_WRITE ? "write" : "read ", s->addr, s->subaddr,
             nak ? " nak" : "", bytes->str);
}

static void i2c_execute(S5L8930I2CState *s, uint8_t cmd)
{
    uint8_t logged[S5L8930_I2C_FIFO_DEPTH];
    uint32_t nlogged = 0;
    bool nak;

    if (cmd != CMD_READ && cmd != CMD_WRITE) {
        qemu_log_mask(LOG_UNIMP, "s5l8930-i2c: unknown command %u\n", cmd);
        return;
    }
    fifo8_reset(&s->rx_fifo);
    nak = i2c_start_send(s->bus, s->addr) || i2c_send(s->bus, s->subaddr);
    if (!nak && cmd == CMD_WRITE) {
        while (!fifo8_is_empty(&s->tx_fifo) && !nak) {
            uint8_t b = fifo8_pop(&s->tx_fifo);

            logged[nlogged++] = b;
            nak = i2c_send(s->bus, b);
        }
    }
    if (!nak && cmd == CMD_READ && s->count) {
        nak = i2c_start_recv(s->bus, s->addr);
        for (unsigned i = 0; !nak && i < s->count && !fifo8_is_full(&s->rx_fifo); i++) {
            uint8_t b = i2c_recv(s->bus);

            logged[nlogged++] = b;
            fifo8_push(&s->rx_fifo, b);
        }
    }
    i2c_end_transfer(s->bus);
    if (s->debug) {
        i2c_log_transfer(s, cmd, nak, logged, nlogged);
    }
    fifo8_reset(&s->tx_fifo);
    s->status |= STATUS_DONE | (nak ? STATUS_NAK : STATUS_XFER);
    i2c_update_irq(s);
}

static uint64_t i2c_read(void *opaque, hwaddr offset, unsigned size)
{
    S5L8930I2CState *s = opaque;

    switch (offset) {
    case I2C_ADDR:
        return s->addr;
    case I2C_TIMING:
        return s->timing;
    case I2C_STATUS:
        return s->status;
    case I2C_SUBADDR:
        return s->subaddr;
    case I2C_CONTROL:
        return s->control;
    case I2C_COUNT:
        return s->count;
    case I2C_DATA:
        if (fifo8_is_empty(&s->rx_fifo)) {
            qemu_log_mask(LOG_GUEST_ERROR, "s5l8930-i2c: rx underflow\n");
            return 0xff;
        }
        return fifo8_pop(&s->rx_fifo);
    default:
        qemu_log_mask(LOG_GUEST_ERROR, "s5l8930-i2c: bad read 0x%" HWADDR_PRIx "\n",
                      offset);
        return 0;
    }
}

static void i2c_write(void *opaque, hwaddr offset, uint64_t value, unsigned size)
{
    S5L8930I2CState *s = opaque;
    uint8_t v = value;

    switch (offset) {
    case I2C_ADDR:
        s->addr = v & 0x7f;
        break;
    case I2C_TIMING:
        s->timing = v;
        break;
    case I2C_STATUS:
        s->status &= ~v;
        i2c_update_irq(s);
        break;
    case I2C_SUBADDR:
        s->subaddr = v;
        break;
    case I2C_CONTROL:
        s->control = v;
        break;
    case I2C_COUNT:
        s->count = v;
        break;
    case I2C_DATA:
        if (fifo8_is_full(&s->tx_fifo)) {
            qemu_log_mask(LOG_GUEST_ERROR, "s5l8930-i2c: tx overflow\n");
            break;
        }
        fifo8_push(&s->tx_fifo, v);
        break;
    case I2C_COMMAND:
        i2c_execute(s, v);
        break;
    default:
        qemu_log_mask(LOG_GUEST_ERROR, "s5l8930-i2c: bad write 0x%" HWADDR_PRIx "\n",
                      offset);
        break;
    }
}

static const MemoryRegionOps i2c_ops = {
    .read = i2c_read,
    .write = i2c_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = {
        .min_access_size = 1,
        .max_access_size = 4,
    },
};

static void i2c_reset_hold(Object *obj, ResetType type)
{
    S5L8930I2CState *s = S5L8930_I2C(obj);

    fifo8_reset(&s->rx_fifo);
    fifo8_reset(&s->tx_fifo);
    s->addr = 0;
    s->timing = 0;
    s->status = 0;
    s->subaddr = 0;
    s->control = 0;
    s->count = 0;
}

static void i2c_reset_exit(Object *obj, ResetType type)
{
    i2c_update_irq(S5L8930_I2C(obj));
}

static void i2c_init(Object *obj)
{
    S5L8930I2CState *s = S5L8930_I2C(obj);
    SysBusDevice *sbd = SYS_BUS_DEVICE(obj);

    memory_region_init_io(&s->iomem, obj, &i2c_ops, s, "s5l8930-i2c",
                          S5L8930_I2C_SIZE);
    sysbus_init_mmio(sbd, &s->iomem);
    sysbus_init_irq(sbd, &s->irq);
    s->bus = i2c_init_bus(DEVICE(obj), "i2c");
    fifo8_create(&s->rx_fifo, S5L8930_I2C_FIFO_DEPTH);
    fifo8_create(&s->tx_fifo, S5L8930_I2C_FIFO_DEPTH);
}

static void i2c_finalize(Object *obj)
{
    S5L8930I2CState *s = S5L8930_I2C(obj);

    fifo8_destroy(&s->rx_fifo);
    fifo8_destroy(&s->tx_fifo);
}

static const VMStateDescription i2c_vmstate = {
    .name = "s5l8930-i2c",
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_FIFO8(rx_fifo, S5L8930I2CState),
        VMSTATE_FIFO8(tx_fifo, S5L8930I2CState),
        VMSTATE_UINT8(addr, S5L8930I2CState),
        VMSTATE_UINT8(timing, S5L8930I2CState),
        VMSTATE_UINT8(status, S5L8930I2CState),
        VMSTATE_UINT8(subaddr, S5L8930I2CState),
        VMSTATE_UINT8(control, S5L8930I2CState),
        VMSTATE_UINT8(count, S5L8930I2CState),
        VMSTATE_END_OF_LIST()
    },
};

static const Property i2c_properties[] = {
    DEFINE_PROP_BOOL("debug", S5L8930I2CState, debug, false),
};

static void i2c_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    ResettableClass *rc = RESETTABLE_CLASS(klass);

    rc->phases.hold = i2c_reset_hold;
    rc->phases.exit = i2c_reset_exit;
    dc->vmsd = &i2c_vmstate;
    device_class_set_props(dc, i2c_properties);
    dc->user_creatable = false;
}

static const TypeInfo i2c_info = {
    .name = TYPE_S5L8930_I2C,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(S5L8930I2CState),
    .instance_init = i2c_init,
    .instance_finalize = i2c_finalize,
    .class_init = i2c_class_init,
};

static void i2c_register_types(void)
{
    type_register_static(&i2c_info);
}

type_init(i2c_register_types)
