/*
 * fourscore s5l8950x i2c controller
 *
 * the block came to apple with pa semi and first appeared in the s5l8940x. the registers are the ones
 * AppleS5L8940XI2C uses in ios 7.0.6 (kext at 0x8094a000):
 *   0x00 transmit fifo   bits 7:0 data, bit 8 start, bit 9 stop, bit 10 read: data is a byte count
 *   0x04 receive fifo    bits 7:0 data, bit 8 set when the fifo was empty
 *   0x08 fifo levels     bits 7:0 transmit, bits 15:8 receive
 *   0x10 reset           bit 31 clears both fifos
 *   0x14 status          write 1 to clear: bit 27 transfer ended, bit 21 no acknowledge, bit 20 bytes
 *                        received; bit 28 reads as a transfer in progress
 *   0x18 interrupt mask  status bits that raise the interrupt
 *   0x1c control         bits 7:0 clock divider, bit 9 and bit 10 clear the transmit and receive fifos
 *   0x2c read count      bits 15:8 bytes to receive before status bit 20 rises
 *   0x38 filter          stored only
 * a read is a write of the register number, a second start with the read address, and a count with the
 * read and stop bits. every word acts on the bus as it is queued, so the transmit fifo never holds
 * anything and no transfer is ever seen in progress.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "hw/arm/s5l8950/i2c.h"
#include "hw/core/irq.h"
#include "migration/vmstate.h"

#define I2C_TXFIFO       0x00
#define I2C_RXFIFO       0x04
#define I2C_LEVELS       0x08
#define I2C_RESET        0x10
#define I2C_STATUS       0x14
#define I2C_IRQ_MASK     0x18
#define I2C_CONTROL      0x1c
#define I2C_READ_COUNT   0x2c
#define I2C_FILTER       0x38

#define TX_START         (1u << 8)
#define TX_STOP          (1u << 9)
#define TX_READ          (1u << 10)
#define RX_EMPTY         (1u << 8)
#define RESET_FIFOS      (1u << 31)
#define STATUS_ENDED     (1u << 27)
#define STATUS_NAK       (1u << 21)
#define STATUS_RECEIVED  (1u << 20)
#define CONTROL_TX_CLEAR (1u << 9)
#define CONTROL_RX_CLEAR (1u << 10)

static void i2c_update_irq(S5L8950I2CState *s)
{
    qemu_set_irq(s->irq, (s->status & s->irq_mask) != 0);
}

/* the driver queues a read before it sets the count, so both the data and the count can complete it */
static void i2c_check_received(S5L8950I2CState *s)
{
    if (!fifo8_is_empty(&s->rx_fifo) &&
        fifo8_num_used(&s->rx_fifo) >= extract32(s->read_count, 8, 8)) {
        s->status |= STATUS_RECEIVED;
    }
}

static void i2c_receive(S5L8950I2CState *s, unsigned count)
{
    for (unsigned i = 0; i < count; i++) {
        if (fifo8_is_full(&s->rx_fifo)) {
            qemu_log_mask(LOG_GUEST_ERROR, "s5l8950-i2c: rx overflow\n");
            return;
        }
        fifo8_push(&s->rx_fifo, i2c_recv(s->bus));
    }
    i2c_check_received(s);
}

static void i2c_transmit(S5L8950I2CState *s, uint32_t word)
{
    uint8_t data = word;

    if (word & TX_START) {
        s->nak = i2c_start_transfer(s->bus, data >> 1, data & 1);
        if (s->nak) {
            s->status |= STATUS_NAK;
        }
    } else if (!i2c_bus_busy(s->bus)) {
        /* what follows a missing part up to the stop goes nowhere */
        if (!s->nak) {
            qemu_log_mask(LOG_GUEST_ERROR, "s5l8950-i2c: 0x%x queued without a start\n", word);
        }
    } else if (word & TX_READ) {
        i2c_receive(s, data);
    } else if (i2c_send(s->bus, data)) {
        s->status |= STATUS_NAK;
    }
    if (word & TX_STOP) {
        i2c_end_transfer(s->bus);
        s->nak = false;
        s->status |= STATUS_ENDED;
    }
    i2c_update_irq(s);
}

static uint64_t i2c_read(void *opaque, hwaddr offset, unsigned size)
{
    S5L8950I2CState *s = opaque;

    switch (offset) {
    case I2C_RXFIFO:
        return fifo8_is_empty(&s->rx_fifo) ? RX_EMPTY : fifo8_pop(&s->rx_fifo);
    case I2C_LEVELS:
        return MIN(fifo8_num_used(&s->rx_fifo), 0xff) << 8;
    case I2C_RESET:
        return 0;
    case I2C_STATUS:
        return s->status;
    case I2C_IRQ_MASK:
        return s->irq_mask;
    case I2C_CONTROL:
        return s->control;
    case I2C_READ_COUNT:
        return s->read_count;
    case I2C_FILTER:
        return s->filter;
    default:
        qemu_log_mask(LOG_UNIMP, "s5l8950-i2c: read 0x%" HWADDR_PRIx "\n", offset);
        return 0;
    }
}

static void i2c_write(void *opaque, hwaddr offset, uint64_t value, unsigned size)
{
    S5L8950I2CState *s = opaque;

    switch (offset) {
    case I2C_TXFIFO:
        i2c_transmit(s, value);
        break;
    case I2C_RESET:
        if (value & RESET_FIFOS) {
            fifo8_reset(&s->rx_fifo);
        }
        break;
    case I2C_STATUS:
        s->status &= ~value;
        i2c_update_irq(s);
        break;
    case I2C_IRQ_MASK:
        s->irq_mask = value;
        i2c_update_irq(s);
        break;
    case I2C_CONTROL:
        if (value & CONTROL_RX_CLEAR) {
            fifo8_reset(&s->rx_fifo);
        }
        s->control = value & ~(CONTROL_TX_CLEAR | CONTROL_RX_CLEAR);
        break;
    case I2C_READ_COUNT:
        s->read_count = value;
        i2c_check_received(s);
        i2c_update_irq(s);
        break;
    case I2C_FILTER:
        s->filter = value;
        break;
    default:
        qemu_log_mask(LOG_UNIMP, "s5l8950-i2c: write 0x%" HWADDR_PRIx " = 0x%08x\n", offset,
                      (uint32_t)value);
        break;
    }
}

static const MemoryRegionOps i2c_ops = {
    .read = i2c_read,
    .write = i2c_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};

static void i2c_reset_hold(Object *obj, ResetType type)
{
    S5L8950I2CState *s = S5L8950_I2C(obj);

    fifo8_reset(&s->rx_fifo);
    s->status = 0;
    s->irq_mask = 0;
    s->control = 0;
    s->read_count = 0;
    s->filter = 0;
    s->nak = false;
}

static void i2c_reset_exit(Object *obj, ResetType type)
{
    i2c_update_irq(S5L8950_I2C(obj));
}

static void i2c_init(Object *obj)
{
    S5L8950I2CState *s = S5L8950_I2C(obj);
    SysBusDevice *sbd = SYS_BUS_DEVICE(obj);

    memory_region_init_io(&s->iomem, obj, &i2c_ops, s, TYPE_S5L8950_I2C, S5L8950_I2C_SIZE);
    sysbus_init_mmio(sbd, &s->iomem);
    sysbus_init_irq(sbd, &s->irq);
    s->bus = i2c_init_bus(DEVICE(obj), "i2c");
    fifo8_create(&s->rx_fifo, S5L8950_I2C_FIFO_DEPTH);
}

static void i2c_finalize(Object *obj)
{
    fifo8_destroy(&S5L8950_I2C(obj)->rx_fifo);
}

static const VMStateDescription i2c_vmstate = {
    .name = TYPE_S5L8950_I2C,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_FIFO8(rx_fifo, S5L8950I2CState),
        VMSTATE_UINT32(status, S5L8950I2CState),
        VMSTATE_UINT32(irq_mask, S5L8950I2CState),
        VMSTATE_UINT32(control, S5L8950I2CState),
        VMSTATE_UINT32(read_count, S5L8950I2CState),
        VMSTATE_UINT32(filter, S5L8950I2CState),
        VMSTATE_BOOL(nak, S5L8950I2CState),
        VMSTATE_END_OF_LIST()
    },
};

static void i2c_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    ResettableClass *rc = RESETTABLE_CLASS(klass);

    rc->phases.hold = i2c_reset_hold;
    rc->phases.exit = i2c_reset_exit;
    dc->vmsd = &i2c_vmstate;
    dc->user_creatable = false;
}

static const TypeInfo i2c_info = {
    .name = TYPE_S5L8950_I2C,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(S5L8950I2CState),
    .instance_init = i2c_init,
    .instance_finalize = i2c_finalize,
    .class_init = i2c_class_init,
};

static void i2c_register_types(void)
{
    type_register_static(&i2c_info);
}

type_init(i2c_register_types)
