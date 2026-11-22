/*
 * fourscore s5l8930 spi controller
 *
 * register semantics come from the securerom spi driver (table at rom 0xa608 and
 * its interrupt handler at 0x23e4):
 *   0x00 ctrl    bit 0 starts the transfer, bit 2 flushes tx, bit 3 flushes rx
 *   0x04 setup   bit 7 rx irq enable, bit 8 completion irq enable, bit 21 tx irq enable
 *   0x08 status  bit 1 tx drained, bit 22 receive count reached, bits 10:6 tx level,
 *                bits 15:11 rx level; event bits are write one to clear
 *   0x0c pin     bit 1 drives chip select (high deselects)
 *   0x10 txdata, 0x20 rxdata, 0x30 clock divider, 0x34 receive only byte count
 *
 * the shift register is modelled as instantaneous: bytes move the moment they are
 * queued, which is invisible to firmware because it only ever waits on irqs or
 * fifo levels. during a transmit the bytes clocked back in are dropped, matching
 * the rom which flushes rx before every receive phase.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "migration/vmstate.h"
#include "hw/core/irq.h"
#include "hw/arm/s5l8930/spi.h"

#define SPI_CTRL        0x00
#define SPI_SETUP       0x04
#define SPI_STATUS      0x08
#define SPI_PIN         0x0c
#define SPI_TXDATA      0x10
#define SPI_RXDATA      0x20
#define SPI_CLKDIV      0x30
#define SPI_RXCOUNT     0x34
#define SPI_MISC_BASE   0x38
#define SPI_MISC_END    0x50

#define CTRL_START          (1u << 0)
#define CTRL_FLUSH_TX       (1u << 2)
#define CTRL_FLUSH_RX       (1u << 3)
#define SETUP_RX_IRQ        (1u << 7)
#define SETUP_DONE_IRQ      (1u << 8)
#define SETUP_TX_IRQ        (1u << 21)
#define STATUS_TX_DRAINED   (1u << 1)
#define STATUS_RX_DONE      (1u << 22)
#define STATUS_EVENTS       (STATUS_TX_DRAINED | STATUS_RX_DONE)
#define PIN_CS_HIGH         (1u << 1)

static uint32_t spi_status(S5L8930SPIState *s)
{
    return s->status |
           (fifo8_num_used(&s->tx_fifo) << 6) |
           (fifo8_num_used(&s->rx_fifo) << 11);
}

static void spi_update_irq(S5L8930SPIState *s)
{
    bool level = false;

    level |= (s->setup & SETUP_TX_IRQ) && (s->status & STATUS_TX_DRAINED);
    level |= (s->setup & SETUP_RX_IRQ) && !fifo8_is_empty(&s->rx_fifo);
    level |= (s->setup & SETUP_DONE_IRQ) && (s->status & STATUS_EVENTS);
    qemu_set_irq(s->irq, level);
}

/* miso is pulled up on the board, so a transfer with no slave selected reads 0xff */
static uint8_t spi_shift(S5L8930SPIState *s, uint8_t out)
{
    if (QTAILQ_EMPTY(&BUS(s->bus)->children)) {
        return 0xff;
    }
    return ssi_transfer(s->bus, out);
}

static void spi_run(S5L8930SPIState *s)
{
    if (!(s->ctrl & CTRL_START)) {
        return;
    }
    while (!fifo8_is_empty(&s->tx_fifo)) {
        spi_shift(s, fifo8_pop(&s->tx_fifo));
    }
    s->status |= STATUS_TX_DRAINED;
    /* a receive only transfer clocks out dummy bytes until the count is met or rx is full */
    while (s->rx_count && !fifo8_is_full(&s->rx_fifo)) {
        fifo8_push(&s->rx_fifo, spi_shift(s, 0xff));
        if (--s->rx_count == 0) {
            s->status |= STATUS_RX_DONE;
        }
    }
    spi_update_irq(s);
}

static uint64_t spi_read(void *opaque, hwaddr offset, unsigned size)
{
    S5L8930SPIState *s = opaque;
    uint64_t ret;

    switch (offset) {
    case SPI_CTRL:
        return s->ctrl;
    case SPI_SETUP:
        return s->setup;
    case SPI_STATUS:
        return spi_status(s);
    case SPI_PIN:
        return s->pin;
    case SPI_RXDATA:
        if (fifo8_is_empty(&s->rx_fifo)) {
            qemu_log_mask(LOG_GUEST_ERROR, "s5l8930-spi: rx underflow\n");
            return 0;
        }
        ret = fifo8_pop(&s->rx_fifo);
        /* draining rx frees space, so a pending receive can continue */
        spi_run(s);
        spi_update_irq(s);
        return ret;
    case SPI_CLKDIV:
        return s->clkdiv;
    case SPI_RXCOUNT:
        return s->rx_count;
    default:
        if (offset >= SPI_MISC_BASE && offset < SPI_MISC_END) {
            return s->regs_misc[(offset - SPI_MISC_BASE) / 4];
        }
        qemu_log_mask(LOG_GUEST_ERROR, "s5l8930-spi: bad read 0x%" HWADDR_PRIx "\n",
                      offset);
        return 0;
    }
}

static void spi_write(void *opaque, hwaddr offset, uint64_t value, unsigned size)
{
    S5L8930SPIState *s = opaque;
    uint32_t v = value;

    switch (offset) {
    case SPI_CTRL:
        if (v & CTRL_FLUSH_TX) {
            fifo8_reset(&s->tx_fifo);
        }
        if (v & CTRL_FLUSH_RX) {
            fifo8_reset(&s->rx_fifo);
        }
        s->ctrl = v & CTRL_START;
        spi_run(s);
        break;
    case SPI_SETUP:
        s->setup = v;
        break;
    case SPI_STATUS:
        s->status &= ~(v & STATUS_EVENTS);
        break;
    case SPI_PIN:
        s->pin = v;
        qemu_set_irq(s->cs_line, !!(v & PIN_CS_HIGH));
        break;
    case SPI_TXDATA:
        if (fifo8_is_full(&s->tx_fifo)) {
            qemu_log_mask(LOG_GUEST_ERROR, "s5l8930-spi: tx overflow\n");
            break;
        }
        fifo8_push(&s->tx_fifo, v);
        s->status &= ~STATUS_TX_DRAINED;
        spi_run(s);
        break;
    case SPI_CLKDIV:
        s->clkdiv = v;
        break;
    case SPI_RXCOUNT:
        s->rx_count = v;
        if (v) {
            s->status &= ~STATUS_RX_DONE;
        }
        spi_run(s);
        break;
    default:
        if (offset >= SPI_MISC_BASE && offset < SPI_MISC_END) {
            s->regs_misc[(offset - SPI_MISC_BASE) / 4] = v;
            break;
        }
        qemu_log_mask(LOG_GUEST_ERROR, "s5l8930-spi: bad write 0x%" HWADDR_PRIx "\n",
                      offset);
        return;
    }
    spi_update_irq(s);
}

static const MemoryRegionOps spi_ops = {
    .read = spi_read,
    .write = spi_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = {
        .min_access_size = 4,
        .max_access_size = 4,
    },
};

static void spi_reset_hold(Object *obj, ResetType type)
{
    S5L8930SPIState *s = S5L8930_SPI(obj);

    fifo8_reset(&s->tx_fifo);
    fifo8_reset(&s->rx_fifo);
    s->ctrl = 0;
    s->setup = 0;
    s->status = 0;
    s->pin = PIN_CS_HIGH;
    s->clkdiv = 0;
    s->rx_count = 0;
    memset(s->regs_misc, 0, sizeof(s->regs_misc));
}

static void spi_reset_exit(Object *obj, ResetType type)
{
    S5L8930SPIState *s = S5L8930_SPI(obj);

    qemu_set_irq(s->cs_line, 1);
    spi_update_irq(s);
}

static void spi_init(Object *obj)
{
    S5L8930SPIState *s = S5L8930_SPI(obj);
    SysBusDevice *sbd = SYS_BUS_DEVICE(obj);

    memory_region_init_io(&s->iomem, obj, &spi_ops, s, "s5l8930-spi",
                          S5L8930_SPI_SIZE);
    sysbus_init_mmio(sbd, &s->iomem);
    sysbus_init_irq(sbd, &s->irq);
    /* chip select is exported as gpio out 0 so a flash or touch controller can be wired to it */
    qdev_init_gpio_out(DEVICE(obj), &s->cs_line, 1);
    s->bus = ssi_create_bus(DEVICE(obj), "ssi");
    fifo8_create(&s->tx_fifo, S5L8930_SPI_FIFO_DEPTH);
    fifo8_create(&s->rx_fifo, S5L8930_SPI_FIFO_DEPTH);
}

static void spi_finalize(Object *obj)
{
    S5L8930SPIState *s = S5L8930_SPI(obj);

    fifo8_destroy(&s->tx_fifo);
    fifo8_destroy(&s->rx_fifo);
}

static const VMStateDescription spi_vmstate = {
    .name = "s5l8930-spi",
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_FIFO8(tx_fifo, S5L8930SPIState),
        VMSTATE_FIFO8(rx_fifo, S5L8930SPIState),
        VMSTATE_UINT32(ctrl, S5L8930SPIState),
        VMSTATE_UINT32(setup, S5L8930SPIState),
        VMSTATE_UINT32(status, S5L8930SPIState),
        VMSTATE_UINT32(pin, S5L8930SPIState),
        VMSTATE_UINT32(clkdiv, S5L8930SPIState),
        VMSTATE_UINT32(rx_count, S5L8930SPIState),
        VMSTATE_UINT32_ARRAY(regs_misc, S5L8930SPIState, 6),
        VMSTATE_END_OF_LIST()
    },
};

static void spi_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    ResettableClass *rc = RESETTABLE_CLASS(klass);

    rc->phases.hold = spi_reset_hold;
    rc->phases.exit = spi_reset_exit;
    dc->vmsd = &spi_vmstate;
    dc->user_creatable = false;
}

static const TypeInfo spi_info = {
    .name = TYPE_S5L8930_SPI,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(S5L8930SPIState),
    .instance_init = spi_init,
    .instance_finalize = spi_finalize,
    .class_init = spi_class_init,
};

static void spi_register_types(void)
{
    type_register_static(&spi_info);
}

type_init(spi_register_types)
