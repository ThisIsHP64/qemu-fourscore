/*
 * fourscore s5l8930 uart
 *
 * the apple uart keeps the samsung register layout but not its interrupt scheme.
 * the ios driver never touches uintp, it reads utrstat and acknowledges by writing
 * one to the flag bits there:
 *   0x00 ulcon  0x04 ucon  0x08 ufcon  0x0c umcon  0x18 ufstat  0x20 utxh  0x24 urxh
 *   0x10 utrstat  bit 0 rx data, bit 1 tx buffer empty, bit 2 transmitter empty,
 *                 bit 4 rx threshold, bit 5 tx threshold, bit 9 rx timeout (flags are
 *                 sticky and write one to clear)
 *   ucon  bit 9 rx timeout enable, bit 12 rx threshold enable, bit 13 tx threshold enable
 * a flag only reaches the interrupt line while its ucon enable bit is set. the stock
 * exynos model drove the line from uintp instead, which the driver never clears, so an
 * unmasked port (the baseband uart) raised an interrupt storm from the first moment.
 *
 * the shifter is instantaneous: transmitted bytes go straight to the chardev, which
 * makes the tx threshold condition permanently true, so a tx threshold flag is raised
 * on every byte written and whenever the driver enables it. the receive threshold is
 * one byte, the driver only ever drains the fifo from the handler.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "hw/core/irq.h"
#include "hw/core/qdev-properties.h"
#include "hw/core/qdev-properties-system.h"
#include "migration/vmstate.h"
#include "hw/arm/s5l8930/uart.h"

#define UART_UCON       0x04
#define UART_UFCON      0x08
#define UART_UTRSTAT    0x10
#define UART_UFSTAT     0x18
#define UART_UTXH       0x20
#define UART_URXH       0x24

#define UCON_RXTO_ENA       (1u << 9)
#define UCON_RXTHRESH_ENA   (1u << 12)
#define UCON_TXTHRESH_ENA   (1u << 13)

#define UFCON_RX_RESET      (1u << 1)
#define UFCON_TX_RESET      (1u << 2)

#define UTRSTAT_RX_READY    (1u << 0)
#define UTRSTAT_TX_BUF_EMPTY (1u << 1)
#define UTRSTAT_TX_EMPTY    (1u << 2)
#define UTRSTAT_RXTHRESH    (1u << 4)
#define UTRSTAT_TXTHRESH    (1u << 5)
#define UTRSTAT_RXTO        (1u << 9)
#define UTRSTAT_FLAGS       0x3f8u

#define UFSTAT_RXCOUNT_MASK 0xfu
#define UFSTAT_RXFULL       (1u << 8)

static void uart_update_irq(S5L8930UARTState *s)
{
    uint32_t ucon = s->regs[UART_UCON / 4];
    bool raise = ((s->events & UTRSTAT_RXTHRESH) && (ucon & UCON_RXTHRESH_ENA)) ||
                 ((s->events & UTRSTAT_RXTO) && (ucon & UCON_RXTO_ENA)) ||
                 ((s->events & UTRSTAT_TXTHRESH) && (ucon & UCON_TXTHRESH_ENA));

    qemu_set_irq(s->irq, raise);
}

static uint64_t uart_read(void *opaque, hwaddr offset, unsigned size)
{
    S5L8930UARTState *s = opaque;
    uint32_t ret;

    switch (offset) {
    case UART_UTRSTAT:
        ret = UTRSTAT_TX_BUF_EMPTY | UTRSTAT_TX_EMPTY | s->events;
        if (s->rx_count) {
            ret |= UTRSTAT_RX_READY;
        }
        return ret;
    case UART_UFSTAT:
        ret = s->rx_count & UFSTAT_RXCOUNT_MASK;
        if (s->rx_count == S5L8930_UART_FIFO_DEPTH) {
            ret |= UFSTAT_RXFULL;
        }
        return ret;
    case UART_UTXH:
        return 0;
    case UART_URXH:
        ret = 0;
        if (s->rx_count) {
            ret = s->rx_fifo[0];
            s->rx_count--;
            memmove(s->rx_fifo, s->rx_fifo + 1, s->rx_count);
        }
        return ret;
    default:
        return s->regs[offset / 4];
    }
}

static void uart_write(void *opaque, hwaddr offset, uint64_t value, unsigned size)
{
    S5L8930UARTState *s = opaque;
    uint32_t v = value;

    switch (offset) {
    case UART_UCON:
        /* the threshold is a level condition, so enabling it with an empty fifo raises it at once */
        if ((v & UCON_TXTHRESH_ENA) && !(s->regs[UART_UCON / 4] & UCON_TXTHRESH_ENA)) {
            s->events |= UTRSTAT_TXTHRESH;
        }
        s->regs[UART_UCON / 4] = v;
        break;
    case UART_UFCON:
        /* the two reset bits self clear */
        if (v & UFCON_RX_RESET) {
            s->rx_count = 0;
        }
        s->regs[UART_UFCON / 4] = v & ~(UFCON_RX_RESET | UFCON_TX_RESET);
        break;
    case UART_UTRSTAT:
        s->events &= ~(v & UTRSTAT_FLAGS);
        break;
    case UART_UFSTAT:
    case UART_URXH:
        break;
    case UART_UTXH: {
        uint8_t ch = v;

        qemu_chr_fe_write_all(&s->chr, &ch, 1);
        if (s->regs[UART_UCON / 4] & UCON_TXTHRESH_ENA) {
            s->events |= UTRSTAT_TXTHRESH;
        }
        break;
    }
    default:
        s->regs[offset / 4] = v;
        break;
    }
    uart_update_irq(s);
}

static const MemoryRegionOps uart_ops = {
    .read = uart_read,
    .write = uart_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = {
        .min_access_size = 1,
        .max_access_size = 4,
    },
    .impl = {
        .min_access_size = 4,
        .max_access_size = 4,
    },
};

static int uart_can_receive(void *opaque)
{
    S5L8930UARTState *s = opaque;

    return S5L8930_UART_FIFO_DEPTH - s->rx_count;
}

static void uart_receive(void *opaque, const uint8_t *buf, int size)
{
    S5L8930UARTState *s = opaque;

    for (int i = 0; i < size && s->rx_count < S5L8930_UART_FIFO_DEPTH; i++) {
        s->rx_fifo[s->rx_count++] = buf[i];
    }
    s->events |= UTRSTAT_RXTHRESH | UTRSTAT_RXTO;
    uart_update_irq(s);
}

static void uart_reset_hold(Object *obj, ResetType type)
{
    S5L8930UARTState *s = S5L8930_UART(obj);

    memset(s->regs, 0, sizeof(s->regs));
    memset(s->rx_fifo, 0, sizeof(s->rx_fifo));
    s->events = 0;
    s->rx_count = 0;
}

static void uart_reset_exit(Object *obj, ResetType type)
{
    uart_update_irq(S5L8930_UART(obj));
}

static void uart_realize(DeviceState *dev, Error **errp)
{
    S5L8930UARTState *s = S5L8930_UART(dev);

    qemu_chr_fe_set_handlers(&s->chr, uart_can_receive, uart_receive, NULL, NULL,
                             s, NULL, true);
}

static void uart_init(Object *obj)
{
    S5L8930UARTState *s = S5L8930_UART(obj);
    SysBusDevice *sbd = SYS_BUS_DEVICE(obj);

    memory_region_init_io(&s->iomem, obj, &uart_ops, s, "s5l8930-uart",
                          S5L8930_UART_SIZE);
    sysbus_init_mmio(sbd, &s->iomem);
    sysbus_init_irq(sbd, &s->irq);
}

static const Property uart_properties[] = {
    DEFINE_PROP_CHR("chardev", S5L8930UARTState, chr),
    DEFINE_PROP_UINT32("channel", S5L8930UARTState, channel, 0),
};

static const VMStateDescription uart_vmstate = {
    .name = "s5l8930-uart",
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32_ARRAY(regs, S5L8930UARTState, S5L8930_UART_NUM_REGS),
        VMSTATE_UINT32(events, S5L8930UARTState),
        VMSTATE_UINT8_ARRAY(rx_fifo, S5L8930UARTState, S5L8930_UART_FIFO_DEPTH),
        VMSTATE_UINT32(rx_count, S5L8930UARTState),
        VMSTATE_END_OF_LIST()
    },
};

static void uart_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    ResettableClass *rc = RESETTABLE_CLASS(klass);

    rc->phases.hold = uart_reset_hold;
    rc->phases.exit = uart_reset_exit;
    dc->realize = uart_realize;
    dc->vmsd = &uart_vmstate;
    device_class_set_props(dc, uart_properties);
    dc->user_creatable = false;
}

static const TypeInfo uart_info = {
    .name = TYPE_S5L8930_UART,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(S5L8930UARTState),
    .instance_init = uart_init,
    .class_init = uart_class_init,
};

static void uart_register_types(void)
{
    type_register_static(&uart_info);
}

type_init(uart_register_types)
