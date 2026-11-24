/*
 * fourscore sdio card interface between the s5l8930 sdhci host and a card model
 *
 * the host decodes the command register and hands each command to the card with
 * its argument. a card that answers fills a 32 bit response (bits 39:8 of the 48
 * bit response, which is all an sdio card ever returns) and, for an io_rw_extended
 * (cmd53) command, latches the transfer so the following data phase knows its
 * function, address and direction. the data phase is moved in one piece: the host
 * pulls the whole read transfer right after the command and pushes the whole write
 * transfer once the last byte has arrived. the card's interrupt (dat1) is a gpio
 * output named "card-irq" that the host samples.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_ARM_S5L8930_SDIO_CARD_H
#define HW_ARM_S5L8930_SDIO_CARD_H

#include "qom/object.h"

#define TYPE_S5L8930_SDIO_CARD "s5l8930-sdio-card"

typedef struct S5L8930SDIOCardClass S5L8930SDIOCardClass;
DECLARE_CLASS_CHECKERS(S5L8930SDIOCardClass, S5L8930_SDIO_CARD, TYPE_S5L8930_SDIO_CARD)
#define S5L8930_SDIO_CARD(obj) INTERFACE_CHECK(Object, (obj), TYPE_S5L8930_SDIO_CARD)

/* the gpio output a card raises while it requests service */
#define S5L8930_SDIO_CARD_IRQ "card-irq"

struct S5L8930SDIOCardClass {
    InterfaceClass parent;

    /* returns false when the card does not respond (the host then reports a timeout) */
    bool (*command)(Object *card, uint8_t index, uint32_t arg, uint32_t *resp);
    /* data phase of the last cmd53 read: fill len bytes */
    void (*read_data)(Object *card, uint8_t *buf, size_t len);
    /* data phase of the last cmd53 write: consume len bytes */
    void (*write_data)(Object *card, const uint8_t *buf, size_t len);
};

#endif
