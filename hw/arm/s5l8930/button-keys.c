/*
 * fourscore host keyboard to iphone 4 hardware buttons
 *
 * the host window has no buttons, so a few keys stand in for them. the five
 * outputs go to the gpio block's "button" inputs in the order home, hold
 * (power), volume up, volume down, ringer switch. home, power and the volume
 * rockers are momentary: the output follows the key. the ringer is a sliding
 * switch, so each key press flips it and holding the key changes nothing.
 *
 * the guest samples a button from a deferred handler, long after the interrupt,
 * so a tap that is released before the handler runs reads as no press at all.
 * a momentary output therefore stays pressed for at least min-hold-ms of
 * virtual time, however briefly the host key was down.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/module.h"
#include "qemu/timer.h"
#include "hw/core/qdev-properties.h"
#include "hw/core/irq.h"
#include "hw/core/qdev.h"
#include "hw/core/resettable.h"
#include "ui/input.h"
#include "standard-headers/linux/input-event-codes.h"

#define TYPE_BUTTON_KEYS "fourscore-button-keys"
OBJECT_DECLARE_SIMPLE_TYPE(ButtonKeysState, BUTTON_KEYS)

#define BUTTON_COUNT  5
#define BUTTON_RINGER 4

/* one momentary button: when it went down and the timer that ends a short tap */
typedef struct ButtonHold {
    ButtonKeysState *owner;
    int n;
    int64_t down_ns;
    bool down;
    QEMUTimer *release;
} ButtonHold;

struct ButtonKeysState {
    DeviceState parent_obj;

    qemu_irq out[BUTTON_COUNT];
    QemuInputHandlerState *handler;
    ButtonHold hold[BUTTON_RINGER];
    bool ringer_on;
    uint32_t min_hold_ms;
};

/* the button a linux key code stands for, or -1 */
static int button_for_key(unsigned int key)
{
    switch (key) {
    case KEY_HOME:
        return 0;
    case KEY_END:
        return 1;
    case KEY_PAGEUP:
        return 2;
    case KEY_PAGEDOWN:
        return 3;
    case KEY_R:
        return BUTTON_RINGER;
    default:
        return -1;
    }
}

static void button_release(void *opaque)
{
    ButtonHold *h = opaque;

    h->down = false;
    qemu_set_irq(h->owner->out[h->n], 0);
}

/* a momentary key went down or up; a quick tap is stretched to min-hold-ms */
static void button_momentary(ButtonKeysState *s, int n, bool down)
{
    ButtonHold *h = &s->hold[n];
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    int64_t end = h->down_ns + (int64_t)s->min_hold_ms * SCALE_MS;

    if (down) {
        /* a press during the stretched tail of the last one just extends it */
        timer_del(h->release);
        if (!h->down) {
            h->down_ns = now;
            h->down = true;
            qemu_set_irq(s->out[n], 1);
        }
        return;
    }
    if (!h->down) {
        return;
    }
    if (now >= end) {
        button_release(h);
    } else {
        timer_mod(h->release, end);
    }
}

static void button_keys_event(DeviceState *dev, QemuConsole *src,
                              QemuInputEvent *evt)
{
    ButtonKeysState *s = BUTTON_KEYS(dev);
    int n;

    if (evt->type != INPUT_EVENT_KIND_KEY) {
        return;
    }
    n = button_for_key(evt->key.key);
    if (n < 0) {
        return;
    }
    if (n == BUTTON_RINGER) {
        if (evt->key.down) {
            s->ringer_on = !s->ringer_on;
            qemu_set_irq(s->out[n], s->ringer_on);
        }
        return;
    }
    button_momentary(s, n, evt->key.down);
}

static const QemuInputHandler button_keys_handler = {
    .name = "fourscore buttons",
    .mask = INPUT_EVENT_MASK_KEY,
    .event = button_keys_event,
};

static void button_keys_realize(DeviceState *dev, Error **errp)
{
    ButtonKeysState *s = BUTTON_KEYS(dev);

    for (int n = 0; n < BUTTON_RINGER; n++) {
        s->hold[n].owner = s;
        s->hold[n].n = n;
        s->hold[n].release = timer_new_ns(QEMU_CLOCK_VIRTUAL, button_release,
                                          &s->hold[n]);
    }
    s->handler = qemu_input_handler_register(dev, &button_keys_handler);
}

static void button_keys_unrealize(DeviceState *dev)
{
    ButtonKeysState *s = BUTTON_KEYS(dev);

    qemu_input_handler_unregister(s->handler);
    for (int n = 0; n < BUTTON_RINGER; n++) {
        timer_free(s->hold[n].release);
    }
}

/* the gpio block releases every button on reset, so the switch must agree */
static void button_keys_reset_hold(Object *obj, ResetType type)
{
    ButtonKeysState *s = BUTTON_KEYS(obj);

    s->ringer_on = false;
    for (int n = 0; n < BUTTON_RINGER; n++) {
        s->hold[n].down = false;
        timer_del(s->hold[n].release);
    }
}

static void button_keys_init(Object *obj)
{
    ButtonKeysState *s = BUTTON_KEYS(obj);

    qdev_init_gpio_out_named(DEVICE(obj), s->out, "button", BUTTON_COUNT);
}

static const Property button_keys_properties[] = {
    DEFINE_PROP_UINT32("min-hold-ms", ButtonKeysState, min_hold_ms, 500),
};

static void button_keys_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    dc->realize = button_keys_realize;
    dc->unrealize = button_keys_unrealize;
    RESETTABLE_CLASS(klass)->phases.hold = button_keys_reset_hold;
    device_class_set_props(dc, button_keys_properties);
    dc->user_creatable = false;
}

static const TypeInfo button_keys_info = {
    .name = TYPE_BUTTON_KEYS,
    .parent = TYPE_DEVICE,
    .instance_size = sizeof(ButtonKeysState),
    .instance_init = button_keys_init,
    .class_init = button_keys_class_init,
};

static void button_keys_register_types(void)
{
    type_register_static(&button_keys_info);
}

type_init(button_keys_register_types)
