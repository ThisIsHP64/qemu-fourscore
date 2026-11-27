/*
 * fourscore device frame: host pointer to touch panel and hardware buttons
 *
 * the console shows a picture of the phone (skin-layout.c) with the panel
 * inside it, and this device owns the host pointer. a left press decides what
 * the whole press drives, from where it went down:
 *   - on the panel it is a finger; while held it follows the pointer, clamped to
 *     the panel edges so a swipe that leaves the panel keeps its finger
 *   - on a drawn button it presses that button until the mouse is let go; the
 *     ringer is a sliding switch, so each press flips it instead
 *   - anywhere else on the frame it does nothing until it is let go
 * the input layer gives each event kind to one handler only, which is why touch
 * and buttons share this one instead of listening each for themselves.
 *
 * the device can be turned in 90 degree steps with the r (clockwise) and l
 * (counter clockwise) keys or the "rotation" property. the whole window turns,
 * so the pointer is mapped back onto the upright frame before any of the above,
 * and the accelerometer is told where gravity now points; ios then rotates its
 * interface on its own, exactly as for a real phone turned in the hand. the
 * keys are free because the machine has no keyboard for the guest.
 *
 * the five button outputs go to the gpio block's "button" inputs in the order
 * home, hold (power), volume up, volume down, ringer switch. the guest samples a
 * button from a deferred handler, long after the interrupt, so a click that is
 * released before the handler runs would read as no press at all. a momentary
 * output therefore stays pressed for at least min-hold-ms of virtual time.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/module.h"
#include "qapi/error.h"
#include "hw/core/qdev-properties.h"
#include "hw/core/irq.h"
#include "hw/core/resettable.h"
#include "qapi/visitor.h"
#include "standard-headers/linux/input-event-codes.h"
#include "hw/arm/s5l8930/displaypipe.h"
#include "hw/arm/s5l8930/lis331dlh.h"
#include "hw/arm/s5l8930/multitouch-n1.h"
#include "hw/arm/s5l8930/skin.h"

const SkinLayout *fourscore_skin_layout(FourscoreSkinState *s)
{
    return &s->layout;
}

static void skin_button_release(void *opaque)
{
    SkinHold *h = opaque;

    h->down = false;
    qemu_set_irq(h->owner->out[h->n], 0);
}

/* a momentary button went down or up; a quick click is stretched to min-hold-ms */
static void skin_momentary(FourscoreSkinState *s, int n, bool down)
{
    SkinHold *h = &s->hold[n];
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
        skin_button_release(h);
    } else {
        timer_mod(h->release, end);
    }
}

/* the pointer in frame pixels, from the input layer's absolute range over the whole frame */
static void skin_frame_point(FourscoreSkinState *s, int *x, int *y)
{
    *x = MIN((int64_t)s->ptr_x * s->layout.width / INPUT_EVENT_ABS_MAX, s->layout.width - 1);
    *y = MIN((int64_t)s->ptr_y * s->layout.height / INPUT_EVENT_ABS_MAX, s->layout.height - 1);
}

/* one pointer axis rescaled from the frame onto the panel, clamped to its edges */
static int skin_panel_axis(int value, int frame_side, int screen_at, int screen_side)
{
    int64_t v = ((int64_t)value * frame_side - (int64_t)screen_at * INPUT_EVENT_ABS_MAX) /
                screen_side;

    return MIN(MAX(v, INPUT_EVENT_ABS_MIN), INPUT_EVENT_ABS_MAX);
}

static void skin_touch_move(FourscoreSkinState *s)
{
    const SkinRect *r = &s->layout.screen;

    multitouch_n1_move(s->touch,
                       skin_panel_axis(s->ptr_x, s->layout.width, r->x, r->w),
                       skin_panel_axis(s->ptr_y, s->layout.height, r->y, r->h));
}

/* the press that just went down picks what it drives from where it landed */
static void skin_press_begin(FourscoreSkinState *s)
{
    const SkinRect *r = &s->layout.screen;
    int x, y, n;

    s->press_pending = false;
    skin_frame_point(s, &x, &y);
    if (x >= r->x && x < r->x + r->w && y >= r->y && y < r->y + r->h) {
        if (!s->touch) {
            s->gesture = SKIN_GESTURE_IGNORED;
            return;
        }
        s->gesture = SKIN_GESTURE_TOUCH;
        skin_touch_move(s);
        multitouch_n1_press(s->touch, true);
        return;
    }
    n = skin_layout_button_at(&s->layout, x, y);
    if (n < 0) {
        s->gesture = SKIN_GESTURE_IGNORED;
        return;
    }
    s->gesture = SKIN_GESTURE_BUTTON;
    s->gesture_button = n;
    if (n == SKIN_BUTTON_RINGER) {
        s->ringer_on = !s->ringer_on;
        qemu_set_irq(s->out[n], s->ringer_on);
    } else {
        skin_momentary(s, n, true);
    }
}

static void skin_press_end(FourscoreSkinState *s)
{
    if (s->press_pending) {
        /* down and up in one batch still count as a click where the pointer is */
        skin_press_begin(s);
    }
    switch (s->gesture) {
    case SKIN_GESTURE_TOUCH:
        multitouch_n1_press(s->touch, false);
        break;
    case SKIN_GESTURE_BUTTON:
        if (s->gesture_button != SKIN_BUTTON_RINGER) {
            skin_momentary(s, s->gesture_button, false);
        }
        break;
    default:
        break;
    }
    s->gesture = SKIN_GESTURE_NONE;
}

/* maps the pointer from the turned window back onto the upright frame */
static void skin_unrotate_pointer(FourscoreSkinState *s)
{
    int rx = s->raw_x, ry = s->raw_y;

    switch (s->rotation) {
    case 90:
        s->ptr_x = ry;
        s->ptr_y = INPUT_EVENT_ABS_MAX - rx;
        break;
    case 180:
        s->ptr_x = INPUT_EVENT_ABS_MAX - rx;
        s->ptr_y = INPUT_EVENT_ABS_MAX - ry;
        break;
    case 270:
        s->ptr_x = INPUT_EVENT_ABS_MAX - ry;
        s->ptr_y = rx;
        break;
    default:
        s->ptr_x = rx;
        s->ptr_y = ry;
        break;
    }
}

void fourscore_skin_set_rotation(FourscoreSkinState *s, uint32_t degrees)
{
    s->rotation = degrees % 360 / 90 * 90;
    skin_unrotate_pointer(s);
    if (s->display) {
        s5l8930_displaypipe_set_rotation(s->display, s->rotation);
    }
    if (s->accel) {
        lis331dlh_set_rotation(s->accel, s->rotation);
    }
}

static uint32_t skin_modifier_bit(unsigned int key)
{
    switch (key) {
    case KEY_LEFTCTRL:
    case KEY_RIGHTCTRL:
        return 1u << 0;
    case KEY_LEFTALT:
    case KEY_RIGHTALT:
        return 1u << 1;
    case KEY_LEFTMETA:
    case KEY_RIGHTMETA:
        return 1u << 2;
    default:
        return 0;
    }
}

static void skin_key_event(FourscoreSkinState *s, const QemuInputKeyEvent *key)
{
    uint32_t bit = skin_modifier_bit(key->key);

    if (bit) {
        s->modifiers = key->down ? (s->modifiers | bit) : (s->modifiers & ~bit);
        return;
    }
    if (!key->down || s->modifiers) {
        return;
    }
    if (key->key == KEY_R) {
        fourscore_skin_set_rotation(s, s->rotation + 90);
    } else if (key->key == KEY_L) {
        fourscore_skin_set_rotation(s, s->rotation + 270);
    }
}

static void skin_input_event(DeviceState *dev, QemuConsole *src, QemuInputEvent *evt)
{
    FourscoreSkinState *s = FOURSCORE_SKIN(dev);

    switch (evt->type) {
    case INPUT_EVENT_KIND_KEY:
        skin_key_event(s, &evt->key);
        break;
    case INPUT_EVENT_KIND_ABS:
        if (evt->abs.axis == INPUT_AXIS_X) {
            s->raw_x = evt->abs.value;
        } else if (evt->abs.axis == INPUT_AXIS_Y) {
            s->raw_y = evt->abs.value;
        }
        skin_unrotate_pointer(s);
        if (s->gesture == SKIN_GESTURE_TOUCH) {
            skin_touch_move(s);
        }
        break;
    case INPUT_EVENT_KIND_BTN:
        if (evt->btn.button != INPUT_BUTTON_LEFT || evt->btn.down == s->btn_down) {
            break;
        }
        s->btn_down = evt->btn.down;
        if (s->btn_down) {
            /* the position may come later in the same batch, so the press is placed at the sync */
            s->press_pending = true;
        } else {
            skin_press_end(s);
        }
        break;
    default:
        break;
    }
}

static void skin_input_sync(DeviceState *dev)
{
    FourscoreSkinState *s = FOURSCORE_SKIN(dev);

    if (s->press_pending) {
        skin_press_begin(s);
    }
    if (s->gesture == SKIN_GESTURE_TOUCH) {
        multitouch_n1_sync(s->touch);
    }
}

static const QemuInputHandler skin_input_handler = {
    .name = "fourscore skin",
    .mask = INPUT_EVENT_MASK_ABS | INPUT_EVENT_MASK_BTN | INPUT_EVENT_MASK_KEY,
    .event = skin_input_event,
    .sync = skin_input_sync,
};

static void skin_realize(DeviceState *dev, Error **errp)
{
    FourscoreSkinState *s = FOURSCORE_SKIN(dev);

    if (s->layout_path && *s->layout_path) {
        if (!skin_layout_load(&s->layout, s->layout_path, N90_PANEL_WIDTH, N90_PANEL_HEIGHT, errp)) {
            return;
        }
    } else {
        skin_layout_bare(&s->layout, N90_PANEL_WIDTH, N90_PANEL_HEIGHT);
    }
    for (int n = 0; n < SKIN_BUTTON_RINGER; n++) {
        s->hold[n].owner = s;
        s->hold[n].n = n;
        s->hold[n].release = timer_new_ns(QEMU_CLOCK_VIRTUAL, skin_button_release, &s->hold[n]);
    }
    s->handler = qemu_input_handler_register(dev, &skin_input_handler);
    /* the frame starts upright; this also hands the pose to the display and accelerometer */
    fourscore_skin_set_rotation(s, s->rotation);
}

static void skin_unrealize(DeviceState *dev)
{
    FourscoreSkinState *s = FOURSCORE_SKIN(dev);

    qemu_input_handler_unregister(s->handler);
    for (int n = 0; n < SKIN_BUTTON_RINGER; n++) {
        timer_free(s->hold[n].release);
    }
    skin_layout_free(&s->layout);
}

/* the gpio block releases every button on reset, so the switch and the holds must agree */
static void skin_reset_hold(Object *obj, ResetType type)
{
    FourscoreSkinState *s = FOURSCORE_SKIN(obj);

    s->ringer_on = false;
    for (int n = 0; n < SKIN_BUTTON_RINGER; n++) {
        s->hold[n].down = false;
        timer_del(s->hold[n].release);
    }
    /* the touch controller forgets its finger too; a press still held drives nothing more */
    s->press_pending = false;
    s->gesture = s->btn_down ? SKIN_GESTURE_IGNORED : SKIN_GESTURE_NONE;
}

static void skin_get_rotation(Object *obj, Visitor *v, const char *name, void *opaque, Error **errp)
{
    uint32_t value = FOURSCORE_SKIN(obj)->rotation;

    visit_type_uint32(v, name, &value, errp);
}

static void skin_set_rotation_prop(Object *obj, Visitor *v, const char *name, void *opaque,
                                   Error **errp)
{
    FourscoreSkinState *s = FOURSCORE_SKIN(obj);
    uint32_t value;

    if (!visit_type_uint32(v, name, &value, errp)) {
        return;
    }
    if (value % 90 || value >= 360) {
        error_setg(errp, "rotation must be 0, 90, 180 or 270");
        return;
    }
    if (DEVICE(obj)->realized) {
        fourscore_skin_set_rotation(s, value);
    } else {
        s->rotation = value;
    }
}

static void skin_init(Object *obj)
{
    FourscoreSkinState *s = FOURSCORE_SKIN(obj);

    qdev_init_gpio_out_named(DEVICE(obj), s->out, "button", SKIN_BUTTON_COUNT);
    object_property_add(obj, "rotation", "uint32", skin_get_rotation, skin_set_rotation_prop,
                        NULL, NULL);
    object_property_set_description(obj, "rotation",
                                    "clockwise turn of the device in degrees: 0, 90, 180 or 270");
}

static const Property skin_properties[] = {
    DEFINE_PROP_STRING("layout", FourscoreSkinState, layout_path),
    DEFINE_PROP_UINT32("min-hold-ms", FourscoreSkinState, min_hold_ms, 500),
    DEFINE_PROP_LINK("touch", FourscoreSkinState, touch, TYPE_DEVICE, DeviceState *),
    DEFINE_PROP_LINK("display", FourscoreSkinState, display, TYPE_S5L8930_DISPLAYPIPE,
                     S5L8930DisplayPipeState *),
    DEFINE_PROP_LINK("accel", FourscoreSkinState, accel, TYPE_LIS331DLH, LIS331DLHState *),
};

static void skin_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    dc->realize = skin_realize;
    dc->unrealize = skin_unrealize;
    RESETTABLE_CLASS(klass)->phases.hold = skin_reset_hold;
    device_class_set_props(dc, skin_properties);
    dc->user_creatable = false;
}

static const TypeInfo skin_info = {
    .name = TYPE_FOURSCORE_SKIN,
    .parent = TYPE_DEVICE,
    .instance_size = sizeof(FourscoreSkinState),
    .instance_init = skin_init,
    .class_init = skin_class_init,
};

static void skin_register_types(void)
{
    type_register_static(&skin_info);
}

type_init(skin_register_types)
