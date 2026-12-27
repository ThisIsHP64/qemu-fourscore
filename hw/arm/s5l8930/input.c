/*
 * fourscore user input: the touch controller, the device frame, and the web remote of a phone
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qapi/error.h"
#include "hw/arm/s5l8930/input.h"
#include "hw/arm/s5l8930/multitouch-n1.h"
#include "hw/arm/s5l8930/remote.h"
#include "hw/arm/s5l8930/skin.h"
#include "hw/core/irq.h"
#include "hw/core/qdev-properties.h"
#include "system/reset.h"

static DeviceState *input_create_touch(Object *soc, const FourscoreInputConfig *c, Error **errp)
{
    DeviceState *touch = qdev_new(TYPE_MULTITOUCH_N1);

    qdev_prop_set_uint32(touch, "family-id", c->touch_family);
    object_property_add_child(soc, "multitouch", OBJECT(touch));
    if (!ssi_realize_and_unref(touch, c->touch_bus, errp)) {
        return NULL;
    }
    qdev_connect_gpio_out_named(touch, "irq", 0,
                                qdev_get_gpio_in_named(c->gpio, "pin", c->touch_irq_pin));
    qdev_connect_gpio_out_named(c->gpio, "pin-out", c->touch_cs_pin,
                                qdev_get_gpio_in_named(touch, SSI_GPIO_CS, 0));
    qdev_connect_gpio_out_named(c->gpio, "pin-out", c->touch_reset_pin,
                                qdev_get_gpio_in_named(touch, "reset", 0));
    /* the sensor scans once per display frame, so finger moves arrive one per frame */
    qdev_connect_gpio_out_named(DEVICE(c->display), "vblank", 0,
                                qdev_get_gpio_in_named(touch, "scan", 0));
    return touch;
}

/* the device frame: clicks on the panel touch it, clicks on drawn buttons press gpio port 0 */
static DeviceState *input_create_skin(Object *soc, const FourscoreInputConfig *c, DeviceState *touch,
                                      Error **errp)
{
    DeviceState *skin = qdev_new(TYPE_FOURSCORE_SKIN);
    const SkinLayout *layout;

    object_property_add_child(soc, "skin", OBJECT(skin));
    if (c->skin_layout) {
        qdev_prop_set_string(skin, "layout", c->skin_layout);
    }
    object_property_set_link(OBJECT(skin), "touch", OBJECT(touch), &error_abort);
    object_property_set_link(OBJECT(skin), "display", OBJECT(c->display), &error_abort);
    if (c->accel) {
        object_property_set_link(OBJECT(skin), "accel", c->accel, &error_abort);
    }
    if (!qdev_realize_and_unref(skin, NULL, errp)) {
        return NULL;
    }
    qemu_register_resettable(OBJECT(skin));
    for (int n = 0; n < SKIN_BUTTON_COUNT; n++) {
        qdev_connect_gpio_out_named(skin, "button", n, qdev_get_gpio_in_named(c->gpio, "button", n));
    }
    layout = fourscore_skin_layout(FOURSCORE_SKIN(skin));
    s5l8930_displaypipe_set_frame(c->display, layout->pixels, layout->width, layout->height,
                                  layout->screen.x, layout->screen.y);
    return skin;
}

/* the web remote drives the same skin, so its touches and buttons meet the mouse's there */
static bool input_create_remote(Object *soc, const FourscoreInputConfig *c, DeviceState *skin, Error **errp)
{
    DeviceState *remote;

    if (!object_class_by_name(TYPE_FOURSCORE_REMOTE)) {
        error_setg(errp, "this qemu was built without the web remote (libjpeg was not found)");
        return false;
    }
    remote = qdev_new(TYPE_FOURSCORE_REMOTE);
    object_property_add_child(soc, "remote", OBJECT(remote));
    qdev_prop_set_uint16(remote, "port", c->remote_port);
    qdev_prop_set_string(remote, "token-file", c->remote_token_file);
    object_property_set_link(OBJECT(remote), "skin", OBJECT(skin), &error_abort);
    object_property_set_link(OBJECT(remote), "display", OBJECT(c->display), &error_abort);
    return qdev_realize_and_unref(remote, NULL, errp);
}

bool fourscore_input_create(Object *soc, const FourscoreInputConfig *config, Error **errp)
{
    DeviceState *touch = input_create_touch(soc, config, errp);
    DeviceState *skin;

    if (!touch) {
        return false;
    }
    skin = input_create_skin(soc, config, touch, errp);
    if (!skin) {
        return false;
    }
    return !config->remote_port || input_create_remote(soc, config, skin, errp);
}
