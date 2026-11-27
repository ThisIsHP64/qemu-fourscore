/*
 * fourscore skin description: json layout plus a png frame
 *
 * the layout is a small json object:
 *   "frame":      png file, relative to the json file (optional; without it "size" gives the frame)
 *   "size":       [w, h] of the frame (optional with a frame, then it must match the image)
 *   "screen":     [x, y] of the panel's top left corner in the frame
 *   "background": "#rrggbb" the frame's transparent parts are flattened onto
 *   "buttons":    { name: [x, y, w, h] } hit rects, names home, power, volume-up, volume-down, ringer
 * anything else in the file is refused, so a typo does not silently drop a button.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qapi/error.h"
#include "qobject/qdict.h"
#include "qobject/qjson.h"
#include "qobject/qlist.h"
#include "qobject/qnum.h"
#include "qobject/qstring.h"
#include "hw/arm/s5l8930/skin.h"
#ifdef CONFIG_PNG
#include <png.h>
#endif

static const char *const skin_button_names[SKIN_BUTTON_COUNT] = {
    [SKIN_BUTTON_HOME] = "home",
    [SKIN_BUTTON_POWER] = "power",
    [SKIN_BUTTON_VOLUME_UP] = "volume-up",
    [SKIN_BUTTON_VOLUME_DOWN] = "volume-down",
    [SKIN_BUTTON_RINGER] = "ringer",
};

/* a json array of exactly n integers in 0..SKIN_MAX_SIDE */
static bool skin_ints(QObject *obj, int *out, size_t n, const char *what, Error **errp)
{
    QList *list = qobject_to(QList, obj);
    const QListEntry *e;
    size_t i = 0;

    if (!list || qlist_size(list) != n) {
        error_setg(errp, "skin: %s must be a list of %zu integers", what, n);
        return false;
    }
    QLIST_FOREACH_ENTRY(list, e) {
        QNum *num = qobject_to(QNum, qlist_entry_obj(e));
        int64_t v;

        if (!num || !qnum_get_try_int(num, &v) || v < 0 || v > SKIN_MAX_SIDE) {
            error_setg(errp, "skin: %s must hold integers from 0 to %d", what, SKIN_MAX_SIDE);
            return false;
        }
        out[i++] = v;
    }
    return true;
}

static bool skin_rect_inside(const SkinRect *r, int w, int h)
{
    return r->w > 0 && r->h > 0 && r->x + r->w <= w && r->y + r->h <= h;
}

static bool skin_parse_colour(const char *text, uint32_t *rgb, Error **errp)
{
    unsigned int v;
    int used = 0;

    if (strlen(text) != 7 || sscanf(text, "#%6x%n", &v, &used) != 1 || used != 7) {
        error_setg(errp, "skin: background '%s' is not #rrggbb", text);
        return false;
    }
    *rgb = v;
    return true;
}

#ifdef CONFIG_PNG
/* reads a png as xrgb8888, every pixel blended over bg by its alpha */
static uint32_t *skin_read_png(const char *path, uint32_t bg, int *w, int *h, Error **errp)
{
    png_image img = { .version = PNG_IMAGE_VERSION };
    g_autofree uint8_t *rgba = NULL;
    uint32_t *out;
    size_t count;

    if (!png_image_begin_read_from_file(&img, path)) {
        error_setg(errp, "skin: cannot read frame '%s': %s", path, img.message);
        return NULL;
    }
    if (img.width == 0 || img.height == 0 || img.width > SKIN_MAX_SIDE || img.height > SKIN_MAX_SIDE) {
        png_image_free(&img);
        error_setg(errp, "skin: frame '%s' is %ux%u, sides must be 1 to %d", path, img.width,
                   img.height, SKIN_MAX_SIDE);
        return NULL;
    }
    img.format = PNG_FORMAT_RGBA;
    rgba = g_malloc(PNG_IMAGE_SIZE(img));
    if (!png_image_finish_read(&img, NULL, rgba, 0, NULL)) {
        error_setg(errp, "skin: cannot decode frame '%s': %s", path, img.message);
        png_image_free(&img);
        return NULL;
    }
    count = (size_t)img.width * img.height;
    out = g_new(uint32_t, count);
    for (size_t i = 0; i < count; i++) {
        const uint8_t *p = rgba + 4 * i;
        uint32_t a = p[3], px = 0;

        for (int c = 0; c < 3; c++) {
            uint32_t b = (bg >> (16 - 8 * c)) & 0xff;

            px |= ((p[c] * a + b * (255 - a) + 127) / 255) << (16 - 8 * c);
        }
        out[i] = px;
    }
    *w = img.width;
    *h = img.height;
    return out;
}
#endif

void skin_layout_free(SkinLayout *layout)
{
    g_free(layout->pixels);
    memset(layout, 0, sizeof(*layout));
}

void skin_layout_bare(SkinLayout *layout, int panel_w, int panel_h)
{
    skin_layout_free(layout);
    layout->width = panel_w;
    layout->height = panel_h;
    layout->pixels = g_new0(uint32_t, (size_t)panel_w * panel_h);
    layout->screen = (SkinRect) { 0, 0, panel_w, panel_h };
}

static bool skin_parse(SkinLayout *l, QDict *dict, const char *dir, int panel_w, int panel_h,
                       Error **errp)
{
    const QDictEntry *e;
    QObject *frame = NULL, *size = NULL, *screen = NULL, *buttons = NULL;
    uint32_t bg = 0;
    int xy[2], wh[2];

    for (e = qdict_first(dict); e; e = qdict_next(dict, e)) {
        const char *key = qdict_entry_key(e);

        if (!strcmp(key, "frame")) {
            frame = qdict_entry_value(e);
        } else if (!strcmp(key, "size")) {
            size = qdict_entry_value(e);
        } else if (!strcmp(key, "screen")) {
            screen = qdict_entry_value(e);
        } else if (!strcmp(key, "buttons")) {
            buttons = qdict_entry_value(e);
        } else if (!strcmp(key, "background")) {
            QString *str = qobject_to(QString, qdict_entry_value(e));

            if (!str) {
                error_setg(errp, "skin: background must be a string");
                return false;
            }
            if (!skin_parse_colour(qstring_get_str(str), &bg, errp)) {
                return false;
            }
        } else {
            error_setg(errp, "skin: unknown key '%s'", key);
            return false;
        }
    }
    if (size && !skin_ints(size, wh, 2, "size", errp)) {
        return false;
    }
    if (frame) {
        QString *str = qobject_to(QString, frame);
        g_autofree char *path = NULL;

        if (!str) {
            error_setg(errp, "skin: frame must be a file name");
            return false;
        }
        path = g_build_filename(dir, qstring_get_str(str), NULL);
#ifdef CONFIG_PNG
        l->pixels = skin_read_png(path, bg, &l->width, &l->height, errp);
        if (!l->pixels) {
            return false;
        }
        if (size && (wh[0] != l->width || wh[1] != l->height)) {
            error_setg(errp, "skin: size %dx%d does not match the %dx%d frame", wh[0], wh[1],
                       l->width, l->height);
            return false;
        }
#else
        error_setg(errp, "skin: this qemu was built without png support, cannot read '%s'", path);
        return false;
#endif
    } else {
        if (!size) {
            error_setg(errp, "skin: a layout without a frame needs a size");
            return false;
        }
        if (wh[0] == 0 || wh[1] == 0) {
            error_setg(errp, "skin: size must not be empty");
            return false;
        }
        l->width = wh[0];
        l->height = wh[1];
        l->pixels = g_new(uint32_t, (size_t)l->width * l->height);
        for (size_t i = 0; i < (size_t)l->width * l->height; i++) {
            l->pixels[i] = bg;
        }
    }
    if (!screen) {
        error_setg(errp, "skin: the layout needs a screen position");
        return false;
    }
    if (!skin_ints(screen, xy, 2, "screen", errp)) {
        return false;
    }
    l->screen = (SkinRect) { xy[0], xy[1], panel_w, panel_h };
    if (!skin_rect_inside(&l->screen, l->width, l->height)) {
        error_setg(errp, "skin: a %dx%d screen at %d,%d does not fit the %dx%d frame", panel_w,
                   panel_h, xy[0], xy[1], l->width, l->height);
        return false;
    }
    if (buttons) {
        QDict *bd = qobject_to(QDict, buttons);

        if (!bd) {
            error_setg(errp, "skin: buttons must be an object");
            return false;
        }
        for (e = qdict_first(bd); e; e = qdict_next(bd, e)) {
            const char *name = qdict_entry_key(e);
            int n, r[4];

            for (n = 0; n < SKIN_BUTTON_COUNT && strcmp(name, skin_button_names[n]); n++) {
            }
            if (n == SKIN_BUTTON_COUNT) {
                error_setg(errp, "skin: unknown button '%s'", name);
                return false;
            }
            if (!skin_ints(qdict_entry_value(e), r, 4, name, errp)) {
                return false;
            }
            l->button[n] = (SkinRect) { r[0], r[1], r[2], r[3] };
            if (!skin_rect_inside(&l->button[n], l->width, l->height)) {
                error_setg(errp, "skin: button '%s' is empty or outside the frame", name);
                return false;
            }
            l->has_button[n] = true;
        }
    }
    return true;
}

bool skin_layout_load(SkinLayout *layout, const char *path, int panel_w, int panel_h, Error **errp)
{
    g_autofree char *text = NULL;
    g_autofree char *dir = NULL;
    g_autoptr(GError) gerr = NULL;
    Error *local_err = NULL;
    QObject *obj;
    QDict *dict;
    bool ok;

    skin_layout_free(layout);
    if (!g_file_get_contents(path, &text, NULL, &gerr)) {
        error_setg(errp, "skin: cannot read layout '%s': %s", path, gerr->message);
        return false;
    }
    obj = qobject_from_json(text, &local_err);
    if (!obj) {
        error_propagate_prepend(errp, local_err, "skin: layout '%s': ", path);
        return false;
    }
    dict = qobject_to(QDict, obj);
    if (!dict) {
        qobject_unref(obj);
        error_setg(errp, "skin: layout '%s' is not a json object", path);
        return false;
    }
    dir = g_path_get_dirname(path);
    ok = skin_parse(layout, dict, dir, panel_w, panel_h, errp);
    qobject_unref(obj);
    if (!ok) {
        skin_layout_free(layout);
    }
    return ok;
}

int skin_layout_button_at(const SkinLayout *layout, int x, int y)
{
    for (int n = 0; n < SKIN_BUTTON_COUNT; n++) {
        const SkinRect *r = &layout->button[n];

        if (layout->has_button[n] && x >= r->x && x < r->x + r->w && y >= r->y && y < r->y + r->h) {
            return n;
        }
    }
    return -1;
}
