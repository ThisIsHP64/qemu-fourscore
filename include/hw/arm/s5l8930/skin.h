/*
 * fourscore device frame ("skin") around the emulated panel
 *
 * a skin is a picture of the phone with the panel cut out of it, plus the
 * places of its buttons. the console shows the whole picture; the pointer
 * touches the panel inside it or presses the drawn buttons.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_ARM_S5L8930_SKIN_H
#define HW_ARM_S5L8930_SKIN_H

#include "hw/core/qdev.h"
#include "qom/object.h"
#include "ui/input.h"

typedef struct S5L8930DisplayPipeState S5L8930DisplayPipeState;
typedef struct LIS331DLHState LIS331DLHState;

#define TYPE_FOURSCORE_SKIN "fourscore-skin"
OBJECT_DECLARE_SIMPLE_TYPE(FourscoreSkinState, FOURSCORE_SKIN)

/* the five buttons in the order of the gpio block's "button" inputs */
enum {
    SKIN_BUTTON_HOME,
    SKIN_BUTTON_POWER,
    SKIN_BUTTON_VOLUME_UP,
    SKIN_BUTTON_VOLUME_DOWN,
    SKIN_BUTTON_RINGER,
    SKIN_BUTTON_COUNT,
};

/* the largest frame accepted, so a bad file cannot ask for an absurd allocation */
#define SKIN_MAX_SIDE 4096

typedef struct SkinRect {
    int x, y, w, h;
} SkinRect;

/* a parsed and checked skin: frame pixels are xrgb8888, alpha already flattened onto the background */
typedef struct SkinLayout {
    int width, height;
    uint32_t *pixels;
    SkinRect screen;
    SkinRect button[SKIN_BUTTON_COUNT];
    bool has_button[SKIN_BUTTON_COUNT];
} SkinLayout;

/*
 * reads a skin description (json, see docs/kernel-boot.md "Device frame") and its frame image. the
 * screen must be panel_w x panel_h and every rect must lie inside the frame. returns false and sets
 * errp on any problem, leaving layout empty
 */
bool skin_layout_load(SkinLayout *layout, const char *path, int panel_w, int panel_h, Error **errp);

/* a frame that is only the panel, with no buttons: the console without a skin */
void skin_layout_bare(SkinLayout *layout, int panel_w, int panel_h);

void skin_layout_free(SkinLayout *layout);

/* the button whose rect holds the point, or -1 */
int skin_layout_button_at(const SkinLayout *layout, int x, int y);

typedef enum SkinGesture {
    SKIN_GESTURE_NONE,
    SKIN_GESTURE_TOUCH,
    SKIN_GESTURE_BUTTON,
    SKIN_GESTURE_IGNORED,
} SkinGesture;

struct FourscoreSkinState {
    DeviceState parent_obj;

    char *layout_path;
    DeviceState *touch;
    /* the window turns with the device, the accelerometer reports where gravity now points */
    S5L8930DisplayPipeState *display;
    LIS331DLHState *accel;

    SkinLayout layout;
    qemu_irq out[SKIN_BUTTON_COUNT];
    QemuInputHandlerState *handler;
    /* the ringer switch slid to silent; the gpio block drives its pin high then */
    bool ringer_silent;

    /* clockwise turn of the device: 0, 90, 180 or 270 */
    uint32_t rotation;
    /* host modifier keys held, so shortcuts like ctrl-alt-r never turn the device */
    uint32_t modifiers;

    /*
     * pointer in the input layer's absolute range over the window as shown (raw) and over the
     * upright frame (ptr), the left button as last reported, and what the current press drives
     */
    int raw_x, raw_y;
    int ptr_x, ptr_y;
    bool btn_down;
    bool press_pending;
    SkinGesture gesture;
    int gesture_button;

    /*
     * the web remote's finger and the momentary buttons it holds (a mask of SKIN_BUTTON_*). one finger
     * drives the panel at a time, so whichever of the remote and the host pointer touched first keeps it
     */
    bool remote_touching;
    uint32_t remote_buttons;
};

/* the frame the console should show and where the panel sits in it */
const SkinLayout *fourscore_skin_layout(FourscoreSkinState *s);

/* turns the device to a clockwise angle (0, 90, 180 or 270): window, pointer and accelerometer follow */
void fourscore_skin_set_rotation(FourscoreSkinState *s, uint32_t degrees);

/*
 * the web remote's finger at upright panel pixel x, y: touching puts it down or moves it, !touching
 * lifts it. ignored while the host pointer holds the panel
 */
void fourscore_skin_remote_touch(FourscoreSkinState *s, bool touching, int x, int y);

/* the web remote pressing or letting go of button n; the ringer flips on each press */
void fourscore_skin_remote_button(FourscoreSkinState *s, int n, bool down);

/* lifts whatever the web remote still holds, for a remote that went away mid press */
void fourscore_skin_remote_release(FourscoreSkinState *s);

#endif
