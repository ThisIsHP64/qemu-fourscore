/*
 * fourscore s5l8930 display pipe (clcd) scanout
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_ARM_S5L8930_DISPLAYPIPE_H
#define HW_ARM_S5L8930_DISPLAYPIPE_H

#include "hw/core/sysbus.h"
#include "qemu/timer.h"
#include "qom/object.h"
#include "ui/console.h"
#include "hw/arm/s5l8930/dart.h"

#define TYPE_S5L8930_DISPLAYPIPE "s5l8930-displaypipe"
OBJECT_DECLARE_SIMPLE_TYPE(S5L8930DisplayPipeState, S5L8930_DISPLAYPIPE)

#define S5L8930_DISPLAYPIPE_SIZE  0x7000
#define S5L8930_DISPLAYPIPE_REGS  (S5L8930_DISPLAYPIPE_SIZE / 4)
/* the clcd timing generator that drives the panel, a separate window at 0x89200000 */
#define S5L8930_CLCD_SIZE         0x2000
#define S5L8930_CLCD_REGS         (S5L8930_CLCD_SIZE / 4)

/*
 * room for two packets of the largest size a header can name (1023 words); during video the driver sends
 * 546 word packets, and a packet that does not fit is lost along with the window update in it
 */
#define S5L8930_DISPLAYPIPE_FIFO_WORDS 2048

/* physically contiguous pieces of the scanout tracked for writes; more pieces than this just compose */
#define S5L8930_DISPLAYPIPE_MAX_RUNS 64

/* the largest panel side accepted, what the corner fields of the s5l8930 can name */
#define S5L8930_DISPLAYPIPE_MAX_SIDE 2047

/* the iphone 4 retina panel, the default size */
#define N90_PANEL_WIDTH   640
#define N90_PANEL_HEIGHT  960

struct S5L8930DisplayPipeState {
    SysBusDevice parent_obj;

    MemoryRegion iomem;
    MemoryRegion clcd_iomem;
    QemuConsole *con;
    uint32_t panel_width, panel_height;
    /* the iphone 5's version of the pipe, see the top of displaypipe.c */
    bool s5l8950;
    /* line 0 is the pipe interrupt (42), line 1 the clcd one (41) */
    qemu_irq irq[2];
    QEMUTimer *vblank_timer;
    int64_t vblank_due;  /* when the next blank is due on the virtual clock */
    /* vblank pulse rate in hz, 0 disables it; lines is a mask of the irq outputs it drives */
    uint32_t vblank_hz, vblank_lines;
    /* leave the clcd scanning out as iboot does, so the ios driver adopts the running display */
    bool clcd_handoff;
    /* iommu the scanout fetches through and its stream; without one, window addresses are physical */
    S5L8930DartState *dart;
    uint32_t dart_sid;

    uint32_t regs[S5L8930_DISPLAYPIPE_REGS];
    uint32_t clcd_regs[S5L8930_CLCD_REGS];
    /* command fifo: words still expected for the packet being uploaded, the packet's token (low half of
     * its header) and whether a commit is waiting for the next vertical blank to execute it */
    uint32_t fifo_left, fifo_token;
    bool fifo_commit;
    /* words of the packets uploaded since the last commit, executed as register writes at the blank */
    uint32_t fifo_words[S5L8930_DISPLAYPIPE_FIFO_WORDS];
    uint32_t fifo_count;
    uint8_t *scratch;
    /* one 16 row band of a tiled window, fetched in a single read and detiled on the host */
    uint8_t *band;
    /*
     * the panel as last composed (xrgb8888, panel sized). the console only gets the rows that differ
     * from what it already shows, so an unchanged frame costs no upload and no present
     */
    uint32_t *panel;
    /* pulsed at every vertical blank; the touch controller scans on it */
    qemu_irq vblank_out;
    /*
     * present on the vertical blank instead of the gui refresh timer, while a display listens. presented
     * is set once a blank has drawn, so the refresh timer stops composing on its own
     */
    bool vblank_present;
    bool presented;
    /*
     * skipping unchanged composes: dram is logged for display writes, and a blank composes only when a
     * picture register changed, the scanout moved to other pages, or one of its pages was written
     */
    MemoryRegion *dram;
    bool dirty_log;
    bool picture_changed;
    struct {
        hwaddr start, len;
    } runs[S5L8930_DISPLAYPIPE_MAX_RUNS];
    uint32_t n_runs;
    bool runs_valid;
    /* pacing counters: composes, presents, skipped composes, host time spent composing and gaps */
    uint64_t composes, presents, compose_skips, compose_us;
    uint64_t present_gaps[4];
    int64_t last_present_ms;
    /*
     * device frame around the panel (owned by the skin device, null for none), its size, where the
     * panel sits in it, and whether the console surface still lacks it
     */
    const uint32_t *frame;
    int frame_width, frame_height;
    int screen_x, screen_y;
    bool frame_stale;
    /*
     * clockwise turn of the whole picture (0, 90, 180 or 270). a turned picture is composed upright
     * in a private surface first and then copied turned into the console surface
     */
    uint32_t rotation;
    DisplaySurface *upright;
    /* framebuffer iboot would have left on screen, reapplied on every reset; stride 0 means none */
    uint32_t boot_fb_addr, boot_fb_width, boot_fb_height, boot_fb_stride;
    /* told after every compose that changed the panel or its turn, with the bql held (the web remote) */
    void (*panel_notify)(void *opaque);
    void *panel_notify_opaque;
};

/*
 * programs window b to scan out an xrgb8888 framebuffer, the state iboot leaves behind after it
 * draws the logo; the board calls it once at load time and the pipe reapplies it after each reset
 */
void s5l8930_displaypipe_set_boot_fb(S5L8930DisplayPipeState *s, uint32_t addr,
                                     uint32_t width, uint32_t height, uint32_t stride);

/*
 * shows the panel inside a device frame: the console becomes width x height, filled from pixels
 * (xrgb8888, kept by the caller for the pipe's lifetime), with the panel at screen_x, screen_y
 */
void s5l8930_displaypipe_set_frame(S5L8930DisplayPipeState *s, const uint32_t *pixels, int width,
                                   int height, int screen_x, int screen_y);

/* turns the console picture (frame and panel) clockwise by 0, 90, 180 or 270 degrees */
void s5l8930_displaypipe_set_rotation(S5L8930DisplayPipeState *s, uint32_t degrees);

/* registers the one listener told when the panel changes; fn NULL removes it */
void s5l8930_displaypipe_set_panel_notify(S5L8930DisplayPipeState *s, void (*fn)(void *opaque),
                                          void *opaque);

/*
 * the panel as last composed: upright, panel_width x panel_height xrgb8888. rotation gets
 * the clockwise turn the window shows it at. only valid while the bql is held
 */
const uint32_t *s5l8930_displaypipe_panel(S5L8930DisplayPipeState *s, uint32_t *rotation);

#endif
