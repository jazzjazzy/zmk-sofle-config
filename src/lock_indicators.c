/*
 * Caps / Num / Scroll Lock indicators for the Sofle's 64x128 OLEDs.
 *
 * The computer owns the lock state: it sends the keyboard an LED report whenever Caps, Num or
 * Scroll Lock changes, ZMK turns that into a zmk_hid_indicators_changed event on the left half
 * (central), and with CONFIG_ZMK_SPLIT_PERIPHERAL_HID_INDICATORS passes it on to the right half.
 *
 * Each lock has a fixed spot, shown only while that lock is on, so the eye always looks in the
 * same place:
 *
 *     row 1:  CAPS
 *     row 2:  NUM          SCR
 *
 * Row 1 starts CONFIG_SOFLE_LOCK_INDICATORS_Y pixels from the top, between the battery and the
 * connection icon; the spacing was measured from LVGL's Montserrat 12 glyphs, see the Sofle
 * Keyboard notes. "CAPS" and "NUM" together are 64.3 px in this font, so they cannot share a row
 * on a 64 px screen.
 */

#include <zephyr/kernel.h>
#include <lvgl.h>

#include <zmk/display.h>
#include <zmk/event_manager.h>
#include <zmk/events/hid_indicators_changed.h>
#include <zmk/hid_indicators_types.h>

#if !IS_ENABLED(CONFIG_ZMK_SPLIT) || IS_ENABLED(CONFIG_ZMK_SPLIT_ROLE_CENTRAL)
#include <zmk/hid_indicators.h>
#define LOCKS_ON_CENTRAL 1
#endif

#include "lock_indicators.h"

/* Standard HID keyboard LED bits */
#define LOCK_NUM BIT(0)
#define LOCK_CAPS BIT(1)
#define LOCK_SCROLL BIT(2)

/* Row 2 sits this far below row 1: a 9 px capital plus a 3 px gap */
#define LOCK_ROW_STEP 12

struct lock_state {
    zmk_hid_indicators_t indicators;
};

static lv_obj_t *caps_label;
static lv_obj_t *num_label;
static lv_obj_t *scroll_label;

/* The right half has no way to ask for the current state, so it remembers the last event. Only
 * touched inside the listener's state function, which ZMK runs under the listener's mutex.
 */
static zmk_hid_indicators_t last_indicators;

static void show_if(lv_obj_t *label, bool on) {
    if (label == NULL) {
        return;
    }
    if (on) {
        lv_obj_clear_flag(label, LV_OBJ_FLAG_HIDDEN);
    } else {
        lv_obj_add_flag(label, LV_OBJ_FLAG_HIDDEN);
    }
}

static void locks_update_cb(struct lock_state state) {
    show_if(caps_label, state.indicators & LOCK_CAPS);
    show_if(num_label, state.indicators & LOCK_NUM);
    show_if(scroll_label, state.indicators & LOCK_SCROLL);
}

static struct lock_state locks_get_state(const zmk_event_t *eh) {
    const struct zmk_hid_indicators_changed *ev =
        (eh == NULL) ? NULL : as_zmk_hid_indicators_changed(eh);

    if (ev != NULL) {
        last_indicators = ev->indicators;
    } else {
#ifdef LOCKS_ON_CENTRAL
        last_indicators = zmk_hid_indicators_get_current_profile();
#endif
    }

    return (struct lock_state){.indicators = last_indicators};
}

ZMK_DISPLAY_WIDGET_LISTENER(widget_lock_indicators, struct lock_state, locks_update_cb,
                            locks_get_state)

ZMK_SUBSCRIPTION(widget_lock_indicators, zmk_hid_indicators_changed);

static lv_obj_t *lock_label(lv_obj_t *parent, const char *text, lv_align_t align, lv_coord_t y) {
    lv_obj_t *label = lv_label_create(parent);
    lv_obj_set_style_text_font(label, &lv_font_montserrat_12, LV_PART_MAIN);
    lv_label_set_text(label, text);
    lv_obj_align(label, align, 0, y);
    lv_obj_add_flag(label, LV_OBJ_FLAG_HIDDEN);
    return label;
}

void sofle_lock_indicators_create(lv_obj_t *parent) {
    const lv_coord_t row1 = CONFIG_SOFLE_LOCK_INDICATORS_Y;
    const lv_coord_t row2 = row1 + LOCK_ROW_STEP;

    caps_label = lock_label(parent, "CAPS", LV_ALIGN_TOP_LEFT, row1);
    num_label = lock_label(parent, "NUM", LV_ALIGN_TOP_LEFT, row2);
    scroll_label = lock_label(parent, "SCR", LV_ALIGN_TOP_RIGHT, row2);

    widget_lock_indicators_init();
}
