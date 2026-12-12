/*
 * Status screen for the Sofle's 64 x 128 portrait OLEDs.
 *
 * Copy of ZMK v0.3.0's built-in status screen (app/src/display/status_screen.c,
 * Copyright (c) 2020 The ZMK Contributors, SPDX-License-Identifier: MIT), changed for a narrow
 * screen: the connection icon (output status on the left half, peripheral status on the right
 * half) moves down by CONFIG_SOFLE_STATUS_ICON_Y pixels so it no longer sits on top of the battery
 * percentage. Battery stays top right, layer name stays bottom left. With CONFIG_SOFLE_BONGO_CAT a
 * Bongo Cat sits just above the layer name and slaps the desk with alternating paws as you type.
 * With CONFIG_SOFLE_LOCK_INDICATORS, Caps / Num / Scroll Lock icons ([A] [1] [arrow]) appear between
 * the battery and the connection icon while that lock is on.
 *
 * Used when CONFIG_ZMK_DISPLAY_STATUS_SCREEN_CUSTOM=y (config/sofle.conf). This file is the place to
 * start for a different layout later.
 */

#include <zmk/display/widgets/output_status.h>
#include <zmk/display/widgets/peripheral_status.h>
#include <zmk/display/widgets/battery_status.h>
#include <zmk/display/widgets/layer_status.h>
#include <zmk/display/widgets/wpm_status.h>
#include <zmk/display/status_screen.h>

#if IS_ENABLED(CONFIG_SOFLE_BONGO_CAT)
#include "bongo_cat.h"
#endif

#if IS_ENABLED(CONFIG_SOFLE_LOCK_INDICATORS)
#include "lock_indicators.h"
#endif

#if IS_ENABLED(CONFIG_ZMK_WIDGET_BATTERY_STATUS)
static struct zmk_widget_battery_status battery_status_widget;
#endif

#if IS_ENABLED(CONFIG_ZMK_WIDGET_OUTPUT_STATUS)
static struct zmk_widget_output_status output_status_widget;
#endif

#if IS_ENABLED(CONFIG_ZMK_WIDGET_PERIPHERAL_STATUS)
static struct zmk_widget_peripheral_status peripheral_status_widget;
#endif

#if IS_ENABLED(CONFIG_ZMK_WIDGET_LAYER_STATUS)
static struct zmk_widget_layer_status layer_status_widget;
#endif

#if IS_ENABLED(CONFIG_ZMK_WIDGET_WPM_STATUS)
static struct zmk_widget_wpm_status wpm_status_widget;
#endif

lv_obj_t *zmk_display_status_screen() {
    lv_obj_t *screen;
    screen = lv_obj_create(NULL);

#if IS_ENABLED(CONFIG_ZMK_WIDGET_BATTERY_STATUS)
    zmk_widget_battery_status_init(&battery_status_widget, screen);
    lv_obj_align(zmk_widget_battery_status_obj(&battery_status_widget), LV_ALIGN_TOP_RIGHT, 0, 0);
#endif

#if IS_ENABLED(CONFIG_ZMK_WIDGET_OUTPUT_STATUS)
    zmk_widget_output_status_init(&output_status_widget, screen);
    lv_obj_align(zmk_widget_output_status_obj(&output_status_widget), LV_ALIGN_TOP_LEFT, 0,
                 CONFIG_SOFLE_STATUS_ICON_Y);
#endif

#if IS_ENABLED(CONFIG_ZMK_WIDGET_PERIPHERAL_STATUS)
    zmk_widget_peripheral_status_init(&peripheral_status_widget, screen);
    lv_obj_align(zmk_widget_peripheral_status_obj(&peripheral_status_widget), LV_ALIGN_TOP_LEFT, 0,
                 CONFIG_SOFLE_STATUS_ICON_Y);
#endif

#if IS_ENABLED(CONFIG_SOFLE_LOCK_INDICATORS)
    /* Lock icons, between the battery and the connection icon, shown only while on */
    sofle_lock_indicators_create(screen);
#endif

#if IS_ENABLED(CONFIG_ZMK_WIDGET_LAYER_STATUS)
    zmk_widget_layer_status_init(&layer_status_widget, screen);
    lv_obj_set_style_text_font(zmk_widget_layer_status_obj(&layer_status_widget),
                               lv_theme_get_font_small(screen), LV_PART_MAIN);
    lv_obj_align(zmk_widget_layer_status_obj(&layer_status_widget), LV_ALIGN_BOTTOM_LEFT, 0, 0);
#endif

#if IS_ENABLED(CONFIG_SOFLE_BONGO_CAT)
    /* Bongo Cat, centred, sitting just above the layer name at the bottom */
    lv_obj_align(sofle_bongo_cat_create(screen), LV_ALIGN_BOTTOM_MID, 0,
                 -CONFIG_SOFLE_BONGO_CAT_BOTTOM);
#endif

#if IS_ENABLED(CONFIG_ZMK_WIDGET_WPM_STATUS)
    zmk_widget_wpm_status_init(&wpm_status_widget, screen);
    lv_obj_align(zmk_widget_wpm_status_obj(&wpm_status_widget), LV_ALIGN_BOTTOM_RIGHT, 0, 0);
#endif
    return screen;
}
