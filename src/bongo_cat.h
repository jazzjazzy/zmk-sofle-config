/*
 * Bongo Cat widget for the Sofle status screen. See bongo_cat.c.
 */

#pragma once

#include <lvgl.h>

/* Create the cat on the given screen and start reacting to key presses. Returns the image object,
 * for positioning.
 */
lv_obj_t *sofle_bongo_cat_create(lv_obj_t *parent);
