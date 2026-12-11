/*
 * Caps / Num / Scroll Lock indicators for the Sofle status screen. See lock_indicators.c.
 */

#pragma once

#include <lvgl.h>

/* Create the three labels on the given screen, at their fixed spots, and start following the
 * computer's lock lights.
 */
void sofle_lock_indicators_create(lv_obj_t *parent);
