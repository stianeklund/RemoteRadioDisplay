/**
 * @file ui_passband_scope.h
 * @brief Animated receive-filter display: passband and manual notch
 *
 * Call from the LVGL task, or with the LVGL lock held.
 */

#pragma once

#include "lvgl.h"
#include "passband_geometry.h"

/**
 * @brief Create the scope. It is freed together with its parent.
 * @return The widget, or nullptr if out of memory
 */
lv_obj_t *ui_passband_scope_create(lv_obj_t *parent);

/** What the passband looks like */
enum class PassbandStyle {
    Combined,  // Outline with a tinted fill, standing on the line
    Solid,     // Filled block, set off from the line by a small gap
};

/** Glide to new filter settings. Safe to call while a move is in progress. */
void ui_passband_scope_set_state(lv_obj_t *scope, const PassbandState &state);

/** Combined until set */
void ui_passband_scope_set_style(lv_obj_t *scope, PassbandStyle style);
