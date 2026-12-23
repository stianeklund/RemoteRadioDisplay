/**
 * @file ui_radio_passband.h
 * @brief Shows the radio's current receive filter on a passband scope
 */

#pragma once

#include "lvgl.h"

/**
 * @brief Read the radio's filter subjects and update the scope, or hide it if there is nothing to show
 * @param scope Created by ui_passband_scope_create()
 * @param cat_mode Operating mode as reported by MD or IF
 */
void ui_radio_passband_refresh(lv_obj_t *scope, int cat_mode);
