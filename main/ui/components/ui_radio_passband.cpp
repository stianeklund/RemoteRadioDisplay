#include "ui_radio_passband.h"

#include "cat_parser.h"
#include "passband_from_radio.h"
#include "radio/radio_subjects.h"
#include "ui_passband_scope.h"

namespace {

PassbandNotch manual_notch(notch_mode_t mode) {
    switch (mode) {
        case NOTCH_MANUAL_NORMAL: return PassbandNotch::Normal;
        case NOTCH_MANUAL_WIDE: return PassbandNotch::Wide;
        default: return PassbandNotch::Off;
    }
}

}  // namespace

void ui_radio_passband_refresh(lv_obj_t *scope, int cat_mode) {
    if (scope == nullptr) return;

    const RadioFilterReadings readings = {
        .cat_mode = cat_mode,
        .data_mode = lv_subject_get_int(&radio_data_mode_subject) != 0,
        .ssb_width_shift = lv_subject_get_int(&radio_ssb_filter_mode_subject) == 1,
        .ssb_data_width_shift = lv_subject_get_int(&radio_ssb_data_filter_mode_subject) == 1,
        .sh_index = static_cast<int>(lv_subject_get_int(&radio_sh_filter_subject)),
        .sl_index = static_cast<int>(lv_subject_get_int(&radio_sl_filter_subject)),
        .fw_hz = static_cast<int>(lv_subject_get_int(&radio_cw_bandwidth_subject)),
        .cw_pitch_hz = static_cast<int>(lv_subject_get_int(&radio_cw_pitch_hz_subject)),
        .cw_shift_hz = static_cast<int>(lv_subject_get_int(&radio_cw_shift_hz_subject)),
        .notch = manual_notch(static_cast<notch_mode_t>(lv_subject_get_int(&radio_notch_subject))),
        .notch_position = static_cast<int>(lv_subject_get_int(&radio_notch_freq_subject)),
    };
    const std::optional<PassbandState> state = passband_from_radio(readings);
    lv_obj_set_flag(scope, LV_OBJ_FLAG_HIDDEN, !state.has_value());
    if (state) ui_passband_scope_set_state(scope, *state);
}
