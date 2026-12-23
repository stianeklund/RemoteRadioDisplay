/**
 * @file passband_from_radio.h
 * @brief Decode the TS-590SG's filter settings into a passband to draw
 *
 * No LVGL or ESP-IDF dependency, so it can be tested on the host.
 */

#pragma once

#include <optional>

#include "passband_geometry.h"

/** Raw CAT values. What SH and SL mean depends on all the others. */
struct RadioFilterReadings {
    int cat_mode;               // MD code, or 11/12 for the DATA-LSB/USB codes in IF
    bool data_mode;             // DA
    bool ssb_width_shift;       // EX028: SH/SL are shift/width instead of high/low cut
    bool ssb_data_width_shift;  // EX029: the same for SSB-DATA
    int sh_index;               // -1 until the radio has reported it
    int sl_index;               // -1 until the radio has reported it
    int fw_hz;                  // CW and FSK width. FM reuses FW as a 0/1 flag.
    int cw_pitch_hz;            // EX040
    int cw_shift_hz;            // IS: centre of the CW filter, 0 until the radio has reported it
    PassbandNotch notch;        // NT. Auto notch counts as Off: it has no position.
    int notch_position;         // BP, 0-127. -1 until the radio has reported it
};

/** @return The passband, or nullopt if the mode has none or it is not known yet */
std::optional<PassbandState> passband_from_radio(const RadioFilterReadings &readings);
