#include "passband_from_radio.h"

#include <algorithm>
#include <iterator>

namespace {

constexpr uint16_t kHighCutHz[] = {1000, 1200, 1400, 1600, 1800, 2000, 2200,
                                   2400, 2600, 2800, 3000, 3400, 4000, 5000};
constexpr uint16_t kLowCutHz[] = {0, 50, 100, 200, 300, 400, 500, 600, 700, 800, 900, 1000};
constexpr uint16_t kShiftHz[] = {1000, 1100, 1200, 1300, 1400, 1500, 1600,
                                 1700, 1750, 1800, 1900, 2000, 2100, 2210};
constexpr uint16_t kWidthHz[] = {50, 80, 100, 150, 200, 250, 300, 400, 500, 600, 1000, 1500, 2000, 2500};
constexpr uint16_t kAmHighCutHz[] = {2500, 3000, 4000, 5000};
constexpr uint16_t kAmLowCutHz[] = {0, 100, 200, 300};
constexpr int kMinFskCwWidthHz = 50;  // Anything lower is unset or the FM narrow flag

// Kenwood does not publish what BP means in Hz. These limits are an estimate, so the line is
// near the notch but not exactly on it until they are measured at the radio.
constexpr int kNotchMaxPosition = 127;
constexpr int kNotchMinHz = 300;
constexpr int kNotchMaxHz = 3000;

// The radio clamps indices above a table's end, so do the same
template <size_t N>
int lookup(const uint16_t (&table)[N], int index) {
    return table[std::min<size_t>(index, N - 1)];
}

PassbandState from_cuts(int low_hz, int high_hz) {
    PassbandState state;
    state.mode = PassbandMode::Audio;
    state.low_cut_hz = static_cast<uint16_t>(low_hz);
    state.high_cut_hz = static_cast<uint16_t>(high_hz);
    return state;
}

std::optional<PassbandState> from_ssb(bool width_shift, const RadioFilterReadings &r) {
    if (r.sh_index < 0 || r.sl_index < 0) return std::nullopt;
    if (!width_shift) return from_cuts(lookup(kLowCutHz, r.sl_index), lookup(kHighCutHz, r.sh_index));

    // Shift is the centre of the passband. Wide filters at low shifts reach below 0 Hz.
    const int center = lookup(kShiftHz, r.sh_index);
    const int half_width = lookup(kWidthHz, r.sl_index) / 2;
    return from_cuts(std::max(0, center - half_width), center + half_width);
}

std::optional<PassbandState> filter_from_radio(const RadioFilterReadings &r) {
    const bool ssb_width_shift = r.data_mode ? r.ssb_data_width_shift : r.ssb_width_shift;

    switch (r.cat_mode) {
        case 1:  // LSB
        case 2:  // USB
            return from_ssb(ssb_width_shift, r);
        case 11:  // DATA-LSB
        case 12:  // DATA-USB
            return from_ssb(r.ssb_data_width_shift, r);
        case 4:  // FM
            if (r.sh_index < 0 || r.sl_index < 0) return std::nullopt;
            return from_cuts(lookup(kLowCutHz, r.sl_index), lookup(kHighCutHz, r.sh_index));
        case 5:  // AM
            if (r.sh_index < 0 || r.sl_index < 0) return std::nullopt;
            return from_cuts(lookup(kAmLowCutHz, r.sl_index), lookup(kAmHighCutHz, r.sh_index));
        case 3:    // CW
        case 7:    // CW-R
        case 6:    // FSK
        case 9: {  // FSK-R
            if (r.fw_hz < kMinFskCwWidthHz) return std::nullopt;
            PassbandState state;
            state.mode = PassbandMode::Cw;
            state.cw_width_hz = static_cast<uint16_t>(r.fw_hz);
            state.cw_pitch_hz = static_cast<uint16_t>(r.cw_pitch_hz);
            // FSK has no shift, and its filter always sits on the tone
            const bool shifted = (r.cat_mode == 3 || r.cat_mode == 7) && r.cw_shift_hz > 0;
            state.cw_center_hz = shifted ? static_cast<uint16_t>(r.cw_shift_hz) : state.cw_pitch_hz;
            return state;
        }
        default: return std::nullopt;
    }
}

// The radio has a manual notch in SSB, CW and FSK only
void add_notch(PassbandState &state, const RadioFilterReadings &r) {
    if (r.cat_mode == 4 || r.cat_mode == 5 || r.notch_position < 0) return;

    const int position = std::min(r.notch_position, kNotchMaxPosition);
    state.notch = r.notch;
    state.notch_hz = static_cast<uint16_t>(kNotchMinHz + position * (kNotchMaxHz - kNotchMinHz) / kNotchMaxPosition);
}

}  // namespace

std::optional<PassbandState> passband_from_radio(const RadioFilterReadings &r) {
    std::optional<PassbandState> state = filter_from_radio(r);
    if (state) add_notch(*state, r);
    return state;
}
