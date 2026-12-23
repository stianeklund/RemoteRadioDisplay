// Runs on the host, as passband_from_radio has no ESP-IDF or LVGL dependency:
//   clang -c -I $IDF_PATH/components/unity/unity/src $IDF_PATH/components/unity/unity/src/unity.c -o unity.o
//   clang++ -std=c++20 -I $IDF_PATH/components/unity/unity/src -I main/ui/components \
//       test/test_passband_from_radio.cpp main/ui/components/passband_from_radio.cpp unity.o -o from_radio_test

#include "passband_from_radio.h"
#include "unity.h"

namespace {

constexpr int kLsb = 1, kUsb = 2, kCw = 3, kFm = 4, kAm = 5, kFsk = 6, kCwR = 7, kFskR = 9;
constexpr int kDataLsb = 11, kDataUsb = 12;

RadioFilterReadings readings(int cat_mode, int sh_index, int sl_index) {
    return {.cat_mode = cat_mode, .data_mode = false, .ssb_width_shift = false, .ssb_data_width_shift = false,
            .sh_index = sh_index, .sl_index = sl_index, .fw_hz = 0, .cw_pitch_hz = 650,
            .cw_shift_hz = 0, .notch = PassbandNotch::Off, .notch_position = -1};
}

void expect_cuts(const RadioFilterReadings &r, PassbandMode mode, int low_hz, int high_hz) {
    const std::optional<PassbandState> state = passband_from_radio(r);
    TEST_ASSERT_TRUE(state.has_value());
    TEST_ASSERT_EQUAL_INT(static_cast<int>(mode), static_cast<int>(state->mode));
    TEST_ASSERT_EQUAL_INT(low_hz, state->low_cut_hz);
    TEST_ASSERT_EQUAL_INT(high_hz, state->high_cut_hz);
}

void expect_unknown(const RadioFilterReadings &r) { TEST_ASSERT_FALSE(passband_from_radio(r).has_value()); }

void test_ssb_high_and_low_cut() {
    expect_cuts(readings(kUsb, 8, 2), PassbandMode::Audio, 100, 2600);  // As logged from the radio
    expect_cuts(readings(kLsb, 0, 0), PassbandMode::Audio, 0, 1000);
    expect_cuts(readings(kUsb, 13, 11), PassbandMode::Audio, 1000, 5000);
}

void test_ssb_width_and_shift() {
    RadioFilterReadings r = readings(kUsb, 6, 9);  // Shift 1600, width 600
    r.ssb_width_shift = true;
    expect_cuts(r, PassbandMode::Audio, 1300, 1900);
}

void test_wide_filter_at_low_shift_stops_at_zero() {
    RadioFilterReadings r = readings(kLsb, 0, 13);  // Shift 1000, width 2500
    r.ssb_width_shift = true;
    expect_cuts(r, PassbandMode::Audio, 0, 2250);
}

void test_data_mode_selects_its_own_menu() {
    RadioFilterReadings r = readings(kUsb, 5, 10);  // 900..2000 as cuts, shift 1500 width 1000 otherwise
    r.ssb_data_width_shift = true;
    expect_cuts(r, PassbandMode::Audio, 900, 2000);
    r.data_mode = true;
    expect_cuts(r, PassbandMode::Audio, 1000, 2000);
    r.ssb_data_width_shift = false;
    r.ssb_width_shift = true;
    expect_cuts(r, PassbandMode::Audio, 900, 2000);
}

void test_data_mode_codes_use_the_data_menu() {
    RadioFilterReadings r = readings(kDataLsb, 5, 10);
    r.ssb_width_shift = true;
    expect_cuts(r, PassbandMode::Audio, 900, 2000);
    r.cat_mode = kDataUsb;
    r.ssb_data_width_shift = true;
    expect_cuts(r, PassbandMode::Audio, 1000, 2000);
}

void test_am_has_its_own_tables() {
    expect_cuts(readings(kAm, 0, 0), PassbandMode::Audio, 0, 2500);
    expect_cuts(readings(kAm, 3, 3), PassbandMode::Audio, 300, 5000);
}

void test_fm_ignores_width_shift_menu() {
    RadioFilterReadings r = readings(kFm, 10, 4);
    r.ssb_width_shift = true;
    expect_cuts(r, PassbandMode::Audio, 300, 3000);
}

void test_index_above_table_is_clamped() {
    expect_cuts(readings(kUsb, 99, 99), PassbandMode::Audio, 1000, 5000);
    expect_cuts(readings(kAm, 99, 99), PassbandMode::Audio, 300, 5000);
}

void test_cw_and_fsk_are_centred_on_pitch() {
    for (const int mode : {kCw, kCwR, kFsk, kFskR}) {
        RadioFilterReadings r = readings(mode, -1, -1);
        r.fw_hz = 500;
        const std::optional<PassbandState> state = passband_from_radio(r);
        TEST_ASSERT_TRUE(state.has_value());
        TEST_ASSERT_EQUAL_INT(static_cast<int>(PassbandMode::Cw), static_cast<int>(state->mode));
        TEST_ASSERT_EQUAL_INT(500, state->cw_width_hz);
        TEST_ASSERT_EQUAL_INT(650, state->cw_pitch_hz);
        TEST_ASSERT_EQUAL_INT(650, state->cw_center_hz);
    }
}

void test_cw_shift_is_the_filter_centre() {
    for (const int mode : {kCw, kCwR}) {
        RadioFilterReadings r = readings(mode, -1, -1);
        r.fw_hz = 500;
        r.cw_shift_hz = 900;
        TEST_ASSERT_EQUAL_INT(900, passband_from_radio(r)->cw_center_hz);
        TEST_ASSERT_EQUAL_INT(650, passband_from_radio(r)->cw_pitch_hz);
    }
}

void test_fsk_ignores_the_cw_shift() {
    RadioFilterReadings r = readings(kFsk, -1, -1);
    r.fw_hz = 500;
    r.cw_shift_hz = 900;
    TEST_ASSERT_EQUAL_INT(650, passband_from_radio(r)->cw_center_hz);
}

void test_lsb_is_drawn_like_usb() {
    const std::optional<PassbandState> lsb = passband_from_radio(readings(kLsb, 8, 2));
    const std::optional<PassbandState> usb = passband_from_radio(readings(kUsb, 8, 2));
    TEST_ASSERT_TRUE(lsb->mode == usb->mode);
    TEST_ASSERT_EQUAL_INT(usb->low_cut_hz, lsb->low_cut_hz);
    TEST_ASSERT_EQUAL_INT(usb->high_cut_hz, lsb->high_cut_hz);
}

void test_manual_notch_position() {
    for (const int mode : {kLsb, kUsb, kDataLsb, kDataUsb, kCw, kCwR, kFsk, kFskR}) {
        RadioFilterReadings r = readings(mode, 3, 3);
        r.fw_hz = 500;
        r.notch = PassbandNotch::Wide;
        r.notch_position = 0;
        TEST_ASSERT_TRUE(passband_from_radio(r)->notch == PassbandNotch::Wide);
        TEST_ASSERT_EQUAL_INT(300, passband_from_radio(r)->notch_hz);
        r.notch_position = 127;
        TEST_ASSERT_EQUAL_INT(3000, passband_from_radio(r)->notch_hz);
        r.notch_position = 999;
        TEST_ASSERT_EQUAL_INT(3000, passband_from_radio(r)->notch_hz);
    }
}

void test_no_notch_line_until_its_position_is_reported() {
    RadioFilterReadings r = readings(kUsb, 3, 3);
    r.notch = PassbandNotch::Normal;
    TEST_ASSERT_TRUE(passband_from_radio(r)->notch == PassbandNotch::Off);
}

void test_am_and_fm_have_no_manual_notch() {
    for (const int mode : {kAm, kFm}) {
        RadioFilterReadings r = readings(mode, 3, 3);
        r.notch = PassbandNotch::Normal;
        r.notch_position = 44;
        TEST_ASSERT_TRUE(passband_from_radio(r)->notch == PassbandNotch::Off);
    }
}

void test_unknown_until_reported() {
    for (const int mode : {kLsb, kUsb, kFm, kAm, kDataLsb, kDataUsb}) {
        expect_unknown(readings(mode, -1, 3));
        expect_unknown(readings(mode, 3, -1));
    }
    expect_unknown(readings(kCw, 3, 3));
}

void test_fm_narrow_flag_is_not_a_cw_width() {
    RadioFilterReadings r = readings(kCw, 3, 3);
    r.fw_hz = 1;
    expect_unknown(r);
}

void test_modes_without_a_filter() {
    for (const int mode : {0, 8, 10, 13, -1}) expect_unknown(readings(mode, 3, 3));
}

}  // namespace

void setUp() {}
void tearDown() {}

int main() {
    UNITY_BEGIN();
    RUN_TEST(test_ssb_high_and_low_cut);
    RUN_TEST(test_ssb_width_and_shift);
    RUN_TEST(test_wide_filter_at_low_shift_stops_at_zero);
    RUN_TEST(test_data_mode_selects_its_own_menu);
    RUN_TEST(test_data_mode_codes_use_the_data_menu);
    RUN_TEST(test_am_has_its_own_tables);
    RUN_TEST(test_fm_ignores_width_shift_menu);
    RUN_TEST(test_index_above_table_is_clamped);
    RUN_TEST(test_cw_and_fsk_are_centred_on_pitch);
    RUN_TEST(test_cw_shift_is_the_filter_centre);
    RUN_TEST(test_fsk_ignores_the_cw_shift);
    RUN_TEST(test_lsb_is_drawn_like_usb);
    RUN_TEST(test_manual_notch_position);
    RUN_TEST(test_no_notch_line_until_its_position_is_reported);
    RUN_TEST(test_am_and_fm_have_no_manual_notch);
    RUN_TEST(test_unknown_until_reported);
    RUN_TEST(test_fm_narrow_flag_is_not_a_cw_width);
    RUN_TEST(test_modes_without_a_filter);
    return UNITY_END();
}
