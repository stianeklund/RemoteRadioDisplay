// Runs on the host, as passband_geometry has no ESP-IDF or LVGL dependency:
//   clang -c -I $IDF_PATH/components/unity/unity/src $IDF_PATH/components/unity/unity/src/unity.c -o unity.o
//   clang++ -std=c++20 -I $IDF_PATH/components/unity/unity/src -I main/ui/components \
//       test/test_passband_geometry.cpp main/ui/components/passband_geometry.cpp unity.o -o passband_test

#include <algorithm>
#include <cmath>
#include <vector>

#include "passband_geometry.h"
#include "unity.h"

namespace {

constexpr PassbandLayout kLayout = {
    .width = 147, .axis_left = 10, .axis_right = 137, .mask_height = 36,
    .zero_hz_x = 20.5f, .ssb_span = 111.0f,
    .cw_min_width = 12.0f, .cw_max_width = 100.0f, .slope_width = 11.0f, .stroke = 2.0f, .fill_alpha = 107,
    .notch_half_normal = 1.0f, .notch_half_wide = 2.5f,
};
constexpr float kMiddle = 73.5f;
constexpr uint16_t kCwWidths[] = {50, 80, 100, 150, 200, 250, 300, 400, 500, 600, 1000, 1500, 2000, 2500};
constexpr uint8_t kGuard = 0xA5;

PassbandState ssb(PassbandMode mode, uint16_t low, uint16_t high) {
    PassbandState state;
    state.mode = mode;
    state.low_cut_hz = low;
    state.high_cut_hz = high;
    return state;
}

PassbandState cw(uint16_t width, uint16_t center) {
    PassbandState state;
    state.mode = PassbandMode::Cw;
    state.cw_width_hz = width;
    state.cw_center_hz = center;
    return state;
}

float width_of(const PassbandGeometry &g) { return g.right - g.left; }

// Renders between guard rows and checks that they survive
std::vector<uint8_t> render(const PassbandGeometry &g) {
    const size_t size = kLayout.width * kLayout.mask_height;
    std::vector<uint8_t> buffer(size + 2 * kLayout.width, kGuard);
    passband_render_mask(kLayout, g, buffer.data() + kLayout.width);
    for (int i = 0; i < kLayout.width; ++i) {
        TEST_ASSERT_EQUAL_HEX8(kGuard, buffer[i]);
        TEST_ASSERT_EQUAL_HEX8(kGuard, buffer[kLayout.width + size + i]);
    }
    return {buffer.begin() + kLayout.width, buffer.begin() + kLayout.width + size};
}

}  // namespace

void setUp() {}
void tearDown() {}

void test_usb_edges_follow_the_cut_frequencies() {
    const PassbandGeometry g = passband_geometry(kLayout, ssb(PassbandMode::Audio, 200, 2400));
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 24.94f, g.left);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 73.78f, g.right);
}

void test_widest_ssb_filter_fits_on_the_axis() {
    const PassbandGeometry g = passband_geometry(kLayout, ssb(PassbandMode::Audio, 0, 5000));
    TEST_ASSERT_TRUE(g.left - kLayout.slope_width / 2.0f >= kLayout.axis_left);
    TEST_ASSERT_TRUE(g.right + kLayout.slope_width / 2.0f <= kLayout.axis_right);
}

void test_equal_or_crossed_cuts_stay_visible() {
    const PassbandGeometry equal = passband_geometry(kLayout, ssb(PassbandMode::Audio, 1000, 1000));
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 4.0f, width_of(equal));
    const PassbandGeometry crossed = passband_geometry(kLayout, ssb(PassbandMode::Audio, 2000, 1000));
    TEST_ASSERT_TRUE(crossed.right > crossed.left);
}

void test_every_cw_width_step_is_visible() {
    float previous = 0.0f;
    for (uint16_t width : kCwWidths) {
        const PassbandGeometry g = passband_geometry(kLayout, cw(width, 800));
        TEST_ASSERT_TRUE(width_of(g) >= previous + 3.0f);
        TEST_ASSERT_FLOAT_WITHIN(0.01f, kMiddle, (g.left + g.right) / 2.0f);
        previous = width_of(g);
    }
    TEST_ASSERT_FLOAT_WITHIN(0.01f, kLayout.cw_max_width, previous);
}

PassbandGeometry shifted_cw(uint16_t width, uint16_t center, uint16_t pitch) {
    PassbandState state = cw(width, center);
    state.cw_pitch_hz = pitch;
    return passband_geometry(kLayout, state);
}

void test_cw_shift_moves_the_filter_symmetrically() {
    const PassbandGeometry up = shifted_cw(500, 750, 650);
    const PassbandGeometry down = shifted_cw(500, 550, 650);
    TEST_ASSERT_TRUE(up.left + up.right > 2.0f * kMiddle);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 4.0f * kMiddle, up.left + up.right + down.left + down.right);
}

void test_every_cw_shift_step_moves_and_stays_on_the_axis() {
    for (int pitch = 300; pitch <= 1000; pitch += 50) {
        for (uint16_t width : kCwWidths) {
            float previous = -1000.0f;
            for (int center = 300; center <= 1000; center += 50) {
                const PassbandGeometry g = shifted_cw(width, center, pitch);
                const float slope = std::min(kLayout.slope_width, width_of(g) * 0.7f);
                TEST_ASSERT_TRUE(g.left > previous);
                TEST_ASSERT_TRUE(g.left - slope / 2.0f >= kLayout.axis_left - 0.01f);
                TEST_ASSERT_TRUE(g.right + slope / 2.0f <= kLayout.axis_right + 0.01f);
                previous = g.left;
            }
        }
    }
}

void test_shifted_cw_filter_keeps_its_width() {
    TEST_ASSERT_FLOAT_WITHIN(0.01f, width_of(shifted_cw(500, 650, 650)), width_of(shifted_cw(500, 1000, 650)));
}

void test_cw_notch_at_the_filter_edge_is_drawn_on_the_edge() {
    for (uint16_t center : {500, 800, 1000}) {
        PassbandState state = cw(500, center);
        state.notch_hz = center + 250;
        const PassbandGeometry g = passband_geometry(kLayout, state);
        TEST_ASSERT_FLOAT_WITHIN(0.01f, g.right, g.notch);
    }
}

void test_notch_type_sets_thickness_and_visibility() {
    PassbandState state;
    TEST_ASSERT_EQUAL_FLOAT(0.0f, passband_geometry(kLayout, state).notch_opacity);
    state.notch = PassbandNotch::Normal;
    TEST_ASSERT_EQUAL_FLOAT(1.0f, passband_geometry(kLayout, state).notch_half);
    state.notch = PassbandNotch::Wide;
    TEST_ASSERT_EQUAL_FLOAT(2.5f, passband_geometry(kLayout, state).notch_half);
    TEST_ASSERT_EQUAL_FLOAT(1.0f, passband_geometry(kLayout, state).notch_opacity);
}

void test_easing_settles_exactly_without_overshoot() {
    PassbandGeometry current = passband_geometry(kLayout, ssb(PassbandMode::Audio, 200, 2400));
    const PassbandGeometry target = passband_geometry(kLayout, ssb(PassbandMode::Audio, 200, 5000));
    int steps = 0;
    float previous = current.right;
    while (passband_ease(current, target, 0.3f)) {
        TEST_ASSERT_TRUE(current.right > previous && current.right <= target.right);
        previous = current.right;
        TEST_ASSERT_TRUE(++steps < 30);
    }
    TEST_ASSERT_EQUAL_FLOAT(target.right, current.right);
    TEST_ASSERT_FALSE(passband_ease(current, target, 0.3f));
}

void test_notch_fades_in_at_its_own_position() {
    PassbandState state;
    PassbandGeometry current = passband_geometry(kLayout, state);
    state.notch = PassbandNotch::Wide;
    state.notch_hz = 2300;
    const PassbandGeometry target = passband_geometry(kLayout, state);
    TEST_ASSERT_TRUE(passband_ease(current, target, 0.3f));
    TEST_ASSERT_EQUAL_FLOAT(target.notch, current.notch);
    TEST_ASSERT_EQUAL_FLOAT(target.notch_half, current.notch_half);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 0.3f, current.notch_opacity);
}

void test_mask_has_outline_and_tint() {
    const PassbandGeometry g = passband_geometry(kLayout, ssb(PassbandMode::Audio, 200, 5000));
    const std::vector<uint8_t> mask = render(g);
    const auto at = [&](int x, int y) { return mask[y * kLayout.width + x]; };
    TEST_ASSERT_EQUAL_UINT8(255, at(80, 0));
    TEST_ASSERT_EQUAL_UINT8(255, at(80, 1));
    TEST_ASSERT_EQUAL_UINT8(107, at(80, 2));
    TEST_ASSERT_EQUAL_UINT8(107, at(80, 35));
    TEST_ASSERT_EQUAL_UINT8(0, at(12, 0));
}

void test_solid_fill_has_no_visible_outline() {
    PassbandLayout solid = kLayout;
    solid.fill_alpha = 255;
    const PassbandGeometry g = passband_geometry(solid, ssb(PassbandMode::Audio, 200, 2400));
    std::vector<uint8_t> mask(solid.width * solid.mask_height);
    passband_render_mask(solid, g, mask.data());
    for (int y = 0; y < solid.mask_height; ++y) {
        // Only the two edge columns of a row may be partly covered
        int partly_covered = 0;
        for (int x = 0; x < solid.width; ++x) {
            const uint8_t value = mask[y * solid.width + x];
            if (value > 0 && value < 254) ++partly_covered;
        }
        TEST_ASSERT_LESS_OR_EQUAL_INT(2, partly_covered);
    }
}

void test_mask_stays_inside_the_axis_for_any_position() {
    for (float left = -60.0f; left < 200.0f; left += 0.37f) {
        for (float width : {0.0f, 0.5f, 4.0f, 11.3f, 60.0f, 300.0f}) {
            PassbandGeometry g = {};
            g.left = left;
            g.right = left + width;
            const std::vector<uint8_t> mask = render(g);
            for (int y = 0; y < kLayout.mask_height; ++y) {
                for (int x = 0; x < kLayout.width; ++x) {
                    if (x >= kLayout.axis_left && x < kLayout.axis_right) continue;
                    TEST_ASSERT_EQUAL_UINT8(0, mask[y * kLayout.width + x]);
                }
            }
        }
    }
}

void test_mask_moves_smoothly_between_pixels() {
    PassbandGeometry g = {};
    double previous = -1.0;
    for (float right = 60.0f; right < 62.0f; right += 0.05f) {
        g.left = 20.0f;
        g.right = right;
        double sum = 0.0;
        for (uint8_t value : render(g)) sum += value;
        if (previous >= 0.0) TEST_ASSERT_TRUE(sum > previous && sum - previous < 36 * 255 * 0.05 * 1.5);
        previous = sum;
    }
}

int main() {
    UNITY_BEGIN();
    RUN_TEST(test_usb_edges_follow_the_cut_frequencies);
    RUN_TEST(test_widest_ssb_filter_fits_on_the_axis);
    RUN_TEST(test_equal_or_crossed_cuts_stay_visible);
    RUN_TEST(test_every_cw_width_step_is_visible);
    RUN_TEST(test_cw_shift_moves_the_filter_symmetrically);
    RUN_TEST(test_every_cw_shift_step_moves_and_stays_on_the_axis);
    RUN_TEST(test_shifted_cw_filter_keeps_its_width);
    RUN_TEST(test_cw_notch_at_the_filter_edge_is_drawn_on_the_edge);
    RUN_TEST(test_notch_type_sets_thickness_and_visibility);
    RUN_TEST(test_easing_settles_exactly_without_overshoot);
    RUN_TEST(test_notch_fades_in_at_its_own_position);
    RUN_TEST(test_mask_has_outline_and_tint);
    RUN_TEST(test_solid_fill_has_no_visible_outline);
    RUN_TEST(test_mask_stays_inside_the_axis_for_any_position);
    RUN_TEST(test_mask_moves_smoothly_between_pixels);
    return UNITY_END();
}
