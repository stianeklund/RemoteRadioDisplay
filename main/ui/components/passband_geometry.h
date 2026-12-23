/**
 * @file passband_geometry.h
 * @brief Filter settings to pixels: pure maths for the passband scope
 *
 * No LVGL or ESP-IDF dependency, so it can be tested on the host.
 * X positions are pixel edges, not centres: 0.0 is the left edge of the widget.
 */

#pragma once

#include <cstddef>
#include <cstdint>

enum class PassbandMode : uint8_t {
    Audio,  // SSB, AM and FM: audio frequency rises to the right, in LSB too
    Cw,
};

enum class PassbandNotch : uint8_t {
    Off,
    Normal,
    Wide,
};

struct PassbandState {
    PassbandMode mode = PassbandMode::Audio;
    // SSB, AM and FM: edges of the audio passband
    uint16_t low_cut_hz = 200;
    uint16_t high_cut_hz = 2400;
    // CW: filter width and centre. The middle of the axis is the pitch.
    uint16_t cw_width_hz = 500;
    uint16_t cw_center_hz = 800;
    uint16_t cw_pitch_hz = 800;
    // Manual notch only. Auto notch has no position to draw.
    PassbandNotch notch = PassbandNotch::Off;
    uint16_t notch_hz = 1500;
};

/** Pixel dimensions of the scope for one display target. */
struct PassbandLayout {
    int width;             // Widget width
    int axis_left;         // First and last+1 pixel column of the baseline
    int axis_right;
    int mask_height;       // Trapezoid height
    float zero_hz_x;       // Position of 0 Hz in SSB, AM and FM
    float ssb_span;        // Pixels covered by 0..5000 Hz in SSB, AM and FM
    float cw_min_width;    // Pixel width of the narrowest (50 Hz) CW filter
    float cw_max_width;    // Pixel width of the widest (2500 Hz) CW filter
    float slope_width;     // Horizontal run of a trapezoid side
    float stroke;          // Outline thickness
    uint8_t fill_alpha;    // Opacity inside the outline. 255 gives a solid block.
    float notch_half_normal;
    float notch_half_wide;
};

/** Everything that moves. All values are animated independently. */
struct PassbandGeometry {
    float left;            // Trapezoid edges at half height
    float right;
    float notch;
    float notch_half;
    float notch_opacity;   // 0..1
};

PassbandGeometry passband_geometry(const PassbandLayout &layout, const PassbandState &state);

/**
 * @brief Move every value a fraction of the way towards the target
 * @return true while anything is still moving
 */
bool passband_ease(PassbandGeometry &current, const PassbandGeometry &target, float fraction);

/**
 * @brief Render the outlined, filled trapezoid as an A8 mask
 * @param mask width * mask_height bytes, row 0 at the top
 */
void passband_render_mask(const PassbandLayout &layout, const PassbandGeometry &geometry, uint8_t *mask);
