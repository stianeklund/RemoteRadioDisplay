#include "passband_geometry.h"

#include <algorithm>
#include <cmath>
#include <cstring>

namespace {

constexpr float kAxisMaxHz = 5000.0f;      // Highest high-cut the radio offers
constexpr float kCwMinWidthHz = 50.0f;     // FW range in CW
constexpr float kCwMaxWidthHz = 2500.0f;
constexpr float kCwShiftMinHz = 300.0f;    // IS range in CW, the same as the pitch range
constexpr float kCwShiftMaxHz = 1000.0f;
constexpr float kMinWidthPx = 4.0f;        // Keeps the narrowest SSB widths visible
constexpr float kSlopeToWidthLimit = 0.7f; // Leaves a flat top on narrow filters
constexpr float kSettledPx = 0.06f;
constexpr float kSettledOpacity = 0.01f;

// Logarithmic, so every CW width step stays visible. Linear below 50 Hz, where a
// log scale would diverge, which also keeps small shifts proportional.
float cw_width_to_px(const PassbandLayout &layout, float hz) {
    const float magnitude = std::fabs(hz);
    float px;
    if (magnitude < kCwMinWidthHz) {
        px = layout.cw_min_width * magnitude / kCwMinWidthHz;
    } else {
        const float position = std::log(magnitude / kCwMinWidthHz) / std::log(kCwMaxWidthHz / kCwMinWidthHz);
        px = layout.cw_min_width + (layout.cw_max_width - layout.cw_min_width) * position;
    }
    return std::copysign(px, hz);
}

// The width scale is far too stretched for shifts: a shifted filter would run off the
// axis. Instead, the largest shift the radio allows takes the filter to the axis end.
float cw_shift_to_px(const PassbandLayout &layout, float half_width, float shift_hz, float pitch_hz) {
    const float slope = std::min(layout.slope_width, 2.0f * half_width * kSlopeToWidthLimit);
    const float room = (layout.axis_right - layout.axis_left) / 2.0f - half_width - slope / 2.0f;
    const float largest_shift = std::max(kCwShiftMaxHz - pitch_hz, pitch_hz - kCwShiftMinHz);
    return std::max(0.0f, room) * std::clamp(shift_hz / largest_shift, -1.0f, 1.0f);
}

float coverage(float begin, float end, int x) {
    return std::max(0.0f, std::min(end, x + 1.0f) - std::max(begin, static_cast<float>(x)));
}

bool ease_value(float &current, float target, float fraction, float settled) {
    const float delta = target - current;
    if (std::fabs(delta) <= settled) {
        current = target;
        return false;
    }
    current += delta * fraction;
    return true;
}

}  // namespace

PassbandGeometry passband_geometry(const PassbandLayout &layout, const PassbandState &state) {
    PassbandGeometry g = {};
    const float middle = layout.width / 2.0f;

    switch (state.mode) {
        case PassbandMode::Audio: {
            const auto to_px = [&](float hz) { return layout.zero_hz_x + hz * layout.ssb_span / kAxisMaxHz; };
            g.left = to_px(std::min(state.low_cut_hz, state.high_cut_hz));
            g.right = to_px(std::max(state.low_cut_hz, state.high_cut_hz));
            g.notch = to_px(state.notch_hz);
            break;
        }
        case PassbandMode::Cw: {
            const float pitch = state.cw_pitch_hz;
            const float half = cw_width_to_px(layout, state.cw_width_hz) / 2.0f;
            const float center = middle + cw_shift_to_px(layout, half, state.cw_center_hz - pitch, pitch);
            g.left = center - half;
            g.right = center + half;
            // Relative to the filter, so a notch on its edge is drawn on its edge
            g.notch = center + cw_width_to_px(layout, 2.0f * (state.notch_hz - state.cw_center_hz)) / 2.0f;
            break;
        }
    }

    if (g.right - g.left < kMinWidthPx) {
        const float center = (g.left + g.right) / 2.0f;
        g.left = center - kMinWidthPx / 2.0f;
        g.right = center + kMinWidthPx / 2.0f;
    }

    g.notch_half = state.notch == PassbandNotch::Wide ? layout.notch_half_wide : layout.notch_half_normal;
    g.notch_opacity = state.notch == PassbandNotch::Off ? 0.0f : 1.0f;
    return g;
}

bool passband_ease(PassbandGeometry &current, const PassbandGeometry &target, float fraction) {
    // A notch that is appearing fades in at its position instead of sliding in from the old one
    if (current.notch_opacity == 0.0f) {
        current.notch = target.notch;
        current.notch_half = target.notch_half;
    }

    // Non-short-circuiting on purpose: every value has to advance on every step
    bool moving = false;
    moving |= ease_value(current.left, target.left, fraction, kSettledPx);
    moving |= ease_value(current.right, target.right, fraction, kSettledPx);
    moving |= ease_value(current.notch, target.notch, fraction, kSettledPx);
    moving |= ease_value(current.notch_half, target.notch_half, fraction, kSettledPx);
    moving |= ease_value(current.notch_opacity, target.notch_opacity, fraction, kSettledOpacity);
    return moving;
}

void passband_render_mask(const PassbandLayout &layout, const PassbandGeometry &geometry, uint8_t *mask) {
    const int height = layout.mask_height;
    std::memset(mask, 0, static_cast<size_t>(layout.width) * height);

    const float slope = std::min(layout.slope_width, (geometry.right - geometry.left) * kSlopeToWidthLimit);
    // Horizontal thickness that gives a sloped side the same visual weight as the top
    const float side = layout.stroke * std::sqrt(1.0f + (slope / height) * (slope / height));

    for (int y = 0; y < height; ++y) {
        const float inset = slope * ((height - y - 0.5f) / height - 0.5f);
        const float outer_left = geometry.left + inset;
        const float outer_right = geometry.right - inset;
        const float inner_left = outer_left + side;
        const float inner_right = outer_right - side;
        const bool hollow = y >= layout.stroke && inner_right > inner_left;

        const int first = std::max(layout.axis_left, static_cast<int>(std::floor(outer_left)));
        const int last = std::min(layout.axis_right, static_cast<int>(std::ceil(outer_right)));
        uint8_t *row = mask + static_cast<size_t>(y) * layout.width;

        const auto blend_range = [&](int from, int to) {
            for (int x = from; x < to; ++x) {
                const float outer = coverage(outer_left, outer_right, x);
                const float inner = hollow ? coverage(inner_left, inner_right, x) : 0.0f;
                row[x] = static_cast<uint8_t>((outer - inner) * 255.0f + inner * layout.fill_alpha + 0.5f);
            }
        };

        // Pixels that lie completely inside the outline need no per-pixel maths
        const int flat_from = hollow ? std::clamp(static_cast<int>(std::ceil(inner_left)), first, std::max(first, last)) : last;
        const int flat_to = hollow ? std::clamp(static_cast<int>(std::floor(inner_right)), first, std::max(first, last)) : last;
        if (hollow && flat_from < flat_to) {
            blend_range(first, flat_from);
            std::memset(row + flat_from, layout.fill_alpha, flat_to - flat_from);
            blend_range(flat_to, last);
        } else {
            blend_range(first, last);
        }
    }
}
