#include "ui_passband_scope.h"

#include <cmath>
#include <new>

#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_memory_utils.h"
#include "ui_scale.h"

namespace {

constexpr char TAG[] = "PASSBAND";

constexpr uint32_t kTickMs = LV_DEF_REFR_PERIOD;  // One step per display refresh
constexpr float kEaseFraction = 0.3f;             // ~300 ms to cover 95% of a move

constexpr uint32_t kFilterColor = 0xE667DE;
constexpr uint32_t kNotchColor = 0xFFBC1F;
constexpr uint32_t kCombinedBaselineColor = 0x969CA8;
constexpr uint32_t kSolidBaselineColor = 0xDFDFE0;
constexpr uint8_t kCombinedFillAlpha = 107;  // 42% tint inside the outline
constexpr uint8_t kSolidFillAlpha = 255;

struct Scope {
    PassbandLayout layout;
    int mask_top;
    int baseline_top;
    int baseline_height;
    uint32_t baseline_color;
    int notch_top;
    PassbandGeometry current;
    PassbandGeometry target;
    bool has_state;
    lv_timer_t *timer;
    lv_obj_t *left_label;
    lv_obj_t *right_label;
    lv_image_dsc_t mask_image;
    uint8_t *mask;
};

Scope *scope_of(const lv_obj_t *obj) {
    return static_cast<Scope *>(lv_obj_get_user_data(const_cast<lv_obj_t *>(obj)));
}

PassbandLayout make_layout() {
    const float scale_x = H_RES / 800.0f;
    PassbandLayout layout = {};
    layout.width = ui_sx(147);
    layout.axis_left = ui_sx(10);
    layout.axis_right = ui_sx(137);
    layout.mask_height = ui_sy(36);
    layout.zero_hz_x = 20.5f * scale_x;
    layout.ssb_span = 111.0f * scale_x;  // Leaves room for the slope at 5000 Hz
    layout.cw_min_width = 12.0f * scale_x;
    layout.cw_max_width = 100.0f * scale_x;
    layout.slope_width = 11.0f * scale_x;
    layout.stroke = static_cast<float>(ui_sy(2));
    layout.fill_alpha = kCombinedFillAlpha;
    layout.notch_half_normal = 1.0f * scale_x;
    layout.notch_half_wide = 2.5f * scale_x;
    return layout;
}

// Labels redraw themselves, so only the graph needs to be marked dirty
void invalidate_graph(lv_obj_t *obj, const Scope &scope) {
    lv_area_t area;
    lv_obj_get_coords(obj, &area);
    const int32_t top = area.y1;
    area.y1 = top + scope.notch_top;
    area.y2 = top + scope.baseline_top + scope.baseline_height - 1;
    lv_obj_invalidate_area(obj, &area);
}

void fill(lv_layer_t *layer, uint32_t color, lv_opa_t opa, const lv_area_t &area) {
    lv_draw_fill_dsc_t dsc;
    lv_draw_fill_dsc_init(&dsc);
    dsc.color = lv_color_hex(color);
    dsc.opa = opa;
    lv_draw_fill(layer, &dsc, &area);
}

void draw_notch(lv_layer_t *layer, const Scope &scope, const lv_area_t &coords) {
    const PassbandGeometry &g = scope.current;
    if (g.notch_opacity <= 0.0f) return;

    // LVGL positions are whole pixels, so the partly covered edge columns get their
    // own opacity. Without this the line would visibly step while it glides.
    const float left = g.notch - g.notch_half;
    const float right = g.notch + g.notch_half;
    const int solid_from = static_cast<int>(std::ceil(left));
    const int solid_to = static_cast<int>(std::floor(right));

    const auto columns = [&](int from, int to, float covered) {
        const lv_opa_t opa = static_cast<lv_opa_t>(covered * g.notch_opacity * 255.0f);
        if (from >= to || opa == 0 || from < 0 || to > scope.layout.width) return;
        const lv_area_t area = {coords.x1 + from, coords.y1 + scope.notch_top, coords.x1 + to - 1,
                                coords.y1 + scope.mask_top + scope.layout.mask_height - 1};
        fill(layer, kNotchColor, opa, area);
    };
    columns(solid_from - 1, solid_from, solid_from - left);
    columns(solid_from, solid_to, 1.0f);
    columns(solid_to, solid_to + 1, right - solid_to);
}

void on_draw(lv_event_t *e) {
    const lv_obj_t *obj = static_cast<const lv_obj_t *>(lv_event_get_target(e));
    const Scope *scope = scope_of(obj);
    if (scope == nullptr || !scope->has_state) return;

    lv_layer_t *layer = lv_event_get_layer(e);
    lv_area_t coords;
    lv_obj_get_coords(obj, &coords);

    const int32_t baseline_y = coords.y1 + scope->baseline_top;
    fill(layer, scope->baseline_color, LV_OPA_COVER,
         {coords.x1 + scope->layout.axis_left, baseline_y, coords.x1 + scope->layout.axis_right - 1,
          baseline_y + scope->baseline_height - 1});

    lv_draw_image_dsc_t image;
    lv_draw_image_dsc_init(&image);
    image.src = &scope->mask_image;
    image.recolor = lv_color_hex(kFilterColor);
    image.recolor_opa = LV_OPA_COVER;
    const lv_area_t mask_area = {coords.x1, coords.y1 + scope->mask_top,
                                 coords.x1 + scope->layout.width - 1,
                                 coords.y1 + scope->mask_top + scope->layout.mask_height - 1};
    lv_draw_image(layer, &image, &mask_area);

    draw_notch(layer, *scope, coords);
}

void on_tick(lv_timer_t *timer) {
    lv_obj_t *obj = static_cast<lv_obj_t *>(lv_timer_get_user_data(timer));
    Scope *scope = scope_of(obj);

    const bool moving = passband_ease(scope->current, scope->target, kEaseFraction);
    passband_render_mask(scope->layout, scope->current, scope->mask);
    invalidate_graph(obj, *scope);
    if (!moving) lv_timer_pause(timer);
}

void on_delete(lv_event_t *e) {
    lv_obj_t *obj = static_cast<lv_obj_t *>(lv_event_get_target(e));
    Scope *scope = scope_of(obj);
    if (scope == nullptr) return;
    lv_obj_set_user_data(obj, nullptr);
    if (scope->timer != nullptr) lv_timer_delete(scope->timer);
    heap_caps_free(scope->mask);
    delete scope;
}

lv_obj_t *create_label(lv_obj_t *parent) {
    lv_obj_t *label = lv_label_create(parent);
    lv_label_set_text(label, "");
    lv_obj_set_style_text_font(label, ui_btn_small_med_font(), LV_PART_MAIN);
    return label;
}

void update_labels(const Scope &scope, const PassbandState &state) {
    const bool cw = state.mode == PassbandMode::Cw;
    lv_obj_set_flag(scope.left_label, LV_OBJ_FLAG_HIDDEN, cw);
    if (cw) {
        lv_label_set_text_fmt(scope.right_label, "%u", static_cast<unsigned>(state.cw_width_hz));
        lv_obj_align(scope.right_label, LV_ALIGN_CENTER, 0, ui_sy(35));
        return;
    }
    lv_label_set_text_fmt(scope.left_label, "%u", static_cast<unsigned>(state.low_cut_hz));
    lv_label_set_text_fmt(scope.right_label, "%u", static_cast<unsigned>(state.high_cut_hz));
    lv_obj_align(scope.left_label, LV_ALIGN_CENTER, ui_sx(-29), ui_sy(35));
    lv_obj_align(scope.right_label, LV_ALIGN_CENTER, ui_sx(29), ui_sy(35));
}

}  // namespace

lv_obj_t *ui_passband_scope_create(lv_obj_t *parent) {
    Scope *scope = new (std::nothrow) Scope{};
    if (scope == nullptr) {
        ESP_LOGE(TAG, "Out of memory for scope state");
        return nullptr;
    }

    scope->layout = make_layout();
    scope->mask_top = ui_sy(24);
    scope->baseline_top = scope->mask_top + scope->layout.mask_height;
    scope->baseline_height = ui_sy(2);
    scope->baseline_color = kCombinedBaselineColor;
    scope->notch_top = ui_sy(19);

    // Rewritten and read back on every animated frame, so internal RAM is preferred
    const size_t mask_size = static_cast<size_t>(scope->layout.width) * scope->layout.mask_height;
    scope->mask = static_cast<uint8_t *>(heap_caps_malloc_prefer(
        mask_size, 2, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
    if (scope->mask == nullptr) {
        ESP_LOGE(TAG, "Out of memory for %u byte mask", static_cast<unsigned>(mask_size));
        delete scope;
        return nullptr;
    }

    scope->mask_image.header.magic = LV_IMAGE_HEADER_MAGIC;
    scope->mask_image.header.cf = LV_COLOR_FORMAT_A8;
    scope->mask_image.header.w = scope->layout.width;
    scope->mask_image.header.h = scope->layout.mask_height;
    scope->mask_image.header.stride = scope->layout.width;
    scope->mask_image.data_size = mask_size;
    scope->mask_image.data = scope->mask;

    lv_obj_t *obj = lv_obj_create(parent);
    lv_obj_remove_style_all(obj);
    lv_obj_set_size(obj, scope->layout.width, ui_sy(90));
    lv_obj_remove_flag(obj, static_cast<lv_obj_flag_t>(LV_OBJ_FLAG_CLICKABLE | LV_OBJ_FLAG_SCROLLABLE));
    lv_obj_set_user_data(obj, scope);
    lv_obj_add_event_cb(obj, on_draw, LV_EVENT_DRAW_MAIN, nullptr);
    lv_obj_add_event_cb(obj, on_delete, LV_EVENT_DELETE, nullptr);

    scope->left_label = create_label(obj);
    scope->right_label = create_label(obj);

    scope->timer = lv_timer_create(on_tick, kTickMs, obj);
    if (scope->timer == nullptr) {
        ESP_LOGE(TAG, "Failed to create animation timer");
        lv_obj_delete(obj);
        return nullptr;
    }
    lv_timer_pause(scope->timer);

    ESP_LOGI(TAG, "Scope %dx%d, %u byte mask in %s RAM", scope->layout.width, static_cast<int>(ui_sy(90)),
             static_cast<unsigned>(mask_size), esp_ptr_internal(scope->mask) ? "internal" : "external");
    return obj;
}

void ui_passband_scope_set_state(lv_obj_t *obj, const PassbandState &state) {
    Scope *scope = scope_of(obj);
    scope->target = passband_geometry(scope->layout, state);
    update_labels(*scope, state);

    if (!scope->has_state) {
        // First state: appear in place
        scope->has_state = true;
        scope->current = scope->target;
        passband_render_mask(scope->layout, scope->current, scope->mask);
        invalidate_graph(obj, *scope);
        return;
    }
    lv_timer_resume(scope->timer);
}

void ui_passband_scope_set_style(lv_obj_t *obj, PassbandStyle style) {
    if (obj == nullptr) return;
    Scope *scope = scope_of(obj);
    const bool solid = style == PassbandStyle::Solid;
    scope->layout.fill_alpha = solid ? kSolidFillAlpha : kCombinedFillAlpha;
    scope->baseline_top = scope->mask_top + scope->layout.mask_height + (solid ? ui_sy(3) : 0);
    scope->baseline_color = solid ? kSolidBaselineColor : kCombinedBaselineColor;
    if (scope->has_state) passband_render_mask(scope->layout, scope->current, scope->mask);
    lv_obj_invalidate(obj);
}
