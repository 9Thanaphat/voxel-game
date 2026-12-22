#include "core/SpringSettingsUi.hpp"

#include <algorithm>

namespace voxel {

void SpringSettingsUi::open(i32 wx, i32 wz, const WaterSpringSettings& settings) noexcept {
    open_ = true;
    draggingRate_ = false;
    wx_ = wx;
    wz_ = wz;
    settings_ = settings;
}

SpringSettingsLayout SpringSettingsUi::computeLayout(i32 vw, i32 vh) const noexcept {
    const f32 width = 292.0f;
    const f32 height = 174.0f;
    const f32 x = std::max(12.0f, static_cast<f32>(vw) - width - 22.0f);
    const f32 y = std::max(12.0f, static_cast<f32>(vh) - height - 104.0f);
    SpringSettingsLayout out{};
    out.panel = UiRect{x, y, width, height};
    out.close = UiRect{x + width - 32.0f, y + 10.0f, 22.0f, 22.0f};
    out.enabled = UiRect{x + 12.0f, y + 42.0f, width - 24.0f, 28.0f};
    out.stopWhenFull = UiRect{x + 12.0f, y + 74.0f, width - 24.0f, 28.0f};
    out.flowTrack = UiRect{x + 14.0f, y + 140.0f, width - 28.0f, 8.0f};
    return out;
}

void SpringSettingsUi::setRateFromX(f32 x, const UiRect& track) noexcept {
    const f32 ratio = std::clamp((x - track.x) / std::max(track.w, 1.0f), 0.0f, 1.0f);
    settings_.flowRate = ratio * 2.0f;
}

SpringSettingsAction SpringSettingsUi::onMouseDown(f32 x, f32 y, i32 vw, i32 vh) noexcept {
    if (!open_) return SpringSettingsAction::None;
    const SpringSettingsLayout layout = computeLayout(vw, vh);
    if (layout.close.contains(x, y)) return SpringSettingsAction::Close;
    if (layout.enabled.contains(x, y)) {
        settings_.enabled = !settings_.enabled;
        return SpringSettingsAction::Changed;
    }
    if (layout.stopWhenFull.contains(x, y)) {
        settings_.stopWhenFull = !settings_.stopWhenFull;
        return SpringSettingsAction::Changed;
    }
    const UiRect rateHit{layout.flowTrack.x - 6.0f, layout.flowTrack.y - 18.0f,
                         layout.flowTrack.w + 12.0f, 32.0f};
    if (rateHit.contains(x, y)) {
        draggingRate_ = true;
        setRateFromX(x, layout.flowTrack);
        return SpringSettingsAction::Changed;
    }
    return SpringSettingsAction::None;
}

SpringSettingsAction SpringSettingsUi::onMouseMove(f32 x, f32, i32 vw, i32 vh) noexcept {
    if (!open_ || !draggingRate_) return SpringSettingsAction::None;
    setRateFromX(x, computeLayout(vw, vh).flowTrack);
    return SpringSettingsAction::Changed;
}

} // namespace voxel
