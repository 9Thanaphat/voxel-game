#include "core/WaterwheelUi.hpp"

#include <algorithm>
#include <cmath>

namespace voxel {

namespace {

[[nodiscard]] bool containsPoint(const UiRect& r, f32 x, f32 y) noexcept {
    return x >= r.x && x <= (r.x + r.w) && y >= r.y && y <= (r.y + r.h);
}

} // namespace

WaterwheelUiLayout WaterwheelUi::computeLayout(i32 vw, i32 vh) const noexcept {
    WaterwheelUiLayout layout{};
    const f32 fw = static_cast<f32>(std::max(vw, 1));
    const f32 fh = static_cast<f32>(std::max(vh, 1));

    constexpr f32 kW = 380.0f;
    constexpr f32 kH = 264.0f;
    const f32 px = std::floor((fw - kW) * 0.5f);
    const f32 py = std::floor((fh - kH) * 0.5f);
    layout.panelRect = UiRect{px, py, kW, kH};
    layout.closeButtonRect = UiRect{px + kW - 34.0f, py + 12.0f, 22.0f, 22.0f};

    constexpr f32 kGap = 8.0f;
    constexpr f32 kBtnW = (kW - 32.0f - kGap * 3.0f) * 0.25f;
    constexpr f32 kBtnH = 30.0f;
    const f32 btnY = py + kH - 46.0f;
    for (std::size_t i = 0; i < 4U; ++i) {
        layout.loadButtons[i] = UiRect{
            px + 16.0f + static_cast<f32>(i) * (kBtnW + kGap),
            btnY,
            kBtnW,
            kBtnH,
        };
    }
    return layout;
}

std::optional<f32> WaterwheelUi::onMouseDown(
    f32 mx, f32 my, i32 vw, i32 vh, bool& outCloseClicked) const noexcept {
    outCloseClicked = false;
    if (!open_) {
        return std::nullopt;
    }
    const WaterwheelUiLayout layout = computeLayout(vw, vh);
    if (containsPoint(layout.closeButtonRect, mx, my)) {
        outCloseClicked = true;
        return std::nullopt;
    }
    for (std::size_t i = 0; i < 4U; ++i) {
        if (containsPoint(layout.loadButtons[i], mx, my)) {
            return kLoadPresets[i];
        }
    }
    return std::nullopt;
}

void WaterwheelUi::onMouseMove(f32 mx, f32 my, i32 vw, i32 vh) noexcept {
    if (!open_) {
        hoveredButton_ = -1;
        return;
    }
    const WaterwheelUiLayout layout = computeLayout(vw, vh);
    if (containsPoint(layout.closeButtonRect, mx, my)) {
        hoveredButton_ = 4;
        return;
    }
    for (std::size_t i = 0; i < 4U; ++i) {
        if (containsPoint(layout.loadButtons[i], mx, my)) {
            hoveredButton_ = static_cast<int>(i);
            return;
        }
    }
    hoveredButton_ = -1;
}

} // namespace voxel
