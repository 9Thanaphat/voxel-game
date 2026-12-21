#include "core/MainMenuUi.hpp"

#include <algorithm>
#include <cmath>

namespace voxel {

namespace {

[[nodiscard]] bool containsPoint(const UiRect& r, f32 x, f32 y) noexcept {
    return x >= r.x && x <= (r.x + r.w) && y >= r.y && y <= (r.y + r.h);
}

} // namespace

MainMenuLayout MainMenuUi::computeLayout(i32 vw, i32 vh) const noexcept {
    MainMenuLayout layout{};
    const f32 fw = static_cast<f32>(std::max(vw, 1));
    const f32 fh = static_cast<f32>(std::max(vh, 1));

    constexpr f32 kPanelW = 340.0f;
    constexpr f32 kPanelH = 294.0f;
    constexpr f32 kBtnW = 240.0f;
    constexpr f32 kBtnH = 44.0f;
    constexpr f32 kBtnGap = 14.0f;

    const f32 px = std::floor((fw - kPanelW) * 0.5f);
    const f32 py = std::floor((fh - kPanelH) * 0.5f);
    layout.panelRect = UiRect{px, py, kPanelW, kPanelH};

    const f32 bx = std::floor(px + (kPanelW - kBtnW) * 0.5f);
    const f32 playY = py + 104.0f;
    layout.playButtonRect = UiRect{bx, playY, kBtnW, kBtnH};
    layout.prefabButtonRect = UiRect{bx, playY + kBtnH + kBtnGap, kBtnW, kBtnH};
    layout.exitButtonRect = UiRect{bx, playY + (kBtnH + kBtnGap) * 2.0f, kBtnW, kBtnH};
    return layout;
}

MainMenuAction MainMenuUi::onMouseDown(f32 mx, f32 my, i32 vw, i32 vh) const noexcept {
    if (!open_) {
        return MainMenuAction::None;
    }
    const MainMenuLayout layout = computeLayout(vw, vh);
    if (containsPoint(layout.playButtonRect, mx, my)) {
        return MainMenuAction::Play;
    }
    if (containsPoint(layout.prefabButtonRect, mx, my)) {
        return MainMenuAction::PrefabEditor;
    }
    if (containsPoint(layout.exitButtonRect, mx, my)) {
        return MainMenuAction::Exit;
    }
    return MainMenuAction::None;
}

void MainMenuUi::onMouseMove(f32 mx, f32 my, i32 vw, i32 vh) noexcept {
    if (!open_) {
        hoveredButton_ = -1;
        return;
    }
    const MainMenuLayout layout = computeLayout(vw, vh);
    if (containsPoint(layout.playButtonRect, mx, my)) {
        hoveredButton_ = 0;
    } else if (containsPoint(layout.prefabButtonRect, mx, my)) {
        hoveredButton_ = 1;
    } else if (containsPoint(layout.exitButtonRect, mx, my)) {
        hoveredButton_ = 2;
    } else {
        hoveredButton_ = -1;
    }
}

} // namespace voxel
