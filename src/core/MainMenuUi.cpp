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
    constexpr f32 kPanelH = 526.0f;
    constexpr f32 kBtnW = 240.0f;
    constexpr f32 kBtnH = 44.0f;
    constexpr f32 kBtnGap = 14.0f;

    const f32 px = std::floor((fw - kPanelW) * 0.5f);
    const f32 py = std::floor((fh - kPanelH) * 0.5f);
    layout.panelRect = UiRect{px, py, kPanelW, kPanelH};

    const f32 bx = std::floor(px + (kPanelW - kBtnW) * 0.5f);
    const f32 playY = py + 104.0f;
    layout.playButtonRect = UiRect{bx, playY, kBtnW, kBtnH};
    layout.previewButtonRect = UiRect{bx, playY + (kBtnH + kBtnGap), kBtnW, kBtnH};
    layout.prefabButtonRect = UiRect{bx, playY + (kBtnH + kBtnGap) * 2.0f, kBtnW, kBtnH};
    layout.animationButtonRect = UiRect{bx, playY + (kBtnH + kBtnGap) * 3.0f, kBtnW, kBtnH};
    layout.skinButtonRect = UiRect{bx, playY + (kBtnH + kBtnGap) * 4.0f, kBtnW, kBtnH};
    layout.assetButtonRect = UiRect{bx, playY + (kBtnH + kBtnGap) * 5.0f, kBtnW, kBtnH};
    layout.exitButtonRect = UiRect{bx, playY + (kBtnH + kBtnGap) * 6.0f, kBtnW, kBtnH};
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
    if (containsPoint(layout.previewButtonRect, mx, my)) {
        return MainMenuAction::PlanetPreview;
    }
    if (containsPoint(layout.prefabButtonRect, mx, my)) {
        return MainMenuAction::PrefabEditor;
    }
    if (containsPoint(layout.exitButtonRect, mx, my)) {
        return MainMenuAction::Exit;
    }
    if (containsPoint(layout.animationButtonRect, mx, my)) return MainMenuAction::AnimationEditor;
    if (containsPoint(layout.skinButtonRect, mx, my)) return MainMenuAction::SkinEditor;
    if (containsPoint(layout.assetButtonRect, mx, my)) return MainMenuAction::AssetBrowser;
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
    } else if (containsPoint(layout.previewButtonRect, mx, my)) {
        hoveredButton_ = 6;
    } else if (containsPoint(layout.prefabButtonRect, mx, my)) {
        hoveredButton_ = 1;
    } else if (containsPoint(layout.animationButtonRect, mx, my)) {
        hoveredButton_ = 2;
    } else if (containsPoint(layout.skinButtonRect, mx, my)) {
        hoveredButton_ = 3;
    } else if (containsPoint(layout.assetButtonRect, mx, my)) {
        hoveredButton_ = 4;
    } else if (containsPoint(layout.exitButtonRect, mx, my)) {
        hoveredButton_ = 5;
    } else {
        hoveredButton_ = -1;
    }
}

LoadingBarLayout computeLoadingBarLayout(i32 vw, i32 vh, f32 progress) noexcept {
    LoadingBarLayout layout{};
    const f32 fw = static_cast<f32>(std::max(vw, 1));
    const f32 fh = static_cast<f32>(std::max(vh, 1));

    constexpr f32 kPanelW = 460.0f;
    constexpr f32 kPanelH = 154.0f;
    constexpr f32 kTrackW = 396.0f;
    constexpr f32 kTrackH = 20.0f;

    const f32 px = std::floor((fw - kPanelW) * 0.5f);
    const f32 py = std::floor((fh - kPanelH) * 0.5f);
    layout.panelRect = UiRect{px, py, kPanelW, kPanelH};

    const f32 tx = std::floor(px + (kPanelW - kTrackW) * 0.5f);
    const f32 ty = py + 84.0f;
    layout.trackRect = UiRect{tx, ty, kTrackW, kTrackH};

    const f32 clamped = std::clamp(progress, 0.0f, 1.0f);
    constexpr f32 kInnerPad = 2.0f;
    const f32 maxFillW = std::max(0.0f, kTrackW - kInnerPad * 2.0f);
    layout.fillRect = UiRect{
        tx + kInnerPad,
        ty + kInnerPad,
        std::floor(maxFillW * clamped),
        std::max(0.0f, kTrackH - kInnerPad * 2.0f),
    };
    return layout;
}

} // namespace voxel
