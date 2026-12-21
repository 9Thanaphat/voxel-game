#include "core/BuildWheelUi.hpp"

#include <algorithm>
#include <cmath>

namespace voxel {

void BuildWheelUi::cycleMaterial(int delta) noexcept {
    const int cur = static_cast<int>(selectedMaterial_);
    const int next = ((cur + delta) % 3 + 3) % 3;
    selectedMaterial_ = static_cast<BuildMaterial>(next);
}

BuildWheelLayout BuildWheelUi::computeLayout(i32 vw, i32 vh) const noexcept {
    BuildWheelLayout layout{};
    const f32 fw = static_cast<f32>(std::max(vw, 1));
    const f32 fh = static_cast<f32>(std::max(vh, 1));

    layout.centerX = std::floor(fw * 0.5f);
    layout.centerY = std::floor(fh * 0.46f);
    layout.radius = 122.0f;

    constexpr f32 kCardW = 114.0f;
    constexpr f32 kCardH = 44.0f;
    layout.pieceRects[0] = UiRect{layout.centerX - kCardW * 0.5f, layout.centerY - layout.radius - kCardH * 0.5f, kCardW, kCardH}; // Top: Floor
    layout.pieceRects[1] = UiRect{layout.centerX + layout.radius - kCardW * 0.5f, layout.centerY - kCardH * 0.5f, kCardW, kCardH}; // Right: Wall
    layout.pieceRects[2] = UiRect{layout.centerX - kCardW * 0.5f, layout.centerY + layout.radius - kCardH * 0.5f, kCardW, kCardH}; // Bottom: Ramp
    layout.pieceRects[3] = UiRect{layout.centerX - layout.radius - kCardW * 0.5f, layout.centerY - kCardH * 0.5f, kCardW, kCardH}; // Left: Roof

    constexpr f32 kMatW = 112.0f;
    constexpr f32 kMatH = 34.0f;
    constexpr f32 kMatGap = 10.0f;
    constexpr f32 kTotalMatW = kMatW * 3.0f + kMatGap * 2.0f;
    const f32 matX = std::floor(layout.centerX - kTotalMatW * 0.5f);
    const f32 matY = layout.centerY + layout.radius + 40.0f;
    for (std::size_t i = 0; i < 3U; ++i) {
        layout.materialRects[i] = UiRect{
            matX + static_cast<f32>(i) * (kMatW + kMatGap),
            matY,
            kMatW,
            kMatH,
        };
    }

    constexpr f32 kPad = 24.0f;
    const f32 left = layout.pieceRects[3].x - kPad;
    const f32 right = layout.pieceRects[1].x + layout.pieceRects[1].w + kPad;
    const f32 top = layout.pieceRects[0].y - kPad - 22.0f;
    const f32 bottom = matY + kMatH + kPad;
    layout.panelBackdropRect = UiRect{left, top, right - left, bottom - top};
    return layout;
}

void BuildWheelUi::onMouseMove(f32 mx, f32 my, i32 vw, i32 vh) noexcept {
    if (!open_) {
        return;
    }
    const BuildWheelLayout layout = computeLayout(vw, vh);

    // Check material pills first
    for (std::size_t i = 0; i < 3U; ++i) {
        if (layout.materialRects[i].contains(mx, my)) {
            selectedMaterial_ = static_cast<BuildMaterial>(i);
            return;
        }
    }

    // Check radial piece direction from wheel center
    const f32 dx = mx - layout.centerX;
    const f32 dy = my - layout.centerY;
    if (std::hypot(dx, dy) < 26.0f) {
        return;
    }

    constexpr f32 kPi = 3.14159265359f;
    const f32 angle = std::atan2(dy, dx); // -pi..pi, +Y down
    if (angle >= -0.75f * kPi && angle < -0.25f * kPi) {
        selectedType_ = BuildPieceType::Floor; // Top
    } else if (angle >= -0.25f * kPi && angle < 0.25f * kPi) {
        selectedType_ = BuildPieceType::Wall;  // Right
    } else if (angle >= 0.25f * kPi && angle < 0.75f * kPi) {
        selectedType_ = BuildPieceType::Ramp;  // Bottom
    } else {
        selectedType_ = BuildPieceType::Roof;  // Left
    }
}

void BuildWheelUi::onMouseDown(f32 mx, f32 my, i32 vw, i32 vh) noexcept {
    onMouseMove(mx, my, vw, vh);
}

} // namespace voxel
