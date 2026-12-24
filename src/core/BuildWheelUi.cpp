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

    constexpr f32 kCardW = 112.0f;
    constexpr f32 kCardH = 42.0f;
    constexpr f32 kPi = 3.14159265359f;
    // 7-way radial wheel matching BuildPieceType enum indices 0..6
    constexpr std::array<f32, 7> kSlotAngles{{
        -0.214f * kPi, // 0: Floor
         0.071f * kPi, // 1: Wall
         0.357f * kPi, // 2: Ramp
         0.643f * kPi, // 3: Roof
        -0.500f * kPi, // 4: Pillar (Top Center — Valheim foundation!)
         0.929f * kPi, // 5: Door
         1.214f * kPi, // 6: Window
    }};
    layout.radius = 152.0f;
    f32 minLeft = layout.centerX;
    f32 maxRight = layout.centerX;
    f32 minTop = layout.centerY;
    for (std::size_t i = 0; i < 7U; ++i) {
        const f32 sx = layout.centerX + std::cos(kSlotAngles[i]) * layout.radius;
        const f32 sy = layout.centerY + std::sin(kSlotAngles[i]) * layout.radius;
        layout.pieceRects[i] = UiRect{sx - kCardW * 0.5f, sy - kCardH * 0.5f, kCardW, kCardH};
        minLeft = std::min(minLeft, layout.pieceRects[i].x);
        maxRight = std::max(maxRight, layout.pieceRects[i].x + layout.pieceRects[i].w);
        minTop = std::min(minTop, layout.pieceRects[i].y);
    }

    constexpr f32 kMatW = 112.0f;
    constexpr f32 kMatH = 34.0f;
    constexpr f32 kMatGap = 10.0f;
    constexpr f32 kTotalMatW = kMatW * 3.0f + kMatGap * 2.0f;
    const f32 matX = std::floor(layout.centerX - kTotalMatW * 0.5f);
    const f32 matY = layout.centerY + layout.radius + 46.0f;
    for (std::size_t i = 0; i < 3U; ++i) {
        layout.materialRects[i] = UiRect{
            matX + static_cast<f32>(i) * (kMatW + kMatGap),
            matY,
            kMatW,
            kMatH,
        };
    }

    constexpr f32 kPad = 24.0f;
    const f32 left = std::min(minLeft, matX) - kPad;
    const f32 right = std::max(maxRight, matX + kTotalMatW) + kPad;
    const f32 top = minTop - kPad - 22.0f;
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

    // Check direct piece card hit first
    for (std::size_t i = 0; i < 7U; ++i) {
        if (layout.pieceRects[i].contains(mx, my)) {
            selectedType_ = static_cast<BuildPieceType>(i);
            return;
        }
    }

    // Check radial piece direction from wheel center (nearest 7-way slot)
    const f32 dx = mx - layout.centerX;
    const f32 dy = my - layout.centerY;
    if (std::hypot(dx, dy) < 26.0f) {
        return;
    }
    f32 bestDot = -2.0f;
    std::size_t bestIdx = 4U;
    const f32 dirLen = std::hypot(dx, dy);
    const f32 ndx = dx / dirLen;
    const f32 ndy = dy / dirLen;
    for (std::size_t i = 0; i < 7U; ++i) {
        const f32 cx = layout.pieceRects[i].x + layout.pieceRects[i].w * 0.5f - layout.centerX;
        const f32 cy = layout.pieceRects[i].y + layout.pieceRects[i].h * 0.5f - layout.centerY;
        const f32 clen = std::hypot(cx, cy);
        const f32 dot = (clen > 1e-4f) ? ((ndx * cx + ndy * cy) / clen) : -2.0f;
        if (dot > bestDot) {
            bestDot = dot;
            bestIdx = i;
        }
    }
    selectedType_ = static_cast<BuildPieceType>(bestIdx);
}

void BuildWheelUi::onMouseDown(f32 mx, f32 my, i32 vw, i32 vh) noexcept {
    onMouseMove(mx, my, vw, vh);
}

} // namespace voxel
