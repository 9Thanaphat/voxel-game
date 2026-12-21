#include "core/CraftUi.hpp"

#include <algorithm>
#include <cmath>

namespace voxel {

CraftPanelLayout CraftUi::computeLayout(
    i32 vw,
    i32 vh,
    i32 woodCount,
    const std::array<i32, 4>& ownedCounts) const {
    CraftPanelLayout layout{};
    constexpr f32 kPanelW = 360.0f;
    constexpr f32 kPad = 14.0f;
    constexpr f32 kHeaderH = 38.0f;
    constexpr f32 kRowH = 48.0f;
    constexpr f32 kTotalH =
        kPad * 2.0f + kHeaderH +
        static_cast<f32>(CraftPanelLayout::kRecipeCount) * kRowH + 8.0f;

    const f32 px = std::floor((static_cast<f32>(std::max(vw, 400)) - kPanelW) * 0.5f);
    const f32 py = std::floor((static_cast<f32>(std::max(vh, 400)) - kTotalH) * 0.5f);
    layout.panelRect = UiRect{px, py, kPanelW, kTotalH};
    layout.closeButtonRect = UiRect{px + kPanelW - kPad - 26.0f, py + kPad, 26.0f, 22.0f};

    constexpr std::array<BuildPieceType, 4> kTypes = {{
        BuildPieceType::Floor,
        BuildPieceType::Wall,
        BuildPieceType::Ramp,
        BuildPieceType::Roof,
    }};

    f32 curY = py + kPad + kHeaderH;
    for (std::size_t i = 0; i < kTypes.size(); ++i) {
        const BuildPieceType t = kTypes[i];
        const i32 cost = buildPieceWoodCost(t);
        CraftRecipeLayout& r = layout.recipes[i];
        r.type = t;
        r.name = buildPieceName(t);
        r.woodCost = cost;
        r.ownedCount = ownedCounts[i];
        r.canCraft = (woodCount >= cost);
        r.rowRect = UiRect{px + kPad, curY, kPanelW - kPad * 2.0f, kRowH - 6.0f};
        r.craftButtonRect = UiRect{px + kPanelW - kPad - 96.0f, curY + 8.0f, 88.0f, 26.0f};
        curY += kRowH;
    }

    return layout;
}

std::optional<BuildPieceType> CraftUi::onMouseDown(
    f32 mx,
    f32 my,
    i32 vw,
    i32 vh,
    i32 woodCount,
    const std::array<i32, 4>& ownedCounts,
    bool& outCloseClicked) {
    outCloseClicked = false;
    if (!open_) {
        return std::nullopt;
    }

    const CraftPanelLayout layout = computeLayout(vw, vh, woodCount, ownedCounts);
    if (layout.closeButtonRect.contains(mx, my)) {
        outCloseClicked = true;
        return std::nullopt;
    }

    for (const CraftRecipeLayout& r : layout.recipes) {
        if (r.craftButtonRect.contains(mx, my) && r.canCraft) {
            return r.type;
        }
    }
    return std::nullopt;
}

void CraftUi::onMouseMove(
    f32 mx,
    f32 my,
    i32 vw,
    i32 vh,
    i32 woodCount,
    const std::array<i32, 4>& ownedCounts) {
    hoveredRecipe_ = -1;
    hoveredClose_ = false;
    if (!open_) {
        return;
    }
    const CraftPanelLayout layout = computeLayout(vw, vh, woodCount, ownedCounts);
    hoveredClose_ = layout.closeButtonRect.contains(mx, my);
    for (std::size_t i = 0; i < layout.recipes.size(); ++i) {
        if (layout.recipes[i].craftButtonRect.contains(mx, my)) {
            hoveredRecipe_ = static_cast<int>(i);
            break;
        }
    }
}

UiRect CraftUi::computeResourcesCloseRect(i32 vw, i32 vh) noexcept {
    constexpr f32 kPanelW = 340.0f;
    constexpr f32 kPanelH = 266.0f;
    const f32 px = std::floor((static_cast<f32>(std::max(vw, 1)) - kPanelW) * 0.5f);
    const f32 py = std::floor((static_cast<f32>(std::max(vh, 1)) - kPanelH) * 0.5f);
    return UiRect{px + kPanelW - 36.0f, py + 12.0f, 24.0f, 22.0f};
}

bool CraftUi::onResourcesCloseDown(f32 mx, f32 my, i32 vw, i32 vh) const noexcept {
    return open_ && computeResourcesCloseRect(vw, vh).contains(mx, my);
}

void CraftUi::onResourcesMouseMove(f32 mx, f32 my, i32 vw, i32 vh) noexcept {
    hoveredRecipe_ = -1;
    hoveredClose_ = open_ && computeResourcesCloseRect(vw, vh).contains(mx, my);
}

} // namespace voxel
