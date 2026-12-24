#include "core/CraftUi.hpp"

#include <algorithm>
#include <cmath>

namespace voxel {

InventoryCraftLayout CraftUi::computeInventoryLayout(
    i32 vw,
    i32 vh,
    const PlayerInventory& inventory) const {
    InventoryCraftLayout layout{};
    constexpr f32 kPad = 16.0f;
    constexpr f32 kSlotSize = 58.0f;
    constexpr f32 kGap = 6.0f;
    constexpr f32 kGridW =
        static_cast<f32>(PlayerInventory::kCols) * kSlotSize +
        static_cast<f32>(PlayerInventory::kCols - 1U) * kGap; // 506px
    constexpr f32 kGridH =
        static_cast<f32>(PlayerInventory::kRows) * kSlotSize +
        static_cast<f32>(PlayerInventory::kRows - 1U) * kGap; // 250px
    constexpr f32 kPanelW = kGridW + kPad * 2.0f;             // 538px
    constexpr f32 kPanelH = 44.0f + kGridH + 12.0f + 216.0f + kPad; // 538px

    const f32 px = std::floor((static_cast<f32>(std::max(vw, 580)) - kPanelW) * 0.5f);
    const f32 py = std::floor((static_cast<f32>(std::max(vh, 560)) - kPanelH) * 0.5f);
    layout.panelRect = UiRect{px, py, kPanelW, kPanelH};
    layout.closeButtonRect = UiRect{px + kPanelW - kPad - 26.0f, py + 12.0f, 26.0f, 22.0f};

    // Top section: 8x4 (32-slot) Square Inventory Grid
    const f32 gridStartX = px + kPad;
    const f32 gridStartY = py + 44.0f;
    for (std::size_t r = 0U; r < PlayerInventory::kRows; ++r) {
        for (std::size_t c = 0U; c < PlayerInventory::kCols; ++c) {
            const std::size_t idx = r * PlayerInventory::kCols + c;
            layout.gridSlotRects[idx] = UiRect{
                gridStartX + static_cast<f32>(c) * (kSlotSize + kGap),
                gridStartY + static_cast<f32>(r) * (kSlotSize + kGap),
                kSlotSize,
                kSlotSize,
            };
        }
    }

    // Bottom section: Terraria-style Left Crafting List + Right Recipe Detail
    const f32 botY = gridStartY + kGridH + 12.0f;
    const f32 botH = (py + kPanelH - kPad) - botY;
    const f32 listW = 244.0f;
    const f32 detailX = px + kPad + listW + 12.0f;
    const f32 detailW = (px + kPanelW - kPad) - detailX;

    layout.listPanelRect = UiRect{px + kPad, botY, listW, botH};
    layout.filterAllRect = UiRect{px + kPad + listW - 102.0f, botY + 8.0f, 40.0f, 22.0f};
    layout.filterCraftableRect = UiRect{px + kPad + listW - 58.0f, botY + 8.0f, 50.0f, 22.0f};

    const auto& recipes = defaultCraftRecipes();
    std::vector<std::size_t> filtered;
    filtered.reserve(recipes.size());
    for (std::size_t i = 0U; i < recipes.size(); ++i) {
        if (!craftableOnly_ || canCraftRecipe(recipes[i], inventory)) {
            filtered.push_back(i);
        }
    }
    layout.totalFilteredRecipes = filtered.size();

    std::size_t maxScroll = 0U;
    if (filtered.size() > InventoryCraftLayout::kMaxVisibleRows) {
        maxScroll = filtered.size() - InventoryCraftLayout::kMaxVisibleRows;
    }
    const std::size_t clampedScroll = std::min(scrollOffset_, maxScroll);

    // Resolve active selected recipe
    std::optional<std::size_t> activeSel;
    for (std::size_t idx : filtered) {
        if (idx == selectedRecipeIndex_) {
            activeSel = idx;
            break;
        }
    }
    if (!activeSel.has_value() && !filtered.empty()) {
        activeSel = filtered.front();
    }
    layout.selectedRecipeIndex = activeSel;
    if (activeSel.has_value() && *activeSel < recipes.size()) {
        layout.canCraftSelected = canCraftRecipe(recipes[*activeSel], inventory);
    }

    const f32 rowStartY = botY + 38.0f;
    constexpr f32 kRowH = 34.0f;
    for (std::size_t vis = 0U; vis < InventoryCraftLayout::kMaxVisibleRows; ++vis) {
        const std::size_t fIdx = clampedScroll + vis;
        if (fIdx >= filtered.size()) break;
        const std::size_t rIdx = filtered[fIdx];
        VisibleCraftRow row{};
        row.recipeIndex = rIdx;
        row.rect = UiRect{
            px + kPad + 8.0f,
            rowStartY + static_cast<f32>(vis) * (kRowH + 4.0f),
            listW - 16.0f,
            kRowH,
        };
        row.craftable = canCraftRecipe(recipes[rIdx], inventory);
        row.selected = (activeSel.has_value() && *activeSel == rIdx);
        layout.visibleRows.push_back(row);
    }

    layout.detailPanelRect = UiRect{detailX, botY, detailW, botH};
    const f32 btnY = botY + botH - 44.0f;
    layout.craftOneRect = UiRect{detailX + 12.0f, btnY, detailW - 102.0f, 32.0f};
    layout.craftFiveRect = UiRect{detailX + detailW - 82.0f, btnY, 70.0f, 32.0f};
    return layout;
}

InventoryUiAction CraftUi::onInventoryMouseDown(
    f32 mx,
    f32 my,
    i32 vw,
    i32 vh,
    const PlayerInventory& inventory) {
    InventoryUiAction action{};
    if (!open_) {
        return action;
    }
    const InventoryCraftLayout layout = computeInventoryLayout(vw, vh, inventory);
    if (layout.closeButtonRect.contains(mx, my)) {
        action.kind = InventoryUiActionKind::Close;
        return action;
    }
    for (std::size_t i = 0U; i < layout.gridSlotRects.size(); ++i) {
        if (layout.gridSlotRects[i].contains(mx, my)) {
            action.kind = InventoryUiActionKind::ClickGridSlot;
            action.index = i;
            return action;
        }
    }
    if (layout.filterAllRect.contains(mx, my)) {
        craftableOnly_ = false;
        scrollOffset_ = 0U;
        action.kind = InventoryUiActionKind::ToggleFilter;
        action.craftableOnly = false;
        return action;
    }
    if (layout.filterCraftableRect.contains(mx, my)) {
        craftableOnly_ = true;
        scrollOffset_ = 0U;
        action.kind = InventoryUiActionKind::ToggleFilter;
        action.craftableOnly = true;
        return action;
    }
    for (const VisibleCraftRow& row : layout.visibleRows) {
        if (row.rect.contains(mx, my)) {
            selectedRecipeIndex_ = row.recipeIndex;
            action.kind = InventoryUiActionKind::SelectRecipe;
            action.index = row.recipeIndex;
            return action;
        }
    }
    if (layout.selectedRecipeIndex.has_value() && layout.canCraftSelected) {
        if (layout.craftOneRect.contains(mx, my)) {
            action.kind = InventoryUiActionKind::CraftOne;
            action.index = *layout.selectedRecipeIndex;
            return action;
        }
        if (layout.craftFiveRect.contains(mx, my)) {
            action.kind = InventoryUiActionKind::CraftFive;
            action.index = *layout.selectedRecipeIndex;
            return action;
        }
    }
    return action;
}

void CraftUi::onInventoryMouseMove(
    f32 mx,
    f32 my,
    i32 vw,
    i32 vh,
    const PlayerInventory& inventory) {
    mouseX_ = mx;
    mouseY_ = my;
    hoveredClose_ = false;
    hoveredGridSlot_ = -1;
    hoveredListRow_ = -1;
    hoveredCraftOne_ = false;
    hoveredCraftFive_ = false;
    hoveredFilterAll_ = false;
    hoveredFilterCraftable_ = false;
    if (!open_) {
        return;
    }
    const InventoryCraftLayout layout = computeInventoryLayout(vw, vh, inventory);
    hoveredClose_ = layout.closeButtonRect.contains(mx, my);
    hoveredFilterAll_ = layout.filterAllRect.contains(mx, my);
    hoveredFilterCraftable_ = layout.filterCraftableRect.contains(mx, my);
    hoveredCraftOne_ = layout.craftOneRect.contains(mx, my);
    hoveredCraftFive_ = layout.craftFiveRect.contains(mx, my);
    for (std::size_t i = 0U; i < layout.gridSlotRects.size(); ++i) {
        if (layout.gridSlotRects[i].contains(mx, my)) {
            hoveredGridSlot_ = static_cast<int>(i);
            break;
        }
    }
    for (std::size_t i = 0U; i < layout.visibleRows.size(); ++i) {
        if (layout.visibleRows[i].rect.contains(mx, my)) {
            hoveredListRow_ = static_cast<int>(i);
            break;
        }
    }
}

void CraftUi::onInventoryMouseWheel(f32 deltaY, const PlayerInventory& inventory) noexcept {
    if (!open_) {
        return;
    }
    const auto& recipes = defaultCraftRecipes();
    std::size_t count = 0U;
    for (const CraftRecipe& r : recipes) {
        if (!craftableOnly_ || canCraftRecipe(r, inventory)) {
            ++count;
        }
    }
    const std::size_t maxScroll =
        (count > InventoryCraftLayout::kMaxVisibleRows)
            ? (count - InventoryCraftLayout::kMaxVisibleRows)
            : 0U;
    if (deltaY < 0.0f && scrollOffset_ < maxScroll) {
        ++scrollOffset_;
    } else if (deltaY > 0.0f && scrollOffset_ > 0U) {
        --scrollOffset_;
    }
}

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

} // namespace voxel
