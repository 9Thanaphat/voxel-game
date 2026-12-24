#pragma once

#include "core/Types.hpp"
#include "core/WorldGenUi.hpp"
#include "world/BuildSystem.hpp"
#include "world/InventorySystem.hpp"

#include <array>
#include <cstddef>
#include <optional>
#include <string>
#include <vector>

namespace voxel {

struct CraftRecipeLayout {
    BuildPieceType type = BuildPieceType::Floor;
    const char* name = "";
    i32 woodCost = 2;
    i32 ownedCount = 0;
    UiRect rowRect{};
    UiRect craftButtonRect{};
    bool canCraft = false;
};

struct CraftPanelLayout {
    static constexpr std::size_t kRecipeCount = 4;

    UiRect panelRect{};
    UiRect closeButtonRect{};
    std::array<CraftRecipeLayout, kRecipeCount> recipes{};
};

enum class InventoryUiActionKind : u8 {
    None = 0,
    Close = 1,
    ClickGridSlot = 2,
    SelectRecipe = 3,
    ToggleFilter = 4,
    CraftOne = 5,
    CraftFive = 6,
};

struct InventoryUiAction {
    InventoryUiActionKind kind = InventoryUiActionKind::None;
    std::size_t index = 0U; // Grid slot index or global recipe index
    bool craftableOnly = false;
};

struct VisibleCraftRow {
    std::size_t recipeIndex = 0U;
    UiRect rect{};
    bool craftable = false;
    bool selected = false;
};

/// Unified [C] screen layout: Top 8x4 (32-slot) Inventory Grid + Bottom Terraria Crafting List & Details.
struct InventoryCraftLayout {
    static constexpr std::size_t kMaxVisibleRows = 5U;

    UiRect panelRect{};
    UiRect closeButtonRect{};
    std::array<UiRect, PlayerInventory::kSlotCount> gridSlotRects{};

    UiRect listPanelRect{};
    UiRect filterAllRect{};
    UiRect filterCraftableRect{};
    std::vector<VisibleCraftRow> visibleRows;
    std::size_t totalFilteredRecipes = 0U;

    UiRect detailPanelRect{};
    UiRect craftOneRect{};
    UiRect craftFiveRect{};
    std::optional<std::size_t> selectedRecipeIndex;
    bool canCraftSelected = false;
};

/// Pure-CPU interactive Inventory Grid + Terraria-style Crafting List UI (toggled with 'C').
class CraftUi {
public:
    void setOpen(bool open) noexcept {
        open_ = open;
        if (!open_) {
            hoveredRecipe_ = -1;
            hoveredClose_ = false;
            hoveredMineShaftCraft_ = false;
            hoveredTorchCraft_ = false;
            hoveredGridSlot_ = -1;
            hoveredListRow_ = -1;
            hoveredCraftOne_ = false;
            hoveredCraftFive_ = false;
            hoveredFilterAll_ = false;
            hoveredFilterCraftable_ = false;
        }
    }
    [[nodiscard]] bool isOpen() const noexcept { return open_; }

    [[nodiscard]] int hoveredRecipe() const noexcept { return hoveredRecipe_; }
    [[nodiscard]] bool hoveredClose() const noexcept { return hoveredClose_; }
    [[nodiscard]] bool hoveredMineShaftCraft() const noexcept { return hoveredMineShaftCraft_; }
    [[nodiscard]] bool hoveredTorchCraft() const noexcept { return hoveredTorchCraft_; }

    [[nodiscard]] int hoveredGridSlot() const noexcept { return hoveredGridSlot_; }
    [[nodiscard]] int hoveredListRow() const noexcept { return hoveredListRow_; }
    [[nodiscard]] bool hoveredCraftOne() const noexcept { return hoveredCraftOne_; }
    [[nodiscard]] bool hoveredCraftFive() const noexcept { return hoveredCraftFive_; }
    [[nodiscard]] bool hoveredFilterAll() const noexcept { return hoveredFilterAll_; }
    [[nodiscard]] bool hoveredFilterCraftable() const noexcept { return hoveredFilterCraftable_; }
    [[nodiscard]] bool craftableOnly() const noexcept { return craftableOnly_; }
    [[nodiscard]] std::size_t scrollOffset() const noexcept { return scrollOffset_; }
    [[nodiscard]] f32 mouseX() const noexcept { return mouseX_; }
    [[nodiscard]] f32 mouseY() const noexcept { return mouseY_; }

    static constexpr i32 kMineShaftStoneCost = 8;
    static constexpr i32 kTorchWoodCost = 1;
    static constexpr i32 kTorchCraftYield = 4;

    // Unified 8x4 Grid Inventory + Terraria Crafting List API
    [[nodiscard]] InventoryCraftLayout computeInventoryLayout(
        i32 vw,
        i32 vh,
        const PlayerInventory& inventory) const;

    [[nodiscard]] InventoryUiAction onInventoryMouseDown(
        f32 mx,
        f32 my,
        i32 vw,
        i32 vh,
        const PlayerInventory& inventory);

    void onInventoryMouseMove(
        f32 mx,
        f32 my,
        i32 vw,
        i32 vh,
        const PlayerInventory& inventory);

    void onInventoryMouseWheel(f32 deltaY, const PlayerInventory& inventory) noexcept;

    // Legacy Build-piece craft layout (kept for unit tests)
    [[nodiscard]] CraftPanelLayout computeLayout(
        i32 vw,
        i32 vh,
        i32 woodCount,
        const std::array<i32, 4>& ownedCounts) const;

    std::optional<BuildPieceType> onMouseDown(
        f32 mx,
        f32 my,
        i32 vw,
        i32 vh,
        i32 woodCount,
        const std::array<i32, 4>& ownedCounts,
        bool& outCloseClicked);

    void onMouseMove(
        f32 mx,
        f32 my,
        i32 vw,
        i32 vh,
        i32 woodCount,
        const std::array<i32, 4>& ownedCounts);

private:
    bool open_ = false;
    int hoveredRecipe_ = -1;
    bool hoveredClose_ = false;
    bool hoveredMineShaftCraft_ = false;
    bool hoveredTorchCraft_ = false;

    std::size_t selectedRecipeIndex_ = 0U;
    std::size_t scrollOffset_ = 0U;
    bool craftableOnly_ = false;

    int hoveredGridSlot_ = -1;
    int hoveredListRow_ = -1;
    bool hoveredCraftOne_ = false;
    bool hoveredCraftFive_ = false;
    bool hoveredFilterAll_ = false;
    bool hoveredFilterCraftable_ = false;
    f32 mouseX_ = 0.0f;
    f32 mouseY_ = 0.0f;
};

} // namespace voxel
