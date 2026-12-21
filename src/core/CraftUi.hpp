#pragma once

#include "core/Types.hpp"
#include "core/WorldGenUi.hpp"
#include "world/BuildSystem.hpp"

#include <array>
#include <string>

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

/// Pure-CPU interactive crafting panel UI (toggled with 'C').
/// Lets the player spend wood logs from chopped trees to craft Floor/Wall/Ramp/Roof
/// items into their Hotbar slots.
class CraftUi {
public:
    void setOpen(bool open) noexcept {
        open_ = open;
        if (!open_) {
            hoveredRecipe_ = -1;
            hoveredClose_ = false;
        }
    }
    [[nodiscard]] bool isOpen() const noexcept { return open_; }

    [[nodiscard]] int hoveredRecipe() const noexcept { return hoveredRecipe_; }
    [[nodiscard]] bool hoveredClose() const noexcept { return hoveredClose_; }

    [[nodiscard]] CraftPanelLayout computeLayout(
        i32 vw,
        i32 vh,
        i32 woodCount,
        const std::array<i32, 4>& ownedCounts) const;

    /// Returns crafted piece type when player clicks a Craft button.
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

    /// Layout & hit-testing for the compact Resources Bag view ([C]).
    [[nodiscard]] static UiRect computeResourcesCloseRect(i32 vw, i32 vh) noexcept;
    [[nodiscard]] bool onResourcesCloseDown(f32 mx, f32 my, i32 vw, i32 vh) const noexcept;
    void onResourcesMouseMove(f32 mx, f32 my, i32 vw, i32 vh) noexcept;

private:
    bool open_ = false;
    int hoveredRecipe_ = -1;
    bool hoveredClose_ = false;
};

} // namespace voxel
