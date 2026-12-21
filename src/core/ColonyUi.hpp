#pragma once

#include "core/Types.hpp"
#include "core/WorldGenUi.hpp"
#include "world/ColonySystem.hpp"

#include <vector>

namespace voxel {

struct ColonyPanelLayout {
    UiRect panelRect{};
    UiRect closeButtonRect{};
    UiRect cycleRoleRect{};
    UiRect toggleDepositRect{};
    std::vector<UiRect> npcRowRects;
};

enum class ColonyUiActionKind : u8 {
    None = 0,
    Close = 1,
    SelectNpc = 2,
    CycleRole = 3,
    ToggleStoragePref = 4,
};

struct ColonyUiAction {
    ColonyUiActionKind kind = ColonyUiActionKind::None;
    u32 npcId = 0U;
};

/// Pure-CPU Colony Roster & NPC Inspector UI (toggled with [V]).
class ColonyUi {
public:
    void setOpen(bool open) noexcept {
        open_ = open;
        if (!open_) {
            hoveredRow_ = -1;
            hoveredButton_ = -1;
        }
    }

    [[nodiscard]] bool isOpen() const noexcept { return open_; }
    [[nodiscard]] u32 selectedNpcId() const noexcept { return selectedNpcId_; }
    void setSelectedNpcId(u32 id) noexcept { selectedNpcId_ = id; }
    [[nodiscard]] int hoveredRow() const noexcept { return hoveredRow_; }
    [[nodiscard]] int hoveredButton() const noexcept { return hoveredButton_; } // 0:Close, 1:Role, 2:Deposit

    [[nodiscard]] ColonyPanelLayout computeLayout(
        i32 vw,
        i32 vh,
        std::size_t npcCount) const;

    [[nodiscard]] ColonyUiAction onMouseDown(
        f32 mx,
        f32 my,
        i32 vw,
        i32 vh,
        const ColonyManager& colony) noexcept;

    void onMouseMove(
        f32 mx,
        f32 my,
        i32 vw,
        i32 vh,
        std::size_t npcCount) noexcept;

private:
    bool open_ = false;
    u32 selectedNpcId_ = 1U;
    int hoveredRow_ = -1;
    int hoveredButton_ = -1;
};

} // namespace voxel
