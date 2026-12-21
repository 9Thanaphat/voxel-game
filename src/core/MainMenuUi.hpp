#pragma once

#include "core/Types.hpp"
#include "core/WorldGenUi.hpp"

namespace voxel {

enum class MainMenuAction : u8 {
    None = 0,
    Play = 1,
    PrefabEditor = 2,
    Exit = 3,
};

struct MainMenuLayout {
    UiRect panelRect{};
    UiRect playButtonRect{};
    UiRect prefabButtonRect{};
    UiRect exitButtonRect{};
};

/// Pure-CPU Main Menu UI with Play, Prefab, and Exit buttons.
class MainMenuUi {
public:
    void setOpen(bool open) noexcept {
        open_ = open;
        if (!open_) {
            hoveredButton_ = -1;
        }
    }

    [[nodiscard]] bool isOpen() const noexcept { return open_; }
    [[nodiscard]] int hoveredButton() const noexcept { return hoveredButton_; }

    [[nodiscard]] MainMenuLayout computeLayout(i32 vw, i32 vh) const noexcept;

    [[nodiscard]] MainMenuAction onMouseDown(f32 mx, f32 my, i32 vw, i32 vh) const noexcept;
    void onMouseMove(f32 mx, f32 my, i32 vw, i32 vh) noexcept;

private:
    bool open_ = true;
    int hoveredButton_ = -1; // 0 = Play, 1 = Prefab, 2 = Exit
};

} // namespace voxel
