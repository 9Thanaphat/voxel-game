#pragma once

#include "core/Types.hpp"
#include "core/WorldGenUi.hpp"

namespace voxel {

enum class MainMenuAction : u8 {
    None = 0,
    Play = 1,
    PrefabEditor = 2,
    Exit = 3,
    AnimationEditor = 4,
    SkinEditor = 5,
    AssetBrowser = 6,
    PlanetPreview = 7,
};

struct MainMenuLayout {
    UiRect panelRect{};
    UiRect playButtonRect{};
    UiRect previewButtonRect{};
    UiRect prefabButtonRect{};
    UiRect exitButtonRect{};
    UiRect animationButtonRect{};
    UiRect skinButtonRect{};
    UiRect assetButtonRect{};
};

struct LoadingOverlayState {
    bool active = false;
    f32 progress = 0.0f; // Clamped [0..1]
    u32 loadedChunks = 0;
    u32 totalChunks = 0;
    const char* title = "LOADING WORLD";
    const char* subtitle = "Generating surrounding terrain...";
};

struct LoadingBarLayout {
    UiRect panelRect{};
    UiRect trackRect{};
    UiRect fillRect{};
};

/// Computes centered loading panel + progress bar geometry inside (vw x vh).
[[nodiscard]] LoadingBarLayout computeLoadingBarLayout(i32 vw, i32 vh, f32 progress) noexcept;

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
