#pragma once

#include "core/Types.hpp"
#include "world/TerrainGenerator.hpp"

#include <array>
#include <string>

namespace voxel {

struct UiRect {
    f32 x = 0.0f;
    f32 y = 0.0f;
    f32 w = 0.0f;
    f32 h = 0.0f;

    [[nodiscard]] constexpr bool contains(f32 px, f32 py) const noexcept {
        return px >= x && px <= (x + w) && py >= y && py <= (y + h);
    }
};

struct SliderVisualInfo {
    const char* label = "";
    f32 normalized = 0.0f; // [0..1]
    std::string valueText;
    UiRect trackRect{};
    UiRect hitRect{};
};

struct WorldGenPanelLayout {
    static constexpr std::size_t kSliderCount = 9;

    UiRect panelRect{};
    UiRect seedButtonRect{};
    UiRect applyButtonRect{};
    UiRect resetButtonRect{};
    UiRect closeButtonRect{};
    std::array<SliderVisualInfo, kSliderCount> sliders{};
};

enum class WorldGenUiAction : u8 {
    None = 0,
    Regenerate = 1,
    Close = 2,
    TerrainMeshChanged = 3,
    TerrainAppearanceChanged = 4,
};

/// Pure CPU interactive sliders & buttons state for live World Gen tuning.
/// Shared between App (input), Renderer (2D batched draw), and CTest unit tests.
class WorldGenUi {
public:
    void setDraft(const TerrainConfig& cfg) noexcept { draft_ = cfg; }
    [[nodiscard]] const TerrainConfig& draft() const noexcept { return draft_; }

    void setOpen(bool open) noexcept {
        open_ = open;
        if (!open_) {
            activeSlider_ = -1;
            hoveredButton_ = -1;
        }
    }
    [[nodiscard]] bool isOpen() const noexcept { return open_; }

    [[nodiscard]] int activeSlider() const noexcept { return activeSlider_; }
    [[nodiscard]] int hoveredButton() const noexcept { return hoveredButton_; }

    /// Computes pixel layout inside viewport (vw x vh) for both hit-testing and rendering.
    [[nodiscard]] WorldGenPanelLayout computeLayout(i32 vw, i32 vh) const;

    WorldGenUiAction onMouseDown(f32 mx, f32 my, i32 vw, i32 vh);
    void onMouseMove(f32 mx, f32 my, i32 vw, i32 vh);
    WorldGenUiAction onMouseUp();

private:
    void applySliderRatio(int index, f32 ratio) noexcept;
    [[nodiscard]] f32 sliderRatio(int index) const noexcept;

    bool open_ = false;
    TerrainConfig draft_{};
    int activeSlider_ = -1;
    int hoveredButton_ = -1; // 0:RandomSeed, 1:Apply, 2:Reset, 3:Close
    bool sliderChanged_ = false;
    u32 seedRng_ = 987654321U;
};

} // namespace voxel
