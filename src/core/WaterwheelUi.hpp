#pragma once

#include "core/Types.hpp"
#include "core/WorldGenUi.hpp"

#include <array>

namespace voxel {

struct WaterwheelUiLayout {
    UiRect panelRect{};
    UiRect closeButtonRect{};
    std::array<UiRect, 4> loadButtons{}; // 0, 15, 40, 75
};

/// Pure-CPU Waterwheel Inspector UI (opened with [E] when aiming at a placed waterwheel).
class WaterwheelUi {
public:
    void open(u32 wheelId) noexcept {
        open_ = true;
        wheelId_ = wheelId;
    }

    void close() noexcept {
        open_ = false;
        wheelId_ = 0U;
        hoveredButton_ = -1;
    }

    [[nodiscard]] bool isOpen() const noexcept { return open_; }
    [[nodiscard]] u32 wheelId() const noexcept { return wheelId_; }
    [[nodiscard]] int hoveredButton() const noexcept { return hoveredButton_; }

    [[nodiscard]] WaterwheelUiLayout computeLayout(i32 vw, i32 vh) const noexcept;
    /// Returns chosen load torque (0/15/40/75) if a preset button was clicked.
    [[nodiscard]] std::optional<f32> onMouseDown(
        f32 mx, f32 my, i32 vw, i32 vh, bool& outCloseClicked) const noexcept;
    void onMouseMove(f32 mx, f32 my, i32 vw, i32 vh) noexcept;

    static constexpr std::array<f32, 4> kLoadPresets = {{0.0f, 15.0f, 40.0f, 75.0f}};

private:
    bool open_ = false;
    u32 wheelId_ = 0U;
    int hoveredButton_ = -1; // 0..3 load buttons, 4 close
};

} // namespace voxel
