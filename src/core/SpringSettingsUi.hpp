#pragma once

#include "core/WorldGenUi.hpp"
#include "world/HeightmapChunk.hpp"

namespace voxel {

struct SpringSettingsLayout {
    UiRect panel{};
    UiRect close{};
    UiRect enabled{};
    UiRect stopWhenFull{};
    UiRect flowTrack{};
};

enum class SpringSettingsAction : u8 { None, Changed, Close };

class SpringSettingsUi {
public:
    void open(i32 wx, i32 wz, const WaterSpringSettings& settings) noexcept;
    void close() noexcept { open_ = false; draggingRate_ = false; }
    [[nodiscard]] bool isOpen() const noexcept { return open_; }
    [[nodiscard]] i32 worldX() const noexcept { return wx_; }
    [[nodiscard]] i32 worldZ() const noexcept { return wz_; }
    [[nodiscard]] const WaterSpringSettings& settings() const noexcept { return settings_; }
    [[nodiscard]] SpringSettingsLayout computeLayout(i32 vw, i32 vh) const noexcept;
    SpringSettingsAction onMouseDown(f32 x, f32 y, i32 vw, i32 vh) noexcept;
    SpringSettingsAction onMouseMove(f32 x, f32 y, i32 vw, i32 vh) noexcept;
    void onMouseUp() noexcept { draggingRate_ = false; }

private:
    void setRateFromX(f32 x, const UiRect& track) noexcept;
    bool open_ = false;
    bool draggingRate_ = false;
    i32 wx_ = 0;
    i32 wz_ = 0;
    WaterSpringSettings settings_{};
};

} // namespace voxel
