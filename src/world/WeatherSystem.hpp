#pragma once

#include "core/Types.hpp"
#include "world/TerrainGenerator.hpp"

namespace voxel {

enum class WeatherMode : u8 {
    Clear = 0,
    LightRain = 1,
    HeavyStorm = 2,
    Auto = 3,
};

/// Pure-CPU global weather state driving distributed rain, soil moisture, sky mood,
/// and surface runoff into the 20 Hz virtual-pipe shallow-water solver.
struct WeatherState {
    WeatherMode mode = WeatherMode::Clear;
    f32 intensity = 0.0f;        // Smoothed [0..1]: 0=dry, ~0.30=light rain, ~1.0=heavy storm
    f32 targetIntensity = 0.0f;
    f32 baseRainRateMps = 0.06f; // Peak storm rain added per second (0.06 m/s)
    f32 cycleTimerSec = 0.0f;

    void setMode(WeatherMode m) noexcept;
    void advance(f32 dt) noexcept;

    [[nodiscard]] const char* modeName() const noexcept;
    [[nodiscard]] f32 currentRainRateMps() const noexcept {
        return intensity * baseRainRateMps;
    }
    [[nodiscard]] bool isRaining() const noexcept {
        return intensity > 0.05f;
    }
};

/// Biome rain multiplier so forests/taiga collect full rainfall while deserts stay arid.
[[nodiscard]] f32 biomeRainFactor(BiomeId biome) noexcept;

} // namespace voxel
