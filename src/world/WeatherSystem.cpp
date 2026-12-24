#include "world/WeatherSystem.hpp"

#include <algorithm>
#include <cmath>

namespace voxel {

void WeatherState::setMode(WeatherMode m) noexcept {
    mode = m;
    switch (mode) {
        case WeatherMode::Clear:
            targetIntensity = 0.0f;
            break;
        case WeatherMode::LightRain:
            targetIntensity = 0.26f;
            break;
        case WeatherMode::HeavyStorm:
            targetIntensity = 1.0f;
            break;
        case WeatherMode::Auto:
            cycleTimerSec = 0.0f;
            break;
    }
}

void WeatherState::advance(f32 dt) noexcept {
    if (dt <= 0.0f) {
        return;
    }
    if (mode == WeatherMode::Auto) {
        // 6-minute natural cycle: Clear -> Light Rain -> Heavy Storm -> Clear
        constexpr f32 kCycleSec = 360.0f;
        cycleTimerSec = std::fmod(cycleTimerSec + dt, kCycleSec);
        const f32 p = cycleTimerSec / kCycleSec;
        if (p < 0.55f) {
            targetIntensity = 0.0f;
        } else if (p < 0.72f) {
            targetIntensity = 0.26f;
        } else if (p < 0.88f) {
            targetIntensity = 0.95f;
        } else {
            targetIntensity = 0.20f;
        }
    }

    const f32 lerpRate = (targetIntensity > intensity) ? 0.45f : 0.30f;
    const f32 alpha = std::min(1.0f, lerpRate * dt);
    intensity += (targetIntensity - intensity) * alpha;
    if (std::abs(intensity - targetIntensity) < 0.002f) {
        intensity = targetIntensity;
    }
}

const char* WeatherState::modeName() const noexcept {
    switch (mode) {
        case WeatherMode::Clear:      return "CLEAR";
        case WeatherMode::LightRain:  return "LIGHT RAIN";
        case WeatherMode::HeavyStorm: return "STORM";
        case WeatherMode::Auto:       return "AUTO";
    }
    return "CLEAR";
}

f32 biomeRainFactor(BiomeId biome) noexcept {
    switch (biome) {
        case BiomeId::RedwoodForest: return 1.35f;
        case BiomeId::Swamp:         return 1.25f;
        case BiomeId::Forest:        return 1.12f;
        case BiomeId::AutumnForest:  return 1.05f;
        case BiomeId::BirchGrove:    return 1.00f;
        case BiomeId::Plains:        return 0.96f;
        case BiomeId::Taiga:         return 0.92f;
        case BiomeId::Beach:         return 0.90f;
        case BiomeId::Ocean:         return 0.90f;
        case BiomeId::Alpine:        return 0.85f;
        case BiomeId::SnowyTundra:   return 0.65f;
        case BiomeId::Savanna:       return 0.32f;
        case BiomeId::Desert:        return 0.08f;
    }
    return 1.0f;
}

} // namespace voxel
