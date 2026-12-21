#include "world/DayNightCycle.hpp"

#include <glm/geometric.hpp>

#include <algorithm>
#include <cmath>
#include <cstdio>

namespace voxel {

namespace {

constexpr f32 kPi = 3.14159265359f;

[[nodiscard]] f32 smoothstep01(f32 edge0, f32 edge1, f32 x) noexcept {
    const f32 t = std::clamp((x - edge0) / std::max(edge1 - edge0, 1e-5f), 0.0f, 1.0f);
    return t * t * (3.0f - 2.0f * t);
}

[[nodiscard]] glm::vec3 lerpVec3(const glm::vec3& a, const glm::vec3& b, f32 t) noexcept {
    return a + (b - a) * std::clamp(t, 0.0f, 1.0f);
}

} // namespace

void DayNightState::advance(f32 dt) noexcept {
    if (paused || dt <= 0.0f || dayLengthSec <= 1e-3f) {
        return;
    }

    const f32 delta = (dt * std::max(timeScale, 0.0f)) / dayLengthSec;
    timeOfDay += delta;
    while (timeOfDay >= 1.0f) {
        timeOfDay -= 1.0f;
        ++dayNumber;
    }
    while (timeOfDay < 0.0f) {
        timeOfDay += 1.0f;
        if (dayNumber > 1U) {
            --dayNumber;
        }
    }
}

void DayNightState::setHour(f32 hour0to24) noexcept {
    f32 h = std::fmod(hour0to24, 24.0f);
    if (h < 0.0f) {
        h += 24.0f;
    }
    timeOfDay = h / 24.0f;
}

bool DayNightState::isNight() const noexcept {
    const f32 h = hour();
    return (h >= 20.0f || h < 5.5f);
}

const char* DayNightState::phaseName() const noexcept {
    const f32 h = hour();
    if (h >= 5.5f && h < 8.0f) {
        return "DAWN";
    }
    if (h >= 8.0f && h < 16.5f) {
        return "DAY";
    }
    if (h >= 16.5f && h < 20.0f) {
        return "SUNSET";
    }
    return "NIGHT";
}

glm::vec3 DayNightState::sunDirection() const noexcept {
    // Sun rises at 06:00 (0.25), peaks at 12:00 (0.50), sets at 18:00 (0.75)
    const f32 sunAngle = (timeOfDay - 0.25f) * (2.0f * kPi);
    const f32 elev = std::sin(sunAngle);
    if (elev >= -0.05f) {
        const glm::vec3 dir{std::cos(sunAngle) * 0.86f, std::max(elev, 0.08f), 0.44f};
        return glm::normalize(dir);
    }

    // Moon arc during night so shadows & shading remain readable
    const f32 moonAngle = sunAngle + kPi;
    const glm::vec3 moonDir{
        std::cos(moonAngle) * 0.62f,
        std::max(std::sin(moonAngle), 0.28f),
        -0.42f,
    };
    return glm::normalize(moonDir);
}

glm::vec3 DayNightState::skyColor() const noexcept {
    const glm::vec3 kNightSky{0.04f, 0.09f, 0.18f};
    const glm::vec3 kDawnSky{0.34f, 0.56f, 0.68f};
    const glm::vec3 kDaySky{0.34f, 0.72f, 0.84f};
    const glm::vec3 kSunsetSky{0.26f, 0.46f, 0.58f};

    const f32 h = hour();
    if (h < 5.0f || h >= 21.0f) {
        return kNightSky;
    }
    if (h < 7.0f) {
        return lerpVec3(kNightSky, kDawnSky, smoothstep01(5.0f, 7.0f, h));
    }
    if (h < 9.0f) {
        return lerpVec3(kDawnSky, kDaySky, smoothstep01(7.0f, 9.0f, h));
    }
    if (h < 16.5f) {
        return kDaySky;
    }
    if (h < 18.5f) {
        return lerpVec3(kDaySky, kSunsetSky, smoothstep01(16.5f, 18.5f, h));
    }
    return lerpVec3(kSunsetSky, kNightSky, smoothstep01(18.5f, 21.0f, h));
}

f32 DayNightState::sunIntensity() const noexcept {
    const f32 h = hour();
    if (h < 5.0f || h >= 20.5f) {
        return 0.16f;
    }
    if (h < 7.5f) {
        return 0.16f + 0.84f * smoothstep01(5.0f, 7.5f, h);
    }
    if (h < 17.0f) {
        return 1.00f;
    }
    return 1.00f - 0.84f * smoothstep01(17.0f, 20.5f, h);
}

void DayNightState::formatClock(char* outBuf, std::size_t bufSize) const noexcept {
    if (!outBuf || bufSize == 0U) {
        return;
    }
    const i32 totalMinutes = static_cast<i32>(std::floor(timeOfDay * 1440.0f)) % 1440;
    const i32 hh = totalMinutes / 60;
    const i32 mm = totalMinutes % 60;
    std::snprintf(outBuf, bufSize, "DAY %u  %02d:%02d", dayNumber, hh, mm);
}

} // namespace voxel
