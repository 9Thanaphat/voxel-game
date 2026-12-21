#pragma once

#include "core/Types.hpp"

#include <glm/vec3.hpp>

#include <cstddef>

namespace voxel {

/// Pure-CPU continuous Day/Night clock driving sky color, sun/moon arc, and NPC sleep schedules.
struct DayNightState {
    u32 dayNumber = 1U;
    f32 timeOfDay = 0.35f; // [0..1): 0.0=00:00, 0.25=06:00, 0.50=12:00, 0.75=18:00
    f32 dayLengthSec = 600.0f;
    f32 timeScale = 1.0f;
    bool paused = false;

    void advance(f32 dt) noexcept;
    void setHour(f32 hour0to24) noexcept;

    [[nodiscard]] f32 hour() const noexcept { return timeOfDay * 24.0f; }
    [[nodiscard]] bool isNight() const noexcept; // true in [20:00..05:30)
    [[nodiscard]] const char* phaseName() const noexcept;

    [[nodiscard]] glm::vec3 sunDirection() const noexcept;
    [[nodiscard]] glm::vec3 skyColor() const noexcept;
    [[nodiscard]] f32 sunIntensity() const noexcept;

    void formatClock(char* outBuf, std::size_t bufSize) const noexcept;
};

} // namespace voxel
