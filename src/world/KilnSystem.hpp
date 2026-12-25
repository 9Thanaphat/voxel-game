#pragma once

#include "core/Types.hpp"
#include "world/StorageSystem.hpp"

#include <glm/vec3.hpp>

#include <optional>
#include <vector>

namespace voxel {

/// Permanent furnace-style Kiln station for firing raw clay pottery into usable terracotta items.
struct KilnStation {
    static constexpr f32 kCookDurationSec = 18.0f;
    static constexpr i32 kMaxStack = 64;

    u32 kilnId = 1U;
    glm::vec3 worldPos{0.0f}; // Bottom-center resting world position
    f32 yawRad = 0.0f;

    ItemSlot input{};
    ItemSlot fuel{};
    ItemSlot output{};

    f32 fuelRemainingSec = 0.0f;
    f32 fuelCapacitySec = 0.0f;
    f32 cookProgressSec = 0.0f;

    [[nodiscard]] bool burning() const noexcept { return fuelRemainingSec > 0.0f; }
    [[nodiscard]] f32 fuelFraction() const noexcept {
        return (fuelCapacitySec > 0.0f) ? (fuelRemainingSec / fuelCapacitySec) : 0.0f;
    }
    [[nodiscard]] f32 cookFraction() const noexcept {
        return (kCookDurationSec > 0.0f) ? (cookProgressSec / kCookDurationSec) : 0.0f;
    }
};

[[nodiscard]] ResourceId firedVersionOf(ResourceId raw) noexcept;
[[nodiscard]] bool isRawClayItem(ResourceId id) noexcept;
[[nodiscard]] bool isKilnFuel(ResourceId id) noexcept;
[[nodiscard]] f32 kilnFuelDurationSec(ResourceId id) noexcept;

/// Steps the kiln simulation forward by `dt` seconds. Consumes fuel automatically when input can fire.
void stepKiln(KilnStation& kiln, f32 dt) noexcept;

struct KilnHit {
    u32 kilnId = 0U;
    f32 distance = 0.0f;
};

/// Raycasts permanent Kiln stations (~1.1m wide x 1.25m tall stone/clay dome box).
[[nodiscard]] std::optional<KilnHit> raycastKilns(
    const glm::vec3& rayOrigin,
    const glm::vec3& rayDir,
    f32 maxDistance,
    const std::vector<KilnStation>& kilns) noexcept;

} // namespace voxel
