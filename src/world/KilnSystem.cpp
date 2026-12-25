#include "world/KilnSystem.hpp"

#include <glm/geometric.hpp>

#include <algorithm>
#include <cmath>

namespace voxel {

ResourceId firedVersionOf(ResourceId raw) noexcept {
    switch (raw) {
        case ResourceId::RawPot:       return ResourceId::FiredPot;
        case ResourceId::RawBowl:      return ResourceId::FiredBowl;
        case ResourceId::RawJar:       return ResourceId::FiredJar;
        case ResourceId::RawCrucible:  return ResourceId::FiredCrucible;
        case ResourceId::RawIngotMold: return ResourceId::FiredIngotMold;
        case ResourceId::RawBrick:     return ResourceId::FiredBrick;
        default:                       return ResourceId::None;
    }
}

bool isRawClayItem(ResourceId id) noexcept {
    return firedVersionOf(id) != ResourceId::None;
}

bool isKilnFuel(ResourceId id) noexcept {
    return kilnFuelDurationSec(id) > 0.0f;
}

f32 kilnFuelDurationSec(ResourceId id) noexcept {
    switch (id) {
        case ResourceId::Stick:     return 8.0f;
        case ResourceId::WoodPlank: return 12.0f;
        case ResourceId::Wood:      return 24.0f;
        case ResourceId::Coal:      return 60.0f;
        default:                    return 0.0f;
    }
}

void stepKiln(KilnStation& kiln, f32 dt) noexcept {
    if (dt <= 0.0f) {
        return;
    }

    const ResourceId result = firedVersionOf(kiln.input.item);
    const bool canOutput =
        result != ResourceId::None &&
        kiln.input.count > 0 &&
        (kiln.output.empty() ||
         (kiln.output.item == result && kiln.output.count < KilnStation::kMaxStack));

    // Burn current fuel
    if (kiln.fuelRemainingSec > 0.0f) {
        kiln.fuelRemainingSec = std::max(0.0f, kiln.fuelRemainingSec - dt);
    }

    // Pull next piece of fuel automatically if needed and we have valid raw input
    if (kiln.fuelRemainingSec <= 0.0f && canOutput && kiln.fuel.count > 0 && isKilnFuel(kiln.fuel.item)) {
        const f32 dur = kilnFuelDurationSec(kiln.fuel.item);
        kiln.fuelRemainingSec = dur;
        kiln.fuelCapacitySec = dur;
        kiln.fuel.count -= 1;
        if (kiln.fuel.count <= 0) {
            kiln.fuel.item = ResourceId::None;
            kiln.fuel.count = 0;
        }
    }

    if (canOutput && kiln.fuelRemainingSec > 0.0f) {
        kiln.cookProgressSec += dt;
        while (kiln.cookProgressSec >= KilnStation::kCookDurationSec) {
            const ResourceId outItem = firedVersionOf(kiln.input.item);
            if (outItem == ResourceId::None || kiln.input.count <= 0) {
                kiln.cookProgressSec = 0.0f;
                break;
            }
            if (!kiln.output.empty() &&
                (kiln.output.item != outItem || kiln.output.count >= KilnStation::kMaxStack)) {
                kiln.cookProgressSec = KilnStation::kCookDurationSec;
                break;
            }
            kiln.cookProgressSec -= KilnStation::kCookDurationSec;
            kiln.input.count -= 1;
            if (kiln.input.count <= 0) {
                kiln.input.item = ResourceId::None;
                kiln.input.count = 0;
            }
            if (kiln.output.empty()) {
                kiln.output.item = outItem;
                kiln.output.count = 1;
            } else {
                kiln.output.count += 1;
            }
        }
    } else if (!canOutput) {
        kiln.cookProgressSec = 0.0f;
    } else {
        // Out of fuel mid-cook: cool down slowly instead of hard-resetting
        kiln.cookProgressSec = std::max(0.0f, kiln.cookProgressSec - dt * 0.5f);
    }
}

std::optional<KilnHit> raycastKilns(
    const glm::vec3& rayOrigin,
    const glm::vec3& rayDir,
    f32 maxDistance,
    const std::vector<KilnStation>& kilns) noexcept {
    const f32 len = glm::length(rayDir);
    if (len < 1e-5f || maxDistance <= 0.0f) {
        return std::nullopt;
    }
    const glm::vec3 dir = rayDir / len;

    constexpr f32 kHalfW = 0.58f;
    constexpr f32 kHeight = 1.25f;

    std::optional<KilnHit> best;
    f32 bestDist = maxDistance;

    for (const KilnStation& kiln : kilns) {
        const glm::vec3 bMin{kiln.worldPos.x - kHalfW, kiln.worldPos.y, kiln.worldPos.z - kHalfW};
        const glm::vec3 bMax{kiln.worldPos.x + kHalfW, kiln.worldPos.y + kHeight, kiln.worldPos.z + kHalfW};

        f32 tMin = 0.0f;
        f32 tMax = bestDist;
        bool hit = true;
        for (int axis = 0; axis < 3; ++axis) {
            const f32 d = dir[axis];
            if (std::abs(d) < 1e-6f) {
                if (rayOrigin[axis] < bMin[axis] || rayOrigin[axis] > bMax[axis]) {
                    hit = false;
                    break;
                }
            } else {
                f32 t1 = (bMin[axis] - rayOrigin[axis]) / d;
                f32 t2 = (bMax[axis] - rayOrigin[axis]) / d;
                if (t1 > t2) {
                    std::swap(t1, t2);
                }
                tMin = std::max(tMin, t1);
                tMax = std::min(tMax, t2);
                if (tMin > tMax) {
                    hit = false;
                    break;
                }
            }
        }
        if (hit && tMin <= bestDist) {
            bestDist = tMin;
            best = KilnHit{kiln.kilnId, tMin};
        }
    }
    return best;
}

} // namespace voxel
