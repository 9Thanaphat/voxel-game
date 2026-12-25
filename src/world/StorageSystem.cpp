#include "world/StorageSystem.hpp"

#include <glm/geometric.hpp>

#include <algorithm>
#include <cmath>

namespace voxel {

const char* resourceName(ResourceId id) noexcept {
    switch (id) {
        case ResourceId::Wood:      return "Wood";
        case ResourceId::Stone:     return "Stone";
        case ResourceId::CopperOre: return "Copper Ore";
        case ResourceId::IronOre:   return "Iron Ore";
        case ResourceId::Food:      return "Food";
        case ResourceId::Dirt:      return "Dirt";
        case ResourceId::GoldOre:   return "Gold Ore";
        case ResourceId::Stick:     return "Stick";
        case ResourceId::Flint:     return "Flint";
        case ResourceId::WoodPlank: return "Wood Plank";
        case ResourceId::Coal:          return "Coal";
        case ResourceId::TinOre:        return "Tin Ore";
        case ResourceId::SilverOre:     return "Silver Ore";
        case ResourceId::Clay:          return "Clay";
        case ResourceId::RawPot:        return "Raw Clay Pot";
        case ResourceId::RawBowl:       return "Raw Clay Bowl";
        case ResourceId::RawJar:        return "Raw Storage Jar";
        case ResourceId::RawCrucible:   return "Raw Crucible";
        case ResourceId::RawIngotMold:  return "Raw Ingot Mold";
        case ResourceId::RawBrick:      return "Raw Clay Brick";
        case ResourceId::FiredPot:      return "Fired Clay Pot";
        case ResourceId::FiredBowl:     return "Fired Clay Bowl";
        case ResourceId::FiredJar:      return "Fired Storage Jar";
        case ResourceId::FiredCrucible: return "Fired Crucible";
        case ResourceId::FiredIngotMold:return "Fired Ingot Mold";
        case ResourceId::FiredBrick:    return "Clay Brick";
        case ResourceId::None:          return "Empty";
    }
    return "Empty";
}

i32 StorageCrate::totalCount() const noexcept {
    i32 total = 0;
    for (const ItemSlot& s : slots) {
        if (!s.empty()) {
            total += s.count;
        }
    }
    return total;
}

i32 StorageCrate::countOf(ResourceId item) const noexcept {
    if (item == ResourceId::None) {
        return 0;
    }
    i32 total = 0;
    for (const ItemSlot& s : slots) {
        if (s.item == item && s.count > 0) {
            total += s.count;
        }
    }
    return total;
}

i32 StorageCrate::addItem(ResourceId item, i32 amount) noexcept {
    if (item == ResourceId::None || amount <= 0) {
        return 0;
    }

    const i32 cap = std::max(1, maxStackPerSlot);
    i32 remaining = amount;

    // Pass 1: stack onto existing matching slots first
    for (ItemSlot& s : slots) {
        if (remaining <= 0) {
            break;
        }
        if (s.item == item && s.count < cap) {
            const i32 put = std::min(remaining, cap - s.count);
            s.count += put;
            remaining -= put;
        }
    }

    // Pass 2: occupy empty slots
    for (ItemSlot& s : slots) {
        if (remaining <= 0) {
            break;
        }
        if (s.empty()) {
            const i32 put = std::min(remaining, cap);
            s.item = item;
            s.count = put;
            remaining -= put;
        }
    }

    return amount - remaining;
}

i32 StorageCrate::removeFromSlot(std::size_t slotIdx, i32 amount) noexcept {
    if (slotIdx >= kSlotCount || amount <= 0) {
        return 0;
    }
    ItemSlot& s = slots[slotIdx];
    if (s.empty()) {
        return 0;
    }
    const i32 taken = std::min(s.count, amount);
    s.count -= taken;
    if (s.count <= 0) {
        s.item = ResourceId::None;
        s.count = 0;
    }
    return taken;
}

bool StorageCrate::isEmpty() const noexcept {
    for (const ItemSlot& s : slots) {
        if (!s.empty()) {
            return false;
        }
    }
    return true;
}

bool StorageCrate::isFull() const noexcept {
    const i32 cap = std::max(1, maxStackPerSlot);
    for (const ItemSlot& s : slots) {
        if (s.empty() || s.count < cap) {
            return false;
        }
    }
    return true;
}

bool StorageCrate::canAccept(ResourceId item) const noexcept {
    if (item == ResourceId::None) {
        return false;
    }
    const i32 cap = std::max(1, maxStackPerSlot);
    for (const ItemSlot& s : slots) {
        if (s.empty() || (s.item == item && s.count < cap)) {
            return true;
        }
    }
    return false;
}

std::optional<StorageCrateHit> raycastStorageCrates(
    const glm::vec3& rayOrigin,
    const glm::vec3& rayDir,
    f32 maxDistance,
    const std::vector<StorageCrate>& crates) noexcept {
    const f32 len = glm::length(rayDir);
    if (len < 1e-5f || maxDistance <= 0.0f) {
        return std::nullopt;
    }
    const glm::vec3 dir = rayDir / len;

    constexpr f32 kHalfW = 0.48f;
    constexpr f32 kHeight = 0.92f;

    std::optional<StorageCrateHit> best;
    f32 bestDist = maxDistance;

    for (const StorageCrate& crate : crates) {
        const glm::vec3 bMin{
            crate.worldPos.x - kHalfW,
            crate.worldPos.y,
            crate.worldPos.z - kHalfW,
        };
        const glm::vec3 bMax{
            crate.worldPos.x + kHalfW,
            crate.worldPos.y + kHeight,
            crate.worldPos.z + kHalfW,
        };

        f32 tMin = 0.0f;
        f32 tMax = bestDist;
        bool hit = true;
        for (int axis = 0; axis < 3; ++axis) {
            const f32 origin = rayOrigin[axis];
            const f32 d = dir[axis];
            if (std::abs(d) < 1e-6f) {
                if (origin < bMin[axis] || origin > bMax[axis]) {
                    hit = false;
                    break;
                }
            } else {
                f32 t1 = (bMin[axis] - origin) / d;
                f32 t2 = (bMax[axis] - origin) / d;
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
            best = StorageCrateHit{crate.crateId, tMin};
        }
    }

    return best;
}

} // namespace voxel
