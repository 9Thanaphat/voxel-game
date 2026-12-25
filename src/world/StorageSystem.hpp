#pragma once

#include "core/Types.hpp"

#include <glm/vec3.hpp>

#include <array>
#include <cstddef>
#include <optional>
#include <string>
#include <vector>

namespace voxel {

enum class ResourceId : u8 {
    None = 0,
    Wood = 1,
    Stone = 2,
    CopperOre = 3,
    IronOre = 4,
    Food = 5,
    Dirt = 6,
    GoldOre = 7,
    Stick = 8,
    Flint = 9,
    WoodPlank = 10,
    Coal = 11,
    TinOre = 12,
    SilverOre = 13,
    Clay = 14,
    RawPot = 15,
    RawBowl = 16,
    RawJar = 17,
    RawCrucible = 18,
    RawIngotMold = 19,
    RawBrick = 20,
    FiredPot = 21,
    FiredBowl = 22,
    FiredJar = 23,
    FiredCrucible = 24,
    FiredIngotMold = 25,
    FiredBrick = 26,
};

[[nodiscard]] const char* resourceName(ResourceId id) noexcept;

struct ItemSlot {
    ResourceId item = ResourceId::None;
    i32 count = 0;

    [[nodiscard]] constexpr bool empty() const noexcept {
        return item == ResourceId::None || count <= 0;
    }
};

enum class StorageCrateKind : u8 {
    PlayerCrate = 0,
    VillageStockpile = 1,
    NpcHomeCrate = 2,
};

/// 9-slot pure-CPU storage crate shared by NPCs and the player.
struct StorageCrate {
    static constexpr std::size_t kSlotCount = 9;
    static constexpr i32 kDefaultMaxStack = 64;

    u32 crateId = 1U;
    StorageCrateKind kind = StorageCrateKind::PlayerCrate;
    u32 ownerNpcId = 0U; // 0 = shared/player, >0 = NPC personal home crate
    std::string label = "Storage Crate";
    glm::vec3 worldPos{0.0f}; // Bottom-center resting world position
    std::array<ItemSlot, kSlotCount> slots{};
    i32 maxStackPerSlot = kDefaultMaxStack;

    [[nodiscard]] i32 totalCount() const noexcept;
    [[nodiscard]] i32 countOf(ResourceId item) const noexcept;
    /// Attempts to store `amount` of `item`. Returns actual amount stored.
    [[nodiscard]] i32 addItem(ResourceId item, i32 amount) noexcept;
    /// Removes up to `amount` items from `slotIdx`. Returns actual amount removed.
    [[nodiscard]] i32 removeFromSlot(std::size_t slotIdx, i32 amount) noexcept;
    [[nodiscard]] bool isEmpty() const noexcept;
    [[nodiscard]] bool isFull() const noexcept;
    [[nodiscard]] bool canAccept(ResourceId item) const noexcept;
};

struct StorageCrateHit {
    u32 crateId = 0U;
    f32 distance = 0.0f;
};

/// Raycasts a list of storage crates as ~0.9m axis-aligned boxes seated at worldPos.
[[nodiscard]] std::optional<StorageCrateHit> raycastStorageCrates(
    const glm::vec3& rayOrigin,
    const glm::vec3& rayDir,
    f32 maxDistance,
    const std::vector<StorageCrate>& crates) noexcept;

} // namespace voxel
