#pragma once

#include "core/Types.hpp"
#include "world/StorageSystem.hpp"
#include "world/ToolSystem.hpp"

#include <glm/vec3.hpp>

#include <array>
#include <cstddef>
#include <vector>

namespace voxel {

/// Unified item identifiers stored in the player's 8x4 (32-slot) Grid Inventory.
enum class InventoryItemId : u8 {
    None = 0,
    Wood = 1,
    Stone = 2,
    Dirt = 3,
    CopperOre = 4,
    IronOre = 5,
    GoldOre = 6,
    Food = 7,
    Torch = 8,
    MineShaft = 9,
    StorageCrate = 10,
    Waterwheel = 11,
    Stick = 12,
    Flint = 13,
    Coal = 14,
    TinOre = 15,
    SilverOre = 16,
    Clay = 17,
    FormingPlate = 18,
    Kiln = 19,
    RawPot = 20,
    RawBowl = 21,
    RawJar = 22,
    RawCrucible = 23,
    RawIngotMold = 24,
    RawBrick = 25,
    FiredPot = 26,
    FiredBowl = 27,
    FiredJar = 28,
    FiredCrucible = 29,
    FiredIngotMold = 30,
    FiredBrick = 31,
    WoodPlank = 32,
};

[[nodiscard]] const char* inventoryItemName(InventoryItemId id) noexcept;
[[nodiscard]] const char* inventoryItemShortCode(InventoryItemId id) noexcept;
[[nodiscard]] glm::vec3 inventoryItemSwatchColor(InventoryItemId id) noexcept;
[[nodiscard]] InventoryItemId resourceToInventoryItem(ResourceId res) noexcept;
[[nodiscard]] ResourceId inventoryItemToResource(InventoryItemId id) noexcept;

struct InventorySlot {
    InventoryItemId item = InventoryItemId::None;
    i32 count = 0;

    [[nodiscard]] constexpr bool empty() const noexcept {
        return item == InventoryItemId::None || count <= 0;
    }

    constexpr void clear() noexcept {
        item = InventoryItemId::None;
        count = 0;
    }
};

/// Pure-CPU 8x4 (32-slot) Terraria-style player grid inventory.
class PlayerInventory {
public:
    static constexpr std::size_t kCols = 8U;
    static constexpr std::size_t kRows = 4U;
    static constexpr std::size_t kSlotCount = kCols * kRows; // 32 slots
    static constexpr i32 kMaxStack = 999;

    void clear() noexcept;

    [[nodiscard]] const std::array<InventorySlot, kSlotCount>& slots() const noexcept {
        return slots_;
    }
    [[nodiscard]] const InventorySlot& slot(std::size_t index) const noexcept {
        return slots_[index];
    }

    [[nodiscard]] i32 countOf(InventoryItemId item) const noexcept;
    [[nodiscard]] bool hasItem(InventoryItemId item, i32 amount) const noexcept {
        return countOf(item) >= amount;
    }

    /// Adds up to `amount` of `item` (stacks first, then empty slots). Returns amount stored.
    i32 addItem(InventoryItemId item, i32 amount) noexcept;

    /// Consumes `amount` of `item` if available. Returns true if consumed in full.
    bool consumeItem(InventoryItemId item, i32 amount) noexcept;

    /// Sets total quantity of `item` across the grid (adds or removes delta while preserving layout).
    void setItemTotal(InventoryItemId item, i32 total) noexcept;

    /// Terraria-style slot click: pick up, place, merge stacks, or swap with `cursorHeld`.
    void clickSlot(std::size_t slotIndex, InventorySlot& cursorHeld) noexcept;

    // Single Source of Truth ResourceId helpers (eliminates parallel PlayerMaterials bag)
    [[nodiscard]] i32 getResource(ResourceId id) const noexcept {
        return countOf(resourceToInventoryItem(id));
    }
    [[nodiscard]] bool hasResource(ResourceId id, i32 amount) const noexcept {
        return hasItem(resourceToInventoryItem(id), amount);
    }
    void addResource(ResourceId id, i32 amount) noexcept {
        (void)addItem(resourceToInventoryItem(id), amount);
    }
    bool consumeResource(ResourceId id, i32 amount) noexcept {
        return consumeItem(resourceToInventoryItem(id), amount);
    }
    void setResource(ResourceId id, i32 value) noexcept {
        setItemTotal(resourceToInventoryItem(id), value);
    }
    void setInfiniteForPrefab() noexcept;
    [[nodiscard]] PlayerMaterials toMaterialsSnapshot() const noexcept;

private:
    std::array<InventorySlot, kSlotCount> slots_{};
};

struct CraftIngredient {
    InventoryItemId item = InventoryItemId::None;
    i32 count = 0;
};

struct CraftRecipe {
    const char* id = "";
    const char* name = "";
    InventoryItemId outputItem = InventoryItemId::None;
    i32 outputCount = 1;
    std::array<CraftIngredient, 3> ingredients{};
    u8 ingredientCount = 0;
    const char* hint = "";
};

/// Returns the static data-driven Terraria-style crafting recipe catalog.
[[nodiscard]] const std::vector<CraftRecipe>& defaultCraftRecipes();

[[nodiscard]] bool canCraftRecipe(const CraftRecipe& recipe, const PlayerInventory& inv) noexcept;
bool executeCraftRecipe(const CraftRecipe& recipe, PlayerInventory& inv) noexcept;

} // namespace voxel
