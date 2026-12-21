#pragma once

#include "core/Types.hpp"
#include "world/StorageSystem.hpp"

#include <algorithm>
#include <array>

namespace voxel {

enum class ToolType : u8 {
    None = 0,
    Axe = 1,
    Pickaxe = 2,
    Shovel = 3,
    Chisel = 4,
    CratePlacer = 5,
};

[[nodiscard]] constexpr ToolType toolForHotbarSlot(u32 slotIndex) noexcept {
    switch (slotIndex) {
        case 0U: return ToolType::Axe;
        case 1U: return ToolType::Pickaxe;
        case 2U: return ToolType::Shovel;
        case 3U: return ToolType::Chisel;
        case 4U: return ToolType::CratePlacer;
        default: return ToolType::None;
    }
}

[[nodiscard]] constexpr const char* toolShortName(ToolType tool) noexcept {
    switch (tool) {
        case ToolType::Axe:         return "AXE";
        case ToolType::Pickaxe:     return "PIC";
        case ToolType::Shovel:      return "SHV";
        case ToolType::Chisel:      return "CSL";
        case ToolType::CratePlacer: return "BOX";
        case ToolType::None:        return "";
    }
    return "";
}

[[nodiscard]] constexpr const char* toolDisplayName(ToolType tool) noexcept {
    switch (tool) {
        case ToolType::Axe:         return "Axe";
        case ToolType::Pickaxe:     return "Pickaxe";
        case ToolType::Shovel:      return "Shovel";
        case ToolType::Chisel:      return "Chisel";
        case ToolType::CratePlacer: return "Storage Crate";
        case ToolType::None:        return "Empty";
    }
    return "Empty";
}

[[nodiscard]] constexpr i32 toolTreeDamage(ToolType tool) noexcept {
    return (tool == ToolType::Axe) ? 2 : 1;
}

[[nodiscard]] constexpr ResourceId blockToResource(BlockId block) noexcept {
    switch (baseBlock(block)) {
        case BlockId::Wood:
            return ResourceId::Wood;
        case BlockId::Stone:
        case BlockId::DeepStone:
        case BlockId::Gravel:
            return ResourceId::Stone;
        case BlockId::Dirt:
        case BlockId::Grass:
        case BlockId::Sand:
            return ResourceId::Dirt;
        case BlockId::OreCopper:
            return ResourceId::CopperOre;
        case BlockId::OreIron:
            return ResourceId::IronOre;
        default:
            return ResourceId::None;
    }
}

/// Pure-CPU material bag carried by the player (used directly by Build Mode & Storage Crates).
struct PlayerMaterials {
    static constexpr std::size_t kResourceCount = 7;
    std::array<i32, kResourceCount> counts{};

    [[nodiscard]] i32 get(ResourceId id) const noexcept {
        const auto idx = static_cast<std::size_t>(id);
        return (idx < kResourceCount) ? counts[idx] : 0;
    }

    void set(ResourceId id, i32 value) noexcept {
        const auto idx = static_cast<std::size_t>(id);
        if (idx < kResourceCount && id != ResourceId::None) {
            counts[idx] = std::max(0, value);
        }
    }

    void add(ResourceId id, i32 amount) noexcept {
        if (id == ResourceId::None || amount <= 0) {
            return;
        }
        const auto idx = static_cast<std::size_t>(id);
        if (idx < kResourceCount) {
            counts[idx] = std::max(0, counts[idx] + amount);
        }
    }

    [[nodiscard]] bool has(ResourceId id, i32 amount) const noexcept {
        return get(id) >= amount;
    }

    bool consume(ResourceId id, i32 amount) noexcept {
        if (amount <= 0) {
            return true;
        }
        if (!has(id, amount)) {
            return false;
        }
        counts[static_cast<std::size_t>(id)] -= amount;
        return true;
    }

    void clear() noexcept {
        counts.fill(0);
    }

    void setInfiniteForPrefab() noexcept {
        counts.fill(0);
        set(ResourceId::Wood, 999);
        set(ResourceId::Stone, 999);
        set(ResourceId::Dirt, 999);
        set(ResourceId::CopperOre, 999);
        set(ResourceId::IronOre, 999);
        set(ResourceId::Food, 999);
    }
};

} // namespace voxel
