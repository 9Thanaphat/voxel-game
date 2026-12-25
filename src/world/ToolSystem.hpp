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
    Waterwheel = 6,
    MineShaft = 7,
    Torch = 8,
};

enum class HoldStyle : u8 {
    Empty = 0,
    OneHanded = 1,        // Right hand holds item (Torch, Crate, Waterwheel, MineShaft)
    TwoHanded = 2,        // Both hands grip long tool shaft (Axe, Pickaxe, Shovel)
    DualChiselHammer = 3, // Left hand holds Chisel, Right hand swings Hammer
};

[[nodiscard]] constexpr HoldStyle toolHoldStyle(ToolType tool) noexcept {
    switch (tool) {
        case ToolType::Axe:
        case ToolType::Pickaxe:
        case ToolType::Shovel:
            return HoldStyle::TwoHanded;
        case ToolType::Chisel:
            return HoldStyle::DualChiselHammer;
        case ToolType::CratePlacer:
        case ToolType::Waterwheel:
        case ToolType::MineShaft:
        case ToolType::Torch:
            return HoldStyle::OneHanded;
        case ToolType::None:
            return HoldStyle::Empty;
    }
    return HoldStyle::Empty;
}

[[nodiscard]] constexpr ToolType toolForHotbarSlot(u32 slotIndex) noexcept {
    switch (slotIndex) {
        case 0U: return ToolType::Axe;
        case 1U: return ToolType::Pickaxe;
        case 2U: return ToolType::Shovel;
        case 3U: return ToolType::Chisel;
        case 4U: return ToolType::CratePlacer;
        case 5U: return ToolType::None; // Waterwheel disabled temporarily
        case 6U: return ToolType::MineShaft;
        case 7U: return ToolType::Torch;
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
        case ToolType::Waterwheel:  return "WHL";
        case ToolType::MineShaft:   return "SHF";
        case ToolType::Torch:       return "TRC";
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
        case ToolType::Waterwheel:  return "Waterwheel";
        case ToolType::MineShaft:   return "Mine Shaft";
        case ToolType::Torch:       return "Torch";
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

/// Material digging class: determines which tool carves a block and how fast.
enum class DigClass : u8 {
    None = 0,
    Dirt = 1,   // Shovel is strong, Pickaxe is weak
    Stone = 2,  // Pickaxe is strong, Shovel cannot dig
    Wood = 3,   // Axe is strong
    Bedrock = 4,// Unbreakable
};

[[nodiscard]] constexpr DigClass blockDigClass(BlockId id) noexcept {
    switch (baseBlock(id)) {
        case BlockId::Dirt:
        case BlockId::Grass:
        case BlockId::Sand:
        case BlockId::Gravel:
        case BlockId::Clay:
        case BlockId::Farmland:
        case BlockId::FarmlandWet:
            return DigClass::Dirt;
        case BlockId::Stone:
        case BlockId::DeepStone:
        case BlockId::OreCopper:
        case BlockId::OreIron:
        case BlockId::OreCoal:
        case BlockId::OreTin:
        case BlockId::OreSilver:
        case BlockId::OreGold:
            return DigClass::Stone;
        case BlockId::Wood:
            return DigClass::Wood;
        case BlockId::Bedrock:
            return DigClass::Bedrock;
        default:
            return DigClass::None;
    }
}

/// How much carve progress [0..255] one swing adds to `block` with `tool`.
/// 0 = this tool cannot dig this material. Values ~96..128 break a block in 2-3 hits.
[[nodiscard]] constexpr u8 toolCarveAmount(ToolType tool, BlockId block) noexcept {
    if (baseBlock(block) == BlockId::Air) {
        return 0U;
    }
    const DigClass cls = blockDigClass(block);
    if (cls == DigClass::Bedrock) {
        return 0U;
    }
    if (tool == ToolType::Shovel) {
        if (cls == DigClass::Dirt) return 96U;    // strong on soil
        if (cls == DigClass::Stone) return 0U;    // cannot dig rock
        return 24U;
    }
    if (tool == ToolType::Pickaxe) {
        if (cls == DigClass::Stone) return 128U;  // strong on rock
        if (cls == DigClass::Dirt) return 40U;    // weak on soil
        return 56U;
    }
    if (tool == ToolType::Axe) {
        return (cls == DigClass::Wood) ? 128U : 32U;
    }
    return 48U; // bare hands
}

/// Pure-CPU material bag carried by the player (used directly by Build Mode & Storage Crates).
struct PlayerMaterials {
    static constexpr std::size_t kResourceCount = 27;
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
        set(ResourceId::WoodPlank, 999);
        set(ResourceId::Stone, 999);
        set(ResourceId::Dirt, 999);
        set(ResourceId::CopperOre, 999);
        set(ResourceId::IronOre, 999);
        set(ResourceId::Coal, 999);
        set(ResourceId::TinOre, 999);
        set(ResourceId::SilverOre, 999);
        set(ResourceId::GoldOre, 999);
        set(ResourceId::Food, 999);
        set(ResourceId::Clay, 999);
        set(ResourceId::FiredBrick, 999);
    }
};

} // namespace voxel
