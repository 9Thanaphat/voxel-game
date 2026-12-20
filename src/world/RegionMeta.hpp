#pragma once

#include "core/Types.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdlib>

namespace voxel {

constexpr i32 kRegionSizeBlocks = 512;

struct RegionCoord {
    i32 x = 0;
    i32 z = 0;

    [[nodiscard]] constexpr bool operator==(const RegionCoord&) const noexcept = default;
};

struct RegionInfo {
    RegionCoord coord{};
    i32 tier = 0;
    i32 levelMin = 1;
    i32 levelMax = 5;
    i32 dungeonAnchorX = 0;
    i32 dungeonAnchorZ = 0;
    const char* name = "Starter Valley";
};

[[nodiscard]] constexpr i32 floorDivRegion(i32 worldCoord) noexcept {
    const i32 q = worldCoord / kRegionSizeBlocks;
    const i32 r = worldCoord % kRegionSizeBlocks;
    return (r < 0) ? (q - 1) : q;
}

[[nodiscard]] constexpr u64 hashRegionCoord(i32 seed, i32 rx, i32 rz) noexcept {
    u64 h = static_cast<u64>(static_cast<u32>(seed)) * 0x9E3779B97F4A7C15ULL;
    h ^= static_cast<u64>(static_cast<u32>(rx)) * 0xBF58476D1CE4E5B9ULL;
    h ^= static_cast<u64>(static_cast<u32>(rz)) * 0x94D049BB133111EBULL;
    h ^= (h >> 30U);
    h *= 0xBF58476D1CE4E5B9ULL;
    h ^= (h >> 27U);
    return h;
}

/// Pure CPU deterministic MMORPG Region query (512x512 blocks per region).
/// Provides danger tier, level band, region flavor name, and a deterministic Dungeon anchor.
[[nodiscard]] inline RegionInfo sampleRegion(i32 worldSeed, i32 wx, i32 wz) noexcept {
    const i32 rx = floorDivRegion(wx);
    const i32 rz = floorDivRegion(wz);

    const i32 ring = std::max(std::abs(rx), std::abs(rz));
    const u64 h = hashRegionCoord(worldSeed, rx, rz);

    RegionInfo info{};
    info.coord = RegionCoord{rx, rz};
    info.tier = ring;

    if (ring == 0) {
        info.levelMin = 1;
        info.levelMax = 5;
        info.name = "Starter Valley";
    } else if (ring == 1) {
        info.levelMin = 6;
        info.levelMax = 12;
        static constexpr std::array<const char*, 4> kRing1Names = {{
            "Emerald Basin",
            "Ironwood Foothills",
            "Riverbend Frontier",
            "Sunlit Highlands",
        }};
        info.name = kRing1Names[static_cast<std::size_t>(h % kRing1Names.size())];
    } else if (ring == 2) {
        info.levelMin = 13;
        info.levelMax = 22;
        static constexpr std::array<const char*, 4> kRing2Names = {{
            "Frostpeak Ridge",
            "Shattered Crags",
            "Deeppine Wilds",
            "Ashen Plateau",
        }};
        info.name = kRing2Names[static_cast<std::size_t>(h % kRing2Names.size())];
    } else {
        info.levelMin = 23 + (ring - 3) * 10;
        info.levelMax = info.levelMin + 12;
        static constexpr std::array<const char*, 4> kOuterNames = {{
            "Elderfang Peaks",
            "Dragonspine Range",
            "Obsidian Frontier",
            "Abyssal Reach",
        }};
        info.name = kOuterNames[static_cast<std::size_t>(h % kOuterNames.size())];
    }

    // Deterministic Dungeon Portal anchor well inside the region (margin 96..416)
    const i32 offX = 96 + static_cast<i32>((h >> 8U) % 320U);
    const i32 offZ = 96 + static_cast<i32>((h >> 20U) % 320U);
    info.dungeonAnchorX = rx * kRegionSizeBlocks + offX;
    info.dungeonAnchorZ = rz * kRegionSizeBlocks + offZ;

    return info;
}

} // namespace voxel
