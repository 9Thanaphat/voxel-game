#pragma once

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <functional>

namespace voxel {

using u8 = std::uint8_t;
using u16 = std::uint16_t;
using u32 = std::uint32_t;
using u64 = std::uint64_t;
using i16 = std::int16_t;
using i32 = std::int32_t;
using i64 = std::int64_t;
using f32 = float;
using f64 = double;

constexpr i32 kChunkSize = 16;
constexpr i32 kChunkArea = kChunkSize * kChunkSize;
constexpr i32 kChunkVolume = kChunkSize * kChunkSize * kChunkSize;

/// Water surface height relative to a full block (top sits at y + 0.8).
constexpr f32 kWaterSurfaceHeight = 0.8f;

enum class BlockId : u8 {
    Air = 0,
    Grass = 1,
    Dirt = 2,
    Stone = 3,
    Sand = 4,
    Water = 5,
    Wood = 6,
    Leaves = 7,
    Snow = 8,
    LampWarm = 9,
    LampBlue = 10,
    LampGreen = 11,
    LampPurple = 12,
    LampRed = 13,
    DeepStone = 14,
    Gravel = 15,
    Ice = 16,
    Bedrock = 17,
    MineShaft = 18,
    OreCopper = 19,
    OreIron = 20,
};

/// BlockId (u8) bit layout:
///   bits 0..4 (0x1F) : Base block ID [0..31]
///   bits 5..6 (0x60) : 2-bit height step:
///                      - Crisp building slabs (bit 7 == 0): 0 = 100%, 1 = 25%, 2 = 50%, 3 = 75%
///                      - Smooth natural terrain (bit 7 == 1): 0 = 25%, 1 = 50%, 2 = 75%, 3 = 100%
///   bit  7    (0x80) : Smooth natural terrain flag (corners connect continuously across slopes)
constexpr u8 kHeightShift = 5U;
constexpr u8 kBaseBlockMask = 0x1FU;
constexpr u8 kSmoothTerrainBit = 0x80U;

static_assert(
    static_cast<u8>(BlockId::OreIron) <= kBaseBlockMask,
    "Base BlockId values must fit within kBaseBlockMask (0..31)");

[[nodiscard]] constexpr BlockId baseBlock(BlockId id) noexcept {
    return static_cast<BlockId>(static_cast<u8>(id) & kBaseBlockMask);
}

[[nodiscard]] constexpr bool isSmoothTerrain(BlockId id) noexcept {
    return (static_cast<u8>(id) & kSmoothTerrainBit) != 0U;
}

[[nodiscard]] constexpr u8 blockHeightStep(BlockId id) noexcept {
    return static_cast<u8>((static_cast<u8>(id) >> kHeightShift) & 3U);
}

[[nodiscard]] constexpr bool isSlab(BlockId id) noexcept {
    return !isSmoothTerrain(id) && blockHeightStep(id) != 0U;
}

[[nodiscard]] constexpr BlockId withHeightStep(BlockId id, u8 step) noexcept {
    const BlockId base = baseBlock(id);
    if (base == BlockId::Air || base == BlockId::Water) {
        return base;
    }
    return static_cast<BlockId>(
        static_cast<u8>(base) | static_cast<u8>((step & 3U) << kHeightShift));
}

[[nodiscard]] constexpr BlockId toSlabVariant(BlockId id) noexcept {
    return withHeightStep(id, 2U); // 50% crisp half slab
}

[[nodiscard]] constexpr BlockId makeSmoothTerrain(BlockId id, u8 subStep0to3) noexcept {
    const BlockId base = baseBlock(id);
    if (base == BlockId::Air || base == BlockId::Water || base == BlockId::Bedrock) {
        return base;
    }
    return static_cast<BlockId>(
        static_cast<u8>(base) |
        static_cast<u8>((subStep0to3 & 3U) << kHeightShift) |
        kSmoothTerrainBit);
}

[[nodiscard]] constexpr f32 blockTopHeight(BlockId id) noexcept {
    if (isSmoothTerrain(id)) {
        return 0.25f * static_cast<f32>(blockHeightStep(id) + 1U);
    }
    const u8 step = blockHeightStep(id);
    if (step == 1U) {
        return 0.25f;
    }
    if (step == 2U) {
        return 0.50f;
    }
    if (step == 3U) {
        return 0.75f;
    }
    if (baseBlock(id) == BlockId::Water) {
        return kWaterSurfaceHeight;
    }
    return 1.0f;
}

enum class WorldLayerType : u8 {
    Overworld = 0,
    Mine = 1,
    Dungeon = 2,
};

struct WorldLayerId {
    WorldLayerType type = WorldLayerType::Overworld;
    i32 instanceId = 0;
    i32 floor = 0;

    [[nodiscard]] constexpr bool operator==(const WorldLayerId&) const noexcept = default;
};

/// 16-bit 4-channel voxel light:
///   bits  0..3  : Red block light   [0..15]
///   bits  4..7  : Green block light [0..15]
///   bits  8..11 : Blue block light  [0..15]
///   bits 12..15 : Skylight          [0..15]
using LightSample = u16;

struct LightChannels {
    u8 r = 0;
    u8 g = 0;
    u8 b = 0;
    u8 sky = 0;
};

[[nodiscard]] constexpr LightSample packLight(u8 r, u8 g, u8 b, u8 sky) noexcept {
    return static_cast<LightSample>(
        (static_cast<u16>(r & 15U)) |
        (static_cast<u16>(g & 15U) << 4U) |
        (static_cast<u16>(b & 15U) << 8U) |
        (static_cast<u16>(sky & 15U) << 12U));
}

[[nodiscard]] constexpr u8 lightChannel(LightSample s, int channel) noexcept {
    return static_cast<u8>((s >> (channel * 4)) & 15U);
}

[[nodiscard]] constexpr LightSample setLightChannel(
    LightSample s,
    int channel,
    u8 value) noexcept {
    const u16 shift = static_cast<u16>(channel * 4);
    const u16 mask = static_cast<u16>(15U << shift);
    return static_cast<LightSample>((s & ~mask) | ((static_cast<u16>(value & 15U)) << shift));
}

[[nodiscard]] constexpr LightChannels unpackLight(LightSample s) noexcept {
    return LightChannels{
        lightChannel(s, 0),
        lightChannel(s, 1),
        lightChannel(s, 2),
        lightChannel(s, 3),
    };
}

[[nodiscard]] constexpr LightChannels blockLightEmission(BlockId id) noexcept {
    switch (baseBlock(id)) {
        case BlockId::LampWarm:   return {15, 11, 5, 0};
        case BlockId::LampBlue:   return {4, 12, 15, 0};
        case BlockId::LampGreen:  return {4, 15, 6, 0};
        case BlockId::LampPurple: return {13, 5, 15, 0};
        case BlockId::LampRed:    return {15, 4, 4, 0};
        case BlockId::MineShaft:  return {9, 7, 4, 0};
        default:                  return {0, 0, 0, 0};
    }
}

[[nodiscard]] constexpr bool isLightEmitter(BlockId id) noexcept {
    const auto e = blockLightEmission(id);
    return e.r > 0 || e.g > 0 || e.b > 0;
}

/// How much light is absorbed when passing through this block (15 = fully opaque).
[[nodiscard]] constexpr u8 lightOpacity(BlockId id) noexcept {
    const BlockId base = baseBlock(id);
    if (base == BlockId::Air || isSlab(id)) {
        return 1;
    }
    if (base == BlockId::Water) {
        return 2;
    }
    return 15;
}

[[nodiscard]] constexpr bool isSolid(BlockId id) noexcept {
    return baseBlock(id) != BlockId::Air;
}

/// True if the block covers its full 1x1 bottom footprint (solid cubes, slabs, smooth terrain).
[[nodiscard]] constexpr bool coversBottomFace(BlockId id) noexcept {
    const BlockId base = baseBlock(id);
    return base != BlockId::Air && base != BlockId::Water;
}

/// Full crisp opaque cubes hide all adjacent faces behind them.
/// Water, crisp partial slabs, and sloped smooth terrain blocks use custom face-culling rules.
[[nodiscard]] constexpr bool isOpaque(BlockId id) noexcept {
    const BlockId base = baseBlock(id);
    return base != BlockId::Air && base != BlockId::Water && !isSlab(id) && !isSmoothTerrain(id);
}

[[nodiscard]] constexpr bool isCollidable(BlockId id) noexcept {
    const BlockId base = baseBlock(id);
    return base != BlockId::Air && base != BlockId::Water;
}

[[nodiscard]] constexpr bool isBreakable(BlockId id) noexcept {
    const BlockId base = baseBlock(id);
    return base != BlockId::Air && base != BlockId::Bedrock;
}

[[nodiscard]] constexpr const char* blockName(BlockId id) noexcept {
    switch (baseBlock(id)) {
        case BlockId::Air:        return "Air";
        case BlockId::Grass:      return "Grass";
        case BlockId::Dirt:       return "Dirt";
        case BlockId::Stone:      return "Stone";
        case BlockId::Sand:       return "Sand";
        case BlockId::Water:      return "Water";
        case BlockId::Wood:       return "Wood";
        case BlockId::Leaves:     return "Leaves";
        case BlockId::Snow:       return "Snow";
        case BlockId::LampWarm:   return "Warm Lamp";
        case BlockId::LampBlue:   return "Blue Lamp";
        case BlockId::LampGreen:  return "Green Lamp";
        case BlockId::LampPurple: return "Purple Lamp";
        case BlockId::LampRed:    return "Red Lamp";
        case BlockId::DeepStone:  return "Deep Stone";
        case BlockId::Gravel:     return "Gravel";
        case BlockId::Ice:        return "Ice";
        case BlockId::Bedrock:    return "Bedrock";
        case BlockId::MineShaft:  return "Mine Shaft [E]";
        case BlockId::OreCopper:  return "Copper Ore";
        case BlockId::OreIron:    return "Iron Ore";
    }
    return "Unknown";
}

struct ChunkCoord {
    i32 x = 0;
    i32 y = 0;
    i32 z = 0;

    [[nodiscard]] constexpr bool operator==(const ChunkCoord&) const noexcept = default;
};

struct ChunkCoordHash {
    [[nodiscard]] std::size_t operator()(const ChunkCoord& c) const noexcept {
        const u64 hx = static_cast<u64>(static_cast<u32>(c.x)) * 73856093ULL;
        const u64 hy = static_cast<u64>(static_cast<u32>(c.y)) * 19349663ULL;
        const u64 hz = static_cast<u64>(static_cast<u32>(c.z)) * 83492791ULL;
        return static_cast<std::size_t>(hx ^ hy ^ hz);
    }
};

struct ColumnCoord {
    i32 x = 0;
    i32 z = 0;

    [[nodiscard]] constexpr bool operator==(const ColumnCoord&) const noexcept = default;
};

struct ColumnCoordHash {
    [[nodiscard]] std::size_t operator()(const ColumnCoord& c) const noexcept {
        const u64 hx = static_cast<u64>(static_cast<u32>(c.x)) * 73856093ULL;
        const u64 hz = static_cast<u64>(static_cast<u32>(c.z)) * 83492791ULL;
        return static_cast<std::size_t>(hx ^ hz);
    }
};

[[nodiscard]] constexpr i32 floorDivChunk(i32 worldCoord) noexcept {
    const i32 q = worldCoord / kChunkSize;
    const i32 r = worldCoord % kChunkSize;
    return (r < 0) ? (q - 1) : q;
}

[[nodiscard]] inline ChunkCoord worldToChunkCoord(f32 x, f32 y, f32 z) noexcept {
    return ChunkCoord{
        floorDivChunk(static_cast<i32>(std::floor(x))),
        floorDivChunk(static_cast<i32>(std::floor(y))),
        floorDivChunk(static_cast<i32>(std::floor(z))),
    };
}

} // namespace voxel
