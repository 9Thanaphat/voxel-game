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
    switch (id) {
        case BlockId::LampWarm:   return {15, 11, 5, 0};
        case BlockId::LampBlue:   return {4, 12, 15, 0};
        case BlockId::LampGreen:  return {4, 15, 6, 0};
        case BlockId::LampPurple: return {13, 5, 15, 0};
        case BlockId::LampRed:    return {15, 4, 4, 0};
        default:                  return {0, 0, 0, 0};
    }
}

[[nodiscard]] constexpr bool isLightEmitter(BlockId id) noexcept {
    const auto e = blockLightEmission(id);
    return e.r > 0 || e.g > 0 || e.b > 0;
}

/// How much light is absorbed when passing through this block (15 = fully opaque).
[[nodiscard]] constexpr u8 lightOpacity(BlockId id) noexcept {
    if (id == BlockId::Air) {
        return 1;
    }
    if (id == BlockId::Water) {
        return 2;
    }
    return 15;
}

[[nodiscard]] constexpr bool isSolid(BlockId id) noexcept {
    return id != BlockId::Air;
}

/// Opaque blocks hide faces behind them. Water is solid-but-transparent.
[[nodiscard]] constexpr bool isOpaque(BlockId id) noexcept {
    return id != BlockId::Air && id != BlockId::Water;
}

[[nodiscard]] constexpr bool isCollidable(BlockId id) noexcept {
    return id != BlockId::Air && id != BlockId::Water;
}

[[nodiscard]] constexpr const char* blockName(BlockId id) noexcept {
    switch (id) {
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
