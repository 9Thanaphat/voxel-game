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
};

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
        case BlockId::Air:    return "Air";
        case BlockId::Grass:  return "Grass";
        case BlockId::Dirt:   return "Dirt";
        case BlockId::Stone:  return "Stone";
        case BlockId::Sand:   return "Sand";
        case BlockId::Water:  return "Water";
        case BlockId::Wood:   return "Wood";
        case BlockId::Leaves: return "Leaves";
        case BlockId::Snow:   return "Snow";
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
