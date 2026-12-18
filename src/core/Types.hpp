#pragma once

#include <cstddef>
#include <cstdint>
#include <functional>

namespace voxel {

using u8 = std::uint8_t;
using u16 = std::uint16_t;
using u32 = std::uint32_t;
using u64 = std::uint64_t;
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

struct ChunkCoord {
    i32 x = 0;
    i32 y = 0;
    i32 z = 0;

    [[nodiscard]] constexpr bool operator==(const ChunkCoord&) const noexcept = default;
};

struct ChunkCoordHash {
    [[nodiscard]] std::size_t operator()(const ChunkCoord& c) const noexcept {
        // 3D spatial hash with large primes
        const u64 hx = static_cast<u64>(static_cast<u32>(c.x)) * 73856093ULL;
        const u64 hy = static_cast<u64>(static_cast<u32>(c.y)) * 19349663ULL;
        const u64 hz = static_cast<u64>(static_cast<u32>(c.z)) * 83492791ULL;
        return static_cast<std::size_t>(hx ^ hy ^ hz);
    }
};

} // namespace voxel
