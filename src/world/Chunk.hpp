#pragma once

#include "core/Types.hpp"

#include <array>
#include <cassert>

namespace voxel {

/// Contiguous 16x16x16 voxel storage (4 KiB).
/// Pure CPU value type: safe to generate and read on worker threads.
class Chunk {
public:
    explicit Chunk(ChunkCoord coord = {}) noexcept : coord_(coord) {
        blocks_.fill(BlockId::Air);
    }

    [[nodiscard]] ChunkCoord coord() const noexcept { return coord_; }

    [[nodiscard]] static constexpr bool inBounds(i32 x, i32 y, i32 z) noexcept {
        return x >= 0 && x < kChunkSize &&
               y >= 0 && y < kChunkSize &&
               z >= 0 && z < kChunkSize;
    }

    [[nodiscard]] static constexpr std::size_t index(i32 x, i32 y, i32 z) noexcept {
        return static_cast<std::size_t>(x + z * kChunkSize + y * kChunkArea);
    }

    [[nodiscard]] BlockId get(i32 x, i32 y, i32 z) const noexcept {
        if (!inBounds(x, y, z)) {
            return BlockId::Air;
        }
        return blocks_[index(x, y, z)];
    }

    void set(i32 x, i32 y, i32 z, BlockId id) noexcept {
        assert(inBounds(x, y, z));
        blocks_[index(x, y, z)] = id;
    }

    /// Populates the chunk with a deterministic starter procedural landscape.
    void generateStarterTerrain() noexcept;

private:
    ChunkCoord coord_{};
    std::array<BlockId, static_cast<std::size_t>(kChunkVolume)> blocks_{};
};

} // namespace voxel
