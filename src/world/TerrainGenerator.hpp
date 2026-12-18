#pragma once

#include "core/Types.hpp"
#include "world/Chunk.hpp"

#include <FastNoiseLite.h>

#include <array>
#include <memory>

namespace voxel {

/// Cached 2D column metadata shared by all 3D chunks in the same (cx, cz) column.
struct ColumnMeta {
    ColumnCoord coord{};
    std::array<i16, static_cast<std::size_t>(kChunkArea)> surfaceHeight{};
    i16 minSurfaceHeight = 0;
    i16 maxSurfaceHeight = 0;

    [[nodiscard]] static constexpr std::size_t index(i32 lx, i32 lz) noexcept {
        return static_cast<std::size_t>(lx + lz * kChunkSize);
    }

    [[nodiscard]] i16 heightAt(i32 lx, i32 lz) const noexcept {
        return surfaceHeight[index(lx, lz)];
    }
};

struct TerrainConfig {
    i32 seed = 1337;
    i32 minChunkY = -4;
    i32 maxChunkY = 3;
    i32 waterLevel = 4;
    i32 snowLevel = 22;
};

/// Immutable, thread-safe 3D voxel terrain generator powered by FastNoiseLite.
/// Produces rolling 2D heightmap terrain plus 3D underground caves.
class TerrainGenerator {
public:
    explicit TerrainGenerator(const TerrainConfig& config = {});

    [[nodiscard]] const TerrainConfig& config() const noexcept { return config_; }

    /// Computes 2D surface heightmap for column (cx, cz). Safe on any thread.
    [[nodiscard]] std::shared_ptr<const ColumnMeta> generateColumn(ColumnCoord coord) const;

    /// Generates a compacted 3D chunk using its column's 2D metadata. Safe on any thread.
    [[nodiscard]] std::shared_ptr<const Chunk> generateChunk(
        ChunkCoord coord,
        const ColumnMeta& column) const;

private:
    TerrainConfig config_{};
    FastNoiseLite surfaceNoise_{};
    FastNoiseLite detailNoise_{};
    FastNoiseLite caveNoise_{};
};

} // namespace voxel
