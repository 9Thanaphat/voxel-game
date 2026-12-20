#pragma once

#include "core/Types.hpp"
#include "world/Chunk.hpp"

#include <FastNoiseLite.h>

#include <array>
#include <memory>

namespace voxel {

enum class BiomeId : u8 {
    Ocean = 0,
    Beach = 1,
    Plains = 2,
    Forest = 3,
    Desert = 4,
    Taiga = 5,
    Alpine = 6,
};

struct SurfaceSample {
    f32 baseHeight = 12.0f;
    f32 erosion = 0.0f;
    f32 overhangStrength = 0.0f;
    f32 temperature = 0.0f;
    BiomeId biome = BiomeId::Plains;
};

/// Cached 2D column metadata shared by all 3D chunks in the same (cx, cz) column.
struct ColumnMeta {
    ColumnCoord coord{};
    std::array<i16, static_cast<std::size_t>(kChunkArea)> surfaceHeight{};
    std::array<f32, static_cast<std::size_t>(kChunkArea)> slope{};
    std::array<f32, static_cast<std::size_t>(kChunkArea)> overhangStrength{};
    std::array<BiomeId, static_cast<std::size_t>(kChunkArea)> biome{};
    i16 minSurfaceHeight = 0;
    i16 maxSurfaceHeight = 0;
    i16 maxPossibleSolidY = 0;

    [[nodiscard]] static constexpr std::size_t index(i32 lx, i32 lz) noexcept {
        return static_cast<std::size_t>(lx + lz * kChunkSize);
    }

    [[nodiscard]] i16 heightAt(i32 lx, i32 lz) const noexcept {
        return surfaceHeight[index(lx, lz)];
    }

    [[nodiscard]] f32 slopeAt(i32 lx, i32 lz) const noexcept {
        return slope[index(lx, lz)];
    }

    [[nodiscard]] f32 overhangAt(i32 lx, i32 lz) const noexcept {
        return overhangStrength[index(lx, lz)];
    }

    [[nodiscard]] BiomeId biomeAt(i32 lx, i32 lz) const noexcept {
        return biome[index(lx, lz)];
    }
};

struct TerrainConfig {
    i32 seed = 1337;
    i32 minChunkY = -8;
    i32 maxChunkY = 14;
    i32 waterLevel = 8;
    i32 snowLevel = 105;
    f32 continentFreq = 0.0018f;
    f32 ridgeFreq = 0.0046f;
    f32 warpAmp = 42.0f;
    f32 mountainScale = 1.0f;
    f32 overhangScale = 1.0f;
    f32 caveDensity = 0.013f;
};

/// Immutable, thread-safe 3D voxel terrain generator powered by FastNoiseLite.
/// Uses domain-warped Multi-Noise (Continentalness, Erosion, Ridged Peaks, Rivers)
/// with piecewise splines, 3D cliff overhangs, dual-noise caves, and slope painting.
class TerrainGenerator {
public:
    explicit TerrainGenerator(const TerrainConfig& config = {});

    [[nodiscard]] const TerrainConfig& config() const noexcept { return config_; }

    /// Samples macro surface height & biome at world (wx, wz). Thread-safe.
    [[nodiscard]] SurfaceSample sampleSurface(f32 wx, f32 wz) const noexcept;

    /// Samples macro surface height, finite-diff slope, and top block ID for Distant LOD.
    [[nodiscard]] BlockId sampleLodSurfaceBlock(
        f32 wx,
        f32 wz,
        f32& outHeight,
        f32& outSlope) const noexcept;

    /// Computes 2D surface heightmap, slope, and biomes for column (cx, cz). Safe on any thread.
    [[nodiscard]] std::shared_ptr<const ColumnMeta> generateColumn(ColumnCoord coord) const;

    /// Generates a compacted 3D chunk using its column's 2D metadata. Safe on any thread.
    [[nodiscard]] std::shared_ptr<const Chunk> generateChunk(
        ChunkCoord coord,
        const ColumnMeta& column) const;

private:
    [[nodiscard]] BlockId pickSurfaceBlock(
        i32 wy,
        f32 slopeVal,
        BiomeId biomeId,
        f32 temperature) const noexcept;

    TerrainConfig config_{};
    FastNoiseLite warpNoise_{};
    FastNoiseLite continentalNoise_{};
    FastNoiseLite erosionNoise_{};
    FastNoiseLite peaksValleysNoise_{};
    FastNoiseLite riverNoise_{};
    FastNoiseLite temperatureNoise_{};
    FastNoiseLite detailNoise_{};
    FastNoiseLite overhangNoise_{};
    FastNoiseLite caveCheeseNoise_{};
    FastNoiseLite caveSpaghettiA_{};
    FastNoiseLite caveSpaghettiB_{};
};

} // namespace voxel
