#pragma once

#include "core/Types.hpp"
#include "world/Chunk.hpp"
#include "world/StorageSystem.hpp"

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
    Swamp = 7,
    SnowyTundra = 8,
    BirchGrove = 9,
    AutumnForest = 10,
    RedwoodForest = 11,
    Savanna = 12,
};

[[nodiscard]] const char* biomeName(BiomeId id) noexcept;

struct OreSample {
    ResourceId ore = ResourceId::None;
    f32 richness = 0.0f; // [0..1] vein core intensity
};

struct SurfaceSample {
    f32 baseHeight = 12.0f;
    f32 erosion = 0.0f;
    f32 overhangStrength = 0.0f;
    f32 temperature = 0.0f;
    f32 moisture = 0.5f;
    BiomeId biome = BiomeId::Plains;
};

/// Cached 2D column metadata shared by all 3D chunks in the same (cx, cz) column.
struct ColumnMeta {
    ColumnCoord coord{};
    std::array<i16, static_cast<std::size_t>(kChunkArea)> surfaceHeight{};
    std::array<i16, static_cast<std::size_t>(kChunkArea)> localMinHeight{};
    std::array<f32, static_cast<std::size_t>(kChunkArea)> slope{};
    std::array<f32, static_cast<std::size_t>(kChunkArea)> overhangStrength{};
    std::array<f32, static_cast<std::size_t>(kChunkArea)> temperature{};
    std::array<f32, static_cast<std::size_t>(kChunkArea)> moisture{};
    std::array<BiomeId, static_cast<std::size_t>(kChunkArea)> biome{};
    std::array<u8, static_cast<std::size_t>(kChunkArea)> halfStep{};
    i16 minSurfaceHeight = 0;
    i16 maxSurfaceHeight = 0;
    i16 maxPossibleSolidY = 0;
    i16 skirtMinY = 0;       // Minimum surface height across column + 1-block neighbor border
    i16 shellMinChunkY = 0;  // Lowest chunk Y needed for watertight surface shell / mine band
    i16 shellMaxChunkY = 0;  // Highest chunk Y needed for surface shell / mine band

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

    [[nodiscard]] f32 temperatureAt(i32 lx, i32 lz) const noexcept {
        return temperature[index(lx, lz)];
    }

    [[nodiscard]] f32 moistureAt(i32 lx, i32 lz) const noexcept {
        return moisture[index(lx, lz)];
    }

    [[nodiscard]] BiomeId biomeAt(i32 lx, i32 lz) const noexcept {
        return biome[index(lx, lz)];
    }
};

enum class TerrainPreset : u8 {
    Realistic = 0,
    Superflat = 1,
};

struct TerrainConfig {
    WorldLayerType layerType = WorldLayerType::Overworld;
    TerrainPreset preset = TerrainPreset::Realistic;
    i32 seed = 1337;
    i32 mineFloor = 1;
    i32 crustDepth = 6; // Diggable surface depth on Overworld before hitting Bedrock
    i32 minChunkY = -2;
    i32 maxChunkY = 14;
    i32 waterLevel = 8;
    i32 snowLevel = 105;
    i32 meshCellSize = 1; // Runtime/debug surface mesh spacing in meters; does not affect generation.
    f32 lowPolyAmount = 0.0f; // Blend smooth normals toward per-triangle flat shading [0..1].
    f32 flatHeight = 15.0f;
    f32 continentFreq = 0.00068f; // Continental-scale landmasses (1,500m - 3,000m)
    f32 ridgeFreq = 0.0036f;
    f32 warpAmp = 52.0f;
    f32 mountainScale = 0.78f;
    f32 overhangScale = 0.85f;
    f32 caveDensity = 0.028f; // Used by Mine Layer (Overworld is heightmap)
    i32 riverCount = 3;       // Mountain rivers per 512x512 region (0..8)
    f32 riverWidthScale = 1.0f; // Channel width multiplier (0.50..2.20)
    f32 biomeScale = 1.0f;      // [0.5 .. 2.5] climate zone size multiplier
    f32 temperatureBias = 0.0f; // [-0.5 .. +0.5] global temperature shift
    f32 moistureBias = 0.0f;    // [-0.5 .. +0.5] global moisture shift
    f32 oreRichness = 1.0f;     // [0.3 .. 2.2] geological ore vein abundance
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

    /// Evaluates deterministic 3D geological dipping ore vein at world (wx, wy, wz). Thread-safe.
    [[nodiscard]] OreSample sampleOreVein(
        f32 wx,
        f32 wy,
        f32 wz,
        f32 surfaceY,
        BiomeId biome) const noexcept;

    /// Searches spirally around (0, 0) for a warm, flat, build-friendly starter spawn point.
    void findStarterSpawnXZ(i32& outX, i32& outZ) const noexcept;

    /// Samples macro surface height, finite-diff slope, and top block ID at world (wx, wz).
    [[nodiscard]] BlockId sampleSurfaceBlock(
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
    FastNoiseLite moistureNoise_{};
    FastNoiseLite foothillNoise_{};
    FastNoiseLite duneNoise_{};
    FastNoiseLite detailNoise_{};
    FastNoiseLite overhangNoise_{};
    FastNoiseLite caveCheeseNoise_{};
    FastNoiseLite caveSpaghettiA_{};
    FastNoiseLite caveSpaghettiB_{};
    FastNoiseLite oreProvinceNoise_{};
    FastNoiseLite oreVeinANoise_{};
    FastNoiseLite oreVeinBNoise_{};
    FastNoiseLite oreCopperNoise_{};
    FastNoiseLite oreIronNoise_{};
};

} // namespace voxel
