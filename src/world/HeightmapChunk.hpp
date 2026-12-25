#pragma once

#include "core/Types.hpp"
#include "world/TerrainGenerator.hpp"

#include <glm/vec2.hpp>
#include <glm/vec3.hpp>

#include <array>
#include <algorithm>
#include <cmath>
#include <functional>
#include <memory>
#include <optional>
#include <vector>

namespace voxel {

struct WaterSpringSettings {
    bool enabled = true;
    bool stopWhenFull = false;
    f32 flowRate = 0.45f;
};

/// Each heightmap chunk covers kChunkSize x kChunkSize (16x16) cells of 1.0m each,
/// storing (kChunkSize + 1)^2 = 17x17 corner vertices so adjacent chunks share
/// bit-identical boundary heights and normals with zero seams.
constexpr i32 kTerrainSamplesPerSide = kChunkSize + 1;
constexpr i32 kTerrainSampleCount = kTerrainSamplesPerSide * kTerrainSamplesPerSide;
constexpr f32 kMaxDigDepth = 20.0f;
constexpr f32 kMaxRaiseHeight = 8.0f;
constexpr f32 kSoilDigDepth = 12.0f;

/// Limits edits relative to the original terrain, including flatten operations.
[[nodiscard]] constexpr f32 clampTerraformDelta(f32 delta) noexcept {
    return std::clamp(delta, -kMaxDigDepth, kMaxRaiseHeight);
}

/// A shallow tool cannot excavate rock or move an already deeper surface upward.
[[nodiscard]] constexpr f32 limitExcavation(f32 proposed, f32 current, f32 maxDepth) noexcept {
    return std::max(proposed, std::min(current, -maxDepth));
}

/// Soil moves only where excavation increased the slope beyond its stable angle.
[[nodiscard]] constexpr f32 soilTransferAmount(f32 srcHeight, f32 srcBase, f32 dstHeight, f32 dstBase) noexcept {
    const f32 stableSlope = std::max(1.5f, srcBase - dstBase + 0.35f);
    return std::max(0.0f, std::min({0.10f, (srcHeight - dstHeight - stableSlope) * 0.5f,
        kSoilDigDepth + srcHeight - srcBase, kMaxRaiseHeight - (dstHeight - dstBase)}));
}

enum class TerraformMode : u8 {
    Raise = 0,
    Lower = 1,
    Flatten = 2,
};

struct TerrainVertexSample {
    f32 height = 0.0f;       // Current height = baseHeight + applied delta
    f32 baseHeight = 0.0f;   // Deterministic unmodified noise height
    f32 temperature = 0.0f;  // [-1..1]
    f32 moisture = 0.5f;     // [0..1]
    f32 paintDirt = 0.0f;    // [0..1] exposed soil weight from terraforming/paths
    f32 waterDepth = 0.0f;   // [0..N] physical water column depth above ground (Mei et al. 2007)
    f32 fluxL = 0.0f;        // Virtual pipe outflow (-X)
    f32 fluxR = 0.0f;        // Virtual pipe outflow (+X)
    f32 fluxD = 0.0f;        // Virtual pipe outflow (-Z)
    f32 fluxU = 0.0f;        // Virtual pipe outflow (+Z)
    glm::vec2 flowDischarge{0.0f}; // EMA-filtered volumetric discharge q (m^3/s per 1m width)
    glm::vec2 flowVel{0.0f};       // Clamped, depth-ramped horizontal velocity for ripples/drift
    f32 springTargetY = -1e9f; // Cities: Skylines style water emitter target surface Y (> -1e8 = active)
    bool isSpring = false;   // Convenience mirror of springTargetY > -1e8f
    bool springEnabled = true;
    bool springStopWhenFull = false;
    bool springStopped = false;
    f32 springFlowRate = 0.45f;
    bool isOceanSource = false; // True only for columns that were naturally below sea level
    BiomeId biome = BiomeId::Plains;
};

struct TerrainRaycastHit {
    glm::vec3 point{0.0f};
    glm::vec3 normal{0.0f, 1.0f, 0.0f};
    f32 distance = 0.0f;
};

/// Packs integer world grid vertex coordinates (gx, gz) into a stable 64-bit key.
[[nodiscard]] constexpr u64 makeTerrainGridKey(i32 gx, i32 gz) noexcept {
    const u64 ux = static_cast<u64>(static_cast<u32>(gx));
    const u64 uz = static_cast<u64>(static_cast<u32>(gz));
    return (ux << 32U) | uz;
}

/// Pure-CPU immutable-friendly 17x17 vertex heightmap chunk for Overworld.
/// Zero OpenGL/SDL headers so it is safe to generate on worker threads and unit test headless.
class HeightmapChunk {
public:
    explicit HeightmapChunk(ColumnCoord coord = {}) noexcept : coord_(coord) {}

    [[nodiscard]] ColumnCoord coord() const noexcept { return coord_; }

    [[nodiscard]] static constexpr std::size_t index(i32 lx, i32 lz) noexcept {
        return static_cast<std::size_t>(lx + lz * kTerrainSamplesPerSide);
    }

    [[nodiscard]] const TerrainVertexSample& at(i32 lx, i32 lz) const noexcept {
        return samples_[index(lx, lz)];
    }

    [[nodiscard]] TerrainVertexSample& at(i32 lx, i32 lz) noexcept {
        return samples_[index(lx, lz)];
    }

    [[nodiscard]] f32 minHeight() const noexcept { return minHeight_; }
    [[nodiscard]] f32 maxHeight() const noexcept { return maxHeight_; }

    void recomputeBounds() noexcept;

    /// Deep copy for CoW terraform edits on the main thread.
    [[nodiscard]] std::shared_ptr<HeightmapChunk> clone() const {
        return std::make_shared<HeightmapChunk>(*this);
    }

    /// Interpolates exact triangle height matching HeightmapMesher's diagonal split.
    /// `fx, fz` are in [0..kChunkSize].
    [[nodiscard]] f32 sampleLocalTriangleHeight(f32 fx, f32 fz, i32 cellSize = 1) const noexcept;

    /// Smooth surface normal computed via central differences on local coordinates.
    [[nodiscard]] glm::vec3 sampleLocalNormal(f32 fx, f32 fz) const noexcept;

private:
    ColumnCoord coord_{};
    std::array<TerrainVertexSample, static_cast<std::size_t>(kTerrainSampleCount)> samples_{};
    f32 minHeight_ = 0.0f;
    f32 maxHeight_ = 0.0f;
};

/// Generates a 17x17 HeightmapChunk from TerrainGenerator's continuous 2D noise field.
/// Safe on any worker thread.
[[nodiscard]] std::shared_ptr<HeightmapChunk> generateHeightmapChunk(
    const TerrainGenerator& generator,
    ColumnCoord coord);

/// Diagonal split decision shared by HeightmapMesher and HeightmapChunk::sampleLocalTriangleHeight:
/// Corners: h00=(x,z), h01=(x,z+1), h11=(x+1,z+1), h10=(x+1,z).
/// True -> split along (0,1)-(1,0). False -> split along (0,0)-(1,1).
[[nodiscard]] inline bool chooseTerrainQuadFlip(
    f32 h00,
    f32 h01,
    f32 h11,
    f32 h10) noexcept {
    return std::abs(h01 - h10) < std::abs(h00 - h11);
}

/// Interpolates the exact rendered triangle height inside a single unit cell [0..1]^2.
[[nodiscard]] f32 interpolateTerrainCellHeight(
    f32 h00,
    f32 h01,
    f32 h11,
    f32 h10,
    f32 fx,
    f32 fz) noexcept;

/// Pure-CPU raycast against any continuous height function `sampleHeight(wx, wz) -> optional<f32>`.
/// Uses adaptive ray-marching followed by binary refinement for ~0.02m accuracy.
using HeightSamplerFn = std::function<std::optional<f32>(f32, f32)>;

[[nodiscard]] std::optional<TerrainRaycastHit> raycastHeightmap(
    const glm::vec3& origin,
    const glm::vec3& rawDirection,
    f32 maxDistance,
    const HeightSamplerFn& sampleHeight);

/// Computes smooth Valheim-style circular falloff weight in [0..1] at distance `dist`.
[[nodiscard]] f32 softBrushFalloff(f32 dist, f32 radius) noexcept;

} // namespace voxel
