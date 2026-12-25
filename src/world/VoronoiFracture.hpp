#pragma once

#include "core/Types.hpp"

#include <glm/vec2.hpp>
#include <glm/vec3.hpp>

#include <array>
#include <vector>

namespace voxel {

struct TerrainMeshData;

/// Compact persistent per-block 3D Voronoi fracture state (8 bytes).
/// Stored lazily inside `Chunk` only for blocks that have been partially dug.
/// Pure CPU (zero OpenGL/SDL headers).
struct BlockVoronoiState {
    static constexpr u8 kDefaultCells = 12U;
    static constexpr u8 kMaxCells = 16U;

    u16 removedMask = 0U;   // Bit k = 1 -> Voronoi shard k has broken off & stays missing
    u8 cellCount = kDefaultCells;
    u8 hitFace = 0U;        // Last hit face [0..5]
    u8 seedSalt = 0U;       // Deterministic variation salt
    u8 pad0_ = 0U;
    u16 pad1_ = 0U;

    [[nodiscard]] bool intact() const noexcept { return removedMask == 0U; }

    [[nodiscard]] u16 fullMask() const noexcept {
        if (cellCount >= 16U) {
            return 0xFFFFU;
        }
        return static_cast<u16>((1U << cellCount) - 1U);
    }

    [[nodiscard]] bool fullyBroken() const noexcept {
        const u16 full = fullMask();
        return (removedMask & full) == full;
    }

    [[nodiscard]] u8 removedCount() const noexcept {
        u16 m = static_cast<u16>(removedMask & fullMask());
        u8 count = 0U;
        while (m != 0U) {
            m = static_cast<u16>(m & (m - 1U));
            ++count;
        }
        return count;
    }

    [[nodiscard]] u8 carveAmount() const noexcept {
        if (cellCount == 0U) {
            return 0U;
        }
        if (fullyBroken()) {
            return 255U;
        }
        const i32 c = static_cast<i32>(removedCount()) * 255 / static_cast<i32>(cellCount);
        return static_cast<u8>(c < 0 ? 0 : (c > 254 ? 254 : c));
    }
};

static_assert(sizeof(BlockVoronoiState) == 8, "BlockVoronoiState should stay compact (8 bytes)");

/// Generates `cellCount` (<= 16) balanced, stratified 3D Voronoi seed points in [0.06, 0.94]^3
/// deterministically from world voxel coordinates `(wx, wy, wz)` + `seedSalt`.
void generateVoronoiSites(
    i32 wx,
    i32 wy,
    i32 wz,
    u8 cellCount,
    u8 seedSalt,
    std::array<glm::vec3, BlockVoronoiState::kMaxCells>& outSites) noexcept;

/// Breaks off up to `shardsToBreak` remaining intact Voronoi shard(s) nearest to
/// `localHit` (in [0, 1]^3), biased toward the hit surface side (`hitNormal`).
/// Optionally appends the local [0, 1]^3 centroids of newly broken shards.
/// Returns the number of shards actually broken off.
u8 fractureVoronoiAtHit(
    BlockVoronoiState& state,
    i32 wx,
    i32 wy,
    i32 wz,
    const glm::vec3& localHit,
    const glm::vec3& hitNormal,
    u8 shardsToBreak,
    std::vector<glm::vec3>* outBrokenLocalCentroids = nullptr);

/// Evaluates continuous intact solidity [0..1] of a partially Voronoi-fractured block
/// at one of its 8 unit-cube corners `corner01` (each axis in {0, 1}).
/// Shared by `ChunkSurfaceNets` and `World::sampleSolidity` so digging carves smooth,
/// organic, watertight Voronoi concavities with ZERO boxy cube pops or 0.5m shifts!
[[nodiscard]] f32 evaluateVoronoiCornerSolidity(
    i32 wx,
    i32 wy,
    i32 wz,
    const glm::vec3& corner01,
    const BlockVoronoiState& state) noexcept;

/// Emits crisp, flat-faceted, watertight 3D Voronoi shard polygons for all remaining intact
/// cells of a partially fractured block at chunk-local `(lx, ly, lz)` into `outMesh`.
/// Uses exact Sutherland-Hodgman half-space clipping against perpendicular bisector planes.
void appendVoronoiFracturedBlockMesh(
    TerrainMeshData& outMesh,
    i32 wx,
    i32 wy,
    i32 wz,
    i32 lx,
    i32 ly,
    i32 lz,
    BlockId blockId,
    const BlockVoronoiState& state,
    const glm::vec2& climate,
    const std::array<bool, 6>& emitOuterFace);

} // namespace voxel
