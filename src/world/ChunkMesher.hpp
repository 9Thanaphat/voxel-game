#pragma once

#include "core/Types.hpp"
#include "world/Chunk.hpp"

#include <array>
#include <functional>
#include <memory>
#include <vector>

namespace voxel {

/// 4-byte packed voxel vertex:
///   bits  0..4  : local X [0..16]
///   bits  5..9  : local Y [0..16]
///   bits 10..14 : local Z [0..16]
///   bits 15..17 : face normal index [0..5]
///   bits 18..19 : vertex AO level [0..3]
///   bits 20..27 : block ID [0..255]
///   bits 28..31 : flags (bit 28 = lowered liquid surface, Y - 0.2)
using PackedVoxelVertex = u32;

constexpr u32 kVertexFlagLoweredLiquid = 1U;

/// Water surface height relative to a full block (top sits at y + 0.8).
constexpr f32 kWaterSurfaceHeight = 0.8f;

[[nodiscard]] constexpr PackedVoxelVertex packVoxelVertex(
    u32 x,
    u32 y,
    u32 z,
    u32 face,
    u32 ao,
    BlockId blockId,
    u32 flags = 0U) noexcept {
    return (x & 31U) |
           ((y & 31U) << 5U) |
           ((z & 31U) << 10U) |
           ((face & 7U) << 15U) |
           ((ao & 3U) << 18U) |
           ((static_cast<u32>(blockId) & 255U) << 20U) |
           ((flags & 15U) << 28U);
}

/// Pure CPU mesh payload ready to be transferred to the main OpenGL thread.
/// Opaque geometry (vertices/indices) and translucent water geometry are kept separate
/// so water can be drawn in a later alpha-blended pass.
struct ChunkMeshData {
    std::vector<PackedVoxelVertex> vertices;
    std::vector<u32> indices;
    std::vector<PackedVoxelVertex> waterVertices;
    std::vector<u32> waterIndices;

    [[nodiscard]] bool empty() const noexcept {
        return indices.empty() && waterIndices.empty();
    }
};

/// Immutable 3x3x3 snapshot of a chunk and its 26 neighbors for lock-free worker meshing.
struct ChunkNeighborhood {
    std::array<std::shared_ptr<const Chunk>, 27> chunks{};

    [[nodiscard]] static constexpr std::size_t slotIndex(i32 dx, i32 dy, i32 dz) noexcept {
        return static_cast<std::size_t>((dx + 1) + (dz + 1) * 3 + (dy + 1) * 9);
    }

    void setNeighbor(i32 dx, i32 dy, i32 dz, std::shared_ptr<const Chunk> chunk) noexcept {
        chunks[slotIndex(dx, dy, dz)] = std::move(chunk);
    }

    [[nodiscard]] const Chunk* center() const noexcept {
        return chunks[slotIndex(0, 0, 0)].get();
    }

    [[nodiscard]] const Chunk* neighbor(i32 dx, i32 dy, i32 dz) const noexcept {
        return chunks[slotIndex(dx, dy, dz)].get();
    }

    /// Samples a block in center-chunk local coordinates (supports [-1..16] per axis).
    [[nodiscard]] BlockId sample(i32 lx, i32 ly, i32 lz) const noexcept {
        i32 dx = 0;
        i32 dy = 0;
        i32 dz = 0;

        if (lx < 0) {
            dx = -1;
            lx += kChunkSize;
        } else if (lx >= kChunkSize) {
            dx = 1;
            lx -= kChunkSize;
        }

        if (ly < 0) {
            dy = -1;
            ly += kChunkSize;
        } else if (ly >= kChunkSize) {
            dy = 1;
            ly -= kChunkSize;
        }

        if (lz < 0) {
            dz = -1;
            lz += kChunkSize;
        } else if (lz >= kChunkSize) {
            dz = 1;
            lz -= kChunkSize;
        }

        const Chunk* target = neighbor(dx, dy, dz);
        return target ? target->get(lx, ly, lz) : BlockId::Air;
    }
};

/// Optional neighbor block sampler in chunk-local coordinates (may be out of [0..15]).
using BlockSampler = std::function<BlockId(i32, i32, i32)>;

/// Lock-free, pure CPU chunk mesher operating on a 3x3x3 immutable ChunkNeighborhood.
/// Includes fast-path skips for uniform Air and fully-occluded uniform Solid chunks.
[[nodiscard]] ChunkMeshData buildChunkMesh(const ChunkNeighborhood& neighborhood);

/// Convenience overload for single-chunk meshing with an optional callback sampler.
[[nodiscard]] ChunkMeshData buildChunkMesh(
    const Chunk& chunk,
    const BlockSampler& sampler = nullptr);

} // namespace voxel
