#pragma once

#include "core/Types.hpp"
#include "world/Chunk.hpp"

#include <functional>
#include <vector>

namespace voxel {

/// 4-byte packed voxel vertex:
///   bits  0..4  : local X [0..16]
///   bits  5..9  : local Y [0..16]
///   bits 10..14 : local Z [0..16]
///   bits 15..17 : face normal index [0..5]
///   bits 18..19 : vertex AO level [0..3]
///   bits 20..27 : block ID [0..255]
///   bits 28..31 : reserved (sunlight / flags)
using PackedVoxelVertex = u32;

[[nodiscard]] constexpr PackedVoxelVertex packVoxelVertex(
    u32 x,
    u32 y,
    u32 z,
    u32 face,
    u32 ao,
    BlockId blockId) noexcept {
    return (x & 31U) |
           ((y & 31U) << 5U) |
           ((z & 31U) << 10U) |
           ((face & 7U) << 15U) |
           ((ao & 3U) << 18U) |
           ((static_cast<u32>(blockId) & 255U) << 20U);
}

/// Pure CPU mesh payload ready to be transferred to the main OpenGL thread.
struct ChunkMeshData {
    std::vector<PackedVoxelVertex> vertices;
    std::vector<u32> indices;

    [[nodiscard]] bool empty() const noexcept { return indices.empty(); }
};

/// Optional neighbor block sampler in chunk-local coordinates (may be out of [0..15]).
using BlockSampler = std::function<BlockId(i32, i32, i32)>;

/// Thread-safe, pure CPU chunk mesher with face culling and 4-level vertex AO.
/// Designed as a drop-in seam for upgrading to greedy meshing on worker threads.
[[nodiscard]] ChunkMeshData buildChunkMesh(
    const Chunk& chunk,
    const BlockSampler& sampler = nullptr);

} // namespace voxel
