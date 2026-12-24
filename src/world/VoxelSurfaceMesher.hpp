#pragma once

#include "core/Types.hpp"
#include "world/CarveVolume.hpp"
#include "world/CaveWaterSystem.hpp"
#include "world/HeightmapChunk.hpp"
#include "world/HeightmapMesher.hpp"

#include <vector>

namespace voxel {

/// Optional adjacent carved volumes for seamless cross-chunk tunnels and boundaries.
struct CarveNeighbors {
    const CarveVolume* negX = nullptr;
    const CarveVolume* posX = nullptr;
    const CarveVolume* negZ = nullptr;
    const CarveVolume* posZ = nullptr;
};

/// Optional world-space heightmap sampler for seamless boundary evaluations across chunks.
using WorldHeightSampler = std::function<f32(f32 wx, f32 wz)>;

/// Builds a smooth Surface Nets terrain mesh for an edited Overworld chunk.
/// Outputs the exact same `TerrainMeshData` / `TerrainVertex` layout as `buildHeightmapMesh`
/// so the Renderer requires zero new shader passes.
/// Pure CPU (zero OpenGL/SDL headers).
[[nodiscard]] TerrainMeshData buildCarvedVoxelMesh(
    const HeightmapChunk& chunk,
    const CarveVolume& carve,
    const CarveNeighbors& neighbors,
    f32 waterLevelY,
    const WorldHeightSampler& sampleWorldHeight = nullptr,
    const std::vector<CaveWaterCell>* caveWaterCells = nullptr);

} // namespace voxel
