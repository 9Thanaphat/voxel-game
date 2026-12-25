#pragma once

#include "world/ChunkMesher.hpp"
#include "world/HeightmapMesher.hpp"
#include "world/TerrainGenerator.hpp"

namespace voxel {

/// Builds a smooth Naive Surface Nets mesh from a 16x16x16 voxel `Chunk` grid.
///
/// Storage stays voxel-based (blocks + light + water); this only changes the
/// extracted surface so solid terrain renders as one continuous rounded sheet
/// instead of hard cube faces. Outputs `TerrainMeshData` so the existing
/// `terrainProgram_` path renders it with zero new shader passes.
///
/// Density field: for each grid corner, average the "solid terrain" occupancy of
/// the 8 surrounding voxels (air and water count as empty) -> continuous density
/// in [-0.5, +0.5]. Pure CPU (zero OpenGL/SDL headers).
///
/// `waterLevelY` (world Y) emits a flat ocean/lake water surface clipped to where
/// terrain sits below that level, plus elevated `VoxelWaterSim` water cells.
/// `column` (optional) provides real per-column biome temperature/moisture.
[[nodiscard]] TerrainMeshData buildChunkSurfaceNets(
    const ChunkNeighborhood& neighborhood,
    f32 waterLevelY = -1e9f,
    const ColumnMeta* column = nullptr);

} // namespace voxel
