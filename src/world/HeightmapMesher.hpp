#pragma once

#include "core/Types.hpp"
#include "world/HeightmapChunk.hpp"

#include <glm/vec2.hpp>
#include <glm/vec3.hpp>

#include <vector>

namespace voxel {

/// Compact GPU vertex for Valheim-style continuous Overworld heightmap terrain & pipe water.
struct TerrainVertex {
    glm::vec3 position{0.0f}; // World-space (wx, wy, wz) relative to chunk origin
    glm::vec3 normal{0.0f, 1.0f, 0.0f};
    f32 paintDirt = 0.0f;     // [0..1] exposed soil weight from terraforming
    f32 waterDepth = 0.0f;    // Water surface depth above seabed (for water mesh pass)
    glm::vec2 flowVel{0.0f};  // Physical shallow-water flow vector for ripples/waterfalls
    glm::vec2 climate{0.0f, 0.5f}; // Real CPU (temperature [-1..1], moisture [0..1])
};

/// Pure-CPU terrain + water mesh data ready to upload to OpenGL on the main thread.
struct TerrainMeshData {
    std::vector<TerrainVertex> vertices;
    std::vector<u32> indices;
    std::vector<TerrainVertex> waterVertices;
    std::vector<u32> waterIndices;

    [[nodiscard]] bool empty() const noexcept {
        return indices.empty() && waterIndices.empty();
    }
};

/// Optional neighbor vertex sampler for seamless cross-chunk normals.
/// Local vertex coordinates may be -1 or kTerrainSamplesPerSide (17).
using TerrainSampleGetter = std::function<std::optional<f32>(i32 lx, i32 lz)>;

/// Builds continuous triangle mesh + flat water plane for a 17x17 HeightmapChunk.
/// Pure CPU (zero OpenGL/SDL headers).
[[nodiscard]] TerrainMeshData buildHeightmapMesh(
    const HeightmapChunk& chunk,
    f32 waterLevelY,
    const TerrainSampleGetter& sampleNeighborHeight = nullptr,
    i32 meshCellSize = 1,
    bool growGrass = false);

} // namespace voxel
