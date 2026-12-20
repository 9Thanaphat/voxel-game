#pragma once

#include "core/Types.hpp"
#include "world/RegionMeta.hpp"
#include "world/TerrainGenerator.hpp"

#include <glm/vec2.hpp>
#include <glm/vec3.hpp>

#include <optional>
#include <vector>

namespace voxel {

struct RiverPoint {
    glm::vec3 pos{0.0f};   // Water surface world coordinate (wx, waterY, wz)
    f32 width = 3.0f;      // Channel half-width * 2 in meters
    f32 along = 0.0f;      // Cumulative arc length from spring (drives flowing UV)
    f32 steepness = 0.0f;  // [0..1] slope blend -> >= 0.30 renders as waterfall cascade
    glm::vec2 right{1.0f, 0.0f};
};

struct RiverPath {
    std::vector<RiverPoint> points;
    glm::vec3 springPos{0.0f};
    glm::vec3 boundsMin{0.0f};
    glm::vec3 boundsMax{0.0f};
};

struct RiverRibbonVertex {
    glm::vec3 position{0.0f};
    glm::vec2 uv{0.0f};       // x = cross [0..1], y = along distance
    f32 steepness = 0.0f;     // [0..1] waterfall intensity
    f32 edgeFade = 1.0f;      // 1 = center, 0 = fades out cleanly at banks/start/end
};

struct RiverRibbonMeshData {
    std::vector<RiverRibbonVertex> vertices;
    std::vector<u32> indices;
    glm::vec3 boundsMin{0.0f};
    glm::vec3 boundsMax{0.0f};

    [[nodiscard]] bool empty() const noexcept { return indices.empty(); }
};

struct RiverInfluence {
    bool inChannel = false;
    f32 bedTargetY = 0.0f;    // Target carved ground height
    f32 waterSurfaceY = 0.0f; // River surface height at nearest spline point
    f32 carveWeight = 0.0f;   // [0..1] smooth blend from bank (0) to channel center (1)
    f32 bankDirt = 0.0f;      // [0..1] wet gravel/soil along banks
};

/// Generates deterministic downhill mountain-to-sea rivers inside a 512x512 region.
/// Pure CPU (zero OpenGL/SDL headers).
[[nodiscard]] std::vector<RiverPath> generateRegionRivers(
    i32 worldSeed,
    RegionCoord region,
    const TerrainGenerator& generator);

/// Evaluates whether world (wx, wz) lies inside or near any river channel in `rivers`.
[[nodiscard]] RiverInfluence sampleRiverInfluence(
    f32 wx,
    f32 wz,
    const std::vector<RiverPath>& rivers) noexcept;

/// Builds a single combined flowing ribbon mesh for all rivers in a region.
[[nodiscard]] RiverRibbonMeshData buildRiverRibbonMesh(
    const std::vector<RiverPath>& rivers);

} // namespace voxel
