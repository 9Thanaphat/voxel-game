#pragma once

#include "core/Types.hpp"
#include "world/EarthDemLoader.hpp"
#include "world/HeightmapMesher.hpp"
#include "world/PlanetFrame.hpp"

#include <glm/vec3.hpp>

#include <vector>

namespace voxel {

struct CubeSphereConfig {
    PlanetConfig planet{};
    i32 seed = 1337;
    i32 minDepth = 0;           // Minimum subdivision depth on all 6 faces (2 = smooth round globe)
    i32 maxDepth = 16;          // 6,371 km -> ~150m patches near camera (voxel bubble covers 0..300m)
    i32 patchRes = 8;           // Grid quads per leaf patch edge (8x8 = 128 tris/patch)
    f64 splitFactor = 1.65;     // Split when nodeArcSize / distToCamera > splitFactor
    std::size_t maxLeaves = 220; // Strict memory & draw budget
    f64 reliefNormalScale = 12.0; // Shading-only boost; geometry stays true 1x meters
    bool clampOceanToSeaLevel = false; // True = watertight sphere (no overlapping water z-fighting)
    bool computeVertexNormals = true;  // False skips 2 extra DEM samples/vert when GPU computes per-pixel normals
};

struct CubeSphereStats {
    std::size_t leafCount = 0;
    i32 maxDepthReached = 0;
    u32 triangles = 0;
};

/// Pure-CPU 6-face Cube-Sphere Quadtree LOD planet mesh builder.
/// Outputs camera-relative f32 `TerrainMeshData` computed from f64 world coordinates
/// so there is ZERO float32 jitter anywhere on a real-Earth-scale (R = 6,371 km) planet.
class CubeSpherePlanet {
public:
    CubeSpherePlanet() = default;

    /// Builds camera-relative mesh patches for all 6 cube-sphere faces around `cameraWorldPos`.
    /// Pass `activeHiDemTile` (optional) for lock-free zero-disk-I/O high-res sampling around the camera.
    [[nodiscard]] TerrainMeshData buildMesh(
        const glm::dvec3& cameraWorldPos,
        const glm::dvec3& floatingOrigin,
        const EarthDemSource& dem,
        const CubeSphereConfig& cfg,
        CubeSphereStats* outStats = nullptr,
        const Etopo15sTile* activeHiDemTile = nullptr) const;
};

} // namespace voxel
