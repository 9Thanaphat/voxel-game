#pragma once

#include "core/Types.hpp"
#include "world/Chunk.hpp"
#include "world/EarthDemLoader.hpp"
#include "world/HeightmapMesher.hpp"
#include "world/PlanetFrame.hpp"

#include <glm/vec3.hpp>

#include <memory>
#include <vector>

namespace voxel {

/// Double-precision local East-North-Up (ENU) tangent frame pinned to a point
/// on the real-Earth (R = 6,371 km) sphere.
/// Right-handed convention matches voxel engine Y-up:
///   +X = East, +Y = Up (planet radial normal), +Z = South (-North)
struct PlanetSurfaceFrame {
    glm::dvec3 anchorWorld{0.0, kEarthRadiusMeters, 0.0};
    glm::dvec3 east{1.0, 0.0, 0.0};
    glm::dvec3 up{0.0, 1.0, 0.0};
    glm::dvec3 south{0.0, 0.0, 1.0};
    f64 latRad = 0.0;
    f64 lonRad = 0.0;
    f64 baseElevMeters = 0.0;
    f64 planetRadius = kEarthRadiusMeters;

    /// Builds a pole-safe right-handed local frame at (latRad, lonRad).
    [[nodiscard]] static PlanetSurfaceFrame fromLatLon(
        f64 latRad,
        f64 lonRad,
        f64 baseElevMeters,
        f64 planetRadius = kEarthRadiusMeters) noexcept;

    /// Converts local ENU meters (x=East, y=Up relative to baseElev, z=South)
    /// into planet-space f64 coordinates, including exact spherical curvature drop.
    [[nodiscard]] glm::dvec3 localToPlanetWorld(const glm::dvec3& localEnu) const noexcept;

    /// Converts a local direction/normal vector into planet-space direction.
    [[nodiscard]] glm::vec3 localDirToPlanet(const glm::vec3& localDir) const noexcept;

    /// Converts a planet-space f64 position back into local ENU meters.
    [[nodiscard]] glm::dvec3 planetWorldToLocal(const glm::dvec3& worldPos) const noexcept;
};

struct PlanetSurfacePatchConfig {
    i32 seed = 1337;
    i32 halfChunksXZ = 4;        // 4 -> 8x8 columns = 128m x 128m real 1m voxel Surface Nets core
    i32 verticalChunks = 4;      // 4 -> 64m vertical span centered around local DEM elevation
    f64 skirtRadiusMeters = 1800.0; // Seamless outer ring blending core into R=6,371km sphere
    i32 skirtGridSteps = 44;     // Resolution of the seamless outer terrain skirt
    f64 planetRadius = kEarthRadiusMeters;
};

/// Real 3D Surface Nets voxel terrain bubble + seamless curved outer skirt
/// generated directly from real-Earth DEM coordinates (pure CPU, zero GL/SDL).
struct PlanetSurfacePatch {
    PlanetSurfaceFrame frame{};
    TerrainMeshData voxelMesh{}; // Positions in anchorWorld-relative planet f32 space
    TerrainMeshData skirtMesh{}; // Seamless DEM + micro-relief ring connecting core to sphere
    f32 seaLevelLocalY = 0.0f;   // 0m sea level expressed in local Y coordinates
    f32 coreHalfExtentM = 64.0f;
    f32 skirtRadiusM = 1800.0f;
    i32 chunkOriginY = 0;        // Bottom chunk Y index * kChunkSize in local meters
    i32 halfChunksXZ = 4;
    i32 verticalChunks = 4;

    // Contiguous chunk array for live voxel collision queries during Phase 3 ground landing
    std::vector<std::shared_ptr<const Chunk>> chunks;

    [[nodiscard]] BlockId sampleBlockLocal(i32 vx, i32 vy, i32 vz) const noexcept;
    [[nodiscard]] f32 sampleSolidityLocal(f32 lx, f32 ly, f32 lz) const noexcept;
    [[nodiscard]] f32 findSurfaceLocalY(f32 lx, f32 lz) const noexcept;
    [[nodiscard]] bool valid() const noexcept { return !voxelMesh.indices.empty() || !skirtMesh.indices.empty(); }
};

/// Builds a deterministic real-Earth Surface Nets voxel terrain patch + seamless outer skirt
/// at geographic (latRad, lonRad) using `EarthDemSource` + sub-km 3D procedural micro-relief & caves.
[[nodiscard]] PlanetSurfacePatch buildPlanetSurfacePatch(
    f64 latRad,
    f64 lonRad,
    const EarthDemSource& dem,
    const PlanetSurfacePatchConfig& cfg = {},
    const Etopo15sTile* activeHiDemTile = nullptr);

} // namespace voxel
