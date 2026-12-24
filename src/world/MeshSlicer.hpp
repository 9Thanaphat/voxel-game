#pragma once

#include "core/Types.hpp"

#include <glm/vec2.hpp>
#include <glm/vec3.hpp>

#include <vector>

namespace voxel {

struct SliceVertex {
    glm::vec3 pos{0.0f};
    glm::vec3 normal{0.0f, 1.0f, 0.0f};
    glm::vec2 uv{0.0f};
    u8 materialId = 0U; // 0 = bark / outer shell, 1 = heartwood cut cap
};

struct SliceMesh {
    std::vector<SliceVertex> vertices;
    std::vector<u32> indices;

    [[nodiscard]] bool empty() const noexcept { return indices.empty(); }
};

struct SlicePlane {
    glm::vec3 origin{0.0f};
    glm::vec3 normal{0.0f, 1.0f, 0.0f}; // Normalized; points toward `above` half
};

struct SliceResult {
    SliceMesh above;      // Front side of plane (normal · (p - origin) >= 0)
    SliceMesh below;      // Back side of plane  (normal · (p - origin) < 0)
    bool didSlice = false;
    glm::vec3 capCenter{0.0f};
    u32 capVertexCount = 0U;
};

/// Builds a closed tapered prism matching `buildBranchUnitMesh()` (±0.82 * r in XZ, [0..height] in Y).
/// Pure CPU (zero OpenGL/SDL headers).
[[nodiscard]] SliceMesh makeTaperedPrismSliceMesh(
    f32 rBottom,
    f32 rTop,
    f32 height,
    i32 sides = 4,
    u8 outerMaterialId = 0U,
    u8 endCapMaterialId = 1U);

/// Shifts every vertex in `mesh` by `offset`.
void translateSliceMesh(SliceMesh& mesh, const glm::vec3& offset) noexcept;

/// Builds a closed, flat-shaded low-poly boulder mesh (subdivided icosphere with deterministic
/// rock facet displacement) suitable for 3D Voronoi fracturing.
/// Pure CPU (zero OpenGL/SDL headers).
[[nodiscard]] SliceMesh makeBoulderSliceMesh(
    f32 radius,
    u32 seed,
    u8 outerMaterialId = 0U);

struct VoronoiShard {
    SliceMesh mesh;             // Centered around shard's local centroid (0, 0, 0)
    glm::vec3 centroid{0.0f};   // Offset from source boulder origin
    f32 boundingRadius = 0.25f; // Approximate radius for physics grounding & raycast pickup
};

/// Fractures a convex closed mesh into `cellCount` watertight 3D Voronoi cells by clipping
/// against perpendicular bisector planes of deterministic 3D cell seeds.
/// Outer rock faces retain their materialId (0); newly exposed fracture planes receive `capMaterialId`.
/// Pure CPU (zero OpenGL/SDL headers).
[[nodiscard]] std::vector<VoronoiShard> voronoiFractureMesh(
    const SliceMesh& src,
    i32 cellCount,
    u32 seed,
    u8 capMaterialId = 1U);

struct WedgeNotch {
    glm::vec2 dirXZ{1.0f, 0.0f}; // Normalized outward direction toward the axe
    f32 heightY = 1.0f;          // Local Y height of the wedge vertex (hinge line)
    f32 depth = 0.2f;            // Inward depth measured from trunk outer face toward center
    f32 halfAngleSlope = 0.34f;  // Vertical wedge slope (smaller = narrower V-notch)
};

/// Real 3D CSG wedge subtraction on a closed convex mesh using chained half-space slicing.
/// Supports 1, 2, or more notches at different angles and heights simultaneously.
/// Every surviving sub-volume is a 100% closed, watertight solid with `capMaterialId` on cut faces.
/// Pure CPU (zero OpenGL/SDL headers).
[[nodiscard]] SliceMesh carveWedgeNotches(
    const SliceMesh& src,
    f32 trunkRadius,
    const std::vector<WedgeNotch>& notches,
    u8 capMaterialId = 1U);

/// Slices a closed or open triangle mesh by an arbitrary plane using exact edge clipping
/// and angularly-sorted convex centroid fan cap filling.
/// Pure CPU (zero OpenGL/SDL headers).
[[nodiscard]] SliceResult sliceMeshByPlane(
    const SliceMesh& src,
    const SlicePlane& plane,
    u8 capMaterialId = 1U);

} // namespace voxel
