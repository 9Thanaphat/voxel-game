#pragma once

#include "core/Types.hpp"

#include <glm/vec3.hpp>

#include <cstddef>
#include <cstdint>
#include <functional>
#include <optional>
#include <vector>

namespace voxel {

/// Resolution of the sparse Overworld voxel carve overlay (meters per micro-voxel).
constexpr f32 kCarveVoxel = 0.25f;
constexpr f32 kCarveInvVoxel = 1.0f / kCarveVoxel;
constexpr i32 kCarveCellsPerSide = static_cast<i32>(kChunkSize * kCarveInvVoxel); // 64
constexpr std::size_t kCarveWordsPerLayer =
    static_cast<std::size_t>(kCarveCellsPerSide * kCarveCellsPerSide) / 64U; // 64 u64 = 512 B/layer
constexpr f32 kCarveMaxRadius = 2.0f;
constexpr f32 kCarveBedrockY = -24.0f;

struct CarveBounds {
    bool valid = false;
    i32 minIx = kCarveCellsPerSide;
    i32 maxIx = -1;
    i32 minVy = 0;
    i32 maxVy = -1;
    i32 minIz = kCarveCellsPerSide;
    i32 maxIz = -1;
};

struct CarveVoidSpan {
    f32 floorY = 0.0f;
    f32 ceilY = 0.0f;
};

struct CarveSphereStats {
    u32 removedVoxels = 0;
    bool brokeThroughSurface = false;
    f32 averageDepthBelowSurface = 0.0f;
};

/// Pure-CPU sparse vertical-slab bitset storing carved 0.25m micro-voxels for one 16x16m column.
/// Solid definition: cell (ix, vy, iz) is solid iff cellCenterY < heightmapHeight(x, z) && !isCarved(ix, vy, iz).
/// Zero OpenGL/SDL headers.
class CarveVolume {
public:
    explicit CarveVolume(ColumnCoord coord = {}) noexcept : coord_(coord) {}

    [[nodiscard]] ColumnCoord coord() const noexcept { return coord_; }
    [[nodiscard]] bool empty() const noexcept { return carvedCount_ == 0U; }
    [[nodiscard]] u64 carvedCount() const noexcept { return carvedCount_; }
    [[nodiscard]] const CarveBounds& bounds() const noexcept { return bounds_; }
    [[nodiscard]] i32 minVy() const noexcept { return minVy_; }
    [[nodiscard]] i32 maxVy() const noexcept { return maxVy_; }

    /// Converts world X/Z to local chunk micro-voxel index [0..63] (may return outside range).
    [[nodiscard]] i32 worldToLocalX(f32 wx) const noexcept;
    [[nodiscard]] i32 worldToLocalZ(f32 wz) const noexcept;
    [[nodiscard]] static i32 worldToVoxelY(f32 wy) noexcept;
    [[nodiscard]] f32 localCenterWorldX(i32 ix) const noexcept;
    [[nodiscard]] f32 localCenterWorldZ(i32 iz) const noexcept;
    [[nodiscard]] static f32 voxelCenterWorldY(i32 vy) noexcept;

    /// Returns true if local cell (ix, vy, iz) has been explicitly carved out.
    [[nodiscard]] bool isCarved(i32 ix, i32 vy, i32 iz) const noexcept;

    /// Marks local cell (ix, vy, iz) as carved; returns true if it changed from uncarved to carved.
    bool setCarved(i32 ix, i32 vy, i32 iz);

    /// Returns true if local cell (ix, vy, iz) is solid given the heightmap surface height at its center.
    [[nodiscard]] bool isSolid(i32 ix, i32 vy, i32 iz, f32 surfaceHeightY) const noexcept {
        if (ix < 0 || ix >= kCarveCellsPerSide || iz < 0 || iz >= kCarveCellsPerSide) {
            return false;
        }
        const f32 cy = voxelCenterWorldY(vy);
        if (cy >= surfaceHeightY) {
            return false;
        }
        return !isCarved(ix, vy, iz);
    }

    /// Scans downward from the heightmap surface `surfY` through contiguous carved cells
    /// to find the true floor of an open-sky vertical shaft/pit.
    /// Does NOT pierce through a solid ceiling into an underground tunnel below.
    [[nodiscard]] f32 sampleOpenPitFloorY(i32 ix, i32 iz, f32 surfY) const noexcept;

    /// Finds all subsurface carved air spans (floorY, ceilY) that lie strictly beneath
    /// at least one solid ceiling voxel (horizontal tunnels, caves, underground rooms).
    void findSubsurfaceVoids(
        i32 ix,
        i32 iz,
        f32 surfY,
        std::vector<CarveVoidSpan>& outSpans) const;

    /// Carves all solid micro-voxels whose center lies inside the sphere (centerWorld, radius).
    /// `sampleSurfaceY(wx, wz)` returns the Overworld heightmap elevation at world (wx, wz).
    /// Only allocates vertical layers that actually contain carved voxels.
    CarveSphereStats carveSphere(
        const glm::vec3& centerWorld,
        f32 radius,
        const std::function<f32(f32, f32)>& sampleSurfaceY,
        f32 minAllowedY = kCarveBedrockY);

    /// Binary serialization for chunk persistence / offload.
    void serialize(std::vector<u8>& outBytes) const;
    bool deserialize(const u8* data, std::size_t size);

    /// Clears all carved bits and releases heap memory.
    void clear() noexcept;

private:
    void ensureLayerRange(i32 reqMinVy, i32 reqMaxVy);
    [[nodiscard]] std::size_t layerOffsetWords(i32 vy) const noexcept {
        return static_cast<std::size_t>(vy - minVy_) * kCarveWordsPerLayer;
    }

    ColumnCoord coord_{};
    i32 minVy_ = 0;
    i32 maxVy_ = -1; // maxVy_ < minVy_ means no layers allocated yet
    u64 carvedCount_ = 0U;
    CarveBounds bounds_{};
    std::vector<u64> words_;
};

} // namespace voxel
