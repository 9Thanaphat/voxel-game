#pragma once

#include "core/Types.hpp"
#include "world/CarveVolume.hpp"
#include "world/HeightmapChunk.hpp"

#include <glm/vec2.hpp>

#include <functional>
#include <optional>
#include <unordered_map>
#include <vector>

namespace voxel {

/// One subsurface water-capable air span at integer world column (wx, wz).
struct CaveWaterCell {
    i32 wx = 0;
    i32 wz = 0;
    f32 floorY = 0.0f;
    f32 ceilY = 0.0f;
    f32 waterDepth = 0.0f;     // [0 .. ceilY - floorY]
    glm::vec2 flowVelXZ{0.0f}; // Smoothed horizontal current for rendering & wading

    [[nodiscard]] f32 surfaceY() const noexcept { return floorY + waterDepth; }
    [[nodiscard]] f32 capacity() const noexcept { return std::max(0.0f, ceilY - floorY); }
    [[nodiscard]] bool isPortalCell() const noexcept { return portalOpen; }

    bool portalOpen = false; // True when adjacent to an open-sky column or roof opening
};

/// Result of querying subsurface cave water at a 3D world position.
struct CaveWaterSample {
    bool hit = false;
    f32 floorY = 0.0f;
    f32 ceilY = 0.0f;
    f32 surfaceY = -1e9f;
    f32 depth = 0.0f;
    glm::vec2 flowVelXZ{0.0f};
};

/// Callback for two-way mass-conserving portal exchange with the surface WaterSolver.
struct SurfaceWaterPortalIO {
    /// Returns surface terrain elevation + surface water depth at integer (wx, wz), or nullopt if unloaded.
    std::function<std::optional<std::pair<f32, f32>>(i32 wx, i32 wz)> readSurface;
    /// Adds/subtracts delta waterDepth (m) at integer (wx, wz) on the surface grid.
    std::function<void(i32 wx, i32 wz, f32 deltaDepth)> addSurfaceWater;
};

/// Pure-CPU sparse 1m subsurface cave/tunnel water solver.
/// Only allocates cells inside carved chunks that actually contain subsurface overhangs.
/// Zero OpenGL/SDL headers.
class CaveWaterSystem {
public:
    /// Rebuilds the subsurface span topology for a single 16x16m column from its CarveVolume.
    /// Preserves existing waterDepth wherever floorY/ceilY still overlap!
    void rebuildColumn(
        ColumnCoord col,
        const CarveVolume& carve,
        const std::function<f32(f32 wx, f32 wz)>& sampleSurfaceY);

    /// Removes a column's cave water state when completely uncarved.
    void clearColumn(ColumnCoord col);

    /// Steps two-way portal exchange (Surface <-> Cave) + 4-neighbor pressure equalization.
    /// Returns true if any cell's water depth changed visibly (so meshes can be refreshed).
    bool step(f32 dt, const SurfaceWaterPortalIO& surfaceIO);

    /// Queries all cave water cells inside one chunk column (for meshing).
    [[nodiscard]] const std::vector<CaveWaterCell>* cellsInColumn(ColumnCoord col) const noexcept;

    /// Point query for player swimming/wading inside flooded tunnels.
    [[nodiscard]] CaveWaterSample sampleAt(f32 wx, f32 wy, f32 wz) const noexcept;

    /// Returns true if any subsurface cave water cell exists in the given column.
    [[nodiscard]] bool hasColumn(ColumnCoord col) const noexcept;

    /// Returns all currently active column coordinates.
    [[nodiscard]] const std::unordered_map<ColumnCoord, std::vector<CaveWaterCell>, ColumnCoordHash>&
    columns() const noexcept { return columns_; }

    /// Clears all cave water state.
    void clear() noexcept;

private:
    static constexpr u64 makeCellKey(i32 wx, i32 wz) noexcept {
        return makeTerrainGridKey(wx, wz);
    }

    std::unordered_map<ColumnCoord, std::vector<CaveWaterCell>, ColumnCoordHash> columns_;
    std::vector<CaveWaterCell*> scratchCells_;
    std::unordered_map<u64, std::vector<std::size_t>> scratchByCoord_;
};

} // namespace voxel
