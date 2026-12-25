#pragma once

#include "core/Types.hpp"

#include <glm/vec3.hpp>

#include <cstddef>
#include <deque>
#include <functional>
#include <unordered_set>

namespace voxel {

struct VoxelWaterConfig {
    i32 maxUpdatesPerTick = 512; // Caps work per frame so FPS stays steady
    u8 minFlowThreshold = 2;     // Eliminates micro-sloshing so pools settle to 0 CPU
    i32 seaLevel = 8;            // World Y <= seaLevel with infiniteSea keeps ocean steady
    bool infiniteSea = true;
};

struct VoxelWaterAccess {
    std::function<bool(i32 wx, i32 wy, i32 wz)> isLoaded;
    std::function<BlockId(i32 wx, i32 wy, i32 wz)> getBlock;
    std::function<u8(i32 wx, i32 wy, i32 wz)> getWaterMass;
    std::function<void(i32 wx, i32 wy, i32 wz, u8 mass)> setWaterMass;
};

/// Pure-CPU Mass-Conserving Active-Cell Cellular Automata water simulator.
/// Zero CPU work when all water is settled (activeCount() == 0).
class VoxelWaterSim {
public:
    /// Marks a cell and its 6 orthogonal neighbors active after a block/water edit.
    void notifyChanged(i32 wx, i32 wy, i32 wz);

    /// Steps up to `cfg.maxUpdatesPerTick` active water cells.
    /// Returns the number of cells whose mass actually changed.
    i32 step(const VoxelWaterAccess& access, const VoxelWaterConfig& cfg);

    void clear() noexcept;
    [[nodiscard]] std::size_t activeCount() const noexcept { return queue_.size(); }

private:
    void enqueue(i32 wx, i32 wy, i32 wz);

    std::deque<glm::ivec3> queue_;
    std::unordered_set<u64> queuedSet_;
};

} // namespace voxel
