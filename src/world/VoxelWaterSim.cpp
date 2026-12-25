#include "world/VoxelWaterSim.hpp"

#include <glm/vec2.hpp>

#include <algorithm>
#include <array>

namespace voxel {
namespace {

[[nodiscard]] constexpr u64 packPos(i32 x, i32 y, i32 z) noexcept {
    const u64 ux = static_cast<u64>(x & 0x1FFFFF);
    const u64 uy = static_cast<u64>(y & 0x1FFFFF);
    const u64 uz = static_cast<u64>(z & 0x1FFFFF);
    return ux | (uy << 21U) | (uz << 42U);
}

[[nodiscard]] inline bool canHoldWater(BlockId id) noexcept {
    const BlockId b = baseBlock(id);
    return b == BlockId::Air || b == BlockId::Water;
}

} // namespace

void VoxelWaterSim::enqueue(i32 wx, i32 wy, i32 wz) {
    const u64 key = packPos(wx, wy, wz);
    if (queuedSet_.insert(key).second) {
        queue_.push_back(glm::ivec3{wx, wy, wz});
    }
}

void VoxelWaterSim::notifyChanged(i32 wx, i32 wy, i32 wz) {
    enqueue(wx, wy, wz);
    enqueue(wx + 1, wy, wz);
    enqueue(wx - 1, wy, wz);
    enqueue(wx, wy + 1, wz);
    enqueue(wx, wy - 1, wz);
    enqueue(wx, wy, wz + 1);
    enqueue(wx, wy, wz - 1);
}

void VoxelWaterSim::clear() noexcept {
    queue_.clear();
    queuedSet_.clear();
}

i32 VoxelWaterSim::step(const VoxelWaterAccess& access, const VoxelWaterConfig& cfg) {
    if (!access.isLoaded || !access.getBlock || !access.getWaterMass || !access.setWaterMass) {
        return 0;
    }

    i32 budget = std::max(1, cfg.maxUpdatesPerTick);
    i32 changedCells = 0;

    static constexpr std::array<glm::ivec2, 4> kHoriz = {{
        {1, 0}, {-1, 0}, {0, 1}, {0, -1},
    }};

    while (!queue_.empty() && budget > 0) {
        const glm::ivec3 p = queue_.front();
        queue_.pop_front();
        queuedSet_.erase(packPos(p.x, p.y, p.z));
        --budget;

        if (!access.isLoaded(p.x, p.y, p.z)) {
            continue;
        }
        const BlockId curBlock = access.getBlock(p.x, p.y, p.z);
        if (baseBlock(curBlock) != BlockId::Water) {
            continue;
        }
        i32 mass = static_cast<i32>(access.getWaterMass(p.x, p.y, p.z));
        if (mass <= 0) {
            continue;
        }

        const bool isSeaSource = cfg.infiniteSea && p.y <= cfg.seaLevel && mass >= 255;

        // 1. Gravity first: fall straight down into air or partially filled water (real waterfalls!)
        if (access.isLoaded(p.x, p.y - 1, p.z)) {
            const BlockId belowBlock = access.getBlock(p.x, p.y - 1, p.z);
            if (canHoldWater(belowBlock)) {
                const i32 belowMass = static_cast<i32>(access.getWaterMass(p.x, p.y - 1, p.z));
                const i32 space = 255 - belowMass;
                if (space > 0) {
                    const i32 transfer = isSeaSource ? space : std::min(mass, space);
                    if (transfer > 0) {
                        access.setWaterMass(p.x, p.y - 1, p.z, static_cast<u8>(belowMass + transfer));
                        if (!isSeaSource) {
                            mass -= transfer;
                            access.setWaterMass(p.x, p.y, p.z, static_cast<u8>(mass));
                        }
                        notifyChanged(p.x, p.y, p.z);
                        notifyChanged(p.x, p.y - 1, p.z);
                        ++changedCells;
                        if (mass <= 0) {
                            continue;
                        }
                    }
                }
            }
        }

        // 2. Lateral equalization across the 4 orthogonal horizontal neighbors (mass conserving!)
        bool anyMoved = false;
        for (const glm::ivec2& d : kHoriz) {
            const i32 nx = p.x + d.x;
            const i32 nz = p.z + d.y;
            if (!access.isLoaded(nx, p.y, nz)) {
                continue;
            }
            const BlockId nbBlock = access.getBlock(nx, p.y, nz);
            if (!canHoldWater(nbBlock)) {
                continue;
            }
            const i32 nbMass = static_cast<i32>(access.getWaterMass(nx, p.y, nz));
            const i32 diff = mass - nbMass;
            if (diff <= static_cast<i32>(cfg.minFlowThreshold)) {
                continue;
            }
            i32 transfer = std::max(1, diff / 4);
            if (isSeaSource) {
                transfer = std::min(diff / 2, 255 - nbMass);
            } else {
                transfer = std::min(transfer, mass);
            }
            if (transfer > 0 && nbMass + transfer <= 255) {
                access.setWaterMass(nx, p.y, nz, static_cast<u8>(nbMass + transfer));
                if (!isSeaSource) {
                    mass -= transfer;
                }
                enqueue(nx, p.y, nz);
                enqueue(nx, p.y - 1, nz);
                enqueue(nx, p.y + 1, nz);
                anyMoved = true;
            }
        }

        if (anyMoved) {
            if (!isSeaSource) {
                access.setWaterMass(p.x, p.y, p.z, static_cast<u8>(mass));
            }
            notifyChanged(p.x, p.y, p.z);
            ++changedCells;
        }
    }

    return changedCells;
}

} // namespace voxel
