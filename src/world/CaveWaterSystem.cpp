#include "world/CaveWaterSystem.hpp"

#include <algorithm>
#include <cmath>

namespace voxel {

namespace {

constexpr f32 kPortalExchangeRate = 0.85f;   // 1/s pressure-driven Surface <-> Cave coupling
constexpr f32 kCaveEqualizeRate = 1.25f;     // 1/s 4-neighbor tunnel head equalization
constexpr f32 kCaveMinDepth = 0.008f;        // Tiny film evaporation threshold
constexpr f32 kOverlapEps = 0.05f;           // Min vertical opening overlap for horizontal flow
constexpr f32 kMaxTransferPerStep = 0.65f;   // Stability cap (meters of water per tick)

[[nodiscard]] bool spansConnect(const CaveWaterCell& a, const CaveWaterCell& b) noexcept {
    const f32 lo = std::max(a.floorY, b.floorY);
    const f32 hi = std::min(a.ceilY, b.ceilY);
    return (hi - lo) >= kOverlapEps;
}

} // namespace

void CaveWaterSystem::rebuildColumn(
    ColumnCoord col,
    const CarveVolume& carve,
    const std::function<f32(f32 wx, f32 wz)>& sampleSurfaceY) {
    if (carve.empty()) {
        columns_.erase(col);
        return;
    }

    // Preserve previous water depth per (wx, wz) span when re-carving a tunnel wider
    std::unordered_map<u64, std::vector<std::pair<f32, f32>>> prevWater;
    if (const auto it = columns_.find(col); it != columns_.end()) {
        for (const CaveWaterCell& c : it->second) {
            if (c.waterDepth > kCaveMinDepth) {
                prevWater[makeCellKey(c.wx, c.wz)].emplace_back(c.floorY, c.waterDepth);
            }
        }
    }

    std::vector<CaveWaterCell> newCells;
    std::vector<CarveVoidSpan> spans;
    const i32 baseX = col.x * kChunkSize;
    const i32 baseZ = col.z * kChunkSize;

    // Sample at 1m integer cell centers (sub-voxel index ix = lx*4 + 2, iz = lz*4 + 2)
    for (i32 lz = 0; lz < kChunkSize; ++lz) {
        for (i32 lx = 0; lx < kChunkSize; ++lx) {
            const i32 wx = baseX + lx;
            const i32 wz = baseZ + lz;
            const f32 surfY = sampleSurfaceY
                ? sampleSurfaceY(static_cast<f32>(wx) + 0.5f, static_cast<f32>(wz) + 0.5f)
                : 0.0f;

            const i32 sx = std::clamp(lx * 4 + 2, 0, kCarveCellsPerSide - 1);
            const i32 sz = std::clamp(lz * 4 + 2, 0, kCarveCellsPerSide - 1);
            carve.findSubsurfaceVoids(sx, sz, surfY, spans);
            if (spans.empty()) {
                continue;
            }

            // Any subsurface void cell may act as a portal if an adjacent 1m column is NOT a
            // subsurface void (either a cliffside opening, a carved shaft, or a chunk edge).
            // The actual vertical opening check (`surfFloor <= ceilY`) runs dynamically in `step()`.
            bool hasOpenNeighbor = false;
            constexpr std::array<std::pair<i32, i32>, 4> kDirs{{{-1, 0}, {1, 0}, {0, -1}, {0, 1}}};
            for (const auto& [dx, dz] : kDirs) {
                const i32 nlx = lx + dx;
                const i32 nlz = lz + dz;
                if (nlx < 0 || nlx >= kChunkSize || nlz < 0 || nlz >= kChunkSize) {
                    hasOpenNeighbor = true;
                    break;
                }
                const i32 nsx = std::clamp(nlx * 4 + 2, 0, kCarveCellsPerSide - 1);
                const i32 nsz = std::clamp(nlz * 4 + 2, 0, kCarveCellsPerSide - 1);
                const f32 nSurfY = sampleSurfaceY
                    ? sampleSurfaceY(static_cast<f32>(wx + dx) + 0.5f, static_cast<f32>(wz + dz) + 0.5f)
                    : surfY;
                std::vector<CarveVoidSpan> nbSpans;
                carve.findSubsurfaceVoids(nsx, nsz, nSurfY, nbSpans);
                if (nbSpans.empty()) {
                    hasOpenNeighbor = true;
                    break;
                }
            }

            const auto prevIt = prevWater.find(makeCellKey(wx, wz));
            for (const CarveVoidSpan& sp : spans) {
                if (sp.ceilY - sp.floorY < kCarveVoxel) {
                    continue;
                }
                CaveWaterCell cell{};
                cell.wx = wx;
                cell.wz = wz;
                cell.floorY = sp.floorY;
                cell.ceilY = sp.ceilY;
                cell.portalOpen = hasOpenNeighbor;
                if (prevIt != prevWater.end()) {
                    f32 kept = 0.0f;
                    for (const auto& [pf, pd] : prevIt->second) {
                        if (std::abs(pf - sp.floorY) < 1.5f) {
                            kept = std::max(kept, pd);
                        }
                    }
                    cell.waterDepth = std::min(kept, cell.capacity());
                }
                newCells.push_back(cell);
            }
        }
    }

    if (newCells.empty()) {
        columns_.erase(col);
    } else {
        columns_[col] = std::move(newCells);
    }
}

void CaveWaterSystem::clearColumn(ColumnCoord col) {
    columns_.erase(col);
}

const std::vector<CaveWaterCell>* CaveWaterSystem::cellsInColumn(ColumnCoord col) const noexcept {
    const auto it = columns_.find(col);
    return (it != columns_.end()) ? &it->second : nullptr;
}

bool CaveWaterSystem::hasColumn(ColumnCoord col) const noexcept {
    const auto it = columns_.find(col);
    return (it != columns_.end() && !it->second.empty());
}

CaveWaterSample CaveWaterSystem::sampleAt(f32 wx, f32 wy, f32 wz) const noexcept {
    CaveWaterSample out{};
    const i32 ix = static_cast<i32>(std::floor(wx));
    const i32 iz = static_cast<i32>(std::floor(wz));
    const ColumnCoord col{floorDivChunk(ix), floorDivChunk(iz)};
    const auto it = columns_.find(col);
    if (it == columns_.end()) {
        return out;
    }
    for (const CaveWaterCell& c : it->second) {
        if (c.wx == ix && c.wz == iz && c.waterDepth > kCaveMinDepth &&
            wy >= c.floorY - 0.1f && wy <= c.ceilY + 0.1f) {
            out.hit = true;
            out.floorY = c.floorY;
            out.ceilY = c.ceilY;
            out.surfaceY = c.surfaceY();
            out.depth = c.waterDepth;
            out.flowVelXZ = c.flowVelXZ;
            return out;
        }
    }
    return out;
}

bool CaveWaterSystem::step(f32 dt, const SurfaceWaterPortalIO& surfaceIO) {
    if (dt <= 0.0f || columns_.empty()) {
        return false;
    }

    scratchCells_.clear();
    scratchByCoord_.clear();
    for (auto& [col, vec] : columns_) {
        (void)col;
        for (CaveWaterCell& c : vec) {
            const std::size_t idx = scratchCells_.size();
            scratchCells_.push_back(&c);
            scratchByCoord_[makeCellKey(c.wx, c.wz)].push_back(idx);
        }
    }
    if (scratchCells_.empty()) {
        return false;
    }

    std::vector<f32> delta(scratchCells_.size(), 0.0f);
    std::vector<glm::vec2> velAccum(scratchCells_.size(), glm::vec2{0.0f});
    bool anyChanged = false;

    // 1. Two-way mass-conserving Portal Exchange (Surface <-> Cave)
    constexpr std::array<std::pair<i32, i32>, 4> kDirs{{{-1, 0}, {1, 0}, {0, -1}, {0, 1}}};
    if (surfaceIO.readSurface && surfaceIO.addSurfaceWater) {
        for (std::size_t i = 0; i < scratchCells_.size(); ++i) {
            CaveWaterCell& c = *scratchCells_[i];
            if (!c.portalOpen) {
                continue;
            }
            const f32 caveHead = c.surfaceY();
            for (const auto& [dx, dz] : kDirs) {
                const i32 nx = c.wx + dx;
                const i32 nz = c.wz + dz;
                // Skip neighbor columns that are also subsurface tunnels (they exchange in pass 2)
                if (scratchByCoord_.contains(makeCellKey(nx, nz))) {
                    continue;
                }
                const auto surfOpt = surfaceIO.readSurface(nx, nz);
                if (!surfOpt.has_value()) {
                    continue;
                }
                const f32 surfFloor = surfOpt->first;
                const f32 surfDepth = surfOpt->second;
                const f32 surfHead = surfFloor + surfDepth;

                // Only exchange if the surface column vertically connects to the cave span
                if (surfFloor > c.ceilY - kOverlapEps) {
                    continue;
                }

                if (surfDepth > kCaveMinDepth && surfHead > caveHead + 0.01f) {
                    // Surface water pours INTO the cave tunnel
                    const f32 room = std::max(0.0f, c.capacity() - (c.waterDepth + delta[i]));
                    const f32 want = (surfHead - caveHead) * kPortalExchangeRate * dt;
                    const f32 transfer = std::min({want, surfDepth * 0.45f, room, kMaxTransferPerStep});
                    if (transfer > 1e-4f) {
                        delta[i] += transfer;
                        surfaceIO.addSurfaceWater(nx, nz, -transfer);
                        velAccum[i] += glm::vec2{-static_cast<f32>(dx), -static_cast<f32>(dz)} * (transfer / dt);
                        anyChanged = true;
                    }
                } else if (c.waterDepth > kCaveMinDepth && caveHead > surfHead + 0.01f &&
                           caveHead > surfFloor + 0.005f) {
                    // Cave water emerges OUT OF the tunnel portal into the surface stream!
                    const f32 avail = std::max(0.0f, c.waterDepth + delta[i]);
                    const f32 want = (caveHead - std::max(surfHead, surfFloor)) * kPortalExchangeRate * dt;
                    const f32 transfer = std::min({want, avail * 0.45f, kMaxTransferPerStep});
                    if (transfer > 1e-4f) {
                        delta[i] -= transfer;
                        surfaceIO.addSurfaceWater(nx, nz, transfer);
                        velAccum[i] += glm::vec2{static_cast<f32>(dx), static_cast<f32>(dz)} * (transfer / dt);
                        anyChanged = true;
                    }
                }
            }
        }
    }

    // 2. 4-Neighbor horizontal head equalization inside tunnels
    for (std::size_t i = 0; i < scratchCells_.size(); ++i) {
        CaveWaterCell& a = *scratchCells_[i];
        if (a.waterDepth <= kCaveMinDepth) {
            continue;
        }
        const f32 headA = a.surfaceY();
        for (const auto& [dx, dz] : kDirs) {
            const auto nbIt = scratchByCoord_.find(makeCellKey(a.wx + dx, a.wz + dz));
            if (nbIt == scratchByCoord_.end()) {
                continue;
            }
            for (const std::size_t j : nbIt->second) {
                CaveWaterCell& b = *scratchCells_[j];
                if (!spansConnect(a, b)) {
                    continue;
                }
                const f32 headB = b.surfaceY();
                if (headA <= headB + 0.005f) {
                    continue;
                }
                const f32 availA = std::max(0.0f, a.waterDepth + delta[i]);
                const f32 roomB = std::max(0.0f, b.capacity() - (b.waterDepth + delta[j]));
                const f32 want = 0.5f * (headA - headB) * kCaveEqualizeRate * dt;
                const f32 transfer = std::min({want, availA * 0.24f, roomB, kMaxTransferPerStep});
                if (transfer > 1e-4f) {
                    delta[i] -= transfer;
                    delta[j] += transfer;
                    const glm::vec2 dir{static_cast<f32>(dx), static_cast<f32>(dz)};
                    velAccum[i] += dir * (transfer / dt);
                    velAccum[j] += dir * (transfer / dt);
                    anyChanged = true;
                }
            }
        }
    }

    // 3. Apply deltas, clamp strictly inside [0, ceilY - floorY], and EMA-smooth velocity
    for (std::size_t i = 0; i < scratchCells_.size(); ++i) {
        CaveWaterCell& c = *scratchCells_[i];
        const f32 oldDepth = c.waterDepth;
        f32 newDepth = std::clamp(oldDepth + delta[i], 0.0f, c.capacity());
        if (newDepth < kCaveMinDepth) {
            newDepth = 0.0f;
        }
        c.waterDepth = newDepth;
        if (std::abs(newDepth - oldDepth) > 0.002f) {
            anyChanged = true;
        }

        glm::vec2 rawV = velAccum[i];
        const f32 spd = std::sqrt(rawV.x * rawV.x + rawV.y * rawV.y);
        if (spd > 4.5f) {
            rawV *= (4.5f / spd);
        }
        c.flowVelXZ += (rawV - c.flowVelXZ) * 0.28f;
    }

    return anyChanged;
}

void CaveWaterSystem::clear() noexcept {
    columns_.clear();
}

} // namespace voxel
