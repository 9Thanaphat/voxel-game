#include "world/World.hpp"
#include "ecs/Components.hpp"
#include "world/ChunkSurfaceNets.hpp"
#include "world/HeightmapMesher.hpp"
#include "world/VoxelLight.hpp"
#include "world/VoxelSurfaceMesher.hpp"
#include "world/WaterSolver.hpp"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <unordered_set>

namespace voxel {

namespace {

[[nodiscard]] TerrainConfig makeTerrainConfig(const WorldConfig& cfg) noexcept {
    TerrainConfig tc = cfg.terrain;
    tc.layerType = cfg.layer.type;
    tc.mineFloor = std::max(cfg.layer.floor, 1);
    tc.seed = cfg.seed + cfg.layer.instanceId * 7919;
    if (cfg.layer.type == WorldLayerType::Mine) {
        tc.minChunkY = 0;
        tc.maxChunkY = 2;
    } else {
        tc.minChunkY = cfg.minChunkY;
        tc.maxChunkY = cfg.maxChunkY;
    }
    return tc;
}

[[nodiscard]] i64 chunkDistSq(ChunkCoord a, ChunkCoord b) noexcept {
    const i64 dx = static_cast<i64>(a.x) - static_cast<i64>(b.x);
    const i64 dy = static_cast<i64>(a.y) - static_cast<i64>(b.y);
    const i64 dz = static_cast<i64>(a.z) - static_cast<i64>(b.z);
    return dx * dx + dy * dy + dz * dz;
}

} // namespace

World::World(const WorldConfig& config)
    : config_(config),
      generator_(std::make_shared<const TerrainGenerator>(makeTerrainConfig(config))),
      workers_(generator_, config.workerThreads),
      skyAirChunk_(std::make_shared<const Chunk>(ChunkCoord{}, BlockId::Air, packLight(0, 0, 0, 15))),
      deepBedrockChunk_(std::make_shared<const Chunk>(ChunkCoord{}, BlockId::Bedrock, 0U)) {
    if (config_.layer.type == WorldLayerType::Mine) {
        config_.minChunkY = 0;
        config_.maxChunkY = 2;
    }
    rebuildColumnOffsets();
}

void World::rebuildColumnOffsets() {
    columnOffsets_.clear();
    const i32 rx = config_.horizontalRadius;

    for (i32 dz = -rx; dz <= rx; ++dz) {
        for (i32 dx = -rx; dx <= rx; ++dx) {
            if (dx * dx + dz * dz <= rx * rx + rx) {
                columnOffsets_.push_back(ColumnCoord{dx, dz});
            }
        }
    }

    // Closest columns stream in first for responsive pop-in around the player
    std::sort(
        columnOffsets_.begin(),
        columnOffsets_.end(),
        [](const ColumnCoord& a, const ColumnCoord& b) noexcept {
            const i32 da = a.x * a.x + a.z * a.z;
            const i32 db = b.x * b.x + b.z * b.z;
            return da < db;
        });
}

std::shared_ptr<const ColumnMeta> World::getOrCreateColumn(ColumnCoord col) {
    const auto it = columns_.find(col);
    if (it != columns_.end()) {
        return it->second;
    }
    std::shared_ptr<const ColumnMeta> meta = generator_->generateColumn(col);
    columns_.emplace(col, meta);
    return meta;
}

BlockId World::getBlock(i32 wx, i32 wy, i32 wz) const noexcept {
    const ChunkCoord c{floorDivChunk(wx), floorDivChunk(wy), floorDivChunk(wz)};
    const auto it = slots_.find(c);
    if (it == slots_.end() || !it->second.data) {
        return BlockId::Air;
    }
    const i32 lx = wx - c.x * kChunkSize;
    const i32 ly = wy - c.y * kChunkSize;
    const i32 lz = wz - c.z * kChunkSize;
    return it->second.data->get(lx, ly, lz);
}

LightSample World::getLight(i32 wx, i32 wy, i32 wz) const noexcept {
    const ChunkCoord c{floorDivChunk(wx), floorDivChunk(wy), floorDivChunk(wz)};
    const auto it = slots_.find(c);
    if (it == slots_.end() || !it->second.data) {
        if (config_.layer.type == WorldLayerType::Mine) {
            return 0;
        }
        if (c.y > config_.maxChunkY) {
            return packLight(0, 0, 0, 15);
        }
        const auto colIt = columns_.find(ColumnCoord{c.x, c.z});
        if (colIt != columns_.end() && c.y > static_cast<i32>(colIt->second->shellMaxChunkY)) {
            return packLight(0, 0, 0, 15);
        }
        return 0;
    }
    const i32 lx = wx - c.x * kChunkSize;
    const i32 ly = wy - c.y * kChunkSize;
    const i32 lz = wz - c.z * kChunkSize;
    return it->second.data->getLight(lx, ly, lz);
}

bool World::isChunkLoaded(ChunkCoord coord) const noexcept {
    const auto it = slots_.find(coord);
    return it != slots_.end() && it->second.data != nullptr;
}

i32 World::surfaceHeightAt(i32 wx, i32 wz) {
    const ColumnCoord col{floorDivChunk(wx), floorDivChunk(wz)};
    const auto meta = getOrCreateColumn(col);
    const i32 lx = wx - col.x * kChunkSize;
    const i32 lz = wz - col.z * kChunkSize;
    return static_cast<i32>(meta->heightAt(lx, lz));
}

std::optional<f32> World::sampleSurfaceNetsY(f32 wx, f32 wz) const noexcept {
    // Per-column top surface height (block top, lowered smoothly by carve).
    const auto columnY = [this](i32 bx, i32 bz) noexcept -> std::optional<f32> {
        for (i32 cy = config_.maxChunkY; cy >= config_.minChunkY; --cy) {
            const ChunkCoord cc{floorDivChunk(bx), cy, floorDivChunk(bz)};
            const auto it = slots_.find(cc);
            if (it == slots_.end() || !it->second.data) {
                continue;
            }
            const Chunk& chunk = *it->second.data;
            const i32 lx = bx - cc.x * kChunkSize;
            const i32 lz = bz - cc.z * kChunkSize;
            for (i32 ly = kChunkSize - 1; ly >= 0; --ly) {
                const BlockId b = chunk.get(lx, ly, lz);
                if (baseBlock(b) == BlockId::Air || baseBlock(b) == BlockId::Water) {
                    continue;
                }
                const u8 carve = chunk.getCarve(lx, ly, lz);
                if (carve >= 255U) {
                    continue; // Fully carved = air.
                }
                const f32 solidity = static_cast<f32>(255U - carve) / 255.0f;
                return static_cast<f32>(cc.y * kChunkSize + ly) + solidity;
            }
        }
        return std::nullopt;
    };

    const f32 floorX = std::floor(wx);
    const f32 floorZ = std::floor(wz);
    const i32 bx = static_cast<i32>(floorX);
    const i32 bz = static_cast<i32>(floorZ);
    const auto h00 = columnY(bx, bz);
    const auto h10 = columnY(bx + 1, bz);
    const auto h01 = columnY(bx, bz + 1);
    const auto h11 = columnY(bx + 1, bz + 1);

    // Fall back to the first loaded corner at the edge of streaming terrain.
    if (!h00 || !h10 || !h01 || !h11) {
        if (h00) return h00;
        if (h10) return h10;
        if (h01) return h01;
        return h11;
    }

    // Bilinear interpolation across the 2x2 columns -> continuous glide, zero steps.
    const f32 tx = wx - floorX;
    const f32 tz = wz - floorZ;
    const f32 y0 = *h00 + (*h10 - *h00) * tx;
    const f32 y1 = *h01 + (*h11 - *h01) * tx;
    return y0 + (y1 - y0) * tz;
}

std::optional<World::CarveSupport> World::sampleSurfaceNetsSupport(
    f32 wx, f32 yFeet, f32 wz, f32 headroom) const noexcept {
    const auto floor = sampleSurfaceNetsY(wx, wz);
    if (!floor.has_value()) {
        return std::nullopt;
    }
    CarveSupport info{};
    info.floorY = *floor;

    // Overhang/ceiling: lowest solid voxel at/above the player's head.
    const i32 bx = static_cast<i32>(std::floor(wx));
    const i32 bz = static_cast<i32>(std::floor(wz));
    const i32 startWy = static_cast<i32>(std::floor(yFeet + headroom));
    const i32 worldTopY = (config_.maxChunkY + 1) * kChunkSize;
    for (i32 wy = startWy; wy < worldTopY; ++wy) {
        const ChunkCoord cc{floorDivChunk(bx), floorDivChunk(wy), floorDivChunk(bz)};
        const auto it = slots_.find(cc);
        if (it == slots_.end() || !it->second.data) {
            wy = (cc.y + 1) * kChunkSize - 1; // skip this unloaded chunk
            continue;
        }
        const Chunk& chunk = *it->second.data;
        const i32 lx = bx - cc.x * kChunkSize;
        const i32 ly = wy - cc.y * kChunkSize;
        const i32 lz = bz - cc.z * kChunkSize;
        const BlockId b = chunk.get(lx, ly, lz);
        if (baseBlock(b) == BlockId::Air || baseBlock(b) == BlockId::Water) {
            continue;
        }
        const u8 carve = chunk.getCarve(lx, ly, lz);
        if (carve >= 255U) {
            continue;
        }
        const f32 solidity = static_cast<f32>(255U - carve) / 255.0f;
        info.ceilingY = static_cast<f32>(cc.y * kChunkSize + ly) + (1.0f - solidity);
        info.hasCeiling = true;
        break;
    }
    info.insideCarvedColumn = info.hasCeiling;
    return info;
}

bool World::isWaterAt(f32 wx, f32 wy, f32 wz) const noexcept {
    const i32 bx = static_cast<i32>(std::floor(wx));
    const i32 by = static_cast<i32>(std::floor(wy));
    const i32 bz = static_cast<i32>(std::floor(wz));
    const ChunkCoord cc{floorDivChunk(bx), floorDivChunk(by), floorDivChunk(bz)};
    const auto it = slots_.find(cc);
    if (it == slots_.end() || !it->second.data) {
        return false;
    }
    const i32 lx = bx - cc.x * kChunkSize;
    const i32 ly = by - cc.y * kChunkSize;
    const i32 lz = bz - cc.z * kChunkSize;
    const Chunk& chunk = *it->second.data;
    if (baseBlock(chunk.get(lx, ly, lz)) != BlockId::Water) {
        return false;
    }
    const u8 mass = chunk.getWaterMass(lx, ly, lz);
    if (mass == 0U) {
        return false;
    }
    // Check partial surface water height matching ChunkSurfaceNets water rendering
    const f32 localY = wy - static_cast<f32>(by);
    const f32 waterTop = (mass >= 250U) ? 1.0f : std::clamp(static_cast<f32>(mass) / 255.0f * 0.85f + 0.05f, 0.08f, 0.88f);
    return localY <= waterTop;
}

bool World::hasPartialVoronoi(i32 wx, i32 wy, i32 wz) const noexcept {
    const ChunkCoord cc{floorDivChunk(wx), floorDivChunk(wy), floorDivChunk(wz)};
    const auto it = slots_.find(cc);
    if (it == slots_.end() || !it->second.data || !it->second.data->hasVoronoiStates()) {
        return false;
    }
    const i32 lx = wx - cc.x * kChunkSize;
    const i32 ly = wy - cc.y * kChunkSize;
    const i32 lz = wz - cc.z * kChunkSize;
    const BlockVoronoiState st = it->second.data->getVoronoiState(lx, ly, lz);
    return !st.intact() && !st.fullyBroken();
}

f32 World::sampleSolidity(f32 wx, f32 wy, f32 wz) const noexcept {
    // Exact mathematical dual of ChunkSurfaceNets corner density field:
    // Each integer corner (cx, cy, cz) averages the 8 surrounding voxels (cx+dx, cy+dy, cz+dz)
    // for dx, dy, dz in {-1, 0}. Trilinearly interpolating those 8 corners aligns physics 1:1
    // with the rendered Surface Nets mesh (0.000m offset instead of the old -0.5m shift!).
    const f32 fx = std::floor(wx);
    const f32 fy = std::floor(wy);
    const f32 fz = std::floor(wz);
    const i32 cx = static_cast<i32>(fx);
    const i32 cy = static_cast<i32>(fy);
    const i32 cz = static_cast<i32>(fz);
    const f32 tx = wx - fx;
    const f32 ty = wy - fy;
    const f32 tz = wz - fz;

    // Fetch the 3x3x3 voxel stencil around (cx, cy, cz) once, with tiny chunk pointer cache.
    struct StencilVoxel {
        f32 baseSolidity = 0.0f;
        i32 wx = 0;
        i32 wy = 0;
        i32 wz = 0;
        BlockVoronoiState voronoi{};
    };

    ChunkCoord lastCoord{999999, 999999, 999999};
    const Chunk* lastChunk = nullptr;
    auto readVoxel = [&](i32 x, i32 y, i32 z) noexcept -> StencilVoxel {
        StencilVoxel sv{};
        sv.wx = x;
        sv.wy = y;
        sv.wz = z;
        const ChunkCoord cc{floorDivChunk(x), floorDivChunk(y), floorDivChunk(z)};
        if (cc != lastCoord) {
            lastCoord = cc;
            const auto it = slots_.find(cc);
            lastChunk = (it != slots_.end() && it->second.data) ? it->second.data.get() : nullptr;
        }
        if (lastChunk == nullptr) {
            return sv;
        }
        const i32 lx = x - cc.x * kChunkSize;
        const i32 ly = y - cc.y * kChunkSize;
        const i32 lz = z - cc.z * kChunkSize;
        const BlockId b = lastChunk->get(lx, ly, lz);
        if (!coversBottomFace(b)) {
            return sv;
        }
        if (lastChunk->hasVoronoiStates()) {
            sv.voronoi = lastChunk->getVoronoiState(lx, ly, lz);
            if (!sv.voronoi.intact()) {
                sv.baseSolidity = sv.voronoi.fullyBroken() ? 0.0f : 1.0f;
                return sv;
            }
        }
        const u8 carve = lastChunk->getCarve(lx, ly, lz);
        sv.baseSolidity = (carve >= 255U) ? 0.0f : (static_cast<f32>(255U - carve) * (1.0f / 255.0f));
        return sv;
    };

    StencilVoxel vox[3][3][3]{};
    for (i32 dz = 0; dz < 3; ++dz) {
        for (i32 dy = 0; dy < 3; ++dy) {
            for (i32 dx = 0; dx < 3; ++dx) {
                vox[dx][dy][dz] = readVoxel(cx + dx - 1, cy + dy - 1, cz + dz - 1);
            }
        }
    }

    auto cornerSolidity = [&](i32 ox, i32 oy, i32 oz) noexcept -> f32 {
        f32 sum = 0.0f;
        for (i32 kz = 0; kz < 2; ++kz) {
            for (i32 ky = 0; ky < 2; ++ky) {
                for (i32 kx = 0; kx < 2; ++kx) {
                    const StencilVoxel& sv = vox[ox + kx][oy + ky][oz + kz];
                    if (sv.baseSolidity <= 0.0f) {
                        continue;
                    }
                    if (!sv.voronoi.intact()) {
                        // Exact same unit-cube corner coordinate used by ChunkSurfaceNets!
                        const glm::vec3 corner01{
                            static_cast<f32>(1 - kx),
                            static_cast<f32>(1 - ky),
                            static_cast<f32>(1 - kz),
                        };
                        sum += evaluateVoronoiCornerSolidity(sv.wx, sv.wy, sv.wz, corner01, sv.voronoi);
                    } else {
                        sum += sv.baseSolidity;
                    }
                }
            }
        }
        return sum * 0.125f;
    };

    const f32 s000 = cornerSolidity(0, 0, 0);
    const f32 s100 = cornerSolidity(1, 0, 0);
    const f32 s010 = cornerSolidity(0, 1, 0);
    const f32 s110 = cornerSolidity(1, 1, 0);
    const f32 s001 = cornerSolidity(0, 0, 1);
    const f32 s101 = cornerSolidity(1, 0, 1);
    const f32 s011 = cornerSolidity(0, 1, 1);
    const f32 s111 = cornerSolidity(1, 1, 1);

    const f32 s00 = s000 + (s100 - s000) * tx;
    const f32 s10 = s010 + (s110 - s010) * tx;
    const f32 s01 = s001 + (s101 - s001) * tx;
    const f32 s11 = s011 + (s111 - s011) * tx;
    const f32 s0 = s00 + (s10 - s00) * ty;
    const f32 s1 = s01 + (s11 - s01) * ty;
    return s0 + (s1 - s0) * tz;
}

bool World::setBlock(i32 wx, i32 wy, i32 wz, BlockId id) {
    const ChunkCoord c{floorDivChunk(wx), floorDivChunk(wy), floorDivChunk(wz)};
    if (c.y < config_.minChunkY || c.y > config_.maxChunkY) {
        return false;
    }

    auto it = slots_.find(c);
    if (it == slots_.end() || !it->second.data) {
        // Allow building upwards into empty sky above the adaptive surface shell on Overworld
        if (id == BlockId::Air || config_.layer.type != WorldLayerType::Overworld) {
            return false;
        }
        const auto colIt = columns_.find(ColumnCoord{c.x, c.z});
        if (colIt == columns_.end() || c.y <= static_cast<i32>(colIt->second->shellMaxChunkY)) {
            return false;
        }
        ChunkSlot& newSlot = slots_[c];
        newSlot.data = std::make_shared<const Chunk>(c, BlockId::Air, packLight(0, 0, 0, 15));
        it = slots_.find(c);
    }

    const i32 lx = wx - c.x * kChunkSize;
    const i32 ly = wy - c.y * kChunkSize;
    const i32 lz = wz - c.z * kChunkSize;

    ChunkSlot& slot = it->second;
    const BlockId oldBlock = slot.data->get(lx, ly, lz);
    if (oldBlock == id) {
        return false;
    }
    if (id == BlockId::Air && !isBreakable(oldBlock)) {
        return false;
    }

    // CoW working set so BFS lighting clones each touched chunk at most once
    std::unordered_map<ChunkCoord, std::shared_ptr<Chunk>, ChunkCoordHash> editedChunks;
    auto getMutableChunk = [&](ChunkCoord cc) -> Chunk* {
        const auto edIt = editedChunks.find(cc);
        if (edIt != editedChunks.end()) {
            return edIt->second.get();
        }
        const auto slIt = slots_.find(cc);
        if (slIt == slots_.end() || !slIt->second.data) {
            return nullptr;
        }
        std::shared_ptr<Chunk> cloned = slIt->second.data->clone();
        Chunk* raw = cloned.get();
        editedChunks.emplace(cc, std::move(cloned));
        return raw;
    };

    auto getReadableChunk = [&](ChunkCoord cc) -> const Chunk* {
        const auto edIt = editedChunks.find(cc);
        if (edIt != editedChunks.end()) {
            return edIt->second.get();
        }
        const auto slIt = slots_.find(cc);
        if (slIt == slots_.end() || !slIt->second.data) {
            return nullptr;
        }
        return slIt->second.data.get();
    };

    Chunk* editedCenter = getMutableChunk(c);
    editedCenter->set(lx, ly, lz, id);
    editedCenter->setCarve(lx, ly, lz, 0U);
    editedCenter->clearVoronoiState(lx, ly, lz);
    if (baseBlock(id) == BlockId::Water) {
        editedCenter->setWaterMass(lx, ly, lz, 255U);
    } else if (baseBlock(oldBlock) == BlockId::Water) {
        editedCenter->setWaterMass(lx, ly, lz, 0U);
    }
    waterSim_.notifyChanged(wx, wy, wz);

    // Track border chunks whose neighbor faces depend on light at chunk edges
    std::unordered_set<ChunkCoord, ChunkCoordHash> dirtyMeshes;
    dirtyMeshes.insert(c);

    auto markBorderNeighbors = [&](ChunkCoord cc, i32 x, i32 y, i32 z) {
        const i32 minDx = (x == 0) ? -1 : 0;
        const i32 maxDx = (x == kChunkSize - 1) ? 1 : 0;
        const i32 minDy = (y == 0) ? -1 : 0;
        const i32 maxDy = (y == kChunkSize - 1) ? 1 : 0;
        const i32 minDz = (z == 0) ? -1 : 0;
        const i32 maxDz = (z == kChunkSize - 1) ? 1 : 0;
        for (i32 dy = minDy; dy <= maxDy; ++dy) {
            for (i32 dz = minDz; dz <= maxDz; ++dz) {
                for (i32 dx = minDx; dx <= maxDx; ++dx) {
                    if (dx == 0 && dy == 0 && dz == 0) {
                        continue;
                    }
                    dirtyMeshes.insert(ChunkCoord{cc.x + dx, cc.y + dy, cc.z + dz});
                }
            }
        }
    };
    markBorderNeighbors(c, lx, ly, lz);

    LightWorldAccess lightAccess{};
    lightAccess.isLoaded = [&](i32 x, i32 y, i32 z) -> bool {
        return getReadableChunk(ChunkCoord{floorDivChunk(x), floorDivChunk(y), floorDivChunk(z)}) != nullptr;
    };
    lightAccess.getBlock = [&](i32 x, i32 y, i32 z) -> BlockId {
        const ChunkCoord cc{floorDivChunk(x), floorDivChunk(y), floorDivChunk(z)};
        const Chunk* ch = getReadableChunk(cc);
        return ch ? ch->get(x - cc.x * kChunkSize, y - cc.y * kChunkSize, z - cc.z * kChunkSize) : BlockId::Air;
    };
    lightAccess.getLightChannel = [&](i32 x, i32 y, i32 z, int channel) -> u8 {
        const ChunkCoord cc{floorDivChunk(x), floorDivChunk(y), floorDivChunk(z)};
        const Chunk* ch = getReadableChunk(cc);
        if (!ch) {
            return (channel == 3 && cc.y > config_.maxChunkY) ? 15U : 0U;
        }
        return ch->getLightChannel(x - cc.x * kChunkSize, y - cc.y * kChunkSize, z - cc.z * kChunkSize, channel);
    };
    lightAccess.setLightChannel = [&](i32 x, i32 y, i32 z, int channel, u8 val) {
        const ChunkCoord cc{floorDivChunk(x), floorDivChunk(y), floorDivChunk(z)};
        Chunk* ch = getMutableChunk(cc);
        if (!ch) {
            return;
        }
        const i32 clx = x - cc.x * kChunkSize;
        const i32 cly = y - cc.y * kChunkSize;
        const i32 clz = z - cc.z * kChunkSize;
        ch->setLightChannel(clx, cly, clz, channel, val);
        dirtyMeshes.insert(cc);
        markBorderNeighbors(cc, clx, cly, clz);
    };

    updateLightAtBlockEdit(lightAccess, wx, wy, wz, oldBlock, id);

    // Commit compacted CoW chunks back to slots_ on the main thread
    for (auto& [cc, chPtr] : editedChunks) {
        chPtr->compact();
        slots_.at(cc).data = std::move(chPtr);
    }

    for (const ChunkCoord& dc : dirtyMeshes) {
        const auto dIt = slots_.find(dc);
        if (dIt != slots_.end() && dIt->second.data) {
            dIt->second.meshDirty = true;
            dIt->second.urgentMesh = true;
        }
    }

    return true;
}

bool World::carveVoxel(i32 wx, i32 wy, i32 wz, ToolType tool) {
    return carveVoxelAt(
        wx, wy, wz, tool,
        glm::vec3{0.5f, 0.92f, 0.5f},
        glm::vec3{0.0f, 1.0f, 0.0f},
        nullptr);
}

bool World::carveVoxelAt(
    i32 wx,
    i32 wy,
    i32 wz,
    ToolType tool,
    const glm::vec3& localHit01,
    const glm::vec3& hitNormal,
    std::vector<glm::vec3>* outBrokenLocalShards) {
    const ChunkCoord c{floorDivChunk(wx), floorDivChunk(wy), floorDivChunk(wz)};
    const auto it = slots_.find(c);
    if (it == slots_.end() || !it->second.data) {
        return false;
    }
    const i32 lx = wx - c.x * kChunkSize;
    const i32 ly = wy - c.y * kChunkSize;
    const i32 lz = wz - c.z * kChunkSize;
    const BlockId block = it->second.data->get(lx, ly, lz);
    if (baseBlock(block) == BlockId::Air) {
        return false;
    }
    const u8 amount = toolCarveAmount(tool, block);
    if (amount == 0U) {
        return false; // This tool cannot dig this material.
    }

    std::shared_ptr<Chunk> cloned = it->second.data->clone();
    BlockVoronoiState vState = cloned->getVoronoiState(lx, ly, lz);
    const u8 shardsToBreak = static_cast<u8>(std::max(
        1,
        (static_cast<i32>(amount) * static_cast<i32>(vState.cellCount) + 127) / 255));
    fractureVoronoiAtHit(vState, wx, wy, wz, localHit01, hitNormal, shardsToBreak, outBrokenLocalShards);

    const bool removed = vState.fullyBroken();
    if (removed) {
        cloned->set(lx, ly, lz, BlockId::Air);
        cloned->setCarve(lx, ly, lz, 0U);
        cloned->clearVoronoiState(lx, ly, lz);
    } else {
        cloned->setVoronoiState(lx, ly, lz, vState);
        cloned->setCarve(lx, ly, lz, vState.carveAmount());
    }
    cloned->compact();
    it->second.data = std::move(cloned);
    it->second.meshDirty = true;
    it->second.urgentMesh = true;

    // Remesh neighboring chunks when carving on or next to a chunk border so Surface Nets stays watertight
    const auto markDirtyIfPresent = [&](i32 dcx, i32 dcy, i32 dcz) {
        const auto nit = slots_.find(ChunkCoord{c.x + dcx, c.y + dcy, c.z + dcz});
        if (nit != slots_.end() && nit->second.data) {
            nit->second.meshDirty = true;
            nit->second.urgentMesh = true;
        }
    };
    if (lx <= 1) markDirtyIfPresent(-1, 0, 0);
    if (lx >= kChunkSize - 2) markDirtyIfPresent(1, 0, 0);
    if (ly <= 1) markDirtyIfPresent(0, -1, 0);
    if (ly >= kChunkSize - 2) markDirtyIfPresent(0, 1, 0);
    if (lz <= 1) markDirtyIfPresent(0, 0, -1);
    if (lz >= kChunkSize - 2) markDirtyIfPresent(0, 0, 1);

    return removed;
}

std::optional<TopBlockSample> World::sampleTopBlock(i32 wx, i32 wz) const noexcept {
    const i32 cx = floorDivChunk(wx);
    const i32 cz = floorDivChunk(wz);
    const i32 lx = wx - cx * kChunkSize;
    const i32 lz = wz - cz * kChunkSize;

    for (i32 cy = config_.maxChunkY; cy >= config_.minChunkY; --cy) {
        const auto it = slots_.find(ChunkCoord{cx, cy, cz});
        if (it == slots_.end() || !it->second.data) {
            continue;
        }
        const Chunk& chunk = *it->second.data;
        if (chunk.isUniformAir()) {
            continue;
        }
        if (chunk.isUniform()) {
            return TopBlockSample{chunk.uniformBlock(), (cy + 1) * kChunkSize - 1};
        }
        for (i32 ly = kChunkSize - 1; ly >= 0; --ly) {
            const BlockId id = chunk.get(lx, ly, lz);
            if (id != BlockId::Air) {
                return TopBlockSample{id, cy * kChunkSize + ly};
            }
        }
    }
    return std::nullopt;
}

void World::buildTopDownMapPixels(
    i32 centerX,
    i32 centerZ,
    i32 mapSize,
    i32 blocksPerPixel,
    std::vector<u8>& outRgba,
    const std::unordered_set<u64>* exploredMineCells) const {
    const i32 step = std::max(blocksPerPixel, 1);
    const i32 half = mapSize / 2;
    const auto pixelCount = static_cast<std::size_t>(mapSize) * static_cast<std::size_t>(mapSize);

    outRgba.resize(pixelCount * 4U);

    // Fog-of-War Cave Map for 2.5D Dual Heightmap Mine
    if (isDualHeightmapMode()) {
        for (i32 py = 0; py < mapSize; ++py) {
            const i32 wz = centerZ - (py - half) * step;
            for (i32 px = 0; px < mapSize; ++px) {
                const i32 wx = centerX + (px - half) * step;
                const std::size_t outIdx =
                    (static_cast<std::size_t>(px) + static_cast<std::size_t>(py) * static_cast<std::size_t>(mapSize)) * 4U;

                // Fog-of-War: keep unexplored cave cells shrouded in deep darkness
                if (exploredMineCells != nullptr) {
                    const i32 qx = (wx >= 0) ? (wx / 2) : ((wx - 1) / 2);
                    const i32 qz = (wz >= 0) ? (wz / 2) : ((wz - 1) / 2);
                    if (!exploredMineCells->contains(makeTerrainGridKey(qx, qz))) {
                        outRgba[outIdx + 0U] = 9;
                        outRgba[outIdx + 1U] = 10;
                        outRgba[outIdx + 2U] = 13;
                        outRgba[outIdx + 3U] = 248;
                        continue;
                    }
                }

                const ColumnCoord col{floorDivChunk(wx), floorDivChunk(wz)};
                const auto it = mineDualSlots_.find(col);
                if (it == mineDualSlots_.end() || !it->second.data) {
                    // Explored previously but chunk currently unloaded: show dim memory tint
                    outRgba[outIdx + 0U] = 24;
                    outRgba[outIdx + 1U] = 22;
                    outRgba[outIdx + 2U] = 24;
                    outRgba[outIdx + 3U] = 245;
                    continue;
                }
                const i32 lx = std::clamp(wx - col.x * kChunkSize, 0, kChunkSize);
                const i32 lz = std::clamp(wz - col.z * kChunkSize, 0, kChunkSize);
                const DualHeightCell& c = it->second.data->at(lx, lz);
                const bool open = !c.isSolid();

                std::array<u8, 3> rgb{44, 34, 26};
                switch (static_cast<MineBiome>(c.biome)) {
                    case MineBiome::DirtCavern:
                        rgb = open ? std::array<u8, 3>{136, 106, 76} : std::array<u8, 3>{44, 31, 22};
                        break;
                    case MineBiome::ClayRuins:
                        rgb = open ? std::array<u8, 3>{128, 126, 134} : std::array<u8, 3>{46, 40, 44};
                        break;
                    case MineBiome::CrystalCavern:
                        rgb = open ? std::array<u8, 3>{78, 140, 148} : std::array<u8, 3>{24, 46, 54};
                        break;
                    case MineBiome::DeepBasalt:
                        rgb = open ? std::array<u8, 3>{104, 82, 80} : std::array<u8, 3>{30, 22, 24};
                        break;
                }
                if (!open && c.oreType > 0U) {
                    if (c.oreType == 1U) rgb = {228, 134, 62};       // Copper
                    else if (c.oreType == 2U) rgb = {184, 212, 232}; // Iron
                    else rgb = {104, 242, 255};                      // Gold / Crystal
                }
                outRgba[outIdx + 0U] = rgb[0];
                outRgba[outIdx + 1U] = rgb[1];
                outRgba[outIdx + 2U] = rgb[2];
                outRgba[outIdx + 3U] = 245;
            }
        }
        return;
    }

    std::vector<i16> heights(pixelCount, static_cast<i16>(-32000));
    std::vector<BlockId> blocks(pixelCount, BlockId::Air);

    // First pass: sample highest loaded block/heightmap at each pixel
    const bool heightmapMode = isHeightmapMode();
    for (i32 py = 0; py < mapSize; ++py) {
        const i32 wz = centerZ - (py - half) * step;
        for (i32 px = 0; px < mapSize; ++px) {
            const i32 wx = centerX + (px - half) * step;
            const std::size_t idx =
                static_cast<std::size_t>(px) + static_cast<std::size_t>(py) * static_cast<std::size_t>(mapSize);

            if (heightmapMode) {
                const auto hOpt = sampleHeightmapY(static_cast<f32>(wx), static_cast<f32>(wz));
                f32 h = 0.0f;
                BiomeId biome = BiomeId::Plains;
                if (hOpt.has_value()) {
                    h = *hOpt;
                } else {
                    const SurfaceSample surf = generator_->sampleSurface(static_cast<f32>(wx), static_cast<f32>(wz));
                    h = surf.baseHeight;
                    biome = surf.biome;
                }
                heights[idx] = static_cast<i16>(std::floor(h));
                const f32 waterY = waterLevelY();
                if (h < waterY) {
                    blocks[idx] = BlockId::Water;
                } else if (h < waterY + 2.0f || biome == BiomeId::Desert || biome == BiomeId::Beach) {
                    blocks[idx] = BlockId::Sand;
                } else if (h >= static_cast<f32>(snowLevel()) - 4.0f) {
                    blocks[idx] = BlockId::Snow;
                } else if (biome == BiomeId::Alpine) {
                    blocks[idx] = BlockId::Stone;
                } else {
                    blocks[idx] = BlockId::Grass;
                }
            } else {
                const auto hit = sampleTopBlock(wx, wz);
                if (hit.has_value()) {
                    blocks[idx] = hit->block;
                    heights[idx] = static_cast<i16>(hit->y);
                }
            }
        }
    }

    auto baseColor = [](BlockId id) noexcept -> std::array<u8, 3> {
        switch (baseBlock(id)) {
            case BlockId::Grass:  return {82, 168, 66};
            case BlockId::Dirt:   return {125, 89, 56};
            case BlockId::Stone:  return {128, 133, 140};
            case BlockId::Sand:   return {219, 204, 143};
            case BlockId::Water:  return {46, 122, 199};
            case BlockId::Wood:   return {112, 77, 46};
            case BlockId::Leaves:     return {51, 128, 51};
            case BlockId::Snow:       return {235, 242, 250};
            case BlockId::LampWarm:   return {255, 200, 96};
            case BlockId::LampBlue:   return {90, 210, 255};
            case BlockId::LampGreen:  return {90, 255, 122};
            case BlockId::LampPurple: return {220, 108, 255};
            case BlockId::LampRed:    return {255, 86, 82};
            case BlockId::DeepStone:  return {76, 82, 94};
            case BlockId::Gravel:     return {145, 140, 132};
            case BlockId::Ice:        return {168, 219, 245};
            case BlockId::Bedrock:    return {36, 36, 44};
            case BlockId::MineShaft:  return {242, 184, 64};
            case BlockId::OreCopper:  return {194, 112, 62};
            case BlockId::OreIron:    return {198, 184, 168};
            case BlockId::OreCoal:    return {46, 48, 54};
            case BlockId::OreTin:     return {164, 170, 178};
            case BlockId::OreSilver:  return {212, 224, 240};
            case BlockId::OreGold:    return {240, 198, 66};
            case BlockId::Clay:        return {158, 120, 97};
            case BlockId::Charcoal:    return {31, 28, 28};
            case BlockId::Farmland:    return {92, 61, 36};
            case BlockId::FarmlandWet: return {51, 33, 20};
            case BlockId::Air:        return {18, 22, 30};
        }
        return {255, 0, 255};
    };

    // Second pass: apply subtle topographic slope shading + chunk border grid hints
    for (i32 py = 0; py < mapSize; ++py) {
        const i32 wz = centerZ - (py - half) * step;
        for (i32 px = 0; px < mapSize; ++px) {
            const i32 wx = centerX + (px - half) * step;
            const std::size_t idx =
                static_cast<std::size_t>(px) + static_cast<std::size_t>(py) * static_cast<std::size_t>(mapSize);
            const std::size_t outIdx = idx * 4U;

            const BlockId id = blocks[idx];
            if (id == BlockId::Air) {
                outRgba[outIdx + 0U] = 16;
                outRgba[outIdx + 1U] = 20;
                outRgba[outIdx + 2U] = 28;
                outRgba[outIdx + 3U] = 230;
                continue;
            }

            f32 shade = 1.0f;
            if (id != BlockId::Water && py + 1 < mapSize) {
                const std::size_t northIdx = idx + static_cast<std::size_t>(mapSize);
                if (blocks[northIdx] != BlockId::Air) {
                    const i32 dy = static_cast<i32>(heights[idx]) - static_cast<i32>(heights[northIdx]);
                    if (dy > 0) {
                        shade = 1.12f;
                    } else if (dy < 0) {
                        shade = 0.84f;
                    }
                }
            }

            // Height gradient scaled for tall mountains ([-128..+239])
            const f32 heightBias = std::clamp(static_cast<f32>(heights[idx]) * 0.0020f, -0.12f, 0.24f);
            shade += heightBias;

            // Very faint chunk grid line every 16 blocks at 1x zoom
            if (step == 1 && ((wx & 15) == 0 || (wz & 15) == 0)) {
                shade *= 0.94f;
            }

            const auto rgb = baseColor(id);
            outRgba[outIdx + 0U] = static_cast<u8>(std::clamp(static_cast<f32>(rgb[0]) * shade, 0.0f, 255.0f));
            outRgba[outIdx + 1U] = static_cast<u8>(std::clamp(static_cast<f32>(rgb[1]) * shade, 0.0f, 255.0f));
            outRgba[outIdx + 2U] = static_cast<u8>(std::clamp(static_cast<f32>(rgb[2]) * shade, 0.0f, 255.0f));
            outRgba[outIdx + 3U] = 245;
        }
    }
}

ChunkNeighborhood World::buildNeighborhood(ChunkCoord coord) const {
    ChunkNeighborhood neighborhood;
    for (i32 dy = -1; dy <= 1; ++dy) {
        for (i32 dz = -1; dz <= 1; ++dz) {
            for (i32 dx = -1; dx <= 1; ++dx) {
                const ChunkCoord nbCoord{coord.x + dx, coord.y + dy, coord.z + dz};
                const auto nbIt = slots_.find(nbCoord);
                if (nbIt != slots_.end() && nbIt->second.data) {
                    neighborhood.setNeighbor(dx, dy, dz, nbIt->second.data);
                } else {
                    const auto colIt = columns_.find(ColumnCoord{nbCoord.x, nbCoord.z});
                    if (colIt != columns_.end()) {
                        if (nbCoord.y < static_cast<i32>(colIt->second->shellMinChunkY)) {
                            neighborhood.setNeighbor(dx, dy, dz, deepBedrockChunk_);
                        } else if (nbCoord.y > static_cast<i32>(colIt->second->shellMaxChunkY)) {
                            neighborhood.setNeighbor(
                                dx,
                                dy,
                                dz,
                                (config_.layer.type == WorldLayerType::Mine)
                                    ? deepBedrockChunk_
                                    : skyAirChunk_);
                        }
                    }
                }
            }
        }
    }
    return neighborhood;
}

void World::applyUploadedMesh(
    ChunkCoord coord,
    ChunkSlot& slot,
    const ChunkMeshData& mesh,
    entt::registry& registry,
    const Renderer& renderer) {
    if (mesh.empty()) {
        if (slot.entity != entt::null && registry.valid(slot.entity)) {
            registry.destroy(slot.entity);
        }
        slot.entity = entt::null;
        slot.hasMesh = false;
        return;
    }

    ChunkGpuMesh gpuMesh = renderer.uploadChunkMesh(mesh);
    if (slot.entity == entt::null || !registry.valid(slot.entity)) {
        slot.entity = registry.create();
        registry.emplace<ChunkTag>(slot.entity, coord);
        registry.emplace<ChunkGpuMesh>(slot.entity, std::move(gpuMesh));
    } else {
        registry.replace<ChunkGpuMesh>(slot.entity, std::move(gpuMesh));
    }
    slot.hasMesh = true;
}

void World::applyUploadedTerrainMesh(
    ChunkCoord coord,
    ChunkSlot& slot,
    const TerrainMeshData& mesh,
    entt::registry& registry,
    const Renderer& renderer) {
    if (mesh.empty()) {
        if (slot.entity != entt::null && registry.valid(slot.entity)) {
            registry.destroy(slot.entity);
        }
        slot.entity = entt::null;
        slot.hasMesh = false;
        return;
    }

    TerrainChunkGpuMesh gpuMesh = renderer.uploadTerrainMesh(mesh);
    if (slot.entity == entt::null || !registry.valid(slot.entity)) {
        slot.entity = registry.create();
        registry.emplace<TerrainChunk3DTag>(slot.entity, coord);
        registry.emplace<TerrainChunkGpuMesh>(slot.entity, std::move(gpuMesh));
    } else {
        registry.replace<TerrainChunkGpuMesh>(slot.entity, std::move(gpuMesh));
    }
    slot.hasMesh = true;
}

void World::propagateLightIntoNewChunk(ChunkCoord coord) {
    const auto centerIt = slots_.find(coord);
    if (centerIt == slots_.end() || !centerIt->second.data) {
        return;
    }

    // Fast-path: scan the 6 immediate neighbor border faces before allocating any
    // hash maps, queues, or sets. If no loaded neighbor carries non-zero light on the
    // shared boundary, nothing can flood into this chunk.
    bool hasBorderLight = false;
    static constexpr std::array<ChunkCoord, 6> kDirs = {{
        { 1,  0,  0}, {-1,  0,  0},
        { 0,  1,  0}, { 0, -1,  0},
        { 0,  0,  1}, { 0,  0, -1},
    }};
    for (const ChunkCoord& dir : kDirs) {
        const auto nbIt = slots_.find(ChunkCoord{coord.x + dir.x, coord.y + dir.y, coord.z + dir.z});
        if (nbIt == slots_.end() || !nbIt->second.data) {
            continue;
        }
        const Chunk& nb = *nbIt->second.data;
        if (nb.isUniform()) {
            if (nb.getLight(0, 0, 0) != 0U) {
                hasBorderLight = true;
                break;
            }
            continue;
        }
        if (dir.x != 0) {
            const i32 lx = (dir.x > 0) ? 0 : (kChunkSize - 1);
            for (i32 ly = 0; ly < kChunkSize && !hasBorderLight; ++ly) {
                for (i32 lz = 0; lz < kChunkSize; ++lz) {
                    if (nb.getLight(lx, ly, lz) != 0U) {
                        hasBorderLight = true;
                        break;
                    }
                }
            }
        } else if (dir.y != 0) {
            const i32 ly = (dir.y > 0) ? 0 : (kChunkSize - 1);
            for (i32 lz = 0; lz < kChunkSize && !hasBorderLight; ++lz) {
                for (i32 lx = 0; lx < kChunkSize; ++lx) {
                    if (nb.getLight(lx, ly, lz) != 0U) {
                        hasBorderLight = true;
                        break;
                    }
                }
            }
        } else {
            const i32 lz = (dir.z > 0) ? 0 : (kChunkSize - 1);
            for (i32 ly = 0; ly < kChunkSize && !hasBorderLight; ++ly) {
                for (i32 lx = 0; lx < kChunkSize; ++lx) {
                    if (nb.getLight(lx, ly, lz) != 0U) {
                        hasBorderLight = true;
                        break;
                    }
                }
            }
        }
        if (hasBorderLight) {
            break;
        }
    }
    if (!hasBorderLight) {
        return;
    }

    // Copy-on-write working set: in-flight worker tasks keep their immutable snapshots.
    std::unordered_map<ChunkCoord, std::shared_ptr<Chunk>, ChunkCoordHash> editedChunks;
    auto getMutableChunk = [&](ChunkCoord cc) -> Chunk* {
        const auto edIt = editedChunks.find(cc);
        if (edIt != editedChunks.end()) {
            return edIt->second.get();
        }
        const auto slIt = slots_.find(cc);
        if (slIt == slots_.end() || !slIt->second.data) {
            return nullptr;
        }
        std::shared_ptr<Chunk> cloned = slIt->second.data->clone();
        Chunk* raw = cloned.get();
        editedChunks.emplace(cc, std::move(cloned));
        return raw;
    };
    auto getReadableChunk = [&](ChunkCoord cc) -> const Chunk* {
        const auto edIt = editedChunks.find(cc);
        if (edIt != editedChunks.end()) {
            return edIt->second.get();
        }
        const auto slIt = slots_.find(cc);
        if (slIt == slots_.end() || !slIt->second.data) {
            return nullptr;
        }
        return slIt->second.data.get();
    };

    LightWorldAccess lightAccess{};
    lightAccess.isLoaded = [&](i32 x, i32 y, i32 z) -> bool {
        return getReadableChunk(ChunkCoord{floorDivChunk(x), floorDivChunk(y), floorDivChunk(z)}) != nullptr;
    };
    lightAccess.getBlock = [&](i32 x, i32 y, i32 z) -> BlockId {
        const ChunkCoord cc{floorDivChunk(x), floorDivChunk(y), floorDivChunk(z)};
        const Chunk* ch = getReadableChunk(cc);
        return ch ? ch->get(x - cc.x * kChunkSize, y - cc.y * kChunkSize, z - cc.z * kChunkSize) : BlockId::Air;
    };
    lightAccess.getLightChannel = [&](i32 x, i32 y, i32 z, int channel) -> u8 {
        const ChunkCoord cc{floorDivChunk(x), floorDivChunk(y), floorDivChunk(z)};
        const Chunk* ch = getReadableChunk(cc);
        if (!ch) {
            return (channel == 3 && cc.y > config_.maxChunkY) ? 15U : 0U;
        }
        return ch->getLightChannel(x - cc.x * kChunkSize, y - cc.y * kChunkSize, z - cc.z * kChunkSize, channel);
    };
    lightAccess.getLightSample = [&](i32 x, i32 y, i32 z) -> LightSample {
        const ChunkCoord cc{floorDivChunk(x), floorDivChunk(y), floorDivChunk(z)};
        const Chunk* ch = getReadableChunk(cc);
        if (!ch) {
            return (cc.y > config_.maxChunkY) ? packLight(0, 0, 0, 15) : 0U;
        }
        return ch->getLight(x - cc.x * kChunkSize, y - cc.y * kChunkSize, z - cc.z * kChunkSize);
    };
    lightAccess.setLightChannel = [&](i32 x, i32 y, i32 z, int channel, u8 val) {
        const ChunkCoord cc{floorDivChunk(x), floorDivChunk(y), floorDivChunk(z)};
        const Chunk* cur = getReadableChunk(cc);
        if (!cur) {
            return;
        }
        const i32 clx = x - cc.x * kChunkSize;
        const i32 cly = y - cc.y * kChunkSize;
        const i32 clz = z - cc.z * kChunkSize;
        if (cur->getLightChannel(clx, cly, clz, channel) == val) {
            return;
        }
        Chunk* ch = getMutableChunk(cc);
        if (ch) {
            ch->setLightChannel(clx, cly, clz, channel, val);
        }
    };

    propagateLightIntoLoadedChunk(lightAccess, *centerIt->second.data);

    for (auto& [cc, chPtr] : editedChunks) {
        chPtr->compact();
        const auto slIt = slots_.find(cc);
        if (slIt == slots_.end()) {
            continue;
        }
        slIt->second.data = std::move(chPtr);

        // Changed lighting can affect face/corner shading in this chunk and its neighbors.
        for (i32 dy = -1; dy <= 1; ++dy) {
            for (i32 dz = -1; dz <= 1; ++dz) {
                for (i32 dx = -1; dx <= 1; ++dx) {
                    const auto nbIt = slots_.find(ChunkCoord{cc.x + dx, cc.y + dy, cc.z + dz});
                    if (nbIt != slots_.end() && nbIt->second.data) {
                        nbIt->second.meshDirty = true;
                    }
                }
            }
        }
    }
}

void World::drainGeneratedChunks() {
    auto results = workers_.drainGenerateResults(config_.maxGenDrainPerFrame);
    for (GenerateResult& res : results) {
        const ColumnCoord colCoord{res.coord.x, res.coord.z};
        if (res.column) {
            columnsInFlight_.erase(colCoord);
        }

        const auto it = slots_.find(res.coord);
        if (it == slots_.end()) {
            continue; // Unloaded while generating
        }

        if (res.column) {
            columns_.try_emplace(colCoord, std::move(res.column));
        }

        ChunkSlot& slot = it->second;
        if (!slot.genInFlight || res.version != slot.genVersion) {
            continue; // Stale result from a previous load cycle
        }
        slot.genInFlight = false;
        slot.data = std::move(res.chunk);
        slot.meshDirty = true;

        // Uniform solid chunks are completely opaque and cannot receive or transmit light.
        if (!slot.data->isUniformSolid()) {
            // Flood existing neighbor light (e.g. nearby lamps) into this newly loaded chunk.
            propagateLightIntoNewChunk(res.coord);
        }

        // Notify up to 26 neighbors so seam faces and corner AO stay seamless.
        // Skip neighbor remeshing if this chunk is uniform Air (unloaded neighbors already sampled Air),
        // and skip uniform Solid neighbors when this chunk is also uniform Solid.
        if (!slot.data->isUniformAir()) {
            const bool centerSolid = slot.data->isUniformSolid();
            for (i32 dy = -1; dy <= 1; ++dy) {
                for (i32 dz = -1; dz <= 1; ++dz) {
                    for (i32 dx = -1; dx <= 1; ++dx) {
                        if (dx == 0 && dy == 0 && dz == 0) {
                            continue;
                        }
                        const ChunkCoord nbCoord{
                            res.coord.x + dx,
                            res.coord.y + dy,
                            res.coord.z + dz,
                        };
                        const auto nbIt = slots_.find(nbCoord);
                        if (nbIt != slots_.end() && nbIt->second.data) {
                            if (centerSolid && nbIt->second.data->isUniformSolid()) {
                                continue;
                            }
                            nbIt->second.meshDirty = true;
                        }
                    }
                }
            }
        }
    }
}

void World::drainCompletedColumns(ChunkCoord center) {
    const i32 unloadRx = config_.horizontalRadius + 1;
    auto results = workers_.drainColumnResults();
    for (ColumnResult& res : results) {
        columnsInFlight_.erase(res.coord);
        if (std::abs(res.coord.x - center.x) > unloadRx ||
            std::abs(res.coord.z - center.z) > unloadRx) {
            continue;
        }
        if (res.column) {
            columns_.try_emplace(res.coord, std::move(res.column));
        }
    }
}

void World::unloadOutOfRangeChunks(ChunkCoord center, entt::registry& registry) {
    const i32 unloadRx = config_.horizontalRadius + 1;
    bool anyRemoved = false;

    for (auto it = slots_.begin(); it != slots_.end();) {
        const ChunkCoord c = it->first;
        // Adaptive surface shell keeps vertical terrain loaded regardless of camera altitude
        const bool outOfBounds =
            std::abs(c.x - center.x) > unloadRx ||
            std::abs(c.z - center.z) > unloadRx ||
            c.y < config_.minChunkY ||
            c.y > config_.maxChunkY;

        if (outOfBounds) {
            if (it->second.entity != entt::null && registry.valid(it->second.entity)) {
                registry.destroy(it->second.entity);
            }
            it = slots_.erase(it);
            anyRemoved = true;
        } else {
            ++it;
        }
    }

    if (anyRemoved || !columnsInFlight_.empty()) {
        pruneOutOfRangeColumns(center);
    }
}

void World::pruneOutOfRangeColumns(ChunkCoord center) {
    const i32 unloadRx = config_.horizontalRadius + 1;

    for (auto it = columns_.begin(); it != columns_.end();) {
        if (std::abs(it->first.x - center.x) > unloadRx ||
            std::abs(it->first.z - center.z) > unloadRx) {
            it = columns_.erase(it);
        } else {
            ++it;
        }
    }
    for (auto it = columnsInFlight_.begin(); it != columnsInFlight_.end();) {
        if (std::abs(it->x - center.x) > unloadRx ||
            std::abs(it->z - center.z) > unloadRx) {
            it = columnsInFlight_.erase(it);
        } else {
            ++it;
        }
    }
}

void World::dispatchGenerationTasks(ChunkCoord center, const glm::vec3& cameraForward) {
    std::size_t pending = workers_.pendingTaskCount();
    if (pending >= config_.maxPendingWorkerTasks) {
        return;
    }

    const bool hasForward = (cameraForward.x * cameraForward.x + cameraForward.z * cameraForward.z) > 0.01f;
    const f32 fwdX = hasForward ? cameraForward.x : 0.0f;
    const f32 fwdZ = hasForward ? cameraForward.z : 0.0f;

    // 2D Column-First prioritization: only ~800 columns at radius 16 instead of 10,400 3D chunks!
    colCandidateScratch_.clear();
    for (const ColumnCoord& offset : columnOffsets_) {
        const ColumnCoord colCoord{center.x + offset.x, center.z + offset.z};
        const auto colIt = columns_.find(colCoord);
        if (colIt == columns_.end()) {
            if (columnsInFlight_.contains(colCoord)) {
                continue;
            }
        } else {
            // Skip columns whose entire adaptive surface shell is already queued/loaded
            const ColumnMeta& meta = *colIt->second;
            bool missingChunk = false;
            for (i32 cy = meta.shellMaxChunkY; cy >= meta.shellMinChunkY; --cy) {
                if (!slots_.contains(ChunkCoord{colCoord.x, cy, colCoord.z})) {
                    missingChunk = true;
                    break;
                }
            }
            if (!missingChunk) {
                continue;
            }
        }

        const f32 ox = static_cast<f32>(offset.x);
        const f32 oz = static_cast<f32>(offset.z);
        const f32 distSq = ox * ox + oz * oz;
        const f32 dot = ox * fwdX + oz * fwdZ;
        const f32 score = hasForward ? (distSq - dot * 4.0f) : distSq;
        colCandidateScratch_.emplace_back(score, colCoord);
    }

    if (colCandidateScratch_.empty()) {
        return;
    }

    const std::size_t maxColsToInspect = std::min<std::size_t>(
        colCandidateScratch_.size(),
        std::max<std::size_t>(config_.maxGenDispatchPerFrame * 2U, 48U));
    if (maxColsToInspect < colCandidateScratch_.size()) {
        std::partial_sort(
            colCandidateScratch_.begin(),
            colCandidateScratch_.begin() + static_cast<std::ptrdiff_t>(maxColsToInspect),
            colCandidateScratch_.end(),
            [](const auto& a, const auto& b) noexcept { return a.first < b.first; });
    } else if (hasForward) {
        std::sort(
            colCandidateScratch_.begin(),
            colCandidateScratch_.end(),
            [](const auto& a, const auto& b) noexcept { return a.first < b.first; });
    }

    u32 dispatched = 0;
    for (std::size_t i = 0; i < maxColsToInspect; ++i) {
        if (dispatched >= config_.maxGenDispatchPerFrame ||
            pending >= config_.maxPendingWorkerTasks) {
            break;
        }

        const ColumnCoord colCoord = colCandidateScratch_[i].second;
        const auto colIt = columns_.find(colCoord);
        if (colIt == columns_.end()) {
            // Step 1: Compute 2D ColumnMeta off-thread first to discover exact surface shell range
            if (!columnsInFlight_.contains(colCoord)) {
                columnsInFlight_.insert(colCoord);
                workers_.enqueueColumn(ColumnTask{colCoord});
                ++dispatched;
                ++pending;
            }
            continue;
        }

        // Step 2: Enqueue only chunks inside [shellMinChunkY .. shellMaxChunkY], top-down
        const std::shared_ptr<const ColumnMeta>& colMeta = colIt->second;
        for (i32 cy = colMeta->shellMaxChunkY; cy >= colMeta->shellMinChunkY; --cy) {
            if (dispatched >= config_.maxGenDispatchPerFrame ||
                pending >= config_.maxPendingWorkerTasks) {
                break;
            }
            const ChunkCoord coord{colCoord.x, cy, colCoord.z};
            if (slots_.contains(coord)) {
                continue;
            }

            ChunkSlot& slot = slots_[coord];
            slot.genInFlight = true;
            slot.genVersion = nextGenVersion_++;

            workers_.enqueueGenerate(GenerateTask{coord, slot.genVersion, colMeta});
            ++dispatched;
            ++pending;
        }
    }
}

void World::remeshUrgentChunks(
    ChunkCoord center,
    entt::registry& registry,
    const Renderer& renderer) {
    urgentScratch_.clear();
    for (const auto& [coord, slot] : slots_) {
        if (slot.urgentMesh && slot.data) {
            urgentScratch_.emplace_back(chunkDistSq(coord, center), coord);
        }
    }
    if (urgentScratch_.empty()) {
        return;
    }

    const u32 remeshBudget = config_.useSurfaceNets
        ? std::max(config_.maxUrgentRemeshPerFrame, 32U)
        : config_.maxUrgentRemeshPerFrame;
    const std::size_t limit = std::min<std::size_t>(
        urgentScratch_.size(),
        remeshBudget);
    if (limit < urgentScratch_.size()) {
        std::partial_sort(
            urgentScratch_.begin(),
            urgentScratch_.begin() + static_cast<std::ptrdiff_t>(limit),
            urgentScratch_.end(),
            [](const auto& a, const auto& b) noexcept { return a.first < b.first; });
    }

    for (std::size_t i = 0; i < limit; ++i) {
        const ChunkCoord coord = urgentScratch_[i].second;
        ChunkSlot& slot = slots_.at(coord);
        slot.urgentMesh = false;
        slot.meshDirty = false;
        // Increment version so any stale in-flight background mesh is discarded upon arrival
        ++slot.meshVersion;

        const ChunkNeighborhood neighborhood = buildNeighborhood(coord);
        if (config_.useSurfaceNets) {
            const auto colIt = columns_.find(ColumnCoord{coord.x, coord.z});
            const ColumnMeta* colPtr = (colIt != columns_.end()) ? colIt->second.get() : nullptr;
            const TerrainMeshData cpuMesh = buildChunkSurfaceNets(neighborhood, waterLevelY(), colPtr);
            applyUploadedTerrainMesh(coord, slot, cpuMesh, registry, renderer);
        } else {
            const ChunkMeshData cpuMesh = buildChunkMesh(neighborhood);
            applyUploadedMesh(coord, slot, cpuMesh, registry, renderer);
        }
    }
}

void World::dispatchMeshTasks(ChunkCoord center, const glm::vec3& cameraForward) {
    if (config_.useSurfaceNets) {
        // Surface Nets meshing runs synchronously on the main thread; mark every
        // dirty chunk urgent so remeshUrgentChunks() picks it up this/next frame.
        for (auto& [coord, slot] : slots_) {
            (void)coord;
            if (slot.data && slot.meshDirty && !slot.meshInFlight) {
                slot.urgentMesh = true;
            }
        }
        return;
    }

    const std::size_t pending = workers_.pendingTaskCount();
    if (pending >= config_.maxPendingWorkerTasks) {
        return;
    }
    const std::size_t availableBudget = config_.maxPendingWorkerTasks - pending;
    const bool hasForward = glm::dot(cameraForward, cameraForward) > 0.01f;

    meshCandidateScratch_.clear();

    for (const auto& [coord, slot] : slots_) {
        // Urgent chunks are remeshed synchronously on the main thread before this runs;
        // never waste a worker task on them.
        if (slot.data && slot.meshDirty && !slot.meshInFlight && !slot.urgentMesh) {
            i64 score = chunkDistSq(coord, center);
            if (hasForward) {
                const f32 dot = static_cast<f32>(coord.x - center.x) * cameraForward.x +
                                static_cast<f32>(coord.y - center.y) * cameraForward.y +
                                static_cast<f32>(coord.z - center.z) * cameraForward.z;
                score -= static_cast<i64>(dot * 3.5f);
            }
            meshCandidateScratch_.emplace_back(score, coord);
        }
    }

    if (meshCandidateScratch_.empty()) {
        return;
    }

    const std::size_t limit = std::min<std::size_t>({
        meshCandidateScratch_.size(),
        config_.maxMeshDispatchPerFrame,
        availableBudget,
    });
    if (limit < meshCandidateScratch_.size()) {
        std::partial_sort(
            meshCandidateScratch_.begin(),
            meshCandidateScratch_.begin() + static_cast<std::ptrdiff_t>(limit),
            meshCandidateScratch_.end(),
            [](const auto& a, const auto& b) noexcept { return a.first < b.first; });
    }

    for (std::size_t i = 0; i < limit; ++i) {
        const ChunkCoord coord = meshCandidateScratch_[i].second;
        ChunkSlot& slot = slots_.at(coord);

        ChunkNeighborhood neighborhood = buildNeighborhood(coord);

        slot.meshDirty = false;
        slot.meshInFlight = true;
        ++slot.meshVersion;

        workers_.enqueueMesh(MeshTask{coord, slot.meshVersion, std::move(neighborhood)});
    }
}

void World::uploadReadyMeshes(entt::registry& registry, const Renderer& renderer) {
    if (config_.useSurfaceNets) {
        return; // No background mesh tasks in Surface Nets mode.
    }

    auto results = workers_.drainMeshResults(config_.maxGpuUploadsPerFrame);

    for (MeshResult& res : results) {
        const auto it = slots_.find(res.coord);
        if (it == slots_.end()) {
            continue; // Unloaded while meshing
        }

        ChunkSlot& slot = it->second;
        slot.meshInFlight = false;

        if (res.version != slot.meshVersion) {
            continue;
        }

        applyUploadedMesh(res.coord, slot, res.mesh, registry, renderer);
    }
}

bool World::isHeightmapLoaded(f32 wx, f32 wz) const noexcept {
    const ColumnCoord col{
        floorDivChunk(static_cast<i32>(std::floor(wx))),
        floorDivChunk(static_cast<i32>(std::floor(wz))),
    };
    if (isDualHeightmapMode()) {
        const auto it = mineDualSlots_.find(col);
        return it != mineDualSlots_.end() && it->second.data != nullptr;
    }
    if (!isHeightmapMode()) {
        return false;
    }
    const auto it = heightmapSlots_.find(col);
    return it != heightmapSlots_.end() && it->second.data != nullptr;
}

std::optional<f32> World::sampleMineFloorY(f32 wx, f32 wz) const noexcept {
    if (!isDualHeightmapMode()) return std::nullopt;
    const i32 ix = static_cast<i32>(std::floor(wx));
    const i32 iz = static_cast<i32>(std::floor(wz));
    const ColumnCoord col{floorDivChunk(ix), floorDivChunk(iz)};
    const auto it = mineDualSlots_.find(col);
    if (it == mineDualSlots_.end() || !it->second.data) return std::nullopt;
    const i32 lx = std::clamp(ix - col.x * kChunkSize, 0, kChunkSize - 1);
    const i32 lz = std::clamp(iz - col.z * kChunkSize, 0, kChunkSize - 1);
    const f32 fx = std::clamp(wx - static_cast<f32>(ix), 0.0f, 1.0f);
    const f32 fz = std::clamp(wz - static_cast<f32>(iz), 0.0f, 1.0f);
    const auto& c = *it->second.data;
    const f32 a = c.at(lx, lz).floorY * (1.0f - fx) + c.at(lx + 1, lz).floorY * fx;
    const f32 b = c.at(lx, lz + 1).floorY * (1.0f - fx) + c.at(lx + 1, lz + 1).floorY * fx;
    return a * (1.0f - fz) + b * fz;
}

std::optional<f32> World::sampleMineCeilingY(f32 wx, f32 wz) const noexcept {
    if (!isDualHeightmapMode()) return std::nullopt;
    const i32 ix = static_cast<i32>(std::floor(wx));
    const i32 iz = static_cast<i32>(std::floor(wz));
    const ColumnCoord col{floorDivChunk(ix), floorDivChunk(iz)};
    const auto it = mineDualSlots_.find(col);
    if (it == mineDualSlots_.end() || !it->second.data) return std::nullopt;
    const i32 lx = std::clamp(ix - col.x * kChunkSize, 0, kChunkSize - 1);
    const i32 lz = std::clamp(iz - col.z * kChunkSize, 0, kChunkSize - 1);
    const f32 fx = std::clamp(wx - static_cast<f32>(ix), 0.0f, 1.0f);
    const f32 fz = std::clamp(wz - static_cast<f32>(iz), 0.0f, 1.0f);
    const auto& c = *it->second.data;
    const f32 a = c.at(lx, lz).ceilingY * (1.0f - fx) + c.at(lx + 1, lz).ceilingY * fx;
    const f32 b = c.at(lx, lz + 1).ceilingY * (1.0f - fx) + c.at(lx + 1, lz + 1).ceilingY * fx;
    return a * (1.0f - fz) + b * fz;
}

void World::importMineCellEdits(const std::unordered_map<u64, DualHeightCell>& edits) {
    mineCellEdits_ = edits;
    for (auto& [col, slot] : mineDualSlots_) {
        if (!slot.data) continue;
        const i32 baseX = col.x * kChunkSize;
        const i32 baseZ = col.z * kChunkSize;
        bool changed = false;
        for (i32 lz = 0; lz < kTerrainSamplesPerSide; ++lz) {
            for (i32 lx = 0; lx < kTerrainSamplesPerSide; ++lx) {
                const u64 key = makeTerrainGridKey(baseX + lx, baseZ + lz);
                if (const auto it = mineCellEdits_.find(key); it != mineCellEdits_.end()) {
                    slot.data->at(lx, lz) = it->second;
                    changed = true;
                }
            }
        }
        if (changed) {
            slot.data->recomputeBounds();
            slot.meshDirty = true;
        }
    }
}

void World::ensureMineShaftChamber(
    f32 wx, f32 wz, f32 radius,
    entt::registry* registry, const Renderer* renderer) {
    if (radius <= 0.5f) return;
    const i32 minX = static_cast<i32>(std::floor(wx - radius));
    const i32 maxX = static_cast<i32>(std::ceil(wx + radius));
    const i32 minZ = static_cast<i32>(std::floor(wz - radius));
    const i32 maxZ = static_cast<i32>(std::ceil(wz + radius));

    std::unordered_set<ColumnCoord, ColumnCoordHash> touched;
    for (i32 gz = minZ; gz <= maxZ; ++gz) {
        for (i32 gx = minX; gx <= maxX; ++gx) {
            const f32 d = std::hypot(static_cast<f32>(gx) - wx, static_cast<f32>(gz) - wz);
            if (d > radius) continue;
            const f32 t = 1.0f - std::clamp((d - radius * 0.45f) / (radius * 0.55f), 0.0f, 1.0f);
            const f32 smooth = t * t * (3.0f - 2.0f * t);
            const f32 archH = 3.2f + smooth * 2.6f;

            const u64 key = makeTerrainGridKey(gx, gz);
            DualHeightCell cell{};
            if (const auto editIt = mineCellEdits_.find(key); editIt != mineCellEdits_.end()) {
                cell = editIt->second;
            } else {
                const ColumnCoord col{floorDivChunk(gx), floorDivChunk(gz)};
                if (const auto slotIt = mineDualSlots_.find(col);
                    slotIt != mineDualSlots_.end() && slotIt->second.data) {
                    cell = slotIt->second.data->at(gx - col.x * kChunkSize, gz - col.z * kChunkSize);
                } else {
                    cell.floorY = kMineBaseFloorY;
                    cell.biome = static_cast<u8>(mineBiomeForFloor(config_.layer.floor));
                }
            }
            cell.ceilingY = std::max(cell.ceilingY, cell.floorY + archH);
            cell.wallHp = 0U;
            cell.maxWallHp = 0U;
            cell.oreType = 0U;
            mineCellEdits_[key] = cell;

            for (i32 dz = 0; dz >= -1; --dz) {
                for (i32 dx = 0; dx >= -1; --dx) {
                    const ColumnCoord col{floorDivChunk(gx + dx), floorDivChunk(gz + dz)};
                    const auto it = mineDualSlots_.find(col);
                    if (it == mineDualSlots_.end() || !it->second.data) continue;
                    const i32 lx = gx - col.x * kChunkSize;
                    const i32 lz = gz - col.z * kChunkSize;
                    if (lx < 0 || lx > kChunkSize || lz < 0 || lz > kChunkSize) continue;
                    it->second.data->at(lx, lz) = cell;
                    touched.insert(col);
                }
            }
        }
    }

    if (registry && renderer) {
        for (const ColumnCoord& col : touched) {
            auto it = mineDualSlots_.find(col);
            if (it == mineDualSlots_.end() || !it->second.data) continue;
            it->second.data->recomputeBounds();
            const TerrainMeshData mesh = buildMineDualHeightmapMesh(*it->second.data);
            TerrainChunkGpuMesh gpuMesh = renderer->uploadTerrainMesh(mesh);
            TerrainChunkTag tag{col, it->second.data->minY(), it->second.data->maxY(), {}};
            if (it->second.entity == entt::null || !registry->valid(it->second.entity)) {
                it->second.entity = registry->create();
                registry->emplace<TerrainChunkTag>(it->second.entity, tag);
                registry->emplace<TerrainChunkGpuMesh>(it->second.entity, std::move(gpuMesh));
            } else {
                registry->replace<TerrainChunkTag>(it->second.entity, tag);
                registry->replace<TerrainChunkGpuMesh>(it->second.entity, std::move(gpuMesh));
            }
            it->second.meshDirty = false;
        }
    }
}

World::MineCarveResult World::carveMineDualHeightmap(
    f32 wx, f32 wz, f32 radius, u8 damage,
    entt::registry& registry, const Renderer& renderer) {
    MineCarveResult res{};
    if (!isDualHeightmapMode() || radius <= 0.1f || damage == 0U) return res;
    const i32 minX = static_cast<i32>(std::floor(wx - radius));
    const i32 maxX = static_cast<i32>(std::ceil(wx + radius));
    const i32 minZ = static_cast<i32>(std::floor(wz - radius));
    const i32 maxZ = static_cast<i32>(std::ceil(wz + radius));

    std::unordered_set<ColumnCoord, ColumnCoordHash> touched;
    for (i32 gz = minZ; gz <= maxZ; ++gz) {
        for (i32 gx = minX; gx <= maxX; ++gx) {
            const f32 d = std::hypot(static_cast<f32>(gx) - wx, static_cast<f32>(gz) - wz);
            if (d > radius) continue;
            const f32 w = softBrushFalloff(d, radius);
            if (w <= 0.05f) continue;

            const ColumnCoord ownerCol{floorDivChunk(gx), floorDivChunk(gz)};
            const auto ownerIt = mineDualSlots_.find(ownerCol);
            if (ownerIt == mineDualSlots_.end() || !ownerIt->second.data) continue;
            const i32 olx = gx - ownerCol.x * kChunkSize;
            const i32 olz = gz - ownerCol.z * kChunkSize;
            DualHeightCell updated = ownerIt->second.data->at(olx, olz);
            if (!updated.isSolid() && updated.wallHp == 0U) {
                continue;
            }

            res.hitWall = true;
            res.biome = static_cast<MineBiome>(updated.biome);
            if (updated.maxWallHp == 0U) {
                updated.maxWallHp = mineBiomeBaseWallHp(res.biome);
                updated.wallHp = updated.maxWallHp;
            }

            if (updated.wallHp > damage) {
                updated.wallHp = static_cast<u8>(updated.wallHp - damage);
                res.remainingWallHp = std::max(res.remainingWallHp, updated.wallHp);
            } else {
                updated.wallHp = 0U;
                const f32 archHeight = 3.6f + 1.4f * w;
                updated.ceilingY = std::max(updated.ceilingY, updated.floorY + archHeight);
                res.brokeThrough = true;
                res.brokenOreType = std::max(res.brokenOreType, updated.oreType);
                updated.oreType = 0U;
            }

            mineCellEdits_[makeTerrainGridKey(gx, gz)] = updated;

            for (i32 dz = 0; dz >= -1; --dz) {
                for (i32 dx = 0; dx >= -1; --dx) {
                    const ColumnCoord col{floorDivChunk(gx + dx), floorDivChunk(gz + dz)};
                    const auto it = mineDualSlots_.find(col);
                    if (it == mineDualSlots_.end() || !it->second.data) continue;
                    const i32 lx = gx - col.x * kChunkSize;
                    const i32 lz = gz - col.z * kChunkSize;
                    if (lx < 0 || lx > kChunkSize || lz < 0 || lz > kChunkSize) continue;
                    it->second.data->at(lx, lz) = updated;
                    touched.insert(col);
                }
            }
        }
    }
    for (const ColumnCoord& col : touched) {
        auto it = mineDualSlots_.find(col);
        if (it == mineDualSlots_.end() || !it->second.data) continue;
        it->second.data->recomputeBounds();
        const TerrainMeshData mesh = buildMineDualHeightmapMesh(*it->second.data);
        TerrainChunkGpuMesh gpuMesh = renderer.uploadTerrainMesh(mesh);
        TerrainChunkTag tag{col, it->second.data->minY(), it->second.data->maxY(), {}};
        if (it->second.entity == entt::null || !registry.valid(it->second.entity)) {
            it->second.entity = registry.create();
            registry.emplace<TerrainChunkTag>(it->second.entity, tag);
            registry.emplace<TerrainChunkGpuMesh>(it->second.entity, std::move(gpuMesh));
        } else {
            registry.replace<TerrainChunkTag>(it->second.entity, tag);
            registry.replace<TerrainChunkGpuMesh>(it->second.entity, std::move(gpuMesh));
        }
        it->second.meshDirty = false;
    }
    return res;
}

void World::updateDualHeightmapMine(
    ChunkCoord center,
    entt::registry& registry,
    const Renderer& renderer) {
    const i32 rx = std::min(config_.horizontalRadius, 6);
    const i32 unloadRx = rx + 1;
    for (auto it = mineDualSlots_.begin(); it != mineDualSlots_.end();) {
        if (std::abs(it->first.x - center.x) > unloadRx ||
            std::abs(it->first.z - center.z) > unloadRx) {
            if (it->second.entity != entt::null && registry.valid(it->second.entity)) {
                registry.destroy(it->second.entity);
            }
            it = mineDualSlots_.erase(it);
        } else {
            ++it;
        }
    }
    u32 builtThisFrame = 0;
    for (i32 dz = -rx; dz <= rx && builtThisFrame < 12U; ++dz) {
        for (i32 dx = -rx; dx <= rx && builtThisFrame < 12U; ++dx) {
            const ColumnCoord col{center.x + dx, center.z + dz};
            const auto existingIt = mineDualSlots_.find(col);
            if (existingIt != mineDualSlots_.end()) {
                if (existingIt->second.meshDirty && existingIt->second.data) {
                    const TerrainMeshData mesh = buildMineDualHeightmapMesh(*existingIt->second.data);
                    TerrainChunkGpuMesh gpuMesh = renderer.uploadTerrainMesh(mesh);
                    TerrainChunkTag tag{col, existingIt->second.data->minY(), existingIt->second.data->maxY(), {}};
                    if (existingIt->second.entity == entt::null || !registry.valid(existingIt->second.entity)) {
                        existingIt->second.entity = registry.create();
                        registry.emplace<TerrainChunkTag>(existingIt->second.entity, tag);
                        registry.emplace<TerrainChunkGpuMesh>(existingIt->second.entity, std::move(gpuMesh));
                    } else {
                        registry.replace<TerrainChunkTag>(existingIt->second.entity, tag);
                        registry.replace<TerrainChunkGpuMesh>(existingIt->second.entity, std::move(gpuMesh));
                    }
                    existingIt->second.meshDirty = false;
                    ++builtThisFrame;
                }
                continue;
            }
            auto data = generateMineDualHeightmapChunk(col, config_.seed, config_.layer.floor);
            if (!mineCellEdits_.empty()) {
                const i32 baseX = col.x * kChunkSize;
                const i32 baseZ = col.z * kChunkSize;
                for (i32 lz = 0; lz < kTerrainSamplesPerSide; ++lz) {
                    for (i32 lx = 0; lx < kTerrainSamplesPerSide; ++lx) {
                        if (const auto editIt = mineCellEdits_.find(makeTerrainGridKey(baseX + lx, baseZ + lz));
                            editIt != mineCellEdits_.end()) {
                            data->at(lx, lz) = editIt->second;
                        }
                    }
                }
                data->recomputeBounds();
            }
            const TerrainMeshData mesh = buildMineDualHeightmapMesh(*data);
            MineDualSlot slot{};
            TerrainChunkGpuMesh gpuMesh = renderer.uploadTerrainMesh(mesh);
            TerrainChunkTag tag{col, data->minY(), data->maxY(), {}};
            slot.entity = registry.create();
            registry.emplace<TerrainChunkTag>(slot.entity, tag);
            registry.emplace<TerrainChunkGpuMesh>(slot.entity, std::move(gpuMesh));
            slot.data = std::move(data);
            slot.meshDirty = false;
            mineDualSlots_.emplace(col, std::move(slot));
            ++builtThisFrame;
        }
    }
}

std::optional<f32> World::sampleHeightmapY(f32 wx, f32 wz) const noexcept {
    if (!isHeightmapMode()) {
        return std::nullopt;
    }
    const i32 ix = static_cast<i32>(std::floor(wx));
    const i32 iz = static_cast<i32>(std::floor(wz));
    const ColumnCoord col{floorDivChunk(ix), floorDivChunk(iz)};
    const auto it = heightmapSlots_.find(col);
    if (it == heightmapSlots_.end() || !it->second.data) {
        return std::nullopt;
    }
    const f32 fx = wx - static_cast<f32>(col.x * kChunkSize);
    const f32 fz = wz - static_cast<f32>(col.z * kChunkSize);
    return it->second.data->sampleLocalTriangleHeight(fx, fz, config_.terrain.meshCellSize);
}

bool World::isChunkCarved(ColumnCoord /*col*/) const noexcept {
    // Option A: Overworld uses pure seamless 2.5D Heightmap (3D tunneling lives in Mine Layer).
    return false;
}

const CarveVolume* World::carveVolumeAt(ColumnCoord /*col*/) const noexcept {
    return nullptr;
}

bool World::isCarvedCell(f32 wx, f32 wy, f32 wz) const noexcept {
    const ColumnCoord col{
        floorDivChunk(static_cast<i32>(std::floor(wx))),
        floorDivChunk(static_cast<i32>(std::floor(wz))),
    };
    const CarveVolume* cv = carveVolumeAt(col);
    if (!cv) {
        return false;
    }
    return cv->isCarved(
        cv->worldToLocalX(wx),
        CarveVolume::worldToVoxelY(wy),
        cv->worldToLocalZ(wz));
}

bool World::isCarveSolidWorld(f32 wx, f32 wy, f32 wz) const noexcept {
    if (!isHeightmapMode()) {
        return false;
    }
    const auto surf = sampleHeightmapY(wx, wz);
    if (!surf.has_value()) {
        return false;
    }
    const ColumnCoord col{
        floorDivChunk(static_cast<i32>(std::floor(wx))),
        floorDivChunk(static_cast<i32>(std::floor(wz))),
    };
    const CarveVolume* cv = carveVolumeAt(col);
    if (!cv) {
        return wy < *surf;
    }
    const i32 vy = CarveVolume::worldToVoxelY(wy);
    const i32 topVy = CarveVolume::worldToVoxelY(*surf - 0.001f);
    if (vy > topVy) {
        return false;
    }
    return !cv->isCarved(cv->worldToLocalX(wx), vy, cv->worldToLocalZ(wz));
}

std::optional<World::CarveSupport> World::sampleCarveSupport(
    f32 wx, f32 yFeet, f32 wz, f32 headroom) const noexcept {
    if (!isHeightmapMode()) {
        return std::nullopt;
    }
    const auto surfOpt = sampleHeightmapY(wx, wz);
    if (!surfOpt.has_value()) {
        return std::nullopt;
    }
    const f32 surfY = *surfOpt;
    const ColumnCoord col{
        floorDivChunk(static_cast<i32>(std::floor(wx))),
        floorDivChunk(static_cast<i32>(std::floor(wz))),
    };
    const CarveVolume* cv = carveVolumeAt(col);
    if (!cv) {
        return CarveSupport{surfY, 1e9f, false, false};
    }

    const i32 ix = cv->worldToLocalX(wx);
    const i32 iz = cv->worldToLocalZ(wz);
    const i32 topVy = CarveVolume::worldToVoxelY(surfY - 0.001f);

    // Search downward from just above feet (allow step-up up to 0.55m) to find solid floor.
    const i32 startVy = std::min(topVy, CarveVolume::worldToVoxelY(yFeet + 0.55f));
    const i32 minSearchVy = std::min(startVy, cv->minVy()) - 2;
    f32 floorY = static_cast<f32>(minSearchVy) * kCarveVoxel;
    bool foundFloor = false;
    for (i32 vy = startVy; vy >= minSearchVy; --vy) {
        if (!cv->isCarved(ix, vy, iz)) {
            floorY = static_cast<f32>(vy + 1) * kCarveVoxel;
            foundFloor = true;
            break;
        }
    }
    if (!foundFloor) {
        floorY = kCarveBedrockY;
    }

    // Search upward from feet + 0.3m to find any overhanging solid rock ceiling.
    const i32 ceilStartVy = CarveVolume::worldToVoxelY(std::max(floorY, yFeet) + 0.30f);
    const i32 ceilEndVy = std::min(topVy, CarveVolume::worldToVoxelY(std::max(floorY, yFeet) + headroom + 1.5f));
    f32 ceilingY = 1e9f;
    bool hasCeiling = false;
    for (i32 vy = ceilStartVy; vy <= ceilEndVy; ++vy) {
        if (vy >= 0 || vy <= topVy) {
            if (!cv->isCarved(ix, vy, iz)) {
                ceilingY = static_cast<f32>(vy) * kCarveVoxel;
                hasCeiling = true;
                break;
            }
        }
    }
    return CarveSupport{floorY, ceilingY, hasCeiling, true};
}

std::optional<World::CarveRaycastHit> World::raycastCarveOrHeightmap(
    const glm::vec3& origin, const glm::vec3& dir, f32 maxDist) const noexcept {
    if (!isHeightmapMode()) {
        return std::nullopt;
    }
    const f32 len = glm::length(dir);
    if (len < 1e-5f || maxDist <= 0.0f) {
        return std::nullopt;
    }
    const glm::vec3 d = dir / len;
    constexpr f32 kStep = 0.125f;
    const i32 steps = static_cast<i32>(std::ceil(maxDist / kStep));
    glm::vec3 prevPos = origin;
    for (i32 i = 1; i <= steps; ++i) {
        const f32 t = std::min(maxDist, static_cast<f32>(i) * kStep);
        const glm::vec3 p = origin + d * t;
        const auto surfOpt = sampleHeightmapY(p.x, p.z);
        if (!surfOpt.has_value()) {
            prevPos = p;
            continue;
        }
        const ColumnCoord col{
            floorDivChunk(static_cast<i32>(std::floor(p.x))),
            floorDivChunk(static_cast<i32>(std::floor(p.z))),
        };
        const CarveVolume* cv = carveVolumeAt(col);
        if (cv) {
            const i32 vy = CarveVolume::worldToVoxelY(p.y);
            const i32 topVy = CarveVolume::worldToVoxelY(*surfOpt - 0.001f);
            if (vy <= topVy && !cv->isCarved(cv->worldToLocalX(p.x), vy, cv->worldToLocalZ(p.z))) {
                // Determine axis-aligned voxel hit normal from entry face
                const i32 px = cv->worldToLocalX(prevPos.x);
                const i32 py = CarveVolume::worldToVoxelY(prevPos.y);
                const i32 pz = cv->worldToLocalZ(prevPos.z);
                const i32 hx = cv->worldToLocalX(p.x);
                const i32 hz = cv->worldToLocalZ(p.z);
                glm::vec3 n{0.0f, 1.0f, 0.0f};
                if (hx != px) {
                    n = glm::vec3{(px < hx) ? -1.0f : 1.0f, 0.0f, 0.0f};
                } else if (hz != pz) {
                    n = glm::vec3{0.0f, 0.0f, (pz < hz) ? -1.0f : 1.0f};
                } else if (vy != py) {
                    n = glm::vec3{0.0f, (py < vy) ? -1.0f : 1.0f, 0.0f};
                } else {
                    n = -d;
                }
                return CarveRaycastHit{p, n, t, true};
            }
        } else if (p.y <= *surfOpt) {
            const auto hmIt = heightmapSlots_.find(col);
            glm::vec3 n{0.0f, 1.0f, 0.0f};
            if (hmIt != heightmapSlots_.end() && hmIt->second.data) {
                n = hmIt->second.data->sampleLocalNormal(
                    p.x - static_cast<f32>(col.x * kChunkSize),
                    p.z - static_cast<f32>(col.z * kChunkSize));
            }
            return CarveRaycastHit{glm::vec3{p.x, *surfOpt, p.z}, n, t, false};
        }
        prevPos = p;
    }
    return std::nullopt;
}

World::CarveResult World::applyCarveBrush(
    const glm::vec3& centerWorld,
    f32 radius,
    entt::registry& registry,
    const Renderer& renderer) {
    CarveResult result{};
    if (!isHeightmapMode()) {
        return result;
    }
    const f32 clampedR = std::clamp(radius, kCarveVoxel * 0.5f, kCarveMaxRadius);
    const i32 minCx = floorDivChunk(static_cast<i32>(std::floor(centerWorld.x - clampedR)));
    const i32 maxCx = floorDivChunk(static_cast<i32>(std::floor(centerWorld.x + clampedR)));
    const i32 minCz = floorDivChunk(static_cast<i32>(std::floor(centerWorld.z - clampedR)));
    const i32 maxCz = floorDivChunk(static_cast<i32>(std::floor(centerWorld.z + clampedR)));

    auto sampleSurf = [this](f32 wx, f32 wz) -> f32 {
        if (const auto h = sampleHeightmapY(wx, wz)) {
            return *h;
        }
            return generator_->sampleSurface(wx, wz).baseHeight;
    };

    std::unordered_set<ColumnCoord, ColumnCoordHash> dirtyCols;
    f64 weightedDepth = 0.0;

    for (i32 cz = minCz; cz <= maxCz; ++cz) {
        for (i32 cx = minCx; cx <= maxCx; ++cx) {
            const ColumnCoord col{cx, cz};
            if (!heightmapSlots_.contains(col)) {
                continue;
            }
            auto& vol = carveVolumes_[col];
            if (vol.empty()) {
                vol = CarveVolume(col);
            }
            const CarveSphereStats st = vol.carveSphere(centerWorld, clampedR, sampleSurf, kCarveBedrockY);
            if (st.removedVoxels > 0U) {
                result.removedVoxels += st.removedVoxels;
                weightedDepth += static_cast<f64>(st.averageDepthBelowSurface) * static_cast<f64>(st.removedVoxels);
                if (st.brokeThroughSurface) {
                    result.brokeThroughSurface = true;
                }
                dirtyCols.insert(col);
                // Neighbor carved chunks also need updating when tunnel crosses a chunk border
                dirtyCols.insert(ColumnCoord{cx - 1, cz});
                dirtyCols.insert(ColumnCoord{cx + 1, cz});
                dirtyCols.insert(ColumnCoord{cx, cz - 1});
                dirtyCols.insert(ColumnCoord{cx, cz + 1});
            } else if (vol.empty()) {
                carveVolumes_.erase(col);
            }
        }
    }

    if (result.removedVoxels > 0U) {
        const f32 avgDepth = static_cast<f32>(weightedDepth / static_cast<f64>(result.removedVoxels));
        result.dominantMaterial = (avgDepth < 2.2f) ? ResourceId::Dirt : ResourceId::Stone;
        if (avgDepth >= 1.5f) {
            const SurfaceSample surf = generator_->sampleSurface(centerWorld.x, centerWorld.z);
            const OreSample vein = generator_->sampleOreVein(
                centerWorld.x, centerWorld.y, centerWorld.z, surf.baseHeight + 1.0f, surf.biome);
            if (vein.ore != ResourceId::None) {
                result.dominantMaterial = vein.ore;
            }
        }

        // Rebuild subsurface cave water topology & wake dynamic water around carved area
        for (const ColumnCoord& col : dirtyCols) {
            if (const auto cvIt = carveVolumes_.find(col); cvIt != carveVolumes_.end() && !cvIt->second.empty()) {
                caveWater_.rebuildColumn(col, cvIt->second, sampleSurf);
            } else {
                caveWater_.clearColumn(col);
            }
            if (heightmapSlots_.contains(col)) {
                activeWaterCols_.insert(col);
            }
        }

        // Immediately remesh directly carved chunks (neighbors will catch up cleanly)
        for (const ColumnCoord& col : dirtyCols) {
            const auto it = heightmapSlots_.find(col);
            if (it == heightmapSlots_.end() || !it->second.data) {
                continue;
            }
            const bool directHit = (col.x >= minCx && col.x <= maxCx && col.z >= minCz && col.z <= maxCz);
            if (directHit) {
                remeshHeightmapSlot(col, it->second, registry, renderer);
                it->second.meshDirty = false;
            } else if (isChunkCarved(col)) {
                it->second.meshDirty = true;
            }
        }
    }
    return result;
}

void World::setTerrainMeshCellSize(i32 meters) noexcept {
    const i32 clamped = std::clamp(meters, 1, kChunkSize);
    if (config_.terrain.meshCellSize == clamped) {
        return;
    }
    config_.terrain.meshCellSize = clamped;
    for (auto& [coord, slot] : heightmapSlots_) {
        (void)coord;
        if (slot.data) {
            slot.meshDirty = true;
        }
    }
}

void World::remeshHeightmapSlot(
    ColumnCoord colCoord,
    HeightmapSlot& slot,
    entt::registry& registry,
    const Renderer& renderer) {
    if (!slot.data) {
        return;
    }

    auto neighborSampler = [this, colCoord](i32 lx, i32 lz) -> std::optional<f32> {
        i32 dx = 0;
        i32 dz = 0;
        i32 nlx = lx;
        i32 nlz = lz;
        if (lx < 0) {
            dx = -1;
            nlx = kChunkSize + lx;
        } else if (lx >= kChunkSize) {
            dx = 1;
            nlx = lx - kChunkSize;
        }
        if (lz < 0) {
            dz = -1;
            nlz = kChunkSize + lz;
        } else if (lz >= kChunkSize) {
            dz = 1;
            nlz = lz - kChunkSize;
        }
        const auto nbIt = heightmapSlots_.find(ColumnCoord{colCoord.x + dx, colCoord.z + dz});
        if (nbIt == heightmapSlots_.end() || !nbIt->second.data) {
            return std::nullopt;
        }
        return nbIt->second.data->at(nlx, nlz).height;
    };

    // Option A: Always mesh Overworld chunks with pure seamless 2.5D HeightmapMesher.
    const TerrainMeshData cpuMesh = buildHeightmapMesh(
        *slot.data, waterLevelY(), neighborSampler, config_.terrain.meshCellSize, true);
    TerrainChunkGpuMesh gpuMesh = renderer.uploadTerrainMesh(cpuMesh);
    TerrainChunkTag tag{colCoord, slot.data->minHeight(), slot.data->maxHeight(), {}};
    // Collect visible mountain spring heads inside this chunk (deduplicated slightly for clean visuals)
    const f32 originX = static_cast<f32>(colCoord.x * kChunkSize);
    const f32 originZ = static_cast<f32>(colCoord.z * kChunkSize);
    for (i32 lz = 0; lz < kChunkSize; ++lz) {
        for (i32 lx = 0; lx < kChunkSize; ++lx) {
            const TerrainVertexSample& sp = slot.data->at(lx, lz);
            if (!sp.isSpring || sp.springTargetY <= sp.height + 0.05f) {
                continue;
            }
            const glm::vec3 wPos{
                originX + static_cast<f32>(lx),
                sp.height + sp.waterDepth,
                originZ + static_cast<f32>(lz),
            };
            bool tooClose = false;
            for (const SpringHeadVisual& existing : tag.springHeads) {
                const f32 dx = existing.position.x - wPos.x;
                const f32 dz = existing.position.z - wPos.z;
                if (dx * dx + dz * dz < 6.0f) {
                    tooClose = true;
                    break;
                }
            }
            if (!tooClose) {
                tag.springHeads.push_back({wPos, sp.springEnabled && !sp.springStopped && sp.springFlowRate > 0.0f});
            }
        }
    }

    if (slot.entity == entt::null || !registry.valid(slot.entity)) {
        slot.entity = registry.create();
        registry.emplace<TerrainChunkTag>(slot.entity, tag);
        registry.emplace<TerrainChunkGpuMesh>(slot.entity, std::move(gpuMesh));
    } else {
        registry.replace<TerrainChunkTag>(slot.entity, tag);
        registry.replace<TerrainChunkGpuMesh>(slot.entity, std::move(gpuMesh));
    }
    slot.meshDirty = false;
}

void World::ensureRiverRegionLoaded(
    RegionCoord region,
    entt::registry& /*registry*/,
    const Renderer& /*renderer*/) {
    if (riverRegions_.contains(region)) {
        return;
    }

    if (generator_->config().preset == TerrainPreset::Superflat) {
        riverRegions_.emplace(region, RiverRegionSlot{});
        return;
    }

    // Rivers are now simulated physically by the Cities: Skylines Virtual-Pipe Shallow-Water Solver
    // (no static floating ribbon mesh) so digging next to any river makes real water pour into your trench!
    RiverRegionSlot slot{};
    slot.paths = generateRegionRivers(config_.seed, region, *generator_);
    riverRegions_.emplace(region, std::move(slot));
}

RiverInfluence World::sampleLoadedRiverInfluence(f32 wx, f32 wz) const noexcept {
    RiverInfluence best{};
    const RegionCoord centerReg{
        floorDivRegion(static_cast<i32>(std::floor(wx))),
        floorDivRegion(static_cast<i32>(std::floor(wz))),
    };
    for (i32 rz = -1; rz <= 1; ++rz) {
        for (i32 rx = -1; rx <= 1; ++rx) {
            const auto it = riverRegions_.find(RegionCoord{centerReg.x + rx, centerReg.z + rz});
            if (it == riverRegions_.end() || it->second.paths.empty()) {
                continue;
            }
            const RiverInfluence inf = sampleRiverInfluence(wx, wz, it->second.paths);
            if (inf.carveWeight > best.carveWeight) {
                best = inf;
            }
        }
    }
    return best;
}

bool World::isInRiverChannel(f32 wx, f32 wz) const noexcept {
    if (!isHeightmapMode()) {
        return false;
    }
    return sampleLoadedRiverInfluence(wx, wz).inChannel;
}

void World::notifyWaterBarrierChanged() noexcept {
    for (const auto& [coord, slot] : heightmapSlots_) {
        if (!slot.data) continue;
        bool hasWater = false;
        for (i32 z = 0; z < kTerrainSamplesPerSide && !hasWater; ++z) {
            for (i32 x = 0; x < kTerrainSamplesPerSide; ++x) {
                const TerrainVertexSample& sample = slot.data->at(x, z);
                if (sample.waterDepth > 0.015f ||
                    (sample.isOceanSource && sample.height < waterLevelY())) {
                    hasWater = true;
                    break;
                }
            }
        }
        if (hasWater) activeWaterCols_.insert(coord);
    }
}

bool World::spawnWaterSpring(f32 wx, f32 wz, std::optional<f32> sourceY) noexcept {
    if (!isHeightmapMode()) return false;
    const i32 ix = static_cast<i32>(std::floor(wx));
    const i32 iz = static_cast<i32>(std::floor(wz));
    const ColumnCoord col{floorDivChunk(ix), floorDivChunk(iz)};
    const auto it = heightmapSlots_.find(col);
    if (it == heightmapSlots_.end() || !it->second.data) return false;
    const i32 lx = ix - col.x * kChunkSize;
    const i32 lz = iz - col.z * kChunkSize;
    TerrainVertexSample& sample = it->second.data->at(lx, lz);
    sample.isSpring = true;
    sample.springEnabled = true;
    sample.springStopped = false;
    sample.springTargetY = std::max(sample.height + 0.72f, sourceY.value_or(sample.height + 0.72f));
    sample.waterDepth = std::max(sample.waterDepth, sample.springTargetY - sample.height);
    it->second.meshDirty = true;
    activeWaterCols_.insert(col);
    return true;
}

std::optional<glm::ivec2> World::findWaterSpringNear(f32 wx, f32 wz, f32 radius) const noexcept {
    if (!isHeightmapMode() || radius < 0.0f) return std::nullopt;
    const i32 minX = static_cast<i32>(std::floor(wx - radius));
    const i32 maxX = static_cast<i32>(std::ceil(wx + radius));
    const i32 minZ = static_cast<i32>(std::floor(wz - radius));
    const i32 maxZ = static_cast<i32>(std::ceil(wz + radius));
    const f32 radiusSq = radius * radius;
    f32 bestSq = radiusSq;
    std::optional<glm::ivec2> best;
    for (i32 z = minZ; z <= maxZ; ++z) {
        for (i32 x = minX; x <= maxX; ++x) {
            const ColumnCoord col{floorDivChunk(x), floorDivChunk(z)};
            const auto it = heightmapSlots_.find(col);
            if (it == heightmapSlots_.end() || !it->second.data) continue;
            const TerrainVertexSample& sample = it->second.data->at(x - col.x * kChunkSize, z - col.z * kChunkSize);
            if (!sample.isSpring) continue;
            const f32 dx = static_cast<f32>(x) - wx;
            const f32 dz = static_cast<f32>(z) - wz;
            const f32 distSq = dx * dx + dz * dz;
            if (distSq <= bestSq) {
                bestSq = distSq;
                best = glm::ivec2{x, z};
            }
        }
    }
    return best;
}

std::optional<WaterSpringSettings> World::waterSpringSettings(i32 wx, i32 wz) const noexcept {
    const ColumnCoord col{floorDivChunk(wx), floorDivChunk(wz)};
    const auto it = heightmapSlots_.find(col);
    if (it == heightmapSlots_.end() || !it->second.data) return std::nullopt;
    const TerrainVertexSample& sample = it->second.data->at(wx - col.x * kChunkSize, wz - col.z * kChunkSize);
    if (!sample.isSpring) return std::nullopt;
    return WaterSpringSettings{sample.springEnabled, sample.springStopWhenFull, sample.springFlowRate};
}

bool World::setWaterSpringSettings(i32 wx, i32 wz, const WaterSpringSettings& settings) noexcept {
    const ColumnCoord col{floorDivChunk(wx), floorDivChunk(wz)};
    const auto it = heightmapSlots_.find(col);
    if (it == heightmapSlots_.end() || !it->second.data) return false;
    TerrainVertexSample& sample = it->second.data->at(wx - col.x * kChunkSize, wz - col.z * kChunkSize);
    if (!sample.isSpring) return false;
    sample.springEnabled = settings.enabled;
    sample.springStopWhenFull = settings.stopWhenFull;
    sample.springFlowRate = std::clamp(settings.flowRate, 0.0f, 2.0f);
    sample.springStopped = false;
    activeWaterCols_.insert(col);
    it->second.meshDirty = true;
    return true;
}

WaterFlowSample World::sampleWaterFlow(f32 wx, f32 wz) const noexcept {
    WaterFlowSample out{};
    if (!isHeightmapMode()) {
        return out;
    }

    const i32 ix = static_cast<i32>(std::floor(wx));
    const i32 iz = static_cast<i32>(std::floor(wz));
    const f32 fx = wx - static_cast<f32>(ix);
    const f32 fz = wz - static_cast<f32>(iz);
    const f32 seaY = waterLevelY();

    auto fetchVertex = [&](i32 gx, i32 gz) noexcept -> const TerrainVertexSample* {
        const ColumnCoord col{floorDivChunk(gx), floorDivChunk(gz)};
        const auto it = heightmapSlots_.find(col);
        if (it == heightmapSlots_.end() || !it->second.data) {
            return nullptr;
        }
        const i32 lx = gx - col.x * kChunkSize;
        const i32 lz = gz - col.z * kChunkSize;
        return &it->second.data->at(lx, lz);
    };

    const TerrainVertexSample* s00 = fetchVertex(ix, iz);
    const TerrainVertexSample* s10 = fetchVertex(ix + 1, iz);
    const TerrainVertexSample* s01 = fetchVertex(ix, iz + 1);
    const TerrainVertexSample* s11 = fetchVertex(ix + 1, iz + 1);
    if (!s00 || !s10 || !s01 || !s11) {
        return out;
    }

    auto bilerpF = [&](f32 v00, f32 v10, f32 v01, f32 v11) noexcept -> f32 {
        const f32 x0 = v00 + (v10 - v00) * fx;
        const f32 x1 = v01 + (v11 - v01) * fx;
        return x0 + (x1 - x0) * fz;
    };
    auto effectiveDepth = [seaY](const TerrainVertexSample& s) noexcept -> f32 {
        const f32 seaD = s.isOceanSource ? std::max(0.0f, seaY - s.height) : 0.0f;
        return std::max(s.waterDepth, seaD);
    };

    out.loaded = true;
    out.terrainY = bilerpF(s00->height, s10->height, s01->height, s11->height);
    out.waterDepth = bilerpF(
        effectiveDepth(*s00), effectiveDepth(*s10), effectiveDepth(*s01), effectiveDepth(*s11));
    out.surfaceY = (out.waterDepth > 0.01f) ? (out.terrainY + out.waterDepth) : -1e9f;
    out.moisture = bilerpF(s00->moisture, s10->moisture, s01->moisture, s11->moisture);
    out.dischargeXZ = glm::vec2{
        bilerpF(s00->flowDischarge.x, s10->flowDischarge.x, s01->flowDischarge.x, s11->flowDischarge.x),
        bilerpF(s00->flowDischarge.y, s10->flowDischarge.y, s01->flowDischarge.y, s11->flowDischarge.y),
    };
    out.velocityXZ = glm::vec2{
        bilerpF(s00->flowVel.x, s10->flowVel.x, s01->flowVel.x, s11->flowVel.x),
        bilerpF(s00->flowVel.y, s10->flowVel.y, s01->flowVel.y, s11->flowVel.y),
    };
    return out;
}

WaterFlowSample World::sampleWaterFlowAt(f32 wx, f32 wy, f32 wz) const noexcept {
    // 1. Check subsurface cave/tunnel water at the player's actual vertical elevation first
    const CaveWaterSample cw = caveWater_.sampleAt(wx, wy, wz);
    if (cw.hit) {
        WaterFlowSample out{};
        out.loaded = true;
        out.terrainY = cw.floorY;
        out.waterDepth = cw.depth;
        out.surfaceY = cw.surfaceY;
        out.moisture = 1.0f;
        out.velocityXZ = cw.flowVelXZ;
        return out;
    }

    // 2. Otherwise fall back to surface water (using open-pit effective bed if inside a carved shaft)
    WaterFlowSample surf = sampleWaterFlow(wx, wz);
    if (!surf.loaded) {
        return surf;
    }
    const i32 ix = static_cast<i32>(std::floor(wx));
    const i32 iz = static_cast<i32>(std::floor(wz));
    const ColumnCoord col{floorDivChunk(ix), floorDivChunk(iz)};
    if (const CarveVolume* cv = carveVolumeAt(col); cv != nullptr) {
        const f32 pitFloor = cv->sampleOpenPitFloorY(cv->worldToLocalX(wx), cv->worldToLocalZ(wz), surf.terrainY);
        if (pitFloor < surf.terrainY - 0.05f) {
            surf.terrainY = pitFloor;
            surf.surfaceY = (surf.waterDepth > 0.01f) ? (pitFloor + surf.waterDepth) : -1e9f;
        }
    }
    // Never return surface water if the player is safely inside a dry cave far below the surface
    if (wy < surf.terrainY - 1.25f) {
        surf.waterDepth = 0.0f;
        surf.surfaceY = -1e9f;
        surf.velocityXZ = glm::vec2{0.0f};
    }
    return surf;
}

bool World::isColumnInActiveWaterWindow(ColumnCoord col) const noexcept {
    if (lastWaterMaxCx_ < lastWaterMinCx_ || lastWaterMaxCz_ < lastWaterMinCz_) {
        return false;
    }
    return col.x >= lastWaterMinCx_ && col.x <= lastWaterMaxCx_ &&
           col.z >= lastWaterMinCz_ && col.z <= lastWaterMaxCz_;
}

void World::stepDynamicWater(
    f32 dt,
    entt::registry& registry,
    const Renderer& renderer,
    const std::unordered_map<BuildCellKey, BuildPieceData, BuildCellKeyHash>& buildPieces,
    const WeatherState* weather,
    const glm::vec3* focusWorldPos) {
    if (!isHeightmapMode()) {
        return;
    }

    const f32 rainRateMps = (weather != nullptr) ? weather->currentRainRateMps() : 0.0f;
    const bool raining = (rainRateMps > 1e-4f);
    if (raining && focusWorldPos != nullptr) {
        // Wake a compact 5x5 chunk patch around the player for responsive rain runoff
        const ColumnCoord fc{
            floorDivChunk(static_cast<i32>(std::floor(focusWorldPos->x))),
            floorDivChunk(static_cast<i32>(std::floor(focusWorldPos->z))),
        };
        for (i32 dz = -2; dz <= 2; ++dz) {
            for (i32 dx = -2; dx <= 2; ++dx) {
                const ColumnCoord c{fc.x + dx, fc.z + dz};
                if (heightmapSlots_.contains(c)) {
                    activeWaterCols_.insert(c);
                }
            }
        }
    }

    if (activeWaterCols_.empty()) {
        lastWaterMinCx_ = 0;
        lastWaterMaxCx_ = -1;
        return;
    }

    waterSimAccum_ += dt;
    constexpr f32 kFixedStep = 0.05f; // 20 Hz stable Cities: Skylines pipe solver tick
    if (waterSimAccum_ < kFixedStep) {
        return;
    }
    // Cap catch-up to at most 2 substeps per frame so framerate stays silky smooth
    const i32 steps = std::min(2, static_cast<i32>(waterSimAccum_ / kFixedStep));
    waterSimAccum_ -= static_cast<f32>(steps) * kFixedStep;

    // Build a single tight bounding box covering all currently active water chunks (+1 chunk margin)
    i32 minCx = activeWaterCols_.begin()->x;
    i32 maxCx = minCx;
    i32 minCz = activeWaterCols_.begin()->z;
    i32 maxCz = minCz;
    for (const ColumnCoord& c : activeWaterCols_) {
        minCx = std::min(minCx, c.x);
        maxCx = std::max(maxCx, c.x);
        minCz = std::min(minCz, c.z);
        maxCz = std::max(maxCz, c.z);
    }

    // Safety cap: keep live solve window compact around player edits/springs (max 9x9 chunks)
    const i32 spanX = maxCx - minCx + 1;
    const i32 spanZ = maxCz - minCz + 1;
    if (spanX > 9 || spanZ > 9) {
        const ColumnCoord anchor = (focusWorldPos != nullptr)
            ? ColumnCoord{
                  floorDivChunk(static_cast<i32>(std::floor(focusWorldPos->x))),
                  floorDivChunk(static_cast<i32>(std::floor(focusWorldPos->z))),
              }
            : *activeWaterCols_.begin();
        minCx = anchor.x - 4;
        maxCx = anchor.x + 4;
        minCz = anchor.z - 4;
        maxCz = anchor.z + 4;
    }

    lastWaterMinCx_ = minCx;
    lastWaterMaxCx_ = maxCx;
    lastWaterMinCz_ = minCz;
    lastWaterMaxCz_ = maxCz;

    const i32 baseX = minCx * kChunkSize;
    const i32 baseZ = minCz * kChunkSize;
    const i32 gridW = (maxCx - minCx + 1) * kChunkSize + 1;
    const i32 gridH = (maxCz - minCz + 1) * kChunkSize + 1;

    std::vector<TerrainVertexSample> grid(static_cast<std::size_t>(gridW * gridH));
    std::vector<bool> loaded(static_cast<std::size_t>(gridW * gridH), false);
    PipeBarrierGrid barriers{};
    barriers.xEdges.assign(static_cast<std::size_t>((gridW - 1) * gridH),
        -std::numeric_limits<f32>::infinity());
    barriers.zEdges.assign(static_cast<std::size_t>(gridW * (gridH - 1)),
        -std::numeric_limits<f32>::infinity());

    // Helper: computes actual lowest open sluice crest for a wall slice around local X position `along`
    // so chiseling a hole/gate through a dam wall lets water burst through to power waterwheels!
    auto wallSliceCrestY = [](const BuildPieceData& piece, f32 along) noexcept -> f32 {
        const BuildVoxelVolume& vol = piece.volume;
        if (vol.voxels.empty() || vol.solidCount <= 0) {
            return -std::numeric_limits<f32>::infinity();
        }
        const i32 vxCenter = static_cast<i32>(std::floor((along - vol.localMin.x) / kBuildVoxelSize));
        const i32 vx0 = std::clamp(vxCenter - 2, 0, vol.sizeX - 1);
        const i32 vx1 = std::clamp(vxCenter + 2, 0, vol.sizeX - 1);

        // Scan up from bottom of wall: if a low sluice gap exists (open hole), let water flow
        // through the bottom opening by returning its floor crest; otherwise return solid top crest.
        bool sawSolid = false;
        i32 lowestSolidY = vol.sizeY;
        i32 highestSolidY = -1;
        for (i32 vx = vx0; vx <= vx1; ++vx) {
            for (i32 vy = 0; vy < vol.sizeY; ++vy) {
                bool colSolid = false;
                for (i32 vz = 0; vz < vol.sizeZ; ++vz) {
                    if (vol.get(vx, vy, vz) != 0U) {
                        colSolid = true;
                        break;
                    }
                }
                if (colSolid) {
                    sawSolid = true;
                    lowestSolidY = std::min(lowestSolidY, vy);
                    highestSolidY = std::max(highestSolidY, vy);
                }
            }
        }
        if (!sawSolid) {
            return -std::numeric_limits<f32>::infinity();
        }
        // Check if bottom 0.75m (6 voxels) has an open carved sluice gate
        i32 openBottomCols = 0;
        for (i32 vx = vx0; vx <= vx1; ++vx) {
            bool anyLowSolid = false;
            const i32 maxCheckY = std::min(6, vol.sizeY);
            for (i32 vy = 0; vy < maxCheckY && !anyLowSolid; ++vy) {
                for (i32 vz = 0; vz < vol.sizeZ; ++vz) {
                    if (vol.get(vx, vy, vz) != 0U) {
                        anyLowSolid = true;
                        break;
                    }
                }
            }
            if (!anyLowSolid) {
                ++openBottomCols;
            }
        }
        if (openBottomCols >= 2 || lowestSolidY >= 3) {
            return -std::numeric_limits<f32>::infinity();
        }
        return piece.worldCenter.y + static_cast<f32>(highestSolidY + 1) * kBuildVoxelSize;
    };

    // Walls are vertical hydraulic barriers (chisel-aware!).
    for (const auto& [key, piece] : buildPieces) {
        if (key.type != BuildPieceType::Wall || piece.volume.solidCount <= 0) continue;
        const f32 c = std::cos(piece.yawRad);
        const f32 s = std::sin(piece.yawRad);
        const bool normalAlongX = std::abs(s) > 0.7f;
        const f32 minX = piece.worldCenter.x - 2.5f;
        const f32 maxX = piece.worldCenter.x + 2.5f;
        const f32 minZ = piece.worldCenter.z - 2.5f;
        const f32 maxZ = piece.worldCenter.z + 2.5f;
        const i32 x0 = std::max(0, static_cast<i32>(std::floor(minX)) - baseX - 1);
        const i32 x1 = std::min(gridW - 1, static_cast<i32>(std::ceil(maxX)) - baseX + 1);
        const i32 z0 = std::max(0, static_cast<i32>(std::floor(minZ)) - baseZ - 1);
        const i32 z1 = std::min(gridH - 1, static_cast<i32>(std::ceil(maxZ)) - baseZ + 1);
        for (i32 z = z0; z <= z1; ++z) {
            for (i32 x = x0; x <= x1; ++x) {
                if (normalAlongX && x + 1 < gridW) {
                    const f32 wx = static_cast<f32>(baseX) + static_cast<f32>(x) + 0.5f;
                    const f32 wz = static_cast<f32>(baseZ + z);
                    const f32 dx = wx - piece.worldCenter.x;
                    const f32 dz = wz - piece.worldCenter.z;
                    const f32 along = c * dx + s * dz;
                    const f32 across = -s * dx + c * dz;
                    if (std::abs(along) <= 2.05f && std::abs(across) <= 0.55f) {
                        const f32 crestY = wallSliceCrestY(piece, along);
                        if (std::isfinite(crestY)) {
                            f32& edge = barriers.xEdges[static_cast<std::size_t>(x + z * (gridW - 1))];
                            edge = std::max(edge, crestY);
                        }
                    }
                } else if (!normalAlongX && z + 1 < gridH) {
                    const f32 wx = static_cast<f32>(baseX + x);
                    const f32 wz = static_cast<f32>(baseZ) + static_cast<f32>(z) + 0.5f;
                    const f32 dx = wx - piece.worldCenter.x;
                    const f32 dz = wz - piece.worldCenter.z;
                    const f32 along = c * dx + s * dz;
                    const f32 across = -s * dx + c * dz;
                    if (std::abs(along) <= 2.05f && std::abs(across) <= 0.55f) {
                        const f32 crestY = wallSliceCrestY(piece, along);
                        if (std::isfinite(crestY)) {
                            f32& edge = barriers.zEdges[static_cast<std::size_t>(x + z * gridW)];
                            edge = std::max(edge, crestY);
                        }
                    }
                }
            }
        }
    }

    // Lightweight rain shelter mask (only populated while raining)
    std::vector<f32> shelter;
    RainStepInput rainInput{};
    rainInput.rainRateMps = rainRateMps;
    rainInput.drainOpenBorders = true;
    if (raining) {
        shelter.assign(grid.size(), 0.0f);
        // Roofs & Floors shelter the ground beneath completely (1.0)
        for (const auto& [key, piece] : buildPieces) {
            if (key.type != BuildPieceType::Floor && key.type != BuildPieceType::Roof) continue;
            const i32 sx0 = std::max(0, static_cast<i32>(std::floor(piece.worldCenter.x - 2.0f)) - baseX);
            const i32 sx1 = std::min(gridW - 1, static_cast<i32>(std::ceil(piece.worldCenter.x + 2.0f)) - baseX);
            const i32 sz0 = std::max(0, static_cast<i32>(std::floor(piece.worldCenter.z - 2.0f)) - baseZ);
            const i32 sz1 = std::min(gridH - 1, static_cast<i32>(std::ceil(piece.worldCenter.z + 2.0f)) - baseZ);
            for (i32 gz = sz0; gz <= sz1; ++gz) {
                for (i32 gx = sx0; gx <= sx1; ++gx) {
                    shelter[static_cast<std::size_t>(gx + gz * gridW)] = 1.0f;
                }
            }
        }
        // Tree canopies gently intercept ~55% of rainfall
        const auto treeView = registry.view<const TreeEntity>();
        for (const auto [e, tree] : treeView.each()) {
            (void)e;
            if (tree.falling) continue;
            const f32 r = 2.0f * tree.scale * std::max(0.4f, tree.growth);
            const i32 tx0 = std::max(0, static_cast<i32>(std::floor(tree.basePos.x - r)) - baseX);
            const i32 tx1 = std::min(gridW - 1, static_cast<i32>(std::ceil(tree.basePos.x + r)) - baseX);
            const i32 tz0 = std::max(0, static_cast<i32>(std::floor(tree.basePos.z - r)) - baseZ);
            const i32 tz1 = std::min(gridH - 1, static_cast<i32>(std::ceil(tree.basePos.z + r)) - baseZ);
            const f32 rSq = r * r;
            for (i32 gz = tz0; gz <= tz1; ++gz) {
                for (i32 gx = tx0; gx <= tx1; ++gx) {
                    const f32 dx = static_cast<f32>(baseX + gx) - tree.basePos.x;
                    const f32 dz = static_cast<f32>(baseZ + gz) - tree.basePos.z;
                    if (dx * dx + dz * dz <= rSq) {
                        f32& sh = shelter[static_cast<std::size_t>(gx + gz * gridW)];
                        sh = std::max(sh, 0.55f);
                    }
                }
            }
        }
        rainInput.shelter = &shelter;
    }

    // 1. Gather current heightmap + pipe water state into contiguous solve grid
    //    For carved chunks, substitute open-sky pit floor into the temporary solver grid
    //    (NEVER mutating the stored HeightmapChunk::height).
    std::vector<bool> carvedPitMask(grid.size(), false);
    for (i32 cz = minCz; cz <= maxCz; ++cz) {
        for (i32 cx = minCx; cx <= maxCx; ++cx) {
            const ColumnCoord col{cx, cz};
            const auto it = heightmapSlots_.find(col);
            if (it == heightmapSlots_.end() || !it->second.data) {
                continue;
            }
            const CarveVolume* cv = carveVolumeAt(col);
            const i32 ox = (cx - minCx) * kChunkSize;
            const i32 oz = (cz - minCz) * kChunkSize;
            for (i32 lz = 0; lz < kTerrainSamplesPerSide; ++lz) {
                for (i32 lx = 0; lx < kTerrainSamplesPerSide; ++lx) {
                    const std::size_t gIdx =
                        static_cast<std::size_t>((ox + lx) + (oz + lz) * gridW);
                    grid[gIdx] = it->second.data->at(lx, lz);
                    if (cv != nullptr) {
                        const i32 sx = std::clamp(lx * 4, 0, kCarveCellsPerSide - 1);
                        const i32 sz = std::clamp(lz * 4, 0, kCarveCellsPerSide - 1);
                        const f32 pitY = cv->sampleOpenPitFloorY(sx, sz, grid[gIdx].height);
                        if (pitY < grid[gIdx].height - 0.05f) {
                            grid[gIdx].height = pitY;
                            carvedPitMask[gIdx] = true;
                        }
                    }
                    loaded[gIdx] = true;
                }
            }
        }
    }

    // 2. Run Mei et al. (2007) Virtual-Pipe Shallow-Water Solver (+ Rain, Soil Moisture, & Carved Pits)
    const f32 seaY = waterLevelY();
    PipeWaterParams params{};
    bool anyMoved = false;
    bool caveMoved = false;
    SurfaceWaterPortalIO portalIO{};
    portalIO.readSurface = [&](i32 wx, i32 wz) -> std::optional<std::pair<f32, f32>> {
        const i32 gx = wx - baseX;
        const i32 gz = wz - baseZ;
        if (gx < 0 || gx >= gridW || gz < 0 || gz >= gridH) {
            return std::nullopt;
        }
        const std::size_t gIdx = static_cast<std::size_t>(gx + gz * gridW);
        if (!loaded[gIdx]) {
            return std::nullopt;
        }
        const auto& cell = grid[gIdx];
        const f32 d = cell.isOceanSource ? std::max(cell.waterDepth, seaY - cell.height) : cell.waterDepth;
        return std::make_pair(cell.height, d);
    };
    portalIO.addSurfaceWater = [&](i32 wx, i32 wz, f32 deltaDepth) {
        const i32 gx = wx - baseX;
        const i32 gz = wz - baseZ;
        if (gx < 0 || gx >= gridW || gz < 0 || gz >= gridH) {
            return;
        }
        const std::size_t gIdx = static_cast<std::size_t>(gx + gz * gridW);
        if (!loaded[gIdx]) {
            return;
        }
        auto& cell = grid[gIdx];
        if (cell.isOceanSource) {
            return;
        }
        const f32 cap = carvedPitMask[gIdx] ? params.carvedMaxDepth : params.maxDepth;
        cell.waterDepth = std::clamp(cell.waterDepth + deltaDepth, 0.0f, cap);
    };
    for (i32 s = 0; s < steps; ++s) {
        if (stepPipeWaterGrid(grid, gridW, gridH, kFixedStep, seaY, params, &barriers, &rainInput, &carvedPitMask)) {
            anyMoved = true;
        }
        if (caveWater_.step(kFixedStep, portalIO)) {
            caveMoved = true;
            anyMoved = true;
        }
    }

    // 3. Scatter updated depth, moisture, flux, discharge, and velocity back into loaded chunks
    std::unordered_set<ColumnCoord, ColumnCoordHash> dirtyCols;
    std::unordered_set<ColumnCoord, ColumnCoordHash> nextActive;
    if (caveMoved) {
        for (const auto& [col, cells] : caveWater_.columns()) {
            (void)cells;
            if (const auto it = heightmapSlots_.find(col); it != heightmapSlots_.end() && it->second.data) {
                dirtyCols.insert(col);
                nextActive.insert(col);
            }
        }
    }
    for (i32 cz = minCz; cz <= maxCz; ++cz) {
        for (i32 cx = minCx; cx <= maxCx; ++cx) {
            const ColumnCoord col{cx, cz};
            const auto it = heightmapSlots_.find(col);
            if (it == heightmapSlots_.end() || !it->second.data) {
                continue;
            }
            const i32 ox = (cx - minCx) * kChunkSize;
            const i32 oz = (cz - minCz) * kChunkSize;
            const bool isBorderChunk = (cx == minCx || cx == maxCx || cz == minCz || cz == maxCz);
            bool colChanged = false;
            bool colActive = false;

            for (i32 lz = 0; lz < kTerrainSamplesPerSide; ++lz) {
                for (i32 lx = 0; lx < kTerrainSamplesPerSide; ++lx) {
                    const std::size_t gIdx =
                        static_cast<std::size_t>((ox + lx) + (oz + lz) * gridW);
                    if (!loaded[gIdx]) {
                        continue;
                    }
                    const TerrainVertexSample& updated = grid[gIdx];
                    TerrainVertexSample& dst = it->second.data->at(lx, lz);

                    if (std::abs(updated.waterDepth - dst.waterDepth) > 0.004f ||
                        std::abs(updated.flowVel.x - dst.flowVel.x) > 0.04f ||
                        std::abs(updated.flowVel.y - dst.flowVel.y) > 0.04f ||
                        std::abs(updated.moisture - dst.moisture) > 0.02f) {
                        colChanged = true;
                    }
                    if (raining || updated.isSpring ||
                        std::abs(updated.waterDepth - dst.waterDepth) > 0.002f ||
                        (std::abs(updated.flowVel.x) + std::abs(updated.flowVel.y)) > 0.06f) {
                        colActive = true;
                    }
                    dst.waterDepth = updated.waterDepth;
                    dst.moisture = updated.moisture;
                    dst.fluxL = updated.fluxL;
                    dst.fluxR = updated.fluxR;
                    dst.fluxD = updated.fluxD;
                    dst.fluxU = updated.fluxU;
                    // Softly blend flow vector on outer 9x9 border ring so moving window feels smooth
                    if (isBorderChunk && (lx == 0 || lx == kChunkSize || lz == 0 || lz == kChunkSize)) {
                        dst.flowDischarge = glm::mix(dst.flowDischarge, updated.flowDischarge, 0.35f);
                        dst.flowVel = glm::mix(dst.flowVel, updated.flowVel, 0.35f);
                    } else {
                        dst.flowDischarge = updated.flowDischarge;
                        dst.flowVel = updated.flowVel;
                    }
                    if (dst.springStopped != updated.springStopped && registry.valid(it->second.entity)) {
                        if (auto* tag = registry.try_get<TerrainChunkTag>(it->second.entity)) {
                            const f32 wx = static_cast<f32>(col.x * kChunkSize + lx);
                            const f32 wz = static_cast<f32>(col.z * kChunkSize + lz);
                            for (auto& head : tag->springHeads) {
                                if (head.position.x == wx && head.position.z == wz)
                                    head.active = updated.springEnabled && !updated.springStopped && updated.springFlowRate > 0.0f;
                            }
                        }
                    }
                    dst.springStopped = updated.springStopped;
                }
            }

            if (colChanged) {
                dirtyCols.insert(col);
            }
            if (colActive) {
                nextActive.insert(col);
            }
        }
    }
    (void)baseX;
    (void)baseZ;

    if (anyMoved) {
        activeWaterCols_ = std::move(nextActive);
    } else {
        activeWaterCols_.clear();
    }

    for (const ColumnCoord& dc : dirtyCols) {
        if (auto it = heightmapSlots_.find(dc); it != heightmapSlots_.end() && it->second.data) {
            remeshHeightmapSlot(dc, it->second, registry, renderer);
        }
    }
}

void World::queueSoilSlump(i32 x, i32 z) {
    const ColumnCoord p{x, z};
    if (slumpQueued_.insert(p).second) {
        slumpQueue_.push_back(p);
    }
}

void World::writeTerrainVertex(
    i32 x, i32 z, f32 delta, f32 dirt,
    std::unordered_set<ColumnCoord, ColumnCoordHash>& dirty) {
    const u64 key = makeTerrainGridKey(x, z);
    heightDeltas_[key] = delta;
    dirtWeights_[key] = dirt;
    for (i32 dz = -1; dz <= 0; ++dz) {
        for (i32 dx = -1; dx <= 0; ++dx) {
            const ColumnCoord cc{floorDivChunk(x + dx), floorDivChunk(z + dz)};
            const i32 lx = x - cc.x * kChunkSize;
            const i32 lz = z - cc.z * kChunkSize;
            if (lx < 0 || lx >= kTerrainSamplesPerSide || lz < 0 || lz >= kTerrainSamplesPerSide) continue;
            const auto it = heightmapSlots_.find(cc);
            if (it == heightmapSlots_.end() || !it->second.data) continue;
            auto& v = it->second.data->at(lx, lz);
            v.height = v.baseHeight + delta;
            v.paintDirt = dirt;
            dirty.insert(cc);
        }
    }
}

void World::refreshEditedTerrain(
    const std::unordered_set<ColumnCoord, ColumnCoordHash>& dirty,
    entt::registry& registry, const Renderer& renderer) {
    auto remesh = dirty;
    for (const ColumnCoord& c : dirty) {
        heightmapSlots_.at(c).data->recomputeBounds();
        for (const ColumnCoord d : std::array<ColumnCoord, 4>{{{1, 0}, {-1, 0}, {0, 1}, {0, -1}}}) {
            const ColumnCoord n{c.x + d.x, c.z + d.z};
            activeWaterCols_.insert(n);
            remesh.insert(n);
        }
        activeWaterCols_.insert(c);
    }
    for (const ColumnCoord& c : remesh) {
        const auto it = heightmapSlots_.find(c);
        if (it != heightmapSlots_.end() && it->second.data) {
            remeshHeightmapSlot(c, it->second, registry, renderer);
        }
    }
}

void World::stepSoilSlump(f32 dt, entt::registry& registry, const Renderer& renderer) {
    if (!isHeightmapMode() || slumpQueue_.empty() || dt <= 0.0f) return;
    slumpAccum_ += dt;
    if (slumpAccum_ < 0.15f) return;
    slumpAccum_ = 0.0f;
    constexpr std::array<ColumnCoord, 4> dirs{{{1, 0}, {-1, 0}, {0, 1}, {0, -1}}};
    const auto sample = [this](i32 x, i32 z) -> const TerrainVertexSample* {
        const ColumnCoord c{floorDivChunk(x), floorDivChunk(z)};
        const auto it = heightmapSlots_.find(c);
        if (it == heightmapSlots_.end() || !it->second.data) return nullptr;
        return &it->second.data->at(x - c.x * kChunkSize, z - c.z * kChunkSize);
    };
    std::unordered_set<ColumnCoord, ColumnCoordHash> dirty;
    const std::size_t count = std::min<std::size_t>(slumpQueue_.size(), 48);
    for (std::size_t i = 0; i < count; ++i) {
        const ColumnCoord p = slumpQueue_.front();
        slumpQueue_.pop_front();
        slumpQueued_.erase(p);
        const auto* src = sample(p.x, p.z);
        if (!src || src->baseHeight - src->height >= kSoilDigDepth) continue;
        ColumnCoord low = p;
        f32 lowY = src->height;
        for (const ColumnCoord d : dirs) {
            const auto* n = sample(p.x + d.x, p.z + d.z);
            if (n && n->height < lowY) {
                low = {p.x + d.x, p.z + d.z};
                lowY = n->height;
            }
        }
        if (low == p || src->height - lowY <= 1.5f) continue;
        const auto* dst = sample(low.x, low.z);
        if (!dst) continue;
        const f32 srcDelta = src->height - src->baseHeight;
        const f32 dstDelta = dst->height - dst->baseHeight;
        const f32 amount = soilTransferAmount(src->height, src->baseHeight, dst->height, dst->baseHeight);
        if (amount <= 1e-4f) continue;
        writeTerrainVertex(p.x, p.z, srcDelta - amount, 1.0f, dirty);
        writeTerrainVertex(low.x, low.z, dstDelta + amount, 1.0f, dirty);
        for (const ColumnCoord q : {p, low}) {
            queueSoilSlump(q.x, q.z);
            for (const ColumnCoord d : dirs) queueSoilSlump(q.x + d.x, q.z + d.z);
        }
    }
    if (!dirty.empty()) refreshEditedTerrain(dirty, registry, renderer);
}

bool World::applyTerraformBrush(
    f32 centerX,
    f32 centerZ,
    f32 radius,
    TerraformMode mode,
    f32 strength,
    f32 targetY,
    entt::registry& registry,
    const Renderer& renderer,
    f32 maxDigDepth) {
    if (!isHeightmapMode() || radius <= 0.05f || strength <= 0.0f) {
        return false;
    }

    const i32 minX = static_cast<i32>(std::floor(centerX - radius));
    const i32 maxX = static_cast<i32>(std::ceil(centerX + radius));
    const i32 minZ = static_cast<i32>(std::floor(centerZ - radius));
    const i32 maxZ = static_cast<i32>(std::ceil(centerZ + radius));

    std::unordered_set<ColumnCoord, ColumnCoordHash> dirtyCols;
    bool changed = false;

    for (i32 gz = minZ; gz <= maxZ; ++gz) {
        const f32 dz = static_cast<f32>(gz) - centerZ;
        for (i32 gx = minX; gx <= maxX; ++gx) {
            const f32 dx = static_cast<f32>(gx) - centerX;
            const f32 dist = std::hypot(dx, dz);
            const f32 w = softBrushFalloff(dist, radius);
            if (w <= 0.001f) {
                continue;
            }

            const u64 key = makeTerrainGridKey(gx, gz);
            const ColumnCoord ownerCol{floorDivChunk(gx), floorDivChunk(gz)};
            const auto ownerIt = heightmapSlots_.find(ownerCol);
            if (ownerIt == heightmapSlots_.end() || !ownerIt->second.data) {
                continue;
            }
            const i32 olx = gx - ownerCol.x * kChunkSize;
            const i32 olz = gz - ownerCol.z * kChunkSize;
            const f32 baseH = ownerIt->second.data->at(olx, olz).baseHeight;
            const f32 oldDelta = heightDeltas_.contains(key) ? heightDeltas_[key] : 0.0f;
            const f32 curH = baseH + oldDelta;

            f32 newH = curH;
            if (mode == TerraformMode::Raise) {
                newH = curH + strength * w;
            } else if (mode == TerraformMode::Lower) {
                newH = curH - strength * w;
            } else {
                const f32 blend = std::min(1.0f, strength * 1.4f * w);
                newH = curH + (targetY - curH) * blend;
            }

            const f32 newDelta = clampTerraformDelta(
                limitExcavation(newH - baseH, oldDelta, std::clamp(maxDigDepth, 0.0f, kMaxDigDepth)));
            if (std::abs(newDelta - oldDelta) < 1e-4f) {
                continue;
            }
            const f32 oldDirt = dirtWeights_.contains(key) ? dirtWeights_[key] : 0.0f;
            // Expose rich topsoil Dirt immediately on shallow edits, and keep deep soil down to ~11m
            // before transitioning smoothly into the underlying rock layer.
            const f32 depthDirt = std::clamp(std::abs(newDelta) / 14.0f, 0.0f, 1.0f);
            const f32 paintBump = (mode == TerraformMode::Flatten)
                ? (w * 0.24f)
                : (w * 0.16f);
            const f32 newDirt = std::clamp(std::max(oldDirt + paintBump * 0.25f, std::max(depthDirt, std::min(oldDirt, 0.62f))), 0.0f, 1.0f);

            if (std::abs(newDelta - oldDelta) > 1e-4f || std::abs(newDirt - oldDirt) > 1e-3f) {
                changed = true;
                writeTerrainVertex(gx, gz, newDelta, newDirt, dirtyCols);
                if (mode == TerraformMode::Lower && newDelta < oldDelta) {
                    queueSoilSlump(gx, gz);
                    queueSoilSlump(gx + 1, gz);
                    queueSoilSlump(gx - 1, gz);
                    queueSoilSlump(gx, gz + 1);
                    queueSoilSlump(gx, gz - 1);
                }
            }
        }
    }

    if (changed) {
        refreshEditedTerrain(dirtyCols, registry, renderer);
    }

    return changed;
}

void World::updateHeightmapOverworld(
    ChunkCoord center,
    const glm::vec3& cameraForward,
    entt::registry& registry,
    const Renderer& renderer) {
    const i32 unloadRx = config_.horizontalRadius + 1;

    // 1. Ensure deterministic mountain-to-sea spline river regions around camera are loaded
    const RegionCoord camRegion{
        floorDivRegion(center.x * kChunkSize + 8),
        floorDivRegion(center.z * kChunkSize + 8),
    };
    for (i32 rz = -1; rz <= 1; ++rz) {
        for (i32 rx = -1; rx <= 1; ++rx) {
            ensureRiverRegionLoaded(RegionCoord{camRegion.x + rx, camRegion.z + rz}, registry, renderer);
        }
    }

    // 2. Unload out-of-range heightmap chunk entities
    for (auto it = heightmapSlots_.begin(); it != heightmapSlots_.end();) {
        if (std::abs(it->first.x - center.x) > unloadRx ||
            std::abs(it->first.z - center.z) > unloadRx) {
            if (it->second.entity != entt::null && registry.valid(it->second.entity)) {
                registry.destroy(it->second.entity);
            }
            it = heightmapSlots_.erase(it);
        } else {
            ++it;
        }
    }

    // 2. Dispatch missing 2D ColumnMeta jobs to workers (forward-biased)
    const bool hasForward =
        (cameraForward.x * cameraForward.x + cameraForward.z * cameraForward.z) > 0.01f;
    const f32 fwdX = hasForward ? cameraForward.x : 0.0f;
    const f32 fwdZ = hasForward ? cameraForward.z : 0.0f;

    colCandidateScratch_.clear();
    for (const ColumnCoord& offset : columnOffsets_) {
        const ColumnCoord colCoord{center.x + offset.x, center.z + offset.z};
        if (columns_.contains(colCoord) || columnsInFlight_.contains(colCoord)) {
            continue;
        }
        const f32 ox = static_cast<f32>(offset.x);
        const f32 oz = static_cast<f32>(offset.z);
        const f32 distSq = ox * ox + oz * oz;
        const f32 dot = ox * fwdX + oz * fwdZ;
        colCandidateScratch_.emplace_back(hasForward ? (distSq - dot * 4.0f) : distSq, colCoord);
    }

    if (!colCandidateScratch_.empty()) {
        std::sort(
            colCandidateScratch_.begin(),
            colCandidateScratch_.end(),
            [](const auto& a, const auto& b) noexcept { return a.first < b.first; });
        const std::size_t budget = std::min<std::size_t>(
            colCandidateScratch_.size(),
            config_.maxGenDispatchPerFrame);
        for (std::size_t i = 0; i < budget; ++i) {
            const ColumnCoord colCoord = colCandidateScratch_[i].second;
            columnsInFlight_.insert(colCoord);
            workers_.enqueueColumn(ColumnTask{colCoord});
        }
    }

    // 3. Build 17x17 HeightmapChunk data (super fast CPU) for any completed ColumnMeta
    u32 builtThisFrame = 0;
    constexpr u32 kMaxBuildPerFrame = 28;
    for (const ColumnCoord& offset : columnOffsets_) {
        if (builtThisFrame >= kMaxBuildPerFrame) {
            break;
        }
        const ColumnCoord colCoord{center.x + offset.x, center.z + offset.z};
        if (heightmapSlots_.contains(colCoord) || !columns_.contains(colCoord)) {
            continue;
        }

        std::shared_ptr<HeightmapChunk> hm = generateHeightmapChunk(*generator_, colCoord);
        {
            const i32 baseX = colCoord.x * kChunkSize;
            const i32 baseZ = colCoord.z * kChunkSize;
            bool colHasWater = false;
            for (i32 lz = 0; lz < kTerrainSamplesPerSide; ++lz) {
                for (i32 lx = 0; lx < kTerrainSamplesPerSide; ++lx) {
                    const f32 wx = static_cast<f32>(baseX + lx);
                    const f32 wz = static_cast<f32>(baseZ + lz);
                    const RiverInfluence rInf = sampleLoadedRiverInfluence(wx, wz);
                    if (rInf.carveWeight > 0.001f) {
                        TerrainVertexSample& vs = hm->at(lx, lz);
                        const f32 carved =
                            vs.baseHeight * (1.0f - rInf.carveWeight) +
                            rInf.bedTargetY * rInf.carveWeight;
                        vs.baseHeight = carved;
                        vs.height = carved;
                        vs.paintDirt = std::max(vs.paintDirt, rInf.bankDirt);
                        // Pre-seed natural riverbank moisture so rivers & banks look hydrated immediately
                        vs.moisture = std::max(
                            vs.moisture,
                            std::clamp(0.45f + rInf.carveWeight * 0.55f, 0.0f, 1.0f));
                        if (rInf.inChannel) {
                            // Seed real physical water depth on the pipe solver!
                            // Digging beside this river immediately spills real water into your trench.
                            vs.waterDepth = std::clamp(rInf.waterSurfaceY - carved, 0.0f, 1.4f);
                            vs.moisture = 1.0f;
                            colHasWater = true;
                        }
                    }

                    // Keep sea ownership tied to the generated, pre-terraform
                    // terrain. Lowering dry land below sea level does not make
                    // that column an infinite water source.
                    hm->at(lx, lz).isOceanSource =
                        hm->at(lx, lz).baseHeight < waterLevelY();
                    if (hm->at(lx, lz).isOceanSource) {
                        hm->at(lx, lz).moisture = 1.0f;
                    } else {
                        const f32 aboveSea = hm->at(lx, lz).baseHeight - waterLevelY();
                        if (aboveSea >= 0.0f && aboveSea < 4.5f) {
                            const f32 t = 1.0f - (aboveSea / 4.5f);
                            hm->at(lx, lz).moisture = std::max(
                                hm->at(lx, lz).moisture,
                                0.35f + t * t * 0.62f);
                        }
                    }

                    const u64 key = makeTerrainGridKey(baseX + lx, baseZ + lz);
                    if (const auto dIt = heightDeltas_.find(key); dIt != heightDeltas_.end()) {
                        hm->at(lx, lz).height = hm->at(lx, lz).baseHeight + dIt->second;
                    }
                    if (const auto pIt = dirtWeights_.find(key); pIt != dirtWeights_.end()) {
                        hm->at(lx, lz).paintDirt = pIt->second;
                    }
                }
            }

            // Seed true Cities: Skylines water emitter at each river's mountain spring head ONLY
            const RegionCoord myReg{floorDivRegion(baseX), floorDivRegion(baseZ)};
            if (const auto rIt = riverRegions_.find(myReg); rIt != riverRegions_.end()) {
                for (const RiverPath& river : rIt->second.paths) {
                    const i32 sx = static_cast<i32>(std::lround(river.springPos.x)) - baseX;
                    const i32 sz = static_cast<i32>(std::lround(river.springPos.z)) - baseZ;
                    if (sx >= 0 && sx < kTerrainSamplesPerSide &&
                        sz >= 0 && sz < kTerrainSamplesPerSide) {
                        TerrainVertexSample& sp = hm->at(sx, sz);
                        sp.isSpring = true;
                        sp.springTargetY = sp.baseHeight + 0.72f;
                        sp.waterDepth = 0.72f;
                        sp.moisture = 1.0f;
                        colHasWater = true;
                    }
                }
            }
            if (colHasWater) {
                activeWaterCols_.insert(colCoord);
            }
            hm->recomputeBounds();
        }

        HeightmapSlot slot{};
        slot.data = std::move(hm);
        slot.meshDirty = true;
        heightmapSlots_.emplace(colCoord, std::move(slot));
        ++builtThisFrame;

        // Re-stitch neighbor border normals seamlessly
        for (const ColumnCoord& d : std::array<ColumnCoord, 4>{{{1,0},{-1,0},{0,1},{0,-1}}}) {
            if (const auto nbIt = heightmapSlots_.find(ColumnCoord{colCoord.x + d.x, colCoord.z + d.z});
                nbIt != heightmapSlots_.end() && nbIt->second.data) {
                nbIt->second.meshDirty = true;
            }
        }
    }

    // 4. Upload dirty heightmap meshes (bounded per frame for silky smooth FPS)
    u32 uploaded = 0;
    u32 uploadedCarved = 0;
    constexpr u32 kMaxUploadPerFrame = 24;
    constexpr u32 kMaxCarvedUploadPerFrame = 2;
    for (const ColumnCoord& offset : columnOffsets_) {
        if (uploaded >= kMaxUploadPerFrame) {
            break;
        }
        const ColumnCoord colCoord{center.x + offset.x, center.z + offset.z};
        const auto it = heightmapSlots_.find(colCoord);
        if (it == heightmapSlots_.end() || !it->second.meshDirty || !it->second.data) {
            continue;
        }
        const bool isCarved = isChunkCarved(colCoord);
        if (isCarved && uploadedCarved >= kMaxCarvedUploadPerFrame) {
            continue;
        }
        remeshHeightmapSlot(colCoord, it->second, registry, renderer);
        ++uploaded;
        if (isCarved) {
            ++uploadedCarved;
        }
    }
}

WorldStats World::update(
    const glm::vec3& cameraPos,
    entt::registry& registry,
    Renderer& renderer,
    const glm::vec3& cameraForward) {
    const ChunkCoord center = worldToChunkCoord(cameraPos.x, cameraPos.y, cameraPos.z);
    workers_.setStreamingBounds(center, config_.horizontalRadius, config_.verticalRadius);

    drainCompletedColumns(center);

    if (isDualHeightmapMode()) {
        updateDualHeightmapMine(center, registry, renderer);
        WorldStats stats{};
        stats.loadedChunks = static_cast<u32>(mineDualSlots_.size());
        stats.meshedChunks = stats.loadedChunks;
        return stats;
    }

    if (isHeightmapMode()) {
        pruneOutOfRangeColumns(center);
        updateHeightmapOverworld(center, cameraForward, registry, renderer);

        WorldStats stats{};
        stats.cachedColumns = static_cast<u32>(columns_.size());
        stats.loadedChunks = static_cast<u32>(heightmapSlots_.size());
        stats.pendingGen = static_cast<u32>(columnsInFlight_.size());
        for (const auto& [c, slot] : heightmapSlots_) {
            if (slot.entity != entt::null) {
                ++stats.meshedChunks;
            }
            if (slot.meshDirty) {
                ++stats.pendingMesh;
            }
        }
        return stats;
    }

    // Step Mass-Conserving Active-Cell Voxel Water (0 CPU when settled!)
    if (waterSim_.activeCount() > 0U) {
        VoxelWaterAccess wAccess{};
        wAccess.isLoaded = [this](i32 x, i32 y, i32 z) noexcept {
            const auto wit = slots_.find(ChunkCoord{floorDivChunk(x), floorDivChunk(y), floorDivChunk(z)});
            return wit != slots_.end() && wit->second.data != nullptr;
        };
        wAccess.getBlock = [this](i32 x, i32 y, i32 z) noexcept {
            return getBlock(x, y, z);
        };
        wAccess.getWaterMass = [this](i32 x, i32 y, i32 z) noexcept -> u8 {
            const ChunkCoord cc{floorDivChunk(x), floorDivChunk(y), floorDivChunk(z)};
            const auto wit = slots_.find(cc);
            if (wit == slots_.end() || !wit->second.data) return 0U;
            return wit->second.data->getWaterMass(
                x - cc.x * kChunkSize, y - cc.y * kChunkSize, z - cc.z * kChunkSize);
        };
        wAccess.setWaterMass = [this](i32 x, i32 y, i32 z, u8 mass) {
            const ChunkCoord cc{floorDivChunk(x), floorDivChunk(y), floorDivChunk(z)};
            const auto wit = slots_.find(cc);
            if (wit == slots_.end() || !wit->second.data) return;
            const i32 lx = x - cc.x * kChunkSize;
            const i32 ly = y - cc.y * kChunkSize;
            const i32 lz = z - cc.z * kChunkSize;
            auto mutableChunk = wit->second.data->clone();
            mutableChunk->setWaterMass(lx, ly, lz, mass);
            wit->second.data = std::move(mutableChunk);
            wit->second.meshDirty = true;
        };
        VoxelWaterConfig wCfg{};
        wCfg.seaLevel = generator_->config().waterLevel;
        wCfg.infiniteSea = (config_.layer.type == WorldLayerType::Overworld);
        (void)waterSim_.step(wAccess, wCfg);
    }

    drainGeneratedChunks();
    unloadOutOfRangeChunks(center, registry);
    dispatchGenerationTasks(center, cameraForward);
    remeshUrgentChunks(center, registry, renderer);
    dispatchMeshTasks(center, cameraForward);
    uploadReadyMeshes(registry, renderer);

    WorldStats stats{};
    stats.cachedColumns = static_cast<u32>(columns_.size());
    for (const auto& [coord, slot] : slots_) {
        if (slot.data) {
            ++stats.loadedChunks;
        }
        if (slot.hasMesh) {
            ++stats.meshedChunks;
        }
        if (slot.genInFlight) {
            ++stats.pendingGen;
        }
        if (slot.meshInFlight || (slot.data && slot.meshDirty)) {
            ++stats.pendingMesh;
        }
    }
    return stats;
}

WorldLoadProgress World::loadProgress(const glm::vec3& centerPos) const noexcept {
    const ChunkCoord center = worldToChunkCoord(centerPos.x, centerPos.y, centerPos.z);
    const u32 total = static_cast<u32>(columnOffsets_.size());
    if (total == 0U) {
        return WorldLoadProgress{0U, 0U, 1.0f, true};
    }

    u32 completed = 0U;
    f32 accum = 0.0f;

    if (isDualHeightmapMode()) {
        return WorldLoadProgress{1U, 1U, 1.0f, !mineDualSlots_.empty()};
    }

    if (isHeightmapMode()) {
        for (const ColumnCoord& offset : columnOffsets_) {
            const ColumnCoord col{center.x + offset.x, center.z + offset.z};
            const bool hasMeta = columns_.contains(col);
            const auto hmIt = heightmapSlots_.find(col);
            const bool hasData = (hmIt != heightmapSlots_.end() && hmIt->second.data != nullptr);
            const bool hasMesh =
                hasData && (hmIt->second.entity != entt::null) && !hmIt->second.meshDirty;

            accum += (hasMeta ? 0.25f : 0.0f) + (hasData ? 0.35f : 0.0f) + (hasMesh ? 0.40f : 0.0f);
            if (hasMesh) {
                ++completed;
            }
        }
    } else {
        for (const ColumnCoord& offset : columnOffsets_) {
            const ColumnCoord col{center.x + offset.x, center.z + offset.z};
            const auto colIt = columns_.find(col);
            if (colIt == columns_.end()) {
                continue;
            }

            const ColumnMeta& meta = *colIt->second;
            u32 chunkCount = 0U;
            u32 chunkReady = 0U;
            for (i32 cy = meta.shellMinChunkY; cy <= meta.shellMaxChunkY; ++cy) {
                ++chunkCount;
                const auto slIt = slots_.find(ChunkCoord{col.x, cy, col.z});
                if (slIt != slots_.end() && slIt->second.data != nullptr &&
                    !slIt->second.meshDirty && !slIt->second.meshInFlight) {
                    ++chunkReady;
                }
            }

            if (chunkCount == 0U || chunkReady == chunkCount) {
                ++completed;
                accum += 1.0f;
            } else {
                accum += 0.25f + 0.75f * (static_cast<f32>(chunkReady) / static_cast<f32>(chunkCount));
            }
        }
    }

    const bool ready = (completed == total);
    const f32 frac = ready
        ? 1.0f
        : std::clamp(accum / static_cast<f32>(total), 0.0f, 0.999f);
    return WorldLoadProgress{completed, total, frac, ready};
}

} // namespace voxel
