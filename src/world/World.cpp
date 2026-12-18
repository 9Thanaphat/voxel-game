#include "world/World.hpp"
#include "ecs/Components.hpp"

#include <algorithm>
#include <cstdlib>
#include <unordered_set>

namespace voxel {

namespace {

[[nodiscard]] TerrainConfig makeTerrainConfig(const WorldConfig& cfg) noexcept {
    TerrainConfig tc{};
    tc.seed = cfg.seed;
    tc.minChunkY = cfg.minChunkY;
    tc.maxChunkY = cfg.maxChunkY;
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
      workers_(generator_, config.workerThreads) {
    rebuildStreamingOffsets();
}

void World::rebuildStreamingOffsets() {
    streamingOffsets_.clear();
    const i32 rx = config_.horizontalRadius;
    const i32 ry = config_.verticalRadius;

    for (i32 dy = -ry; dy <= ry; ++dy) {
        for (i32 dz = -rx; dz <= rx; ++dz) {
            for (i32 dx = -rx; dx <= rx; ++dx) {
                if (dx * dx + dz * dz <= rx * rx + rx) {
                    streamingOffsets_.push_back(ChunkCoord{dx, dy, dz});
                }
            }
        }
    }

    // Closest chunks stream in first for responsive pop-in around the player
    std::sort(
        streamingOffsets_.begin(),
        streamingOffsets_.end(),
        [](const ChunkCoord& a, const ChunkCoord& b) noexcept {
            const i32 da = a.x * a.x + a.y * a.y + a.z * a.z;
            const i32 db = b.x * b.x + b.y * b.y + b.z * b.z;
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

bool World::setBlock(i32 wx, i32 wy, i32 wz, BlockId id) {
    const ChunkCoord c{floorDivChunk(wx), floorDivChunk(wy), floorDivChunk(wz)};
    if (c.y < config_.minChunkY || c.y > config_.maxChunkY) {
        return false;
    }

    const auto it = slots_.find(c);
    if (it == slots_.end() || !it->second.data) {
        return false;
    }

    const i32 lx = wx - c.x * kChunkSize;
    const i32 ly = wy - c.y * kChunkSize;
    const i32 lz = wz - c.z * kChunkSize;

    ChunkSlot& slot = it->second;
    if (slot.data->get(lx, ly, lz) == id) {
        return false;
    }

    // Copy-on-Write: workers holding old shared_ptr<const Chunk> remain 100% safe
    std::shared_ptr<Chunk> updated = slot.data->clone();
    updated->set(lx, ly, lz, id);
    updated->compact();
    slot.data = std::move(updated);
    slot.meshDirty = true;
    slot.urgentMesh = true;

    // Mark affected border neighbors (faces, edges, corners) for seamless culling & AO
    const i32 minDx = (lx == 0) ? -1 : 0;
    const i32 maxDx = (lx == kChunkSize - 1) ? 1 : 0;
    const i32 minDy = (ly == 0) ? -1 : 0;
    const i32 maxDy = (ly == kChunkSize - 1) ? 1 : 0;
    const i32 minDz = (lz == 0) ? -1 : 0;
    const i32 maxDz = (lz == kChunkSize - 1) ? 1 : 0;

    for (i32 dy = minDy; dy <= maxDy; ++dy) {
        for (i32 dz = minDz; dz <= maxDz; ++dz) {
            for (i32 dx = minDx; dx <= maxDx; ++dx) {
                if (dx == 0 && dy == 0 && dz == 0) {
                    continue;
                }
                const ChunkCoord nbCoord{c.x + dx, c.y + dy, c.z + dz};
                const auto nbIt = slots_.find(nbCoord);
                if (nbIt != slots_.end() && nbIt->second.data) {
                    nbIt->second.meshDirty = true;
                    nbIt->second.urgentMesh = true;
                }
            }
        }
    }

    return true;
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

void World::drainGeneratedChunks() {
    auto results = workers_.drainGenerateResults();
    for (GenerateResult& res : results) {
        const auto it = slots_.find(res.coord);
        if (it == slots_.end()) {
            continue; // Unloaded while generating
        }

        ChunkSlot& slot = it->second;
        slot.genInFlight = false;
        slot.data = std::move(res.chunk);
        slot.meshDirty = true;

        // Notify up to 26 neighbors so seam faces and corner AO stay seamless.
        // Skip neighbor remeshing if this chunk is uniform Air (unloaded neighbors already sampled Air).
        if (!slot.data->isUniformAir()) {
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
                            nbIt->second.meshDirty = true;
                        }
                    }
                }
            }
        }
    }
}

void World::unloadOutOfRangeChunks(ChunkCoord center, entt::registry& registry) {
    const i32 unloadRx = config_.horizontalRadius + 1;
    const i32 unloadRy = config_.verticalRadius + 1;
    bool anyRemoved = false;

    for (auto it = slots_.begin(); it != slots_.end();) {
        const ChunkCoord c = it->first;
        const bool outOfBounds =
            std::abs(c.x - center.x) > unloadRx ||
            std::abs(c.z - center.z) > unloadRx ||
            std::abs(c.y - center.y) > unloadRy ||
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

    if (anyRemoved) {
        pruneUnusedColumns();
    }
}

void World::pruneUnusedColumns() {
    std::unordered_set<ColumnCoord, ColumnCoordHash> activeCols;
    activeCols.reserve(columns_.size());
    for (const auto& [coord, slot] : slots_) {
        activeCols.insert(ColumnCoord{coord.x, coord.z});
    }

    for (auto it = columns_.begin(); it != columns_.end();) {
        if (!activeCols.contains(it->first)) {
            it = columns_.erase(it);
        } else {
            ++it;
        }
    }
}

void World::dispatchGenerationTasks(ChunkCoord center) {
    u32 dispatched = 0;

    for (const ChunkCoord& offset : streamingOffsets_) {
        if (dispatched >= config_.maxGenDispatchPerFrame) {
            break;
        }

        const ChunkCoord coord{
            center.x + offset.x,
            center.y + offset.y,
            center.z + offset.z,
        };
        if (coord.y < config_.minChunkY || coord.y > config_.maxChunkY) {
            continue;
        }

        if (slots_.contains(coord)) {
            continue;
        }

        ChunkSlot& slot = slots_[coord];
        slot.genInFlight = true;

        std::shared_ptr<const ColumnMeta> colMeta = getOrCreateColumn(ColumnCoord{coord.x, coord.z});
        workers_.enqueueGenerate(GenerateTask{coord, std::move(colMeta)});
        ++dispatched;
    }
}

void World::remeshUrgentChunks(entt::registry& registry, const Renderer& renderer) {
    for (auto& [coord, slot] : slots_) {
        if (!slot.urgentMesh || !slot.data) {
            continue;
        }
        slot.urgentMesh = false;
        slot.meshDirty = false;
        // Increment version so any stale in-flight background mesh is discarded upon arrival
        ++slot.meshVersion;

        const ChunkNeighborhood neighborhood = buildNeighborhood(coord);
        const ChunkMeshData cpuMesh = buildChunkMesh(neighborhood);
        applyUploadedMesh(coord, slot, cpuMesh, registry, renderer);
    }
}

void World::dispatchMeshTasks(ChunkCoord center) {
    std::vector<std::pair<i64, ChunkCoord>> candidates;

    for (const auto& [coord, slot] : slots_) {
        if (slot.data && slot.meshDirty && !slot.meshInFlight) {
            candidates.emplace_back(chunkDistSq(coord, center), coord);
        }
    }

    if (candidates.empty()) {
        return;
    }

    const std::size_t limit = std::min<std::size_t>(
        candidates.size(),
        config_.maxMeshDispatchPerFrame);
    std::partial_sort(
        candidates.begin(),
        candidates.begin() + static_cast<std::ptrdiff_t>(limit),
        candidates.end(),
        [](const auto& a, const auto& b) noexcept { return a.first < b.first; });

    for (std::size_t i = 0; i < limit; ++i) {
        const ChunkCoord coord = candidates[i].second;
        ChunkSlot& slot = slots_.at(coord);

        ChunkNeighborhood neighborhood = buildNeighborhood(coord);

        slot.meshDirty = false;
        slot.meshInFlight = true;
        ++slot.meshVersion;

        workers_.enqueueMesh(MeshTask{coord, slot.meshVersion, std::move(neighborhood)});
    }
}

void World::uploadReadyMeshes(entt::registry& registry, const Renderer& renderer) {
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

WorldStats World::update(
    const glm::vec3& cameraPos,
    entt::registry& registry,
    const Renderer& renderer) {
    const ChunkCoord center = worldToChunkCoord(cameraPos.x, cameraPos.y, cameraPos.z);

    drainGeneratedChunks();
    unloadOutOfRangeChunks(center, registry);
    dispatchGenerationTasks(center);
    remeshUrgentChunks(registry, renderer);
    dispatchMeshTasks(center);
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

} // namespace voxel
