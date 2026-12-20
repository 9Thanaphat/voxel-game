#include "world/World.hpp"
#include "ecs/Components.hpp"
#include "world/VoxelLight.hpp"

#include <algorithm>
#include <cstdlib>
#include <unordered_set>

namespace voxel {

namespace {

[[nodiscard]] TerrainConfig makeTerrainConfig(const WorldConfig& cfg) noexcept {
    TerrainConfig tc = cfg.terrain;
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
      workers_(generator_, config.workerThreads),
      nearMaskPixels_(static_cast<std::size_t>(kNearMaskSize * kNearMaskSize), 0U) {
    rebuildStreamingOffsets();
    rebuildLodOffsets();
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

void World::rebuildLodOffsets() {
    lodOffsets_.clear();
    const i32 r = config_.lodRadiusTiles;
    for (i32 dz = -r; dz <= r; ++dz) {
        for (i32 dx = -r; dx <= r; ++dx) {
            if (dx * dx + dz * dz <= r * r + r) {
                lodOffsets_.push_back(LodCoord{dx, dz});
            }
        }
    }
    std::sort(
        lodOffsets_.begin(),
        lodOffsets_.end(),
        [](const LodCoord& a, const LodCoord& b) noexcept {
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
        return (c.y > config_.maxChunkY) ? packLight(0, 0, 0, 15) : 0;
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
    const BlockId oldBlock = slot.data->get(lx, ly, lz);
    if (oldBlock == id) {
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
    std::vector<u8>& outRgba) const {
    const i32 step = std::max(blocksPerPixel, 1);
    const i32 half = mapSize / 2;
    const auto pixelCount = static_cast<std::size_t>(mapSize) * static_cast<std::size_t>(mapSize);

    outRgba.resize(pixelCount * 4U);
    std::vector<i16> heights(pixelCount, static_cast<i16>(-32000));
    std::vector<BlockId> blocks(pixelCount, BlockId::Air);

    // First pass: sample highest loaded block at each pixel (py=0 South/bottom, py=size-1 North/top)
    for (i32 py = 0; py < mapSize; ++py) {
        const i32 wz = centerZ - (py - half) * step;
        for (i32 px = 0; px < mapSize; ++px) {
            const i32 wx = centerX + (px - half) * step;
            const std::size_t idx =
                static_cast<std::size_t>(px) + static_cast<std::size_t>(py) * static_cast<std::size_t>(mapSize);

            const auto hit = sampleTopBlock(wx, wz);
            if (hit.has_value()) {
                blocks[idx] = hit->block;
                heights[idx] = static_cast<i16>(hit->y);
            }
        }
    }

    auto baseColor = [](BlockId id) noexcept -> std::array<u8, 3> {
        switch (id) {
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
        nearMaskDirty_ = true;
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
    nearMaskDirty_ = true;
}

void World::propagateLightIntoNewChunk(ChunkCoord coord) {
    const auto centerIt = slots_.find(coord);
    if (centerIt == slots_.end() || !centerIt->second.data) {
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
    auto results = workers_.drainGenerateResults();
    for (GenerateResult& res : results) {
        const auto it = slots_.find(res.coord);
        if (it == slots_.end()) {
            continue; // Unloaded while generating
        }

        ChunkSlot& slot = it->second;
        if (!slot.genInFlight || res.version != slot.genVersion) {
            continue; // Stale result from a previous load cycle
        }
        slot.genInFlight = false;
        slot.data = std::move(res.chunk);
        slot.meshDirty = true;

        // Flood existing neighbor light (e.g. nearby lamps) into this newly loaded chunk.
        propagateLightIntoNewChunk(res.coord);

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
        nearMaskDirty_ = true;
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
    std::size_t pending = workers_.pendingTaskCount();
    if (pending >= config_.maxPendingWorkerTasks) {
        return;
    }

    u32 dispatched = 0;

    for (const ChunkCoord& offset : streamingOffsets_) {
        if (dispatched >= config_.maxGenDispatchPerFrame ||
            pending >= config_.maxPendingWorkerTasks) {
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
        slot.genVersion = nextGenVersion_++;

        std::shared_ptr<const ColumnMeta> colMeta = getOrCreateColumn(ColumnCoord{coord.x, coord.z});
        workers_.enqueueGenerate(GenerateTask{coord, slot.genVersion, std::move(colMeta)});
        ++dispatched;
        ++pending;
    }
}

void World::remeshUrgentChunks(
    ChunkCoord center,
    entt::registry& registry,
    const Renderer& renderer) {
    std::vector<std::pair<i64, ChunkCoord>> urgent;
    for (const auto& [coord, slot] : slots_) {
        if (slot.urgentMesh && slot.data) {
            urgent.emplace_back(chunkDistSq(coord, center), coord);
        }
    }
    if (urgent.empty()) {
        return;
    }

    const std::size_t limit = std::min<std::size_t>(
        urgent.size(),
        config_.maxUrgentRemeshPerFrame);
    std::partial_sort(
        urgent.begin(),
        urgent.begin() + static_cast<std::ptrdiff_t>(limit),
        urgent.end(),
        [](const auto& a, const auto& b) noexcept { return a.first < b.first; });

    for (std::size_t i = 0; i < limit; ++i) {
        const ChunkCoord coord = urgent[i].second;
        ChunkSlot& slot = slots_.at(coord);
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
    const std::size_t pending = workers_.pendingTaskCount();
    if (pending >= config_.maxPendingWorkerTasks) {
        return;
    }
    const std::size_t availableBudget = config_.maxPendingWorkerTasks - pending;

    std::vector<std::pair<i64, ChunkCoord>> candidates;

    for (const auto& [coord, slot] : slots_) {
        // Urgent chunks are remeshed synchronously on the main thread before this runs;
        // never waste a worker task on them.
        if (slot.data && slot.meshDirty && !slot.meshInFlight && !slot.urgentMesh) {
            candidates.emplace_back(chunkDistSq(coord, center), coord);
        }
    }

    if (candidates.empty()) {
        return;
    }

    const std::size_t limit = std::min<std::size_t>({
        candidates.size(),
        config_.maxMeshDispatchPerFrame,
        availableBudget,
    });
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

void World::updateHorizonLod(ChunkCoord center, entt::registry& registry, Renderer& renderer) {
    // 1. Drain completed LOD results even if toggled off, to keep worker results clean
    auto results = workers_.drainLodResults(config_.maxLodUploadsPerFrame);
    for (GenerateLodResult& res : results) {
        const auto it = lodSlots_.find(res.coord);
        if (it == lodSlots_.end()) {
            continue;
        }
        LodSlot& slot = it->second;
        if (!slot.inFlight || res.version != slot.version) {
            continue;
        }
        slot.inFlight = false;
        slot.ready = true;

        if (res.mesh.empty()) {
            if (slot.entity != entt::null && registry.valid(slot.entity)) {
                registry.destroy(slot.entity);
            }
            slot.entity = entt::null;
            continue;
        }

        LodGpuMesh gpuMesh = renderer.uploadLodMesh(res.mesh);
        if (slot.entity == entt::null || !registry.valid(slot.entity)) {
            slot.entity = registry.create();
            registry.emplace<LodTileTag>(
                slot.entity,
                res.coord,
                static_cast<f32>(config_.minChunkY * kChunkSize),
                static_cast<f32>((config_.maxChunkY + 1) * kChunkSize));
            registry.emplace<LodGpuMesh>(slot.entity, std::move(gpuMesh));
        } else {
            registry.replace<LodGpuMesh>(slot.entity, std::move(gpuMesh));
        }
    }

    if (!config_.enableHorizonLod) {
        return;
    }

    const i32 centerWorldX = center.x * kChunkSize;
    const i32 centerWorldZ = center.z * kChunkSize;
    auto floorDivTile = [](i32 v) noexcept -> i32 {
        const i32 q = v / kLodTileBlocks;
        const i32 r = v % kLodTileBlocks;
        return (r < 0) ? (q - 1) : q;
    };
    const LodCoord centerTile{floorDivTile(centerWorldX), floorDivTile(centerWorldZ)};

    // 2. Unload out-of-range LOD tiles with +1 hysteresis
    const i32 unloadR = config_.lodRadiusTiles + 1;
    for (auto it = lodSlots_.begin(); it != lodSlots_.end();) {
        const LodCoord c = it->first;
        if (std::abs(c.x - centerTile.x) > unloadR || std::abs(c.z - centerTile.z) > unloadR) {
            if (it->second.entity != entt::null && registry.valid(it->second.entity)) {
                registry.destroy(it->second.entity);
            }
            it = lodSlots_.erase(it);
        } else {
            ++it;
        }
    }

    // 3. Dispatch new LOD tile builds respecting worker backpressure
    std::size_t pending = workers_.pendingTaskCount();
    u32 dispatched = 0;
    for (const LodCoord& off : lodOffsets_) {
        if (dispatched >= config_.maxLodDispatchPerFrame ||
            pending >= config_.maxPendingWorkerTasks) {
            break;
        }
        const LodCoord coord{centerTile.x + off.x, centerTile.z + off.z};
        if (lodSlots_.contains(coord)) {
            continue;
        }
        LodSlot& slot = lodSlots_[coord];
        slot.inFlight = true;
        slot.version = nextLodVersion_++;
        workers_.enqueueLod(GenerateLodTask{coord, slot.version});
        ++dispatched;
        ++pending;
    }
}

void World::updateNearMask(ChunkCoord center, Renderer& renderer) {
    const i32 originX = center.x - kNearMaskSize / 2;
    const i32 originZ = center.z - kNearMaskSize / 2;

    if (!nearMaskDirty_ && originX == lastMaskOriginX_ && originZ == lastMaskOriginZ_) {
        return;
    }

    std::fill(nearMaskPixels_.begin(), nearMaskPixels_.end(), u8{0});
    const i32 waterLevel = generator_->config().waterLevel;

    for (const auto& [colCoord, colMeta] : columns_) {
        const i32 mx = colCoord.x - originX;
        const i32 mz = colCoord.z - originZ;
        if (mx < 0 || mz < 0 || mx >= kNearMaskSize || mz >= kNearMaskSize) {
            continue;
        }

        const i32 surfMinCY = std::max(
            config_.minChunkY,
            floorDivChunk(static_cast<i32>(colMeta->minSurfaceHeight) - 8));
        const i32 surfMaxCY = std::min(
            config_.maxChunkY,
            floorDivChunk(std::max(static_cast<i32>(colMeta->maxPossibleSolidY), waterLevel)));

        bool allSurfaceMeshed = true;
        for (i32 cy = surfMinCY; cy <= surfMaxCY; ++cy) {
            const auto slIt = slots_.find(ChunkCoord{colCoord.x, cy, colCoord.z});
            if (slIt == slots_.end() || !slIt->second.data ||
                slIt->second.meshDirty || slIt->second.meshInFlight || slIt->second.urgentMesh) {
                allSurfaceMeshed = false;
                break;
            }
        }

        if (allSurfaceMeshed) {
            nearMaskPixels_[static_cast<std::size_t>(mx) +
                            static_cast<std::size_t>(mz) * static_cast<std::size_t>(kNearMaskSize)] = 255U;
        }
    }

    renderer.updateNearMaskTexture(originX, originZ, kNearMaskSize, nearMaskPixels_.data());
    lastMaskOriginX_ = originX;
    lastMaskOriginZ_ = originZ;
    nearMaskDirty_ = false;
}

WorldStats World::update(
    const glm::vec3& cameraPos,
    entt::registry& registry,
    Renderer& renderer) {
    const ChunkCoord center = worldToChunkCoord(cameraPos.x, cameraPos.y, cameraPos.z);

    drainGeneratedChunks();
    unloadOutOfRangeChunks(center, registry);
    dispatchGenerationTasks(center);
    remeshUrgentChunks(center, registry, renderer);
    dispatchMeshTasks(center);
    uploadReadyMeshes(registry, renderer);
    updateHorizonLod(center, registry, renderer);
    updateNearMask(center, renderer);

    WorldStats stats{};
    stats.cachedColumns = static_cast<u32>(columns_.size());
    stats.loadedLodTiles = static_cast<u32>(lodSlots_.size());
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
