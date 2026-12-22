#include "world/World.hpp"
#include "ecs/Components.hpp"
#include "world/HeightmapMesher.hpp"
#include "world/VoxelLight.hpp"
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
                if (hOpt.has_value()) {
                    const f32 h = *hOpt;
                    heights[idx] = static_cast<i16>(std::floor(h));
                    const f32 waterY = waterLevelY();
                    if (h < waterY) {
                        blocks[idx] = BlockId::Water;
                    } else if (h < waterY + 2.0f) {
                        blocks[idx] = BlockId::Sand;
                    } else if (h >= static_cast<f32>(snowLevel()) - 4.0f) {
                        blocks[idx] = BlockId::Snow;
                    } else {
                        blocks[idx] = BlockId::Grass;
                    }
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

    const std::size_t limit = std::min<std::size_t>(
        urgentScratch_.size(),
        config_.maxUrgentRemeshPerFrame);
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
        const ChunkMeshData cpuMesh = buildChunkMesh(neighborhood);
        applyUploadedMesh(coord, slot, cpuMesh, registry, renderer);
    }
}

void World::dispatchMeshTasks(ChunkCoord center, const glm::vec3& cameraForward) {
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
    if (!isHeightmapMode()) {
        return false;
    }
    const ColumnCoord col{
        floorDivChunk(static_cast<i32>(std::floor(wx))),
        floorDivChunk(static_cast<i32>(std::floor(wz))),
    };
    const auto it = heightmapSlots_.find(col);
    return it != heightmapSlots_.end() && it->second.data != nullptr;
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
        } else if (lx >= kTerrainSamplesPerSide) {
            dx = 1;
            nlx = lx - kChunkSize;
        }
        if (lz < 0) {
            dz = -1;
            nlz = kChunkSize + lz;
        } else if (lz >= kTerrainSamplesPerSide) {
            dz = 1;
            nlz = lz - kChunkSize;
        }
        const auto nbIt = heightmapSlots_.find(ColumnCoord{colCoord.x + dx, colCoord.z + dz});
        if (nbIt == heightmapSlots_.end() || !nbIt->second.data) {
            return std::nullopt;
        }
        return nbIt->second.data->at(nlx, nlz).height;
    };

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
            for (const glm::vec3& existing : tag.springHeads) {
                const f32 dx = existing.x - wPos.x;
                const f32 dz = existing.z - wPos.z;
                if (dx * dx + dz * dz < 6.0f) {
                    tooClose = true;
                    break;
                }
            }
            if (!tooClose) {
                tag.springHeads.push_back(wPos);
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

void World::stepDynamicWater(
    f32 dt,
    entt::registry& registry,
    const Renderer& renderer,
    const std::unordered_map<BuildCellKey, BuildPieceData, BuildCellKeyHash>& buildPieces) {
    if (!isHeightmapMode() || activeWaterCols_.empty()) {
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
        // Trim to the 9x9 window around the first active column
        const ColumnCoord anchor = *activeWaterCols_.begin();
        minCx = anchor.x - 4;
        maxCx = anchor.x + 4;
        minCz = anchor.z - 4;
        maxCz = anchor.z + 4;
    }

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

    // Walls are vertical hydraulic barriers. Project each intact wall onto the matching
    // X/Z pipe edges; the solver lets water pass once its surface rises above the crest.
    for (const auto& [key, piece] : buildPieces) {
        if (key.type != BuildPieceType::Wall || piece.volume.solidCount <= 0) continue;
        const f32 c = std::cos(piece.yawRad);
        const f32 s = std::sin(piece.yawRad);
        const bool normalAlongX = std::abs(s) > 0.7f;
        const f32 crestY = piece.worldCenter.y + static_cast<f32>(piece.volume.sizeY) * kBuildVoxelSize;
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
                    // Water pipe edges sit halfway between integer terrain samples;
                    // include that half-cell offset when matching a snapped wall plane.
                    if (std::abs(along) <= 2.05f && std::abs(across) <= 0.55f) {
                        f32& edge = barriers.xEdges[static_cast<std::size_t>(x + z * (gridW - 1))];
                        edge = std::max(edge, crestY);
                    }
                } else if (!normalAlongX && z + 1 < gridH) {
                    const f32 wx = static_cast<f32>(baseX + x);
                    const f32 wz = static_cast<f32>(baseZ) + static_cast<f32>(z) + 0.5f;
                    const f32 dx = wx - piece.worldCenter.x;
                    const f32 dz = wz - piece.worldCenter.z;
                    const f32 along = c * dx + s * dz;
                    const f32 across = -s * dx + c * dz;
                    if (std::abs(along) <= 2.05f && std::abs(across) <= 0.55f) {
                        f32& edge = barriers.zEdges[static_cast<std::size_t>(x + z * gridW)];
                        edge = std::max(edge, crestY);
                    }
                }
            }
        }
    }

    // 1. Gather current heightmap + pipe water state into contiguous solve grid
    for (i32 cz = minCz; cz <= maxCz; ++cz) {
        for (i32 cx = minCx; cx <= maxCx; ++cx) {
            const auto it = heightmapSlots_.find(ColumnCoord{cx, cz});
            if (it == heightmapSlots_.end() || !it->second.data) {
                continue;
            }
            const i32 ox = (cx - minCx) * kChunkSize;
            const i32 oz = (cz - minCz) * kChunkSize;
            for (i32 lz = 0; lz < kTerrainSamplesPerSide; ++lz) {
                for (i32 lx = 0; lx < kTerrainSamplesPerSide; ++lx) {
                    const std::size_t gIdx =
                        static_cast<std::size_t>((ox + lx) + (oz + lz) * gridW);
                    grid[gIdx] = it->second.data->at(lx, lz);
                    loaded[gIdx] = true;
                }
            }
        }
    }

    // 2. Run Mei et al. (2007) Virtual-Pipe Shallow-Water Solver
    const f32 seaY = waterLevelY();
    PipeWaterParams params{};
    bool anyMoved = false;
    for (i32 s = 0; s < steps; ++s) {
        if (stepPipeWaterGrid(grid, gridW, gridH, kFixedStep, seaY, params, &barriers)) {
            anyMoved = true;
        }
    }

    // 3. Scatter updated depth, flux, and velocity back into loaded chunks & remesh changed ones
    std::unordered_set<ColumnCoord, ColumnCoordHash> dirtyCols;
    std::unordered_set<ColumnCoord, ColumnCoordHash> nextActive;
    for (i32 cz = minCz; cz <= maxCz; ++cz) {
        for (i32 cx = minCx; cx <= maxCx; ++cx) {
            const ColumnCoord col{cx, cz};
            const auto it = heightmapSlots_.find(col);
            if (it == heightmapSlots_.end() || !it->second.data) {
                continue;
            }
            const i32 ox = (cx - minCx) * kChunkSize;
            const i32 oz = (cz - minCz) * kChunkSize;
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
                        std::abs(updated.flowVel.y - dst.flowVel.y) > 0.04f) {
                        colChanged = true;
                    }
                    if (updated.isSpring ||
                        std::abs(updated.waterDepth - dst.waterDepth) > 0.002f ||
                        (std::abs(updated.flowVel.x) + std::abs(updated.flowVel.y)) > 0.06f) {
                        colActive = true;
                    }
                    dst.waterDepth = updated.waterDepth;
                    dst.fluxL = updated.fluxL;
                    dst.fluxR = updated.fluxR;
                    dst.fluxD = updated.fluxD;
                    dst.fluxU = updated.fluxU;
                    dst.flowVel = updated.flowVel;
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
            // Expose rich topsoil Dirt immediately on shallow edits (0..~3m), and ramp smoothly
            // toward deep rock only past ~3.5m of excavation.
            const f32 depthDirt = std::clamp(std::abs(newDelta) / 4.2f, 0.0f, 1.0f);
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
                        if (rInf.inChannel) {
                            // Seed real physical water depth on the pipe solver!
                            // Digging beside this river immediately spills real water into your trench.
                            vs.waterDepth = std::clamp(rInf.waterSurfaceY - carved, 0.0f, 1.4f);
                            colHasWater = true;
                        }
                    }

                    // Keep sea ownership tied to the generated, pre-terraform
                    // terrain. Lowering dry land below sea level does not make
                    // that column an infinite water source.
                    hm->at(lx, lz).isOceanSource =
                        hm->at(lx, lz).baseHeight < waterLevelY();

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
    constexpr u32 kMaxUploadPerFrame = 24;
    for (const ColumnCoord& offset : columnOffsets_) {
        if (uploaded >= kMaxUploadPerFrame) {
            break;
        }
        const ColumnCoord colCoord{center.x + offset.x, center.z + offset.z};
        const auto it = heightmapSlots_.find(colCoord);
        if (it == heightmapSlots_.end() || !it->second.meshDirty || !it->second.data) {
            continue;
        }
        remeshHeightmapSlot(colCoord, it->second, registry, renderer);
        ++uploaded;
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
