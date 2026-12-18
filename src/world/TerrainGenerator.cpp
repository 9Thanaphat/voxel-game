#include "world/TerrainGenerator.hpp"
#include "world/VoxelLight.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace voxel {

TerrainGenerator::TerrainGenerator(const TerrainConfig& config)
    : config_(config) {
    surfaceNoise_.SetSeed(config_.seed);
    surfaceNoise_.SetNoiseType(FastNoiseLite::NoiseType_OpenSimplex2);
    surfaceNoise_.SetFractalType(FastNoiseLite::FractalType_FBm);
    surfaceNoise_.SetFractalOctaves(4);
    surfaceNoise_.SetFractalLacunarity(2.0f);
    surfaceNoise_.SetFractalGain(0.5f);
    surfaceNoise_.SetFrequency(0.008f);

    detailNoise_.SetSeed(config_.seed + 1013);
    detailNoise_.SetNoiseType(FastNoiseLite::NoiseType_OpenSimplex2);
    detailNoise_.SetFrequency(0.03f);

    caveNoise_.SetSeed(config_.seed + 4099);
    caveNoise_.SetNoiseType(FastNoiseLite::NoiseType_OpenSimplex2);
    caveNoise_.SetFractalType(FastNoiseLite::FractalType_FBm);
    caveNoise_.SetFractalOctaves(2);
    caveNoise_.SetFrequency(0.032f);
}

std::shared_ptr<const ColumnMeta> TerrainGenerator::generateColumn(ColumnCoord coord) const {
    auto meta = std::make_shared<ColumnMeta>();
    meta->coord = coord;

    i16 minH = std::numeric_limits<i16>::max();
    i16 maxH = std::numeric_limits<i16>::min();

    const i32 minAllowedY = config_.minChunkY * kChunkSize + 8;
    const i32 maxAllowedY = (config_.maxChunkY + 1) * kChunkSize - 4;

    for (i32 lz = 0; lz < kChunkSize; ++lz) {
        for (i32 lx = 0; lx < kChunkSize; ++lx) {
            const f32 wx = static_cast<f32>(coord.x * kChunkSize + lx);
            const f32 wz = static_cast<f32>(coord.z * kChunkSize + lz);

            const f32 broad = surfaceNoise_.GetNoise(wx, wz);
            const f32 detail = detailNoise_.GetNoise(wx, wz);

            const f32 rawHeight = 12.0f + broad * 22.0f + detail * 3.0f;
            const i32 clamped = std::clamp(
                static_cast<i32>(std::floor(rawHeight)),
                minAllowedY,
                maxAllowedY);

            const auto h = static_cast<i16>(clamped);
            meta->surfaceHeight[ColumnMeta::index(lx, lz)] = h;
            minH = std::min(minH, h);
            maxH = std::max(maxH, h);
        }
    }

    meta->minSurfaceHeight = minH;
    meta->maxSurfaceHeight = maxH;
    return meta;
}

std::shared_ptr<const Chunk> TerrainGenerator::generateChunk(
    ChunkCoord coord,
    const ColumnMeta& column) const {
    const i32 chunkMinY = coord.y * kChunkSize;
    const i32 worldMinY = config_.minChunkY * kChunkSize;

    // Fast path: entirely above highest terrain and water -> uniform Air + full Skylight (zero heap alloc)
    if (chunkMinY > static_cast<i32>(column.maxSurfaceHeight) &&
        chunkMinY > config_.waterLevel) {
        return std::make_shared<const Chunk>(coord, BlockId::Air, packLight(0, 0, 0, 15));
    }

    auto chunk = std::make_shared<Chunk>(coord, BlockId::Air);

    for (i32 lx = 0; lx < kChunkSize; ++lx) {
        for (i32 lz = 0; lz < kChunkSize; ++lz) {
            const i32 surfaceY = static_cast<i32>(column.heightAt(lx, lz));
            const f32 wx = static_cast<f32>(coord.x * kChunkSize + lx);
            const f32 wz = static_cast<f32>(coord.z * kChunkSize + lz);

            for (i32 ly = 0; ly < kChunkSize; ++ly) {
                const i32 wy = chunkMinY + ly;
                BlockId id = BlockId::Air;

                if (wy > surfaceY) {
                    if (wy <= config_.waterLevel) {
                        id = BlockId::Water;
                    }
                } else {
                    // Solid floor boundary at the very bottom of the world
                    const bool nearFloor = (wy <= worldMinY + 2);
                    const bool inCaveZone = (!nearFloor) && (wy < surfaceY - 3);

                    bool carvedByCave = false;
                    if (inCaveZone) {
                        const f32 fy = static_cast<f32>(wy) * 1.35f;
                        const f32 caveVal = caveNoise_.GetNoise(wx, fy, wz);
                        carvedByCave = (caveVal > 0.38f);
                    }

                    if (!carvedByCave) {
                        if (wy == surfaceY) {
                            if (wy <= config_.waterLevel + 1) {
                                id = BlockId::Sand;
                            } else if (wy >= config_.snowLevel) {
                                id = BlockId::Snow;
                            } else {
                                id = BlockId::Grass;
                            }
                        } else if (wy >= surfaceY - 3) {
                            id = (surfaceY <= config_.waterLevel + 1) ? BlockId::Sand : BlockId::Dirt;
                        } else {
                            id = BlockId::Stone;
                        }
                    }
                }

                chunk->set(lx, ly, lz, id);
            }
        }
    }

    initChunkLight(*chunk, column, config_.waterLevel);
    chunk->compact();
    return chunk;
}

} // namespace voxel
