#include "world/MineDualHeightmap.hpp"

#include <FastNoiseLite.h>
#include <glm/geometric.hpp>

#include <algorithm>
#include <cmath>

namespace voxel {

void MineDualHeightmapChunk::recomputeBounds() noexcept {
    f32 lo = cells_[0].floorY;
    f32 hi = std::max(cells_[0].floorY, cells_[0].ceilingY);
    for (const DualHeightCell& c : cells_) {
        lo = std::min(lo, c.floorY);
        hi = std::max(hi, std::max(c.floorY, c.ceilingY));
    }
    minY_ = lo - 0.5f;
    maxY_ = hi + 0.5f;
}

std::unique_ptr<MineDualHeightmapChunk> generateMineDualHeightmapChunk(
    ColumnCoord coord,
    i32 seed,
    i32 floorLevel) {
    auto chunk = std::make_unique<MineDualHeightmapChunk>(coord);
    const i32 baseX = coord.x * kChunkSize;
    const i32 baseZ = coord.z * kChunkSize;

    const i32 layerSeed = seed + std::max(floorLevel, 1) * 7919;

    // Core Keeper-style solid-first cavern pockets & secret chambers
    FastNoiseLite pocketNoise;
    pocketNoise.SetSeed(layerSeed);
    pocketNoise.SetNoiseType(FastNoiseLite::NoiseType_OpenSimplex2);
    pocketNoise.SetFractalType(FastNoiseLite::FractalType_FBm);
    pocketNoise.SetFractalOctaves(3);
    pocketNoise.SetFrequency(0.036f);

    FastNoiseLite fissureNoise;
    fissureNoise.SetSeed(layerSeed + 104729);
    fissureNoise.SetNoiseType(FastNoiseLite::NoiseType_OpenSimplex2);
    fissureNoise.SetFractalType(FastNoiseLite::FractalType_Ridged);
    fissureNoise.SetFractalOctaves(2);
    fissureNoise.SetFrequency(0.022f);

    FastNoiseLite floorNoise;
    floorNoise.SetSeed(layerSeed + 31337);
    floorNoise.SetNoiseType(FastNoiseLite::NoiseType_OpenSimplex2);
    floorNoise.SetFractalType(FastNoiseLite::FractalType_FBm);
    floorNoise.SetFractalOctaves(2);
    floorNoise.SetFrequency(0.040f);

    FastNoiseLite oreNoise;
    oreNoise.SetSeed(layerSeed + 54321);
    oreNoise.SetNoiseType(FastNoiseLite::NoiseType_OpenSimplex2);
    oreNoise.SetFrequency(0.115f);

    const MineBiome floorBiome = mineBiomeForFloor(floorLevel);
    const u8 baseHp = mineBiomeBaseWallHp(floorBiome);

    for (i32 lz = 0; lz < kTerrainSamplesPerSide; ++lz) {
        for (i32 lx = 0; lx < kTerrainSamplesPerSide; ++lx) {
            const f32 wx = static_cast<f32>(baseX + lx);
            const f32 wz = static_cast<f32>(baseZ + lz);

            const f32 pocket = pocketNoise.GetNoise(wx, wz);
            const f32 fissure = fissureNoise.GetNoise(wx, wz);
            const f32 fOff = floorNoise.GetNoise(wx, wz);

            // Uniform floor biome: ~78% solid carvable walls, ~22% hidden natural cave pockets
            const f32 pocketOpen = std::clamp((pocket - 0.30f) / 0.38f, 0.0f, 1.0f);
            const f32 fissureOpen = std::clamp((fissure - 0.78f) / 0.20f, 0.0f, 1.0f) * 0.80f;
            const f32 openness = std::max(pocketOpen, fissureOpen);

            const f32 floorY = kMineBaseFloorY + fOff * 0.85f;
            const bool isOpen = openness >= 0.08f;
            const f32 archHeight = isOpen ? (3.4f + openness * 3.8f) : 0.0f;
            const f32 ceilingY = floorY + archHeight;

            const u8 wallHp = isOpen ? 0U : baseHp;

            // Clumped glowing ore veins embedded in walls (sparse on Layer 1, richer on deeper layers)
            u8 oreType = 0;
            const f32 ore = oreNoise.GetNoise(wx, wz);
            const f32 oreThreshold = (floorBiome == MineBiome::DirtCavern)
                ? 0.48f
                : ((floorBiome == MineBiome::DeepBasalt) ? 0.36f : 0.42f);
            if (!isOpen && ore > oreThreshold) {
                switch (floorBiome) {
                    case MineBiome::DirtCavern:
                        oreType = (ore > 0.74f) ? 2U : 1U; // Mostly Copper + rare Iron pockets
                        break;
                    case MineBiome::ClayRuins:
                        oreType = (ore > 0.54f) ? 2U : 1U; // Iron + Copper
                        break;
                    case MineBiome::CrystalCavern:
                        oreType = (ore > 0.56f) ? 3U : 2U; // Gold/Crystal + Iron
                        break;
                    case MineBiome::DeepBasalt:
                        oreType = (ore > 0.48f) ? 3U : 2U; // Rich Gold/Crystal + Iron
                        break;
                }
            }

            DualHeightCell cell{};
            cell.floorY = floorY;
            cell.ceilingY = ceilingY;
            cell.biome = static_cast<u8>(floorBiome);
            cell.oreType = oreType;
            cell.wallHp = wallHp;
            cell.maxWallHp = isOpen ? 0U : baseHp;
            chunk->at(lx, lz) = cell;
        }
    }

    chunk->recomputeBounds();
    return chunk;
}

TerrainMeshData buildMineDualHeightmapMesh(const MineDualHeightmapChunk& chunk) {
    TerrainMeshData mesh;
    constexpr i32 kN = kTerrainSamplesPerSide;
    mesh.vertices.reserve(static_cast<std::size_t>(kN * kN * 2));
    mesh.indices.reserve(static_cast<std::size_t>(kChunkSize * kChunkSize * 12));

    auto floorAt = [&chunk](i32 x, i32 z) noexcept -> f32 {
        return chunk.at(std::clamp(x, 0, kChunkSize), std::clamp(z, 0, kChunkSize)).floorY;
    };
    auto ceilAt = [&chunk](i32 x, i32 z) noexcept -> f32 {
        return chunk.at(std::clamp(x, 0, kChunkSize), std::clamp(z, 0, kChunkSize)).ceilingY;
    };

    for (i32 lz = 0; lz < kN; ++lz) {
        for (i32 lx = 0; lx < kN; ++lx) {
            const DualHeightCell& c = chunk.at(lx, lz);
            const f32 hL = floorAt(lx - 1, lz), hR = floorAt(lx + 1, lz);
            const f32 hD = floorAt(lx, lz - 1), hU = floorAt(lx, lz + 1);
            const glm::vec3 n = glm::normalize(glm::vec3{-(hR - hL) * 0.5f, 1.0f, -(hU - hD) * 0.5f});
            mesh.vertices.push_back(TerrainVertex{
                glm::vec3{static_cast<f32>(lx), c.floorY, static_cast<f32>(lz)},
                n,
                static_cast<f32>(c.biome) / 3.0f,
                static_cast<f32>(c.oreType),
                glm::vec2{c.floorY, c.damageFraction()},
            });
        }
    }

    const u32 ceilOffset = static_cast<u32>(kN * kN);
    for (i32 lz = 0; lz < kN; ++lz) {
        for (i32 lx = 0; lx < kN; ++lx) {
            const DualHeightCell& c = chunk.at(lx, lz);
            const f32 hL = ceilAt(lx - 1, lz), hR = ceilAt(lx + 1, lz);
            const f32 hD = ceilAt(lx, lz - 1), hU = ceilAt(lx, lz + 1);
            const glm::vec3 n = glm::normalize(glm::vec3{(hR - hL) * 0.5f, -1.0f, (hU - hD) * 0.5f});
            mesh.vertices.push_back(TerrainVertex{
                glm::vec3{static_cast<f32>(lx), c.ceilingY, static_cast<f32>(lz)},
                n,
                static_cast<f32>(c.biome) / 3.0f,
                static_cast<f32>(c.oreType),
                glm::vec2{c.floorY, c.damageFraction()},
            });
        }
    }

    auto vIdx = [](i32 x, i32 z) noexcept -> u32 { return static_cast<u32>(x + z * kN); };
    for (i32 z = 0; z < kChunkSize; ++z) {
        for (i32 x = 0; x < kChunkSize; ++x) {
            const f32 c00 = chunk.at(x, z).clearance();
            const f32 c01 = chunk.at(x, z + 1).clearance();
            const f32 c11 = chunk.at(x + 1, z + 1).clearance();
            const f32 c10 = chunk.at(x + 1, z).clearance();
            if (std::max({c00, c01, c11, c10}) <= 0.01f) {
                continue;
            }
            const u32 f00 = vIdx(x, z), f01 = vIdx(x, z + 1), f11 = vIdx(x + 1, z + 1), f10 = vIdx(x + 1, z);
            if (chooseTerrainQuadFlip(chunk.at(x, z).floorY, chunk.at(x, z + 1).floorY,
                                      chunk.at(x + 1, z + 1).floorY, chunk.at(x + 1, z).floorY)) {
                mesh.indices.push_back(f00); mesh.indices.push_back(f01); mesh.indices.push_back(f10);
                mesh.indices.push_back(f10); mesh.indices.push_back(f01); mesh.indices.push_back(f11);
            } else {
                mesh.indices.push_back(f00); mesh.indices.push_back(f01); mesh.indices.push_back(f11);
                mesh.indices.push_back(f00); mesh.indices.push_back(f11); mesh.indices.push_back(f10);
            }

            const u32 r00 = ceilOffset + f00, r01 = ceilOffset + f01;
            const u32 r11 = ceilOffset + f11, r10 = ceilOffset + f10;
            if (chooseTerrainQuadFlip(chunk.at(x, z).ceilingY, chunk.at(x, z + 1).ceilingY,
                                      chunk.at(x + 1, z + 1).ceilingY, chunk.at(x + 1, z).ceilingY)) {
                mesh.indices.push_back(r00); mesh.indices.push_back(r10); mesh.indices.push_back(r01);
                mesh.indices.push_back(r10); mesh.indices.push_back(r11); mesh.indices.push_back(r01);
            } else {
                mesh.indices.push_back(r00); mesh.indices.push_back(r11); mesh.indices.push_back(r01);
                mesh.indices.push_back(r00); mesh.indices.push_back(r10); mesh.indices.push_back(r11);
            }
        }
    }

    return mesh;
}

} // namespace voxel
