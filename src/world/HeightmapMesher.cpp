#include "world/HeightmapMesher.hpp"

#include <glm/geometric.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <utility>

namespace voxel {

TerrainMeshData buildHeightmapMesh(
    const HeightmapChunk& chunk,
    f32 waterLevelY,
    const TerrainSampleGetter& sampleNeighborHeight,
    i32 meshCellSize,
    bool growGrass) {
    const i32 spacing = std::clamp(meshCellSize, 1, kChunkSize);
    const i32 cellsPerAxis = (kChunkSize + spacing - 1) / spacing;
    const i32 gridSide = cellsPerAxis + 1;
    TerrainMeshData mesh;
    mesh.vertices.reserve(static_cast<std::size_t>(gridSide * gridSide));
    mesh.indices.reserve(static_cast<std::size_t>(cellsPerAxis * cellsPerAxis * 6));

    auto heightAt = [&chunk, &sampleNeighborHeight](i32 lx, i32 lz) -> f32 {
        if (lx >= 0 && lx < kTerrainSamplesPerSide &&
            lz >= 0 && lz < kTerrainSamplesPerSide) {
            return chunk.at(lx, lz).height;
        }
        if (sampleNeighborHeight) {
            if (const auto h = sampleNeighborHeight(lx, lz); h.has_value()) {
                return *h;
            }
        }
        const i32 cx = std::clamp(lx, 0, kChunkSize);
        const i32 cz = std::clamp(lz, 0, kChunkSize);
        return chunk.at(cx, cz).height;
    };

    auto gridCoord = [spacing](i32 index) noexcept {
        return std::min(index * spacing, kChunkSize);
    };
    auto vertexIndex = [gridSide](i32 x, i32 z) noexcept {
        return static_cast<u32>(x + z * gridSide);
    };

    // Smooth heightmap mesh sampled at a configurable spacing (1..16m).
    for (i32 gz = 0; gz < gridSide; ++gz) {
        for (i32 gx = 0; gx < gridSide; ++gx) {
            const i32 lx = gridCoord(gx);
            const i32 lz = gridCoord(gz);
            const TerrainVertexSample& s = chunk.at(lx, lz);
            const f32 hL = heightAt(lx - 1, lz);
            const f32 hR = heightAt(lx + 1, lz);
            const f32 hD = heightAt(lx, lz - 1);
            const f32 hU = heightAt(lx, lz + 1);
            const glm::vec3 normal = glm::normalize(glm::vec3{
                -(hR - hL) * 0.5f,
                1.0f,
                -(hU - hD) * 0.5f,
            });

            // Canonical shared-edge stitching: positive chunk borders snap to the neighbor's
            // lx=0 / lz=0 sample whenever loaded, guaranteeing zero vertical step across chunks!
            f32 vy = s.height;
            if (sampleNeighborHeight && (lx == kChunkSize || lz == kChunkSize)) {
                if (const auto nbH = sampleNeighborHeight(lx, lz); nbH.has_value()) {
                    vy = *nbH;
                }
            }

            mesh.vertices.push_back(TerrainVertex{
                glm::vec3{static_cast<f32>(lx), vy, static_cast<f32>(lz)},
                normal,
                s.paintDirt,
                std::max(0.0f, waterLevelY - vy),
                glm::vec2{vy, s.moisture},
                glm::vec2{s.temperature, s.moisture},
            });
        }
    }

    // 2. Triangles matching HeightmapChunk::sampleLocalTriangleHeight (CCW upward winding)
    bool hasWater = false;
    for (i32 gz = 0; gz < cellsPerAxis; ++gz) {
        for (i32 gx = 0; gx < cellsPerAxis; ++gx) {
            const u32 i00 = vertexIndex(gx, gz);
            const u32 i01 = vertexIndex(gx, gz + 1);
            const u32 i11 = vertexIndex(gx + 1, gz + 1);
            const u32 i10 = vertexIndex(gx + 1, gz);

            const f32 h00 = mesh.vertices[i00].position.y;
            const f32 h01 = mesh.vertices[i01].position.y;
            const f32 h11 = mesh.vertices[i11].position.y;
            const f32 h10 = mesh.vertices[i10].position.y;

            if (std::min({h00, h01, h11, h10}) < waterLevelY) {
                hasWater = true;
            }

            if (chooseTerrainQuadFlip(h00, h01, h11, h10)) {
                // Split along (0,1) -- (1,0)
                mesh.indices.push_back(i00);
                mesh.indices.push_back(i01);
                mesh.indices.push_back(i10);

                mesh.indices.push_back(i10);
                mesh.indices.push_back(i01);
                mesh.indices.push_back(i11);
            } else {
                // Split along (0,0) -- (1,1)
                mesh.indices.push_back(i00);
                mesh.indices.push_back(i01);
                mesh.indices.push_back(i11);

                mesh.indices.push_back(i00);
                mesh.indices.push_back(i11);
                mesh.indices.push_back(i10);
            }
        }
    }

    // 3. Smooth, shared-vertex water surface grid (ocean + dynamic trench/spring flowing water)
    {
        constexpr i32 kN = kTerrainSamplesPerSide;
        std::array<f32, kTerrainSampleCount> rawSurf{};
        std::array<f32, kTerrainSampleCount> depthGrid{};
        std::array<bool, kTerrainSampleCount> isWet{};
        bool anyWet = false;

        for (i32 lz = 0; lz < kN; ++lz) {
            for (i32 lx = 0; lx < kN; ++lx) {
                const auto idx = static_cast<std::size_t>(HeightmapChunk::index(lx, lz));
                const TerrainVertexSample& s = chunk.at(lx, lz);
                const f32 seaDepth = s.isOceanSource
                    ? std::max(0.0f, waterLevelY - s.height)
                    : 0.0f;
                const f32 d = std::max(s.waterDepth, seaDepth);
                depthGrid[idx] = d;

                const bool wetDyn = (s.waterDepth > 0.008f);
                const bool wetSea = s.isOceanSource && (s.height < waterLevelY);
                if (wetDyn || wetSea) {
                    const f32 dynY = wetDyn ? (s.height + s.waterDepth) : -1e9f;
                    const f32 seaY = wetSea ? waterLevelY : -1e9f;
                    rawSurf[idx] = std::max(dynY, seaY);
                    isWet[idx] = true;
                    anyWet = true;
                } else {
                    rawSurf[idx] = s.height;
                    isWet[idx] = false;
                }
            }
        }

        if (anyWet) {
            // Light 2-pass visual smoothing over interior wet dynamic-water heights (keeps ocean flat
            // AND pins chunk borders lx==0/16, lz==0/16 to rawSurf so adjacent chunks are 100% watertight!).
            std::array<f32, kTerrainSampleCount> smoothSurf = rawSurf;
            for (int pass = 0; pass < 2; ++pass) {
                const std::array<f32, kTerrainSampleCount> prev = smoothSurf;
                for (i32 lz = 1; lz < kN - 1; ++lz) {
                    for (i32 lx = 1; lx < kN - 1; ++lx) {
                        const auto idx = static_cast<std::size_t>(HeightmapChunk::index(lx, lz));
                        if (!isWet[idx]) {
                            continue;
                        }
                        const TerrainVertexSample& s = chunk.at(lx, lz);
                        if (s.waterDepth <= 0.008f && s.isOceanSource && s.height < waterLevelY) {
                            // Pure flat sea-level ocean
                            smoothSurf[idx] = waterLevelY;
                            continue;
                        }
                        f32 sum = prev[idx] * 2.0f;
                        f32 wSum = 2.0f;
                        constexpr std::array<std::pair<i32, i32>, 4> kNbr = {{
                            {-1, 0}, {1, 0}, {0, -1}, {0, 1},
                        }};
                        for (const auto& [ox, oz] : kNbr) {
                            const i32 nx = lx + ox;
                            const i32 nz = lz + oz;
                            const auto nIdx = static_cast<std::size_t>(HeightmapChunk::index(nx, nz));
                            if (isWet[nIdx]) {
                                sum += prev[nIdx];
                                wSum += 1.0f;
                            }
                        }
                        smoothSurf[idx] = sum / wSum;
                    }
                }
            }

            // Compute a single canonical Y for every dry shoreline vertex (no per-quad cracks!)
            // Keep chunk borders pinned to terrain height so neighboring chunks match bit-for-bit.
            std::array<f32, kTerrainSampleCount> finalSurf = smoothSurf;
            for (i32 lz = 1; lz < kN - 1; ++lz) {
                for (i32 lx = 1; lx < kN - 1; ++lx) {
                    const auto idx = static_cast<std::size_t>(HeightmapChunk::index(lx, lz));
                    if (isWet[idx]) {
                        continue;
                    }
                    f32 sum = 0.0f;
                    f32 cnt = 0.0f;
                    for (i32 oz = -1; oz <= 1; ++oz) {
                        for (i32 ox = -1; ox <= 1; ++ox) {
                            if (ox == 0 && oz == 0) {
                                continue;
                            }
                            const auto nIdx = static_cast<std::size_t>(HeightmapChunk::index(lx + ox, lz + oz));
                            if (isWet[nIdx]) {
                                sum += smoothSurf[nIdx];
                                cnt += 1.0f;
                            }
                        }
                    }
                    if (cnt > 0.0f) {
                        const f32 bankTarget = sum / cnt;
                        // Keep shoreline slightly above raw terrain so thin sheets stay connected across bumps
                        finalSurf[idx] = std::min(bankTarget, chunk.at(lx, lz).height + 0.05f);
                    }
                }
            }

            // Compute smooth continuous normals from the unified water surface grid
            auto sampleSurf = [&](i32 lx, i32 lz) -> f32 {
                const i32 cx = std::clamp(lx, 0, kChunkSize);
                const i32 cz = std::clamp(lz, 0, kChunkSize);
                return finalSurf[static_cast<std::size_t>(HeightmapChunk::index(cx, cz))];
            };

            std::array<u32, kTerrainSampleCount> remap{};
            remap.fill(UINT32_MAX);
            auto emitWaterVert = [&](i32 lx, i32 lz) -> u32 {
                const auto idx = static_cast<std::size_t>(HeightmapChunk::index(lx, lz));
                if (remap[idx] != UINT32_MAX) {
                    return remap[idx];
                }
                const f32 hL = sampleSurf(lx - 1, lz);
                const f32 hR = sampleSurf(lx + 1, lz);
                const f32 hD = sampleSurf(lx, lz - 1);
                const f32 hU = sampleSurf(lx, lz + 1);
                const glm::vec3 n = glm::normalize(glm::vec3{
                    -(hR - hL) * 0.5f,
                    1.0f,
                    -(hU - hD) * 0.5f,
                });
                const TerrainVertexSample& s = chunk.at(lx, lz);
                const u32 outIdx = static_cast<u32>(mesh.waterVertices.size());
                mesh.waterVertices.push_back(TerrainVertex{
                    glm::vec3{static_cast<f32>(lx), finalSurf[idx], static_cast<f32>(lz)},
                    n,
                    s.isOceanSource ? 1.0f : 0.0f, // v_PaintDirt carries ocean(1) vs freshwater(0) mask
                    depthGrid[idx],
                    s.flowVel,
                    glm::vec2{s.temperature, s.moisture},
                });
                remap[idx] = outIdx;
                return outIdx;
            };

            for (i32 z = 0; z < kChunkSize; ++z) {
                for (i32 x = 0; x < kChunkSize; ++x) {
                    const f32 d00 = depthGrid[static_cast<std::size_t>(HeightmapChunk::index(x,     z    ))];
                    const f32 d01 = depthGrid[static_cast<std::size_t>(HeightmapChunk::index(x,     z + 1))];
                    const f32 d11 = depthGrid[static_cast<std::size_t>(HeightmapChunk::index(x + 1, z + 1))];
                    const f32 d10 = depthGrid[static_cast<std::size_t>(HeightmapChunk::index(x + 1, z    ))];

                    if (std::max({d00, d01, d11, d10}) <= 0.008f) {
                        continue;
                    }

                    hasWater = true;
                    const u32 i00 = emitWaterVert(x,     z    );
                    const u32 i01 = emitWaterVert(x,     z + 1);
                    const u32 i11 = emitWaterVert(x + 1, z + 1);
                    const u32 i10 = emitWaterVert(x + 1, z    );

                    const f32 y00 = mesh.waterVertices[i00].position.y;
                    const f32 y01 = mesh.waterVertices[i01].position.y;
                    const f32 y11 = mesh.waterVertices[i11].position.y;
                    const f32 y10 = mesh.waterVertices[i10].position.y;

                    if (chooseTerrainQuadFlip(y00, y01, y11, y10)) {
                        mesh.waterIndices.push_back(i00);
                        mesh.waterIndices.push_back(i01);
                        mesh.waterIndices.push_back(i10);

                        mesh.waterIndices.push_back(i10);
                        mesh.waterIndices.push_back(i01);
                        mesh.waterIndices.push_back(i11);
                    } else {
                        mesh.waterIndices.push_back(i00);
                        mesh.waterIndices.push_back(i01);
                        mesh.waterIndices.push_back(i11);

                        mesh.waterIndices.push_back(i00);
                        mesh.waterIndices.push_back(i11);
                        mesh.waterIndices.push_back(i10);
                    }
                }
            }
        }
        (void)hasWater;
    }

    if (growGrass) {
        const ColumnCoord origin = chunk.coord();
        for (i32 z = 0; z < kChunkSize; ++z) {
            for (i32 x = 0; x < kChunkSize; ++x) {
                const auto& s = chunk.at(x, z);
                if (s.biome == BiomeId::Ocean || s.biome == BiomeId::Beach || s.biome == BiomeId::Desert) {
                    continue;
                }
                if (s.height < waterLevelY + 0.35f || s.waterDepth > 0.04f || s.paintDirt > 0.28f) continue;
                const f32 slope = std::max(std::abs(chunk.at(x + 1, z).height - s.height),
                    std::abs(chunk.at(x, z + 1).height - s.height));
                if (slope > 1.15f) continue;

                // Grass density & height vary cleanly by biome!
                u32 tuftsPerCell = 3U;
                f32 heightMul = 1.0f;
                if (s.biome == BiomeId::SnowyTundra) {
                    tuftsPerCell = 1U;
                    heightMul = 0.65f;
                } else if (s.biome == BiomeId::Alpine) {
                    tuftsPerCell = 2U;
                    heightMul = 0.72f;
                } else if (s.biome == BiomeId::Savanna) {
                    tuftsPerCell = 2U;
                    heightMul = 1.25f;
                }
                const glm::vec2 cellClimate{s.temperature, s.moisture};
                for (u32 tuft = 0; tuft < tuftsPerCell; ++tuft) {
                    u32 h = (static_cast<u32>(origin.x * kChunkSize + x) * 0x9e3779b9U) ^
                            (static_cast<u32>(origin.z * kChunkSize + z) * 0x85ebca6bU) ^
                            (tuft * 0xc2b2ae35U);
                    h ^= h >> 16U; h *= 0x7feb352dU; h ^= h >> 15U; h *= 0x846ca68bU; h ^= h >> 16U;

                    const f32 px = static_cast<f32>(x) + 0.08f + 0.84f * static_cast<f32>((h >> 3U) & 255U) / 255.0f;
                    const f32 pz = static_cast<f32>(z) + 0.08f + 0.84f * static_cast<f32>((h >> 11U) & 255U) / 255.0f;
                    const f32 py = chunk.sampleLocalTriangleHeight(px, pz, spacing) - 0.03f;
                    const f32 heightVar = (0.24f + 0.20f * static_cast<f32>((h >> 19U) & 255U) / 255.0f) * heightMul;
                    const glm::vec3 base{px, py, pz};
                    const glm::vec3 normal{0.0f, 1.0f, 0.0f};
                    for (u32 blade = 0; blade < 2U; ++blade) {
                        const f32 angle = static_cast<f32>(blade) * 1.5708f + static_cast<f32>(h & 255U) * 0.02464f;
                        const glm::vec3 side{std::cos(angle) * 0.068f, 0.0f, std::sin(angle) * 0.068f};
                        const f32 bHeight = heightVar + static_cast<f32>(blade) * 0.055f;
                        const glm::vec3 tip = base + glm::vec3{side.z * 1.5f, bHeight, -side.x * 1.5f};
                        const u32 first = static_cast<u32>(mesh.vertices.size());
                        mesh.vertices.push_back({base - side, normal, 0.0f, -1.0f, {0.0f, 0.0f}, cellClimate});
                        mesh.vertices.push_back({base + side, normal, 0.0f, -1.0f, {0.0f, 0.0f}, cellClimate});
                        mesh.vertices.push_back({tip, normal, 0.0f, -1.0f, {0.0f, 0.0f}, cellClimate});
                        for (const u32 idx : {first, first + 1U, first + 2U, first + 2U, first + 1U, first}) mesh.indices.push_back(idx);
                    }
                }
            }
        }
    }

    return mesh;
}

} // namespace voxel
