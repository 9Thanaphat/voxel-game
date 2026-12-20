#include "world/HeightmapMesher.hpp"

#include <glm/geometric.hpp>

#include <algorithm>
#include <array>
#include <cstdint>
#include <utility>

namespace voxel {

TerrainMeshData buildHeightmapMesh(
    const HeightmapChunk& chunk,
    f32 waterLevelY,
    const TerrainSampleGetter& sampleNeighborHeight) {
    TerrainMeshData mesh;
    mesh.vertices.reserve(static_cast<std::size_t>(kTerrainSampleCount));
    mesh.indices.reserve(static_cast<std::size_t>(kChunkSize * kChunkSize * 6));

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

    // 1. Continuous 17x17 vertices with seamless cross-border central-diff normals
    for (i32 lz = 0; lz < kTerrainSamplesPerSide; ++lz) {
        for (i32 lx = 0; lx < kTerrainSamplesPerSide; ++lx) {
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

            mesh.vertices.push_back(TerrainVertex{
                glm::vec3{static_cast<f32>(lx), s.height, static_cast<f32>(lz)},
                normal,
                s.paintDirt,
                std::max(0.0f, waterLevelY - s.height),
                glm::vec2{0.0f},
            });
        }
    }

    // 2. Triangles matching HeightmapChunk::sampleLocalTriangleHeight (CCW upward winding)
    bool hasWater = false;
    for (i32 z = 0; z < kChunkSize; ++z) {
        for (i32 x = 0; x < kChunkSize; ++x) {
            const u32 i00 = static_cast<u32>(HeightmapChunk::index(x,     z    ));
            const u32 i01 = static_cast<u32>(HeightmapChunk::index(x,     z + 1));
            const u32 i11 = static_cast<u32>(HeightmapChunk::index(x + 1, z + 1));
            const u32 i10 = static_cast<u32>(HeightmapChunk::index(x + 1, z    ));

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
                const f32 seaDepth = std::max(0.0f, waterLevelY - s.height);
                const f32 d = std::max(s.waterDepth, seaDepth);
                depthGrid[idx] = d;

                const bool wetDyn = (s.waterDepth > 0.015f);
                const bool wetSea = (s.height < waterLevelY);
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
            // Light 2-pass visual smoothing over wet dynamic-water heights (keeps ocean flat)
            // so narrow mountain streams form a silky-smooth ribbon instead of stair-steps.
            std::array<f32, kTerrainSampleCount> smoothSurf = rawSurf;
            for (int pass = 0; pass < 2; ++pass) {
                const std::array<f32, kTerrainSampleCount> prev = smoothSurf;
                for (i32 lz = 0; lz < kN; ++lz) {
                    for (i32 lx = 0; lx < kN; ++lx) {
                        const auto idx = static_cast<std::size_t>(HeightmapChunk::index(lx, lz));
                        if (!isWet[idx]) {
                            continue;
                        }
                        const TerrainVertexSample& s = chunk.at(lx, lz);
                        if (s.waterDepth <= 0.015f && s.height < waterLevelY) {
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
                            if (nx < 0 || nx >= kN || nz < 0 || nz >= kN) {
                                continue;
                            }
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
            // by averaging its adjacent wet water surface heights and tucking softly into banks.
            std::array<f32, kTerrainSampleCount> finalSurf = smoothSurf;
            for (i32 lz = 0; lz < kN; ++lz) {
                for (i32 lx = 0; lx < kN; ++lx) {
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
                            const i32 nx = lx + ox;
                            const i32 nz = lz + oz;
                            if (nx < 0 || nx >= kN || nz < 0 || nz >= kN) {
                                continue;
                            }
                            const auto nIdx = static_cast<std::size_t>(HeightmapChunk::index(nx, nz));
                            if (isWet[nIdx]) {
                                sum += smoothSurf[nIdx];
                                cnt += 1.0f;
                            }
                        }
                    }
                    if (cnt > 0.0f) {
                        const f32 bankTarget = sum / cnt;
                        // Keep shoreline slightly below or flush with the terrain bank so edges blend smoothly
                        finalSurf[idx] = std::min(bankTarget, chunk.at(lx, lz).height + 0.02f);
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
                    0.0f,
                    depthGrid[idx],
                    s.flowVel,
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

                    if (std::max({d00, d01, d11, d10}) <= 0.015f) {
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

    return mesh;
}

} // namespace voxel
