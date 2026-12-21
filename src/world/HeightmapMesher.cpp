#include "world/HeightmapMesher.hpp"

#include <glm/geometric.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <utility>

namespace voxel {

namespace {

constexpr f32 kVoxelStepY = 0.125f;
constexpr f32 kInvVoxelStepY = 1.0f / kVoxelStepY;

[[nodiscard]] f32 snapVoxelHeight(f32 h) noexcept {
    return std::round(h * kInvVoxelStepY) * kVoxelStepY;
}

[[nodiscard]] u8 dirtBucketOf(f32 d) noexcept {
    // 16 discrete buckets so greedy merging stays accurate without breaking dirt gradients
    const f32 c = std::clamp(d, 0.0f, 1.0f);
    return static_cast<u8>(std::round(c * 15.0f));
}

} // namespace

TerrainMeshData buildHeightmapMesh(
    const HeightmapChunk& chunk,
    f32 waterLevelY,
    const TerrainSampleGetter& sampleNeighborHeight,
    i32 subDiv) {
    const i32 kSubDiv = std::clamp(subDiv, 1, 8);
    const i32 kSubGrid = kChunkSize * kSubDiv;
    const f32 kCellSize = 1.0f / static_cast<f32>(kSubDiv);

    TerrainMeshData mesh;
    mesh.vertices.reserve(static_cast<std::size_t>(kChunkSize * kChunkSize * 12));
    mesh.indices.reserve(static_cast<std::size_t>(kChunkSize * kChunkSize * 18));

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

    // Continuous bilinear sampler over [-1..17] using integer vertices so shared
    // chunk borders evaluate identically from both neighboring chunks (watertight!).
    auto sampleSubHeight = [&heightAt, kCellSize](i32 sx, i32 sz) -> f32 {
        const f32 wx = (static_cast<f32>(sx) + 0.5f) * kCellSize;
        const f32 wz = (static_cast<f32>(sz) + 0.5f) * kCellSize;
        const i32 ix = static_cast<i32>(std::floor(wx));
        const i32 iz = static_cast<i32>(std::floor(wz));
        const f32 fx = wx - static_cast<f32>(ix);
        const f32 fz = wz - static_cast<f32>(iz);

        const f32 h00 = heightAt(ix,     iz    );
        const f32 h10 = heightAt(ix + 1, iz    );
        const f32 h01 = heightAt(ix,     iz + 1);
        const f32 h11 = heightAt(ix + 1, iz + 1);

        const f32 hx0 = h00 + (h10 - h00) * fx;
        const f32 hx1 = h01 + (h11 - h01) * fx;
        return snapVoxelHeight(hx0 + (hx1 - hx0) * fz);
    };

    auto sampleSubDirt = [&chunk, kCellSize](i32 sx, i32 sz) -> f32 {
        const f32 wx = std::clamp((static_cast<f32>(sx) + 0.5f) * kCellSize, 0.0f, static_cast<f32>(kChunkSize));
        const f32 wz = std::clamp((static_cast<f32>(sz) + 0.5f) * kCellSize, 0.0f, static_cast<f32>(kChunkSize));
        const i32 ix = std::clamp(static_cast<i32>(std::floor(wx)), 0, kChunkSize - 1);
        const i32 iz = std::clamp(static_cast<i32>(std::floor(wz)), 0, kChunkSize - 1);
        const f32 fx = wx - static_cast<f32>(ix);
        const f32 fz = wz - static_cast<f32>(iz);

        const f32 d00 = chunk.at(ix,     iz    ).paintDirt;
        const f32 d10 = chunk.at(ix + 1, iz    ).paintDirt;
        const f32 d01 = chunk.at(ix,     iz + 1).paintDirt;
        const f32 d11 = chunk.at(ix + 1, iz + 1).paintDirt;

        const f32 dx0 = d00 + (d10 - d00) * fx;
        const f32 dx1 = d01 + (d11 - d01) * fx;
        return dx0 + (dx1 - dx0) * fz;
    };

    auto appendTerrainQuad = [&](const glm::vec3& p0,
                                 const glm::vec3& p1,
                                 const glm::vec3& p2,
                                 const glm::vec3& p3,
                                 const glm::vec3& normal,
                                 f32 paintDirt,
                                 f32 topY) {
        const u32 base = static_cast<u32>(mesh.vertices.size());
        const glm::vec2 topInfo{topY, 0.0f}; // flowVel.x carries column topY for strata shading
        mesh.vertices.push_back(TerrainVertex{p0, normal, paintDirt, std::max(0.0f, waterLevelY - p0.y), topInfo});
        mesh.vertices.push_back(TerrainVertex{p1, normal, paintDirt, std::max(0.0f, waterLevelY - p1.y), topInfo});
        mesh.vertices.push_back(TerrainVertex{p2, normal, paintDirt, std::max(0.0f, waterLevelY - p2.y), topInfo});
        mesh.vertices.push_back(TerrainVertex{p3, normal, paintDirt, std::max(0.0f, waterLevelY - p3.y), topInfo});
        mesh.indices.push_back(base + 0U);
        mesh.indices.push_back(base + 1U);
        mesh.indices.push_back(base + 2U);
        mesh.indices.push_back(base + 0U);
        mesh.indices.push_back(base + 2U);
        mesh.indices.push_back(base + 3U);
    };

    // Precompute padded (subGrid+2)^2 micro-voxel heights + interior subGrid^2 dirt buckets
    const i32 kPad = kSubGrid + 2;
    std::vector<f32> subH(static_cast<std::size_t>(kPad * kPad), 0.0f);
    std::vector<u8> subDirt(static_cast<std::size_t>(kSubGrid * kSubGrid), 0U);
    std::vector<bool> topVisited(static_cast<std::size_t>(kSubGrid * kSubGrid), false);

    auto hIdx = [kPad](i32 sx, i32 sz) noexcept -> std::size_t {
        return static_cast<std::size_t>((sx + 1) + (sz + 1) * kPad);
    };
    auto dIdx = [kSubGrid](i32 sx, i32 sz) noexcept -> std::size_t {
        return static_cast<std::size_t>(sx + sz * kSubGrid);
    };

    for (i32 sz = -1; sz <= kSubGrid; ++sz) {
        for (i32 sx = -1; sx <= kSubGrid; ++sx) {
            subH[hIdx(sx, sz)] = sampleSubHeight(sx, sz);
        }
    }
    for (i32 sz = 0; sz < kSubGrid; ++sz) {
        for (i32 sx = 0; sx < kSubGrid; ++sx) {
            subDirt[dIdx(sx, sz)] = dirtBucketOf(sampleSubDirt(sx, sz));
        }
    }

    // 1. Greedy-merged 0.25m top faces (+Y) — looks 100% micro-voxel, huge perf win on flat ground!
    bool hasWater = false;
    for (i32 sz = 0; sz < kSubGrid; ++sz) {
        for (i32 sx = 0; sx < kSubGrid; ++sx) {
            const std::size_t ti = dIdx(sx, sz);
            if (topVisited[ti]) {
                continue;
            }
            const f32 h = subH[hIdx(sx, sz)];
            const u8 db = subDirt[ti];
            if (h < waterLevelY) {
                hasWater = true;
            }

            // Expand along +X while same quantized height & dirt bucket
            i32 w = 1;
            while (sx + w < kSubGrid &&
                   !topVisited[dIdx(sx + w, sz)] &&
                   subH[hIdx(sx + w, sz)] == h &&
                   subDirt[dIdx(sx + w, sz)] == db) {
                ++w;
            }

            // Expand along +Z while entire row matches
            i32 d = 1;
            while (sz + d < kSubGrid) {
                bool rowOk = true;
                for (i32 rx = 0; rx < w; ++rx) {
                    if (topVisited[dIdx(sx + rx, sz + d)] ||
                        subH[hIdx(sx + rx, sz + d)] != h ||
                        subDirt[dIdx(sx + rx, sz + d)] != db) {
                        rowOk = false;
                        break;
                    }
                }
                if (!rowOk) {
                    break;
                }
                ++d;
            }

            for (i32 rz = 0; rz < d; ++rz) {
                for (i32 rx = 0; rx < w; ++rx) {
                    topVisited[dIdx(sx + rx, sz + rz)] = true;
                }
            }

            const f32 fx0 = static_cast<f32>(sx) * kCellSize;
            const f32 fx1 = static_cast<f32>(sx + w) * kCellSize;
            const f32 fz0 = static_cast<f32>(sz) * kCellSize;
            const f32 fz1 = static_cast<f32>(sz + d) * kCellSize;
            appendTerrainQuad(
                {fx0, h, fz0},
                {fx0, h, fz1},
                {fx1, h, fz1},
                {fx1, h, fz0},
                {0.0f, 1.0f, 0.0f},
                static_cast<f32>(db) / 15.0f,
                h);
        }
    }

    // 2. Run-length merged vertical micro-voxel cliff skirts (±X, ±Z) only where neighbor is lower
    //    -X and +X faces (merged along Z)
    for (i32 sx = 0; sx < kSubGrid; ++sx) {
        const f32 fx0 = static_cast<f32>(sx) * kCellSize;
        const f32 fx1 = static_cast<f32>(sx + 1) * kCellSize;

        // -X
        for (i32 sz = 0; sz < kSubGrid;) {
            const f32 h = subH[hIdx(sx, sz)];
            const f32 hL = subH[hIdx(sx - 1, sz)];
            if (hL >= h - 1e-4f) {
                ++sz;
                continue;
            }
            const u8 db = subDirt[dIdx(sx, sz)];
            i32 len = 1;
            while (sz + len < kSubGrid &&
                   subH[hIdx(sx, sz + len)] == h &&
                   subH[hIdx(sx - 1, sz + len)] == hL &&
                   subDirt[dIdx(sx, sz + len)] == db) {
                ++len;
            }
            const f32 fz0 = static_cast<f32>(sz) * kCellSize;
            const f32 fz1 = static_cast<f32>(sz + len) * kCellSize;
            appendTerrainQuad(
                {fx0, hL, fz0}, {fx0, hL, fz1}, {fx0, h, fz1}, {fx0, h, fz0},
                {-1.0f, 0.0f, 0.0f}, static_cast<f32>(db) / 15.0f, h);
            sz += len;
        }

        // +X
        for (i32 sz = 0; sz < kSubGrid;) {
            const f32 h = subH[hIdx(sx, sz)];
            const f32 hR = subH[hIdx(sx + 1, sz)];
            if (hR >= h - 1e-4f) {
                ++sz;
                continue;
            }
            const u8 db = subDirt[dIdx(sx, sz)];
            i32 len = 1;
            while (sz + len < kSubGrid &&
                   subH[hIdx(sx, sz + len)] == h &&
                   subH[hIdx(sx + 1, sz + len)] == hR &&
                   subDirt[dIdx(sx, sz + len)] == db) {
                ++len;
            }
            const f32 fz0 = static_cast<f32>(sz) * kCellSize;
            const f32 fz1 = static_cast<f32>(sz + len) * kCellSize;
            appendTerrainQuad(
                {fx1, hR, fz1}, {fx1, hR, fz0}, {fx1, h, fz0}, {fx1, h, fz1},
                {1.0f, 0.0f, 0.0f}, static_cast<f32>(db) / 15.0f, h);
            sz += len;
        }
    }

    //    -Z and +Z faces (merged along X)
    for (i32 sz = 0; sz < kSubGrid; ++sz) {
        const f32 fz0 = static_cast<f32>(sz) * kCellSize;
        const f32 fz1 = static_cast<f32>(sz + 1) * kCellSize;

        // -Z
        for (i32 sx = 0; sx < kSubGrid;) {
            const f32 h = subH[hIdx(sx, sz)];
            const f32 hD = subH[hIdx(sx, sz - 1)];
            if (hD >= h - 1e-4f) {
                ++sx;
                continue;
            }
            const u8 db = subDirt[dIdx(sx, sz)];
            i32 len = 1;
            while (sx + len < kSubGrid &&
                   subH[hIdx(sx + len, sz)] == h &&
                   subH[hIdx(sx + len, sz - 1)] == hD &&
                   subDirt[dIdx(sx + len, sz)] == db) {
                ++len;
            }
            const f32 fx0 = static_cast<f32>(sx) * kCellSize;
            const f32 fx1 = static_cast<f32>(sx + len) * kCellSize;
            appendTerrainQuad(
                {fx1, hD, fz0}, {fx0, hD, fz0}, {fx0, h, fz0}, {fx1, h, fz0},
                {0.0f, 0.0f, -1.0f}, static_cast<f32>(db) / 15.0f, h);
            sx += len;
        }

        // +Z
        for (i32 sx = 0; sx < kSubGrid;) {
            const f32 h = subH[hIdx(sx, sz)];
            const f32 hU = subH[hIdx(sx, sz + 1)];
            if (hU >= h - 1e-4f) {
                ++sx;
                continue;
            }
            const u8 db = subDirt[dIdx(sx, sz)];
            i32 len = 1;
            while (sx + len < kSubGrid &&
                   subH[hIdx(sx + len, sz)] == h &&
                   subH[hIdx(sx + len, sz + 1)] == hU &&
                   subDirt[dIdx(sx + len, sz)] == db) {
                ++len;
            }
            const f32 fx0 = static_cast<f32>(sx) * kCellSize;
            const f32 fx1 = static_cast<f32>(sx + len) * kCellSize;
            appendTerrainQuad(
                {fx0, hU, fz1}, {fx1, hU, fz1}, {fx1, h, fz1}, {fx0, h, fz1},
                {0.0f, 0.0f, 1.0f}, static_cast<f32>(db) / 15.0f, h);
            sx += len;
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
