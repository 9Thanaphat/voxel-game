#include "world/VoxelSurfaceMesher.hpp"

#include <glm/geometric.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <unordered_map>
#include <vector>

namespace voxel {

namespace {

// Smooth Surface Nets step size (0.5m = 32x32 cells per 16m chunk).
// Grid extends 1 extra cell along +X/+Z (33 cells, 34 corners) so adjacent carved
// chunks share bit-identical boundary quads with zero sky cracks!
constexpr f32 kNetCell = 0.50f;
constexpr i32 kNetBaseCells = static_cast<i32>(kChunkSize / kNetCell); // 32
constexpr i32 kNetCells = kNetBaseCells + 1;                           // 33 (includes +1 halo cell)
constexpr i32 kNetCorners = kNetCells + 1;                             // 34

constexpr std::array<std::array<i32, 3>, 8> kCubeCorners{{
    {{0, 0, 0}}, {{1, 0, 0}}, {{0, 1, 0}}, {{1, 1, 0}},
    {{0, 0, 1}}, {{1, 0, 1}}, {{0, 1, 1}}, {{1, 1, 1}},
}};

constexpr std::array<std::array<i32, 2>, 12> kCubeEdges{{
    {{0, 1}}, {{2, 3}}, {{4, 5}}, {{6, 7}}, // X edges
    {{0, 2}}, {{1, 3}}, {{4, 6}}, {{5, 7}}, // Y edges
    {{0, 4}}, {{1, 5}}, {{2, 6}}, {{3, 7}}, // Z edges
}};

[[nodiscard]] bool sampleCarvedAtWorld(
    const ColumnCoord& baseCol,
    const CarveVolume& carve,
    const CarveNeighbors& neighbors,
    i32 wxSub,
    i32 vySub,
    i32 wzSub) noexcept {
    // Convert chunk-local 0.25m sub-voxel coords (which may be slightly outside [0..63])
    i32 cx = wxSub;
    i32 cz = wzSub;
    const CarveVolume* target = &carve;
    (void)baseCol;
    if (cx < 0) {
        if (!neighbors.negX) return false;
        target = neighbors.negX;
        cx += kCarveCellsPerSide;
    } else if (cx >= kCarveCellsPerSide) {
        if (!neighbors.posX) return false;
        target = neighbors.posX;
        cx -= kCarveCellsPerSide;
    }
    if (cz < 0) {
        if (!neighbors.negZ) return false;
        target = neighbors.negZ;
        cz += kCarveCellsPerSide;
    } else if (cz >= kCarveCellsPerSide) {
        if (!neighbors.posZ) return false;
        target = neighbors.posZ;
        cz -= kCarveCellsPerSide;
    }
    return target->isCarved(cx, vySub, cz);
}

[[nodiscard]] f32 sampleSmoothCarveFraction(
    const ColumnCoord& baseCol,
    const CarveVolume& carve,
    const CarveNeighbors& neighbors,
    i32 cornerGx,
    i32 cornerGy,
    i32 cornerGz) noexcept {
    // Each 0.5m Surface Nets corner maps to 2x2x2 sub-voxels (0.25m) centered at (cornerGx*2, cornerGy*2, cornerGz*2).
    // Sampling a slightly wider 3x3x3-ish neighborhood gives silky smooth rounded arches instead of sharp stairs.
    const i32 sx = cornerGx * 2;
    const i32 sy = cornerGy * 2;
    const i32 sz = cornerGz * 2;

    f32 carvedW = 0.0f;
    f32 totalW = 0.0f;
    for (i32 dz = -1; dz <= 0; ++dz) {
        for (i32 dy = -1; dy <= 0; ++dy) {
            for (i32 dx = -1; dx <= 0; ++dx) {
                const bool c = sampleCarvedAtWorld(baseCol, carve, neighbors, sx + dx, sy + dy, sz + dz);
                carvedW += c ? 1.0f : 0.0f;
                totalW += 1.0f;
            }
        }
    }
    // Quick early-out when completely untouched (common case)
    if (carvedW == 0.0f) {
        // Also peek 1 ring outward to gently round curved cave rims
        for (i32 dz = -2; dz <= 1; ++dz) {
            for (i32 dy = -2; dy <= 1; ++dy) {
                for (i32 dx = -2; dx <= 1; ++dx) {
                    if (dx >= -1 && dx <= 0 && dy >= -1 && dy <= 0 && dz >= -1 && dz <= 0) {
                        continue;
                    }
                    if (sampleCarvedAtWorld(baseCol, carve, neighbors, sx + dx, sy + dy, sz + dz)) {
                        carvedW += 0.35f;
                    }
                    totalW += 0.35f;
                }
            }
        }
    } else {
        for (i32 dz = -2; dz <= 1; ++dz) {
            for (i32 dy = -2; dy <= 1; ++dy) {
                for (i32 dx = -2; dx <= 1; ++dx) {
                    if (dx >= -1 && dx <= 0 && dy >= -1 && dy <= 0 && dz >= -1 && dz <= 0) {
                        continue;
                    }
                    const bool c = sampleCarvedAtWorld(baseCol, carve, neighbors, sx + dx, sy + dy, sz + dz);
                    carvedW += c ? 0.35f : 0.0f;
                    totalW += 0.35f;
                }
            }
        }
    }
    return (totalW > 0.0f) ? (carvedW / totalW) : 0.0f;
}

[[nodiscard]] f32 sampleLocalSurface(
    const HeightmapChunk& chunk,
    const WorldHeightSampler& worldSampler,
    f32 lx,
    f32 lz) noexcept {
    if (lx >= 0.0f && lx <= static_cast<f32>(kChunkSize) &&
        lz >= 0.0f && lz <= static_cast<f32>(kChunkSize)) {
        return chunk.sampleLocalTriangleHeight(lx, lz, 1);
    }
    if (worldSampler) {
        const f32 wx = static_cast<f32>(chunk.coord().x * kChunkSize) + lx;
        const f32 wz = static_cast<f32>(chunk.coord().z * kChunkSize) + lz;
        return worldSampler(wx, wz);
    }
    return chunk.sampleLocalTriangleHeight(
        std::clamp(lx, 0.0f, static_cast<f32>(kChunkSize)),
        std::clamp(lz, 0.0f, static_cast<f32>(kChunkSize)),
        1);
}

[[nodiscard]] f32 sampleLocalPaintDirt(const HeightmapChunk& chunk, f32 lx, f32 lz) noexcept {
    const i32 cx = std::clamp(static_cast<i32>(std::round(lx)), 0, kChunkSize);
    const i32 cz = std::clamp(static_cast<i32>(std::round(lz)), 0, kChunkSize);
    return chunk.at(cx, cz).paintDirt;
}

[[nodiscard]] f32 sampleLocalMoisture(const HeightmapChunk& chunk, f32 lx, f32 lz) noexcept {
    const i32 cx = std::clamp(static_cast<i32>(std::round(lx)), 0, kChunkSize);
    const i32 cz = std::clamp(static_cast<i32>(std::round(lz)), 0, kChunkSize);
    return chunk.at(cx, cz).moisture;
}

void emitOrientedQuad(
    std::vector<TerrainVertex>& verts,
    std::vector<u32>& indices,
    u32 a, u32 b, u32 c, u32 d,
    bool flipWinding) {
    if (!flipWinding) {
        indices.push_back(a);
        indices.push_back(b);
        indices.push_back(c);
        indices.push_back(a);
        indices.push_back(c);
        indices.push_back(d);
    } else {
        indices.push_back(a);
        indices.push_back(c);
        indices.push_back(b);
        indices.push_back(a);
        indices.push_back(d);
        indices.push_back(c);
    }
    (void)verts;
}

} // namespace

TerrainMeshData buildCarvedVoxelMesh(
    const HeightmapChunk& chunk,
    const CarveVolume& carve,
    const CarveNeighbors& neighbors,
    f32 waterLevelY,
    const WorldHeightSampler& sampleWorldHeight,
    const std::vector<CaveWaterCell>* caveWaterCells) {
    TerrainMeshData out{};

    // Precompute 33x33 local heightmap surface values at 0.5m grid corners.
    std::array<f32, static_cast<std::size_t>(kNetCorners * kNetCorners)> surfGrid{};
    f32 minSurfY = 1e9f;
    f32 maxSurfY = -1e9f;
    for (i32 gz = 0; gz < kNetCorners; ++gz) {
        const f32 lz = static_cast<f32>(gz) * kNetCell;
        for (i32 gx = 0; gx < kNetCorners; ++gx) {
            const f32 lx = static_cast<f32>(gx) * kNetCell;
            const f32 h = sampleLocalSurface(chunk, sampleWorldHeight, lx, lz);
            surfGrid[static_cast<std::size_t>(gx + gz * kNetCorners)] = h;
            minSurfY = std::min(minSurfY, h);
            maxSurfY = std::max(maxSurfY, h);
        }
    }

    // Determine vertical scan bounds covering the terrain slopes + carved voids.
    i32 minGy = static_cast<i32>(std::floor(minSurfY / kNetCell)) - 2;
    i32 maxGy = static_cast<i32>(std::ceil(maxSurfY / kNetCell)) + 2;
    if (!carve.empty()) {
        minGy = std::min(minGy, static_cast<i32>(std::floor(static_cast<f32>(carve.minVy()) * 0.5f)) - 2);
        maxGy = std::max(maxGy, static_cast<i32>(std::ceil(static_cast<f32>(carve.maxVy()) * 0.5f)) + 2);
    }
    if (neighbors.negX && !neighbors.negX->empty()) {
        minGy = std::min(minGy, static_cast<i32>(std::floor(static_cast<f32>(neighbors.negX->minVy()) * 0.5f)) - 2);
    }
    if (neighbors.posX && !neighbors.posX->empty()) {
        minGy = std::min(minGy, static_cast<i32>(std::floor(static_cast<f32>(neighbors.posX->minVy()) * 0.5f)) - 2);
    }
    if (neighbors.negZ && !neighbors.negZ->empty()) {
        minGy = std::min(minGy, static_cast<i32>(std::floor(static_cast<f32>(neighbors.negZ->minVy()) * 0.5f)) - 2);
    }
    if (neighbors.posZ && !neighbors.posZ->empty()) {
        minGy = std::min(minGy, static_cast<i32>(std::floor(static_cast<f32>(neighbors.posZ->minVy()) * 0.5f)) - 2);
    }
    const i32 gyCount = std::max(2, maxGy - minGy + 1);
    const i32 yCells = gyCount - 1;

    // 1. Sample continuous signed density field (>0 solid, <0 air) at 33 x gyCount x 33 corners.
    const std::size_t gridStrideY = static_cast<std::size_t>(kNetCorners * kNetCorners);
    std::vector<f32> density(gridStrideY * static_cast<std::size_t>(gyCount), 0.0f);
    const auto dAt = [&](i32 gx, i32 gyOff, i32 gz) noexcept -> f32& {
        return density[static_cast<std::size_t>(gx + gz * kNetCorners) +
                       static_cast<std::size_t>(gyOff) * gridStrideY];
    };

    const ColumnCoord baseCol = chunk.coord();
    for (i32 gz = 0; gz < kNetCorners; ++gz) {
        for (i32 gx = 0; gx < kNetCorners; ++gx) {
            const f32 surfY = surfGrid[static_cast<std::size_t>(gx + gz * kNetCorners)];
            for (i32 gyOff = 0; gyOff < gyCount; ++gyOff) {
                const i32 gy = minGy + gyOff;
                const f32 wy = static_cast<f32>(gy) * kNetCell;
                const f32 baseD = surfY - wy;
                f32 d = baseD;
                if (baseD > -0.8f) {
                    const f32 cFrac = sampleSmoothCarveFraction(baseCol, carve, neighbors, gx, gy, gz);
                    if (cFrac > 0.0f) {
                        // Smoothly pull density negative where carved, creating rounded organic arches
                        const f32 carveD = (0.38f - cFrac) * 1.45f;
                        d = std::min(baseD, carveD);
                    }
                }
                dAt(gx, gyOff, gz) = d;
            }
        }
    }

    // 2. For each active cell (32 x yCells x 32), compute 1 smooth vertex at mean edge zero-crossing.
    const std::size_t cellStrideY = static_cast<std::size_t>(kNetCells * kNetCells);
    std::vector<i32> cellVertIdx(cellStrideY * static_cast<std::size_t>(yCells), -1);
    const auto cIdx = [&](i32 ix, i32 iyOff, i32 iz) noexcept -> i32& {
        return cellVertIdx[static_cast<std::size_t>(ix + iz * kNetCells) +
                           static_cast<std::size_t>(iyOff) * cellStrideY];
    };

    out.vertices.reserve(4096U);
    out.indices.reserve(12288U);

    for (i32 iyOff = 0; iyOff < yCells; ++iyOff) {
        const i32 gy = minGy + iyOff;
        const f32 y0 = static_cast<f32>(gy) * kNetCell;
        for (i32 iz = 0; iz < kNetCells; ++iz) {
            const f32 z0 = static_cast<f32>(iz) * kNetCell;
            for (i32 ix = 0; ix < kNetCells; ++ix) {
                const f32 x0 = static_cast<f32>(ix) * kNetCell;
                std::array<f32, 8> cd{};
                u32 solidMask = 0U;
                for (std::size_t k = 0; k < 8; ++k) {
                    const f32 val = dAt(ix + kCubeCorners[k][0], iyOff + kCubeCorners[k][1], iz + kCubeCorners[k][2]);
                    cd[k] = val;
                    if (val > 0.0f) {
                        solidMask |= (1U << k);
                    }
                }
                if (solidMask == 0U || solidMask == 0xFFU) {
                    continue;
                }

                // Average all sign-changing edge intersections
                glm::vec3 sum{0.0f};
                i32 count = 0;
                for (const auto& e : kCubeEdges) {
                    const f32 d0 = cd[static_cast<std::size_t>(e[0])];
                    const f32 d1 = cd[static_cast<std::size_t>(e[1])];
                    if ((d0 > 0.0f) == (d1 > 0.0f)) {
                        continue;
                    }
                    const f32 denom = (d0 - d1);
                    const f32 t = (std::abs(denom) > 1e-6f) ? std::clamp(d0 / denom, 0.0f, 1.0f) : 0.5f;
                    const glm::vec3 p0{
                        static_cast<f32>(kCubeCorners[static_cast<std::size_t>(e[0])][0]),
                        static_cast<f32>(kCubeCorners[static_cast<std::size_t>(e[0])][1]),
                        static_cast<f32>(kCubeCorners[static_cast<std::size_t>(e[0])][2]),
                    };
                    const glm::vec3 p1{
                        static_cast<f32>(kCubeCorners[static_cast<std::size_t>(e[1])][0]),
                        static_cast<f32>(kCubeCorners[static_cast<std::size_t>(e[1])][1]),
                        static_cast<f32>(kCubeCorners[static_cast<std::size_t>(e[1])][2]),
                    };
                    sum += p0 + (p1 - p0) * t;
                    ++count;
                }

                const glm::vec3 avgLocal = (count > 0) ? (sum / static_cast<f32>(count)) : glm::vec3{0.5f};
                glm::vec3 pos{x0 + avgLocal.x * kNetCell, y0 + avgLocal.y * kNetCell, z0 + avgLocal.z * kNetCell};

                // Keep chunk border vertices tightly snapped to heightmap edge so transitions are smooth
                if (ix == 0 && !neighbors.negX) pos.x = 0.0f;
                if (ix == kNetBaseCells - 1 && !neighbors.posX) pos.x = static_cast<f32>(kChunkSize);
                if (iz == 0 && !neighbors.negZ) pos.z = 0.0f;
                if (iz == kNetBaseCells - 1 && !neighbors.posZ) pos.z = static_cast<f32>(kChunkSize);

                const f32 topY = sampleLocalSurface(chunk, sampleWorldHeight, pos.x, pos.z);
                const f32 depthBelow = std::max(0.0f, topY - pos.y);
                f32 dirt = sampleLocalPaintDirt(chunk, pos.x, pos.z);
                if (depthBelow > 0.35f) {
                    dirt = std::max(dirt, (depthBelow > 2.6f) ? 0.90f : 0.45f);
                }
                const f32 moist = sampleLocalMoisture(chunk, pos.x, pos.z);

                const i32 clx = std::clamp(static_cast<i32>(std::lround(pos.x)), 0, kChunkSize);
                const i32 clz = std::clamp(static_cast<i32>(std::lround(pos.z)), 0, kChunkSize);
                const f32 vTemp = chunk.at(clx, clz).temperature;
                cIdx(ix, iyOff, iz) = static_cast<i32>(out.vertices.size());
                out.vertices.push_back(TerrainVertex{pos, glm::vec3{0.0f}, dirt, 0.0f, {topY, moist}, {vTemp, moist}});
            }
        }
    }

    // Skip halo cell (+X/+Z beyond 16m) when that neighbor is uncarved heightmap.
    for (i32 iyOff = 0; iyOff < yCells; ++iyOff) {
        for (i32 iz = 0; iz < kNetCells; ++iz) {
            for (i32 ix = 0; ix < kNetCells; ++ix) {
                if ((ix >= kNetBaseCells && !neighbors.posX) ||
                    (iz >= kNetBaseCells && !neighbors.posZ)) {
                    cIdx(ix, iyOff, iz) = -1;
                }
            }
        }
    }

    // 3. Emit quads across every sign-changing interior grid edge.
    const auto emitEdgeQuad = [&](i32 a, i32 b, i32 c, i32 d, bool solidPositive) {
        if (a < 0 || b < 0 || c < 0 || d < 0) {
            return;
        }
        emitOrientedQuad(
            out.vertices,
            out.indices,
            static_cast<u32>(a),
            static_cast<u32>(b),
            static_cast<u32>(c),
            static_cast<u32>(d),
            !solidPositive);
    };

    // X-aligned edges (shared by 4 cells in YZ plane)
    for (i32 iyOff = 1; iyOff < yCells; ++iyOff) {
        for (i32 iz = 1; iz < kNetCells; ++iz) {
            for (i32 ix = 0; ix < kNetCells; ++ix) {
                const f32 d0 = dAt(ix, iyOff, iz);
                const f32 d1 = dAt(ix + 1, iyOff, iz);
                if ((d0 > 0.0f) == (d1 > 0.0f)) continue;
                const i32 v0 = cIdx(ix, iyOff - 1, iz - 1);
                const i32 v1 = cIdx(ix, iyOff,     iz - 1);
                const i32 v2 = cIdx(ix, iyOff,     iz);
                const i32 v3 = cIdx(ix, iyOff - 1, iz);
                emitEdgeQuad(v0, v1, v2, v3, d0 > 0.0f);
            }
        }
    }

    // Y-aligned edges (shared by 4 cells in XZ plane)
    for (i32 iyOff = 0; iyOff < yCells; ++iyOff) {
        for (i32 iz = 1; iz < kNetCells; ++iz) {
            for (i32 ix = 1; ix < kNetCells; ++ix) {
                const f32 d0 = dAt(ix, iyOff, iz);
                const f32 d1 = dAt(ix, iyOff + 1, iz);
                if ((d0 > 0.0f) == (d1 > 0.0f)) continue;
                const i32 v0 = cIdx(ix - 1, iyOff, iz - 1);
                const i32 v1 = cIdx(ix - 1, iyOff, iz);
                const i32 v2 = cIdx(ix,     iyOff, iz);
                const i32 v3 = cIdx(ix,     iyOff, iz - 1);
                emitEdgeQuad(v0, v1, v2, v3, d0 > 0.0f);
            }
        }
    }

    // Z-aligned edges (shared by 4 cells in XY plane)
    for (i32 iyOff = 1; iyOff < yCells; ++iyOff) {
        for (i32 iz = 0; iz < kNetCells; ++iz) {
            for (i32 ix = 1; ix < kNetCells; ++ix) {
                const f32 d0 = dAt(ix, iyOff, iz);
                const f32 d1 = dAt(ix, iyOff, iz + 1);
                if ((d0 > 0.0f) == (d1 > 0.0f)) continue;
                const i32 v0 = cIdx(ix - 1, iyOff - 1, iz);
                const i32 v1 = cIdx(ix,     iyOff - 1, iz);
                const i32 v2 = cIdx(ix,     iyOff,     iz);
                const i32 v3 = cIdx(ix - 1, iyOff,     iz);
                emitEdgeQuad(v0, v1, v2, v3, d0 > 0.0f);
            }
        }
    }

    // 4. Accumulate smooth area-weighted vertex normals (gives silky organic terrain shading).
    for (std::size_t i = 0; i + 2 < out.indices.size(); i += 3) {
        const u32 i0 = out.indices[i + 0];
        const u32 i1 = out.indices[i + 1];
        const u32 i2 = out.indices[i + 2];
        const glm::vec3 e1 = out.vertices[i1].position - out.vertices[i0].position;
        const glm::vec3 e2 = out.vertices[i2].position - out.vertices[i0].position;
        const glm::vec3 fn = glm::cross(e1, e2);
        out.vertices[i0].normal += fn;
        out.vertices[i1].normal += fn;
        out.vertices[i2].normal += fn;
    }
    for (auto& v : out.vertices) {
        const f32 len = glm::length(v.normal);
        v.normal = (len > 1e-6f) ? (v.normal / len) : glm::vec3{0.0f, 1.0f, 0.0f};
    }

    // 5. Add a clean downward skirt on uncarved chunk boundaries to eliminate any hairline seam.
    constexpr f32 kSkirtDepth = 0.65f;
    const auto pushSkirtQuad = [&](const glm::vec3& p0, const glm::vec3& p1, const glm::vec3& n) {
        const u32 base = static_cast<u32>(out.vertices.size());
        const f32 top0 = sampleLocalSurface(chunk, sampleWorldHeight, p0.x, p0.z);
        const f32 top1 = sampleLocalSurface(chunk, sampleWorldHeight, p1.x, p1.z);
        const f32 m0 = sampleLocalMoisture(chunk, p0.x, p0.z);
        const f32 m1 = sampleLocalMoisture(chunk, p1.x, p1.z);
        out.vertices.push_back(TerrainVertex{{p0.x, top0, p0.z}, n, 0.45f, 0.0f, {top0, m0}});
        out.vertices.push_back(TerrainVertex{{p1.x, top1, p1.z}, n, 0.45f, 0.0f, {top1, m1}});
        out.vertices.push_back(TerrainVertex{{p1.x, top1 - kSkirtDepth, p1.z}, n, 0.45f, 0.0f, {top1, m1}});
        out.vertices.push_back(TerrainVertex{{p0.x, top0 - kSkirtDepth, p0.z}, n, 0.45f, 0.0f, {top0, m0}});
        out.indices.push_back(base + 0U);
        out.indices.push_back(base + 2U);
        out.indices.push_back(base + 1U);
        out.indices.push_back(base + 0U);
        out.indices.push_back(base + 3U);
        out.indices.push_back(base + 2U);
    };
    if (!neighbors.negX) {
        for (i32 gz = 0; gz < kNetBaseCells; ++gz) {
            pushSkirtQuad({0.0f, 0.0f, static_cast<f32>(gz) * kNetCell},
                          {0.0f, 0.0f, static_cast<f32>(gz + 1) * kNetCell}, {-1.0f, 0.0f, 0.0f});
        }
    }
    if (!neighbors.posX) {
        constexpr f32 x = static_cast<f32>(kChunkSize);
        for (i32 gz = 0; gz < kNetBaseCells; ++gz) {
            pushSkirtQuad({x, 0.0f, static_cast<f32>(gz + 1) * kNetCell},
                          {x, 0.0f, static_cast<f32>(gz) * kNetCell}, {1.0f, 0.0f, 0.0f});
        }
    }
    if (!neighbors.negZ) {
        for (i32 gx = 0; gx < kNetBaseCells; ++gx) {
            pushSkirtQuad({static_cast<f32>(gx + 1) * kNetCell, 0.0f, 0.0f},
                          {static_cast<f32>(gx) * kNetCell, 0.0f, 0.0f}, {0.0f, 0.0f, -1.0f});
        }
    }
    if (!neighbors.posZ) {
        constexpr f32 z = static_cast<f32>(kChunkSize);
        for (i32 gx = 0; gx < kNetBaseCells; ++gx) {
            pushSkirtQuad({static_cast<f32>(gx) * kNetCell, 0.0f, z},
                          {static_cast<f32>(gx + 1) * kNetCell, 0.0f, z}, {0.0f, 0.0f, 1.0f});
        }
    }

    // 6. Emit dynamic water surface for open carved pits + subsurface tunnel water sheets + waterfalls.
    {
        constexpr f32 kMinWaterVis = 0.015f;
        const auto addWaterQuad = [&](const glm::vec3& p0, const glm::vec3& p1,
                                      const glm::vec3& p2, const glm::vec3& p3,
                                      const glm::vec3& n, f32 oceanMask, f32 depth,
                                      const glm::vec2& flowVel) {
            const u32 base = static_cast<u32>(out.waterVertices.size());
            out.waterVertices.push_back(TerrainVertex{p0, n, oceanMask, depth, flowVel});
            out.waterVertices.push_back(TerrainVertex{p1, n, oceanMask, depth, flowVel});
            out.waterVertices.push_back(TerrainVertex{p2, n, oceanMask, depth, flowVel});
            out.waterVertices.push_back(TerrainVertex{p3, n, oceanMask, depth, flowVel});
            out.waterIndices.push_back(base + 0U);
            out.waterIndices.push_back(base + 1U);
            out.waterIndices.push_back(base + 2U);
            out.waterIndices.push_back(base + 0U);
            out.waterIndices.push_back(base + 2U);
            out.waterIndices.push_back(base + 3U);
        };

        // 6a. Open-sky surface & carved-pit water grid (17x17) using effectiveBedY!
        std::array<f32, static_cast<std::size_t>(kTerrainSampleCount)> wSurfY{};
        std::array<f32, static_cast<std::size_t>(kTerrainSampleCount)> wDepth{};
        std::array<bool, static_cast<std::size_t>(kTerrainSampleCount)> wWet{};
        for (i32 lz = 0; lz < kTerrainSamplesPerSide; ++lz) {
            for (i32 lx = 0; lx < kTerrainSamplesPerSide; ++lx) {
                const TerrainVertexSample& s = chunk.at(lx, lz);
                const i32 sx = std::clamp(lx * 4, 0, kCarveCellsPerSide - 1);
                const i32 sz = std::clamp(lz * 4, 0, kCarveCellsPerSide - 1);
                const f32 bedY = carve.sampleOpenPitFloorY(sx, sz, s.height);
                const f32 seaDepth = (s.isOceanSource && bedY < waterLevelY) ? (waterLevelY - bedY) : 0.0f;
                const f32 d = std::max(s.waterDepth, seaDepth);
                const std::size_t idx = HeightmapChunk::index(lx, lz);
                wDepth[idx] = d;
                wWet[idx] = (d > kMinWaterVis);
                wSurfY[idx] = wWet[idx] ? (bedY + d) : -1e9f;
            }
        }
        for (i32 lz = 0; lz < kChunkSize; ++lz) {
            for (i32 lx = 0; lx < kChunkSize; ++lx) {
                const std::size_t i00 = HeightmapChunk::index(lx, lz);
                const std::size_t i10 = HeightmapChunk::index(lx + 1, lz);
                const std::size_t i01 = HeightmapChunk::index(lx, lz + 1);
                const std::size_t i11 = HeightmapChunk::index(lx + 1, lz + 1);
                if (!wWet[i00] && !wWet[i10] && !wWet[i01] && !wWet[i11]) {
                    continue;
                }
                const auto safeY = [&](std::size_t k, i32 vx, i32 vz) noexcept -> f32 {
                    if (wWet[k]) return wSurfY[k];
                    const TerrainVertexSample& vs = chunk.at(vx, vz);
                    return vs.height - 0.06f;
                };
                const f32 y00 = safeY(i00, lx, lz);
                const f32 y10 = safeY(i10, lx + 1, lz);
                const f32 y01 = safeY(i01, lx, lz + 1);
                const f32 y11 = safeY(i11, lx + 1, lz + 1);
                const f32 avgD = 0.25f * (wDepth[i00] + wDepth[i10] + wDepth[i01] + wDepth[i11]);
                const f32 oceanM = (chunk.at(lx, lz).isOceanSource || chunk.at(lx + 1, lz).isOceanSource ||
                                    chunk.at(lx, lz + 1).isOceanSource || chunk.at(lx + 1, lz + 1).isOceanSource)
                    ? 1.0f : 0.0f;
                const glm::vec2 fv = 0.25f * (chunk.at(lx, lz).flowVel + chunk.at(lx + 1, lz).flowVel +
                                              chunk.at(lx, lz + 1).flowVel + chunk.at(lx + 1, lz + 1).flowVel);
                const f32 x0 = static_cast<f32>(lx);
                const f32 x1 = x0 + 1.0f;
                const f32 z0 = static_cast<f32>(lz);
                const f32 z1 = z0 + 1.0f;
                glm::vec3 n = glm::cross(glm::vec3{0.0f, y01 - y00, 1.0f}, glm::vec3{1.0f, y10 - y00, 0.0f});
                const f32 nl = glm::length(n);
                n = (nl > 1e-5f) ? (n / nl) : glm::vec3{0.0f, 1.0f, 0.0f};
                if (n.y < 0.0f) n = -n;
                addWaterQuad({x0, y00, z0}, {x0, y01, z1}, {x1, y11, z1}, {x1, y10, z0},
                             n, oceanM, avgD, fv);
            }
        }

        // 6b. Subsurface tunnel / cave water sheets + waterfall drop curtains
        if (caveWaterCells != nullptr && !caveWaterCells->empty()) {
            const f32 originX = static_cast<f32>(chunk.coord().x * kChunkSize);
            const f32 originZ = static_cast<f32>(chunk.coord().z * kChunkSize);
            for (const CaveWaterCell& cell : *caveWaterCells) {
                if (cell.waterDepth <= kMinWaterVis) {
                    continue;
                }
                const f32 x0 = static_cast<f32>(cell.wx) - originX;
                const f32 z0 = static_cast<f32>(cell.wz) - originZ;
                const f32 x1 = x0 + 1.0f;
                const f32 z1 = z0 + 1.0f;
                const f32 surfY = std::min(cell.surfaceY(), cell.ceilY - 0.04f);
                // Skip top sheet only if completely pressurized against the stone ceiling
                if (surfY < cell.ceilY - 0.045f || cell.waterDepth < cell.capacity() - 0.05f) {
                    addWaterQuad({x0, surfY, z0}, {x0, surfY, z1}, {x1, surfY, z1}, {x1, surfY, z0},
                                 {0.0f, 1.0f, 0.0f}, 0.0f, cell.waterDepth, cell.flowVelXZ);
                }
                // Check for a waterfall drop into a deeper adjacent cave cell (> 0.45m drop)
                for (const CaveWaterCell& nb : *caveWaterCells) {
                    const i32 dx = nb.wx - cell.wx;
                    const i32 dz = nb.wz - cell.wz;
                    if (std::abs(dx) + std::abs(dz) != 1) continue;
                    const f32 nbY = nb.surfaceY();
                    if (surfY - nbY <= 0.45f) continue;
                    const glm::vec2 wfVel{static_cast<f32>(dx) * 1.5f, static_cast<f32>(dz) * 1.5f};
                    if (dx == 1) {
                        addWaterQuad({x1, surfY, z0}, {x1, nbY, z0}, {x1, nbY, z1}, {x1, surfY, z1},
                                     {1.0f, 0.0f, 0.0f}, 0.0f, 0.35f, wfVel);
                    } else if (dx == -1) {
                        addWaterQuad({x0, surfY, z1}, {x0, nbY, z1}, {x0, nbY, z0}, {x0, surfY, z0},
                                     {-1.0f, 0.0f, 0.0f}, 0.0f, 0.35f, wfVel);
                    } else if (dz == 1) {
                        addWaterQuad({x0, surfY, z1}, {x0, nbY, z1}, {x1, nbY, z1}, {x1, surfY, z1},
                                     {0.0f, 0.0f, 1.0f}, 0.0f, 0.35f, wfVel);
                    } else if (dz == -1) {
                        addWaterQuad({x1, surfY, z0}, {x1, nbY, z0}, {x0, nbY, z0}, {x0, surfY, z0},
                                     {0.0f, 0.0f, -1.0f}, 0.0f, 0.35f, wfVel);
                    }
                }
            }
        }
    }

    return out;
}

} // namespace voxel
