#include "world/ChunkSurfaceNets.hpp"
#include "world/VoronoiFracture.hpp"

#include <glm/geometric.hpp>

#include <array>
#include <cmath>
#include <cstddef>

namespace voxel {
namespace {

// 1-meter cells (one per voxel), plus a +1 halo cell per axis so adjacent chunks
// share bit-identical boundary quads. Grid corners sit on voxel corners.
constexpr i32 kBaseCells = kChunkSize;      // 16
constexpr i32 kCells = kBaseCells + 1;      // 17 (with +1 halo)
constexpr i32 kCorners = kCells + 1;        // 18

constexpr std::array<std::array<i32, 3>, 8> kCornerOff{{
    {{0, 0, 0}}, {{1, 0, 0}}, {{0, 1, 0}}, {{1, 1, 0}},
    {{0, 0, 1}}, {{1, 0, 1}}, {{0, 1, 1}}, {{1, 1, 1}},
}};

constexpr std::array<std::array<i32, 2>, 12> kEdge{{
    {{0, 1}}, {{2, 3}}, {{4, 5}}, {{6, 7}}, // X edges
    {{0, 2}}, {{1, 3}}, {{4, 6}}, {{5, 7}}, // Y edges
    {{0, 4}}, {{1, 5}}, {{2, 6}}, {{3, 7}}, // Z edges
}};

/// Solid terrain occupies the density field; air and water do not (water is a
/// separate isosurface handled in a later phase).
[[nodiscard]] constexpr bool terrainSolid(BlockId id) noexcept {
    return coversBottomFace(id); // base != Air && base != Water
}

[[nodiscard]] constexpr bool dirtLike(BlockId id) noexcept {
    switch (baseBlock(id)) {
        case BlockId::Dirt:
        case BlockId::Grass:
        case BlockId::Sand:
        case BlockId::Gravel:
        case BlockId::Clay:
        case BlockId::Farmland:
        case BlockId::FarmlandWet:
            return true;
        default:
            return false;
    }
}

} // namespace

TerrainMeshData buildChunkSurfaceNets(const ChunkNeighborhood& nb, f32 waterLevelY, const ColumnMeta* column) {
    TerrainMeshData out;
    const Chunk* center = nb.center();
    if (center == nullptr || center->isUniformAir()) {
        return out;
    }
    const i32 originX = center->coord().x * kChunkSize;
    const i32 originY = center->coord().y * kChunkSize;
    const i32 originZ = center->coord().z * kChunkSize;

    // Column top surface Y (chunk-local) per grid column, for side-face dirt/rock strata.
    std::array<f32, static_cast<std::size_t>(kCells * kCells)> colTopLocal{};
    for (i32 iz = 0; iz < kCells; ++iz) {
        for (i32 ix = 0; ix < kCells; ++ix) {
            i32 topY = -1;
            for (i32 iy = 0; iy < kChunkSize; ++iy) {
                if (terrainSolid(nb.sample(ix, iy, iz))) {
                    topY = iy;
                }
            }
            colTopLocal[static_cast<std::size_t>(ix + iz * kCells)] = static_cast<f32>(topY + 1);
        }
    }

    // 1. Density at every grid corner: average solid occupancy of the 8 voxels
    //    surrounding the corner. Value in [-0.5, +0.5]; positive = solid side.
    std::array<f32, static_cast<std::size_t>(kCorners * kCorners * kCorners)> density{};
    const auto dAt = [&](i32 cx, i32 cy, i32 cz) noexcept -> f32 {
        return density[static_cast<std::size_t>(cx + cy * kCorners + cz * kCorners * kCorners)];
    };
    for (i32 cz = 0; cz < kCorners; ++cz) {
        for (i32 cy = 0; cy < kCorners; ++cy) {
            for (i32 cx = 0; cx < kCorners; ++cx) {
                f32 solid = 0.0f;
                for (i32 dz = -1; dz <= 0; ++dz) {
                    for (i32 dy = -1; dy <= 0; ++dy) {
                        for (i32 dx = -1; dx <= 0; ++dx) {
                            const i32 sx = cx + dx;
                            const i32 sy = cy + dy;
                            const i32 sz = cz + dz;
                            const BlockId b = nb.sample(sx, sy, sz);
                            if (terrainSolid(b)) {
                                // Continuous Voronoi-carved corner solidity: carves organic rocky
                                // depressions on the exact dug side with ZERO boxy cube pop-in!
                                const BlockVoronoiState vState = nb.sampleVoronoiState(sx, sy, sz);
                                if (!vState.intact()) {
                                    const glm::vec3 corner01{
                                        static_cast<f32>(-dx),
                                        static_cast<f32>(-dy),
                                        static_cast<f32>(-dz),
                                    };
                                    solid += evaluateVoronoiCornerSolidity(
                                        originX + sx, originY + sy, originZ + sz, corner01, vState);
                                } else {
                                    const u8 carve = nb.sampleCarve(sx, sy, sz);
                                    solid += static_cast<f32>(255U - carve) * (1.0f / 255.0f);
                                }
                            }
                        }
                    }
                }
                density[static_cast<std::size_t>(cx + cy * kCorners + cz * kCorners * kCorners)] =
                    solid * 0.125f - 0.5f;
            }
        }
    }

    // 2. One smooth vertex per active cell (mean of all sign-changing edge crossings).
    std::array<i32, static_cast<std::size_t>(kCells * kCells * kCells)> cellVert{};
    cellVert.fill(-1);
    const auto vIdx = [&](i32 ix, i32 iy, i32 iz) noexcept -> i32& {
        return cellVert[static_cast<std::size_t>(ix + iy * kCells + iz * kCells * kCells)];
    };

    out.vertices.reserve(2048U);
    out.indices.reserve(6144U);

    for (i32 iz = 0; iz < kCells; ++iz) {
        for (i32 iy = 0; iy < kCells; ++iy) {
            for (i32 ix = 0; ix < kCells; ++ix) {
                f32 cd[8]{};
                u32 mask = 0U;
                for (i32 k = 0; k < 8; ++k) {
                    cd[k] = dAt(ix + kCornerOff[static_cast<std::size_t>(k)][0],
                                iy + kCornerOff[static_cast<std::size_t>(k)][1],
                                iz + kCornerOff[static_cast<std::size_t>(k)][2]);
                    if (cd[k] > 0.0f) {
                        mask |= (1U << k);
                    }
                }
                if (mask == 0U || mask == 0xFFU) {
                    continue;
                }

                glm::vec3 sum{0.0f};
                i32 count = 0;
                for (const auto& e : kEdge) {
                    const f32 d0 = cd[static_cast<std::size_t>(e[0])];
                    const f32 d1 = cd[static_cast<std::size_t>(e[1])];
                    if ((d0 > 0.0f) == (d1 > 0.0f)) {
                        continue;
                    }
                    const f32 denom = d0 - d1;
                    const f32 t = (std::abs(denom) > 1e-6f) ? std::clamp(d0 / denom, 0.0f, 1.0f) : 0.5f;
                    const glm::vec3 p0{
                        static_cast<f32>(kCornerOff[static_cast<std::size_t>(e[0])][0]),
                        static_cast<f32>(kCornerOff[static_cast<std::size_t>(e[0])][1]),
                        static_cast<f32>(kCornerOff[static_cast<std::size_t>(e[0])][2]),
                    };
                    const glm::vec3 p1{
                        static_cast<f32>(kCornerOff[static_cast<std::size_t>(e[1])][0]),
                        static_cast<f32>(kCornerOff[static_cast<std::size_t>(e[1])][1]),
                        static_cast<f32>(kCornerOff[static_cast<std::size_t>(e[1])][2]),
                    };
                    sum += p0 + (p1 - p0) * t;
                    ++count;
                }
                const glm::vec3 avg = (count > 0) ? (sum / static_cast<f32>(count)) : glm::vec3{0.5f, 0.5f, 0.5f};
                const glm::vec3 pos{
                    static_cast<f32>(ix) + avg.x,
                    static_cast<f32>(iy) + avg.y,
                    static_cast<f32>(iz) + avg.z,
                };

                // Material blend matching the terrain shader: 0 = grass, 0.5 = dirt, 1.0 = rock.
                // Skip buried subsurface Dirt/Clay/Sand sitting beneath an intact solid block so
                // gentle grassy hills never show zebra-like brown contour stripes at integer Y steps!
                f32 materialSum = 0.0f;
                f32 materialCount = 0.0f;
                bool anyExposedDirt = false;
                for (i32 dz = 0; dz <= 1; ++dz) {
                    for (i32 dy = 0; dy <= 1; ++dy) {
                        for (i32 dx = 0; dx <= 1; ++dx) {
                            const i32 sx = ix + dx;
                            const i32 sy = iy + dy;
                            const i32 sz = iz + dz;
                            const BlockId b = nb.sample(sx, sy, sz);
                            if (!terrainSolid(b)) {
                                continue;
                            }
                            const bool isPartialV = nb.sampleHasPartialVoronoi(sx, sy, sz);
                            const bool isCarved = isPartialV || nb.sampleCarve(sx, sy, sz) > 0U;
                            const BlockId base = baseBlock(b);
                            if (base == BlockId::Grass) {
                                materialSum += isCarved ? 0.58f : 0.0f;
                                materialCount += 1.0f;
                                if (isCarved) anyExposedDirt = true;
                            } else if (dirtLike(b)) {
                                // Only count Dirt as visible surface when it is actually exposed above
                                // (e.g. dug pit, desert/sand bank) — NOT buried under intact Grass!
                                const BlockId above = nb.sample(sx, sy + 1, sz);
                                const bool coveredAbove = terrainSolid(above) &&
                                    !nb.sampleHasPartialVoronoi(sx, sy + 1, sz) &&
                                    nb.sampleCarve(sx, sy + 1, sz) == 0U;
                                if (coveredAbove && !isCarved) {
                                    continue;
                                }
                                materialSum += isCarved ? 0.64f : 0.50f;
                                materialCount += 1.0f;
                                anyExposedDirt = true;
                            } else {
                                // Buried Stone right beneath intact Grass/Dirt shouldn't stripe shallow hills
                                const BlockId above = nb.sample(sx, sy + 1, sz);
                                const bool coveredAbove = terrainSolid(above) &&
                                    !nb.sampleHasPartialVoronoi(sx, sy + 1, sz) &&
                                    nb.sampleCarve(sx, sy + 1, sz) == 0U;
                                if (coveredAbove && !isCarved) {
                                    continue;
                                }
                                materialSum += 1.0f;
                                materialCount += 1.0f;
                            }
                        }
                    }
                }
                const f32 paintDirt = (materialCount > 0.0f)
                    ? (materialSum / materialCount)
                    : (anyExposedDirt ? 0.5f : 0.0f);

                                // Real biome climate (temperature, moisture) when ColumnMeta is supplied
                glm::vec2 vertClimate{0.1f, 0.55f};
                if (column != nullptr) {
                    const i32 clx = std::clamp(ix, 0, kChunkSize - 1);
                    const i32 clz = std::clamp(iz, 0, kChunkSize - 1);
                    const std::size_t cIdx = ColumnMeta::index(clx, clz);
                    vertClimate = glm::vec2{column->temperature[cIdx], column->moisture[cIdx]};
                }

                // Cell-centered trilinear density gradient (points solid -> air) across all 8 cell corners.
                // Eliminates one-sided diagonal normal bias that caused alternating grass/rock slope facets.
                const auto sampleD = [&](i32 sx, i32 sy, i32 sz) noexcept -> f32 {
                    return dAt(
                        std::clamp(sx, 0, kCorners - 1),
                        std::clamp(sy, 0, kCorners - 1),
                        std::clamp(sz, 0, kCorners - 1));
                };
                const f32 d000 = sampleD(ix,     iy,     iz    );
                const f32 d100 = sampleD(ix + 1, iy,     iz    );
                const f32 d010 = sampleD(ix,     iy + 1, iz    );
                const f32 d110 = sampleD(ix + 1, iy + 1, iz    );
                const f32 d001 = sampleD(ix,     iy,     iz + 1);
                const f32 d101 = sampleD(ix + 1, iy,     iz + 1);
                const f32 d011 = sampleD(ix,     iy + 1, iz + 1);
                const f32 d111 = sampleD(ix + 1, iy + 1, iz + 1);
                const glm::vec3 grad{
                    ((d000 + d010 + d001 + d011) - (d100 + d110 + d101 + d111)) * 0.25f,
                    ((d000 + d100 + d001 + d101) - (d010 + d110 + d011 + d111)) * 0.25f,
                    ((d000 + d100 + d010 + d110) - (d001 + d101 + d011 + d111)) * 0.25f,
                };
                const f32 gradLen = glm::length(grad);
                const glm::vec3 smoothN = (gradLen > 1e-6f) ? (grad / gradLen) : glm::vec3{0.0f, 1.0f, 0.0f};

                vIdx(ix, iy, iz) = static_cast<i32>(out.vertices.size());
                out.vertices.push_back(TerrainVertex{
                    pos,
                    smoothN,
                    paintDirt,
                    0.0f,
                    glm::vec2{
                        static_cast<f32>(originY) + colTopLocal[static_cast<std::size_t>(ix + iz * kCells)],
                        0.0f,
                    },
                    vertClimate,
                });
            }
        }
    }

    // 3. Emit a quad across every sign-changing interior grid edge.
    const auto emitEdgeQuad = [&](i32 a, i32 b, i32 c, i32 d, bool solidPositive) noexcept {
        if (a < 0 || b < 0 || c < 0 || d < 0) {
            return;
        }
        if (solidPositive) {
            out.indices.push_back(static_cast<u32>(a));
            out.indices.push_back(static_cast<u32>(b));
            out.indices.push_back(static_cast<u32>(c));
            out.indices.push_back(static_cast<u32>(a));
            out.indices.push_back(static_cast<u32>(c));
            out.indices.push_back(static_cast<u32>(d));
        } else {
            out.indices.push_back(static_cast<u32>(a));
            out.indices.push_back(static_cast<u32>(c));
            out.indices.push_back(static_cast<u32>(b));
            out.indices.push_back(static_cast<u32>(a));
            out.indices.push_back(static_cast<u32>(d));
            out.indices.push_back(static_cast<u32>(c));
        }
    };

    // X-aligned edges (shared by 4 cells in the YZ plane)
    for (i32 iy = 1; iy < kCells; ++iy) {
        for (i32 iz = 1; iz < kCells; ++iz) {
            for (i32 ix = 0; ix < kCells; ++ix) {
                const f32 d0 = dAt(ix, iy, iz);
                const f32 d1 = dAt(ix + 1, iy, iz);
                if ((d0 > 0.0f) == (d1 > 0.0f)) {
                    continue;
                }
                const i32 v0 = vIdx(ix, iy - 1, iz - 1);
                const i32 v1 = vIdx(ix, iy, iz - 1);
                const i32 v2 = vIdx(ix, iy, iz);
                const i32 v3 = vIdx(ix, iy - 1, iz);
                emitEdgeQuad(v0, v1, v2, v3, d0 > 0.0f);
            }
        }
    }

    // Y-aligned edges (shared by 4 cells in the XZ plane)
    for (i32 iy = 0; iy < kCells; ++iy) {
        for (i32 iz = 1; iz < kCells; ++iz) {
            for (i32 ix = 1; ix < kCells; ++ix) {
                const f32 d0 = dAt(ix, iy, iz);
                const f32 d1 = dAt(ix, iy + 1, iz);
                if ((d0 > 0.0f) == (d1 > 0.0f)) {
                    continue;
                }
                const i32 v0 = vIdx(ix - 1, iy, iz - 1);
                const i32 v1 = vIdx(ix - 1, iy, iz);
                const i32 v2 = vIdx(ix, iy, iz);
                const i32 v3 = vIdx(ix, iy, iz - 1);
                emitEdgeQuad(v0, v1, v2, v3, d0 > 0.0f);
            }
        }
    }

    // Z-aligned edges (shared by 4 cells in the XY plane)
    for (i32 iy = 1; iy < kCells; ++iy) {
        for (i32 iz = 0; iz < kCells; ++iz) {
            for (i32 ix = 1; ix < kCells; ++ix) {
                const f32 d0 = dAt(ix, iy, iz);
                const f32 d1 = dAt(ix, iy, iz + 1);
                if ((d0 > 0.0f) == (d1 > 0.0f)) {
                    continue;
                }
                const i32 v0 = vIdx(ix - 1, iy - 1, iz);
                const i32 v1 = vIdx(ix, iy - 1, iz);
                const i32 v2 = vIdx(ix, iy, iz);
                const i32 v3 = vIdx(ix - 1, iy, iz);
                emitEdgeQuad(v0, v1, v2, v3, d0 > 0.0f);
            }
        }
    }

    // 4. Normals were computed directly from the 3D density gradient above for seamless chunk borders.


    // 5. Flat ocean/lake water surface at `waterLevelY`, emitted only where real Water voxels exist.
    if (waterLevelY > -1e8f) {
        const f32 localWaterY = waterLevelY - static_cast<f32>(originY);
        if (localWaterY >= 0.0f && localWaterY < static_cast<f32>(kChunkSize)) {
            const i32 waterCellY = std::clamp(static_cast<i32>(std::floor(localWaterY)), 0, kChunkSize - 1);
            const glm::vec3 up{0.0f, 1.0f, 0.0f};
            for (i32 iz = 0; iz < kBaseCells; ++iz) {
                for (i32 ix = 0; ix < kBaseCells; ++ix) {
                    const f32 terrainTop = static_cast<f32>(originY) +
                        colTopLocal[static_cast<std::size_t>(ix + iz * kCells)];
                    if (terrainTop >= waterLevelY) {
                        continue; // Terrain pokes above the water.
                    }
                    // Verify actual Water voxel exists here so dry carved pits never show fake sea planes!
                    const bool hasWaterHere =
                        baseBlock(center->get(ix, waterCellY, iz)) == BlockId::Water ||
                        baseBlock(nb.sample(ix, waterCellY - 1, iz)) == BlockId::Water;
                    if (!hasWaterHere) {
                        continue;
                    }
                    const f32 depth = waterLevelY - terrainTop;
                    const f32 x0 = static_cast<f32>(ix);
                    const f32 x1 = static_cast<f32>(ix + 1);
                    const f32 z0 = static_cast<f32>(iz);
                    const f32 z1 = static_cast<f32>(iz + 1);
                    const u32 base = static_cast<u32>(out.waterVertices.size());
                    const glm::vec2 flow{0.0f};
                    glm::vec2 climate{0.1f, 0.55f};
                    if (column != nullptr) {
                        const std::size_t cIdx = ColumnMeta::index(ix, iz);
                        climate = glm::vec2{column->temperature[cIdx], column->moisture[cIdx]};
                    }
                    // paintDirt = 1.0 marks seawater in terrain.frag for rich blue depth absorption.
                    out.waterVertices.push_back(TerrainVertex{{x0, localWaterY, z0}, up, 1.0f, depth, flow, climate});
                    out.waterVertices.push_back(TerrainVertex{{x0, localWaterY, z1}, up, 1.0f, depth, flow, climate});
                    out.waterVertices.push_back(TerrainVertex{{x1, localWaterY, z1}, up, 1.0f, depth, flow, climate});
                    out.waterVertices.push_back(TerrainVertex{{x1, localWaterY, z0}, up, 1.0f, depth, flow, climate});
                    out.waterIndices.push_back(base + 0U);
                    out.waterIndices.push_back(base + 1U);
                    out.waterIndices.push_back(base + 2U);
                    out.waterIndices.push_back(base + 0U);
                    out.waterIndices.push_back(base + 2U);
                    out.waterIndices.push_back(base + 3U);
                }
            }
        }
    }

    // 6. Elevated VoxelWaterSim pools/canals/waterfalls above sea level using real waterMass.
    if (!center->isUniformAir()) {
        const glm::vec3 up{0.0f, 1.0f, 0.0f};
        for (i32 iy = 0; iy < kBaseCells; ++iy) {
            const f32 wy = static_cast<f32>(originY + iy);
            for (i32 iz = 0; iz < kBaseCells; ++iz) {
                for (i32 ix = 0; ix < kBaseCells; ++ix) {
                    if (baseBlock(center->get(ix, iy, iz)) != BlockId::Water) continue;
                    // Skip cells already covered by the flat sea-level sheet
                    if (waterLevelY > -1e8f && wy < waterLevelY - 0.1f && wy + 1.0f >= waterLevelY - 0.1f) {
                        continue;
                    }
                    if (baseBlock(nb.sample(ix, iy + 1, iz)) == BlockId::Water) {
                        continue;
                    }
                    const f32 massFrac = static_cast<f32>(center->getWaterMass(ix, iy, iz)) / 255.0f;
                    const f32 localTop = static_cast<f32>(iy) + std::clamp(massFrac * 0.85f + 0.05f, 0.08f, 0.88f);
                    const f32 x0 = static_cast<f32>(ix);
                    const f32 x1 = static_cast<f32>(ix + 1);
                    const f32 z0 = static_cast<f32>(iz);
                    const f32 z1 = static_cast<f32>(iz + 1);
                    const u32 base = static_cast<u32>(out.waterVertices.size());
                    const glm::vec2 flow{0.0f};
                    glm::vec2 climate{0.1f, 0.55f};
                    if (column != nullptr) {
                        const std::size_t cIdx = ColumnMeta::index(ix, iz);
                        climate = glm::vec2{column->temperature[cIdx], column->moisture[cIdx]};
                    }
                    out.waterVertices.push_back(TerrainVertex{{x0, localTop, z0}, up, 0.0f, massFrac, flow, climate});
                    out.waterVertices.push_back(TerrainVertex{{x0, localTop, z1}, up, 0.0f, massFrac, flow, climate});
                    out.waterVertices.push_back(TerrainVertex{{x1, localTop, z1}, up, 0.0f, massFrac, flow, climate});
                    out.waterVertices.push_back(TerrainVertex{{x1, localTop, z0}, up, 0.0f, massFrac, flow, climate});
                    out.waterIndices.push_back(base + 0U);
                    out.waterIndices.push_back(base + 1U);
                    out.waterIndices.push_back(base + 2U);
                    out.waterIndices.push_back(base + 0U);
                    out.waterIndices.push_back(base + 2U);
                    out.waterIndices.push_back(base + 3U);
                }
            }
        }
    }

    return out;
}

} // namespace voxel
