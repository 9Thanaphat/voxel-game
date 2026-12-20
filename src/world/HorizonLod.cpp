#include "world/HorizonLod.hpp"

#include <glm/geometric.hpp>

#include <array>

namespace voxel {

glm::vec3 lodBlockColor(BlockId id) noexcept {
    switch (id) {
        case BlockId::Grass:      return {0.32f, 0.66f, 0.26f};
        case BlockId::Dirt:       return {0.49f, 0.35f, 0.22f};
        case BlockId::Stone:      return {0.50f, 0.52f, 0.55f};
        case BlockId::Sand:       return {0.86f, 0.80f, 0.56f};
        case BlockId::Water:      return {0.18f, 0.48f, 0.78f};
        case BlockId::Wood:       return {0.44f, 0.30f, 0.18f};
        case BlockId::Leaves:     return {0.20f, 0.50f, 0.20f};
        case BlockId::Snow:       return {0.92f, 0.95f, 0.98f};
        case BlockId::DeepStone:  return {0.30f, 0.32f, 0.37f};
        case BlockId::Gravel:     return {0.57f, 0.55f, 0.52f};
        case BlockId::Ice:        return {0.66f, 0.86f, 0.96f};
        default:                  return {0.50f, 0.52f, 0.55f};
    }
}

LodMeshData buildLodTileMesh(const TerrainGenerator& generator, LodCoord coord) {
    constexpr i32 kGrid = kLodCells + 1; // 17x17 corners
    constexpr f32 kStepF = static_cast<f32>(kLodStep);
    constexpr f32 kSkirtDrop = 16.0f;

    const f32 baseX = static_cast<f32>(coord.x * kLodTileBlocks);
    const f32 baseZ = static_cast<f32>(coord.z * kLodTileBlocks);
    const f32 waterSurfaceY =
        static_cast<f32>(generator.config().waterLevel) - (1.0f - kWaterSurfaceHeight);

    auto gridIdx = [](i32 gx, i32 gz) noexcept -> std::size_t {
        return static_cast<std::size_t>(gx + gz * kGrid);
    };

    std::array<f32, static_cast<std::size_t>(kGrid * kGrid)> heights{};
    std::array<glm::vec3, static_cast<std::size_t>(kGrid * kGrid)> normals{};

    auto sampleCornerHeight = [&](f32 wx, f32 wz) noexcept -> f32 {
        const f32 h = generator.sampleSurface(wx, wz).baseHeight;
        return (h < static_cast<f32>(generator.config().waterLevel)) ? waterSurfaceY : h;
    };

    for (i32 gz = 0; gz < kGrid; ++gz) {
        const f32 wz = baseZ + static_cast<f32>(gz) * kStepF;
        for (i32 gx = 0; gx < kGrid; ++gx) {
            const f32 wx = baseX + static_cast<f32>(gx) * kStepF;
            heights[gridIdx(gx, gz)] = sampleCornerHeight(wx, wz);
        }
    }

    // Smooth finite-difference corner normals aligned seamlessly across tile edges
    for (i32 gz = 0; gz < kGrid; ++gz) {
        const f32 wz = baseZ + static_cast<f32>(gz) * kStepF;
        for (i32 gx = 0; gx < kGrid; ++gx) {
            const f32 wx = baseX + static_cast<f32>(gx) * kStepF;
            const f32 hL = (gx > 0) ? heights[gridIdx(gx - 1, gz)]
                                    : sampleCornerHeight(wx - kStepF, wz);
            const f32 hR = (gx + 1 < kGrid) ? heights[gridIdx(gx + 1, gz)]
                                            : sampleCornerHeight(wx + kStepF, wz);
            const f32 hD = (gz > 0) ? heights[gridIdx(gx, gz - 1)]
                                    : sampleCornerHeight(wx, wz - kStepF);
            const f32 hU = (gz + 1 < kGrid) ? heights[gridIdx(gx, gz + 1)]
                                            : sampleCornerHeight(wx, wz + kStepF);

            normals[gridIdx(gx, gz)] = glm::normalize(
                glm::vec3{hL - hR, 2.0f * kStepF, hD - hU});
        }
    }

    LodMeshData mesh;
    mesh.vertices.reserve(static_cast<std::size_t>(kLodCells * kLodCells * 4 + kLodCells * 16));
    mesh.indices.reserve(static_cast<std::size_t>(kLodCells * kLodCells * 6 + kLodCells * 24));

    auto pushQuad = [&](const LodVertex& v0, const LodVertex& v1,
                        const LodVertex& v2, const LodVertex& v3) {
        const auto base = static_cast<u32>(mesh.vertices.size());
        mesh.vertices.push_back(v0);
        mesh.vertices.push_back(v1);
        mesh.vertices.push_back(v2);
        mesh.vertices.push_back(v3);
        mesh.indices.insert(
            mesh.indices.end(),
            {base + 0U, base + 1U, base + 2U, base + 2U, base + 3U, base + 0U});
    };

    for (i32 cz = 0; cz < kLodCells; ++cz) {
        const f32 z0 = baseZ + static_cast<f32>(cz) * kStepF;
        const f32 z1 = z0 + kStepF;
        for (i32 cx = 0; cx < kLodCells; ++cx) {
            const f32 x0 = baseX + static_cast<f32>(cx) * kStepF;
            const f32 x1 = x0 + kStepF;

            f32 centerH = 0.0f;
            f32 centerSlope = 0.0f;
            const BlockId bid = generator.sampleLodSurfaceBlock(
                x0 + kStepF * 0.5f, z0 + kStepF * 0.5f, centerH, centerSlope);
            const glm::vec3 color = lodBlockColor(bid);

            const std::size_t i00 = gridIdx(cx, cz);
            const std::size_t i10 = gridIdx(cx + 1, cz);
            const std::size_t i11 = gridIdx(cx + 1, cz + 1);
            const std::size_t i01 = gridIdx(cx, cz + 1);

            // CCW when viewed from +Y: (x0,z1) -> (x1,z1) -> (x1,z0) -> (x0,z0)
            pushQuad(
                LodVertex{{x0, heights[i01], z1}, normals[i01], color},
                LodVertex{{x1, heights[i11], z1}, normals[i11], color},
                LodVertex{{x1, heights[i10], z0}, normals[i10], color},
                LodVertex{{x0, heights[i00], z0}, normals[i00], color});
        }
    }

    // Perimeter skirts prevent hairline gaps between distant tiles
    auto addSkirt = [&](f32 xA, f32 zA, f32 hA, const glm::vec3& nA,
                        f32 xB, f32 zB, f32 hB, const glm::vec3& nB) {
        f32 ch = 0.0f;
        f32 cs = 0.0f;
        const BlockId bid = generator.sampleLodSurfaceBlock(
            (xA + xB) * 0.5f, (zA + zB) * 0.5f, ch, cs);
        const glm::vec3 color = lodBlockColor(bid) * 0.85f;
        pushQuad(
            LodVertex{{xA, hA - kSkirtDrop, zA}, nA, color},
            LodVertex{{xB, hB - kSkirtDrop, zB}, nB, color},
            LodVertex{{xB, hB, zB}, nB, color},
            LodVertex{{xA, hA, zA}, nA, color});
    };

    for (i32 i = 0; i < kLodCells; ++i) {
        const f32 offset0 = static_cast<f32>(i) * kStepF;
        const f32 offset1 = offset0 + kStepF;
        // North (+Z) edge
        addSkirt(baseX + offset1, baseZ + kLodTileBlocks, heights[gridIdx(i + 1, kLodCells)], normals[gridIdx(i + 1, kLodCells)],
                 baseX + offset0, baseZ + kLodTileBlocks, heights[gridIdx(i, kLodCells)], normals[gridIdx(i, kLodCells)]);
        // South (-Z) edge
        addSkirt(baseX + offset0, baseZ, heights[gridIdx(i, 0)], normals[gridIdx(i, 0)],
                 baseX + offset1, baseZ, heights[gridIdx(i + 1, 0)], normals[gridIdx(i + 1, 0)]);
        // East (+X) edge
        addSkirt(baseX + kLodTileBlocks, baseZ + offset0, heights[gridIdx(kLodCells, i)], normals[gridIdx(kLodCells, i)],
                 baseX + kLodTileBlocks, baseZ + offset1, heights[gridIdx(kLodCells, i + 1)], normals[gridIdx(kLodCells, i + 1)]);
        // West (-X) edge
        addSkirt(baseX, baseZ + offset1, heights[gridIdx(0, i + 1)], normals[gridIdx(0, i + 1)],
                 baseX, baseZ + offset0, heights[gridIdx(0, i)], normals[gridIdx(0, i)]);
    }

    return mesh;
}

} // namespace voxel
