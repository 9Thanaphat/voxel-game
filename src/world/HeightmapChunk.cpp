#include "world/HeightmapChunk.hpp"

#include <glm/geometric.hpp>

#include <algorithm>
#include <cmath>
#include <limits>

namespace voxel {

void HeightmapChunk::recomputeBounds() noexcept {
    f32 mn = std::numeric_limits<f32>::max();
    f32 mx = std::numeric_limits<f32>::lowest();
    for (const TerrainVertexSample& s : samples_) {
        mn = std::min(mn, s.height);
        mx = std::max(mx, s.height);
    }
    minHeight_ = mn;
    maxHeight_ = mx;
}

f32 interpolateTerrainCellHeight(
    f32 h00,
    f32 h01,
    f32 h11,
    f32 h10,
    f32 fx,
    f32 fz) noexcept {
    fx = std::clamp(fx, 0.0f, 1.0f);
    fz = std::clamp(fz, 0.0f, 1.0f);
    if (chooseTerrainQuadFlip(h00, h01, h11, h10)) {
        // Diagonal (0,1) -- (1,0): fx + fz == 1
        if (fx + fz <= 1.0f) {
            return h00 + (h10 - h00) * fx + (h01 - h00) * fz;
        }
        return h11 + (h01 - h11) * (1.0f - fx) + (h10 - h11) * (1.0f - fz);
    }
    // Diagonal (0,0) -- (1,1): fx == fz
    if (fx <= fz) {
        return h00 + (h01 - h00) * fz + (h11 - h01) * fx;
    }
    return h00 + (h10 - h00) * fx + (h11 - h10) * fz;
}

f32 HeightmapChunk::sampleLocalTriangleHeight(f32 fx, f32 fz, i32 cellSize) const noexcept {
    const f32 cx = std::clamp(fx, 0.0f, static_cast<f32>(kChunkSize));
    const f32 cz = std::clamp(fz, 0.0f, static_cast<f32>(kChunkSize));
    const i32 spacing = std::clamp(cellSize, 1, kChunkSize);
    const i32 cellsPerAxis = (kChunkSize + spacing - 1) / spacing;
    const i32 cellX = std::min(static_cast<i32>(std::floor(cx / static_cast<f32>(spacing))),
                               cellsPerAxis - 1);
    const i32 cellZ = std::min(static_cast<i32>(std::floor(cz / static_cast<f32>(spacing))),
                               cellsPerAxis - 1);
    const i32 x0 = cellX * spacing;
    const i32 z0 = cellZ * spacing;
    const i32 x1 = std::min(x0 + spacing, kChunkSize);
    const i32 z1 = std::min(z0 + spacing, kChunkSize);
    const f32 tx = (cx - static_cast<f32>(x0)) / static_cast<f32>(std::max(x1 - x0, 1));
    const f32 tz = (cz - static_cast<f32>(z0)) / static_cast<f32>(std::max(z1 - z0, 1));

    const f32 h00 = at(x0, z0).height;
    const f32 h01 = at(x0, z1).height;
    const f32 h11 = at(x1, z1).height;
    const f32 h10 = at(x1, z0).height;

    return interpolateTerrainCellHeight(h00, h01, h11, h10, tx, tz);
}

glm::vec3 HeightmapChunk::sampleLocalNormal(f32 fx, f32 fz) const noexcept {
    const i32 ix = std::clamp(static_cast<i32>(std::lround(fx)), 0, kChunkSize);
    const i32 iz = std::clamp(static_cast<i32>(std::lround(fz)), 0, kChunkSize);

    const i32 xl = std::max(0, ix - 1);
    const i32 xr = std::min(kChunkSize, ix + 1);
    const i32 zd = std::max(0, iz - 1);
    const i32 zu = std::min(kChunkSize, iz + 1);

    const f32 dx = static_cast<f32>(xr - xl);
    const f32 dz = static_cast<f32>(zu - zd);
    const f32 dHx = (at(xr, iz).height - at(xl, iz).height) / std::max(dx, 1.0f);
    const f32 dHz = (at(ix, zu).height - at(ix, zd).height) / std::max(dz, 1.0f);

    return glm::normalize(glm::vec3{-dHx, 1.0f, -dHz});
}

std::shared_ptr<HeightmapChunk> generateHeightmapChunk(
    const TerrainGenerator& generator,
    ColumnCoord coord) {
    auto chunk = std::make_shared<HeightmapChunk>(coord);
    const i32 baseX = coord.x * kChunkSize;
    const i32 baseZ = coord.z * kChunkSize;

    for (i32 lz = 0; lz < kTerrainSamplesPerSide; ++lz) {
        const f32 wz = static_cast<f32>(baseZ + lz);
        for (i32 lx = 0; lx < kTerrainSamplesPerSide; ++lx) {
            const f32 wx = static_cast<f32>(baseX + lx);
            const SurfaceSample s = generator.sampleSurface(wx, wz);

            TerrainVertexSample v{};
            // Offset +1.0 so the visual heightmap aligns with the historical voxel surface top
            v.baseHeight = s.baseHeight + 1.0f;
            v.height = v.baseHeight;
            v.temperature = s.temperature;
            v.moisture = std::clamp(0.5f - s.erosion * 0.45f, 0.0f, 1.0f);
            v.paintDirt = 0.0f;
            v.biome = s.biome;
            chunk->at(lx, lz) = v;
        }
    }

    chunk->recomputeBounds();
    return chunk;
}

f32 softBrushFalloff(f32 dist, f32 radius) noexcept {
    if (radius <= 1e-4f || dist >= radius) {
        return 0.0f;
    }
    const f32 t = 1.0f - std::clamp(dist / radius, 0.0f, 1.0f);
    // Smooth cosine/cubic falloff like Valheim's hoe/pickaxe brush
    return t * t * (3.0f - 2.0f * t);
}

std::optional<TerrainRaycastHit> raycastHeightmap(
    const glm::vec3& origin,
    const glm::vec3& rawDirection,
    f32 maxDistance,
    const HeightSamplerFn& sampleHeight) {
    if (!sampleHeight || maxDistance <= 0.0f) {
        return std::nullopt;
    }
    const f32 dirLen = glm::length(rawDirection);
    if (dirLen <= 1e-6f) {
        return std::nullopt;
    }
    const glm::vec3 dir = rawDirection / dirLen;

    constexpr f32 kStep = 0.25f;
    f32 prevT = 0.0f;
    const auto startH = sampleHeight(origin.x, origin.z);
    if (!startH.has_value()) {
        return std::nullopt;
    }
    f32 prevDiff = origin.y - *startH;

    for (f32 t = kStep; t <= maxDistance; t += kStep) {
        const glm::vec3 p = origin + dir * t;
        const auto hOpt = sampleHeight(p.x, p.z);
        if (!hOpt.has_value()) {
            break;
        }
        const f32 diff = p.y - *hOpt;
        if (prevDiff >= 0.0f && diff <= 0.0f) {
            // Binary refine crossing point
            f32 lo = prevT;
            f32 hi = t;
            for (int iter = 0; iter < 6; ++iter) {
                const f32 mid = 0.5f * (lo + hi);
                const glm::vec3 mp = origin + dir * mid;
                const auto mh = sampleHeight(mp.x, mp.z);
                if (!mh.has_value()) {
                    break;
                }
                if (mp.y - *mh >= 0.0f) {
                    lo = mid;
                } else {
                    hi = mid;
                }
            }

            const f32 hitT = 0.5f * (lo + hi);
            const glm::vec3 hitP = origin + dir * hitT;
            const f32 hitY = sampleHeight(hitP.x, hitP.z).value_or(hitP.y);

            constexpr f32 kEps = 0.35f;
            const f32 hxL = sampleHeight(hitP.x - kEps, hitP.z).value_or(hitY);
            const f32 hxR = sampleHeight(hitP.x + kEps, hitP.z).value_or(hitY);
            const f32 hzD = sampleHeight(hitP.x, hitP.z - kEps).value_or(hitY);
            const f32 hzU = sampleHeight(hitP.x, hitP.z + kEps).value_or(hitY);
            const glm::vec3 normal = glm::normalize(glm::vec3{
                -(hxR - hxL) / (2.0f * kEps),
                1.0f,
                -(hzU - hzD) / (2.0f * kEps),
            });

            return TerrainRaycastHit{glm::vec3{hitP.x, hitY, hitP.z}, normal, hitT};
        }

        prevT = t;
        prevDiff = diff;
    }

    return std::nullopt;
}

} // namespace voxel
