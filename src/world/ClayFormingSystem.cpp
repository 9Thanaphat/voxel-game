#include "world/ClayFormingSystem.hpp"

#include <glm/geometric.hpp>

#include <algorithm>
#include <array>
#include <cmath>

namespace voxel {
namespace {

[[nodiscard]] constexpr std::size_t cellIdx(i32 x, i32 y, i32 z) noexcept {
    return static_cast<std::size_t>(x + kClayGrid * (z + kClayGrid * y));
}

void setMaskRing(
    std::vector<u8>& mask,
    i32 y,
    f32 outerR,
    f32 innerR,
    f32 center = 7.5f) noexcept {
    for (i32 z = 0; z < kClayGrid; ++z) {
        for (i32 x = 0; x < kClayGrid; ++x) {
            const f32 r = std::hypot(static_cast<f32>(x) - center, static_cast<f32>(z) - center);
            if (r <= outerR && r >= innerR) {
                mask[cellIdx(x, y, z)] = 1U;
            }
        }
    }
}

void setMaskDisk(std::vector<u8>& mask, i32 y, f32 radius, f32 center = 7.5f) noexcept {
    setMaskRing(mask, y, radius, -1.0f, center);
}

void setMaskRect(
    std::vector<u8>& mask,
    i32 y,
    i32 x0,
    i32 x1,
    i32 z0,
    i32 z1,
    bool hollow) noexcept {
    for (i32 z = z0; z <= z1; ++z) {
        for (i32 x = x0; x <= x1; ++x) {
            if (x < 0 || x >= kClayGrid || z < 0 || z >= kClayGrid) continue;
            if (!hollow || x == x0 || x == x1 || z == z0 || z == z1) {
                mask[cellIdx(x, y, z)] = 1U;
            }
        }
    }
}

[[nodiscard]] ClayRecipe buildRecipe(ClayRecipeId id) {
    ClayRecipe r{};
    r.id = id;
    switch (id) {
        case ClayRecipeId::CookingPot:
            r.name = "Cooking Pot";
            r.layers = 9;
            r.rawOutput = ResourceId::RawPot;
            r.outputCount = 1;
            r.mask.assign(static_cast<std::size_t>(kClayGrid * kClayGrid * r.layers), 0U);
            setMaskDisk(r.mask, 0, 4.3f);
            setMaskRing(r.mask, 1, 5.1f, 3.6f);
            setMaskRing(r.mask, 2, 5.7f, 4.2f);
            setMaskRing(r.mask, 3, 6.0f, 4.5f);
            setMaskRing(r.mask, 4, 6.0f, 4.5f);
            setMaskRing(r.mask, 5, 5.7f, 4.2f);
            setMaskRing(r.mask, 6, 5.2f, 3.7f);
            setMaskRing(r.mask, 7, 4.8f, 3.3f);
            setMaskRing(r.mask, 8, 5.3f, 3.8f); // Flared rim
            break;

        case ClayRecipeId::Bowl:
            r.name = "Bowl";
            r.layers = 5;
            r.rawOutput = ResourceId::RawBowl;
            r.outputCount = 1;
            r.mask.assign(static_cast<std::size_t>(kClayGrid * kClayGrid * r.layers), 0U);
            setMaskDisk(r.mask, 0, 3.6f);
            setMaskRing(r.mask, 1, 4.8f, 3.2f);
            setMaskRing(r.mask, 2, 5.6f, 4.1f);
            setMaskRing(r.mask, 3, 6.1f, 4.6f);
            setMaskRing(r.mask, 4, 6.4f, 5.0f);
            break;

        case ClayRecipeId::StorageJar:
            r.name = "Storage Jar";
            r.layers = 12;
            r.rawOutput = ResourceId::RawJar;
            r.outputCount = 1;
            r.mask.assign(static_cast<std::size_t>(kClayGrid * kClayGrid * r.layers), 0U);
            setMaskDisk(r.mask, 0, 3.8f);
            setMaskRing(r.mask, 1, 4.6f, 3.1f);
            setMaskRing(r.mask, 2, 5.4f, 3.9f);
            setMaskRing(r.mask, 3, 5.9f, 4.4f);
            setMaskRing(r.mask, 4, 6.1f, 4.6f);
            setMaskRing(r.mask, 5, 6.1f, 4.6f);
            setMaskRing(r.mask, 6, 5.8f, 4.3f);
            setMaskRing(r.mask, 7, 5.2f, 3.7f);
            setMaskRing(r.mask, 8, 4.3f, 2.8f);
            setMaskRing(r.mask, 9, 3.6f, 2.2f);
            setMaskRing(r.mask, 10, 3.6f, 2.2f);
            setMaskRing(r.mask, 11, 4.1f, 2.6f); // Neck lip
            break;

        case ClayRecipeId::Crucible:
            r.name = "Crucible";
            r.layers = 7;
            r.rawOutput = ResourceId::RawCrucible;
            r.outputCount = 1;
            r.mask.assign(static_cast<std::size_t>(kClayGrid * kClayGrid * r.layers), 0U);
            setMaskDisk(r.mask, 0, 3.6f);
            setMaskRing(r.mask, 1, 4.2f, 2.5f);
            setMaskRing(r.mask, 2, 4.6f, 2.8f);
            setMaskRing(r.mask, 3, 4.8f, 3.1f);
            setMaskRing(r.mask, 4, 5.0f, 3.3f);
            setMaskRing(r.mask, 5, 5.2f, 3.5f);
            setMaskRing(r.mask, 6, 5.3f, 3.6f);
            break;

        case ClayRecipeId::IngotMold:
            r.name = "Ingot Mold";
            r.layers = 4;
            r.rawOutput = ResourceId::RawIngotMold;
            r.outputCount = 1;
            r.mask.assign(static_cast<std::size_t>(kClayGrid * kClayGrid * r.layers), 0U);
            setMaskRect(r.mask, 0, 2, 13, 4, 11, false);
            setMaskRect(r.mask, 1, 2, 13, 4, 11, true);
            setMaskRect(r.mask, 2, 2, 13, 4, 11, true);
            setMaskRect(r.mask, 3, 2, 13, 4, 11, true);
            break;

        case ClayRecipeId::Bricks:
            r.name = "Clay Bricks x4";
            r.layers = 3;
            r.rawOutput = ResourceId::RawBrick;
            r.outputCount = 4;
            r.mask.assign(static_cast<std::size_t>(kClayGrid * kClayGrid * r.layers), 0U);
            for (i32 y = 0; y < 3; ++y) {
                setMaskRect(r.mask, y, 2, 6, 3, 6, false);
                setMaskRect(r.mask, y, 9, 13, 3, 6, false);
                setMaskRect(r.mask, y, 2, 6, 9, 12, false);
                setMaskRect(r.mask, y, 9, 13, 9, 12, false);
            }
            break;
    }

    r.totalVoxels = 0;
    for (u8 b : r.mask) {
        if (b != 0U) {
            ++r.totalVoxels;
        }
    }
    r.estimatedClayItems = std::max(
        1,
        (r.totalVoxels + kClayVoxelsPerItem - 1) / kClayVoxelsPerItem);
    return r;
}

void emitVoxelFace(
    ClayMeshData& out,
    const glm::vec3& p0,
    const glm::vec3& p1,
    const glm::vec3& p2,
    const glm::vec3& p3,
    const glm::vec3& normal,
    f32 excess) {
    const u32 base = static_cast<u32>(out.vertices.size());
    out.vertices.push_back(ClayVertex{p0, normal, excess});
    out.vertices.push_back(ClayVertex{p1, normal, excess});
    out.vertices.push_back(ClayVertex{p2, normal, excess});
    out.vertices.push_back(ClayVertex{p3, normal, excess});
    out.indices.push_back(base + 0U);
    out.indices.push_back(base + 1U);
    out.indices.push_back(base + 2U);
    out.indices.push_back(base + 0U);
    out.indices.push_back(base + 2U);
    out.indices.push_back(base + 3U);
}

void emitVoxelCube(
    ClayMeshData& out,
    i32 x,
    i32 y,
    i32 z,
    f32 excess,
    f32 inset,
    const auto& isOpaque) {
    const f32 halfSpan = kClayPlateSpan * 0.5f;
    const f32 x0 = static_cast<f32>(x) * kClayVoxelSize - halfSpan + inset;
    const f32 y0 = static_cast<f32>(y) * kClayVoxelSize + inset;
    const f32 z0 = static_cast<f32>(z) * kClayVoxelSize - halfSpan + inset;
    const f32 x1 = x0 + kClayVoxelSize - inset * 2.0f;
    const f32 y1 = y0 + kClayVoxelSize - inset * 2.0f;
    const f32 z1 = z0 + kClayVoxelSize - inset * 2.0f;

    if (!isOpaque(x, y, z + 1)) {
        emitVoxelFace(out, {x0, y0, z1}, {x1, y0, z1}, {x1, y1, z1}, {x0, y1, z1}, {0, 0, 1}, excess);
    }
    if (!isOpaque(x, y, z - 1)) {
        emitVoxelFace(out, {x1, y0, z0}, {x0, y0, z0}, {x0, y1, z0}, {x1, y1, z0}, {0, 0, -1}, excess);
    }
    if (!isOpaque(x + 1, y, z)) {
        emitVoxelFace(out, {x1, y0, z1}, {x1, y0, z0}, {x1, y1, z0}, {x1, y1, z1}, {1, 0, 0}, excess);
    }
    if (!isOpaque(x - 1, y, z)) {
        emitVoxelFace(out, {x0, y0, z0}, {x0, y0, z1}, {x0, y1, z1}, {x0, y1, z0}, {-1, 0, 0}, excess);
    }
    if (!isOpaque(x, y + 1, z)) {
        emitVoxelFace(out, {x0, y1, z1}, {x1, y1, z1}, {x1, y1, z0}, {x0, y1, z0}, {0, 1, 0}, excess);
    }
    if (!isOpaque(x, y - 1, z)) {
        emitVoxelFace(out, {x0, y0, z0}, {x1, y0, z0}, {x1, y0, z1}, {x0, y0, z1}, {0, -1, 0}, excess);
    }
}

} // namespace

const std::array<ClayRecipeId, kClayRecipeCount>& allClayRecipeIds() noexcept {
    static constexpr std::array<ClayRecipeId, kClayRecipeCount> kIds = {{
        ClayRecipeId::CookingPot,
        ClayRecipeId::Bowl,
        ClayRecipeId::StorageJar,
        ClayRecipeId::Crucible,
        ClayRecipeId::IngotMold,
        ClayRecipeId::Bricks,
    }};
    return kIds;
}

const ClayRecipe& clayRecipe(ClayRecipeId id) {
    static const std::array<ClayRecipe, kClayRecipeCount> kCatalog = {{
        buildRecipe(ClayRecipeId::CookingPot),
        buildRecipe(ClayRecipeId::Bowl),
        buildRecipe(ClayRecipeId::StorageJar),
        buildRecipe(ClayRecipeId::Crucible),
        buildRecipe(ClayRecipeId::IngotMold),
        buildRecipe(ClayRecipeId::Bricks),
    }};
    const std::size_t idx = std::min(static_cast<std::size_t>(id), kClayRecipeCount - 1U);
    return kCatalog[idx];
}

ClayWorkpiece makeClayWorkpiece(ClayRecipeId id) {
    const ClayRecipe& rec = clayRecipe(id);
    ClayWorkpiece w{};
    w.recipe = id;
    w.voxels.assign(static_cast<std::size_t>(kClayGrid * kClayGrid * rec.layers), 0U);
    return w;
}

i32 applyClayVoxelBrush(
    ClayWorkpiece& work,
    i32 cx,
    i32 cy,
    i32 cz,
    i32 brushSize,
    bool carve) noexcept {
    const ClayRecipe& rec = clayRecipe(work.recipe);
    if (cy < 0 || cy >= rec.layers) {
        return 0;
    }
    // Enforce Vintage Story bottom-up layering: cannot place above currentLayer.
    if (!carve && cy > work.currentLayer) {
        return 0;
    }
    const i32 bs = std::clamp(brushSize, 1, 3);
    const i32 lo = (bs == 1) ? 0 : -1;
    const i32 hi = (bs == 3) ? 1 : 0;

    i32 delta = 0;
    for (i32 dz = lo; dz <= hi; ++dz) {
        for (i32 dx = lo; dx <= hi; ++dx) {
            const i32 x = cx + dx;
            const i32 z = cz + dz;
            if (x < 0 || x >= kClayGrid || z < 0 || z >= kClayGrid) {
                continue;
            }
            const std::size_t idx = cellIdx(x, cy, z);
            if (carve) {
                if (work.voxels[idx] != 0U) {
                    work.voxels[idx] = 0U;
                    --delta;
                }
            } else {
                if (work.voxels[idx] == 0U) {
                    work.voxels[idx] = 1U;
                    ++delta;
                }
            }
        }
    }
    recomputeClayState(work);
    return delta;
}

void recomputeClayState(ClayWorkpiece& work) noexcept {
    const ClayRecipe& rec = clayRecipe(work.recipe);
    i32 filled = 0;
    i32 excess = 0;
    i32 firstIncomplete = rec.layers;

    for (i32 y = 0; y < rec.layers; ++y) {
        bool layerDone = true;
        for (i32 z = 0; z < kClayGrid; ++z) {
            for (i32 x = 0; x < kClayGrid; ++x) {
                const bool need = rec.needs(x, y, z);
                const bool have = work.has(x, y, z);
                if (need && have) {
                    ++filled;
                } else if (need && !have) {
                    layerDone = false;
                } else if (!need && have) {
                    ++excess;
                    layerDone = false;
                }
            }
        }
        if (!layerDone && firstIncomplete == rec.layers) {
            firstIncomplete = y;
        }
    }

    work.filledTarget = filled;
    work.excessCount = excess;
    work.currentLayer = std::min(firstIncomplete, std::max(0, rec.layers - 1));
    if (rec.totalVoxels > 0) {
        work.matchPercent = 100.0f * (static_cast<f32>(filled) / static_cast<f32>(rec.totalVoxels));
        work.excessPercent = 100.0f * (static_cast<f32>(excess) / static_cast<f32>(rec.totalVoxels));
    } else {
        work.matchPercent = 0.0f;
        work.excessPercent = 0.0f;
    }
}

bool isClayWorkpieceComplete(const ClayWorkpiece& work) noexcept {
    const ClayRecipe& rec = clayRecipe(work.recipe);
    return rec.totalVoxels > 0 && work.filledTarget == rec.totalVoxels && work.excessCount == 0;
}

ClayMeshData buildClaySurfaceMesh(const ClayWorkpiece& work) {
    ClayMeshData out{};
    const ClayRecipe& rec = clayRecipe(work.recipe);
    const auto isOpaque = [&](i32 x, i32 y, i32 z) noexcept { return work.has(x, y, z); };
    for (i32 y = 0; y < rec.layers; ++y) {
        for (i32 z = 0; z < kClayGrid; ++z) {
            for (i32 x = 0; x < kClayGrid; ++x) {
                if (!work.has(x, y, z)) continue;
                const f32 excess = rec.needs(x, y, z) ? 0.0f : 1.0f;
                emitVoxelCube(out, x, y, z, excess, 0.0008f, isOpaque);
            }
        }
    }
    return out;
}

ClayMeshData buildClayLayerGhostMesh(const ClayWorkpiece& work) {
    ClayMeshData out{};
    const ClayRecipe& rec = clayRecipe(work.recipe);
    const i32 y = std::clamp(work.currentLayer, 0, std::max(0, rec.layers - 1));
    const auto isNeededMissing = [&](i32 x, i32 py, i32 z) noexcept {
        return py == y && rec.needs(x, py, z) && !work.has(x, py, z);
    };
    for (i32 z = 0; z < kClayGrid; ++z) {
        for (i32 x = 0; x < kClayGrid; ++x) {
            if (!isNeededMissing(x, y, z)) continue;
            // Slight inset makes each missing guide voxel read crisply like Vintage Story!
            emitVoxelCube(out, x, y, z, 0.0f, 0.0025f, [](i32, i32, i32) noexcept { return false; });
        }
    }
    return out;
}

ClayMeshData buildClayGhostMesh(ClayRecipeId id) {
    ClayMeshData out{};
    const ClayRecipe& rec = clayRecipe(id);
    const auto isNeed = [&](i32 x, i32 y, i32 z) noexcept { return rec.needs(x, y, z); };
    for (i32 y = 0; y < rec.layers; ++y) {
        for (i32 z = 0; z < kClayGrid; ++z) {
            for (i32 x = 0; x < kClayGrid; ++x) {
                if (!rec.needs(x, y, z)) continue;
                emitVoxelCube(out, x, y, z, 0.0f, 0.001f, isNeed);
            }
        }
    }
    return out;
}

std::optional<ClayVoxelHit> raycastClayWorkpiece(
    const glm::vec3& rayOrigin,
    const glm::vec3& rayDir,
    f32 maxDistance,
    const glm::vec3& plateBasePos,
    const ClayWorkpiece& work) noexcept {
    const f32 len = glm::length(rayDir);
    if (len < 1e-5f || maxDistance <= 0.0f) {
        return std::nullopt;
    }
    const glm::vec3 dir = rayDir / len;
    const ClayRecipe& rec = clayRecipe(work.recipe);
    const glm::vec3 boxMin = plateBasePos + glm::vec3{-kClayPlateSpan * 0.5f, 0.0f, -kClayPlateSpan * 0.5f};
    const glm::vec3 boxMax = boxMin + glm::vec3{kClayPlateSpan, static_cast<f32>(rec.layers) * kClayVoxelSize, kClayPlateSpan};

    f32 tMin = 0.0f;
    f32 tMax = maxDistance;
    for (int axis = 0; axis < 3; ++axis) {
        const f32 d = dir[axis];
        if (std::abs(d) < 1e-6f) {
            if (rayOrigin[axis] < boxMin[axis] || rayOrigin[axis] > boxMax[axis]) {
                return std::nullopt;
            }
        } else {
            f32 t1 = (boxMin[axis] - rayOrigin[axis]) / d;
            f32 t2 = (boxMax[axis] - rayOrigin[axis]) / d;
            if (t1 > t2) std::swap(t1, t2);
            tMin = std::max(tMin, t1);
            tMax = std::min(tMax, t2);
            if (tMin > tMax) return std::nullopt;
        }
    }

    // Raymarch finely through the 16x16xH grid for reliable solid voxel hits first
    const f32 step = kClayVoxelSize * 0.22f;
    glm::ivec3 prevCell{-1};
    for (f32 t = std::max(0.0f, tMin); t <= tMax; t += step) {
        const glm::vec3 lp = (rayOrigin + dir * t) - boxMin;
        const i32 vx = static_cast<i32>(std::floor(lp.x / kClayVoxelSize));
        const i32 vy = static_cast<i32>(std::floor(lp.y / kClayVoxelSize));
        const i32 vz = static_cast<i32>(std::floor(lp.z / kClayVoxelSize));
        if (vx < 0 || vx >= kClayGrid || vz < 0 || vz >= kClayGrid || vy < 0 || vy >= rec.layers) {
            continue;
        }
        const glm::ivec3 cur{vx, vy, vz};
        if (work.has(vx, vy, vz)) {
            const glm::ivec3 n = (prevCell.x >= 0) ? glm::clamp(prevCell - cur, glm::ivec3{-1}, glm::ivec3{1}) : glm::ivec3{0, 1, 0};
            return ClayVoxelHit{cur, cur, n, t, true};
        }
        prevCell = cur;
    }

    // Fallback: intersect the active layer's horizontal plane so placing directly into ghost cells is effortless!
    const f32 layerY = boxMin.y + (static_cast<f32>(work.currentLayer) + 0.05f) * kClayVoxelSize;
    if (std::abs(dir.y) > 1e-5f) {
        const f32 t = (layerY - rayOrigin.y) / dir.y;
        if (t >= 0.0f && t <= maxDistance) {
            const glm::vec3 lp = (rayOrigin + dir * t) - boxMin;
            const i32 vx = static_cast<i32>(std::floor(lp.x / kClayVoxelSize));
            const i32 vz = static_cast<i32>(std::floor(lp.z / kClayVoxelSize));
            if (vx >= 0 && vx < kClayGrid && vz >= 0 && vz < kClayGrid) {
                return ClayVoxelHit{
                    glm::ivec3{vx, work.currentLayer, vz},
                    glm::ivec3{vx, work.currentLayer, vz},
                    glm::ivec3{0, 1, 0},
                    t,
                    false};
            }
        }
    }
    return std::nullopt;
}

std::optional<f32> raycastClayPlate(
    const glm::vec3& rayOrigin,
    const glm::vec3& rayDir,
    f32 maxDistance,
    const glm::vec3& plateBasePos) noexcept {
    const f32 len = glm::length(rayDir);
    if (len < 1e-5f || maxDistance <= 0.0f) {
        return std::nullopt;
    }
    const glm::vec3 dir = rayDir / len;
    const f32 halfW = kClayPlateSpan * 0.56f;
    const glm::vec3 bMin{plateBasePos.x - halfW, plateBasePos.y, plateBasePos.z - halfW};
    const glm::vec3 bMax{plateBasePos.x + halfW, plateBasePos.y + 0.55f, plateBasePos.z + halfW};

    f32 tMin = 0.0f;
    f32 tMax = maxDistance;
    for (int axis = 0; axis < 3; ++axis) {
        const f32 d = dir[axis];
        if (std::abs(d) < 1e-6f) {
            if (rayOrigin[axis] < bMin[axis] || rayOrigin[axis] > bMax[axis]) {
                return std::nullopt;
            }
        } else {
            f32 t1 = (bMin[axis] - rayOrigin[axis]) / d;
            f32 t2 = (bMax[axis] - rayOrigin[axis]) / d;
            if (t1 > t2) std::swap(t1, t2);
            tMin = std::max(tMin, t1);
            tMax = std::min(tMax, t2);
            if (tMin > tMax) return std::nullopt;
        }
    }
    return (tMin <= maxDistance) ? std::optional<f32>(tMin) : std::nullopt;
}

} // namespace voxel
