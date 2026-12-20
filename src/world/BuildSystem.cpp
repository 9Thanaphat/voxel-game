#include "world/BuildSystem.hpp"

#include <glm/geometric.hpp>

#include <algorithm>
#include <cmath>
#include <queue>
#include <unordered_set>

namespace voxel {

namespace {

constexpr f32 kPi = 3.14159265358979323846f;
constexpr f32 kHalfPi = 1.57079632679489661923f;

[[nodiscard]] BuildCellKey normalizeKey(BuildCellKey k) noexcept {
    k.rot = static_cast<u8>(k.rot & 3U);
    if (k.type == BuildPieceType::Wall) {
        // Canonicalize shared edges between adjacent cells so duplicate walls cannot overlap:
        //   rot 0 = South edge (z == gz * grid), rot 3 = West edge (x == gx * grid)
        if (k.rot == 2U) {
            k.gz += 1;
            k.rot = 0U;
        } else if (k.rot == 1U) {
            k.gx += 1;
            k.rot = 3U;
        }
    } else if (k.type == BuildPieceType::Floor) {
        k.rot = 0U;
    }
    return k;
}

[[nodiscard]] f32 surfaceHeightOnRamp(f32 localU, f32 baseY, f32 rise) noexcept {
    const f32 t = std::clamp((localU / kBuildGridSize) + 0.5f, 0.0f, 1.0f);
    return baseY + t * rise;
}

struct BuildRayHit {
    BuildCellKey key{};
    BuildPieceData piece{};
    f32 distance = 0.0f;
    glm::vec3 hitPos{0.0f};
};

[[nodiscard]] std::optional<BuildRayHit> raycastBuildPiecesDetailed(
    const glm::vec3& origin,
    const glm::vec3& rawDir,
    f32 maxDist,
    const std::unordered_map<BuildCellKey, BuildPieceData, BuildCellKeyHash>& pieces) noexcept {
    if (pieces.empty() || maxDist <= 0.0f) {
        return std::nullopt;
    }
    const f32 len = glm::length(rawDir);
    if (len <= 1e-6f) {
        return std::nullopt;
    }
    const glm::vec3 dir = rawDir / len;

    f32 bestT = maxDist + 1.0f;
    std::optional<BuildRayHit> bestHit;
    const f32 halfGrid = kBuildGridSize * 0.5f;

    for (const auto& [key, p] : pieces) {
        glm::vec3 bMin = p.worldCenter;
        glm::vec3 bMax = p.worldCenter;
        if (key.type == BuildPieceType::Floor) {
            bMin += glm::vec3{-halfGrid, 0.0f, -halfGrid};
            bMax += glm::vec3{ halfGrid, kBuildThickness + 0.08f,  halfGrid};
        } else if (key.type == BuildPieceType::Wall) {
            const f32 ex = (key.rot == 3U) ? (kBuildThickness * 0.55f) : halfGrid;
            const f32 ez = (key.rot == 3U) ? halfGrid : (kBuildThickness * 0.55f);
            bMin += glm::vec3{-ex, 0.0f, -ez};
            bMax += glm::vec3{ ex, kBuildWallHeight, ez};
        } else {
            const f32 h = (key.type == BuildPieceType::Ramp) ? kBuildWallHeight : (kBuildWallHeight * 0.55f);
            bMin += glm::vec3{-halfGrid, 0.0f, -halfGrid};
            bMax += glm::vec3{ halfGrid, h, halfGrid};
        }

        // Standard slab ray-AABB intersection
        f32 tMin = 0.0f;
        f32 tMax = maxDist;
        bool hit = true;
        for (int axis = 0; axis < 3; ++axis) {
            if (std::abs(dir[axis]) < 1e-6f) {
                if (origin[axis] < bMin[axis] || origin[axis] > bMax[axis]) {
                    hit = false;
                    break;
                }
            } else {
                const f32 invD = 1.0f / dir[axis];
                f32 t0 = (bMin[axis] - origin[axis]) * invD;
                f32 t1 = (bMax[axis] - origin[axis]) * invD;
                if (t0 > t1) std::swap(t0, t1);
                tMin = std::max(tMin, t0);
                tMax = std::min(tMax, t1);
                if (tMin > tMax) {
                    hit = false;
                    break;
                }
            }
        }

        if (hit && tMin < bestT) {
            bestT = tMin;
            bestHit = BuildRayHit{key, p, tMin, origin + dir * tMin};
        }
    }

    return bestHit;
}

} // namespace

glm::vec3 buildPieceWorldCenter(const BuildCellKey& rawKey) noexcept {
    const BuildCellKey key = normalizeKey(rawKey);
    const f32 cx = (static_cast<f32>(key.gx) + 0.5f) * kBuildGridSize;
    const f32 cy = static_cast<f32>(key.gy) * kBuildWallHeight;
    const f32 cz = (static_cast<f32>(key.gz) + 0.5f) * kBuildGridSize;

    if (key.type == BuildPieceType::Wall) {
        if (key.rot == 0U) {
            return glm::vec3{cx, cy, static_cast<f32>(key.gz) * kBuildGridSize};
        }
        return glm::vec3{static_cast<f32>(key.gx) * kBuildGridSize, cy, cz};
    }
    return glm::vec3{cx, cy, cz};
}

f32 buildPieceYawRad(const BuildCellKey& rawKey) noexcept {
    const BuildCellKey key = normalizeKey(rawKey);
    if (key.type == BuildPieceType::Wall) {
        return (key.rot == 3U) ? kHalfPi : 0.0f;
    }
    return static_cast<f32>(key.rot) * kHalfPi;
}

bool isBuildPieceGroundedToTerrain(
    const BuildPieceData& piece,
    const std::function<std::optional<f32>(f32, f32)>& sampleTerrainY) noexcept {
    if (!sampleTerrainY) {
        return piece.key.gy == 0;
    }
    const glm::vec3 c = piece.worldCenter;
    const auto hCenter = sampleTerrainY(c.x, c.z);
    if (!hCenter.has_value()) {
        return false;
    }

    // Check center and corners so pieces sitting on gentle slopes count as anchored
    const f32 half = kBuildGridSize * 0.45f;
    f32 maxGround = *hCenter;
    f32 minGround = *hCenter;
    for (f32 oz : {-half, half}) {
        for (f32 ox : {-half, half}) {
            if (const auto h = sampleTerrainY(c.x + ox, c.z + oz); h.has_value()) {
                maxGround = std::max(maxGround, *h);
                minGround = std::min(minGround, *h);
            }
        }
    }

    const f32 bottomY = c.y;
    const f32 topY = c.y + ((piece.key.type == BuildPieceType::Wall || piece.key.type == BuildPieceType::Ramp)
                                ? kBuildWallHeight
                                : kBuildThickness + 0.6f);
    // Grounded if terrain touches the piece or sits within ~1 story (< kBuildWallHeight) below it.
    // Keeping the upper limit strictly below kBuildWallHeight ensures real 2nd-story floors
    // (3.2m above ground) still require structural support and collapse when their base breaks.
    return (bottomY <= maxGround + (kBuildWallHeight - 0.20f)) && (topY >= minGround - 0.75f);
}

bool areBuildPiecesConnected(
    const BuildCellKey& rawA,
    const BuildCellKey& rawB) noexcept {
    const BuildCellKey a = normalizeKey(rawA);
    const BuildCellKey b = normalizeKey(rawB);
    if (a == b) {
        return false;
    }
    const i32 dx = std::abs(a.gx - b.gx);
    const i32 dy = std::abs(a.gy - b.gy);
    const i32 dz = std::abs(a.gz - b.gz);
    // Conservative structural adjacency within immediate neighboring grid cell
    return (dx <= 1 && dy <= 1 && dz <= 1) && ((dx + dy + dz) <= 2);
}

BuildPlacementPreview computeBuildPlacement(
    const glm::vec3& origin,
    const glm::vec3& rawDir,
    f32 reach,
    BuildPieceType type,
    u8 rotOffset,
    const std::function<std::optional<f32>(f32, f32)>& sampleTerrainY,
    const std::unordered_map<BuildCellKey, BuildPieceData, BuildCellKeyHash>& existing) {
    BuildPlacementPreview preview{};
    const f32 len = glm::length(rawDir);
    const glm::vec3 dir = (len > 1e-6f) ? (rawDir / len) : glm::vec3{0.0f, 0.0f, 1.0f};

    // 1. Raycast against terrain heightmap
    glm::vec3 target = origin + dir * std::min(reach, 7.5f);
    f32 terrainDist = reach + 1.0f;
    if (sampleTerrainY) {
        for (f32 t = 1.0f; t <= reach; t += 0.25f) {
            const glm::vec3 p = origin + dir * t;
            if (const auto h = sampleTerrainY(p.x, p.z); h.has_value() && p.y <= *h) {
                target = glm::vec3{p.x, *h, p.z};
                terrainDist = t;
                break;
            }
        }
    }

    // 2. Raycast against existing placed pieces so aiming at edges snaps cleanly adjacent
    const std::optional<BuildRayHit> pieceHit =
        raycastBuildPiecesDetailed(origin, dir, std::min(reach, terrainDist + 0.05f), existing);

    // Determine cardinal facing from camera horizontal direction
    u8 baseRot = 0U;
    if (std::abs(dir.x) > std::abs(dir.z)) {
        baseRot = (dir.x >= 0.0f) ? 1U : 3U;
    } else {
        baseRot = (dir.z >= 0.0f) ? 2U : 0U;
    }

    BuildCellKey key{};
    key.type = type;

    if (pieceHit.has_value()) {
        const BuildCellKey& hk = pieceHit->key;
        const glm::vec3& hc = pieceHit->piece.worldCenter;
        const glm::vec3& hp = pieceHit->hitPos;
        const f32 halfGrid = kBuildGridSize * 0.5f;
        const f32 dx = hp.x - hc.x;
        const f32 dz = hp.z - hc.z;

        if (hk.type == BuildPieceType::Wall) {
            const bool alongX = (hk.rot == 0U);
            const f32 u = (alongX ? dx : dz) / halfGrid;          // [-1, 1] left <-> right along wall
            const f32 v = (hp.y - hc.y) / kBuildWallHeight;       // [0, 1]  bottom <-> top of wall
            const f32 edgeDistH = 1.0f - std::abs(u);
            const f32 edgeDistV = std::min(v, 1.0f - v);

            key.gx = hk.gx;
            key.gy = hk.gy;
            key.gz = hk.gz;

            if (type == BuildPieceType::Wall) {
                const bool turnCorner = ((rotOffset & 1U) != 0U);
                if (edgeDistV < edgeDistH && (v > 0.70f || v < 0.30f)) {
                    // Near top or bottom edge -> stack vertically on the same wall line
                    key.gy += (v >= 0.5f) ? 1 : -1;
                    key.rot = hk.rot;
                } else {
                    // Near left or right edge (or center) -> extend along that side edge!
                    const i32 step = (u >= 0.0f) ? 1 : -1;
                    if (alongX) {
                        key.gx += step;
                    } else {
                        key.gz += step;
                    }
                    key.rot = turnCorner ? static_cast<u8>(alongX ? 3U : 0U) : hk.rot;
                }
            } else {
                // Placing Floor / Ramp / Roof off a Wall edge
                key.gy = (v >= 0.45f) ? (hk.gy + 1) : hk.gy;
                // Choose the cell on the side of the wall that the player is looking from
                if (alongX) {
                    const bool hitFromNegZ = (origin.z < hc.z);
                    key.gz = hitFromNegZ ? (hk.gz - 1) : hk.gz;
                } else {
                    const bool hitFromNegX = (origin.x < hc.x);
                    key.gx = hitFromNegX ? (hk.gx - 1) : hk.gx;
                }
                key.rot = static_cast<u8>((baseRot + rotOffset) & 3U);
            }
        } else if (hk.type == BuildPieceType::Floor) {
            key.gx = hk.gx;
            key.gy = hk.gy;
            key.gz = hk.gz;
            if (type == BuildPieceType::Floor) {
                // Chain outward from whichever edge of the Floor the player aims near
                if (std::abs(dx) >= std::abs(dz)) {
                    key.gx += (dx >= 0.0f) ? 1 : -1;
                } else {
                    key.gz += (dz >= 0.0f) ? 1 : -1;
                }
                key.rot = 0U;
            } else if (type == BuildPieceType::Wall) {
                // Snap Wall cleanly onto the nearest of the 4 edges of the Floor
                if (std::abs(dx) >= std::abs(dz)) {
                    key.rot = (dx >= 0.0f) ? 1U : 3U;
                } else {
                    key.rot = (dz >= 0.0f) ? 2U : 0U;
                }
            } else {
                // Ramp / Roof sits on top of the Floor (or adjacent if already occupied)
                key.rot = static_cast<u8>((baseRot + rotOffset) & 3U);
                if (existing.contains(normalizeKey(key))) {
                    if (std::abs(dx) >= std::abs(dz)) {
                        key.gx += (dx >= 0.0f) ? 1 : -1;
                    } else {
                        key.gz += (dz >= 0.0f) ? 1 : -1;
                    }
                }
            }
        } else {
            // Aiming at a Ramp / Roof: extend outward along the aimed side edge
            key.gx = hk.gx;
            key.gy = hk.gy;
            key.gz = hk.gz;
            if (std::abs(dx) >= std::abs(dz)) {
                key.gx += (dx >= 0.0f) ? 1 : -1;
            } else {
                key.gz += (dz >= 0.0f) ? 1 : -1;
            }
            if (hp.y > hc.y + kBuildWallHeight * 0.72f && type == BuildPieceType::Floor) {
                key.gy = hk.gy + 1;
            }
            key.rot = static_cast<u8>((baseRot + rotOffset) & 3U);
        }
    } else {
        // Aiming at terrain -> snap to grid cell
        key.gx = static_cast<i32>(std::floor(target.x / kBuildGridSize));
        if (type == BuildPieceType::Floor) {
            // Snap ground-level Floors at or slightly above terrain so they are never buried
            // under flattened ground at arbitrary heights between multiples of kBuildWallHeight.
            key.gy = static_cast<i32>(std::ceil((target.y - 0.30f) / kBuildWallHeight));
        } else {
            key.gy = static_cast<i32>(std::floor((target.y + 0.35f) / kBuildWallHeight));
        }
        key.gz = static_cast<i32>(std::floor(target.z / kBuildGridSize));
        key.rot = static_cast<u8>((baseRot + rotOffset) & 3U);
    }
    key = normalizeKey(key);

    BuildPieceData piece{};
    piece.key = key;
    piece.worldCenter = buildPieceWorldCenter(key);
    piece.yawRad = buildPieceYawRad(key);
    piece.woodCost = buildPieceWoodCost(type);

    preview.piece = piece;
    preview.overlapping = existing.contains(key);

    // Check Fortnite-style structural support (either touches terrain or connects to an existing piece)
    bool supported = isBuildPieceGroundedToTerrain(piece, sampleTerrainY);
    if (!supported) {
        for (const auto& [ek, ep] : existing) {
            (void)ep;
            if (areBuildPiecesConnected(key, ek)) {
                supported = true;
                break;
            }
        }
    }
    preview.hasSupport = supported;
    preview.valid = !preview.overlapping && preview.hasSupport;
    return preview;
}

std::vector<BuildCellKey> findUnsupportedPieces(
    const std::unordered_map<BuildCellKey, BuildPieceData, BuildCellKeyHash>& pieces,
    const std::function<std::optional<f32>(f32, f32)>& sampleTerrainY) {
    std::unordered_set<BuildCellKey, BuildCellKeyHash> visited;
    std::queue<BuildCellKey> q;

    // Seed BFS from every piece directly grounded to the Heightmap terrain
    for (const auto& [key, data] : pieces) {
        if (isBuildPieceGroundedToTerrain(data, sampleTerrainY)) {
            visited.insert(key);
            q.push(key);
        }
    }

    // Flood-fill structural support across connected build pieces
    while (!q.empty()) {
        const BuildCellKey cur = q.front();
        q.pop();
        for (const auto& [otherKey, otherData] : pieces) {
            (void)otherData;
            if (visited.contains(otherKey)) {
                continue;
            }
            if (areBuildPiecesConnected(cur, otherKey)) {
                visited.insert(otherKey);
                q.push(otherKey);
            }
        }
    }

    std::vector<BuildCellKey> unsupported;
    for (const auto& [key, data] : pieces) {
        (void)data;
        if (!visited.contains(key)) {
            unsupported.push_back(key);
        }
    }
    return unsupported;
}

std::optional<f32> sampleBuildSupportY(
    f32 wx,
    f32 curFeetY,
    f32 wz,
    const std::unordered_map<BuildCellKey, BuildPieceData, BuildCellKeyHash>& pieces) noexcept {
    constexpr f32 kHalf = kBuildGridSize * 0.5f;
    std::optional<f32> best;

    for (const auto& [key, p] : pieces) {
        if (key.type == BuildPieceType::Wall) {
            continue;
        }
        const f32 dx = wx - p.worldCenter.x;
        const f32 dz = wz - p.worldCenter.z;
        if (std::abs(dx) > kHalf || std::abs(dz) > kHalf) {
            continue;
        }

        f32 surfY = p.worldCenter.y + kBuildThickness;
        if (key.type == BuildPieceType::Ramp || key.type == BuildPieceType::Roof) {
            const f32 rise = (key.type == BuildPieceType::Ramp)
                ? kBuildWallHeight
                : (kBuildWallHeight * 0.5f);
            // Rotate world delta into piece local coordinates (inverse of +Y GLM rotation)
            const f32 c = std::cos(p.yawRad);
            const f32 s = std::sin(p.yawRad);
            const f32 localZ = s * dx + c * dz;
            surfY = surfaceHeightOnRamp(localZ, p.worldCenter.y, rise) + kBuildThickness * 0.5f;
        }

        // Only support feet if surface is reachable (not a ceiling high above player's head)
        if (surfY <= curFeetY + 0.95f) {
            if (!best.has_value() || surfY > *best) {
                best = surfY;
            }
        }
    }
    return best;
}

bool collidesWithBuildWalls(
    f32 px,
    f32 py,
    f32 pz,
    f32 halfWidth,
    f32 height,
    const std::unordered_map<BuildCellKey, BuildPieceData, BuildCellKeyHash>& pieces) noexcept {
    const f32 halfLen = kBuildGridSize * 0.5f;
    const f32 halfThick = kBuildThickness * 0.5f;

    for (const auto& [key, p] : pieces) {
        if (key.type != BuildPieceType::Wall) {
            continue;
        }
        const f32 wMinY = p.worldCenter.y;
        const f32 wMaxY = wMinY + kBuildWallHeight;
        if (py + height <= wMinY + 0.05f || py >= wMaxY - 0.05f) {
            continue;
        }

        const f32 ex = (key.rot == 3U) ? halfThick : halfLen;
        const f32 ez = (key.rot == 3U) ? halfLen : halfThick;
        if (std::abs(px - p.worldCenter.x) < (ex + halfWidth) &&
            std::abs(pz - p.worldCenter.z) < (ez + halfWidth)) {
            return true;
        }
    }
    return false;
}

std::optional<BuildCellKey> raycastBuildPieces(
    const glm::vec3& origin,
    const glm::vec3& rawDir,
    f32 maxDist,
    const std::unordered_map<BuildCellKey, BuildPieceData, BuildCellKeyHash>& pieces) noexcept {
    (void)kPi;
    if (const auto hit = raycastBuildPiecesDetailed(origin, rawDir, maxDist, pieces)) {
        return hit->key;
    }
    return std::nullopt;
}

} // namespace voxel
