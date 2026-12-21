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
            if (!p.volume.voxels.empty()) {
                // Step inside the piece's local 0.125m voxel volume so rays pass right
                // through carved windows/doorways!
                const f32 cosY = std::cos(p.yawRad);
                const f32 sinY = std::sin(p.yawRad);
                auto toLocal = [&](const glm::vec3& wp) noexcept -> glm::vec3 {
                    const f32 dx = wp.x - p.worldCenter.x;
                    const f32 dz = wp.z - p.worldCenter.z;
                    return glm::vec3{
                        cosY * dx - sinY * dz,
                        wp.y - p.worldCenter.y,
                        sinY * dx + cosY * dz,
                    };
                };
                const f32 startT = std::max(0.0f, tMin - 0.01f);
                const f32 endT = std::min(tMax + 0.01f, bestT);
                bool hitVoxel = false;
                for (f32 t = startT; t <= endT; t += 0.055f) {
                    const glm::vec3 lp = toLocal(origin + dir * t);
                    const i32 vx = static_cast<i32>(std::floor((lp.x - p.volume.localMin.x) / kBuildVoxelSize));
                    const i32 vy = static_cast<i32>(std::floor((lp.y - p.volume.localMin.y) / kBuildVoxelSize));
                    const i32 vz = static_cast<i32>(std::floor((lp.z - p.volume.localMin.z) / kBuildVoxelSize));
                    if (p.volume.get(vx, vy, vz) != 0U) {
                        bestT = t;
                        bestHit = BuildRayHit{key, p, t, origin + dir * t};
                        hitVoxel = true;
                        break;
                    }
                }
                if (!hitVoxel) {
                    continue;
                }
            } else {
                bestT = tMin;
                bestHit = BuildRayHit{key, p, tMin, origin + dir * tMin};
            }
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
            if (p.volume.voxels.empty()) {
                return true;
            }
            // Check actual carved 0.125m voxels so players can walk straight through doorways!
            const f32 cosY = std::cos(p.yawRad);
            const f32 sinY = std::sin(p.yawRad);
            const f32 dx = px - p.worldCenter.x;
            const f32 dz = pz - p.worldCenter.z;
            const f32 lx = cosY * dx - sinY * dz;
            const f32 lz = sinY * dx + cosY * dz;
            const f32 ly0 = py - p.worldCenter.y + 0.08f;
            const f32 ly1 = py + height - p.worldCenter.y - 0.06f;

            const i32 x0 = static_cast<i32>(std::floor((lx - halfWidth - p.volume.localMin.x) / kBuildVoxelSize));
            const i32 x1 = static_cast<i32>(std::floor((lx + halfWidth - p.volume.localMin.x) / kBuildVoxelSize));
            const i32 y0 = static_cast<i32>(std::floor((ly0 - p.volume.localMin.y) / kBuildVoxelSize));
            const i32 y1 = static_cast<i32>(std::floor((ly1 - p.volume.localMin.y) / kBuildVoxelSize));
            const i32 z0 = static_cast<i32>(std::floor((lz - halfWidth - p.volume.localMin.z) / kBuildVoxelSize));
            const i32 z1 = static_cast<i32>(std::floor((lz + halfWidth - p.volume.localMin.z) / kBuildVoxelSize));

            for (i32 vz = z0; vz <= z1; ++vz) {
                for (i32 vy = y0; vy <= y1; ++vy) {
                    for (i32 vx = x0; vx <= x1; ++vx) {
                        if (p.volume.get(vx, vy, vz) != 0U) {
                            return true;
                        }
                    }
                }
            }
        }
    }
    return false;
}

BuildVoxelVolume makeBuildPieceVolume(BuildPieceType type) {
    BuildVoxelVolume vol{};
    const f32 halfGrid = kBuildGridSize * 0.5f;
    const f32 halfThick = kBuildThickness * 0.5f;

    if (type == BuildPieceType::Floor) {
        vol.sizeX = 32; // 4.0m
        vol.sizeY = 2;  // 0.25m
        vol.sizeZ = 32; // 4.0m
        vol.localMin = glm::vec3{-halfGrid, 0.0f, -halfGrid};
        vol.voxels.assign(static_cast<std::size_t>(vol.sizeX * vol.sizeY * vol.sizeZ), 0U);
        for (i32 z = 0; z < vol.sizeZ; ++z) {
            for (i32 y = 0; y < vol.sizeY; ++y) {
                for (i32 x = 0; x < vol.sizeX; ++x) {
                    const bool isTrim = (x == 0 || x == vol.sizeX - 1 || z == 0 || z == vol.sizeZ - 1);
                    vol.set(x, y, z, isTrim ? 2U : 1U);
                }
            }
        }
    } else if (type == BuildPieceType::Wall) {
        vol.sizeX = 32; // 4.0m
        vol.sizeY = 26; // 3.25m
        vol.sizeZ = 2;  // 0.25m
        vol.localMin = glm::vec3{-halfGrid, 0.0f, -halfThick};
        vol.voxels.assign(static_cast<std::size_t>(vol.sizeX * vol.sizeY * vol.sizeZ), 0U);
        for (i32 z = 0; z < vol.sizeZ; ++z) {
            for (i32 y = 0; y < vol.sizeY; ++y) {
                for (i32 x = 0; x < vol.sizeX; ++x) {
                    const bool isFrame = (x <= 1 || x >= vol.sizeX - 2 || y <= 1 || y >= vol.sizeY - 2);
                    vol.set(x, y, z, isFrame ? 2U : 1U);
                }
            }
        }
    } else {
        // Ramp (full wall height rise) or Roof (half wall height rise), 2 voxels thick
        const f32 rise = (type == BuildPieceType::Ramp)
            ? kBuildWallHeight
            : (kBuildWallHeight * 0.5f);
        vol.sizeX = 32;
        vol.sizeY = (type == BuildPieceType::Ramp) ? 27 : 15;
        vol.sizeZ = 32;
        vol.localMin = glm::vec3{-halfGrid, -halfThick, -halfGrid};
        vol.voxels.assign(static_cast<std::size_t>(vol.sizeX * vol.sizeY * vol.sizeZ), 0U);
        for (i32 z = 0; z < vol.sizeZ; ++z) {
            const f32 t = (static_cast<f32>(z) + 0.5f) / static_cast<f32>(vol.sizeZ);
            const f32 centerY = t * rise;
            for (i32 y = 0; y < vol.sizeY; ++y) {
                const f32 vy = vol.localMin.y + (static_cast<f32>(y) + 0.5f) * kBuildVoxelSize;
                if (std::abs(vy - centerY) <= kBuildVoxelSize * 1.1f) {
                    for (i32 x = 0; x < vol.sizeX; ++x) {
                        const bool isTrim = (x == 0 || x == vol.sizeX - 1);
                        vol.set(x, y, z, isTrim ? 2U : 1U);
                    }
                }
            }
        }
    }

    vol.initialSolidCount = vol.solidCount;
    return vol;
}

BuildPieceMeshData buildPieceVolumeMesh(const BuildVoxelVolume& vol) {
    BuildPieceMeshData mesh;
    if (vol.solidCount <= 0 || vol.voxels.empty()) {
        return mesh;
    }

    const i32 dims[3] = {vol.sizeX, vol.sizeY, vol.sizeZ};
    auto appendQuad = [&](const glm::vec3& a,
                          const glm::vec3& b,
                          const glm::vec3& c,
                          const glm::vec3& d,
                          const glm::vec3& n) {
        const u32 base = static_cast<u32>(mesh.vertices.size());
        mesh.vertices.push_back(BuildPieceVertex{a, n});
        mesh.vertices.push_back(BuildPieceVertex{b, n});
        mesh.vertices.push_back(BuildPieceVertex{c, n});
        mesh.vertices.push_back(BuildPieceVertex{d, n});
        mesh.indices.push_back(base + 0U);
        mesh.indices.push_back(base + 1U);
        mesh.indices.push_back(base + 2U);
        mesh.indices.push_back(base + 0U);
        mesh.indices.push_back(base + 2U);
        mesh.indices.push_back(base + 3U);
    };

    // 6-axis hidden-face culling + 2D greedy merging
    for (int d = 0; d < 3; ++d) {
        const int u = (d + 1) % 3;
        const int v = (d + 2) % 3;
        std::vector<u8> mask(static_cast<std::size_t>(dims[u] * dims[v]), 0U);

        for (int side = 0; side < 2; ++side) {
            const int sign = (side == 0) ? 1 : -1; // +axis or -axis outward face
            glm::vec3 normal{0.0f};
            normal[d] = static_cast<f32>(sign);

            for (int slice = 0; slice < dims[d]; ++slice) {
                for (int j = 0; j < dims[v]; ++j) {
                    for (int i = 0; i < dims[u]; ++i) {
                        int p[3] = {0, 0, 0};
                        p[d] = slice;
                        p[u] = i;
                        p[v] = j;
                        const bool solid = (vol.get(p[0], p[1], p[2]) != 0U);
                        int np[3] = {p[0], p[1], p[2]};
                        np[d] += sign;
                        const bool neighborSolid = (vol.get(np[0], np[1], np[2]) != 0U);
                        mask[static_cast<std::size_t>(i + j * dims[u])] =
                            (solid && !neighborSolid) ? 1U : 0U;
                    }
                }

                for (int j = 0; j < dims[v]; ++j) {
                    for (int i = 0; i < dims[u];) {
                        if (mask[static_cast<std::size_t>(i + j * dims[u])] == 0U) {
                            ++i;
                            continue;
                        }
                        int w = 1;
                        while (i + w < dims[u] &&
                               mask[static_cast<std::size_t>((i + w) + j * dims[u])] != 0U) {
                            ++w;
                        }
                        int h = 1;
                        while (j + h < dims[v]) {
                            bool ok = true;
                            for (int k = 0; k < w; ++k) {
                                if (mask[static_cast<std::size_t>((i + k) + (j + h) * dims[u])] == 0U) {
                                    ok = false;
                                    break;
                                }
                            }
                            if (!ok) {
                                break;
                            }
                            ++h;
                        }

                        for (int jj = 0; jj < h; ++jj) {
                            for (int ii = 0; ii < w; ++ii) {
                                mask[static_cast<std::size_t>((i + ii) + (j + jj) * dims[u])] = 0U;
                            }
                        }

                        glm::vec3 q0 = vol.localMin;
                        const f32 planeCoord = static_cast<f32>(slice + ((sign > 0) ? 1 : 0)) * kBuildVoxelSize;
                        q0[d] += planeCoord;
                        q0[u] += static_cast<f32>(i) * kBuildVoxelSize;
                        q0[v] += static_cast<f32>(j) * kBuildVoxelSize;

                        glm::vec3 du{0.0f};
                        glm::vec3 dv{0.0f};
                        du[u] = static_cast<f32>(w) * kBuildVoxelSize;
                        dv[v] = static_cast<f32>(h) * kBuildVoxelSize;

                        if (sign > 0) {
                            appendQuad(q0, q0 + du, q0 + du + dv, q0 + dv, normal);
                        } else {
                            appendQuad(q0, q0 + dv, q0 + du + dv, q0 + du, normal);
                        }
                        i += w;
                    }
                }
            }
        }
    }

    return mesh;
}

BuildCarveResult carveBuildPieceAtWorldPoint(
    BuildPieceData& piece,
    const glm::vec3& worldHitPos,
    f32 radius) {
    BuildCarveResult res{};
    res.worldHitPos = worldHitPos;
    BuildVoxelVolume& vol = piece.volume;
    if (vol.voxels.empty() || vol.solidCount <= 0 || radius <= 0.0f) {
        return res;
    }

    const f32 cosY = std::cos(piece.yawRad);
    const f32 sinY = std::sin(piece.yawRad);
    const f32 cosInv = std::cos(-piece.yawRad);
    const f32 sinInv = std::sin(-piece.yawRad);

    const f32 dx = worldHitPos.x - piece.worldCenter.x;
    const f32 dz = worldHitPos.z - piece.worldCenter.z;
    const glm::vec3 localHit{
        cosY * dx - sinY * dz,
        worldHitPos.y - piece.worldCenter.y,
        sinY * dx + cosY * dz,
    };

    const i32 minX = std::clamp(static_cast<i32>(std::floor((localHit.x - radius - vol.localMin.x) / kBuildVoxelSize)), 0, vol.sizeX - 1);
    const i32 maxX = std::clamp(static_cast<i32>(std::floor((localHit.x + radius - vol.localMin.x) / kBuildVoxelSize)), 0, vol.sizeX - 1);
    const i32 minY = std::clamp(static_cast<i32>(std::floor((localHit.y - radius - vol.localMin.y) / kBuildVoxelSize)), 0, vol.sizeY - 1);
    const i32 maxY = std::clamp(static_cast<i32>(std::floor((localHit.y + radius - vol.localMin.y) / kBuildVoxelSize)), 0, vol.sizeY - 1);
    const i32 minZ = std::clamp(static_cast<i32>(std::floor((localHit.z - radius - vol.localMin.z) / kBuildVoxelSize)), 0, vol.sizeZ - 1);
    const i32 maxZ = std::clamp(static_cast<i32>(std::floor((localHit.z + radius - vol.localMin.z) / kBuildVoxelSize)), 0, vol.sizeZ - 1);
    const f32 rSq = radius * radius;

    for (i32 vz = minZ; vz <= maxZ; ++vz) {
        for (i32 vy = minY; vy <= maxY; ++vy) {
            for (i32 vx = minX; vx <= maxX; ++vx) {
                if (vol.get(vx, vy, vz) == 0U) {
                    continue;
                }
                const glm::vec3 vc{
                    vol.localMin.x + (static_cast<f32>(vx) + 0.5f) * kBuildVoxelSize,
                    vol.localMin.y + (static_cast<f32>(vy) + 0.5f) * kBuildVoxelSize,
                    vol.localMin.z + (static_cast<f32>(vz) + 0.5f) * kBuildVoxelSize,
                };
                const glm::vec3 d = vc - localHit;
                if (glm::dot(d, d) <= rSq) {
                    vol.set(vx, vy, vz, 0U);
                    ++res.removedVoxels;
                    if (res.debrisWorldPositions.size() < 48U) {
                        const glm::vec3 wp{
                            piece.worldCenter.x + cosInv * vc.x - sinInv * vc.z,
                            piece.worldCenter.y + vc.y,
                            piece.worldCenter.z + sinInv * vc.x + cosInv * vc.z,
                        };
                        res.debrisWorldPositions.push_back(wp);
                    }
                }
            }
        }
    }

    // Teardown-style intra-piece structural collapse (6-neighbor BFS):
    // Any carved voxel island disconnected from the piece's anchored edge breaks off immediately
    // so walls/floors/ramps can never leave floating chunks hovering in mid-air!
    if (res.removedVoxels > 0 && vol.solidCount > 0) {
        const std::size_t total = vol.voxels.size();
        std::vector<u8> visited(total, 0U);
        std::queue<std::array<i32, 3>> q;

        auto trySeed = [&](i32 x, i32 y, i32 z) {
            if (!vol.inBounds(x, y, z) || vol.get(x, y, z) == 0U) {
                return;
            }
            const std::size_t idx = vol.index(x, y, z);
            if (visited[idx] == 0U) {
                visited[idx] = 1U;
                q.push({x, y, z});
            }
        };

        if (piece.key.type == BuildPieceType::Wall) {
            // Walls are anchored from their bottom row (y == 0)
            for (i32 z = 0; z < vol.sizeZ; ++z) {
                for (i32 x = 0; x < vol.sizeX; ++x) {
                    trySeed(x, 0, z);
                }
            }
        } else if (piece.key.type == BuildPieceType::Floor) {
            // Floors are anchored along their 4 outer perimeter edges
            for (i32 z = 0; z < vol.sizeZ; ++z) {
                for (i32 y = 0; y < vol.sizeY; ++y) {
                    for (i32 x = 0; x < vol.sizeX; ++x) {
                        if (x == 0 || x == vol.sizeX - 1 || z == 0 || z == vol.sizeZ - 1) {
                            trySeed(x, y, z);
                        }
                    }
                }
            }
        } else {
            // Ramps / Roofs are anchored at their low and high ends
            for (i32 y = 0; y < vol.sizeY; ++y) {
                for (i32 x = 0; x < vol.sizeX; ++x) {
                    trySeed(x, y, 0);
                    trySeed(x, y, vol.sizeZ - 1);
                }
            }
        }

        constexpr std::array<std::array<i32, 3>, 6> kDirs = {{
            { 1, 0, 0}, {-1, 0, 0},
            { 0, 1, 0}, { 0,-1, 0},
            { 0, 0, 1}, { 0, 0,-1},
        }};
        while (!q.empty()) {
            const auto cur = q.front();
            q.pop();
            for (const auto& d : kDirs) {
                trySeed(cur[0] + d[0], cur[1] + d[1], cur[2] + d[2]);
            }
        }

        // Extract each disconnected (floating) voxel island as an intact solid rigid-body chunk!
        // e.g., chiseling a circle around a wall detaches that exact circle to fall out as one piece.
        constexpr std::size_t kMaxDetachedChunks = 8U;
        std::vector<u8> islandVisited(total, 0U);
        for (i32 sz = 0; sz < vol.sizeZ; ++sz) {
            for (i32 sy = 0; sy < vol.sizeY; ++sy) {
                for (i32 sx = 0; sx < vol.sizeX; ++sx) {
                    if (vol.get(sx, sy, sz) == 0U) {
                        continue;
                    }
                    const std::size_t startIdx = vol.index(sx, sy, sz);
                    if (visited[startIdx] != 0U || islandVisited[startIdx] != 0U) {
                        continue;
                    }

                    // Collect the whole connected floating island
                    std::vector<std::array<i32, 3>> cells;
                    std::queue<std::array<i32, 3>> iq;
                    islandVisited[startIdx] = 1U;
                    iq.push({sx, sy, sz});
                    i32 iMinX = sx, iMaxX = sx;
                    i32 iMinY = sy, iMaxY = sy;
                    i32 iMinZ = sz, iMaxZ = sz;

                    while (!iq.empty()) {
                        const auto cur = iq.front();
                        iq.pop();
                        cells.push_back(cur);
                        iMinX = std::min(iMinX, cur[0]);
                        iMaxX = std::max(iMaxX, cur[0]);
                        iMinY = std::min(iMinY, cur[1]);
                        iMaxY = std::max(iMaxY, cur[1]);
                        iMinZ = std::min(iMinZ, cur[2]);
                        iMaxZ = std::max(iMaxZ, cur[2]);

                        for (const auto& d : kDirs) {
                            const i32 nx = cur[0] + d[0];
                            const i32 ny = cur[1] + d[1];
                            const i32 nz = cur[2] + d[2];
                            if (!vol.inBounds(nx, ny, nz) || vol.get(nx, ny, nz) == 0U) {
                                continue;
                            }
                            const std::size_t ni = vol.index(nx, ny, nz);
                            if (visited[ni] == 0U && islandVisited[ni] == 0U) {
                                islandVisited[ni] = 1U;
                                iq.push({nx, ny, nz});
                            }
                        }
                    }

                    if (cells.size() >= 2U && res.detachedChunks.size() < kMaxDetachedChunks) {
                        DetachedBuildChunk chunk{};
                        BuildVoxelVolume& cv = chunk.volume;
                        cv.sizeX = (iMaxX - iMinX) + 1;
                        cv.sizeY = (iMaxY - iMinY) + 1;
                        cv.sizeZ = (iMaxZ - iMinZ) + 1;
                        cv.voxels.assign(static_cast<std::size_t>(cv.sizeX * cv.sizeY * cv.sizeZ), 0U);
                        cv.localMin = glm::vec3{
                            -0.5f * static_cast<f32>(cv.sizeX) * kBuildVoxelSize,
                            -0.5f * static_cast<f32>(cv.sizeY) * kBuildVoxelSize,
                            -0.5f * static_cast<f32>(cv.sizeZ) * kBuildVoxelSize,
                        };
                        for (const auto& c : cells) {
                            const u8 mat = vol.get(c[0], c[1], c[2]);
                            cv.set(c[0] - iMinX, c[1] - iMinY, c[2] - iMinZ, mat);
                        }
                        cv.initialSolidCount = cv.solidCount;

                        const glm::vec3 localCenter{
                            vol.localMin.x + 0.5f * static_cast<f32>(iMinX + iMaxX + 1) * kBuildVoxelSize,
                            vol.localMin.y + 0.5f * static_cast<f32>(iMinY + iMaxY + 1) * kBuildVoxelSize,
                            vol.localMin.z + 0.5f * static_cast<f32>(iMinZ + iMaxZ + 1) * kBuildVoxelSize,
                        };
                        chunk.worldCenter = glm::vec3{
                            piece.worldCenter.x + cosInv * localCenter.x - sinInv * localCenter.z,
                            piece.worldCenter.y + localCenter.y,
                            piece.worldCenter.z + sinInv * localCenter.x + cosInv * localCenter.z,
                        };
                        chunk.yawRad = piece.yawRad;
                        chunk.halfHeight = 0.5f * static_cast<f32>(cv.sizeY) * kBuildVoxelSize;
                        res.detachedChunks.push_back(std::move(chunk));
                    }

                    // Remove disconnected island voxels from the parent piece
                    for (const auto& c : cells) {
                        vol.set(c[0], c[1], c[2], 0U);
                        ++res.removedVoxels;
                    }
                }
            }
        }
    }

    if (vol.initialSolidCount > 0 &&
        static_cast<f32>(vol.solidCount) < static_cast<f32>(vol.initialSolidCount) * 0.15f) {
        res.shattered = true;
    }
    return res;
}

i32 addBuildPieceVoxelsAtWorldPoint(
    BuildPieceData& piece,
    const glm::vec3& worldTargetPos,
    f32 radius) {
    BuildVoxelVolume& vol = piece.volume;
    if (vol.voxels.empty() || radius <= 0.0f) {
        return 0;
    }

    const f32 cosY = std::cos(piece.yawRad);
    const f32 sinY = std::sin(piece.yawRad);
    const f32 dx = worldTargetPos.x - piece.worldCenter.x;
    const f32 dz = worldTargetPos.z - piece.worldCenter.z;
    const glm::vec3 localHit{
        cosY * dx - sinY * dz,
        worldTargetPos.y - piece.worldCenter.y,
        sinY * dx + cosY * dz,
    };

    const i32 minX = std::clamp(static_cast<i32>(std::floor((localHit.x - radius - vol.localMin.x) / kBuildVoxelSize)), 0, vol.sizeX - 1);
    const i32 maxX = std::clamp(static_cast<i32>(std::floor((localHit.x + radius - vol.localMin.x) / kBuildVoxelSize)), 0, vol.sizeX - 1);
    const i32 minY = std::clamp(static_cast<i32>(std::floor((localHit.y - radius - vol.localMin.y) / kBuildVoxelSize)), 0, vol.sizeY - 1);
    const i32 maxY = std::clamp(static_cast<i32>(std::floor((localHit.y + radius - vol.localMin.y) / kBuildVoxelSize)), 0, vol.sizeY - 1);
    const i32 minZ = std::clamp(static_cast<i32>(std::floor((localHit.z - radius - vol.localMin.z) / kBuildVoxelSize)), 0, vol.sizeZ - 1);
    const i32 maxZ = std::clamp(static_cast<i32>(std::floor((localHit.z + radius - vol.localMin.z) / kBuildVoxelSize)), 0, vol.sizeZ - 1);
    const f32 rSq = radius * radius;

    i32 added = 0;
    for (i32 vz = minZ; vz <= maxZ; ++vz) {
        for (i32 vy = minY; vy <= maxY; ++vy) {
            for (i32 vx = minX; vx <= maxX; ++vx) {
                if (vol.get(vx, vy, vz) != 0U) {
                    continue;
                }
                const glm::vec3 vc{
                    vol.localMin.x + (static_cast<f32>(vx) + 0.5f) * kBuildVoxelSize,
                    vol.localMin.y + (static_cast<f32>(vy) + 0.5f) * kBuildVoxelSize,
                    vol.localMin.z + (static_cast<f32>(vz) + 0.5f) * kBuildVoxelSize,
                };
                const glm::vec3 d = vc - localHit;
                if (glm::dot(d, d) <= rSq) {
                    vol.set(vx, vy, vz, 1U);
                    ++added;
                }
            }
        }
    }
    return added;
}

std::optional<BuildPieceHit> raycastBuildPiecesHit(
    const glm::vec3& origin,
    const glm::vec3& rawDir,
    f32 maxDist,
    const std::unordered_map<BuildCellKey, BuildPieceData, BuildCellKeyHash>& pieces) noexcept {
    if (const auto hit = raycastBuildPiecesDetailed(origin, rawDir, maxDist, pieces)) {
        return BuildPieceHit{hit->key, hit->distance, hit->hitPos};
    }
    return std::nullopt;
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
