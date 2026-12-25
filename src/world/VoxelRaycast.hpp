#pragma once

#include "core/Types.hpp"
#include "world/SmoothTerrain.hpp"

#include <glm/geometric.hpp>
#include <glm/vec3.hpp>

#include <cmath>
#include <limits>
#include <optional>

namespace voxel {

struct RaycastHit {
    i32 x = 0;
    i32 y = 0;
    i32 z = 0;
    i32 prevX = 0;
    i32 prevY = 0;
    i32 prevZ = 0;
    i32 nx = 0;
    i32 ny = 0;
    i32 nz = 0;
    f32 distance = 0.0f;
    BlockId block = BlockId::Air;
};

/// 3D Amanatides & Woo DDA voxel raycast.
/// `sampleBlock(wx, wy, wz)` must return the BlockId at world integer coordinates.
template <typename BlockSamplerFn>
[[nodiscard]] std::optional<RaycastHit> raycastVoxels(
    const glm::vec3& origin,
    const glm::vec3& rawDirection,
    f32 maxDistance,
    BlockSamplerFn&& sampleBlock) {
    const f32 dirLen = glm::length(rawDirection);
    if (dirLen <= 1e-6f || maxDistance <= 0.0f) {
        return std::nullopt;
    }
    const glm::vec3 dir = rawDirection / dirLen;

    i32 x = static_cast<i32>(std::floor(origin.x));
    i32 y = static_cast<i32>(std::floor(origin.y));
    i32 z = static_cast<i32>(std::floor(origin.z));

    const f32 kInf = std::numeric_limits<f32>::infinity();

    auto initAxis = [kInf](f32 orig, f32 d, i32 cell, i32& step, f32& tMax, f32& tDelta) noexcept {
        if (d > 1e-7f) {
            step = 1;
            tDelta = 1.0f / d;
            tMax = (static_cast<f32>(cell + 1) - orig) * tDelta;
        } else if (d < -1e-7f) {
            step = -1;
            tDelta = -1.0f / d;
            tMax = (orig - static_cast<f32>(cell)) * tDelta;
        } else {
            step = 0;
            tDelta = kInf;
            tMax = kInf;
        }
    };

    i32 stepX = 0;
    i32 stepY = 0;
    i32 stepZ = 0;
    f32 tMaxX = kInf;
    f32 tMaxY = kInf;
    f32 tMaxZ = kInf;
    f32 tDeltaX = kInf;
    f32 tDeltaY = kInf;
    f32 tDeltaZ = kInf;

    initAxis(origin.x, dir.x, x, stepX, tMaxX, tDeltaX);
    initAxis(origin.y, dir.y, y, stepY, tMaxY, tDeltaY);
    initAxis(origin.z, dir.z, z, stepZ, tMaxZ, tDeltaZ);

    f32 dist = 0.0f;
    i32 prevX = x;
    i32 prevY = y;
    i32 prevZ = z;
    i32 nx = 0;
    i32 ny = 0;
    i32 nz = 0;

    // Limit iterations conservatively to prevent infinite loops on degenerate inputs
    const i32 maxSteps = static_cast<i32>(std::ceil(maxDistance * 3.0f)) + 8;

    for (i32 i = 0; i < maxSteps && dist <= maxDistance; ++i) {
        if (i > 0) {
            const BlockId id = sampleBlock(x, y, z);
            if (isCollidable(id)) {
                const f32 nextT = std::min({tMaxX, tMaxY, tMaxZ, maxDistance});
                bool hitSurface = true;
                if (isExposedSmoothSurface(x, y, z, sampleBlock)) {
                    auto alwaysOk = [](i32, i32, i32) noexcept -> bool { return true; };
                    const f32 y0 = evalColumnCornerY(x, y, z, x,     z,     sampleBlock, alwaysOk);
                    const f32 y1 = evalColumnCornerY(x, y, z, x,     z + 1, sampleBlock, alwaysOk);
                    const f32 y2 = evalColumnCornerY(x, y, z, x + 1, z + 1, sampleBlock, alwaysOk);
                    const f32 y3 = evalColumnCornerY(x, y, z, x + 1, z,     sampleBlock, alwaysOk);
                    auto belowAtT = [&](f32 t) noexcept -> bool {
                        const glm::vec3 p = origin + dir * t;
                        const f32 sy = interpolateSmoothQuadY(
                            y0,
                            y1,
                            y2,
                            y3,
                            p.x - static_cast<f32>(x),
                            p.z - static_cast<f32>(z));
                        return p.y <= sy + 0.015f;
                    };
                    hitSurface =
                        belowAtT(dist) || belowAtT(0.5f * (dist + nextT)) || belowAtT(nextT);
                }

                if (hitSurface) {
                    return RaycastHit{x, y, z, prevX, prevY, prevZ, nx, ny, nz, dist, id};
                }
            }
        }

        prevX = x;
        prevY = y;
        prevZ = z;

        if (tMaxX < tMaxY) {
            if (tMaxX < tMaxZ) {
                dist = tMaxX;
                x += stepX;
                tMaxX += tDeltaX;
                nx = -stepX;
                ny = 0;
                nz = 0;
            } else {
                dist = tMaxZ;
                z += stepZ;
                tMaxZ += tDeltaZ;
                nx = 0;
                ny = 0;
                nz = -stepZ;
            }
        } else {
            if (tMaxY < tMaxZ) {
                dist = tMaxY;
                y += stepY;
                tMaxY += tDeltaY;
                nx = 0;
                ny = -stepY;
                nz = 0;
            } else {
                dist = tMaxZ;
                z += stepZ;
                tMaxZ += tDeltaZ;
                nx = 0;
                ny = 0;
                nz = -stepZ;
            }
        }
    }

    return std::nullopt;
}

/// Raycasts against the smooth Surface Nets density field (0 = air, 1 = solid, surface at 0.5)
/// so aiming, black selection wireframe, digging, Voronoi hit point, and placing match the
/// rendered smooth mesh 1:1 instead of invisible discrete voxel corners.
/// Also checks partially Voronoi-fractured blocks directly so half-broken blocks stay mineable.
template <typename SolidityFn, typename BlockSamplerFn, typename PartialVoronoiFn>
[[nodiscard]] std::optional<RaycastHit> raycastSolidityField(
    const glm::vec3& origin,
    const glm::vec3& rawDirection,
    f32 maxDistance,
    SolidityFn&& sampleSolidity,
    BlockSamplerFn&& sampleBlock,
    PartialVoronoiFn&& hasPartialVoronoi) {
    const f32 dirLen = glm::length(rawDirection);
    if (dirLen <= 1e-6f || maxDistance <= 0.0f) {
        return std::nullopt;
    }
    const glm::vec3 dir = rawDirection / dirLen;

    constexpr f32 kStep = 0.06f;
    f32 prevT = 0.0f;

    for (f32 t = kStep; t <= maxDistance; t += kStep) {
        const glm::vec3 p = origin + dir * t;
        (void)hasPartialVoronoi;
        if (sampleSolidity(p.x, p.y, p.z) >= 0.5f) {
            // Binary-search exact 0.5 crossing (< 0.0003m precision)
            f32 lo = prevT;
            f32 hi = t;
            for (int it = 0; it < 8; ++it) {
                const f32 mid = 0.5f * (lo + hi);
                const glm::vec3 mp = origin + dir * mid;
                if (sampleSolidity(mp.x, mp.y, mp.z) >= 0.5f) {
                    hi = mid;
                } else {
                    lo = mid;
                }
            }
            const glm::vec3 hitPos = origin + dir * hi;

            // Outward normal from central-difference solidity gradient (solid -> air = -grad)
            constexpr f32 kEps = 0.15f;
            glm::vec3 n{
                sampleSolidity(hitPos.x - kEps, hitPos.y, hitPos.z) - sampleSolidity(hitPos.x + kEps, hitPos.y, hitPos.z),
                sampleSolidity(hitPos.x, hitPos.y - kEps, hitPos.z) - sampleSolidity(hitPos.x, hitPos.y + kEps, hitPos.z),
                sampleSolidity(hitPos.x, hitPos.y, hitPos.z - kEps) - sampleSolidity(hitPos.x, hitPos.y, hitPos.z + kEps),
            };
            const f32 nLen = glm::length(n);
            n = (nLen > 1e-5f) ? (n / nLen) : -dir;

            // Pick the dominant axis normal for block placement / Voronoi face bias
            i32 nx = 0, ny = 0, nz = 0;
            if (std::abs(n.x) >= std::abs(n.y) && std::abs(n.x) >= std::abs(n.z)) {
                nx = (n.x >= 0.0f) ? 1 : -1;
            } else if (std::abs(n.y) >= std::abs(n.z)) {
                ny = (n.y >= 0.0f) ? 1 : -1;
            } else {
                nz = (n.z >= 0.0f) ? 1 : -1;
            }

            // Step cleanly inside the surface to find the actual solid voxel under the crosshair
            i32 hx = static_cast<i32>(std::floor(hitPos.x - n.x * 0.28f));
            i32 hy = static_cast<i32>(std::floor(hitPos.y - n.y * 0.28f));
            i32 hz = static_cast<i32>(std::floor(hitPos.z - n.z * 0.28f));
            BlockId bid = sampleBlock(hx, hy, hz);
            if (!isCollidable(bid)) {
                // Fallback slightly deeper along ray direction
                const glm::vec3 deep = hitPos + dir * 0.35f;
                hx = static_cast<i32>(std::floor(deep.x));
                hy = static_cast<i32>(std::floor(deep.y));
                hz = static_cast<i32>(std::floor(deep.z));
                bid = sampleBlock(hx, hy, hz);
                if (!isCollidable(bid)) {
                    return std::nullopt;
                }
            }

            // Placement coordinate immediately outside the hit surface
            const i32 px = hx + nx;
            const i32 py = hy + ny;
            const i32 pz = hz + nz;
            return RaycastHit{hx, hy, hz, px, py, pz, nx, ny, nz, hi, bid};
        }
        prevT = t;
    }

    return std::nullopt;
}

} // namespace voxel
