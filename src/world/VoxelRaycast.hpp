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
                } else if (isSlab(id)) {
                    const f32 topY = static_cast<f32>(y) + blockTopHeight(id);
                    hitSurface =
                        (origin.y + dir.y * dist <= topY + 0.01f) ||
                        (origin.y + dir.y * nextT <= topY + 0.01f);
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

} // namespace voxel
