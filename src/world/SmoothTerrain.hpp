#pragma once

#include "core/Types.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdlib>
#include <optional>

namespace voxel {

/// Maximum vertical height span across the 4 columns sharing a smooth grid corner.
/// Slopes within this span (~70 degrees) connect seamlessly into a watertight triangle sheet;
/// steeper drops remain crisp vertical rock cliffs with telescoped side walls.
constexpr f32 kMaxSmoothCornerSpan = 2.75f;
constexpr i32 kSmoothSearchRadius = 3;

struct SmoothCornerEval {
    bool smooth = false;
    f32 y = 0.0f;
};

/// Quantizes a world/chunk-relative Y offset in units of 1/256 block (exact match with GPU vertex shader).
[[nodiscard]] inline i16 encodeSmoothOffsetFixed(f32 offset) noexcept {
    const f32 scaled = std::clamp(offset * 256.0f, -32767.0f, 32767.0f);
    return static_cast<i16>(std::lround(scaled));
}

[[nodiscard]] constexpr f32 decodeSmoothOffsetFixed(i16 raw) noexcept {
    return static_cast<f32>(raw) / 256.0f;
}

/// True when voxel (x, y, z) is a smooth terrain block exposed to Air or Water above it.
template <typename SampleFn>
[[nodiscard]] inline bool isExposedSmoothSurface(
    i32 x,
    i32 y,
    i32 z,
    SampleFn&& sample) noexcept {
    const BlockId b = sample(x, y, z);
    if (!isSmoothTerrain(b)) {
        return false;
    }
    return !coversBottomFace(sample(x, y + 1, z));
}

/// Evaluates the shared corner height at 2D grid vertex (vx, vz) near vertical coordinate `refY`.
/// Corner-centric & order-independent: if this returns `smooth == true` for one touching column's
/// surface at `refY`, it is mathematically guaranteed to return the bit-identical `y` when queried
/// from every other touching column's surface (across multi-block slopes and chunk boundaries).
template <typename SampleFn, typename IsLoadedFn>
[[nodiscard]] inline SmoothCornerEval evalSmoothCorner(
    i32 vx,
    i32 refY,
    i32 vz,
    SampleFn&& sample,
    IsLoadedFn&& isLoaded) noexcept {
    std::array<i32, 4> foundWy{};
    std::array<f32, 4> foundTop{};

    i32 minWy = refY + 1000;
    i32 maxWy = refY - 1000;
    f32 minH = 1e9f;
    f32 maxH = -1e9f;

    std::size_t k = 0;
    for (i32 dz = -1; dz <= 0; ++dz) {
        for (i32 dx = -1; dx <= 0; ++dx, ++k) {
            const i32 cx = vx + dx;
            const i32 cz = vz + dz;
            if (!isLoaded(cx, refY, cz)) {
                return {};
            }

            i32 bestWy = 0;
            i32 bestDist = kSmoothSearchRadius + 1;
            for (i32 wy = refY - kSmoothSearchRadius; wy <= refY + kSmoothSearchRadius; ++wy) {
                if (!isLoaded(cx, wy, cz) || !isLoaded(cx, wy + 1, cz)) {
                    continue;
                }
                if (isExposedSmoothSurface(cx, wy, cz, sample)) {
                    const i32 dist = std::abs(wy - refY);
                    if (dist < bestDist) {
                        bestDist = dist;
                        bestWy = wy;
                    }
                }
            }

            if (bestDist > kSmoothSearchRadius) {
                return {};
            }

            const f32 topY = static_cast<f32>(bestWy) + blockTopHeight(sample(cx, bestWy, cz));
            foundWy[k] = bestWy;
            foundTop[k] = topY;
            minWy = std::min(minWy, bestWy);
            maxWy = std::max(maxWy, bestWy);
            minH = std::min(minH, topY);
            maxH = std::max(maxH, topY);
        }
    }

    if ((maxH - minH) > kMaxSmoothCornerSpan || (maxWy - minWy) > kSmoothSearchRadius) {
        return {};
    }

    // Uniqueness check over [minWy - kSmoothSearchRadius .. maxWy + kSmoothSearchRadius]:
    // guarantees no overhang/second ledge in any of the 4 columns can cause another column's
    // search window [wy_B - 3 .. wy_B + 3] to pick a different candidate.
    k = 0;
    for (i32 dz = -1; dz <= 0; ++dz) {
        for (i32 dx = -1; dx <= 0; ++dx, ++k) {
            const i32 cx = vx + dx;
            const i32 cz = vz + dz;
            for (i32 wy = minWy - kSmoothSearchRadius; wy <= maxWy + kSmoothSearchRadius; ++wy) {
                if (wy == foundWy[k]) {
                    continue;
                }
                if (!isLoaded(cx, wy, cz) || !isLoaded(cx, wy + 1, cz)) {
                    continue;
                }
                if (isExposedSmoothSurface(cx, wy, cz, sample)) {
                    return {};
                }
            }
        }
    }

    const f32 avgY = 0.25f * (foundTop[0] + foundTop[1] + foundTop[2] + foundTop[3]);
    return SmoothCornerEval{true, avgY};
}

/// Returns the exact world/chunk Y position placed at corner (vx, vz) of exposed smooth column (cx, sy, cz),
/// including 1/256 fixed-point quantization so CPU physics and GPU vertex shader match exactly.
template <typename SampleFn, typename IsLoadedFn>
[[nodiscard]] inline f32 evalColumnCornerY(
    i32 cx,
    i32 sy,
    i32 cz,
    i32 vx,
    i32 vz,
    SampleFn&& sample,
    IsLoadedFn&& isLoaded,
    bool* outSmooth = nullptr) noexcept {
    const SmoothCornerEval sc = evalSmoothCorner(vx, sy, vz, sample, isLoaded);
    if (outSmooth) {
        *outSmooth = sc.smooth;
    }
    const f32 baseTop = static_cast<f32>(sy + 1);
    const f32 targetY = sc.smooth
        ? sc.y
        : (static_cast<f32>(sy) + blockTopHeight(sample(cx, sy, cz)));
    const i16 fixedOff = encodeSmoothOffsetFixed(targetY - baseTop);
    return baseTop + decodeSmoothOffsetFixed(fixedOff);
}

/// Chooses the quad diagonal split for +Y corners ordered as:
///   v0 = (x,   z), v1 = (x,   z+1), v2 = (x+1, z+1), v3 = (x+1, z)
/// True  -> split along v1-v3 (fx + fz == 1)
/// False -> split along v0-v2 (fx == fz)
[[nodiscard]] inline bool chooseSmoothQuadFlip(f32 y0, f32 y1, f32 y2, f32 y3) noexcept {
    return std::abs(y1 - y3) < std::abs(y0 - y2);
}

/// Interpolates the exact triangle height inside unit cell [0..1]^2 matching ChunkMesher's +Y quad.
/// Corner convention:
///   y0 = (fx=0, fz=0), y1 = (fx=0, fz=1), y2 = (fx=1, fz=1), y3 = (fx=1, fz=0)
[[nodiscard]] inline f32 interpolateSmoothQuadY(
    f32 y0,
    f32 y1,
    f32 y2,
    f32 y3,
    f32 fx,
    f32 fz) noexcept {
    fx = std::clamp(fx, 0.0f, 1.0f);
    fz = std::clamp(fz, 0.0f, 1.0f);
    if (chooseSmoothQuadFlip(y0, y1, y2, y3)) {
        // Diagonal v1 (0,1) -- v3 (1,0): fx + fz == 1
        if (fx + fz <= 1.0f) {
            return y0 + (y3 - y0) * fx + (y1 - y0) * fz;
        }
        return y2 + (y1 - y2) * (1.0f - fx) + (y3 - y2) * (1.0f - fz);
    }
    // Diagonal v0 (0,0) -- v2 (1,1): fx == fz
    if (fx <= fz) {
        return y0 + (y1 - y0) * fz + (y2 - y1) * fx;
    }
    return y0 + (y3 - y0) * fx + (y2 - y3) * fz;
}

/// Samples the exact rendered smooth terrain triangle height at world (wx, wz) near `refY`.
/// Returns std::nullopt if column (floor(wx), floor(wz)) does not have an exposed smooth surface near `refY`.
template <typename SampleFn>
[[nodiscard]] inline std::optional<f32> sampleSmoothSurfaceY(
    f32 wx,
    f32 refY,
    f32 wz,
    SampleFn&& sample,
    i32 searchRadius = 2) noexcept {
    const i32 cx = static_cast<i32>(std::floor(wx));
    const i32 cz = static_cast<i32>(std::floor(wz));
    const i32 centerY = static_cast<i32>(std::floor(refY + 0.5f));

    i32 bestSy = 0;
    f32 bestDist = 1e9f;
    bool found = false;
    for (i32 wy = centerY - searchRadius; wy <= centerY + searchRadius; ++wy) {
        if (isExposedSmoothSurface(cx, wy, cz, sample)) {
            const f32 topApprox = static_cast<f32>(wy) + blockTopHeight(sample(cx, wy, cz));
            const f32 dist = std::abs(topApprox - refY);
            if (dist < bestDist) {
                bestDist = dist;
                bestSy = wy;
                found = true;
            }
        }
    }
    if (!found) {
        return std::nullopt;
    }

    auto alwaysLoaded = [](i32, i32, i32) noexcept -> bool { return true; };
    const f32 y0 = evalColumnCornerY(cx, bestSy, cz, cx,     cz,     sample, alwaysLoaded);
    const f32 y1 = evalColumnCornerY(cx, bestSy, cz, cx,     cz + 1, sample, alwaysLoaded);
    const f32 y2 = evalColumnCornerY(cx, bestSy, cz, cx + 1, cz + 1, sample, alwaysLoaded);
    const f32 y3 = evalColumnCornerY(cx, bestSy, cz, cx + 1, cz,     sample, alwaysLoaded);

    const f32 fx = wx - static_cast<f32>(cx);
    const f32 fz = wz - static_cast<f32>(cz);
    return interpolateSmoothQuadY(y0, y1, y2, y3, fx, fz);
}

} // namespace voxel
