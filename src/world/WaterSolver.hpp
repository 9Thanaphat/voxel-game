#pragma once

#include "core/Types.hpp"
#include "world/HeightmapChunk.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <vector>

namespace voxel {

/// Cities: Skylines / Mei et al. (2007) 2D Shallow-Water Virtual-Pipe parameters.
struct PipeWaterParams {
    f32 gravity = 9.81f;
    f32 pipeArea = 0.65f;     // Cross-sectional area of virtual pipes (controls flow speed)
    f32 pipeLength = 1.0f;    // Distance between grid vertices (1.0m)
    f32 damping = 0.94f;      // Slight friction keeps water stable & able to settle/sleep
    f32 minDepth = 0.008f;    // Thin film evaporation threshold
    f32 maxDepth = 6.0f;      // Safety ceiling against runaway numeric spikes
    f32 springRate = 0.45f;       // Gentle refill rate for mountain spring heads
    f32 springHysteresis = 0.08f; // Only refill after water drops noticeably below target
};

struct PipeBarrierGrid {
    // Crest heights on the pipe edges between adjacent grid nodes.
    std::vector<f32> xEdges;
    std::vector<f32> zEdges;
};

/// Steps one strictly mass-conserving Virtual-Pipe Shallow-Water tick over a flat grid.
/// `width x height` row-major array of `TerrainVertexSample`.
/// Returns true if any cell changed significantly (so chunks can sleep when calm).
inline bool stepPipeWaterGrid(
    std::vector<TerrainVertexSample>& grid,
    i32 width,
    i32 height,
    f32 dt,
    f32 seaLevelY,
    const PipeWaterParams& params = {},
    const PipeBarrierGrid* barriers = nullptr) noexcept {
    if (width < 2 || height < 2 || dt <= 0.0f) {
        return false;
    }

    auto idx = [width](i32 x, i32 z) noexcept -> std::size_t {
        return static_cast<std::size_t>(x + z * width);
    };
    auto edgeCrest = [&](i32 x, i32 z, i32 nx, i32 nz) noexcept {
        if (barriers == nullptr) return -std::numeric_limits<f32>::infinity();
        if (nz == z && nx != x && !barriers->xEdges.empty()) {
            const i32 ex = std::min(x, nx);
            return barriers->xEdges[static_cast<std::size_t>(ex + z * (width - 1))];
        }
        if (nx == x && nz != z && !barriers->zEdges.empty()) {
            const i32 ez = std::min(z, nz);
            return barriers->zEdges[static_cast<std::size_t>(x + ez * width)];
        }
        return -std::numeric_limits<f32>::infinity();
    };

    const f32 accelScale = dt * params.pipeArea * params.gravity / params.pipeLength;
    const f32 cellArea = params.pipeLength * params.pipeLength;
    bool anyMoved = false;

    // 1. Update virtual pipe outflows & apply strict mass-conservation factor K
    for (i32 z = 0; z < height; ++z) {
        for (i32 x = 0; x < width; ++x) {
            TerrainVertexSample& c = grid[idx(x, z)];

            // Only naturally submerged terrain is an infinite ocean source. A
            // terraform cut below sea level must receive water through a real
            // connected source instead of becoming an ocean by altitude alone.
            if (c.isOceanSource) {
                c.waterDepth = std::max(c.waterDepth, seaLevelY - c.height);
            }
            // Mountain spring head gently pulls local water surface toward springTargetY,
            // waiting until water drops past `springHysteresis` to avoid micro-oscillation.
            if (c.isSpring && c.springEnabled && !c.springStopped && c.springTargetY > -1e8f) {
                const f32 desiredDepth = std::clamp(c.springTargetY - c.height, 0.0f, params.maxDepth);
                const f32 diff = desiredDepth - c.waterDepth;
                if (c.springStopWhenFull && diff <= params.springHysteresis) {
                    c.springStopped = true;
                } else if (diff > params.springHysteresis) {
                    c.waterDepth += diff * std::min(1.0f, c.springFlowRate * dt * 4.0f);
                    anyMoved = true;
                }
            }

            if (c.waterDepth <= 1e-4f) {
                c.fluxL = 0.0f;
                c.fluxR = 0.0f;
                c.fluxD = 0.0f;
                c.fluxU = 0.0f;
                continue;
            }

            const f32 hSelf = c.height + c.waterDepth;
            auto updatePipe = [&](f32 oldF, i32 nx, i32 nz) noexcept -> f32 {
                if (nx < 0 || nx >= width || nz < 0 || nz >= height) {
                    return 0.0f;
                }
                const TerrainVertexSample& nb = grid[idx(nx, nz)];
                const f32 nbDepth = nb.isOceanSource
                    ? std::max(nb.waterDepth, seaLevelY - nb.height)
                    : nb.waterDepth;
                const f32 hNb = nb.height + nbDepth;
                const f32 crest = edgeCrest(x, z, nx, nz);
                const f32 deltaH = std::isfinite(crest)
                    ? std::max(hSelf - crest, 0.0f) - std::max(hNb - crest, 0.0f)
                    : hSelf - hNb;
                if (std::isfinite(crest) && hSelf <= crest && hNb <= crest) {
                    return 0.0f;
                }
                const f32 f = oldF * params.damping + accelScale * deltaH;
                return (f > 0.0f) ? f : 0.0f;
            };

            c.fluxL = updatePipe(c.fluxL, x - 1, z);
            c.fluxR = updatePipe(c.fluxR, x + 1, z);
            c.fluxD = updatePipe(c.fluxD, x, z - 1);
            c.fluxU = updatePipe(c.fluxU, x, z + 1);

            const f32 sumOut = c.fluxL + c.fluxR + c.fluxD + c.fluxU;
            if (sumOut > 1e-6f) {
                // Guarantee cell can NEVER emit more water than it physically contains!
                const f32 maxOut = (c.waterDepth * cellArea) / dt;
                if (sumOut > maxOut) {
                    const f32 k = maxOut / sumOut;
                    c.fluxL *= k;
                    c.fluxR *= k;
                    c.fluxD *= k;
                    c.fluxU *= k;
                }
            }
        }
    }

    // 2. Integrate net inflow - outflow into waterDepth & compute horizontal velocity
    for (i32 z = 0; z < height; ++z) {
        for (i32 x = 0; x < width; ++x) {
            TerrainVertexSample& c = grid[idx(x, z)];
            const f32 inL = (x > 0)          ? grid[idx(x - 1, z)].fluxR : 0.0f;
            const f32 inR = (x + 1 < width)  ? grid[idx(x + 1, z)].fluxL : 0.0f;
            const f32 inD = (z > 0)          ? grid[idx(x, z - 1)].fluxU : 0.0f;
            const f32 inU = (z + 1 < height) ? grid[idx(x, z + 1)].fluxD : 0.0f;

            const f32 sumIn = inL + inR + inD + inU;
            const f32 sumOut = c.fluxL + c.fluxR + c.fluxD + c.fluxU;
            const f32 dV = dt * (sumIn - sumOut);
            const f32 oldDepth = c.waterDepth;

            f32 newDepth = oldDepth + dV / cellArea;
            if (c.isOceanSource) {
                newDepth = std::max(newDepth, seaLevelY - c.height);
            }
            if (newDepth < params.minDepth && !c.isSpring && !c.isOceanSource) {
                newDepth = 0.0f;
            }
            c.waterDepth = std::clamp(newDepth, 0.0f, params.maxDepth);

            const f32 avgDepth = std::max(0.18f, 0.5f * (oldDepth + c.waterDepth));
            const f32 wx = 0.5f * ((inL - c.fluxL) + (c.fluxR - inR));
            const f32 wz = 0.5f * ((inD - c.fluxD) + (c.fluxU - inU));
            c.flowVel = glm::vec2{
                std::clamp(wx / (params.pipeLength * avgDepth), -6.0f, 6.0f),
                std::clamp(wz / (params.pipeLength * avgDepth), -6.0f, 6.0f),
            };

            if (std::abs(c.waterDepth - oldDepth) > 0.002f ||
                (std::abs(c.flowVel.x) + std::abs(c.flowVel.y)) > 0.08f) {
                anyMoved = true;
            }
        }
    }

    return anyMoved;
}

} // namespace voxel
