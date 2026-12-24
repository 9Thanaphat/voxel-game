#pragma once

#include "core/Types.hpp"
#include "world/HeightmapChunk.hpp"
#include "world/WeatherSystem.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <vector>

namespace voxel {

/// Cities: Skylines / Mei et al. (2007) 2D Shallow-Water Virtual-Pipe parameters.
struct PipeWaterParams {
    f32 gravity = 9.81f;
    f32 pipeArea = 0.78f;     // Cross-sectional area of virtual pipes (livelier open-channel flow)
    f32 pipeLength = 1.0f;    // Distance between grid vertices (1.0m)
    f32 damping = 0.965f;     // Momentum retention in deep channels (shallow beds get extra friction)
    f32 minDepth = 0.006f;    // Thin film evaporation threshold
    f32 maxDepth = 6.0f;      // Safety ceiling against runaway numeric spikes on flat terrain
    f32 carvedMaxDepth = 18.0f; // Deeper safety ceiling inside carved vertical shafts
    f32 springRate = 0.45f;       // Gentle refill rate for mountain spring heads
    f32 springHysteresis = 0.08f; // Only refill after water drops noticeably below target

    // Safe 4-dir flux -> flow vector & EMA filtering (prevents velocity blow-up as h -> 0)
    f32 flowMinDepth = 0.03f;      // Below this film thickness, surface velocity ramps to 0
    f32 flowOptDepth = 0.24f;      // Depth where full depth-averaged velocity is reached
    f32 maxFlowSpeed = 6.5f;       // Hard horizontal velocity ceiling (m/s)
    f32 dischargeEmaAlpha = 0.24f; // 20 Hz EMA smoothing for volumetric discharge q
    f32 velocityEmaAlpha = 0.28f;  // 20 Hz EMA smoothing for velocity v

    // Rain, Soil Moisture & Evaporation balance
    f32 soilSeepageRate = 0.025f;  // Max infiltration rate (m/s): beats light rain (~0.016), loses to storm (~0.06)
    f32 moistureCapacity = 1.0f;   // Saturated soil threshold (moisture_max)
    f32 soilMoistureGain = 0.35f;  // Moisture units gained per meter of infiltrated water
    f32 soilDryRate = 0.004f;      // Very slow drying so soil stays moist long after rain stops
    f32 surfaceEvapRate = 0.008f;  // Shallow non-ocean/non-spring surface evaporation (m/s)
    f32 edgeDrainFactor = 0.15f;   // Gentle outflow drain at open outer borders of 9x9 window
};

struct RainStepInput {
    f32 rainRateMps = 0.0f;                    // Global weather rain rate (m/s)
    const std::vector<f32>* shelter = nullptr; // Optional [0..1] canopy/roof interception per cell
    bool drainOpenBorders = false;             // Gently drain excess water at open 9x9 borders
};

/// Smoothstep helper [0..1] used for shallow-depth ramps (no division by near-zero h).
[[nodiscard]] inline f32 waterSmoothstep(f32 edge0, f32 edge1, f32 x) noexcept {
    if (edge1 <= edge0) {
        return (x >= edge1) ? 1.0f : 0.0f;
    }
    const f32 t = std::clamp((x - edge0) / (edge1 - edge0), 0.0f, 1.0f);
    return t * t * (3.0f - 2.0f * t);
}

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
    const PipeBarrierGrid* barriers = nullptr,
    const RainStepInput* rain = nullptr,
    const std::vector<bool>* carvedPitMask = nullptr) noexcept {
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

            // 0. Distributed Rain -> Infiltration (Soil Moisture) vs Surface Runoff
            if (rain != nullptr && rain->rainRateMps > 1e-5f) {
                const f32 shelterVal = (rain->shelter != nullptr && rain->shelter->size() == grid.size())
                    ? std::clamp((*rain->shelter)[idx(x, z)], 0.0f, 1.0f)
                    : 0.0f;
                const f32 rainAdd = rain->rainRateMps * biomeRainFactor(c.biome) * (1.0f - shelterVal) * dt;
                if (rainAdd > 0.0f && !c.isOceanSource) {
                    const f32 room = std::max(0.0f, params.moistureCapacity - c.moisture);
                    const f32 maxWaterForSoil = room / std::max(params.soilMoistureGain, 1e-4f);
                    const f32 seep = std::min({rainAdd, params.soilSeepageRate * dt, maxWaterForSoil});
                    const f32 oldMoist = c.moisture;
                    c.moisture = std::min(params.moistureCapacity, c.moisture + seep * params.soilMoistureGain);
                    const f32 runoff = std::max(0.0f, rainAdd - seep);
                    if (runoff > 0.0f) {
                        c.waterDepth = std::min(params.maxDepth, c.waterDepth + runoff);
                        anyMoved = true;
                    } else if (std::abs(c.moisture - oldMoist) > 1e-5f) {
                        anyMoved = true;
                    }
                }
            } else if (!c.isOceanSource) {
                // Flowing / standing water actively soaks into soil underneath (visibly within seconds)
                if (c.waterDepth > 0.015f) {
                    const f32 room = std::max(0.0f, params.moistureCapacity - c.moisture);
                    const f32 soakGain = std::min(room, (0.09f + 0.08f * std::min(c.waterDepth, 1.0f)) * dt);
                    c.moisture = std::min(params.moistureCapacity, c.moisture + soakGain);
                    if (!c.isSpring && soakGain > 0.0f) {
                        const f32 waterAbsorbed = soakGain * 0.08f;
                        c.waterDepth = std::max(0.0f, c.waterDepth - waterAbsorbed);
                    }
                } else if (c.moisture > 0.0f) {
                    // Asymmetric drying: soil stays moist much longer than surface water puddles
                    c.moisture = std::max(0.0f, c.moisture - params.soilDryRate * dt);
                }
            }

            // Gentle surface evaporation when dry (non-ocean, non-spring cells only)
            if (!c.isOceanSource && !c.isSpring && c.waterDepth > 0.0f &&
                (rain == nullptr || rain->rainRateMps <= 1e-5f)) {
                c.waterDepth = std::max(0.0f, c.waterDepth - params.surfaceEvapRate * dt);
            }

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
                // Depth-dependent riverbed friction (Manning-like): thin films cling to soil,
                // deeper channels preserve real horizontal momentum and carry waves further.
                const f32 avgEdgeDepth = 0.5f * (c.waterDepth + nbDepth);
                const f32 bedFriction = std::clamp(
                    (params.damping - 0.18f) + 0.18f * waterSmoothstep(0.02f, 0.72f, avgEdgeDepth),
                    0.70f,
                    params.damping);
                const f32 f = oldF * bedFriction + accelScale * deltaH;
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
            } else if (rain != nullptr && rain->drainOpenBorders && !c.isSpring &&
                       (x == 0 || x == width - 1 || z == 0 || z == height - 1) &&
                       newDepth > 0.0f) {
                // Gentle open-border outflow drain prevents unbounded ponding in long storms
                newDepth = std::max(0.0f, newDepth - newDepth * std::min(1.0f, params.edgeDrainFactor * dt));
            }
            if (newDepth < params.minDepth && !c.isSpring && !c.isOceanSource) {
                newDepth = 0.0f;
            }
            const f32 cellMaxDepth =
                (carvedPitMask != nullptr && carvedPitMask->size() == grid.size() && (*carvedPitMask)[idx(x, z)])
                    ? params.carvedMaxDepth
                    : params.maxDepth;
            c.waterDepth = std::clamp(newDepth, 0.0f, cellMaxDepth);

            // Volumetric discharge q (m^3/s per 1m width) filtered with EMA (safe for waterwheels!)
            const f32 qx = 0.5f * ((inL - c.fluxL) + (c.fluxR - inR));
            const f32 qz = 0.5f * ((inD - c.fluxD) + (c.fluxU - inU));
            const glm::vec2 rawQ{qx, qz};
            const f32 qAlpha = std::clamp(params.dischargeEmaAlpha, 0.01f, 1.0f);
            c.flowDischarge += (rawQ - c.flowDischarge) * qAlpha;

            // Depth-ramped velocity v (never explodes as waterDepth -> 0) + EMA smoothing
            const f32 avgDepth = std::max(0.12f, 0.5f * (oldDepth + c.waterDepth));
            const f32 depthRamp = waterSmoothstep(params.flowMinDepth, params.flowOptDepth, c.waterDepth);
            glm::vec2 rawV{
                (qx / (params.pipeLength * avgDepth)) * depthRamp,
                (qz / (params.pipeLength * avgDepth)) * depthRamp,
            };
            const f32 rawSpeedSq = rawV.x * rawV.x + rawV.y * rawV.y;
            const f32 maxSpd = std::max(0.1f, params.maxFlowSpeed);
            if (rawSpeedSq > maxSpd * maxSpd) {
                const f32 s = maxSpd / std::sqrt(rawSpeedSq);
                rawV *= s;
            }
            const f32 vAlpha = std::clamp(params.velocityEmaAlpha, 0.01f, 1.0f);
            c.flowVel += (rawV - c.flowVel) * vAlpha;

            if (std::abs(c.waterDepth - oldDepth) > 0.002f ||
                (std::abs(c.flowVel.x) + std::abs(c.flowVel.y)) > 0.08f) {
                anyMoved = true;
            }
        }
    }

    // 3. Lateral capillary soil moisture seepage (riverbanks & ponds soak nearby soil outward)
    const f32 spreadRate = std::min(0.22f, 0.35f * dt);
    if (spreadRate > 1e-5f) {
        std::vector<f32> prevMoist(grid.size());
        for (std::size_t i = 0; i < grid.size(); ++i) {
            prevMoist[i] = grid[i].isOceanSource ? params.moistureCapacity : grid[i].moisture;
        }
        for (i32 z = 0; z < height; ++z) {
            for (i32 x = 0; x < width; ++x) {
                TerrainVertexSample& c = grid[idx(x, z)];
                if (c.isOceanSource) {
                    continue;
                }
                const f32 selfM = prevMoist[idx(x, z)];
                f32 maxNbM = selfM;
                if (x > 0)          maxNbM = std::max(maxNbM, prevMoist[idx(x - 1, z)]);
                if (x + 1 < width)  maxNbM = std::max(maxNbM, prevMoist[idx(x + 1, z)]);
                if (z > 0)          maxNbM = std::max(maxNbM, prevMoist[idx(x, z - 1)]);
                if (z + 1 < height) maxNbM = std::max(maxNbM, prevMoist[idx(x, z + 1)]);
                const f32 targetM = maxNbM * 0.88f; // Gentle outward decay so bank halo spans ~3-5m
                if (targetM > selfM + 0.002f) {
                    const f32 dm = (targetM - selfM) * spreadRate;
                    c.moisture = std::min(params.moistureCapacity, selfM + dm);
                }
            }
        }
    }

    return anyMoved;
}

} // namespace voxel
