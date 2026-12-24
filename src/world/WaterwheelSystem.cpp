#include "world/WaterwheelSystem.hpp"
#include "world/WaterSolver.hpp"

#include <glm/geometric.hpp>

#include <algorithm>
#include <cmath>
#include <limits>

namespace voxel {

const char* wheelSubmergedName(WheelSubmergedState state) noexcept {
    switch (state) {
        case WheelSubmergedState::Dry:     return "DRY";
        case WheelSubmergedState::Partial: return "PARTIAL";
        case WheelSubmergedState::Full:    return "FULL";
    }
    return "DRY";
}

glm::vec2 WaterwheelState::channelDirXZ() const noexcept {
    return glm::vec2{std::sin(yawRad), std::cos(yawRad)};
}

void stepWaterwheel(
    WaterwheelState& wheel,
    const WaterwheelFlowInput& input,
    f32 dt,
    const WaterwheelParams& params) noexcept {
    if (dt <= 0.0f) {
        return;
    }

    ++wheel.lastTick;
    f32 targetTorque = 0.0f;

    if (!input.inActiveWindow) {
        // Cold Simulation (outside 9x9 live water window or inside Mine Layer):
        // Keep powering connected machinery with cachedTorque if spring stays open.
        wheel.offloaded = true;
        wheel.warmupTicksRemaining = params.warmupTicks;
        targetTorque = input.springActive ? wheel.cachedTorque : 0.0f;
    } else {
        if (wheel.offloaded) {
            wheel.offloaded = false;
            wheel.warmupTicksRemaining = params.warmupTicks;
        }

        const glm::vec2 dir = wheel.channelDirXZ();
        const f32 qParallel = input.dischargeXZ.x * dir.x + input.dischargeXZ.y * dir.y;
        const f32 ema = std::clamp(params.flowEmaAlpha, 0.01f, 1.0f);
        wheel.qSmooth += (qParallel - wheel.qSmooth) * ema;
        wheel.depth = std::max(0.0f, input.waterDepth);

        // Safe depth ramp: ZERO division by waterDepth -> impossible to explode as h -> 0
        const f32 sH = waterSmoothstep(params.hMin, params.hOpt, wheel.depth);
        if (wheel.depth < params.hMin) {
            wheel.submerged = WheelSubmergedState::Dry;
        } else if (wheel.depth < params.hOpt) {
            wheel.submerged = WheelSubmergedState::Partial;
        } else {
            wheel.submerged = WheelSubmergedState::Full;
        }

        // Head-drop boost along channel direction (upstream surface - downstream surface)
        const f32 dH = (qParallel >= 0.0f)
            ? std::max(0.0f, input.surfaceUp - input.surfaceDown)
            : std::max(0.0f, input.surfaceDown - input.surfaceUp);
        wheel.headDrop = dH;
        const f32 headBoost = 1.0f + params.kHead * std::clamp(dH, 0.0f, params.maxHeadDrop);

        const f32 liveTorque = std::clamp(
            params.kTorque * wheel.qSmooth * sH * headBoost,
            -params.tauMax,
            params.tauMax);

        if (wheel.warmupTicksRemaining > 0) {
            // Smoothly blend from cachedTorque -> liveTorque over 8 ticks (0.4s)
            const f32 t = 1.0f - static_cast<f32>(wheel.warmupTicksRemaining) /
                                     static_cast<f32>(std::max(1, params.warmupTicks));
            targetTorque = wheel.cachedTorque + (liveTorque - wheel.cachedTorque) * std::clamp(t, 0.0f, 1.0f);
            --wheel.warmupTicksRemaining;
        } else {
            targetTorque = liveTorque;
            wheel.cachedTorque += (liveTorque - wheel.cachedTorque) * 0.10f;
        }
    }

    wheel.rawTorque = targetTorque;

    // Rotational dynamics with inertia, bearing damping, and non-reversing stall deadband
    const f32 load = std::max(0.0f, wheel.loadTorque);
    constexpr f32 kStallOmega = 0.03f;
    if (std::abs(wheel.omega) < kStallOmega && std::abs(targetTorque) <= load) {
        wheel.omega = 0.0f;
    } else {
        const f32 sign = (wheel.omega > kStallOmega)
            ? 1.0f
            : ((wheel.omega < -kStallOmega) ? -1.0f : ((targetTorque >= 0.0f) ? 1.0f : -1.0f));
        const f32 loadOppose = sign * load;
        const f32 netTorque = targetTorque - loadOppose - params.damping * wheel.omega;
        const f32 alpha = netTorque / std::max(0.1f, params.inertia);
        const f32 prevOmega = wheel.omega;
        wheel.omega = std::clamp(wheel.omega + alpha * dt, -params.omegaMax, params.omegaMax);
        // Prevent load friction from flipping wheel direction past zero
        if (std::abs(targetTorque) <= load && prevOmega * wheel.omega < 0.0f) {
            wheel.omega = 0.0f;
        }
    }

    wheel.angleRad = std::fmod(wheel.angleRad + wheel.omega * dt, 6.2831853f);
    const f32 instPower = std::abs(targetTorque * wheel.omega);
    wheel.smoothedPower += (instPower - wheel.smoothedPower) * 0.15f;
}

std::optional<WaterwheelHit> raycastWaterwheels(
    const glm::vec3& origin,
    const glm::vec3& rawDir,
    f32 maxDist,
    const std::vector<WaterwheelState>& wheels) noexcept {
    const f32 dLen = glm::length(rawDir);
    if (dLen < 1e-5f || wheels.empty()) {
        return std::nullopt;
    }
    const glm::vec3 dir = rawDir / dLen;

    f32 bestT = maxDist;
    std::optional<WaterwheelHit> best;
    for (const WaterwheelState& w : wheels) {
        const f32 r = w.radius + 0.35f;
        const glm::vec3 bMin = w.worldPos + glm::vec3{-r, -0.35f, -r};
        const glm::vec3 bMax = w.worldPos + glm::vec3{ r, w.radius * 2.0f + 0.45f,  r};

        f32 tMin = 0.0f;
        f32 tMax = bestT;
        bool miss = false;
        for (int a = 0; a < 3; ++a) {
            if (std::abs(dir[a]) < 1e-6f) {
                if (origin[a] < bMin[a] || origin[a] > bMax[a]) {
                    miss = true;
                    break;
                }
            } else {
                const f32 inv = 1.0f / dir[a];
                f32 t0 = (bMin[a] - origin[a]) * inv;
                f32 t1 = (bMax[a] - origin[a]) * inv;
                if (t0 > t1) std::swap(t0, t1);
                tMin = std::max(tMin, t0);
                tMax = std::min(tMax, t1);
                if (tMin > tMax) {
                    miss = true;
                    break;
                }
            }
        }
        if (!miss && tMin >= 0.0f && tMin < bestT) {
            bestT = tMin;
            best = WaterwheelHit{w.wheelId, tMin};
        }
    }
    return best;
}

} // namespace voxel
