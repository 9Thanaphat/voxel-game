#pragma once

#include "core/Types.hpp"

#include <glm/vec2.hpp>
#include <glm/vec3.hpp>

#include <functional>
#include <optional>
#include <vector>

namespace voxel {

enum class WheelSubmergedState : u8 {
    Dry = 0,
    Partial = 1,
    Full = 2,
};

[[nodiscard]] const char* wheelSubmergedName(WheelSubmergedState state) noexcept;

struct WaterwheelParams {
    f32 hMin = 0.15f;        // Below this depth, paddles clear the water (s_h = 0)
    f32 hOpt = 0.80f;        // Depth where paddles are fully engaged (s_h = 1)
    f32 kTorque = 55.0f;     // Torque per (m^3/s) discharge
    f32 kHead = 0.75f;       // Head-drop boost multiplier per meter of drop
    f32 maxHeadDrop = 2.5f;  // Clamp on upstream-downstream head difference (m)
    f32 tauMax = 100.0f;     // Maximum safe hydraulic torque
    f32 inertia = 14.0f;     // Rotational inertia (gives heavy wooden wheel feel)
    f32 damping = 3.2f;      // Shaft bearing friction
    f32 omegaMax = 4.2f;     // ~40 RPM ceiling
    f32 flowEmaAlpha = 0.12f;// Recommended Q_parallel smoothing
    f32 sampleOffset = 1.25f;// Upstream/downstream head probe offset (m)
    i32 warmupTicks = 8;     // 0.4s at 20 Hz after reloading into 9x9 window
};

/// Minimal water state sampled for one waterwheel tick (decouples from World header).
struct WaterwheelFlowInput {
    bool inActiveWindow = false;
    bool springActive = true;
    f32 waterDepth = 0.0f;
    glm::vec2 dischargeXZ{0.0f}; // Volumetric discharge q (m^3/s)
    f32 surfaceUp = 0.0f;        // Upstream water surface Y
    f32 surfaceDown = 0.0f;      // Downstream water surface Y
};

/// Compact persistent/offloadable waterwheel state (zero per-grid storage required).
struct WaterwheelState {
    u32 wheelId = 0U;
    glm::vec3 worldPos{0.0f};      // Bottom-center anchor in world space
    f32 yawRad = 0.0f;             // Facing direction along the channel (d = (sin(yaw), cos(yaw)))
    f32 radius = 1.55f;
    f32 width = 1.15f;

    // Hydraulic & mechanical state
    f32 qSmooth = 0.0f;            // EMA-filtered Q_parallel (m^3/s)
    f32 depth = 0.0f;
    f32 headDrop = 0.0f;
    f32 rawTorque = 0.0f;          // Latest hydraulic torque ([-tauMax, tauMax])
    f32 cachedTorque = 0.0f;       // Saved torque used during cold offload & warm-up
    f32 loadTorque = 0.0f;         // Connected machine/flume load (0, 15, 40, 75...)
    f32 omega = 0.0f;              // Angular velocity (rad/s)
    f32 angleRad = 0.0f;           // Current rendered wheel angle
    f32 smoothedPower = 0.0f;      // Net power proxy (|tau * omega|)

    WheelSubmergedState submerged = WheelSubmergedState::Dry;
    bool offloaded = false;
    i32 warmupTicksRemaining = 0;
    u64 lastTick = 0U;

    [[nodiscard]] glm::vec2 channelDirXZ() const noexcept;
    [[nodiscard]] f32 rpm() const noexcept { return omega * 9.54929659f; }
};

struct WaterwheelHit {
    u32 wheelId = 0U;
    f32 distance = 0.0f;
};

/// Advances one waterwheel by `dt` (typically 0.05s at 20 Hz).
/// Handles dry/partial/full depth ramp, head-drop boost, stall deadband, offload cold sim,
/// and 8-tick warm-up blending without ever dividing by waterDepth.
void stepWaterwheel(
    WaterwheelState& wheel,
    const WaterwheelFlowInput& input,
    f32 dt,
    const WaterwheelParams& params = {}) noexcept;

/// Raycasts against placed waterwheels for `[E]` inspection or `Shift+X` removal.
[[nodiscard]] std::optional<WaterwheelHit> raycastWaterwheels(
    const glm::vec3& origin,
    const glm::vec3& rawDir,
    f32 maxDist,
    const std::vector<WaterwheelState>& wheels) noexcept;

} // namespace voxel
