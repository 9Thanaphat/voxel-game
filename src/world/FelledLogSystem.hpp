#pragma once

#include "core/Types.hpp"
#include "world/TreeSystem.hpp"

#include <glm/gtc/quaternion.hpp>
#include <glm/mat4x4.hpp>
#include <glm/vec2.hpp>
#include <glm/vec3.hpp>

#include <array>
#include <functional>
#include <optional>

namespace voxel {

/// Pure-CPU free 6-DOF 3D rigid-body ragdoll representing a felled tree trunk or bucked log.
/// Tracks full position, linear velocity, 3D quaternion orientation, and 3D angular velocity
/// so felled trees fall, bounce on branches, twist, roll freely down slopes, and drift in rivers.
struct FelledLog {
    // Full 6-DOF rigid-body state (center of mass at midpoint of trunk [0..length])
    glm::vec3 centerPos{0.0f};
    glm::vec3 linearVel{0.0f};
    glm::quat orientation{1.0f, 0.0f, 0.0f, 0.0f};
    glm::vec3 angularVel{0.0f};

    // Derived world endpoints kept synchronized for raycasting, rendering, and splitting
    glm::vec3 posA{0.0f}; // Base end (local y = -length * 0.5)
    glm::vec3 posB{0.0f}; // Tip end  (local y = +length * 0.5)

    f32 length = 4.5f;
    f32 radius = 0.28f;
    f32 crownRadius = 1.45f; // Canopy contact spread when hasCanopy == true
    f32 mass = 6.0f;
    bool hasCanopy = false;

    i32 hp = 3;
    i32 maxHp = 3;
    i32 splitsRemaining = 1; // 1 = Whole Trunk -> splits into 2 Medium Logs; 0 = splits into Wood drops
    i32 woodYield = 3;
    TreeSpecies species = TreeSpecies::Oak;
    u32 treeSeed = 0U;
    f32 shakeTimer = 0.0f;
    f32 ageSec = 0.0f;
    bool highlighted = false;

    /// Synchronizes derived world endpoints posA/posB from centerPos + orientation.
    void syncEndpoints() noexcept;

    /// Full 3D rigid-body transform matrix (origin at centerPos, local +Y along trunk axis).
    [[nodiscard]] glm::mat4 worldMatrix() const noexcept;

    /// Full 3D transform matrix anchored at the base end (posA) with local +Y along trunk axis.
    [[nodiscard]] glm::mat4 baseWorldMatrix() const noexcept;
};

struct FelledLogHit {
    f32 distance = 0.0f;
    glm::vec3 point{0.0f};
};

struct LogWaterSample {
    bool loaded = false;
    f32 waterDepth = 0.0f;
    f32 surfaceY = 0.0f;
    glm::vec2 velocityXZ{0.0f};
};

using LogTerrainHeightFn = std::function<std::optional<f32>(f32 wx, f32 wz)>;
using LogWaterFlowFn = std::function<LogWaterSample(f32 wx, f32 wz)>;

/// Spawns a freshly felled 6-DOF rigid-body tree trunk with natural tip-over torque along `fallDir`.
[[nodiscard]] FelledLog makeFelledTrunkFromTree(
    const glm::vec3& basePos,
    f32 trunkHeight,
    f32 trunkRadius,
    const glm::vec2& fallDir,
    i32 woodYield,
    TreeSpecies species,
    i32 splitsRemaining = 1,
    bool hasCanopy = true,
    f32 initialYawRad = 0.0f) noexcept;

/// Applies a true 3D off-center physical impulse at `worldPoint` (creates linear kick + angular spin!).
void applyFelledLogImpulse(
    FelledLog& log,
    const glm::vec3& worldPoint,
    const glm::vec3& impulse) noexcept;

/// Steps free 6-DOF rigid-body ragdoll physics:
/// gravity, multi-point trunk + canopy branch terrain contact impulses (r x J torque),
/// rolling friction, natural bouncing/tumbling on slopes, and river buoyancy/current torque.
void stepFelledLogPhysics(
    FelledLog& log,
    f32 dt,
    const LogTerrainHeightFn& sampleTerrainY,
    const LogWaterFlowFn& sampleWaterFlow = nullptr);

/// Resolves elastic contact between two free ragdoll logs so logs bounce & roll off each other.
void resolveFelledLogPairCollision(FelledLog& a, FelledLog& b) noexcept;

/// Raycasts the 3D capsule segment [posA, posB] for aiming with the Axe.
[[nodiscard]] std::optional<FelledLogHit> raycastFelledLog(
    const glm::vec3& rayOrigin,
    const glm::vec3& rayDir,
    f32 maxDistance,
    const FelledLog& log) noexcept;

/// Splits one felled trunk/log cleanly into 2 free 6-DOF child logs preserving orientation & adding separation spin.
[[nodiscard]] std::array<FelledLog, 2> splitFelledLog(const FelledLog& parent) noexcept;

} // namespace voxel
