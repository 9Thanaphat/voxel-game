#pragma once

#include "core/Types.hpp"

#include <glm/vec2.hpp>
#include <glm/vec3.hpp>

#include <functional>
#include <optional>

namespace voxel {

struct PlayerBody {
    glm::vec3 position{0.0f, 0.0f, 0.0f}; // Feet center position
    glm::vec3 velocity{0.0f, 0.0f, 0.0f};
    f32 halfWidth = 0.30f;
    f32 height = 1.80f;
    f32 eyeHeight = 1.62f;
    bool onGround = false;
    bool inWater = false;

    [[nodiscard]] glm::vec3 eyePosition() const noexcept {
        return position + glm::vec3{0.0f, eyeHeight, 0.0f};
    }

    [[nodiscard]] glm::vec3 aabbMin() const noexcept {
        return glm::vec3{position.x - halfWidth, position.y, position.z - halfWidth};
    }

    [[nodiscard]] glm::vec3 aabbMax() const noexcept {
        return glm::vec3{position.x + halfWidth, position.y + height, position.z + halfWidth};
    }
};

struct MoveInput {
    glm::vec3 wishHorizontal{0.0f}; // Normalized or zero XZ horizontal input
    bool jumpPressed = false;
    bool crouchPressed = false;
    bool sprint = false;
};

struct PhysicsParams {
    f32 walkSpeed = 6.5f;
    f32 sprintMultiplier = 1.55f;
    f32 jumpSpeed = 8.4f;
    f32 gravity = 26.0f;
    f32 maxFallSpeed = 48.0f;
    f32 waterGravity = 6.5f;
    f32 waterSwimSpeed = 4.2f;
    f32 waterMaxFallSpeed = 3.5f;
};

struct WadingWaterInfo {
    f32 surfaceY = -1e9f;
    f32 depth = 0.0f;
    glm::vec2 flowVelXZ{0.0f};
};

struct CarveSupportInfo {
    f32 floorY = 0.0f;
    f32 ceilingY = 1e9f;
    bool hasCeiling = false;
    bool insideCarvedColumn = false;
};

using WorldBlockQuery = std::function<BlockId(i32, i32, i32)>;
using HeightmapQuery = std::function<std::optional<f32>(f32, f32)>;
using WaterFlowQuery = std::function<WadingWaterInfo(f32, f32)>;
using CarveSupportQuery = std::function<std::optional<CarveSupportInfo>(f32, f32, f32, f32)>;

/// Returns true if the player's AABB overlaps the unit block [bx, bx+1] x [by, by+1] x [bz, bz+1].
[[nodiscard]] bool aabbIntersectsBlock(
    const PlayerBody& body,
    i32 bx,
    i32 by,
    i32 bz) noexcept;

/// Advances player physics by dt with gravity, jumping, water swimming, and
/// sub-stepped axis-separated AABB collision resolution against solid voxels.
void stepPlayerPhysics(
    PlayerBody& body,
    const MoveInput& input,
    f32 dt,
    const WorldBlockQuery& queryBlock,
    const PhysicsParams& params = {});

/// Advances player physics over a continuous Valheim-style heightmap terrain:
/// zero stair-steps, smooth uphill/downhill glide, steep-cliff blocking, and swimming.
void stepPlayerPhysicsHeightmap(
    PlayerBody& body,
    const MoveInput& input,
    f32 dt,
    const HeightmapQuery& queryHeight,
    f32 waterLevelY,
    const PhysicsParams& params = {},
    const WaterFlowQuery& queryWater = nullptr,
    const CarveSupportQuery& queryCarveSupport = nullptr);

} // namespace voxel
