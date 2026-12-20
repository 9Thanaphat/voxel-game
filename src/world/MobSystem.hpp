#pragma once

#include "core/Types.hpp"
#include "world/Physics.hpp"

#include <glm/vec3.hpp>

#include <vector>

namespace voxel {

/// Physics body for a voxel mob entity (reuses AABB collision & gravity).
struct MobBody {
    PlayerBody body{};
    PhysicsParams physics{};
};

/// Simple autonomous random-wander AI with 1-block obstacle auto-jumping.
struct WanderAi {
    f32 moveDirX = 0.0f;
    f32 moveDirZ = 0.0f;
    f32 stateTimer = 0.0f;
    f32 jumpCooldown = 0.0f;
    bool walking = false;
    u32 rngState = 12345U;
    std::vector<glm::vec3> plannedPath;
};

/// Visual box properties for simple cube entities.
struct MobVisual {
    glm::vec3 color{0.94f, 0.36f, 0.34f};
    glm::vec3 size{0.8f, 0.8f, 0.8f};
    LightSample light{packLight(0, 0, 0, 15)};
};

/// Creates a default cube mob body (0.8 x 0.8 x 0.8) positioned at feetPos.
[[nodiscard]] MobBody makeCubeMobBody(const glm::vec3& feetPos) noexcept;

/// Advances random wandering AI + AABB voxel physics (auto-jumps 1-block ledges, swims in water).
void stepMobAiAndPhysics(
    MobBody& mob,
    WanderAi& ai,
    f32 dt,
    const WorldBlockQuery& queryBlock);

/// Advances wandering AI + smooth Valheim-style heightmap physics for Overworld mobs.
void stepMobAiAndPhysicsHeightmap(
    MobBody& mob,
    WanderAi& ai,
    f32 dt,
    const HeightmapQuery& queryHeight,
    f32 waterLevelY);

} // namespace voxel
