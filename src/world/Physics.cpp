#include "world/Physics.hpp"

#include <algorithm>
#include <cmath>

namespace voxel {

namespace {

constexpr f32 kSkinEps = 1e-4f;
constexpr f32 kMaxSubStepDist = 0.20f;

[[nodiscard]] bool hasWaterOverlap(
    const PlayerBody& body,
    const WorldBlockQuery& queryBlock) {
    const glm::vec3 bMin = body.aabbMin();
    const glm::vec3 bMax = body.aabbMax();

    const i32 minX = static_cast<i32>(std::floor(bMin.x + kSkinEps));
    const i32 maxX = static_cast<i32>(std::floor(bMax.x - kSkinEps));
    const i32 minY = static_cast<i32>(std::floor(bMin.y + 0.1f));
    const i32 maxY = static_cast<i32>(std::floor(bMax.y - 0.1f));
    const i32 minZ = static_cast<i32>(std::floor(bMin.z + kSkinEps));
    const i32 maxZ = static_cast<i32>(std::floor(bMax.z - kSkinEps));

    for (i32 y = minY; y <= maxY; ++y) {
        for (i32 z = minZ; z <= maxZ; ++z) {
            for (i32 x = minX; x <= maxX; ++x) {
                if (queryBlock(x, y, z) == BlockId::Water) {
                    return true;
                }
            }
        }
    }
    return false;
}

void moveAxisX(PlayerBody& body, f32 dx, const WorldBlockQuery& queryBlock) {
    if (std::abs(dx) <= 1e-7f) {
        return;
    }

    const f32 targetX = body.position.x + dx;
    const i32 minY = static_cast<i32>(std::floor(body.position.y + kSkinEps));
    const i32 maxY = static_cast<i32>(std::floor(body.position.y + body.height - kSkinEps));
    const i32 minZ = static_cast<i32>(std::floor(body.position.z - body.halfWidth + kSkinEps));
    const i32 maxZ = static_cast<i32>(std::floor(body.position.z + body.halfWidth - kSkinEps));

    if (dx > 0.0f) {
        const i32 startX = static_cast<i32>(std::floor(body.position.x + body.halfWidth - kSkinEps));
        const i32 endX = static_cast<i32>(std::floor(targetX + body.halfWidth));
        for (i32 bx = startX; bx <= endX; ++bx) {
            for (i32 by = minY; by <= maxY; ++by) {
                for (i32 bz = minZ; bz <= maxZ; ++bz) {
                    if (isCollidable(queryBlock(bx, by, bz))) {
                        body.position.x = static_cast<f32>(bx) - body.halfWidth - kSkinEps;
                        body.velocity.x = 0.0f;
                        return;
                    }
                }
            }
        }
    } else {
        const i32 startX = static_cast<i32>(std::floor(body.position.x - body.halfWidth + kSkinEps));
        const i32 endX = static_cast<i32>(std::floor(targetX - body.halfWidth));
        for (i32 bx = startX; bx >= endX; --bx) {
            for (i32 by = minY; by <= maxY; ++by) {
                for (i32 bz = minZ; bz <= maxZ; ++bz) {
                    if (isCollidable(queryBlock(bx, by, bz))) {
                        body.position.x = static_cast<f32>(bx + 1) + body.halfWidth + kSkinEps;
                        body.velocity.x = 0.0f;
                        return;
                    }
                }
            }
        }
    }

    body.position.x = targetX;
}

void moveAxisZ(PlayerBody& body, f32 dz, const WorldBlockQuery& queryBlock) {
    if (std::abs(dz) <= 1e-7f) {
        return;
    }

    const f32 targetZ = body.position.z + dz;
    const i32 minY = static_cast<i32>(std::floor(body.position.y + kSkinEps));
    const i32 maxY = static_cast<i32>(std::floor(body.position.y + body.height - kSkinEps));
    const i32 minX = static_cast<i32>(std::floor(body.position.x - body.halfWidth + kSkinEps));
    const i32 maxX = static_cast<i32>(std::floor(body.position.x + body.halfWidth - kSkinEps));

    if (dz > 0.0f) {
        const i32 startZ = static_cast<i32>(std::floor(body.position.z + body.halfWidth - kSkinEps));
        const i32 endZ = static_cast<i32>(std::floor(targetZ + body.halfWidth));
        for (i32 bz = startZ; bz <= endZ; ++bz) {
            for (i32 by = minY; by <= maxY; ++by) {
                for (i32 bx = minX; bx <= maxX; ++bx) {
                    if (isCollidable(queryBlock(bx, by, bz))) {
                        body.position.z = static_cast<f32>(bz) - body.halfWidth - kSkinEps;
                        body.velocity.z = 0.0f;
                        return;
                    }
                }
            }
        }
    } else {
        const i32 startZ = static_cast<i32>(std::floor(body.position.z - body.halfWidth + kSkinEps));
        const i32 endZ = static_cast<i32>(std::floor(targetZ - body.halfWidth));
        for (i32 bz = startZ; bz >= endZ; --bz) {
            for (i32 by = minY; by <= maxY; ++by) {
                for (i32 bx = minX; bx <= maxX; ++bx) {
                    if (isCollidable(queryBlock(bx, by, bz))) {
                        body.position.z = static_cast<f32>(bz + 1) + body.halfWidth + kSkinEps;
                        body.velocity.z = 0.0f;
                        return;
                    }
                }
            }
        }
    }

    body.position.z = targetZ;
}

void moveAxisY(PlayerBody& body, f32 dy, const WorldBlockQuery& queryBlock) {
    if (std::abs(dy) <= 1e-7f) {
        return;
    }

    const f32 targetY = body.position.y + dy;
    const i32 minX = static_cast<i32>(std::floor(body.position.x - body.halfWidth + kSkinEps));
    const i32 maxX = static_cast<i32>(std::floor(body.position.x + body.halfWidth - kSkinEps));
    const i32 minZ = static_cast<i32>(std::floor(body.position.z - body.halfWidth + kSkinEps));
    const i32 maxZ = static_cast<i32>(std::floor(body.position.z + body.halfWidth - kSkinEps));

    if (dy > 0.0f) {
        const i32 startY = static_cast<i32>(std::floor(body.position.y + body.height - kSkinEps));
        const i32 endY = static_cast<i32>(std::floor(targetY + body.height));
        for (i32 by = startY; by <= endY; ++by) {
            for (i32 bz = minZ; bz <= maxZ; ++bz) {
                for (i32 bx = minX; bx <= maxX; ++bx) {
                    if (isCollidable(queryBlock(bx, by, bz))) {
                        body.position.y = static_cast<f32>(by) - body.height - kSkinEps;
                        body.velocity.y = 0.0f;
                        return;
                    }
                }
            }
        }
    } else {
        const i32 startY = static_cast<i32>(std::floor(body.position.y + kSkinEps));
        const i32 endY = static_cast<i32>(std::floor(targetY));
        for (i32 by = startY; by >= endY; --by) {
            for (i32 bz = minZ; bz <= maxZ; ++bz) {
                for (i32 bx = minX; bx <= maxX; ++bx) {
                    if (isCollidable(queryBlock(bx, by, bz))) {
                        body.position.y = static_cast<f32>(by + 1);
                        body.velocity.y = 0.0f;
                        body.onGround = true;
                        return;
                    }
                }
            }
        }
    }

    body.position.y = targetY;
}

} // namespace

bool aabbIntersectsBlock(const PlayerBody& body, i32 bx, i32 by, i32 bz) noexcept {
    const glm::vec3 pMin = body.aabbMin();
    const glm::vec3 pMax = body.aabbMax();

    const f32 bMinX = static_cast<f32>(bx);
    const f32 bMinY = static_cast<f32>(by);
    const f32 bMinZ = static_cast<f32>(bz);

    return (pMin.x < bMinX + 1.0f - kSkinEps && pMax.x > bMinX + kSkinEps) &&
           (pMin.y < bMinY + 1.0f - kSkinEps && pMax.y > bMinY + kSkinEps) &&
           (pMin.z < bMinZ + 1.0f - kSkinEps && pMax.z > bMinZ + kSkinEps);
}

void stepPlayerPhysics(
    PlayerBody& body,
    const MoveInput& input,
    f32 dt,
    const WorldBlockQuery& queryBlock,
    const PhysicsParams& params) {
    if (dt <= 0.0f) {
        return;
    }

    body.inWater = hasWaterOverlap(body, queryBlock);

    f32 targetSpeed = body.inWater ? params.waterSwimSpeed : params.walkSpeed;
    if (input.sprint && !body.inWater) {
        targetSpeed *= params.sprintMultiplier;
    }

    // Responsive ground / air / water horizontal control
    const glm::vec3 targetVel = input.wishHorizontal * targetSpeed;
    const f32 accel = body.onGround ? 18.0f : (body.inWater ? 8.0f : 6.0f);
    const f32 blend = std::min(1.0f, accel * dt);
    body.velocity.x += (targetVel.x - body.velocity.x) * blend;
    body.velocity.z += (targetVel.z - body.velocity.z) * blend;

    // Vertical forces: jump, swim, gravity
    if (body.inWater) {
        if (input.jumpPressed) {
            body.velocity.y = params.waterSwimSpeed;
        } else if (input.crouchPressed) {
            body.velocity.y = -params.waterSwimSpeed;
        } else {
            body.velocity.y = std::max(
                body.velocity.y - params.waterGravity * dt,
                -params.waterMaxFallSpeed);
        }
    } else {
        if (input.jumpPressed && body.onGround) {
            body.velocity.y = params.jumpSpeed;
            body.onGround = false;
        }
        body.velocity.y = std::max(
            body.velocity.y - params.gravity * dt,
            -params.maxFallSpeed);
    }

    // Sub-step displacement so fast movement never tunnels through 1-block walls/floors
    const glm::vec3 totalDelta = body.velocity * dt;
    const f32 maxAxisMove = std::max({
        std::abs(totalDelta.x),
        std::abs(totalDelta.y),
        std::abs(totalDelta.z),
    });
    const i32 subSteps = std::max(1, static_cast<i32>(std::ceil(maxAxisMove / kMaxSubStepDist)));
    const f32 subDt = dt / static_cast<f32>(subSteps);

    body.onGround = false;
    for (i32 s = 0; s < subSteps; ++s) {
        moveAxisX(body, body.velocity.x * subDt, queryBlock);
        moveAxisZ(body, body.velocity.z * subDt, queryBlock);
        moveAxisY(body, body.velocity.y * subDt, queryBlock);
    }
}

} // namespace voxel
