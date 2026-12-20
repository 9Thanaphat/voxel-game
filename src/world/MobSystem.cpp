#include "world/MobSystem.hpp"
#include "world/SmoothTerrain.hpp"

#include <algorithm>
#include <cmath>

namespace voxel {

namespace {

constexpr f32 kTwoPi = 6.28318530718f;

[[nodiscard]] u32 nextRng(u32& state) noexcept {
    u32 x = (state == 0U) ? 2463534242U : state;
    x ^= x << 13U;
    x ^= x >> 17U;
    x ^= x << 5U;
    state = x;
    return x;
}

[[nodiscard]] f32 randRange(u32& state, f32 lo, f32 hi) noexcept {
    const f32 t = static_cast<f32>(nextRng(state) & 0x00FFFFFFU) / static_cast<f32>(0x01000000U);
    return lo + t * (hi - lo);
}

void pickNewWanderState(WanderAi& ai, bool forceWalk) noexcept {
    const bool startWalking = forceWalk || (randRange(ai.rngState, 0.0f, 1.0f) < 0.72f);
    ai.walking = startWalking;

    if (ai.walking) {
        const f32 angle = randRange(ai.rngState, 0.0f, kTwoPi);
        ai.moveDirX = std::cos(angle);
        ai.moveDirZ = std::sin(angle);
        ai.stateTimer = randRange(ai.rngState, 1.6f, 3.8f);
    } else {
        ai.moveDirX = 0.0f;
        ai.moveDirZ = 0.0f;
        ai.stateTimer = randRange(ai.rngState, 0.7f, 2.0f);
    }
}

} // namespace

MobBody makeCubeMobBody(const glm::vec3& feetPos) noexcept {
    MobBody mob{};
    mob.body.position = feetPos;
    mob.body.halfWidth = 0.40f;
    mob.body.height = 0.80f;
    mob.body.eyeHeight = 0.55f;
    mob.physics.walkSpeed = 2.6f;
    mob.physics.jumpSpeed = 8.4f;
    mob.physics.gravity = 26.0f;
    mob.physics.waterSwimSpeed = 2.4f;
    return mob;
}

void stepMobAiAndPhysics(
    MobBody& mob,
    WanderAi& ai,
    f32 dt,
    const WorldBlockQuery& queryBlock) {
    if (dt <= 0.0f) {
        return;
    }

    ai.stateTimer -= dt;
    ai.jumpCooldown = std::max(0.0f, ai.jumpCooldown - dt);

    if (ai.stateTimer <= 0.0f) {
        pickNewWanderState(ai, false);
    }

    MoveInput input{};
    if (ai.walking) {
        input.wishHorizontal = glm::vec3{ai.moveDirX, 0.0f, ai.moveDirZ};

        // Check ahead: glide naturally on smooth terrain slopes; only jump over crisp 1-block steps
        const f32 probeDist = mob.body.halfWidth + 0.35f;
        const f32 aheadX = mob.body.position.x + ai.moveDirX * probeDist;
        const f32 aheadZ = mob.body.position.z + ai.moveDirZ * probeDist;
        const auto aheadSmooth =
            sampleSmoothSurfaceY(aheadX, mob.body.position.y, aheadZ, queryBlock, 2);

        if (aheadSmooth.has_value()) {
            const f32 rise = *aheadSmooth - mob.body.position.y;
            if (rise > probeDist * 1.72f + 0.15f) {
                // Unwalkable steep cliff ahead -> turn to a new direction
                pickNewWanderState(ai, true);
                input.wishHorizontal = glm::vec3{ai.moveDirX, 0.0f, ai.moveDirZ};
            }
        } else {
            const i32 fx = static_cast<i32>(std::floor(aheadX));
            const i32 fy = static_cast<i32>(std::floor(mob.body.position.y + 0.1f));
            const i32 fz = static_cast<i32>(std::floor(aheadZ));
            const BlockId aheadBlock = queryBlock(fx, fy, fz);

            if (isCollidable(aheadBlock) && !isSmoothTerrain(aheadBlock) &&
                (static_cast<f32>(fy) + blockTopHeight(aheadBlock) - mob.body.position.y) > 0.55f) {
                const bool spaceAbove = !isCollidable(queryBlock(fx, fy + 1, fz));
                if (spaceAbove && mob.body.onGround && ai.jumpCooldown <= 0.0f) {
                    input.jumpPressed = true;
                    ai.jumpCooldown = 0.45f;
                } else if (!spaceAbove) {
                    pickNewWanderState(ai, true);
                    input.wishHorizontal = glm::vec3{ai.moveDirX, 0.0f, ai.moveDirZ};
                }
            }
        }
    }

    // Keep afloat when swimming in water
    if (mob.body.inWater) {
        input.jumpPressed = true;
    }

    const glm::vec3 posBefore = mob.body.position;
    stepPlayerPhysics(mob.body, input, dt, queryBlock, mob.physics);

    // If still stuck horizontally against a corner, gently pick a fresh direction
    if (ai.walking && mob.body.onGround && ai.jumpCooldown <= 0.0f) {
        const f32 dx = mob.body.position.x - posBefore.x;
        const f32 dz = mob.body.position.z - posBefore.z;
        if (dx * dx + dz * dz < (0.08f * dt) * (0.08f * dt)) {
            pickNewWanderState(ai, true);
        }
    }

    // Build terrain-hugging predicted path polyline for visualization
    ai.plannedPath.clear();
    if (ai.walking && ai.stateTimer > 0.05f) {
        const f32 totalDist = std::clamp(mob.physics.walkSpeed * ai.stateTimer, 0.5f, 12.0f);
        constexpr f32 kStepDist = 0.5f;
        const i32 steps = std::max(1, static_cast<i32>(std::ceil(totalDist / kStepDist)));

        ai.plannedPath.reserve(static_cast<std::size_t>(steps + 1));
        ai.plannedPath.push_back(mob.body.position + glm::vec3{0.0f, 0.06f, 0.0f});

        f32 curY = mob.body.position.y;
        for (i32 s = 1; s <= steps; ++s) {
            const f32 d = std::min(static_cast<f32>(s) * kStepDist, totalDist);
            const f32 px = mob.body.position.x + ai.moveDirX * d;
            const f32 pz = mob.body.position.z + ai.moveDirZ * d;

            const auto smoothY = sampleSmoothSurfaceY(px, curY, pz, queryBlock, 2);
            if (smoothY.has_value()) {
                if ((*smoothY - curY) > kStepDist * 1.85f + 0.25f) {
                    break;
                }
                curY = *smoothY;
                ai.plannedPath.push_back(glm::vec3{px, curY + 0.06f, pz});
                continue;
            }

            const i32 bx = static_cast<i32>(std::floor(px));
            const i32 bz = static_cast<i32>(std::floor(pz));
            i32 by = static_cast<i32>(std::floor(curY + 0.05f));

            if (isCollidable(queryBlock(bx, by, bz))) {
                if (!isCollidable(queryBlock(bx, by + 1, bz))) {
                    ++by;
                } else {
                    break;
                }
            } else {
                for (i32 drop = 0; drop < 3; ++drop) {
                    if (!isCollidable(queryBlock(bx, by - 1, bz))) {
                        --by;
                    } else {
                        break;
                    }
                }
            }

            curY = static_cast<f32>(by);
            ai.plannedPath.push_back(glm::vec3{px, curY + 0.06f, pz});
        }
    }
}

void stepMobAiAndPhysicsHeightmap(
    MobBody& mob,
    WanderAi& ai,
    f32 dt,
    const HeightmapQuery& queryHeight,
    f32 waterLevelY) {
    if (dt <= 0.0f || !queryHeight) {
        return;
    }

    ai.stateTimer -= dt;
    ai.jumpCooldown = std::max(0.0f, ai.jumpCooldown - dt);
    if (ai.stateTimer <= 0.0f) {
        pickNewWanderState(ai, false);
    }

    MoveInput input{};
    if (ai.walking) {
        input.wishHorizontal = glm::vec3{ai.moveDirX, 0.0f, ai.moveDirZ};
        const f32 probeDist = mob.body.halfWidth + 0.55f;
        const f32 aheadX = mob.body.position.x + ai.moveDirX * probeDist;
        const f32 aheadZ = mob.body.position.z + ai.moveDirZ * probeDist;
        const auto aheadH = queryHeight(aheadX, aheadZ);
        if (!aheadH.has_value() || (*aheadH - mob.body.position.y) > probeDist * 1.45f) {
            pickNewWanderState(ai, true);
            input.wishHorizontal = glm::vec3{ai.moveDirX, 0.0f, ai.moveDirZ};
        }
    }

    if (mob.body.inWater) {
        input.jumpPressed = true;
    }

    const glm::vec3 posBefore = mob.body.position;
    stepPlayerPhysicsHeightmap(mob.body, input, dt, queryHeight, waterLevelY, mob.physics);

    if (ai.walking && mob.body.onGround) {
        const f32 dx = mob.body.position.x - posBefore.x;
        const f32 dz = mob.body.position.z - posBefore.z;
        if (dx * dx + dz * dz < (0.08f * dt) * (0.08f * dt)) {
            pickNewWanderState(ai, true);
        }
    }

    ai.plannedPath.clear();
    if (ai.walking && ai.stateTimer > 0.05f) {
        const f32 totalDist = std::clamp(mob.physics.walkSpeed * ai.stateTimer, 0.5f, 12.0f);
        constexpr f32 kStepDist = 0.5f;
        const i32 steps = std::max(1, static_cast<i32>(std::ceil(totalDist / kStepDist)));
        ai.plannedPath.reserve(static_cast<std::size_t>(steps + 1));
        ai.plannedPath.push_back(mob.body.position + glm::vec3{0.0f, 0.06f, 0.0f});

        f32 prevY = mob.body.position.y;
        for (i32 s = 1; s <= steps; ++s) {
            const f32 d = std::min(static_cast<f32>(s) * kStepDist, totalDist);
            const f32 px = mob.body.position.x + ai.moveDirX * d;
            const f32 pz = mob.body.position.z + ai.moveDirZ * d;
            const auto h = queryHeight(px, pz);
            if (!h.has_value() || (*h - prevY) > kStepDist * 1.65f) {
                break;
            }
            prevY = *h;
            ai.plannedPath.push_back(glm::vec3{px, prevY + 0.06f, pz});
        }
    }
}

} // namespace voxel
