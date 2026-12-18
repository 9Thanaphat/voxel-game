#include "world/MobSystem.hpp"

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

        // Check block directly ahead at feet level: hop over 1-block steps, turn away from tall walls
        const f32 probeDist = mob.body.halfWidth + 0.35f;
        const i32 fx = static_cast<i32>(std::floor(mob.body.position.x + ai.moveDirX * probeDist));
        const i32 fy = static_cast<i32>(std::floor(mob.body.position.y + 0.1f));
        const i32 fz = static_cast<i32>(std::floor(mob.body.position.z + ai.moveDirZ * probeDist));

        if (isCollidable(queryBlock(fx, fy, fz))) {
            const bool spaceAbove = !isCollidable(queryBlock(fx, fy + 1, fz));
            if (spaceAbove && mob.body.onGround && ai.jumpCooldown <= 0.0f) {
                input.jumpPressed = true;
                ai.jumpCooldown = 0.45f;
            } else if (!spaceAbove) {
                // Tall wall ahead -> pick a new random direction
                pickNewWanderState(ai, true);
                input.wishHorizontal = glm::vec3{ai.moveDirX, 0.0f, ai.moveDirZ};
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

        f32 curY = std::floor(mob.body.position.y + 0.05f);
        for (i32 s = 1; s <= steps; ++s) {
            const f32 d = std::min(static_cast<f32>(s) * kStepDist, totalDist);
            const f32 px = mob.body.position.x + ai.moveDirX * d;
            const f32 pz = mob.body.position.z + ai.moveDirZ * d;
            const i32 bx = static_cast<i32>(std::floor(px));
            const i32 bz = static_cast<i32>(std::floor(pz));
            i32 by = static_cast<i32>(curY);

            if (isCollidable(queryBlock(bx, by, bz))) {
                // Step up 1-block ledge if open above; stop at tall walls (>= 2 blocks)
                if (!isCollidable(queryBlock(bx, by + 1, bz))) {
                    ++by;
                } else {
                    break;
                }
            } else {
                // Drop down onto ground below (up to 3 blocks)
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

} // namespace voxel
