#include "world/Physics.hpp"
#include "world/PlanetFrame.hpp"
#include "world/SmoothTerrain.hpp"

#include <glm/geometric.hpp>

#include <algorithm>
#include <cmath>
#include <optional>

namespace voxel {

namespace {

constexpr f32 kSkinEps = 1e-4f;
constexpr f32 kMaxSubStepDist = 0.18f;
constexpr f32 kSupportSearchHeight = 0.55f;
constexpr f32 kMaxWalkSlopeRisePerUnit = 1.72f;
constexpr f32 kMaxWalkSlopeDropPerUnit = 1.95f;
constexpr f32 kMaxShoulderSlopeAllowance = 0.66f;

[[nodiscard]] bool alwaysLoaded(i32, i32, i32) noexcept {
    return true;
}

/// Evaluates the smooth surface height of column (bx, sy, bz) at world (wx, wz) clamped inside the cell.
[[nodiscard]] f32 evalCellSmoothYAt(
    i32 bx,
    i32 sy,
    i32 bz,
    f32 wx,
    f32 wz,
    const WorldBlockQuery& queryBlock) noexcept {
    const f32 y0 = evalColumnCornerY(bx, sy, bz, bx,     bz,     queryBlock, alwaysLoaded);
    const f32 y1 = evalColumnCornerY(bx, sy, bz, bx,     bz + 1, queryBlock, alwaysLoaded);
    const f32 y2 = evalColumnCornerY(bx, sy, bz, bx + 1, bz + 1, queryBlock, alwaysLoaded);
    const f32 y3 = evalColumnCornerY(bx, sy, bz, bx + 1, bz,     queryBlock, alwaysLoaded);
    const f32 fx = std::clamp(wx - static_cast<f32>(bx), 0.0f, 1.0f);
    const f32 fz = std::clamp(wz - static_cast<f32>(bz), 0.0f, 1.0f);
    return interpolateSmoothQuadY(y0, y1, y2, y3, fx, fz);
}

/// Finds the exposed smooth surface Y in column (bx, bz) connected continuously upward from `by` (up to +3).
[[nodiscard]] std::optional<i32> findConnectedSmoothTop(
    i32 bx,
    i32 by,
    i32 bz,
    const WorldBlockQuery& queryBlock) noexcept {
    for (i32 wy = by; wy <= by + kSmoothSearchRadius; ++wy) {
        if (!isSmoothTerrain(queryBlock(bx, wy, bz))) {
            return std::nullopt;
        }
        if (isExposedSmoothSurface(bx, wy, bz, queryBlock)) {
            return wy;
        }
    }
    return std::nullopt;
}

/// Checks whether the player's AABB at feet position (posX, posY, posZ) is free of crisp walls,
/// low cave ceilings, and steep unwalkable cliffs while allowing contact with walkable smooth slopes.
[[nodiscard]] bool isBodyClearAt(
    f32 posX,
    f32 posY,
    f32 posZ,
    const PlayerBody& body,
    const WorldBlockQuery& queryBlock) {
    const i32 minX = static_cast<i32>(std::floor(posX - body.halfWidth + kSkinEps));
    const i32 maxX = static_cast<i32>(std::floor(posX + body.halfWidth - kSkinEps));
    const i32 minY = static_cast<i32>(std::floor(posY + kSkinEps));
    const i32 maxY = static_cast<i32>(std::floor(posY + body.height - kSkinEps));
    const i32 minZ = static_cast<i32>(std::floor(posZ - body.halfWidth + kSkinEps));
    const i32 maxZ = static_cast<i32>(std::floor(posZ + body.halfWidth - kSkinEps));

    for (i32 by = minY; by <= maxY; ++by) {
        for (i32 bz = minZ; bz <= maxZ; ++bz) {
            for (i32 bx = minX; bx <= maxX; ++bx) {
                const BlockId id = queryBlock(bx, by, bz);
                if (!isCollidable(id)) {
                    continue;
                }

                if (!isSmoothTerrain(id)) {
                    const f32 topY = static_cast<f32>(by) + blockTopHeight(id);
                    if (posY < topY - kSkinEps) {
                        return false;
                    }
                    continue;
                }

                // Floating cave roof / overhang ceiling block with empty air underneath it
                if (static_cast<f32>(by) > posY + 0.35f &&
                    !coversBottomFace(queryBlock(bx, by - 1, bz))) {
                    return false;
                }

                const auto syOpt = findConnectedSmoothTop(bx, by, bz, queryBlock);
                if (!syOpt.has_value()) {
                    // Deep buried cave wall or smooth earth capped by a crisp building block
                    if (posY < static_cast<f32>(by + 1) - kSkinEps) {
                        return false;
                    }
                    continue;
                }

                const f32 cx = std::clamp(
                    posX,
                    static_cast<f32>(bx),
                    static_cast<f32>(bx + 1));
                const f32 cz = std::clamp(
                    posZ,
                    static_cast<f32>(bz),
                    static_cast<f32>(bz + 1));
                const f32 cellSurfY = evalCellSmoothYAt(bx, *syOpt, bz, cx, cz, queryBlock);
                if (cellSurfY > posY + kMaxShoulderSlopeAllowance) {
                    return false;
                }
            }
        }
    }
    return true;
}

/// Highest crisp block support directly beneath the footprint at or near `posY`.
[[nodiscard]] f32 findCrispSupportUnderFootprint(
    f32 posX,
    f32 posY,
    f32 posZ,
    const PlayerBody& body,
    const WorldBlockQuery& queryBlock) {
    const i32 minX = static_cast<i32>(std::floor(posX - body.halfWidth + kSkinEps));
    const i32 maxX = static_cast<i32>(std::floor(posX + body.halfWidth - kSkinEps));
    const i32 minY = static_cast<i32>(std::floor(posY - 0.20f));
    const i32 maxY = static_cast<i32>(std::floor(posY + kSkinEps));
    const i32 minZ = static_cast<i32>(std::floor(posZ - body.halfWidth + kSkinEps));
    const i32 maxZ = static_cast<i32>(std::floor(posZ + body.halfWidth - kSkinEps));

    f32 best = -1e9f;
    for (i32 by = minY; by <= maxY; ++by) {
        for (i32 bz = minZ; bz <= maxZ; ++bz) {
            for (i32 bx = minX; bx <= maxX; ++bx) {
                const BlockId id = queryBlock(bx, by, bz);
                if (!isCollidable(id) || isSmoothTerrain(id)) {
                    continue;
                }
                const f32 topY = static_cast<f32>(by) + blockTopHeight(id);
                if (topY <= posY + kSupportSearchHeight) {
                    best = std::max(best, topY);
                }
            }
        }
    }
    return best;
}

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
                if (baseBlock(queryBlock(x, y, z)) == BlockId::Water) {
                    return true;
                }
            }
        }
    }
    return false;
}

void moveHorizontalAxis(
    PlayerBody& body,
    bool& grounded,
    int axis,
    f32 delta,
    const WorldBlockQuery& queryBlock) {
    if (std::abs(delta) <= 1e-7f) {
        return;
    }

    auto tryAdvance = [&](f32 stepDelta) -> bool {
        glm::vec3 cand = body.position;
        cand[axis] += stepDelta;

        const auto smoothOpt = sampleSmoothSurfaceY(cand.x, body.position.y, cand.z, queryBlock, 2);
        const f32 absDelta = std::abs(stepDelta);

        // 1. Continuous smooth surface glide (both uphill and downhill without discrete block steps)
        if (grounded && smoothOpt.has_value()) {
            const f32 crispFloor =
                findCrispSupportUnderFootprint(cand.x, body.position.y, cand.z, body, queryBlock);
            if (crispFloor <= *smoothOpt + kSkinEps) {
                const f32 rise = *smoothOpt - body.position.y;
                const f32 maxRise = absDelta * kMaxWalkSlopeRisePerUnit + 0.10f;
                const f32 maxDrop = absDelta * kMaxWalkSlopeDropPerUnit + 0.16f;
                if (rise <= maxRise && rise >= -maxDrop &&
                    isBodyClearAt(cand.x, *smoothOpt, cand.z, body, queryBlock)) {
                    body.position = glm::vec3{cand.x, *smoothOpt, cand.z};
                    return true;
                }
            }
        }

        // 2. Airborne landing onto an uphill smooth slope while moving horizontally
        if (!grounded && body.velocity.y <= 0.0f && smoothOpt.has_value() &&
            body.position.y < *smoothOpt &&
            (*smoothOpt - body.position.y) <= absDelta * kMaxWalkSlopeRisePerUnit + 0.10f &&
            isBodyClearAt(cand.x, *smoothOpt, cand.z, body, queryBlock)) {
            body.position = glm::vec3{cand.x, *smoothOpt, cand.z};
            body.velocity.y = 0.0f;
            grounded = true;
            return true;
        }

        // 3. Flat / airborne movement at current Y (must not tunnel below smooth surface)
        const bool aboveSmooth =
            !smoothOpt.has_value() || (body.position.y >= *smoothOpt - kSkinEps);
        if (aboveSmooth && isBodyClearAt(cand.x, body.position.y, cand.z, body, queryBlock)) {
            body.position[axis] = cand[axis];
            if (grounded && smoothOpt.has_value() &&
                (body.position.y - *smoothOpt) > absDelta * kMaxWalkSlopeDropPerUnit + 0.16f) {
                // Stepped off a sharp drop-off ledge into mid-air
                grounded = false;
            }
            return true;
        }

        return false;
    };

    if (tryAdvance(delta)) {
        return;
    }

    // Binary search closest valid contact position against crisp wall or steep cliff
    f32 lo = 0.0f;
    f32 hi = delta;
    for (int iter = 0; iter < 6; ++iter) {
        const f32 mid = 0.5f * (lo + hi);
        const PlayerBody saved = body;
        const bool savedGrounded = grounded;
        if (tryAdvance(mid)) {
            body = saved;
            grounded = savedGrounded;
            lo = mid;
        } else {
            hi = mid;
        }
    }
    if (std::abs(lo) > 1e-6f) {
        (void)tryAdvance(lo);
    }
    body.velocity[axis] = 0.0f;
}

void moveAxisY(
    PlayerBody& body,
    bool& grounded,
    f32 dy,
    const WorldBlockQuery& queryBlock) {
    if (std::abs(dy) <= 1e-7f) {
        return;
    }

    const f32 targetY = body.position.y + dy;
    const i32 minX = static_cast<i32>(std::floor(body.position.x - body.halfWidth + kSkinEps));
    const i32 maxX = static_cast<i32>(std::floor(body.position.x + body.halfWidth - kSkinEps));
    const i32 minZ = static_cast<i32>(std::floor(body.position.z - body.halfWidth + kSkinEps));
    const i32 maxZ = static_cast<i32>(std::floor(body.position.z + body.halfWidth - kSkinEps));

    if (dy > 0.0f) {
        grounded = false;
        const i32 startY = static_cast<i32>(std::floor(body.position.y + body.height - kSkinEps));
        const i32 endY = static_cast<i32>(std::floor(targetY + body.height));
        for (i32 by = startY; by <= endY; ++by) {
            for (i32 bz = minZ; bz <= maxZ; ++bz) {
                for (i32 bx = minX; bx <= maxX; ++bx) {
                    const BlockId id = queryBlock(bx, by, bz);
                    if (!isCollidable(id)) {
                        continue;
                    }
                    // Ignore ground slope voxels below waist height while jumping off a hill
                    if (isSmoothTerrain(id) && static_cast<f32>(by) < body.position.y + 0.95f &&
                        coversBottomFace(queryBlock(bx, by - 1, bz))) {
                        continue;
                    }
                    body.position.y = static_cast<f32>(by) - body.height - kSkinEps;
                    body.velocity.y = 0.0f;
                    return;
                }
            }
        }
        body.position.y = targetY;
        return;
    }

    // Downward movement (gravity / landing / staying glued to smooth terrain)
    f32 highestSupport = -1e9f;
    bool landed = false;

    const auto centerSmooth =
        sampleSmoothSurfaceY(body.position.x, body.position.y, body.position.z, queryBlock, 3);
    if (centerSmooth.has_value()) {
        const f32 tol = grounded ? 0.14f : 0.06f;
        if (body.position.y >= *centerSmooth - tol && targetY <= *centerSmooth + kSkinEps) {
            highestSupport = std::max(highestSupport, *centerSmooth);
            landed = true;
        }
    }

    const i32 startY = static_cast<i32>(std::floor(body.position.y + 0.5f));
    const i32 endY = static_cast<i32>(std::floor(targetY)) - 1;
    for (i32 by = startY; by >= endY; --by) {
        for (i32 bz = minZ; bz <= maxZ; ++bz) {
            for (i32 bx = minX; bx <= maxX; ++bx) {
                const BlockId id = queryBlock(bx, by, bz);
                if (!isCollidable(id)) {
                    continue;
                }
                if (!isSmoothTerrain(id)) {
                    const f32 topY = static_cast<f32>(by) + blockTopHeight(id);
                    if (body.position.y >= topY - kSkinEps && targetY <= topY) {
                        highestSupport = std::max(highestSupport, topY);
                        landed = true;
                    }
                } else if (!centerSmooth.has_value() &&
                           isExposedSmoothSurface(bx, by, bz, queryBlock)) {
                    // Toe overhang support when standing on the lip of a smooth cliff over empty air
                    const f32 cx = std::clamp(
                        body.position.x,
                        static_cast<f32>(bx),
                        static_cast<f32>(bx + 1));
                    const f32 cz = std::clamp(
                        body.position.z,
                        static_cast<f32>(bz),
                        static_cast<f32>(bz + 1));
                    const f32 edgeY = evalCellSmoothYAt(bx, by, bz, cx, cz, queryBlock);
                    if (body.position.y >= edgeY - 0.06f && targetY <= edgeY) {
                        highestSupport = std::max(highestSupport, edgeY);
                        landed = true;
                    }
                }
            }
        }
        if (landed && !centerSmooth.has_value()) {
            break;
        }
    }

    if (landed) {
        body.position.y = highestSupport;
        body.velocity.y = 0.0f;
        grounded = true;
        return;
    }

    grounded = false;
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

    bool grounded = body.onGround && !body.inWater && (body.velocity.y <= 0.0f);
    for (i32 s = 0; s < subSteps; ++s) {
        moveHorizontalAxis(body, grounded, 0, body.velocity.x * subDt, queryBlock);
        moveHorizontalAxis(body, grounded, 2, body.velocity.z * subDt, queryBlock);
        moveAxisY(body, grounded, body.velocity.y * subDt, queryBlock);
    }
    body.onGround = grounded;
}

void stepPlayerPhysicsHeightmap(
    PlayerBody& body,
    const MoveInput& input,
    f32 dt,
    const HeightmapQuery& queryHeight,
    f32 waterLevelY,
    const PhysicsParams& params,
    const WaterFlowQuery& queryWater,
    const CarveSupportQuery& queryCarveSupport) {
    if (dt <= 0.0f || !queryHeight) {
        return;
    }

    WadingWaterInfo waterInfo{};
    waterInfo.surfaceY = waterLevelY;
    if (queryWater) {
        waterInfo = queryWater(body.position.x, body.position.z);
    }
    const f32 activeSurfaceY = (waterInfo.surfaceY > -1e8f) ? waterInfo.surfaceY : waterLevelY;
    body.inWater = (body.position.y + 0.55f < activeSurfaceY);

    f32 targetSpeed = body.inWater ? params.waterSwimSpeed : params.walkSpeed;
    if (input.sprint && !body.inWater) {
        targetSpeed *= params.sprintMultiplier;
    }

    glm::vec3 targetVel = input.wishHorizontal * targetSpeed;
    // One-way gentle wading current push (only when water depth >= 0.18m to ignore thin film)
    if (waterInfo.depth >= 0.18f && (body.position.y < activeSurfaceY)) {
        const f32 t = std::clamp((waterInfo.depth - 0.18f) / (0.70f - 0.18f), 0.0f, 1.0f);
        const f32 pushWeight = t * t * (3.0f - 2.0f * t);
        glm::vec2 pushXZ = waterInfo.flowVelXZ * (0.65f * pushWeight);
        const f32 pushLenSq = pushXZ.x * pushXZ.x + pushXZ.y * pushXZ.y;
        constexpr f32 kMaxCurrentPush = 3.0f;
        if (pushLenSq > kMaxCurrentPush * kMaxCurrentPush) {
            pushXZ *= kMaxCurrentPush / std::sqrt(pushLenSq);
        }
        targetVel.x += pushXZ.x;
        targetVel.z += pushXZ.y;
    }
    const f32 accel = body.onGround ? 18.0f : (body.inWater ? 8.0f : 6.0f);
    const f32 blend = std::min(1.0f, accel * dt);
    body.velocity.x += (targetVel.x - body.velocity.x) * blend;
    body.velocity.z += (targetVel.z - body.velocity.z) * blend;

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

    constexpr f32 kMaxCliffRisePerMeter = 1.65f; // ~59 deg max walkable cliff

    const glm::vec3 totalDelta = body.velocity * dt;
    const f32 maxAxisMove = std::max({
        std::abs(totalDelta.x),
        std::abs(totalDelta.y),
        std::abs(totalDelta.z),
    });
    const i32 subSteps = std::max(1, static_cast<i32>(std::ceil(maxAxisMove / kMaxSubStepDist)));
    const f32 subDt = dt / static_cast<f32>(subSteps);

    bool grounded = body.onGround && !body.inWater && (body.velocity.y <= 0.0f);
    for (i32 s = 0; s < subSteps; ++s) {
        // Horizontal move with cliff slope blocking (axis-separated for smooth wall sliding)
        for (int axis : {0, 2}) {
            const f32 d = body.velocity[axis] * subDt;
            if (std::abs(d) <= 1e-7f) {
                continue;
            }
            glm::vec3 cand = body.position;
            cand[axis] += d;
            if (queryCarveSupport) {
                const auto cs = queryCarveSupport(cand.x, body.position.y, cand.z, body.height);
                if (cs.has_value() && cs->insideCarvedColumn) {
                    // Block if vertical step exceeds 0.55m or tunnel headroom is too low
                    if (cs->floorY > body.position.y + 0.55f) {
                        body.velocity[axis] = 0.0f;
                        continue;
                    }
                    if (cs->hasCeiling && cs->ceilingY < std::max(cs->floorY, body.position.y) + body.height - 0.12f) {
                        body.velocity[axis] = 0.0f;
                        continue;
                    }
                    body.position[axis] = cand[axis];
                    continue;
                }
            }
            const auto hCand = queryHeight(cand.x, cand.z);
            if (!hCand.has_value()) {
                body.velocity[axis] = 0.0f;
                continue;
            }
            const f32 maxAllowedY = body.position.y + std::max(std::abs(d) * kMaxCliffRisePerMeter + 0.14f, 0.55f);
            if (grounded && *hCand > maxAllowedY) {
                body.velocity[axis] = 0.0f;
                continue;
            }
            if (!grounded && body.velocity.y > 0.0f && *hCand > body.position.y + 0.65f) {
                body.velocity[axis] = 0.0f;
                continue;
            }
            body.position[axis] = cand[axis];
        }

        // Vertical gravity / continuous terrain snap (with carved floor + ceiling overhang)
        const f32 nextY = body.position.y + body.velocity.y * subDt;
        std::optional<f32> groundOpt;
        f32 ceilingLimit = 1e9f;
        bool hasCeilingLimit = false;
        if (queryCarveSupport) {
            const auto cs = queryCarveSupport(body.position.x, body.position.y, body.position.z, body.height);
            if (cs.has_value()) {
                groundOpt = cs->floorY;
                if (cs->hasCeiling) {
                    ceilingLimit = cs->ceilingY;
                    hasCeilingLimit = true;
                }
            }
        }
        // Always check queryHeight (includes placed build Floors/Ramps/Roofs!) when not under a low cave ceiling,
        // so players can stand on Floors even inside carved chunks or bridges over pits.
        if (!hasCeilingLimit) {
            if (const auto qh = queryHeight(body.position.x, body.position.z); qh.has_value()) {
                groundOpt = groundOpt.has_value() ? std::max(*groundOpt, *qh) : qh;
            }
        } else if (!groundOpt.has_value()) {
            groundOpt = queryHeight(body.position.x, body.position.z);
        }
        if (hasCeilingLimit && body.velocity.y > 0.0f && nextY + body.height > ceilingLimit) {
            body.position.y = std::max(groundOpt.value_or(body.position.y), ceilingLimit - body.height);
            body.velocity.y = 0.0f;
            continue;
        }
        if (groundOpt.has_value()) {
            const f32 groundY = *groundOpt;
            if (grounded && body.velocity.y <= 0.0f) {
                const f32 drop = body.position.y - groundY;
                if (drop <= 0.55f) {
                    body.position.y = groundY;
                    body.velocity.y = 0.0f;
                    continue;
                }
                grounded = false;
            }
            if (nextY <= groundY) {
                body.position.y = groundY;
                body.velocity.y = 0.0f;
                grounded = !body.inWater;
                continue;
            }
        }
        body.position.y = nextY;
        grounded = false;
    }

    body.onGround = grounded;
    body.inWater = (body.position.y + 0.55f < activeSurfaceY);
}

void stepPlayerPhysicsSurfaceNets(
    PlayerBody& body,
    const MoveInput& input,
    f32 dt,
    const SolidityQuery& querySolidity,
    const PhysicsParams& params,
    f32 waterLevelY,
    const WaterPointQuery& queryWater) {
    if (dt <= 0.0f || !querySolidity) {
        return;
    }

    const auto checkInWater = [&]() noexcept -> bool {
        if (queryWater) {
            return queryWater(body.position.x, body.position.y + 0.55f, body.position.z);
        }
        return (body.position.y + 0.55f < waterLevelY);
    };

    body.inWater = checkInWater();
    const bool startedOnGround = body.onGround;

    const f32 baseSpeed = body.inWater ? params.waterSwimSpeed : params.walkSpeed;
    const f32 targetSpeed = (input.sprint && !body.inWater) ? baseSpeed * params.sprintMultiplier : baseSpeed;
    const glm::vec3 targetVel{
        input.wishHorizontal.x * targetSpeed,
        0.0f,
        input.wishHorizontal.z * targetSpeed,
    };
    const f32 accel = startedOnGround ? 18.0f : (body.inWater ? 8.0f : 6.0f);
    const f32 blend = std::min(1.0f, accel * dt);
    body.velocity.x += (targetVel.x - body.velocity.x) * blend;
    body.velocity.z += (targetVel.z - body.velocity.z) * blend;

    bool jumpedThisTick = false;
    if (body.inWater) {
        if (input.jumpPressed) {
            body.velocity.y = params.waterSwimSpeed;
            jumpedThisTick = true;
        } else if (input.crouchPressed) {
            body.velocity.y = -params.waterSwimSpeed;
        } else {
            body.velocity.y = std::max(body.velocity.y - params.waterGravity * dt, -params.waterMaxFallSpeed);
        }
    } else {
        if (input.jumpPressed && startedOnGround) {
            body.velocity.y = params.jumpSpeed;
            body.onGround = false;
            jumpedThisTick = true;
        }
        body.velocity.y = std::max(body.velocity.y - params.gravity * dt, -params.maxFallSpeed);
    }

    const auto solidAt = [&](const glm::vec3& p) noexcept -> bool {
        return querySolidity(p.x, p.y, p.z) >= 0.5f;
    };

    // 5-point footprint query keeps both feet flush on slopes & edges (no leg sinking!)
    // Radius is compact (0.165m) so the player still fits cleanly through 1m doorways.
    const f32 footR = body.halfWidth * 0.55f;
    const auto feetSolidityAt = [&](f32 x, f32 y, f32 z) noexcept -> f32 {
        f32 s = querySolidity(x, y, z);
        s = std::max(s, querySolidity(x + footR, y, z));
        s = std::max(s, querySolidity(x - footR, y, z));
        s = std::max(s, querySolidity(x, y, z + footR));
        s = std::max(s, querySolidity(x, y, z - footR));
        return s;
    };

    // Binary-search the exact 0.5 isosurface crossing between yAir (solidity < 0.5) and ySolid (>= 0.5)
    const auto refineSurfaceY = [&](f32 x, f32 z, f32 yAir, f32 ySolid) noexcept -> f32 {
        f32 a = yAir;
        f32 b = ySolid;
        for (int it = 0; it < 8; ++it) {
            const f32 mid = 0.5f * (a + b);
            if (feetSolidityAt(x, mid, z) >= 0.5f) {
                b = mid;
            } else {
                a = mid;
            }
        }
        return a;
    };

    const glm::vec3 totalDelta = body.velocity * dt;
    const f32 maxAxisMove = std::max({
        std::abs(totalDelta.x),
        std::abs(totalDelta.y),
        std::abs(totalDelta.z),
    });
    const i32 subSteps = std::max(1, static_cast<i32>(std::ceil(maxAxisMove / 0.22f)));
    const f32 subDt = dt / static_cast<f32>(subSteps);
    constexpr f32 kProbe = 0.14f;
    constexpr f32 kDownhillSnap = 0.55f;

    bool groundedNow = false;
    bool allowDownhillSnap = startedOnGround && !jumpedThisTick && !body.inWater;

    for (i32 s = 0; s < subSteps; ++s) {
        // ---- 1. Horizontal walls (axis-separated, knee-height lo lets slopes glide smoothly) ----
        for (int axis : {0, 2}) {
            const f32 d = body.velocity[axis] * subDt;
            if (std::abs(d) <= 1e-7f) {
                continue;
            }
            const f32 old = body.position[axis];
            body.position[axis] += d;
            const f32 sign = (d > 0.0f) ? 1.0f : -1.0f;
            const f32 lo = body.position.y + 0.65f; // Above walkable slope step-height
            const f32 mid = body.position.y + 1.15f;
            const f32 hi = body.position.y + body.height - 0.15f;
            glm::vec3 side = body.position;
            side[axis] += sign * body.halfWidth;
            const bool hit = solidAt({side[0], lo, side[2]}) ||
                             solidAt({side[0], mid, side[2]}) ||
                             solidAt({side[0], hi, side[2]});
            if (hit) {
                body.position[axis] = old;
                body.velocity[axis] = 0.0f;
            }
        }

        // ---- 2. Vertical resolution with exact binary-search surface placement ----
        const f32 prevY = body.position.y;
        body.position.y += body.velocity.y * subDt;
        const f32 feetS = feetSolidityAt(body.position.x, body.position.y, body.position.z);

        if (feetS >= 0.5f) {
            // Walking uphill or sunk slightly: eject smoothly to exact 0.5 surface (no 25cm hops!)
            f32 ySolid = body.position.y;
            bool foundAir = false;
            for (i32 i = 1; i <= 14; ++i) {
                const f32 yAir = body.position.y + kProbe * static_cast<f32>(i);
                if (feetSolidityAt(body.position.x, yAir, body.position.z) < 0.5f) {
                    body.position.y = refineSurfaceY(body.position.x, body.position.z, yAir, ySolid);
                    body.velocity.y = std::max(body.velocity.y, 0.0f);
                    groundedNow = !body.inWater;
                    allowDownhillSnap = groundedNow;
                    foundAir = true;
                    break;
                }
                ySolid = yAir;
            }
            if (!foundAir) {
                body.position.y = prevY;
                body.velocity.y = 0.0f;
            }
        } else if (body.velocity.y <= 0.0f) {
            // Falling or walking downhill: only snap up to kDownhillSnap when previously grounded
            // (prevents teleporting 3m down ledges when jumping or stepping off cliffs!).
            const f32 maxDrop = allowDownhillSnap ? kDownhillSnap : 0.05f;
            const f32 sweepTop = std::max(prevY, body.position.y);
            const f32 sweepBottom = body.position.y - maxDrop;
            f32 prevProbeY = sweepTop;
            bool touchedGround = false;

            const i32 steps = std::max(1, static_cast<i32>(std::ceil((sweepTop - sweepBottom) / kProbe)));
            for (i32 i = 1; i <= steps; ++i) {
                const f32 y = sweepTop - (sweepTop - sweepBottom) * (static_cast<f32>(i) / static_cast<f32>(steps));
                if (feetSolidityAt(body.position.x, y, body.position.z) >= 0.5f) {
                    body.position.y = refineSurfaceY(body.position.x, body.position.z, prevProbeY, y);
                    body.velocity.y = 0.0f;
                    groundedNow = !body.inWater;
                    allowDownhillSnap = groundedNow;
                    touchedGround = true;
                    break;
                }
                prevProbeY = y;
            }
            if (!touchedGround) {
                allowDownhillSnap = false;
            }
        } else {
            // Rising: clamp cleanly against ceilings via binary search
            const f32 headY = body.position.y + body.height;
            if (solidAt({body.position.x, headY, body.position.z})) {
                f32 ySolid = headY;
                for (i32 i = 1; i <= 12; ++i) {
                    const f32 yAir = headY - kProbe * static_cast<f32>(i);
                    if (!solidAt({body.position.x, yAir, body.position.z})) {
                        f32 a = yAir;
                        f32 b = ySolid;
                        for (int it = 0; it < 8; ++it) {
                            const f32 mid = 0.5f * (a + b);
                            if (solidAt({body.position.x, mid, body.position.z})) {
                                b = mid;
                            } else {
                                a = mid;
                            }
                        }
                        body.position.y = a - body.height;
                        body.velocity.y = 0.0f;
                        break;
                    }
                    ySolid = yAir;
                }
            }
            allowDownhillSnap = false;
        }
    }

    body.inWater = checkInWater();
    body.onGround = groundedNow && !body.inWater;
}

void stepPlayerPhysicsSpherical(
    SphericalBody& body,
    const glm::vec2& wishMoveEastSouth,
    bool jumpPressed,
    bool sprint,
    f32 dt,
    f64 planetRadius,
    const RadialGroundElevQuery& queryGroundElevMeters,
    const PhysicsParams& params) {
    const f32 safeDt = std::clamp(dt, 0.0f, 0.05f);
    if (safeDt <= 0.0f) {
        return;
    }

    const glm::dvec3 up = planetUp(body.worldPos);
    const glm::dvec3 refNorth{0.0, 1.0, 0.0};
    glm::dvec3 east = glm::cross(refNorth, up);
    const f64 eLen = glm::length(east);
    if (eLen > 1e-6) {
        east /= eLen;
    } else {
        east = glm::dvec3{0.0, 0.0, -1.0};
    }
    const glm::dvec3 south = glm::normalize(glm::cross(east, up));

    const f32 moveLen = glm::length(wishMoveEastSouth);
    const glm::vec2 dir = (moveLen > 1e-4f) ? (wishMoveEastSouth / std::max(1.0f, moveLen)) : glm::vec2{0.0f};
    const f32 speed = params.walkSpeed * (sprint ? params.sprintMultiplier : 1.0f);
    body.localVel.x = dir.x * speed;
    body.localVel.z = dir.y * speed;

    if (jumpPressed && body.onGround) {
        body.localVel.y = params.jumpSpeed;
        body.onGround = false;
    }
    body.localVel.y = std::max(body.localVel.y - params.gravity * safeDt, -params.maxFallSpeed);

    // Move along tangent plane + radial up in double precision
    body.worldPos += east * static_cast<f64>(body.localVel.x * safeDt) +
                     south * static_cast<f64>(body.localVel.z * safeDt) +
                     up * static_cast<f64>(body.localVel.y * safeDt);

    const glm::dvec3 newUp = planetUp(body.worldPos);
    const f64 groundElev = queryGroundElevMeters ? queryGroundElevMeters(newUp) : 0.0;
    const f64 minRadius = planetRadius + groundElev;
    const f64 curRadius = glm::length(body.worldPos);
    if (curRadius <= minRadius) {
        body.worldPos = newUp * minRadius;
        if (body.localVel.y < 0.0f) {
            body.localVel.y = 0.0f;
        }
        body.onGround = true;
    } else {
        body.onGround = (curRadius - minRadius < 0.08 && body.localVel.y <= 0.0f);
    }
}

} // namespace voxel
