#include "world/FelledLogSystem.hpp"

#include <glm/geometric.hpp>
#include <glm/gtc/matrix_transform.hpp>

#include <algorithm>
#include <cmath>

namespace voxel {

namespace {

[[nodiscard]] glm::vec3 computeLocalInverseInertia(f32 mass, f32 radius, f32 length) noexcept {
    // Solid cylinder principal moments of inertia around local X, Y (trunk axis), Z:
    // I_y = 0.5 * m * r^2 (rolls easily around trunk axis!)
    // I_x = I_z = (1/12) * m * (3*r^2 + L^2)
    const f32 m = std::max(mass, 0.5f);
    const f32 r2 = radius * radius;
    const f32 l2 = length * length;
    const f32 iRoll = std::max(0.5f * m * r2 * 1.35f, 0.08f);
    const f32 iPitchYaw = std::max((1.0f / 12.0f) * m * (3.0f * r2 + l2), 0.25f);
    return glm::vec3{1.0f / iPitchYaw, 1.0f / iRoll, 1.0f / iPitchYaw};
}

[[nodiscard]] glm::vec3 applyWorldInvInertia(
    const glm::quat& q,
    const glm::vec3& localInvI,
    const glm::vec3& worldVec) noexcept {
    const glm::vec3 localV = glm::conjugate(q) * worldVec;
    const glm::vec3 localOut = localV * localInvI;
    return q * localOut;
}

} // namespace

void FelledLog::syncEndpoints() noexcept {
    const glm::vec3 upAxis = orientation * glm::vec3{0.0f, 1.0f, 0.0f};
    posA = centerPos - upAxis * (length * 0.5f);
    posB = centerPos + upAxis * (length * 0.5f);
}

glm::mat4 FelledLog::worldMatrix() const noexcept {
    return glm::translate(glm::mat4{1.0f}, centerPos) * glm::mat4_cast(orientation);
}

glm::mat4 FelledLog::baseWorldMatrix() const noexcept {
    return glm::translate(glm::mat4{1.0f}, posA) * glm::mat4_cast(orientation);
}

FelledLog makeFelledTrunkFromTree(
    const glm::vec3& basePos,
    f32 trunkHeight,
    f32 trunkRadius,
    const glm::vec2& fallDir,
    i32 woodYield,
    TreeSpecies species,
    i32 splitsRemaining,
    bool hasCanopy,
    f32 initialYawRad) noexcept {
    FelledLog log{};
    const f32 len = std::clamp(trunkHeight, 2.2f, 8.5f);
    const f32 rad = std::clamp(trunkRadius, 0.16f, 0.48f);
    const f32 dirLen = glm::length(fallDir);
    const glm::vec2 dir = (dirLen > 1e-4f) ? (fallDir / dirLen) : glm::vec2{1.0f, 0.0f};

    log.length = len;
    log.radius = rad;
    log.hasCanopy = hasCanopy;
    log.crownRadius = hasCanopy ? std::clamp(len * 0.28f, 0.9f, 1.85f) : rad;
    log.mass = std::clamp(len * rad * 14.0f + (hasCanopy ? 10.0f : 0.0f), 8.0f, 48.0f);

    // Start standing upright at stump with slight lean toward fallDir so gravity immediately accelerates tip-over
    // Rotation about (dir.y, 0, -dir.x) tips local +Y toward +dir (right-hand rule)
    const glm::vec3 tipAxis = glm::normalize(glm::vec3{dir.y, 0.0f, -dir.x});
    const glm::quat leanQ = glm::angleAxis(glm::radians(7.0f), tipAxis);
    const glm::quat yawQ = glm::angleAxis(initialYawRad, glm::vec3{0.0f, 1.0f, 0.0f});
    log.orientation = glm::normalize(leanQ * yawQ);

    const glm::vec3 upAxis = log.orientation * glm::vec3{0.0f, 1.0f, 0.0f};
    const glm::vec3 startBase = basePos + glm::vec3{0.0f, rad + 0.12f, 0.0f};
    log.centerPos = startBase + upAxis * (len * 0.5f);

    // Heavy timber fall: slow deliberate tip-over with zero upward hop
    log.angularVel = tipAxis * 0.95f + upAxis * 0.08f;
    log.linearVel = glm::vec3{dir.x * 0.45f, 0.0f, dir.y * 0.45f};
    log.syncEndpoints();

    log.maxHp = hasCanopy ? 14 : 6;
    log.hp = log.maxHp;
    log.splitsRemaining = std::max(0, splitsRemaining);
    log.woodYield = std::max(2, woodYield);
    log.species = species;
    return log;
}

void applyFelledLogImpulse(
    FelledLog& log,
    const glm::vec3& worldPoint,
    const glm::vec3& impulse) noexcept {
    const f32 invMass = 1.0f / std::max(log.mass, 0.5f);
    const glm::vec3 localInvI = computeLocalInverseInertia(log.mass, log.radius, log.length);
    log.linearVel += impulse * invMass;
    const glm::vec3 r = worldPoint - log.centerPos;
    const glm::vec3 torqueImpulse = glm::cross(r, impulse);
    log.angularVel += applyWorldInvInertia(log.orientation, localInvI, torqueImpulse);
}

void stepFelledLogPhysics(
    FelledLog& log,
    f32 dt,
    const LogTerrainHeightFn& sampleTerrainY,
    const LogWaterFlowFn& sampleWaterFlow) {
    if (dt <= 0.0f) {
        return;
    }
    const f32 totalDt = std::min(dt, 0.05f);
    log.ageSec += totalDt;
    if (log.shakeTimer > 0.0f) {
        log.shakeTimer = std::max(0.0f, log.shakeTimer - totalDt);
    }

    // 4 substeps per frame for rock-solid rigid-body contacts, rolling, and bouncing!
    constexpr int kSubsteps = 4;
    const f32 subDt = totalDt / static_cast<f32>(kSubsteps);
    const f32 invMass = 1.0f / std::max(log.mass, 0.5f);
    const glm::vec3 localInvI = computeLocalInverseInertia(log.mass, log.radius, log.length);
    const f32 halfL = log.length * 0.5f;

    // Contact hull points in local tree space: {localOffset, contactRadius}
    struct LocalProbe {
        glm::vec3 offset;
        f32 probeRadius;
    };
    std::array<LocalProbe, 8> probes{};
    std::size_t probeCount = 0U;
    probes[probeCount++] = {{0.0f, -halfL, 0.0f}, log.radius};
    probes[probeCount++] = {{0.0f, -halfL * 0.35f, 0.0f}, log.radius};
    probes[probeCount++] = {{0.0f,  halfL * 0.35f, 0.0f}, log.radius};
    probes[probeCount++] = {{0.0f,  halfL, 0.0f}, log.radius * 0.85f};
    if (log.hasCanopy) {
        // 4 outer canopy branch contact spheres so the crown bounces, twists, and rolls organically!
        const f32 cr = log.crownRadius;
        const f32 cy = halfL * 0.78f;
        const f32 branchR = std::max(0.32f, log.radius * 1.15f);
        probes[probeCount++] = {{ cr, cy, 0.0f}, branchR};
        probes[probeCount++] = {{-cr, cy, 0.0f}, branchR};
        probes[probeCount++] = {{0.0f, cy,  cr}, branchR};
        probes[probeCount++] = {{0.0f, cy, -cr}, branchR};
    }

    auto sampleTerrainNormal = [&](f32 wx, f32 wz, f32 hCenter) -> glm::vec3 {
        constexpr f32 kEps = 0.45f;
        const f32 hR = sampleTerrainY(wx + kEps, wz).value_or(hCenter);
        const f32 hL = sampleTerrainY(wx - kEps, wz).value_or(hCenter);
        const f32 hU = sampleTerrainY(wx, wz + kEps).value_or(hCenter);
        const f32 hD = sampleTerrainY(wx, wz - kEps).value_or(hCenter);
        return glm::normalize(glm::vec3{-(hR - hL) / (2.0f * kEps), 1.0f, -(hU - hD) / (2.0f * kEps)});
    };

    for (int sub = 0; sub < kSubsteps; ++sub) {
        // 1. Heavy timber gravity
        log.linearVel.y = std::max(log.linearVel.y - 22.5f * subDt, -34.0f);

        // 2. River Buoyancy & Current Torque at trunk ends
        if (sampleWaterFlow) {
            for (const f32 sign : {-0.8f, 0.8f}) {
                const glm::vec3 worldPt = log.centerPos + log.orientation * glm::vec3{0.0f, halfL * sign, 0.0f};
                const LogWaterSample wf = sampleWaterFlow(worldPt.x, worldPt.z);
                if (wf.loaded && wf.waterDepth >= 0.16f && worldPt.y <= wf.surfaceY + log.radius * 0.6f) {
                    const f32 subDepth = std::clamp((wf.surfaceY - worldPt.y) + log.radius * 0.25f, 0.0f, 1.2f);
                    const glm::vec3 r = worldPt - log.centerPos;
                    const glm::vec3 ptVel = log.linearVel + glm::cross(log.angularVel, r);
                    const glm::vec3 waterVel{wf.velocityXZ.x * 0.68f, 0.0f, wf.velocityXZ.y * 0.68f};
                    const glm::vec3 buoyForce{
                        (waterVel.x - ptVel.x) * log.mass * 1.75f,
                        log.mass * (11.5f + subDepth * 15.0f) - ptVel.y * log.mass * 3.4f,
                        (waterVel.z - ptVel.z) * log.mass * 1.75f,
                    };
                    applyFelledLogImpulse(log, worldPt, buoyForce * subDt);
                }
            }
        }

        // 3. Integrate 6-DOF pose (linear + quaternion angular velocity)
        log.centerPos += log.linearVel * subDt;
        const f32 angSpeed = glm::length(log.angularVel);
        if (angSpeed > 1e-5f) {
            const f32 clampedSpeed = std::min(angSpeed, 14.0f);
            if (angSpeed > clampedSpeed) {
                log.angularVel *= (clampedSpeed / angSpeed);
            }
            const glm::quat dq = glm::angleAxis(clampedSpeed * subDt, log.angularVel / clampedSpeed);
            log.orientation = glm::normalize(dq * log.orientation);
        }

        // 4. Multi-point Terrain Contact Impulse Solver (generates real bounce, twist, and slope rolling!)
        if (sampleTerrainY) {
            bool anyContact = false;
            for (std::size_t p = 0U; p < probeCount; ++p) {
                const glm::vec3 worldProbe = log.centerPos + log.orientation * probes[p].offset;
                const auto hOpt = sampleTerrainY(worldProbe.x, worldProbe.z);
                if (!hOpt.has_value()) continue;

                const glm::vec3 n = sampleTerrainNormal(worldProbe.x, worldProbe.z, *hOpt);
                const f32 contactY = *hOpt + probes[p].probeRadius;
                const f32 penetration = contactY - worldProbe.y;
                if (penetration <= 0.0f) continue;

                anyContact = true;
                // Position projection along terrain normal (prevents sinking into hills)
                log.centerPos += n * (penetration * 0.42f);

                // Contact point on the bottom of the probe sphere (gives true rolling lever arm!)
                const glm::vec3 contactPt = worldProbe - n * probes[p].probeRadius;
                const glm::vec3 r = contactPt - log.centerPos;
                const glm::vec3 vPt = log.linearVel + glm::cross(log.angularVel, r);
                const f32 vn = glm::dot(vPt, n);

                if (vn < 0.0f) {
                    const glm::vec3 rCrossN = glm::cross(r, n);
                    const glm::vec3 invI_rCrossN = applyWorldInvInertia(log.orientation, localInvI, rCrossN);
                    const f32 denom = invMass + glm::dot(n, glm::cross(invI_rCrossN, r));
                    // Heavy dead-timber thud (minimal rubbery bounce)
                    const f32 restitution = (vn < -2.6f) ? (p >= 4 ? 0.10f : 0.05f) : 0.0f;
                    const f32 jn = -(1.0f + restitution) * vn / std::max(denom, 1e-4f);

                    const glm::vec3 normalImpulse = n * jn;
                    applyFelledLogImpulse(log, contactPt, normalImpulse);

                    // Coulomb tangent friction at contact point -> makes cylinder naturally ROLL down slopes!
                    const glm::vec3 vAfter = log.linearVel + glm::cross(log.angularVel, r);
                    const glm::vec3 vt = vAfter - n * glm::dot(vAfter, n);
                    const f32 vtLen = glm::length(vt);
                    if (vtLen > 1e-4f) {
                        const glm::vec3 tDir = vt / vtLen;
                        const glm::vec3 rCrossT = glm::cross(r, tDir);
                        const glm::vec3 invI_rCrossT = applyWorldInvInertia(log.orientation, localInvI, rCrossT);
                        const f32 denomT = invMass + glm::dot(tDir, glm::cross(invI_rCrossT, r));
                        const f32 mu = (p >= 4) ? 0.72f : 0.88f;
                        const f32 jt = std::clamp(-vtLen / std::max(denomT, 1e-4f), -jn * mu, jn * mu);
                        applyFelledLogImpulse(log, contactPt, tDir * jt);
                    }
                }
            }

            // Stronger contact damping so heavy logs settle solidly after impact
            const f32 linDamp = std::exp((anyContact ? -1.85f : -0.22f) * subDt);
            const f32 angDamp = std::exp((anyContact ? -2.25f : -0.35f) * subDt);
            log.linearVel *= linDamp;
            log.angularVel *= angDamp;
        }
    }

    // Sleep tiny micro-jitter on flat ground without stopping slope rolling
    if (glm::length(log.linearVel) < 0.03f && glm::length(log.angularVel) < 0.04f) {
        log.linearVel *= 0.85f;
        log.angularVel *= 0.85f;
    }

    log.syncEndpoints();
}

void resolveFelledLogPairCollision(FelledLog& a, FelledLog& b) noexcept {
    // Fast closest-points between segments [a.posA, a.posB] and [b.posA, b.posB]
    const glm::vec3 d1 = a.posB - a.posA;
    const glm::vec3 d2 = b.posB - b.posA;
    const glm::vec3 r = a.posA - b.posA;
    const f32 e1 = glm::dot(d1, d1);
    const f32 e2 = glm::dot(d2, d2);
    const f32 f = glm::dot(d2, r);

    f32 s = 0.0f;
    f32 t = 0.0f;
    if (e1 <= 1e-6f && e2 <= 1e-6f) {
        s = t = 0.0f;
    } else if (e1 <= 1e-6f) {
        t = std::clamp(f / e2, 0.0f, 1.0f);
    } else {
        const f32 c = glm::dot(d1, r);
        if (e2 <= 1e-6f) {
            s = std::clamp(-c / e1, 0.0f, 1.0f);
        } else {
            const f32 bDot = glm::dot(d1, d2);
            const f32 denom = e1 * e2 - bDot * bDot;
            if (denom > 1e-6f) {
                s = std::clamp((bDot * f - c * e2) / denom, 0.0f, 1.0f);
            }
            t = (bDot * s + f) / e2;
            if (t < 0.0f) {
                t = 0.0f;
                s = std::clamp(-c / e1, 0.0f, 1.0f);
            } else if (t > 1.0f) {
                t = 1.0f;
                s = std::clamp((bDot - c) / e1, 0.0f, 1.0f);
            }
        }
    }

    const glm::vec3 pA = a.posA + d1 * s;
    const glm::vec3 pB = b.posA + d2 * t;
    const glm::vec3 diff = pA - pB;
    const f32 dist = glm::length(diff);
    const f32 minDist = a.radius + b.radius;
    if (dist >= minDist || dist <= 1e-5f) {
        return;
    }

    const glm::vec3 n = diff / dist;
    const f32 pen = minDist - dist;
    const f32 invMa = 1.0f / std::max(a.mass, 0.5f);
    const f32 invMb = 1.0f / std::max(b.mass, 0.5f);
    const f32 invSum = invMa + invMb;

    a.centerPos += n * (pen * (invMa / invSum));
    b.centerPos -= n * (pen * (invMb / invSum));

    const glm::vec3 vA = a.linearVel + glm::cross(a.angularVel, pA - a.centerPos);
    const glm::vec3 vB = b.linearVel + glm::cross(b.angularVel, pB - b.centerPos);
    const f32 relVn = glm::dot(vA - vB, n);
    if (relVn < 0.0f) {
        const f32 j = -(1.25f * relVn) / std::max(invSum * 1.4f, 1e-4f);
        applyFelledLogImpulse(a, pA,  n * j);
        applyFelledLogImpulse(b, pB, -n * j);
    }
    a.syncEndpoints();
    b.syncEndpoints();
}

std::optional<FelledLogHit> raycastFelledLog(
    const glm::vec3& rayOrigin,
    const glm::vec3& rayDir,
    f32 maxDistance,
    const FelledLog& log) noexcept {
    const f32 dirLen = glm::length(rayDir);
    if (dirLen <= 1e-5f || maxDistance <= 0.0f) {
        return std::nullopt;
    }
    const glm::vec3 d1 = rayDir / dirLen;
    const glm::vec3 d2 = log.posB - log.posA;
    const glm::vec3 r = rayOrigin - log.posA;

    const f32 a = glm::dot(d1, d1);
    const f32 e = glm::dot(d2, d2);
    const f32 f = glm::dot(d2, r);
    const f32 c = glm::dot(d1, r);

    f32 s = 0.0f;
    f32 t = 0.0f;
    if (e <= 1e-6f) {
        s = std::clamp(-c, 0.0f, maxDistance);
        t = 0.0f;
    } else {
        const f32 b = glm::dot(d1, d2);
        const f32 denom = a * e - b * b;
        if (denom > 1e-6f) {
            s = std::clamp((b * f - c * e) / denom, 0.0f, maxDistance);
        } else {
            s = 0.0f;
        }
        t = (b * s + f) / e;
        if (t < 0.0f) {
            t = 0.0f;
            s = std::clamp(-c / a, 0.0f, maxDistance);
        } else if (t > 1.0f) {
            t = 1.0f;
            s = std::clamp((b - c) / a, 0.0f, maxDistance);
        }
    }

    const glm::vec3 pRay = rayOrigin + d1 * s;
    const glm::vec3 pSeg = log.posA + d2 * t;
    const f32 hitRadius = log.radius + 0.18f;
    if (glm::length(pRay - pSeg) <= hitRadius) {
        return FelledLogHit{s, pSeg};
    }
    return std::nullopt;
}

std::array<FelledLog, 2> splitFelledLog(const FelledLog& parent) noexcept {
    const glm::vec3 axis = parent.orientation * glm::vec3{0.0f, 1.0f, 0.0f};
    const glm::vec3 side = parent.orientation * glm::vec3{1.0f, 0.0f, 0.0f};
    const f32 halfLen = std::clamp(parent.length * 0.50f, 2.80f, 3.20f); // Matches kBuildWallHeight (3.20m) Pillar!
    const i32 childSplits = std::max(0, parent.splitsRemaining - 1);
    const i32 yieldA = std::max(1, parent.woodYield / 2);
    const i32 yieldB = std::max(1, parent.woodYield - yieldA);

    auto makeChild = [&](f32 dirSign, i32 yield) {
        FelledLog c{};
        c.centerPos = parent.centerPos + axis * (dirSign * (parent.length * 0.25f + 0.05f));
        c.orientation = parent.orientation;
        c.linearVel = parent.linearVel + axis * (dirSign * 1.15f) + glm::vec3{0.0f, 1.85f, 0.0f} + side * (dirSign * 0.45f);
        c.angularVel = parent.angularVel + side * (dirSign * 1.4f) + axis * (dirSign * 1.1f);
        c.length = halfLen;
        c.radius = 0.1875f; // Diameter 0.375m — exact match to placed Pillar & Beam (3 build voxels)!
        c.crownRadius = c.radius;
        c.mass = std::max(1.8f, parent.mass * 0.45f);
        c.hasCanopy = false;
        c.maxHp = 6;
        c.hp = 6;
        c.splitsRemaining = childSplits;
        c.woodYield = yield;
        c.species = parent.species;
        c.syncEndpoints();
        return c;
    };

    return {makeChild(-1.0f, yieldA), makeChild(1.0f, yieldB)};
}

} // namespace voxel
