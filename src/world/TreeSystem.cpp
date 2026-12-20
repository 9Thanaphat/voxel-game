#include "world/TreeSystem.hpp"

#include <glm/common.hpp>
#include <glm/geometric.hpp>

#include <algorithm>
#include <cmath>

namespace voxel {

namespace {

constexpr f32 kTwoPi = 6.28318530717958647692f;
constexpr f32 kGoldenAngle = 2.39996322972865332f; // ~137.508 deg natural phyllotaxis

[[nodiscard]] u64 splitMix64(u64 x) noexcept {
    x += 0x9E3779B97F4A7C15ULL;
    x = (x ^ (x >> 30U)) * 0xBF58476D1CE4E5B9ULL;
    x = (x ^ (x >> 27U)) * 0x94D049BB133111EBULL;
    return x ^ (x >> 31U);
}

[[nodiscard]] f32 hashToUnitFloat(u64 h) noexcept {
    return static_cast<f32>(h & 0xFFFFFFU) / static_cast<f32>(0x1000000U);
}

[[nodiscard]] f32 nextFloat(u64& rng) noexcept {
    rng = splitMix64(rng);
    return hashToUnitFloat(rng);
}

[[nodiscard]] f32 nextRange(u64& rng, f32 lo, f32 hi) noexcept {
    return lo + (hi - lo) * nextFloat(rng);
}

[[nodiscard]] f32 smoothstep01(f32 edge0, f32 edge1, f32 x) noexcept {
    if (edge1 <= edge0) {
        return (x >= edge1) ? 1.0f : 0.0f;
    }
    const f32 t = std::clamp((x - edge0) / (edge1 - edge0), 0.0f, 1.0f);
    return t * t * (3.0f - 2.0f * t);
}

[[nodiscard]] glm::vec3 radialDir(f32 yawRad, f32 pitchRad) noexcept {
    const f32 cp = std::cos(pitchRad);
    return glm::vec3{std::cos(yawRad) * cp, std::sin(pitchRad), std::sin(yawRad) * cp};
}

struct SkeletonBuilder {
    TreeSkeleton skeleton{};
    f32 scale = 1.0f;

    [[nodiscard]] glm::vec3 scaled(const glm::vec3& v) const noexcept {
        return v * scale;
    }

    /// Appends a tapered wood segment and returns its live growth-interpolated end point.
    [[nodiscard]] glm::vec3 addSegment(
        const glm::vec3& start,
        const glm::vec3& fullEnd,
        f32 radiusStart,
        f32 radiusEnd,
        u8 depth,
        u8 phase,
        f32 unlockGrowth,
        f32 matureGrowth,
        f32 growth) noexcept {
        const f32 progress = smoothstep01(unlockGrowth, matureGrowth, growth);
        if (progress <= 0.0001f) {
            return start;
        }

        const glm::vec3 end = start + (fullEnd - start) * progress;
        const f32 girthScale = 0.32f + 0.68f * progress;
        skeleton.branches.push_back(TreeBranchSegment{
            start,
            end,
            radiusStart * girthScale * scale,
            radiusEnd * (0.25f + 0.75f * progress) * scale,
            depth,
            phase,
        });
        return end;
    }

    void addFoliage(
        const glm::vec3& center,
        f32 radius,
        f32 rotationRad,
        f32 shade,
        u8 variant,
        u8 phase,
        f32 unlockGrowth,
        f32 matureGrowth,
        f32 growth) noexcept {
        const f32 progress = smoothstep01(unlockGrowth, matureGrowth, growth);
        if (progress <= 0.0001f) {
            return;
        }
        const f32 sizeProgress = 0.35f + 0.65f * progress;
        skeleton.foliage.push_back(TreeFoliageCluster{
            center,
            glm::vec3{0.0f},
            radius * sizeProgress * scale,
            rotationRad,
            shade,
            variant,
            phase,
        });
    }

    void finalize(f32 trunkBaseRadius, const glm::vec3& trunkTop, const glm::vec3& crownCenter) noexcept {
        skeleton.trunkColliderRadius = std::max(0.12f, trunkBaseRadius);
        skeleton.trunkColliderHeight = std::max(0.40f, trunkTop.y);

        glm::vec3 minPt{0.0f};
        glm::vec3 maxPt{0.0f};
        bool first = true;
        auto include = [&](const glm::vec3& p, f32 pad) noexcept {
            const glm::vec3 lo = p - glm::vec3{pad};
            const glm::vec3 hi = p + glm::vec3{pad};
            if (first) {
                minPt = lo;
                maxPt = hi;
                first = false;
            } else {
                minPt = glm::min(minPt, lo);
                maxPt = glm::max(maxPt, hi);
            }
        };

        for (const TreeBranchSegment& b : skeleton.branches) {
            include(b.start, b.radiusStart);
            include(b.end, b.radiusEnd);
        }
        for (TreeFoliageCluster& f : skeleton.foliage) {
            f.crownCenter = crownCenter;
            include(f.center, f.radius * 1.15f);
        }
        if (first) {
            include(glm::vec3{0.0f}, 0.5f * scale);
        }
        minPt.y = std::min(minPt.y, -0.10f * scale);
        skeleton.localBoundsMin = minPt;
        skeleton.localBoundsMax = maxPt;
    }

    [[nodiscard]] glm::vec3 crownAverage() const noexcept {
        if (skeleton.foliage.empty()) {
            return glm::vec3{0.0f, 2.5f * scale, 0.0f};
        }
        glm::vec3 sum{0.0f};
        for (const TreeFoliageCluster& f : skeleton.foliage) {
            sum += f.center;
        }
        return sum / static_cast<f32>(skeleton.foliage.size());
    }
};

/// Natural broadleaf Oak: flared root collar, gentle S-curved trunk, asymmetric Golden-Angle
/// 2-stage arching boughs, and overlapping billowing canopy sub-domes (no symmetric spokes).
[[nodiscard]] TreeSkeleton buildOakSkeleton(u32 treeSeed, f32 growth, f32 overallScale) {
    SkeletonBuilder b{};
    b.scale = overallScale;

    u64 rng = splitMix64(static_cast<u64>(treeSeed));
    const f32 leanYaw = nextRange(rng, 0.0f, kTwoPi);
    const f32 leanMag = nextRange(rng, 0.14f, 0.36f);
    const f32 trunkHeight = nextRange(rng, 3.15f, 3.85f);

    const glm::vec3 leanDir = radialDir(leanYaw, 0.0f);
    const glm::vec3 perpDir{-leanDir.z, 0.0f, leanDir.x};
    const f32 swaySign = (nextFloat(rng) < 0.5f) ? -1.0f : 1.0f;

    // 1. Grounded root flare + graceful subtle S-curve trunk
    const glm::vec3 p0{0.0f, -0.06f * overallScale, 0.0f};
    const glm::vec3 pRoot = b.scaled(leanDir * (leanMag * 0.18f) + glm::vec3{0.0f, 0.58f, 0.0f});
    const glm::vec3 pMid = b.scaled(
        leanDir * (leanMag * 0.72f) +
        perpDir * (swaySign * leanMag * 0.28f) +
        glm::vec3{0.0f, trunkHeight * 0.54f, 0.0f});
    const glm::vec3 pCrownFork = b.scaled(
        leanDir * (leanMag * 0.95f) -
        perpDir * (swaySign * leanMag * 0.14f) +
        glm::vec3{0.0f, trunkHeight, 0.0f});

    const glm::vec3 tRoot = b.addSegment(p0, pRoot, 0.38f, 0.27f, 0, 0, 0.0f, 0.22f, growth);
    const glm::vec3 tMid = b.addSegment(tRoot, pMid, 0.27f, 0.22f, 0, 1, 0.06f, 0.34f, growth);
    const glm::vec3 tTop = b.addSegment(tMid, pCrownFork, 0.22f, 0.16f, 0, 2, 0.14f, 0.46f, growth);

    const f32 mainTrunkRadius = b.skeleton.branches.empty()
        ? (0.26f * overallScale)
        : (b.skeleton.branches.front().radiusEnd);

    // Helper along live grown trunk
    auto liveTrunkAt = [&](f32 u) noexcept -> glm::vec3 {
        if (u <= 0.22f) {
            return glm::mix(p0, tRoot, u / 0.22f);
        }
        if (u <= 0.58f) {
            return glm::mix(tRoot, tMid, (u - 0.22f) / 0.36f);
        }
        return glm::mix(tMid, tTop, std::clamp((u - 0.58f) / 0.42f, 0.0f, 1.0f));
    };

    // 2. Asymmetric primary boughs using Golden-Angle phyllotaxis (3 or 4 main limbs)
    const i32 limbCount = (nextFloat(rng) < 0.42f) ? 3 : 4;
    const f32 baseAzimuth = nextRange(rng, 0.0f, kTwoPi);

    for (i32 i = 0; i < limbCount; ++i) {
        const f32 fi = static_cast<f32>(i);
        const f32 azimuth = baseAzimuth + fi * kGoldenAngle + nextRange(rng, -0.26f, 0.26f);
        const f32 forkU = 0.68f + 0.30f * (fi / static_cast<f32>(std::max(limbCount - 1, 1)));
        const glm::vec3 forkOrigin = liveTrunkAt(forkU);

        // Two-segment arching bough: rises steeply from fork, then arches outward
        const f32 innerPitch = nextRange(rng, 0.52f, 0.84f);
        const f32 innerLen = nextRange(rng, 0.92f, 1.32f);
        const f32 outerPitch = std::max(0.14f, innerPitch - nextRange(rng, 0.24f, 0.42f));
        const f32 outerAzimuth = azimuth + nextRange(rng, -0.28f, 0.28f);
        const f32 outerLen = nextRange(rng, 0.82f, 1.22f);
        const u8 phase = static_cast<u8>((i * 3 + static_cast<i32>(rng & 7U)) & 15);

        const f32 unlock1 = 0.20f + 0.03f * fi;
        const f32 mature1 = 0.58f + 0.04f * fi;
        const glm::vec3 elbowFull = forkOrigin + b.scaled(radialDir(azimuth, innerPitch) * innerLen);
        const glm::vec3 elbow = b.addSegment(
            forkOrigin, elbowFull, 0.145f, 0.095f, 1, phase, unlock1, mature1, growth);

        const f32 unlock2 = 0.40f + 0.03f * fi;
        const f32 mature2 = 0.82f + 0.04f * fi;
        const glm::vec3 tipFull = elbow + b.scaled(radialDir(outerAzimuth, outerPitch) * outerLen);
        const glm::vec3 boughTip = b.addSegment(
            elbow, tipFull, 0.095f, 0.045f, 1, phase, unlock2, mature2, growth);

        // Cohesive billowing lobe mass over this bough (core volume + overlapping side puffs)
        const glm::vec3 lobeCenter = glm::mix(elbow, boughTip, 0.72f) + b.scaled(glm::vec3{0.0f, 0.22f, 0.0f});
        const f32 coreRadius = nextRange(rng, 1.05f, 1.30f);
        b.addFoliage(
            lobeCenter,
            coreRadius,
            nextRange(rng, 0.0f, kTwoPi),
            nextRange(rng, 0.86f, 0.96f),
            static_cast<u8>(i & 3),
            phase,
            0.22f + 0.03f * fi,
            0.76f + 0.03f * fi,
            growth);

        b.addFoliage(
            boughTip + b.scaled(glm::vec3{0.0f, 0.06f, 0.0f}),
            coreRadius * nextRange(rng, 0.78f, 0.92f),
            nextRange(rng, 0.0f, kTwoPi),
            nextRange(rng, 0.80f, 0.92f),
            static_cast<u8>((i + 1) & 3),
            phase,
            0.34f + 0.03f * fi,
            0.88f,
            growth);

        // Forking secondary twigs off the elbow (> 0.50 unlock so mature > young branch count)
        for (i32 tw = 0; tw < 2; ++tw) {
            const f32 side = (tw == 0) ? -1.0f : 1.0f;
            const f32 twigYaw = outerAzimuth + side * nextRange(rng, 0.58f, 0.95f);
            const f32 twigPitch = nextRange(rng, 0.22f, 0.65f);
            const f32 twigLen = nextRange(rng, 0.62f, 0.96f);
            const glm::vec3 twigStart = glm::mix(elbow, boughTip, (tw == 0) ? 0.35f : 0.68f);
            const glm::vec3 twigFull = twigStart + b.scaled(radialDir(twigYaw, twigPitch) * twigLen);
            const u8 twigPhase = static_cast<u8>((phase + tw * 5 + 2) & 15);

            const glm::vec3 twigTip = b.addSegment(
                twigStart,
                twigFull,
                0.065f,
                0.028f,
                2,
                twigPhase,
                0.54f + 0.02f * fi + 0.03f * static_cast<f32>(tw),
                0.95f,
                growth);

            // Under-shaded lower skirt or sunlit upper puff depending on pitch
            const f32 puffShade = (twigPitch > 0.45f)
                ? nextRange(rng, 0.94f, 1.05f)
                : nextRange(rng, 0.72f, 0.85f);
            b.addFoliage(
                twigTip + b.scaled(glm::vec3{0.0f, 0.10f, 0.0f}),
                nextRange(rng, 0.82f, 1.05f),
                nextRange(rng, 0.0f, kTwoPi),
                puffShade,
                static_cast<u8>((i + tw + 2) & 3),
                twigPhase,
                0.56f + 0.02f * fi,
                0.98f,
                growth);
        }
    }

    // 3. Central upper leader & crown dome so the top silhouette is full and organic
    const f32 leaderYaw = baseAzimuth + kGoldenAngle * 3.5f;
    const glm::vec3 leaderFull = tTop + b.scaled(radialDir(leaderYaw, 1.08f) * nextRange(rng, 1.15f, 1.55f));
    const glm::vec3 leaderTip = b.addSegment(
        tTop, leaderFull, 0.125f, 0.045f, 1, 5, 0.26f, 0.70f, growth);

    b.addFoliage(
        glm::mix(tTop, leaderTip, 0.85f) + b.scaled(glm::vec3{0.0f, 0.24f, 0.0f}),
        nextRange(rng, 1.15f, 1.38f),
        nextRange(rng, 0.0f, kTwoPi),
        1.03f,
        1,
        5,
        0.20f,
        0.78f,
        growth);

    for (i32 k = 0; k < 2; ++k) {
        const f32 crownAz = leaderYaw + static_cast<f32>(k) * 2.45f + 0.8f;
        const glm::vec3 offset = b.scaled(radialDir(crownAz, 0.42f) * nextRange(rng, 0.55f, 0.85f));
        b.addFoliage(
            leaderTip + offset,
            nextRange(rng, 0.92f, 1.14f),
            nextRange(rng, 0.0f, kTwoPi),
            nextRange(rng, 0.95f, 1.05f),
            static_cast<u8>((k + 2) & 3),
            static_cast<u8>((k * 4 + 3) & 15),
            0.44f + 0.08f * static_cast<f32>(k),
            0.94f,
            growth);
    }

    const glm::vec3 crown = b.crownAverage();
    b.finalize(mainTrunkRadius, tTop, crown);
    return std::move(b.skeleton);
}

/// Tall Pacific-Northwest Spruce / Pine (Among Trees style):
/// Clean bare lower trunk for forest sightlines, staggered Golden-Angle whorls of gently
/// drooping boughs, ragged asymmetric conical tiers, and a sharp spire crown.
[[nodiscard]] TreeSkeleton buildPineSkeleton(u32 treeSeed, f32 growth, f32 overallScale) {
    SkeletonBuilder b{};
    b.scale = overallScale;

    u64 rng = splitMix64(static_cast<u64>(treeSeed) ^ 0x9E3779B97F4A7C15ULL);
    const f32 leanYaw = nextRange(rng, 0.0f, kTwoPi);
    const f32 leanMag = nextRange(rng, 0.06f, 0.22f);
    const f32 totalHeight = nextRange(rng, 7.60f, 9.40f);

    const glm::vec3 leanDir = radialDir(leanYaw, 0.0f);
    const glm::vec3 p0{0.0f, -0.06f * overallScale, 0.0f};
    const glm::vec3 p1 = b.scaled(leanDir * (leanMag * 0.15f) + glm::vec3{0.0f, totalHeight * 0.22f, 0.0f});
    const glm::vec3 p2 = b.scaled(leanDir * (leanMag * 0.42f) + glm::vec3{0.0f, totalHeight * 0.50f, 0.0f});
    const glm::vec3 p3 = b.scaled(leanDir * (leanMag * 0.74f) + glm::vec3{0.0f, totalHeight * 0.78f, 0.0f});
    const glm::vec3 p4 = b.scaled(leanDir * leanMag + glm::vec3{0.0f, totalHeight, 0.0f});

    const glm::vec3 t1 = b.addSegment(p0, p1, 0.30f, 0.23f, 0, 0, 0.0f, 0.20f, growth);
    const glm::vec3 t2 = b.addSegment(t1, p2, 0.23f, 0.17f, 0, 1, 0.07f, 0.32f, growth);
    const glm::vec3 t3 = b.addSegment(t2, p3, 0.17f, 0.10f, 0, 2, 0.15f, 0.44f, growth);
    const glm::vec3 t4 = b.addSegment(t3, p4, 0.10f, 0.035f, 0, 3, 0.24f, 0.56f, growth);

    const f32 mainTrunkRadius = b.skeleton.branches.empty()
        ? (0.24f * overallScale)
        : b.skeleton.branches.front().radiusEnd;

    auto liveTrunkAt = [&](f32 u) noexcept -> glm::vec3 {
        if (u <= 0.22f) return glm::mix(p0, t1, u / 0.22f);
        if (u <= 0.50f) return glm::mix(t1, t2, (u - 0.22f) / 0.28f);
        if (u <= 0.78f) return glm::mix(t2, t3, (u - 0.50f) / 0.28f);
        return glm::mix(t3, t4, std::clamp((u - 0.78f) / 0.22f, 0.0f, 1.0f));
    };

    // 7 staggered conical tiers of drooping spruce boughs from 28% height up to 93%
    constexpr i32 kTiers = 7;
    const f32 baseYaw = nextRange(rng, 0.0f, kTwoPi);

    for (i32 tier = 0; tier < kTiers; ++tier) {
        const f32 tf = static_cast<f32>(tier) / static_cast<f32>(kTiers - 1); // 0 (bottom) .. 1 (top)
        const f32 trunkU = 0.28f + tf * 0.65f + nextRange(rng, -0.018f, 0.018f);
        const glm::vec3 anchor = liveTrunkAt(trunkU);

        // Conical envelope with natural irregularity so it never looks like a geometric cone
        const f32 coneEnvelope = std::pow(1.0f - tf * 0.80f, 1.08f);
        const i32 boughsInTier = (tier < 3) ? 4 : 3;
        const f32 tierYawOffset = baseYaw + static_cast<f32>(tier) * kGoldenAngle;

        const f32 unlock = 0.20f + tf * 0.36f;
        const f32 mature = std::min(1.0f, 0.58f + tf * 0.40f);

        for (i32 j = 0; j < boughsInTier; ++j) {
            const f32 yaw = tierYawOffset +
                            (kTwoPi * static_cast<f32>(j)) / static_cast<f32>(boughsInTier) +
                            nextRange(rng, -0.28f, 0.28f);
            // Real spruce/pine branches sweep outward and DROOP slightly downward!
            const f32 droopPitch = -0.26f + tf * 0.22f + nextRange(rng, -0.07f, 0.07f);
            const f32 boughLen = (1.82f * coneEnvelope + 0.18f) * nextRange(rng, 0.80f, 1.18f);
            const u8 phase = static_cast<u8>((tier * 3 + j * 5) & 15);

            const glm::vec3 fullEnd = anchor + b.scaled(radialDir(yaw, droopPitch) * boughLen);
            const glm::vec3 tip = b.addSegment(
                anchor,
                fullEnd,
                0.095f * coneEnvelope + 0.025f,
                0.028f,
                (tier >= 4) ? 2U : 1U,
                phase,
                unlock,
                mature,
                growth);

            const f32 tierShade = 0.68f + 0.34f * tf;
            const f32 clusterRadius = (0.96f * coneEnvelope + 0.28f) * nextRange(rng, 0.88f, 1.12f);

            // Inner bough skirt hugging close to the trunk so the core is lush and never hollow
            if (tier < kTiers - 1) {
                const glm::vec3 innerPos = glm::mix(anchor, tip, 0.44f) - b.scaled(glm::vec3{0.0f, 0.06f, 0.0f});
                b.addFoliage(
                    innerPos,
                    clusterRadius * 0.88f,
                    yaw + nextRange(rng, -0.35f, 0.35f),
                    tierShade * 0.88f,
                    static_cast<u8>((tier + j) & 3),
                    phase,
                    unlock + 0.02f,
                    mature,
                    growth);
            }

            // Outer drooping frond cluster
            b.addFoliage(
                glm::mix(anchor, tip, 0.88f) - b.scaled(glm::vec3{0.0f, 0.10f, 0.0f}),
                clusterRadius,
                yaw + nextRange(rng, -0.25f, 0.25f),
                tierShade,
                static_cast<u8>((tier + j + 1) & 3),
                phase,
                unlock + 0.04f,
                std::min(1.0f, mature + 0.05f),
                growth);
        }
    }

    // Slender pointed spire apex at the top of the conifer
    b.addFoliage(
        t4 - b.scaled(glm::vec3{0.0f, 0.18f, 0.0f}),
        0.54f,
        nextRange(rng, 0.0f, kTwoPi),
        1.04f,
        1,
        3,
        0.34f,
        0.95f,
        growth);
    b.addFoliage(
        t4 + b.scaled(glm::vec3{0.0f, 0.24f, 0.0f}),
        0.36f,
        nextRange(rng, 0.0f, kTwoPi),
        1.08f,
        2,
        7,
        0.46f,
        1.00f,
        growth);

    const glm::vec3 crown = t4 * 0.45f + b.crownAverage() * 0.55f;
    b.finalize(mainTrunkRadius, t3, crown);
    return std::move(b.skeleton);
}

} // namespace

TreeGrowthStage treeGrowthStage(f32 growth) noexcept {
    const f32 g = clampTreeGrowth(growth);
    if (g < 0.34f) return TreeGrowthStage::Sapling;
    if (g < 0.72f) return TreeGrowthStage::Young;
    if (g < 0.94f) return TreeGrowthStage::Mature;
    return TreeGrowthStage::Elder;
}

TreeSkeleton buildDynamicTreeSkeleton(
    TreeSpecies species,
    u32 treeSeed,
    f32 growth,
    f32 overallScale) {
    const f32 g = clampTreeGrowth(growth);
    const f32 scale = std::max(0.2f, overallScale);
    if (species == TreeSpecies::Pine) {
        return buildPineSkeleton(treeSeed, g, scale);
    }
    return buildOakSkeleton(treeSeed, g, scale);
}

i32 treeMaxHpForGrowth(TreeSpecies species, f32 growth) noexcept {
    const f32 g = clampTreeGrowth(growth);
    const f32 base = (species == TreeSpecies::Pine) ? 5.0f : 4.0f;
    return std::max(1, static_cast<i32>(std::lround(1.0f + base * g)));
}

i32 treeWoodYieldForGrowth(TreeSpecies species, f32 growth, f32 overallScale) noexcept {
    const f32 g = clampTreeGrowth(growth);
    const f32 base = (species == TreeSpecies::Pine) ? 4.5f : 3.8f;
    const f32 amount = base * g * std::max(0.5f, overallScale);
    return std::max(1, static_cast<i32>(std::floor(amount)));
}

std::vector<TreePlacement> generateColumnTrees(
    i32 worldSeed,
    const ColumnMeta& column,
    i32 waterLevel,
    i32 snowLevel) {
    std::vector<TreePlacement> out;

    const i32 baseX = column.coord.x * kChunkSize;
    const i32 baseZ = column.coord.z * kChunkSize;

    // 4x4 cell grid inside each 16x16 column -> guarantees minimum spacing between trees
    constexpr i32 kCellSize = 4;
    constexpr i32 kCellsPerSide = kChunkSize / kCellSize;

    for (i32 cz = 0; cz < kCellsPerSide; ++cz) {
        for (i32 cx = 0; cx < kCellsPerSide; ++cx) {
            const u64 seedMix =
                static_cast<u64>(static_cast<u32>(worldSeed)) * 0x9E3779B97F4A7C15ULL;
            const u64 cellKey = makeTreeKey(baseX + cx * kCellSize, baseZ + cz * kCellSize);
            u64 rng = splitMix64(seedMix ^ cellKey);

            // Pick a jittered position inside the 4x4 cell (inset slightly from edge)
            const i32 lx = cx * kCellSize + static_cast<i32>(rng % 3U);
            rng = splitMix64(rng);
            const i32 lz = cz * kCellSize + static_cast<i32>(rng % 3U);
            rng = splitMix64(rng);

            const std::size_t idx = ColumnMeta::index(lx, lz);
            const i32 surfaceY = static_cast<i32>(column.surfaceHeight[idx]);
            const f32 slopeVal = column.slope[idx];
            const BiomeId biome = column.biome[idx];

            // Skip water, beaches, cliffs, and high alpine snow peaks
            if (surfaceY <= waterLevel + 1 || surfaceY >= snowLevel - 4) {
                continue;
            }
            if (slopeVal >= 1.35f) {
                continue;
            }

            f32 spawnChance = 0.0f;
            TreeSpecies species = TreeSpecies::Oak;
            if (biome == BiomeId::Forest) {
                spawnChance = 0.36f;
                species = TreeSpecies::Oak;
            } else if (biome == BiomeId::Taiga) {
                spawnChance = 0.36f;
                species = TreeSpecies::Pine;
            } else if (biome == BiomeId::Plains) {
                spawnChance = 0.08f;
                species = TreeSpecies::Oak;
            } else {
                continue;
            }

            if (hashToUnitFloat(rng) >= spawnChance) {
                continue;
            }
            rng = splitMix64(rng);
            const f32 scale = 0.85f + hashToUnitFloat(rng) * 0.48f; // [0.85 .. 1.33]
            rng = splitMix64(rng);
            const f32 yawRad = hashToUnitFloat(rng) * kTwoPi;
            rng = splitMix64(rng);

            // Natural forest age distribution: mostly lush mature/elder canopy with young saplings woven in
            const f32 ageRoll = hashToUnitFloat(rng);
            rng = splitMix64(rng);
            f32 initialGrowth = 1.0f;
            if (ageRoll < 0.06f) {
                initialGrowth = 0.28f + hashToUnitFloat(rng) * 0.14f;
            } else if (ageRoll < 0.22f) {
                initialGrowth = 0.52f + hashToUnitFloat(rng) * 0.22f;
            } else if (ageRoll < 0.55f) {
                initialGrowth = 0.78f + hashToUnitFloat(rng) * 0.14f;
            } else {
                initialGrowth = 0.92f + hashToUnitFloat(rng) * 0.08f;
            }
            rng = splitMix64(rng);
            const u32 treeSeed = static_cast<u32>(rng & 0xFFFFFFFFULL);
            rng = splitMix64(rng);

            const i32 wx = baseX + lx;
            const i32 wz = baseZ + lz;
            const i32 maxHp = treeMaxHpForGrowth(species, initialGrowth);
            const i32 woodYield = treeWoodYieldForGrowth(species, initialGrowth, scale);

            TreePlacement tree{};
            tree.key = makeTreeKey(wx, wz);
            tree.treeSeed = treeSeed;
            tree.species = species;
            const u8 subStep = static_cast<u8>(column.halfStep[idx] & 3U);
            const f32 surfaceOffset = 0.25f * static_cast<f32>(subStep + 1U);
            tree.basePos = glm::vec3{
                static_cast<f32>(wx) + 0.5f,
                static_cast<f32>(surfaceY) + surfaceOffset - 0.08f,
                static_cast<f32>(wz) + 0.5f,
            };
            tree.scale = scale;
            tree.yawRad = yawRad;
            tree.initialGrowth = clampTreeGrowth(initialGrowth);
            tree.maxHp = maxHp;
            tree.woodYield = woodYield;
            out.push_back(tree);
        }
    }

    return out;
}

std::optional<TreeHit> raycastTreeTrunk(
    const glm::vec3& rayOrigin,
    const glm::vec3& rayDir,
    f32 maxDistance,
    const glm::vec3& basePos,
    f32 trunkRadius,
    f32 trunkHeight) noexcept {
    if (trunkRadius <= 0.0f || trunkHeight <= 0.0f || maxDistance <= 0.0f) {
        return std::nullopt;
    }

    const f32 ox = rayOrigin.x - basePos.x;
    const f32 oz = rayOrigin.z - basePos.z;
    const f32 dx = rayDir.x;
    const f32 dz = rayDir.z;

    const f32 a = dx * dx + dz * dz;
    const f32 rSq = trunkRadius * trunkRadius;

    f32 bestT = maxDistance + 1.0f;
    bool hit = false;

    if (a > 1e-8f) {
        const f32 b = 2.0f * (ox * dx + oz * dz);
        const f32 c = ox * ox + oz * oz - rSq;
        const f32 disc = b * b - 4.0f * a * c;
        if (disc >= 0.0f) {
            const f32 sqrtDisc = std::sqrt(disc);
            const f32 inv2a = 0.5f / a;
            const f32 t0 = (-b - sqrtDisc) * inv2a;
            const f32 t1 = (-b + sqrtDisc) * inv2a;

            auto tryT = [&](f32 t) noexcept {
                if (t >= 0.0f && t <= maxDistance && t < bestT) {
                    const f32 y = rayOrigin.y + rayDir.y * t;
                    if (y >= basePos.y && y <= basePos.y + trunkHeight) {
                        bestT = t;
                        hit = true;
                    }
                }
            };
            tryT(t0);
            tryT(t1);
        }
    } else if (ox * ox + oz * oz <= rSq && std::abs(rayDir.y) > 1e-6f) {
        const f32 tBot = (basePos.y - rayOrigin.y) / rayDir.y;
        const f32 tTop = (basePos.y + trunkHeight - rayOrigin.y) / rayDir.y;
        const f32 tNear = std::min(tBot, tTop);
        if (tNear >= 0.0f && tNear <= maxDistance) {
            bestT = tNear;
            hit = true;
        }
    }

    if (!hit) {
        return std::nullopt;
    }

    return TreeHit{bestT, rayOrigin + rayDir * bestT};
}

} // namespace voxel
