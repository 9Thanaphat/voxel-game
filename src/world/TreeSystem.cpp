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

const char* treeSpeciesName(TreeSpecies species) noexcept {
    switch (species) {
        case TreeSpecies::Oak:      return "Oak";
        case TreeSpecies::Pine:     return "Pine";
        case TreeSpecies::Birch:    return "Birch";
        case TreeSpecies::Maple:    return "Maple";
        case TreeSpecies::Sakura:   return "Sakura";
        case TreeSpecies::Acacia:   return "Acacia";
        case TreeSpecies::Willow:   return "Willow";
        case TreeSpecies::Redwood:  return "Redwood";
        case TreeSpecies::Cypress:  return "Cypress";
        case TreeSpecies::Deadwood: return "Deadwood";
    }
    return "Oak";
}

TreePalette treePaletteFor(TreeSpecies species, u32 treeSeed) noexcept {
    const f32 v = hashToUnitFloat(splitMix64(static_cast<u64>(treeSeed) ^ 0xA5A5A5A5ULL));
    TreePalette p{};
    switch (species) {
        case TreeSpecies::Oak:
            p.barkColor = {0.38f, 0.27f, 0.17f};
            p.foliageLayer = 0.0f;
            if (v < 0.14f) {
                p.foliageTint = {0.76f, 0.64f, 0.28f}; // Soft Autumn Golden Oak
            } else {
                p.foliageTint = {0.92f, 0.96f, 0.84f}; // Classic biome-matched Oak
            }
            break;
        case TreeSpecies::Pine:
            p.barkColor = {0.31f, 0.22f, 0.15f};
            p.foliageLayer = 1.0f;
            p.foliageTint = {0.76f, 0.88f, 0.82f};
            break;
        case TreeSpecies::Birch:
            p.barkColor = {0.80f, 0.78f, 0.73f}; // Pale Birch bark (dark lenticel bands in tree.frag)
            p.foliageLayer = 0.0f;
            p.foliageTint = (v < 0.48f)
                ? glm::vec3{0.82f, 0.70f, 0.28f}  // Soft Golden Autumn Birch
                : glm::vec3{0.50f, 0.72f, 0.34f}; // Soft Spring Birch
            break;
        case TreeSpecies::Maple:
            p.barkColor = {0.34f, 0.25f, 0.19f};
            p.foliageLayer = 0.0f;
            if (v < 0.42f) {
                p.foliageTint = {0.74f, 0.30f, 0.20f}; // Natural Russet Crimson Maple
            } else if (v < 0.78f) {
                p.foliageTint = {0.82f, 0.48f, 0.22f}; // Warm Burnt Orange Maple
            } else {
                p.foliageTint = {0.82f, 0.64f, 0.26f}; // Muted Amber Gold Maple
            }
            break;
        case TreeSpecies::Sakura:
            p.barkColor = {0.30f, 0.22f, 0.21f};
            p.foliageLayer = 0.0f;
            p.foliageTint = (v < 0.55f)
                ? glm::vec3{0.88f, 0.66f, 0.72f}  // Soft Pastel Sakura Blossom
                : glm::vec3{0.84f, 0.56f, 0.66f}; // Muted Rose Sakura
            break;
        case TreeSpecies::Acacia:
            p.barkColor = {0.42f, 0.36f, 0.29f};
            p.foliageLayer = 0.0f;
            p.foliageTint = (v < 0.32f)
                ? glm::vec3{0.62f, 0.58f, 0.30f}  // Dry Savannah Sage-Gold
                : glm::vec3{0.50f, 0.56f, 0.30f}; // Warm Olive Acacia
            break;
        case TreeSpecies::Willow:
            p.barkColor = {0.35f, 0.31f, 0.24f};
            p.foliageLayer = 0.0f;
            p.foliageTint = {0.36f, 0.60f, 0.42f}; // Muted Jade Weeping Willow
            break;
        case TreeSpecies::Redwood:
            p.barkColor = {0.42f, 0.22f, 0.15f}; // Warm Cinnamon Redwood Bark
            p.foliageLayer = 1.0f;
            p.foliageTint = {0.18f, 0.38f, 0.24f}; // Deep Forest Evergreen
            break;
        case TreeSpecies::Cypress:
            p.barkColor = {0.33f, 0.27f, 0.21f};
            p.foliageLayer = 1.0f;
            p.foliageTint = {0.17f, 0.33f, 0.23f}; // Dark Natural Cypress
            break;
        case TreeSpecies::Deadwood:
            p.barkColor = {0.44f, 0.40f, 0.36f}; // Sun-bleached Weathered Grey
            p.foliageLayer = 0.0f;
            p.foliageTint = {0.58f, 0.54f, 0.48f};
            break;
    }
    return p;
}

namespace {

enum class CrownShape : u8 {
    Sphere = 0,
    TallOval = 1,
    BroadRound = 2,
    AsymmetricCloud = 3,
    FlatUmbrella = 4,
    WeepingDome = 5,
};

struct ColonizationParams {
    CrownShape shape = CrownShape::Sphere;
    i32 attractorCount = 68;
    f32 crownHeight = 3.8f;      // Vertical center of crown relative to ground (at growth=1, scale=1)
    f32 crownRadiusXZ = 2.4f;
    f32 crownRadiusY = 1.8f;
    f32 leanX = 0.0f;
    f32 trunkStartY = 2.3f;      // Height before branching begins
    f32 stepLen = 0.52f;
    f32 influenceDist = 2.8f;
    f32 killDist = 0.72f;
    f32 gnarl = 0.22f;           // Organic directional wobble per growth step
    f32 tropismY = 0.14f;        // + upward sunlight pull, - gravity droop
    f32 tipRadius = 0.055f;
    f32 pipeExponent = 2.2f;     // Da Vinci's Rule exponent
    f32 leafRadiusMin = 0.85f;
    f32 leafRadiusMax = 1.32f;
    bool leavesEnabled = true;
    bool weepingCurtain = false;
};

struct ColonizationNode {
    glm::vec3 pos{0.0f};
    i32 parent = -1;
    i32 childCount = 0;
    f32 radius = 0.05f;
    u8 depth = 0;
    glm::vec3 growDir{0.0f};
    i32 pullCount = 0;
};

/// Space Colonization Algorithm (Runions et al., 2007) + Da Vinci Pipe Model.
/// Produces genuinely organic, asymmetric, non-repetitive tree silhouettes!
[[nodiscard]] TreeSkeleton buildSpaceColonizationTree(
    const ColonizationParams& p,
    u32 treeSeed,
    f32 growth,
    f32 scale) {
    TreeSkeleton skel{};
    u64 rng = splitMix64(static_cast<u64>(treeSeed) ^ 0x9E3779B97F4A7C15ULL);
    auto rand01 = [&rng]() noexcept -> f32 {
        rng = splitMix64(rng);
        return hashToUnitFloat(rng);
    };
    auto randSigned = [&]() noexcept -> f32 {
        return rand01() * 2.0f - 1.0f;
    };

    const f32 s = scale * (0.42f + 0.58f * growth);
    const f32 leanDir = (treeSeed & 1U) ? 1.0f : -1.0f;
    const glm::vec3 crownCenter{leanDir * p.leanX * s, p.crownHeight * s, 0.0f};

    // 1. Sample attractor points inside the desired biological crown envelope
    std::vector<glm::vec3> attractors;
    attractors.reserve(static_cast<std::size_t>(p.attractorCount));
    for (i32 i = 0; i < p.attractorCount * 3 && static_cast<i32>(attractors.size()) < p.attractorCount; ++i) {
        const f32 ux = randSigned();
        const f32 uy = randSigned();
        const f32 uz = randSigned();
        f32 d2 = ux * ux + uy * uy + uz * uz;
        if (d2 > 1.0f) {
            continue;
        }
        glm::vec3 local{ux * p.crownRadiusXZ * s, uy * p.crownRadiusY * s, uz * p.crownRadiusXZ * s};
        if (p.shape == CrownShape::FlatUmbrella) {
            local.y = std::abs(local.y) * 0.45f;
        } else if (p.shape == CrownShape::AsymmetricCloud) {
            local.x += (uy > 0.0f ? 0.35f : -0.25f) * leanDir * s;
            local.y *= 0.72f;
        } else if (p.shape == CrownShape::WeepingDome) {
            if (uy < -0.25f && (ux * ux + uz * uz) < 0.25f) {
                continue; // Hollow underside under the weeping dome
            }
        }
        attractors.push_back(crownCenter + local);
    }

    // 2. Grow organic curved trunk from (0,0,0) up to `trunkStartY`
    std::vector<ColonizationNode> nodes;
    nodes.reserve(256U);
    nodes.push_back(ColonizationNode{{0.0f, 0.0f, 0.0f}, -1, 0, p.tipRadius * s, 0, glm::vec3{0.0f}, 0});

    const f32 step = std::max(0.22f, p.stepLen * s);
    const i32 trunkSteps = std::max(2, static_cast<i32>(std::ceil((p.trunkStartY * s) / step)));
    i32 curParent = 0;
    for (i32 i = 1; i <= trunkSteps; ++i) {
        const f32 t = static_cast<f32>(i) / static_cast<f32>(trunkSteps);
        const glm::vec3 prev = nodes[static_cast<std::size_t>(curParent)].pos;
        const glm::vec3 wobble{
            randSigned() * p.gnarl * 0.45f + leanDir * p.leanX * 0.32f * t,
            1.0f,
            randSigned() * p.gnarl * 0.45f,
        };
        const glm::vec3 nextPos = prev + glm::normalize(wobble) * step;
        nodes[static_cast<std::size_t>(curParent)].childCount++;
        const i32 idx = static_cast<i32>(nodes.size());
        nodes.push_back(ColonizationNode{nextPos, curParent, 0, p.tipRadius * s, 0, glm::vec3{0.0f}, 0});
        curParent = idx;
    }

    // 3. Space Colonization iterative growth toward nearest active light attractors
    const f32 infDist = p.influenceDist * s;
    const f32 infDistSq = infDist * infDist;
    const f32 killDistSq = (p.killDist * s) * (p.killDist * s);
    constexpr i32 kMaxIters = 26;
    constexpr std::size_t kMaxNodes = 220U;

    for (i32 iter = 0; iter < kMaxIters && !attractors.empty() && nodes.size() < kMaxNodes; ++iter) {
        for (auto& n : nodes) {
            n.growDir = glm::vec3{0.0f};
            n.pullCount = 0;
        }
        for (const glm::vec3& att : attractors) {
            f32 bestD2 = infDistSq;
            i32 bestIdx = -1;
            for (std::size_t ni = 0; ni < nodes.size(); ++ni) {
                const glm::vec3 diff = att - nodes[ni].pos;
                const f32 d2 = glm::dot(diff, diff);
                if (d2 < bestD2) {
                    bestD2 = d2;
                    bestIdx = static_cast<i32>(ni);
                }
            }
            if (bestIdx >= 0) {
                auto& bn = nodes[static_cast<std::size_t>(bestIdx)];
                const glm::vec3 dir = att - bn.pos;
                const f32 len = glm::length(dir);
                if (len > 1e-4f) {
                    bn.growDir += dir / len;
                    bn.pullCount += 1;
                }
            }
        }

        const std::size_t prevCount = nodes.size();
        bool added = false;
        for (std::size_t ni = 0; ni < prevCount && nodes.size() < kMaxNodes; ++ni) {
            if (nodes[ni].pullCount <= 0) {
                continue;
            }
            glm::vec3 dir = nodes[ni].growDir / static_cast<f32>(nodes[ni].pullCount);
            dir += glm::vec3{randSigned() * p.gnarl, p.tropismY + randSigned() * p.gnarl * 0.5f, randSigned() * p.gnarl};
            const f32 dLen = glm::length(dir);
            if (dLen < 1e-4f) {
                continue;
            }
            dir /= dLen;
            const glm::vec3 newPos = nodes[ni].pos + dir * step;
            nodes[ni].childCount += 1;
            const u8 newDepth = (nodes[ni].childCount >= 2 || nodes[ni].depth >= 1U)
                ? static_cast<u8>(std::min(2, static_cast<i32>(nodes[ni].depth) + 1))
                : nodes[ni].depth;
            nodes.push_back(ColonizationNode{newPos, static_cast<i32>(ni), 0, p.tipRadius * s, newDepth, glm::vec3{0.0f}, 0});
            added = true;
        }
        if (!added) {
            break;
        }

        // Prune satisfied attractors close to any branch node
        attractors.erase(
            std::remove_if(attractors.begin(), attractors.end(), [&](const glm::vec3& att) {
                for (std::size_t ni = prevCount; ni < nodes.size(); ++ni) {
                    const glm::vec3 diff = att - nodes[ni].pos;
                    if (glm::dot(diff, diff) < killDistSq) {
                        return true;
                    }
                }
                return false;
            }),
            attractors.end());
    }

    // 4. Da Vinci's Pipe Model: propagate radii backward from tips -> root (r_p^exp = sum r_c^exp)
    std::vector<f32> pipeSum(nodes.size(), 0.0f);
    for (std::size_t i = nodes.size(); i-- > 0;) {
        const f32 baseTip = std::pow(p.tipRadius * s, p.pipeExponent);
        const f32 selfArea = (nodes[i].childCount == 0) ? baseTip : pipeSum[i];
        nodes[i].radius = std::pow(std::max(selfArea, baseTip), 1.0f / p.pipeExponent);
        if (nodes[i].parent >= 0) {
            pipeSum[static_cast<std::size_t>(nodes[i].parent)] += selfArea;
        }
    }

    // Emit subtle buttress root flares at base for grounded natural silhouettes
    const f32 baseR = std::max(nodes[0].radius, 0.16f * s);
    for (i32 r = 0; r < 3; ++r) {
        const f32 ra = static_cast<f32>(r) * (kTwoPi / 3.0f) + rand01() * 0.9f;
        const glm::vec3 rootTip{std::cos(ra) * baseR * 1.65f, -0.04f * s, std::sin(ra) * baseR * 1.65f};
        const glm::vec3 rootTop{std::cos(ra) * baseR * 0.25f, 0.55f * s, std::sin(ra) * baseR * 0.25f};
        skel.branches.push_back(TreeBranchSegment{rootTip, rootTop, baseR * 0.52f, baseR * 0.34f, 0, static_cast<u8>(r)});
    }

    glm::vec3 bMin{-1.5f * s, 0.0f, -1.5f * s};
    glm::vec3 bMax{ 1.5f * s, 2.5f * s, 1.5f * s};
    for (std::size_t i = 1; i < nodes.size(); ++i) {
        const ColonizationNode& child = nodes[i];
        const ColonizationNode& par = nodes[static_cast<std::size_t>(child.parent)];
        skel.branches.push_back(TreeBranchSegment{
            par.pos, child.pos, par.radius, child.radius,
            child.depth, static_cast<u8>((i * 5U + treeSeed) & 15U)
        });
        bMin = glm::min(bMin, child.pos);
        bMax = glm::max(bMax, child.pos);

        // Place varied foliage clusters on outer/terminal branch nodes with natural depth shading
        if (p.leavesEnabled && (child.childCount == 0 || (child.depth >= 1U && rand01() < 0.32f))) {
            const f32 distCrown = glm::length(child.pos - crownCenter);
            const f32 hNorm = std::clamp((child.pos.y - (crownCenter.y - p.crownRadiusY * s)) /
                                         std::max(2.0f * p.crownRadiusY * s, 0.5f), 0.0f, 1.0f);
            const f32 shade = std::clamp(0.76f + 0.30f * hNorm + 0.08f * (rand01() - 0.5f), 0.70f, 1.12f);
            const f32 rBase = p.leafRadiusMin + (p.leafRadiusMax - p.leafRadiusMin) * rand01();
            const f32 leafR = rBase * s * (child.childCount == 0 ? 1.0f : 0.85f);
            const glm::vec3 cPos = child.pos + glm::vec3{randSigned() * 0.14f * s, randSigned() * 0.10f * s, randSigned() * 0.14f * s};
            skel.foliage.push_back(TreeFoliageCluster{
                cPos, crownCenter, leafR, rand01() * kTwoPi, shade,
                static_cast<u8>(i & 3U), static_cast<u8>((i * 3U) & 15U)
            });
            // Optional drooping hanging veil for Weeping Willow
            if (p.weepingCurtain && child.childCount == 0 && distCrown > p.crownRadiusXZ * 0.45f * s) {
                const i32 dropCount = 2 + static_cast<i32>(rand01() * 2.5f);
                for (i32 d = 1; d <= dropCount; ++d) {
                    const glm::vec3 dp = cPos + glm::vec3{0.0f, -static_cast<f32>(d) * 0.65f * s, 0.0f};
                    if (dp.y < 0.45f * s) break;
                    skel.foliage.push_back(TreeFoliageCluster{
                        dp, crownCenter, leafR * (0.86f - static_cast<f32>(d) * 0.10f),
                        rand01() * kTwoPi, shade * (0.94f - static_cast<f32>(d) * 0.06f),
                        static_cast<u8>(d & 3), static_cast<u8>((i + static_cast<std::size_t>(d)) & 15U)
                    });
                }
            }
        }
    }

    skel.trunkColliderRadius = std::max(baseR, 0.18f * s);
    skel.trunkColliderHeight = std::max(1.8f * s, p.trunkStartY * s);
    skel.localBoundsMin = bMin - glm::vec3{p.leafRadiusMax * s};
    skel.localBoundsMax = bMax + glm::vec3{p.leafRadiusMax * s};
    return skel;
}

[[nodiscard]] TreeSkeleton buildBirchSkeleton(u32 treeSeed, f32 growth, f32 scale) {
    ColonizationParams p{};
    p.shape = CrownShape::TallOval;
    p.attractorCount = 56;
    p.crownHeight = 4.6f;
    p.crownRadiusXZ = 1.75f;
    p.crownRadiusY = 2.0f;
    p.trunkStartY = 2.8f;
    p.stepLen = 0.56f;
    p.influenceDist = 2.9f;
    p.killDist = 0.78f;
    p.gnarl = 0.16f;
    p.tropismY = 0.28f;
    p.tipRadius = 0.044f;
    p.leafRadiusMin = 0.72f;
    p.leafRadiusMax = 1.08f;
    return buildSpaceColonizationTree(p, treeSeed, growth, scale);
}

[[nodiscard]] TreeSkeleton buildMapleSkeleton(u32 treeSeed, f32 growth, f32 scale) {
    ColonizationParams p{};
    p.shape = CrownShape::BroadRound;
    p.attractorCount = 86;
    p.crownHeight = 3.9f;
    p.crownRadiusXZ = 2.65f;
    p.crownRadiusY = 1.95f;
    p.trunkStartY = 2.0f;
    p.stepLen = 0.50f;
    p.influenceDist = 2.75f;
    p.killDist = 0.70f;
    p.gnarl = 0.26f;
    p.tropismY = 0.12f;
    p.tipRadius = 0.056f;
    p.leafRadiusMin = 0.90f;
    p.leafRadiusMax = 1.38f;
    return buildSpaceColonizationTree(p, treeSeed ^ 0x3C6EF372U, growth, scale);
}

[[nodiscard]] TreeSkeleton buildSakuraSkeleton(u32 treeSeed, f32 growth, f32 scale) {
    ColonizationParams p{};
    p.shape = CrownShape::AsymmetricCloud;
    p.attractorCount = 80;
    p.crownHeight = 3.55f;
    p.crownRadiusXZ = 2.95f;
    p.crownRadiusY = 1.40f;
    p.leanX = 0.85f;
    p.trunkStartY = 2.1f;
    p.stepLen = 0.48f;
    p.influenceDist = 3.0f;
    p.killDist = 0.72f;
    p.gnarl = 0.34f;
    p.tropismY = 0.04f;
    p.tipRadius = 0.050f;
    p.leafRadiusMin = 0.86f;
    p.leafRadiusMax = 1.30f;
    return buildSpaceColonizationTree(p, treeSeed ^ 0x9E3779B9U, growth, scale);
}

[[nodiscard]] TreeSkeleton buildAcaciaSkeleton(u32 treeSeed, f32 growth, f32 scale) {
    ColonizationParams p{};
    p.shape = CrownShape::FlatUmbrella;
    p.attractorCount = 72;
    p.crownHeight = 4.4f;
    p.crownRadiusXZ = 3.25f;
    p.crownRadiusY = 0.95f;
    p.leanX = 0.45f;
    p.trunkStartY = 2.8f;
    p.stepLen = 0.54f;
    p.influenceDist = 3.3f;
    p.killDist = 0.78f;
    p.gnarl = 0.30f;
    p.tropismY = 0.02f;
    p.tipRadius = 0.046f;
    p.leafRadiusMin = 0.88f;
    p.leafRadiusMax = 1.34f;
    return buildSpaceColonizationTree(p, treeSeed ^ 0x517CC1B7U, growth, scale);
}

[[nodiscard]] TreeSkeleton buildWillowSkeleton(u32 treeSeed, f32 growth, f32 scale) {
    ColonizationParams p{};
    p.shape = CrownShape::WeepingDome;
    p.attractorCount = 76;
    p.crownHeight = 4.1f;
    p.crownRadiusXZ = 2.75f;
    p.crownRadiusY = 1.55f;
    p.leanX = 0.35f;
    p.trunkStartY = 2.5f;
    p.stepLen = 0.50f;
    p.influenceDist = 3.0f;
    p.killDist = 0.74f;
    p.gnarl = 0.28f;
    p.tropismY = -0.18f;
    p.tipRadius = 0.052f;
    p.leafRadiusMin = 0.82f;
    p.leafRadiusMax = 1.24f;
    p.weepingCurtain = true;
    return buildSpaceColonizationTree(p, treeSeed ^ 0xD1B54A32U, growth, scale);
}

[[nodiscard]] TreeSkeleton buildRedwoodSkeleton(u32 treeSeed, f32 growth, f32 scale) {
    TreeSkeleton skel = buildPineSkeleton(treeSeed ^ 0x6A09E667U, growth, scale * 1.48f);
    for (auto& b : skel.branches) {
        if (b.depth == 0U) {
            b.radiusStart *= 1.34f;
            b.radiusEnd *= 1.26f;
        }
    }
    skel.trunkColliderRadius *= 1.32f;
    return skel;
}

[[nodiscard]] TreeSkeleton buildCypressSkeleton(u32 treeSeed, f32 growth, f32 scale) {
    TreeSkeleton skel = buildPineSkeleton(treeSeed ^ 0xBB67AE85U, growth, scale * 1.16f);
    u64 rng = splitMix64(static_cast<u64>(treeSeed) ^ 0x12345678ULL);
    for (auto& b : skel.branches) {
        if (b.depth >= 1U) {
            rng = splitMix64(rng);
            const f32 j = 0.36f + hashToUnitFloat(rng) * 0.16f;
            b.end.x *= j;
            b.end.z *= j;
        }
    }
    for (auto& f : skel.foliage) {
        f.center.x *= 0.44f;
        f.center.z *= 0.44f;
        f.radius *= 0.72f;
    }
    skel.trunkColliderRadius *= 0.80f;
    return skel;
}

[[nodiscard]] TreeSkeleton buildDeadwoodSkeleton(u32 treeSeed, f32 growth, f32 scale) {
    ColonizationParams p{};
    p.shape = CrownShape::AsymmetricCloud;
    p.attractorCount = 46;
    p.crownHeight = 3.5f;
    p.crownRadiusXZ = 2.15f;
    p.crownRadiusY = 1.65f;
    p.leanX = 0.55f;
    p.trunkStartY = 1.8f;
    p.stepLen = 0.52f;
    p.influenceDist = 2.9f;
    p.killDist = 0.76f;
    p.gnarl = 0.42f;
    p.tropismY = 0.08f;
    p.tipRadius = 0.048f;
    p.leavesEnabled = false;
    return buildSpaceColonizationTree(p, treeSeed ^ 0x7F4A7C15U, growth, scale);
}

} // namespace

TreeSkeleton buildDynamicTreeSkeleton(
    TreeSpecies species,
    u32 treeSeed,
    f32 growth,
    f32 overallScale) {
    const f32 g = clampTreeGrowth(growth);
    const f32 scale = std::max(0.2f, overallScale) * 1.45f; // Grand majestic tree scale across all species
    switch (species) {
        case TreeSpecies::Oak:      return buildOakSkeleton(treeSeed, g, scale);
        case TreeSpecies::Pine:     return buildPineSkeleton(treeSeed, g, scale);
        case TreeSpecies::Birch:    return buildBirchSkeleton(treeSeed, g, scale);
        case TreeSpecies::Maple:    return buildMapleSkeleton(treeSeed, g, scale);
        case TreeSpecies::Sakura:   return buildSakuraSkeleton(treeSeed, g, scale);
        case TreeSpecies::Acacia:   return buildAcaciaSkeleton(treeSeed, g, scale);
        case TreeSpecies::Willow:   return buildWillowSkeleton(treeSeed, g, scale);
        case TreeSpecies::Redwood:  return buildRedwoodSkeleton(treeSeed, g, scale);
        case TreeSpecies::Cypress:  return buildCypressSkeleton(treeSeed, g, scale);
        case TreeSpecies::Deadwood: return buildDeadwoodSkeleton(treeSeed, g, scale);
    }
    return buildOakSkeleton(treeSeed, g, scale);
}

i32 treeMaxHpForGrowth(TreeSpecies species, f32 growth) noexcept {
    const f32 g = clampTreeGrowth(growth);
    f32 base = 4.0f;
    switch (species) {
        case TreeSpecies::Redwood:  base = 8.0f; break;
        case TreeSpecies::Pine:     base = 5.0f; break;
        case TreeSpecies::Maple:    base = 4.5f; break;
        case TreeSpecies::Willow:   base = 4.5f; break;
        case TreeSpecies::Deadwood: base = 2.5f; break;
        default:                    base = 4.0f; break;
    }
    return std::max(2, static_cast<i32>(std::lround(1.0f + base * g)) * 2);
}

i32 treeWoodYieldForGrowth(TreeSpecies species, f32 growth, f32 overallScale) noexcept {
    const f32 g = clampTreeGrowth(growth);
    f32 base = 3.8f;
    switch (species) {
        case TreeSpecies::Redwood:  base = 7.5f; break;
        case TreeSpecies::Pine:     base = 4.5f; break;
        case TreeSpecies::Maple:    base = 4.2f; break;
        case TreeSpecies::Willow:   base = 4.0f; break;
        case TreeSpecies::Deadwood: base = 2.2f; break;
        default:                    base = 3.8f; break;
    }
    const f32 amount = base * g * std::max(0.5f, overallScale);
    return std::max(1, static_cast<i32>(std::floor(amount)));
}

namespace {

[[nodiscard]] f32 valueNoise2D(u64 seed, f32 x, f32 z) noexcept {
    const i32 xi = static_cast<i32>(std::floor(x));
    const i32 zi = static_cast<i32>(std::floor(z));
    const f32 xf = x - static_cast<f32>(xi);
    const f32 zf = z - static_cast<f32>(zi);
    const f32 u = xf * xf * (3.0f - 2.0f * xf);
    const f32 v = zf * zf * (3.0f - 2.0f * zf);

    auto hAt = [&](i32 ix, i32 iz) noexcept -> f32 {
        const u64 k = seed ^ (static_cast<u64>(static_cast<u32>(ix)) * 0xBF58476D1CE4E5B9ULL)
                           ^ (static_cast<u64>(static_cast<u32>(iz)) * 0x94D049BB133111EBULL);
        return hashToUnitFloat(splitMix64(k));
    };

    const f32 a = hAt(xi, zi);
    const f32 b = hAt(xi + 1, zi);
    const f32 c = hAt(xi, zi + 1);
    const f32 d = hAt(xi + 1, zi + 1);
    return (a + (b - a) * u) + ((c + (d - c) * u) - (a + (b - a) * u)) * v;
}

/// Smooth ~140m grove field so same-species trees cluster into natural stands instead of mixing randomly.
[[nodiscard]] f32 sampleGroveField(i32 worldSeed, i32 wx, i32 wz) noexcept {
    const u64 s = splitMix64(static_cast<u64>(static_cast<u32>(worldSeed)) ^ 0xA511E9B3ULL);
    return valueNoise2D(s, static_cast<f32>(wx) / 145.0f, static_cast<f32>(wz) / 145.0f);
}

/// Smooth ~80m canopy density field carving natural open meadows/glades inside forests.
[[nodiscard]] f32 sampleCanopyDensity(i32 worldSeed, i32 wx, i32 wz) noexcept {
    const u64 s = splitMix64(static_cast<u64>(static_cast<u32>(worldSeed)) ^ 0x63D83595ULL);
    return valueNoise2D(s, static_cast<f32>(wx) / 82.0f, static_cast<f32>(wz) / 82.0f);
}

} // namespace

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
            const f32 moistureVal = column.moisture[idx];
            const BiomeId biome = column.biome[idx];

            // Skip water, beaches, cliffs, and high alpine snow peaks
            if (surfaceY <= waterLevel + 1 || surfaceY >= snowLevel - 4) {
                continue;
            }
            if (slopeVal >= 1.35f) {
                continue;
            }

            const i32 wx = baseX + lx;
            const i32 wz = baseZ + lz;
            const f32 grove = sampleGroveField(worldSeed, wx, wz);     // [0..1] ~145m coherent stands
            const f32 canopy = sampleCanopyDensity(worldSeed, wx, wz); // [0..1] ~82m forest glades

            f32 baseDensity = 0.0f;
            f32 scaleLo = 0.95f;
            f32 scaleHi = 1.50f;
            TreeSpecies species = TreeSpecies::Oak;

            const bool riparian = (surfaceY <= waterLevel + 3) && (moistureVal >= 0.56f);
            if (riparian && (biome == BiomeId::Swamp || biome == BiomeId::Forest ||
                             biome == BiomeId::Plains || biome == BiomeId::BirchGrove)) {
                baseDensity = 0.24f;
                species = TreeSpecies::Willow;
            } else {
                switch (biome) {
                    case BiomeId::Swamp:
                        baseDensity = 0.28f;
                        species = (grove > 0.62f) ? TreeSpecies::Cypress : ((grove < 0.14f) ? TreeSpecies::Deadwood : TreeSpecies::Willow);
                        break;
                    case BiomeId::SnowyTundra:
                        baseDensity = 0.05f;
                        species = (grove > 0.66f) ? TreeSpecies::Pine : TreeSpecies::Deadwood;
                        scaleLo = 0.72f; scaleHi = 1.05f;
                        break;
                    case BiomeId::Taiga:
                        baseDensity = 0.44f;
                        species = (grove > 0.72f) ? TreeSpecies::Cypress : ((grove < 0.14f) ? TreeSpecies::Birch : TreeSpecies::Pine);
                        break;
                    case BiomeId::Plains:
                        baseDensity = (canopy > 0.56f) ? 0.14f : 0.015f; // Scattered groves in open plains
                        species = TreeSpecies::Oak;
                        break;
                    case BiomeId::BirchGrove:
                        baseDensity = 0.36f;
                        species = (grove > 0.86f) ? TreeSpecies::Oak : TreeSpecies::Birch;
                        break;
                    case BiomeId::Forest:
                        baseDensity = 0.44f;
                        species = (grove > 0.64f) ? TreeSpecies::Birch : TreeSpecies::Oak;
                        break;
                    case BiomeId::AutumnForest:
                        baseDensity = 0.42f;
                        species = (grove > 0.70f) ? TreeSpecies::Birch : TreeSpecies::Maple;
                        break;
                    case BiomeId::RedwoodForest:
                        baseDensity = 0.38f;
                        species = (grove > 0.66f) ? TreeSpecies::Pine : TreeSpecies::Redwood;
                        scaleLo = 1.18f; scaleHi = 1.78f;
                        break;
                    case BiomeId::Savanna:
                        baseDensity = 0.13f;
                        species = (grove > 0.84f) ? TreeSpecies::Deadwood : TreeSpecies::Acacia;
                        break;
                    case BiomeId::Desert:
                        if (riparian) {
                            baseDensity = 0.14f;
                            species = TreeSpecies::Acacia; // Oasis fringe
                        } else {
                            baseDensity = 0.015f;
                            species = TreeSpecies::Deadwood;
                        }
                        break;
                    case BiomeId::Alpine:
                        baseDensity = 0.14f;
                        species = (grove > 0.48f) ? TreeSpecies::Pine : TreeSpecies::Cypress;
                        scaleLo = 0.75f; scaleHi = 1.15f;
                        break;
                    case BiomeId::Ocean:
                    case BiomeId::Beach:
                        continue;
                }
            }

            // Modulate density smoothly with canopy glade noise so forests have natural clearings!
            const f32 spawnChance = baseDensity * smoothstep01(0.18f, 0.72f, canopy);
            if (hashToUnitFloat(rng) >= spawnChance) {
                continue;
            }
            rng = splitMix64(rng);
            // Treeline dwarfing near high alpine snow
            const f32 treelineScale = smoothstep01(
                static_cast<f32>(snowLevel - 4),
                static_cast<f32>(snowLevel - 20),
                static_cast<f32>(surfaceY));
            const f32 scale = (scaleLo + hashToUnitFloat(rng) * (scaleHi - scaleLo)) * (0.68f + 0.32f * treelineScale);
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
