#include "world/RiverSystem.hpp"

#include <glm/geometric.hpp>

#include <algorithm>
#include <cmath>
#include <limits>

namespace voxel {

namespace {

[[nodiscard]] constexpr u64 splitMix64(u64 x) noexcept {
    x += 0x9E3779B97F4A7C15ULL;
    x = (x ^ (x >> 30U)) * 0xBF58476D1CE4E5B9ULL;
    x = (x ^ (x >> 27U)) * 0x94D049BB133111EBULL;
    return x ^ (x >> 31U);
}

[[nodiscard]] f32 rand01(u64& state) noexcept {
    state = splitMix64(state);
    return static_cast<f32>(state & 0xFFFFFFU) / static_cast<f32>(0x1000000U);
}

[[nodiscard]] glm::vec3 catmullRom(
    const glm::vec3& p0,
    const glm::vec3& p1,
    const glm::vec3& p2,
    const glm::vec3& p3,
    f32 t) noexcept {
    const f32 t2 = t * t;
    const f32 t3 = t2 * t;
    return 0.5f * (
        (2.0f * p1) +
        (-p0 + p2) * t +
        (2.0f * p0 - 5.0f * p1 + 4.0f * p2 - p3) * t2 +
        (-p0 + 3.0f * p1 - 3.0f * p2 + p3) * t3);
}

} // namespace

std::vector<RiverPath> generateRegionRivers(
    i32 worldSeed,
    RegionCoord region,
    const TerrainGenerator& generator) {
    std::vector<RiverPath> rivers;
    const f32 waterY = static_cast<f32>(generator.config().waterLevel) + 0.8f;
    const f32 minSpringY = waterY + 14.0f;

    const i32 originX = region.x * kRegionSizeBlocks;
    const i32 originZ = region.z * kRegionSizeBlocks;

    u64 rng = hashRegionCoord(
        static_cast<i32>(static_cast<u32>(worldSeed) ^ 0x51C391U),
        region.x,
        region.z);

    // Try up to 48 candidate mountain springs; honor configured rivers per 512x512 region.
    const std::size_t targetRivers =
        static_cast<std::size_t>(std::clamp(generator.config().riverCount, 0, 8));
    if (targetRivers == 0U) {
        return rivers;
    }
    const f32 widthScale = std::clamp(generator.config().riverWidthScale, 0.5f, 2.2f);
    constexpr i32 kMaxCandidates = 48;
    constexpr f32 kTraceStep = 5.0f;
    constexpr i32 kMaxTraceSteps = 78;

    for (i32 cand = 0; cand < kMaxCandidates && rivers.size() < targetRivers; ++cand) {
        const f32 sx = static_cast<f32>(originX + 48) + rand01(rng) * static_cast<f32>(kRegionSizeBlocks - 96);
        const f32 sz = static_cast<f32>(originZ + 48) + rand01(rng) * static_cast<f32>(kRegionSizeBlocks - 96);
        const f32 startGroundY = generator.sampleSurface(sx, sz).baseHeight + 1.0f;
        if (startGroundY < minSpringY) {
            continue;
        }

        // Enforce spacing between river springs
        bool tooClose = false;
        for (const RiverPath& existing : rivers) {
            const f32 dx = existing.springPos.x - sx;
            const f32 dz = existing.springPos.z - sz;
            if (dx * dx + dz * dz < 85.0f * 85.0f) {
                tooClose = true;
                break;
            }
        }
        if (tooClose) {
            continue;
        }

        // Trace downhill using steepest descent + momentum
        std::vector<glm::vec3> rawPts;
        rawPts.reserve(static_cast<std::size_t>(kMaxTraceSteps + 1));
        glm::vec2 pos{sx, sz};
        glm::vec2 dir{0.0f, 0.0f};
        f32 prevH = startGroundY;
        rawPts.push_back(glm::vec3{pos.x, prevH, pos.y});

        bool reachedWater = false;
        for (i32 s = 0; s < kMaxTraceSteps; ++s) {
            constexpr f32 kGradEps = 3.5f;
            const f32 hL = generator.sampleSurface(pos.x - kGradEps, pos.y).baseHeight + 1.0f;
            const f32 hR = generator.sampleSurface(pos.x + kGradEps, pos.y).baseHeight + 1.0f;
            const f32 hD = generator.sampleSurface(pos.x, pos.y - kGradEps).baseHeight + 1.0f;
            const f32 hU = generator.sampleSurface(pos.x, pos.y + kGradEps).baseHeight + 1.0f;

            glm::vec2 grad{-(hR - hL), -(hU - hD)};
            const f32 gradLen = glm::length(grad);
            if (gradLen > 1e-4f) {
                grad /= gradLen;
            } else if (glm::length(dir) > 1e-4f) {
                grad = dir;
            } else {
                const f32 ang = rand01(rng) * 6.2831853f;
                grad = glm::vec2{std::cos(ang), std::sin(ang)};
            }

            if (glm::length(dir) > 1e-4f) {
                dir = dir * 0.62f + grad * 0.38f;
            } else {
                dir = grad;
            }
            const f32 dirLen = glm::length(dir);
            if (dirLen <= 1e-4f) {
                break;
            }
            dir /= dirLen;

            pos += dir * kTraceStep;
            const f32 rawH = generator.sampleSurface(pos.x, pos.y).baseHeight + 1.0f;
            // Enforce monotonic non-increasing water height so rivers never flow uphill
            const f32 monoH = std::min(rawH, prevH - 0.04f);
            prevH = std::max(monoH, waterY);
            rawPts.push_back(glm::vec3{pos.x, prevH, pos.y});

            if (prevH <= waterY + 0.05f) {
                reachedWater = true;
                break;
            }
        }

        const f32 totalDrop = rawPts.front().y - rawPts.back().y;
        const f32 approxLen = static_cast<f32>(rawPts.size()) * kTraceStep;
        if (rawPts.size() < 8U || approxLen < 35.0f || (!reachedWater && totalDrop < 8.0f)) {
            continue;
        }

        // Subdivide with Catmull-Rom spline for sweeping organic curves
        std::vector<glm::vec3> smoothPts;
        constexpr i32 kSubdivs = 2;
        smoothPts.reserve(rawPts.size() * kSubdivs + 1U);
        for (std::size_t i = 0; i + 1 < rawPts.size(); ++i) {
            const glm::vec3& p0 = (i == 0) ? rawPts[i] : rawPts[i - 1];
            const glm::vec3& p1 = rawPts[i];
            const glm::vec3& p2 = rawPts[i + 1];
            const glm::vec3& p3 = (i + 2 < rawPts.size()) ? rawPts[i + 2] : rawPts[i + 1];
            for (i32 k = 0; k < kSubdivs; ++k) {
                const f32 t = static_cast<f32>(k) / static_cast<f32>(kSubdivs);
                smoothPts.push_back(catmullRom(p0, p1, p2, p3, t));
            }
        }
        smoothPts.push_back(rawPts.back());

        // Re-clamp monotonic Y strictly after spline smoothing
        for (std::size_t i = 1; i < smoothPts.size(); ++i) {
            smoothPts[i].y = std::clamp(smoothPts[i].y, waterY, smoothPts[i - 1].y);
        }

        RiverPath path{};
        path.springPos = smoothPts.front();
        path.points.reserve(smoothPts.size());
        glm::vec3 bMin{std::numeric_limits<f32>::max()};
        glm::vec3 bMax{std::numeric_limits<f32>::lowest()};

        f32 along = 0.0f;
        const std::size_t n = smoothPts.size();
        for (std::size_t i = 0; i < n; ++i) {
            const glm::vec3& cur = smoothPts[i];
            const glm::vec3& prev = (i > 0) ? smoothPts[i - 1] : cur;
            const glm::vec3& next = (i + 1 < n) ? smoothPts[i + 1] : cur;

            const f32 segLenXZ = std::hypot(cur.x - prev.x, cur.z - prev.z);
            if (i > 0) {
                along += segLenXZ;
            }

            glm::vec2 tangent{next.x - prev.x, next.z - prev.z};
            const f32 tLen = glm::length(tangent);
            if (tLen > 1e-4f) {
                tangent /= tLen;
            } else {
                tangent = glm::vec2{0.0f, 1.0f};
            }
            const glm::vec2 right{-tangent.y, tangent.x};

            const f32 frac = static_cast<f32>(i) / static_cast<f32>(std::max<std::size_t>(n - 1, 1));
            const f32 width = (2.8f + frac * 4.4f) * widthScale; // Narrow spring -> wide lowland river

            const f32 dropY = prev.y - next.y;
            const f32 spanXZ = std::max(0.5f, std::hypot(next.x - prev.x, next.z - prev.z));
            const f32 slopeRatio = std::max(0.0f, dropY / spanXZ);
            const f32 steepness = std::clamp((slopeRatio - 0.16f) / 0.55f, 0.0f, 1.0f);

            path.points.push_back(RiverPoint{cur, width, along, steepness, right});
            const glm::vec3 pad{width * 0.6f + 2.0f, 2.0f, width * 0.6f + 2.0f};
            bMin = glm::min(bMin, cur - pad);
            bMax = glm::max(bMax, cur + pad);
        }
        path.boundsMin = bMin;
        path.boundsMax = bMax;
        rivers.push_back(std::move(path));
    }

    return rivers;
}

RiverInfluence sampleRiverInfluence(
    f32 wx,
    f32 wz,
    const std::vector<RiverPath>& rivers) noexcept {
    RiverInfluence out{};
    f32 bestNormDist = 1.0f;

    for (const RiverPath& river : rivers) {
        if (wx < river.boundsMin.x || wx > river.boundsMax.x ||
            wz < river.boundsMin.z || wz > river.boundsMax.z) {
            continue;
        }
        const auto& pts = river.points;
        for (std::size_t i = 0; i + 1 < pts.size(); ++i) {
            const RiverPoint& a = pts[i];
            const RiverPoint& b = pts[i + 1];

            const f32 abx = b.pos.x - a.pos.x;
            const f32 abz = b.pos.z - a.pos.z;
            const f32 lenSq = abx * abx + abz * abz;
            if (lenSq <= 1e-6f) {
                continue;
            }
            const f32 t = std::clamp(((wx - a.pos.x) * abx + (wz - a.pos.z) * abz) / lenSq, 0.0f, 1.0f);
            const f32 cx = a.pos.x + abx * t;
            const f32 cz = a.pos.z + abz * t;
            const f32 dist = std::hypot(wx - cx, wz - cz);

            const f32 halfW = 0.5f * (a.width + (b.width - a.width) * t);
            const f32 bankReach = halfW + 3.2f;
            if (dist >= bankReach) {
                continue;
            }

            const f32 normDist = dist / bankReach;
            if (normDist < bestNormDist) {
                bestNormDist = normDist;
                const f32 waterY = a.pos.y + (b.pos.y - a.pos.y) * t;
                const f32 u = std::clamp(1.0f - normDist, 0.0f, 1.0f);
                const f32 smooth = u * u * (3.0f - 2.0f * u);
                const f32 centerMask = std::clamp(1.0f - (dist / std::max(halfW * 1.15f, 0.5f)), 0.0f, 1.0f);
                const f32 depth = 0.85f + 0.65f * centerMask;

                out.inChannel = (dist <= halfW * 0.92f);
                out.waterSurfaceY = waterY;
                out.bedTargetY = waterY - depth;
                out.carveWeight = smooth;
                out.bankDirt = std::clamp(smooth * 1.35f, 0.0f, 1.0f);
            }
        }
    }

    return out;
}

RiverRibbonMeshData buildRiverRibbonMesh(const std::vector<RiverPath>& rivers) {
    RiverRibbonMeshData mesh;
    glm::vec3 bMin{std::numeric_limits<f32>::max()};
    glm::vec3 bMax{std::numeric_limits<f32>::lowest()};
    bool any = false;

    for (const RiverPath& river : rivers) {
        const auto& pts = river.points;
        if (pts.size() < 2U) {
            continue;
        }
        any = true;
        bMin = glm::min(bMin, river.boundsMin);
        bMax = glm::max(bMax, river.boundsMax);

        const u32 baseVert = static_cast<u32>(mesh.vertices.size());
        const std::size_t n = pts.size();

        for (std::size_t i = 0; i < n; ++i) {
            const RiverPoint& p = pts[i];
            const f32 halfW = p.width * 0.56f; // Slight overlap into carved bank so edges never float
            const glm::vec3 off{p.right.x * halfW, 0.0f, p.right.y * halfW};

            const f32 tipFadeIn = std::clamp(static_cast<f32>(i) / 3.0f, 0.0f, 1.0f);
            const f32 tipFadeOut = std::clamp(static_cast<f32>(n - 1 - i) / 2.0f, 0.25f, 1.0f);
            const f32 longitudinalFade = std::min(tipFadeIn, tipFadeOut);

            // 3 vertices across (left bank, center, right bank) -> soft edge alpha & subtle crowned look
            const f32 waterOffset = 0.08f; // Slightly above bed drop edge
            mesh.vertices.push_back(RiverRibbonVertex{
                p.pos - off + glm::vec3{0.0f, waterOffset * 0.4f, 0.0f},
                glm::vec2{0.0f, p.along},
                p.steepness,
                0.0f,
            });
            mesh.vertices.push_back(RiverRibbonVertex{
                p.pos + glm::vec3{0.0f, waterOffset, 0.0f},
                glm::vec2{0.5f, p.along},
                p.steepness,
                longitudinalFade,
            });
            mesh.vertices.push_back(RiverRibbonVertex{
                p.pos + off + glm::vec3{0.0f, waterOffset * 0.4f, 0.0f},
                glm::vec2{1.0f, p.along},
                p.steepness,
                0.0f,
            });

            if (i + 1 < n) {
                const u32 r0 = baseVert + static_cast<u32>(i * 3);
                const u32 r1 = r0 + 3U;
                // Left strip
                mesh.indices.push_back(r0 + 0U);
                mesh.indices.push_back(r1 + 0U);
                mesh.indices.push_back(r1 + 1U);
                mesh.indices.push_back(r0 + 0U);
                mesh.indices.push_back(r1 + 1U);
                mesh.indices.push_back(r0 + 1U);
                // Right strip
                mesh.indices.push_back(r0 + 1U);
                mesh.indices.push_back(r1 + 1U);
                mesh.indices.push_back(r1 + 2U);
                mesh.indices.push_back(r0 + 1U);
                mesh.indices.push_back(r1 + 2U);
                mesh.indices.push_back(r0 + 2U);
            }
        }
    }

    if (any) {
        mesh.boundsMin = bMin;
        mesh.boundsMax = bMax;
    }
    return mesh;
}

} // namespace voxel
