#include "world/RiverSystem.hpp"

#include <glm/geometric.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <numeric>
#include <queue>
#include <utility>

namespace voxel {

namespace {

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
    (void)worldSeed;
    std::vector<RiverPath> rivers;
    const std::size_t targetRivers =
        static_cast<std::size_t>(std::clamp(generator.config().riverCount, 0, 8));
    if (targetRivers == 0U) {
        return rivers;
    }

    const f32 waterY = static_cast<f32>(generator.config().waterLevel) + 0.8f;
    const f32 widthScale = std::clamp(generator.config().riverWidthScale, 0.5f, 2.2f);
    const f32 originX = static_cast<f32>(region.x * kRegionSizeBlocks);
    const f32 originZ = static_cast<f32>(region.z * kRegionSizeBlocks);

    // Stage 1: Priority-Flood Depression Filling (Barnes et al. 2014) on 96x96 regional grid (~5.33m/cell)
    constexpr i32 kN = 96;
    constexpr std::size_t kTotal = static_cast<std::size_t>(kN * kN);
    constexpr f32 kCell = static_cast<f32>(kRegionSizeBlocks) / static_cast<f32>(kN);
    auto idxOf = [](i32 gx, i32 gz) noexcept -> std::size_t {
        return static_cast<std::size_t>(gx + gz * kN);
    };

    std::vector<f32> rawH(kTotal, 0.0f);
    std::vector<f32> filledH(kTotal, 0.0f);
    std::vector<u8> visited(kTotal, 0U);
    for (i32 gz = 0; gz < kN; ++gz) {
        const f32 wz = originZ + (static_cast<f32>(gz) + 0.5f) * kCell;
        for (i32 gx = 0; gx < kN; ++gx) {
            const f32 wx = originX + (static_cast<f32>(gx) + 0.5f) * kCell;
            rawH[idxOf(gx, gz)] = generator.sampleSurface(wx, wz).baseHeight + 1.0f;
        }
    }

    struct HeapNode {
        f32 h = 0.0f;
        i32 gx = 0;
        i32 gz = 0;
        [[nodiscard]] bool operator>(const HeapNode& other) const noexcept { return h > other.h; }
    };
    std::priority_queue<HeapNode, std::vector<HeapNode>, std::greater<HeapNode>> pq;

    // Seed all ocean cells AND region boundary cells so every basin drains cleanly to sea/edge
    for (i32 gz = 0; gz < kN; ++gz) {
        for (i32 gx = 0; gx < kN; ++gx) {
            const std::size_t id = idxOf(gx, gz);
            const bool isEdge = (gx == 0 || gx == kN - 1 || gz == 0 || gz == kN - 1);
            const bool isOcean = (rawH[id] <= waterY - 0.5f);
            if (isEdge || isOcean) {
                filledH[id] = rawH[id];
                visited[id] = 1U;
                pq.push(HeapNode{filledH[id], gx, gz});
            }
        }
    }

    constexpr std::array<std::pair<i32, i32>, 8> kDirs{{
        {-1, 0}, {1, 0}, {0, -1}, {0, 1},
        {-1, -1}, {1, -1}, {-1, 1}, {1, 1},
    }};
    constexpr f32 kFillEps = 0.002f;

    while (!pq.empty()) {
        const HeapNode cur = pq.top();
        pq.pop();
        for (const auto& [dx, dz] : kDirs) {
            const i32 nx = cur.gx + dx;
            const i32 nz = cur.gz + dz;
            if (nx < 0 || nx >= kN || nz < 0 || nz >= kN) {
                continue;
            }
            const std::size_t nid = idxOf(nx, nz);
            if (visited[nid] != 0U) {
                continue;
            }
            visited[nid] = 1U;
            filledH[nid] = std::max(rawH[nid], cur.h + kFillEps);
            pq.push(HeapNode{filledH[nid], nx, nz});
        }
    }

    // Stage 2: D8 Steepest-Descent Flow Direction & Flow Accumulation
    std::vector<i32> flowDown(kTotal, -1);
    std::vector<f32> accum(kTotal, 1.0f);
    std::vector<i32> order(kTotal);
    std::iota(order.begin(), order.end(), 0);
    std::sort(order.begin(), order.end(), [&](i32 a, i32 b) noexcept {
        return filledH[static_cast<std::size_t>(a)] > filledH[static_cast<std::size_t>(b)];
    });

    for (i32 idI : order) {
        const auto id = static_cast<std::size_t>(idI);
        if (rawH[id] <= waterY - 0.5f) {
            continue;
        }
        const i32 gx = idI % kN;
        const i32 gz = idI / kN;
        f32 bestDrop = 0.0f;
        i32 bestTarget = -1;
        for (const auto& [dx, dz] : kDirs) {
            const i32 nx = gx + dx;
            const i32 nz = gz + dz;
            if (nx < 0 || nx >= kN || nz < 0 || nz >= kN) {
                continue;
            }
            const std::size_t nid = idxOf(nx, nz);
            const f32 dist = (dx != 0 && dz != 0) ? 1.41421356f : 1.0f;
            const f32 slope = (filledH[id] - filledH[nid]) / dist;
            if (slope > bestDrop) {
                bestDrop = slope;
                bestTarget = static_cast<i32>(nid);
            }
        }
        flowDown[id] = bestTarget;
        if (bestTarget >= 0) {
            accum[static_cast<std::size_t>(bestTarget)] += accum[id];
        }
    }

    // Stage 3: Select major river headwaters & trace strictly downhill to the ocean!
    struct HeadCand {
        i32 id = 0;
        f32 score = 0.0f;
    };
    std::vector<HeadCand> cands;
    for (i32 gz = 6; gz < kN - 6; ++gz) {
        for (i32 gx = 6; gx < kN - 6; ++gx) {
            const auto id = idxOf(gx, gz);
            if (rawH[id] < waterY + 11.0f) {
                continue;
            }
            if (accum[id] >= 3.0f && flowDown[id] >= 0) {
                cands.push_back(HeadCand{static_cast<i32>(id), rawH[id] * 0.55f + std::sqrt(accum[id]) * 4.5f});
            }
        }
    }
    std::sort(cands.begin(), cands.end(), [](const HeadCand& a, const HeadCand& b) noexcept {
        return a.score > b.score;
    });

    std::vector<glm::vec2> usedStarts;
    std::vector<u8> claimed(kTotal, 0U);
    for (const HeadCand& hc : cands) {
        if (rivers.size() >= targetRivers) {
            break;
        }
        const i32 sx = hc.id % kN;
        const i32 sz = hc.id / kN;
        const glm::vec2 sWorld{
            originX + (static_cast<f32>(sx) + 0.5f) * kCell,
            originZ + (static_cast<f32>(sz) + 0.5f) * kCell,
        };
        bool tooClose = false;
        for (const glm::vec2& prev : usedStarts) {
            if (glm::length(sWorld - prev) < 88.0f) {
                tooClose = true;
                break;
            }
        }
        if (tooClose) {
            continue;
        }

        // Trace downstream strictly following the Priority-Flood + D8 drainage graph
        std::vector<glm::vec3> rawPts;
        std::vector<f32> rawAccum;
        i32 cur = hc.id;
        i32 guard = 0;
        bool mergedOrSea = false;
        f32 prevY = rawH[static_cast<std::size_t>(cur)];
        while (cur >= 0 && guard < kN * 3) {
            ++guard;
            const i32 gx = cur % kN;
            const i32 gz = cur / kN;
            const f32 wx = originX + (static_cast<f32>(gx) + 0.5f) * kCell;
            const f32 wz = originZ + (static_cast<f32>(gz) + 0.5f) * kCell;
            const auto uid = static_cast<std::size_t>(cur);
            const f32 monoY = std::max(waterY, std::min(rawH[uid], prevY - 0.03f));
            prevY = monoY;
            rawPts.push_back(glm::vec3{wx, monoY, wz});
            rawAccum.push_back(accum[uid]);

            if (rawH[uid] <= waterY - 0.8f) {
                mergedOrSea = true;
                break;
            }
            if (claimed[uid] != 0U && rawPts.size() >= 6U) {
                mergedOrSea = true;
                break;
            }
            cur = flowDown[uid];
        }

        if (rawPts.size() < 9U || (!mergedOrSea && (rawPts.front().y - rawPts.back().y) < 10.0f)) {
            continue;
        }
        usedStarts.push_back(sWorld);

        for (const glm::vec3& rp : rawPts) {
            const i32 cx = std::clamp(static_cast<i32>((rp.x - originX) / kCell), 0, kN - 1);
            const i32 cz = std::clamp(static_cast<i32>((rp.z - originZ) / kCell), 0, kN - 1);
            claimed[idxOf(cx, cz)] = 1U;
        }

        // Subdivide with Catmull-Rom spline for sweeping organic curves
        std::vector<glm::vec3> smoothPts;
        std::vector<f32> smoothAccum;
        constexpr i32 kSubdivs = 3;
        smoothPts.reserve(rawPts.size() * kSubdivs + 1U);
        smoothAccum.reserve(rawPts.size() * kSubdivs + 1U);
        for (std::size_t i = 0; i + 1 < rawPts.size(); ++i) {
            const glm::vec3& p0 = (i == 0) ? rawPts[i] : rawPts[i - 1];
            const glm::vec3& p1 = rawPts[i];
            const glm::vec3& p2 = rawPts[i + 1];
            const glm::vec3& p3 = (i + 2 < rawPts.size()) ? rawPts[i + 2] : rawPts[i + 1];
            const f32 a1 = rawAccum[i];
            const f32 a2 = rawAccum[i + 1];
            for (i32 k = 0; k < kSubdivs; ++k) {
                const f32 t = static_cast<f32>(k) / static_cast<f32>(kSubdivs);
                smoothPts.push_back(catmullRom(p0, p1, p2, p3, t));
                smoothAccum.push_back(a1 + (a2 - a1) * t);
            }
        }
        smoothPts.push_back(rawPts.back());
        smoothAccum.push_back(rawAccum.back());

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
            const glm::vec3& curPt = smoothPts[i];
            const glm::vec3& prev = (i > 0) ? smoothPts[i - 1] : curPt;
            const glm::vec3& next = (i + 1 < n) ? smoothPts[i + 1] : curPt;

            const f32 segLenXZ = std::hypot(curPt.x - prev.x, curPt.z - prev.z);
            if (i > 0) {
                along += segLenXZ;
            }

            glm::vec2 tangent{next.x - prev.x, next.z - prev.z};
            const f32 tLen = glm::length(tangent);
            tangent = (tLen > 1e-4f) ? (tangent / tLen) : glm::vec2{0.0f, 1.0f};
            const glm::vec2 right{-tangent.y, tangent.x};

            // Hydraulic geometry: width scales naturally with sqrt(upstream flow accumulation)
            const f32 flowT = std::clamp(std::sqrt(std::max(1.0f, smoothAccum[i])) / 16.0f, 0.0f, 1.0f);
            const f32 distT = static_cast<f32>(i) / static_cast<f32>(std::max<std::size_t>(n - 1, 1));
            const f32 width = (2.3f + 5.2f * std::max(flowT, distT * 0.65f)) * widthScale;

            const f32 dropY = prev.y - next.y;
            const f32 spanXZ = std::max(0.5f, std::hypot(next.x - prev.x, next.z - prev.z));
            const f32 slopeRatio = std::max(0.0f, dropY / spanXZ);
            const f32 steepness = std::clamp((slopeRatio - 0.16f) / 0.55f, 0.0f, 1.0f);

            path.points.push_back(RiverPoint{curPt, width, along, steepness, right});
            const glm::vec3 pad{width * 0.65f + 2.5f, 2.5f, width * 0.65f + 2.5f};
            bMin = glm::min(bMin, curPt - pad);
            bMax = glm::max(bMax, curPt + pad);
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
                // Stage 4: Point-bar (shallow inside bend) vs Cut-bank (deeper outside bend) asymmetry!
                f32 bendAsym = 0.0f;
                if (i + 1 < pts.size()) {
                    const f32 turn = a.right.x * b.right.y - a.right.y * b.right.x;
                    const f32 sideSign = (wx - cx) * a.right.x + (wz - cz) * a.right.y;
                    bendAsym = std::clamp(turn * sideSign * 2.4f, -0.35f, 0.35f);
                }
                const f32 depth = std::max(0.45f, 0.90f + 0.70f * centerMask + bendAsym);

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
