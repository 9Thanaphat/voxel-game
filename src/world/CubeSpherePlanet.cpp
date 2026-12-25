#include "world/CubeSpherePlanet.hpp"

#include <glm/geometric.hpp>

#include <algorithm>
#include <cmath>
#include <queue>

namespace voxel {
namespace {

struct QuadNode {
    int face = 0;
    f64 u0 = -1.0;
    f64 v0 = -1.0;
    f64 size = 2.0;
    i32 depth = 0;
    f64 priority = 0.0; // Higher = split first (closer relative to node size)

    [[nodiscard]] bool operator<(const QuadNode& other) const noexcept {
        return priority < other.priority;
    }
};

[[nodiscard]] f64 nodeArcMeters(const QuadNode& n, f64 radius) noexcept {
    // Approximate arc length of one quad edge on the sphere: size/2 * (pi/2) * R
    return n.size * (0.25 * kPi64) * radius;
}

[[nodiscard]] glm::dvec3 nodeCenterWorld(const QuadNode& n, f64 radius) noexcept {
    const glm::dvec3 dir = cubeFaceUvToDir(n.face, n.u0 + n.size * 0.5, n.v0 + n.size * 0.5);
    return dir * radius;
}

} // namespace

TerrainMeshData CubeSpherePlanet::buildMesh(
    const glm::dvec3& cameraWorldPos,
    const glm::dvec3& floatingOrigin,
    const EarthDemSource& dem,
    const CubeSphereConfig& cfg,
    CubeSphereStats* outStats,
    const Etopo15sTile* activeHiDemTile) const {
    const f64 R = std::max(100.0, cfg.planet.radius);
    const i32 res = std::clamp(cfg.patchRes, 2, 24);
    const std::size_t leafBudget = std::max<std::size_t>(6U, cfg.maxLeaves);

    // Best-first priority queue splits closest visible nodes first up to `maxLeaves`.
    std::priority_queue<QuadNode> pq;
    std::vector<QuadNode> leaves;
    leaves.reserve(leafBudget);

    for (int f = 0; f < 6; ++f) {
        QuadNode root{f, -1.0, -1.0, 2.0, 0, 0.0};
        const f64 dist = std::max(1.0, glm::length(nodeCenterWorld(root, R) - cameraWorldPos));
        root.priority = nodeArcMeters(root, R) / dist;
        pq.push(root);
    }

    i32 maxDepthSeen = 0;
    while (!pq.empty()) {
        const QuadNode cur = pq.top();
        pq.pop();
        maxDepthSeen = std::max(maxDepthSeen, cur.depth);

        const std::size_t potentialTotal = leaves.size() + pq.size() + 4U;
        const bool mustSplit = cur.depth < cfg.minDepth;
        const bool canSplit =
            cur.depth < cfg.maxDepth &&
            (mustSplit || cur.priority > cfg.splitFactor) &&
            potentialTotal <= leafBudget;

        if (!canSplit) {
            leaves.push_back(cur);
            continue;
        }

        const f64 half = cur.size * 0.5;
        for (int dy = 0; dy < 2; ++dy) {
            for (int dx = 0; dx < 2; ++dx) {
                QuadNode child{};
                child.face = cur.face;
                child.u0 = cur.u0 + static_cast<f64>(dx) * half;
                child.v0 = cur.v0 + static_cast<f64>(dy) * half;
                child.size = half;
                child.depth = cur.depth + 1;
                const f64 dist = std::max(1.0, glm::length(nodeCenterWorld(child, R) - cameraWorldPos));
                child.priority = nodeArcMeters(child, R) / dist;
                pq.push(child);
            }
        }
    }

    TerrainMeshData mesh;
    const std::size_t vertsPerPatch = static_cast<std::size_t>((res + 1) * (res + 1));
    const std::size_t idxPerPatch = static_cast<std::size_t>(res * res * 6);
    mesh.vertices.reserve(leaves.size() * vertsPerPatch);
    mesh.indices.reserve(leaves.size() * idxPerPatch);
    if (!cfg.clampOceanToSeaLevel) {
        mesh.waterVertices.reserve((leaves.size() / 2U) * vertsPerPatch);
        mesh.waterIndices.reserve((leaves.size() / 2U) * idxPerPatch);
    }

    for (const QuadNode& leaf : leaves) {
        const u32 baseV = static_cast<u32>(mesh.vertices.size());
        const u32 baseW = static_cast<u32>(mesh.waterVertices.size());
        bool anyOcean = false;

        for (i32 j = 0; j <= res; ++j) {
            const f64 v = leaf.v0 + (static_cast<f64>(j) / static_cast<f64>(res)) * leaf.size;
            for (i32 i = 0; i <= res; ++i) {
                const f64 u = leaf.u0 + (static_cast<f64>(i) / static_cast<f64>(res)) * leaf.size;
                const glm::dvec3 dir = cubeFaceUvToDir(leaf.face, u, v);
                // Lock-free fast sample: uses active 15s tile pointer if covered, else in-memory base DEM!
                const DemClimateSample sample = dem.sampleSphereFast(dir, cfg.seed, activeHiDemTile);
                const f64 elev = sample.elevationMeters;
                if (elev < 0.0) {
                    anyOcean = true;
                }

                const f64 geomElev = cfg.clampOceanToSeaLevel ? std::max(0.0, elev) : elev;
                const glm::dvec3 worldPos = dir * (R + geomElev);
                const glm::vec3 relPos = toRenderRelative(worldPos, floatingOrigin);

                glm::vec3 normal = glm::vec3(dir);
                if (cfg.computeVertexNormals) {
                    const f64 stepUv = std::max(1e-5, leaf.size / static_cast<f64>(res));
                    const glm::dvec3 dU = cubeFaceUvToDir(leaf.face, u + stepUv, v);
                    const glm::dvec3 dV = cubeFaceUvToDir(leaf.face, u, v + stepUv);
                    const f64 eU = dem.sampleSphereFast(dU, cfg.seed, activeHiDemTile).elevationMeters;
                    const f64 eV = dem.sampleSphereFast(dV, cfg.seed, activeHiDemTile).elevationMeters;
                    const f64 reliefScale = std::max(1.0, cfg.reliefNormalScale);
                    const glm::dvec3 p0 = dir * (R + elev * reliefScale);
                    const glm::dvec3 pU = dU * (R + eU * reliefScale);
                    const glm::dvec3 pV = dV * (R + eV * reliefScale);
                    glm::dvec3 slopeN = glm::cross(pU - p0, pV - p0);
                    if (glm::dot(slopeN, dir) < 0.0) {
                        slopeN = -slopeN;
                    }
                    const f64 nLen = glm::length(slopeN);
                    normal = (nLen > 1e-6) ? glm::vec3(slopeN / nLen) : glm::vec3(dir);
                }

                // Material blend compatible with terrain.frag (0=grass, 0.5=dirt/sand, 1=rock)
                f32 paintDirt = 0.0f;
                if (elev > 2200.0) {
                    paintDirt = 0.92f;
                } else if (elev > 800.0) {
                    paintDirt = 0.45f;
                } else if (elev < 5.0) {
                    paintDirt = 0.50f;
                }

                mesh.vertices.push_back(TerrainVertex{
                    relPos,
                    normal,
                    paintDirt,
                    static_cast<f32>(elev), // exact elevation in meters for planet.frag
                    glm::vec2{0.0f, 0.0f},
                    glm::vec2{sample.temperature, sample.moisture},
                });
            }
        }

        const i32 stride = res + 1;
        for (i32 j = 0; j < res; ++j) {
            for (i32 i = 0; i < res; ++i) {
                const u32 a = baseV + static_cast<u32>(i + j * stride);
                const u32 b = baseV + static_cast<u32>((i + 1) + j * stride);
                const u32 c = baseV + static_cast<u32>((i + 1) + (j + 1) * stride);
                const u32 d = baseV + static_cast<u32>(i + (j + 1) * stride);
                mesh.indices.push_back(a);
                mesh.indices.push_back(b);
                mesh.indices.push_back(c);
                mesh.indices.push_back(a);
                mesh.indices.push_back(c);
                mesh.indices.push_back(d);
            }
        }

        // Emit matching spherical sea-level water shell only when ocean geometry is depressed below sea level
        if (!cfg.clampOceanToSeaLevel && anyOcean) {
            for (i32 j = 0; j <= res; ++j) {
                const f64 v = leaf.v0 + (static_cast<f64>(j) / static_cast<f64>(res)) * leaf.size;
                for (i32 i = 0; i <= res; ++i) {
                    const f64 u = leaf.u0 + (static_cast<f64>(i) / static_cast<f64>(res)) * leaf.size;
                    const glm::dvec3 dir = cubeFaceUvToDir(leaf.face, u, v);
                    const glm::vec3 relPos = toRenderRelative(dir * cfg.planet.seaRadius, floatingOrigin);
                    const f64 elev = dem.sampleSphereFast(dir, cfg.seed, activeHiDemTile).elevationMeters;
                    const f32 depth = static_cast<f32>(std::max(0.0, -elev));
                    mesh.waterVertices.push_back(TerrainVertex{
                        relPos,
                        glm::vec3(dir),
                        1.0f, // seawater flag
                        depth,
                        glm::vec2{0.0f},
                        glm::vec2{0.5f, 0.5f},
                    });
                }
            }
            for (i32 j = 0; j < res; ++j) {
                for (i32 i = 0; i < res; ++i) {
                    const u32 a = baseW + static_cast<u32>(i + j * stride);
                    const u32 b = baseW + static_cast<u32>((i + 1) + j * stride);
                    const u32 c = baseW + static_cast<u32>((i + 1) + (j + 1) * stride);
                    const u32 d = baseW + static_cast<u32>(i + (j + 1) * stride);
                    mesh.waterIndices.push_back(a);
                    mesh.waterIndices.push_back(b);
                    mesh.waterIndices.push_back(c);
                    mesh.waterIndices.push_back(a);
                    mesh.waterIndices.push_back(c);
                    mesh.waterIndices.push_back(d);
                }
            }
        }
    }

    if (outStats != nullptr) {
        outStats->leafCount = leaves.size();
        outStats->maxDepthReached = maxDepthSeen;
        outStats->triangles = static_cast<u32>((mesh.indices.size() + mesh.waterIndices.size()) / 3U);
    }
    return mesh;
}

} // namespace voxel
