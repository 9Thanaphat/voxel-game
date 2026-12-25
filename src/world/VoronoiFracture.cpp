#include "world/VoronoiFracture.hpp"
#include "world/HeightmapMesher.hpp"

#include <glm/geometric.hpp>

#include <algorithm>
#include <cmath>
#include <cstddef>

namespace voxel {
namespace {

using Poly = std::vector<glm::vec3>;

[[nodiscard]] u32 hash32(u32 x) noexcept {
    x ^= x >> 16U;
    x *= 0x7FEB352DU;
    x ^= x >> 15U;
    x *= 0x846CA68BU;
    x ^= x >> 16U;
    return x;
}

[[nodiscard]] u32 hashCoords(i32 wx, i32 wy, i32 wz, u32 salt) noexcept {
    u32 h = static_cast<u32>(wx) * 374761393U;
    h ^= static_cast<u32>(wy) * 668265263U;
    h ^= static_cast<u32>(wz) * 2147483647U;
    h ^= salt * 1274126177U;
    return hash32(h);
}

[[nodiscard]] f32 hashFloat01(u32 seed) noexcept {
    return static_cast<f32>(hash32(seed) & 0x00FFFFFFU) / static_cast<f32>(0x01000000U);
}

/// Clips convex polygon `inPoly` against the half-space `dot(p - planePoint, planeNormal) <= 0`.
void clipPolygonHalfSpace(
    const Poly& inPoly,
    const glm::vec3& planePoint,
    const glm::vec3& planeNormal,
    Poly& outPoly) {
    outPoly.clear();
    const std::size_t n = inPoly.size();
    if (n < 3U) {
        return;
    }

    constexpr f32 kEps = 1e-5f;
    glm::vec3 prev = inPoly[n - 1U];
    f32 prevDist = glm::dot(prev - planePoint, planeNormal);
    bool prevIn = (prevDist <= kEps);

    for (std::size_t i = 0U; i < n; ++i) {
        const glm::vec3 cur = inPoly[i];
        const f32 curDist = glm::dot(cur - planePoint, planeNormal);
        const bool curIn = (curDist <= kEps);

        if (curIn != prevIn) {
            const f32 denom = prevDist - curDist;
            const f32 t = (std::abs(denom) > 1e-7f) ? std::clamp(prevDist / denom, 0.0f, 1.0f) : 0.5f;
            outPoly.push_back(prev + (cur - prev) * t);
        }
        if (curIn) {
            outPoly.push_back(cur);
        }
        prev = cur;
        prevDist = curDist;
        prevIn = curIn;
    }
}

void emitConvexPoly(
    TerrainMeshData& outMesh,
    const Poly& poly,
    const glm::vec3& baseOffset,
    const glm::vec3& outwardNormal,
    f32 paintDirt,
    const glm::vec2& climate) {
    if (poly.size() < 3U) {
        return;
    }

    // Ensure CCW winding matches `outwardNormal`
    const glm::vec3 e1 = poly[1] - poly[0];
    const glm::vec3 e2 = poly[2] - poly[0];
    const bool flip = glm::dot(glm::cross(e1, e2), outwardNormal) < 0.0f;

    const u32 baseIdx = static_cast<u32>(outMesh.vertices.size());
    outMesh.vertices.reserve(outMesh.vertices.size() + poly.size());
    for (const glm::vec3& p : poly) {
        outMesh.vertices.push_back(TerrainVertex{
            baseOffset + p,
            outwardNormal,
            paintDirt,
            0.0f,
            glm::vec2{0.0f, 0.0f},
            climate,
        });
    }

    outMesh.indices.reserve(outMesh.indices.size() + (poly.size() - 2U) * 3U);
    for (std::size_t i = 1U; i + 1U < poly.size(); ++i) {
        const u32 i1 = baseIdx + static_cast<u32>(i);
        const u32 i2 = baseIdx + static_cast<u32>(i + 1U);
        outMesh.indices.push_back(baseIdx);
        if (flip) {
            outMesh.indices.push_back(i2);
            outMesh.indices.push_back(i1);
        } else {
            outMesh.indices.push_back(i1);
            outMesh.indices.push_back(i2);
        }
    }
}

[[nodiscard]] f32 blockPaintValue(BlockId id, bool innerFractureFace) noexcept {
    switch (baseBlock(id)) {
        case BlockId::Grass:
            return innerFractureFace ? 0.56f : 0.0f; // Expose fresh soil inside grass blocks!
        case BlockId::Dirt:
        case BlockId::Sand:
        case BlockId::Gravel:
        case BlockId::Clay:
        case BlockId::Farmland:
        case BlockId::FarmlandWet:
            return innerFractureFace ? 0.62f : 0.48f;
        default:
            return innerFractureFace ? 0.98f : 0.88f; // Crisp fractured stone interior
    }
}

} // namespace

void generateVoronoiSites(
    i32 wx,
    i32 wy,
    i32 wz,
    u8 cellCount,
    u8 seedSalt,
    std::array<glm::vec3, BlockVoronoiState::kMaxCells>& outSites) noexcept {
    const u8 n = std::clamp<u8>(cellCount, 4U, BlockVoronoiState::kMaxCells);
    // Use stratified 2x2x3 grid for the default 12 cells so shards are well-balanced rocky chunks
    const i32 gx = (n == 12U) ? 2 : ((n >= 8U) ? 2 : 2);
    const i32 gy = (n == 12U) ? 3 : ((n >= 8U) ? 2 : 2);
    const i32 gz = (n == 12U) ? 2 : ((n >= 8U) ? 2 : 1);

    const u32 baseHash = hashCoords(wx, wy, wz, static_cast<u32>(seedSalt) + 17U);
    for (u8 i = 0U; i < n; ++i) {
        const u32 sh = baseHash + static_cast<u32>(i) * 97U;
        if (i < static_cast<u8>(gx * gy * gz)) {
            const i32 cx = i % gx;
            const i32 cy = (i / gx) % gy;
            const i32 cz = i / (gx * gy);
            const f32 jx = 0.14f + 0.72f * hashFloat01(sh + 1U);
            const f32 jy = 0.14f + 0.72f * hashFloat01(sh + 2U);
            const f32 jz = 0.14f + 0.72f * hashFloat01(sh + 3U);
            outSites[i] = glm::vec3{
                (static_cast<f32>(cx) + jx) / static_cast<f32>(gx),
                (static_cast<f32>(cy) + jy) / static_cast<f32>(gy),
                (static_cast<f32>(cz) + jz) / static_cast<f32>(gz),
            };
        } else {
            outSites[i] = glm::vec3{
                0.08f + 0.84f * hashFloat01(sh + 1U),
                0.08f + 0.84f * hashFloat01(sh + 2U),
                0.08f + 0.84f * hashFloat01(sh + 3U),
            };
        }
    }
}

u8 fractureVoronoiAtHit(
    BlockVoronoiState& state,
    i32 wx,
    i32 wy,
    i32 wz,
    const glm::vec3& localHit,
    const glm::vec3& hitNormal,
    u8 shardsToBreak,
    std::vector<glm::vec3>* outBrokenLocalCentroids) {
    if (shardsToBreak == 0U || state.fullyBroken()) {
        return 0U;
    }

    const u8 n = std::clamp<u8>(state.cellCount, 4U, BlockVoronoiState::kMaxCells);
    state.cellCount = n;
    std::array<glm::vec3, BlockVoronoiState::kMaxCells> sites{};
    generateVoronoiSites(wx, wy, wz, n, state.seedSalt, sites);

    // Record packed dominant hit face [0..5]
    if (std::abs(hitNormal.x) >= std::abs(hitNormal.y) && std::abs(hitNormal.x) >= std::abs(hitNormal.z)) {
        state.hitFace = (hitNormal.x >= 0.0f) ? 0U : 1U;
    } else if (std::abs(hitNormal.y) >= std::abs(hitNormal.z)) {
        state.hitFace = (hitNormal.y >= 0.0f) ? 2U : 3U;
    } else {
        state.hitFace = (hitNormal.z >= 0.0f) ? 4U : 5U;
    }

    const glm::vec3 target = glm::clamp(localHit, glm::vec3{0.0f}, glm::vec3{1.0f});
    u8 broken = 0U;
    for (u8 step = 0U; step < shardsToBreak && !state.fullyBroken(); ++step) {
        i32 bestIdx = -1;
        f32 bestScore = 1e9f;
        for (u8 i = 0U; i < n; ++i) {
            if ((state.removedMask & (1U << i)) != 0U) {
                continue;
            }
            const glm::vec3 d = sites[i] - target;
            // Bias slightly so shards on the exact dug side/face break off before deep core shards
            const f32 sideBias = glm::dot(d, hitNormal) * -0.18f;
            const f32 score = glm::dot(d, d) + sideBias;
            if (score < bestScore) {
                bestScore = score;
                bestIdx = static_cast<i32>(i);
            }
        }
        if (bestIdx < 0) {
            break;
        }
        state.removedMask = static_cast<u16>(state.removedMask | (1U << static_cast<u32>(bestIdx)));
        if (outBrokenLocalCentroids != nullptr) {
            outBrokenLocalCentroids->push_back(sites[static_cast<std::size_t>(bestIdx)]);
        }
        ++broken;
    }
    return broken;
}

f32 evaluateVoronoiCornerSolidity(
    i32 wx,
    i32 wy,
    i32 wz,
    const glm::vec3& corner01,
    const BlockVoronoiState& state) noexcept {
    if (state.intact()) {
        return 1.0f;
    }
    if (state.fullyBroken()) {
        return 0.0f;
    }
    const u8 n = std::clamp<u8>(state.cellCount, 4U, BlockVoronoiState::kMaxCells);
    std::array<glm::vec3, BlockVoronoiState::kMaxCells> sites{};
    generateVoronoiSites(wx, wy, wz, n, state.seedSalt, sites);

    // Sample slightly inside the unit-cube corner octant so the broken shard(s) touching
    // this exact corner carve an organic rocky depression into the smooth Surface Nets field.
    const glm::vec3 p = glm::mix(glm::vec3{0.5f}, glm::clamp(corner01, glm::vec3{0.0f}, glm::vec3{1.0f}), 0.78f);
    f32 intactW = 0.0f;
    f32 totalW = 0.0f;
    for (u8 i = 0U; i < n; ++i) {
        const glm::vec3 d = sites[i] - p;
        const f32 distSq = glm::dot(d, d);
        const f32 w = 1.0f / (distSq * distSq + 0.0025f);
        totalW += w;
        if ((state.removedMask & (1U << i)) == 0U) {
            intactW += w;
        }
    }
    return (totalW > 1e-6f) ? std::clamp(intactW / totalW, 0.0f, 1.0f) : 0.0f;
}

void appendVoronoiFracturedBlockMesh(
    TerrainMeshData& outMesh,
    i32 wx,
    i32 wy,
    i32 wz,
    i32 lx,
    i32 ly,
    i32 lz,
    BlockId blockId,
    const BlockVoronoiState& state,
    const glm::vec2& climate,
    const std::array<bool, 6>& emitOuterFace) {
    if (state.fullyBroken()) {
        return;
    }
    const u8 n = std::clamp<u8>(state.cellCount, 4U, BlockVoronoiState::kMaxCells);
    std::array<glm::vec3, BlockVoronoiState::kMaxCells> sites{};
    generateVoronoiSites(wx, wy, wz, n, state.seedSalt, sites);

    const glm::vec3 baseOffset{
        static_cast<f32>(lx),
        static_cast<f32>(ly),
        static_cast<f32>(lz),
    };
    const f32 outerPaint = blockPaintValue(blockId, false);
    const f32 innerPaint = blockPaintValue(blockId, true);

    // 6 cube faces of [0, 1]^3 with outward normals
    static constexpr std::array<glm::vec3, 6> kBoxNormals{{
        { 1.0f,  0.0f,  0.0f}, // 0: +X
        {-1.0f,  0.0f,  0.0f}, // 1: -X
        { 0.0f,  1.0f,  0.0f}, // 2: +Y
        { 0.0f, -1.0f,  0.0f}, // 3: -Y
        { 0.0f,  0.0f,  1.0f}, // 4: +Z
        { 0.0f,  0.0f, -1.0f}, // 5: -Z
    }};
    static constexpr std::array<std::array<glm::vec3, 4>, 6> kBoxQuads{{
        {{{1, 0, 0}, {1, 1, 0}, {1, 1, 1}, {1, 0, 1}}}, // +X
        {{{0, 0, 1}, {0, 1, 1}, {0, 1, 0}, {0, 0, 0}}}, // -X
        {{{0, 1, 1}, {1, 1, 1}, {1, 1, 0}, {0, 1, 0}}}, // +Y
        {{{0, 0, 0}, {1, 0, 0}, {1, 0, 1}, {0, 0, 1}}}, // -Y
        {{{0, 0, 1}, {1, 0, 1}, {1, 1, 1}, {0, 1, 1}}}, // +Z
        {{{1, 0, 0}, {0, 0, 0}, {0, 1, 0}, {1, 1, 0}}}, // -Z
    }};

    Poly polyA;
    Poly polyB;
    polyA.reserve(16U);
    polyB.reserve(16U);

    for (u8 i = 0U; i < n; ++i) {
        if ((state.removedMask & (1U << i)) != 0U) {
            continue;
        }
        const glm::vec3 si = sites[i];

        // 1. Emit intact portions of the 6 outer block faces (clipped against every neighbor cell)
        for (std::size_t f = 0U; f < 6U; ++f) {
            if (!emitOuterFace[f]) {
                continue;
            }
            polyA.assign(kBoxQuads[f].begin(), kBoxQuads[f].end());
            for (u8 j = 0U; j < n && polyA.size() >= 3U; ++j) {
                if (j == i) continue;
                const glm::vec3 mid = 0.5f * (si + sites[j]);
                const glm::vec3 planeN = sites[j] - si;
                clipPolygonHalfSpace(polyA, mid, planeN, polyB);
                polyA.swap(polyB);
            }
            if (polyA.size() >= 3U) {
                emitConvexPoly(outMesh, polyA, baseOffset, kBoxNormals[f], outerPaint, climate);
            }
        }

        // 2. Emit razor-sharp internal Voronoi fracture faces bordering REMOVED shard(s)
        for (u8 j = 0U; j < n; ++j) {
            if (j == i || (state.removedMask & (1U << j)) == 0U) {
                continue;
            }
            const glm::vec3 diff = sites[j] - si;
            const f32 dLen = glm::length(diff);
            if (dLen < 1e-5f) {
                continue;
            }
            const glm::vec3 cutN = diff / dLen;
            const glm::vec3 mid = 0.5f * (si + sites[j]);

            // Construct a generous tangent quad on the bisector plane
            const glm::vec3 ref = (std::abs(cutN.y) < 0.85f)
                ? glm::vec3{0.0f, 1.0f, 0.0f}
                : glm::vec3{1.0f, 0.0f, 0.0f};
            const glm::vec3 t1 = glm::normalize(glm::cross(ref, cutN));
            const glm::vec3 t2 = glm::normalize(glm::cross(cutN, t1));
            constexpr f32 kSpan = 2.0f;
            polyA = {
                mid - t1 * kSpan - t2 * kSpan,
                mid + t1 * kSpan - t2 * kSpan,
                mid + t1 * kSpan + t2 * kSpan,
                mid - t1 * kSpan + t2 * kSpan,
            };

            // Clip against the 6 unit cube [0, 1]^3 planes
            for (std::size_t f = 0U; f < 6U && polyA.size() >= 3U; ++f) {
                clipPolygonHalfSpace(polyA, kBoxQuads[f][0], kBoxNormals[f], polyB);
                polyA.swap(polyB);
            }
            // Clip against all other Voronoi cell bisector planes k != i, j
            for (u8 k = 0U; k < n && polyA.size() >= 3U; ++k) {
                if (k == i || k == j) continue;
                const glm::vec3 midK = 0.5f * (si + sites[k]);
                const glm::vec3 nK = sites[k] - si;
                clipPolygonHalfSpace(polyA, midK, nK, polyB);
                polyA.swap(polyB);
            }
            if (polyA.size() >= 3U) {
                emitConvexPoly(outMesh, polyA, baseOffset, cutN, innerPaint, climate);
            }
        }
    }
}

} // namespace voxel
