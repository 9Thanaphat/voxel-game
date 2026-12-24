#include "world/MeshSlicer.hpp"

#include <glm/geometric.hpp>

#include <algorithm>
#include <array>
#include <cmath>

namespace voxel {

namespace {

constexpr f32 kPlaneEps = 1e-5f;

[[nodiscard]] SliceVertex lerpVertex(const SliceVertex& a, const SliceVertex& b, f32 t) noexcept {
    SliceVertex out{};
    out.pos = a.pos + (b.pos - a.pos) * t;
    const glm::vec3 n = a.normal + (b.normal - a.normal) * t;
    const f32 len = glm::length(n);
    out.normal = (len > 1e-6f) ? (n / len) : a.normal;
    out.uv = a.uv + (b.uv - a.uv) * t;
    out.materialId = a.materialId;
    return out;
}

void pushTri(SliceMesh& dst, const SliceVertex& a, const SliceVertex& b, const SliceVertex& c) {
    const u32 base = static_cast<u32>(dst.vertices.size());
    dst.vertices.push_back(a);
    dst.vertices.push_back(b);
    dst.vertices.push_back(c);
    dst.indices.push_back(base + 0U);
    dst.indices.push_back(base + 1U);
    dst.indices.push_back(base + 2U);
}

void buildOrthonormalBasis(const glm::vec3& n, glm::vec3& outU, glm::vec3& outV) noexcept {
    const glm::vec3 helper = (std::abs(n.y) < 0.90f) ? glm::vec3{0.0f, 1.0f, 0.0f} : glm::vec3{1.0f, 0.0f, 0.0f};
    outU = glm::normalize(glm::cross(helper, n));
    outV = glm::normalize(glm::cross(n, outU));
}

void buildConvexCap(
    SliceMesh& dst,
    const std::vector<glm::vec3>& uniquePts,
    const glm::vec3& centroid,
    const glm::vec3& capNormal,
    u8 capMaterialId) {
    if (uniquePts.size() < 3U) {
        return;
    }
    glm::vec3 u{};
    glm::vec3 v{};
    buildOrthonormalBasis(capNormal, u, v);

    struct AngPt {
        f32 angle = 0.0f;
        glm::vec3 pos{0.0f};
        glm::vec2 uv{0.0f};
    };
    std::vector<AngPt> ring;
    ring.reserve(uniquePts.size());
    f32 maxR = 1e-4f;
    for (const glm::vec3& p : uniquePts) {
        const glm::vec3 rel = p - centroid;
        const f32 x = glm::dot(rel, u);
        const f32 y = glm::dot(rel, v);
        maxR = std::max(maxR, std::sqrt(x * x + y * y));
        ring.push_back(AngPt{std::atan2(y, x), p, glm::vec2{x, y}});
    }
    std::sort(ring.begin(), ring.end(), [](const AngPt& a, const AngPt& b) noexcept {
        return a.angle < b.angle;
    });

    const u32 centerIdx = static_cast<u32>(dst.vertices.size());
    dst.vertices.push_back(SliceVertex{centroid, capNormal, glm::vec2{0.5f, 0.5f}, capMaterialId});
    for (const AngPt& ap : ring) {
        const glm::vec2 uv{0.5f + 0.5f * (ap.uv.x / maxR), 0.5f + 0.5f * (ap.uv.y / maxR)};
        dst.vertices.push_back(SliceVertex{ap.pos, capNormal, uv, capMaterialId});
    }
    const u32 n = static_cast<u32>(ring.size());
    for (u32 i = 0; i < n; ++i) {
        const u32 i1 = centerIdx + 1U + i;
        const u32 i2 = centerIdx + 1U + ((i + 1U) % n);
        dst.indices.push_back(centerIdx);
        dst.indices.push_back(i1);
        dst.indices.push_back(i2);
    }
}

void addUniquePoint(std::vector<glm::vec3>& pts, const glm::vec3& p) {
    for (const glm::vec3& existing : pts) {
        const glm::vec3 d = existing - p;
        if (glm::dot(d, d) < 1e-6f) {
            return;
        }
    }
    pts.push_back(p);
}

} // namespace

SliceMesh makeTaperedPrismSliceMesh(
    f32 rBottom,
    f32 rTop,
    f32 height,
    i32 sides,
    u8 outerMaterialId,
    u8 endCapMaterialId) {
    SliceMesh mesh{};
    const i32 s = std::max(3, sides);
    const f32 h = std::max(0.05f, height);

    std::vector<glm::vec3> bot;
    std::vector<glm::vec3> top;
    bot.reserve(static_cast<std::size_t>(s));
    top.reserve(static_cast<std::size_t>(s));

    if (s == 4) {
        // Match buildBranchUnitMesh() exact 4-sided square silhouette (±0.82 * r in XZ)
        constexpr std::array<glm::vec2, 4> kSq{{
            {-0.82f, -0.82f},
            { 0.82f, -0.82f},
            { 0.82f,  0.82f},
            {-0.82f,  0.82f},
        }};
        for (const auto& c : kSq) {
            bot.push_back(glm::vec3{c.x * rBottom, 0.0f, c.y * rBottom});
            top.push_back(glm::vec3{c.x * rTop,    h,    c.y * rTop});
        }
    } else {
        constexpr f32 kTwoPi = 6.28318530718f;
        for (i32 i = 0; i < s; ++i) {
            const f32 ang = (static_cast<f32>(i) / static_cast<f32>(s)) * kTwoPi;
            const f32 ca = std::cos(ang);
            const f32 sa = std::sin(ang);
            bot.push_back(glm::vec3{ca * rBottom, 0.0f, sa * rBottom});
            top.push_back(glm::vec3{ca * rTop,    h,    sa * rTop});
        }
    }

    // Side quads (flat outward normals matching the crisp low-poly trunk style!)
    for (i32 i = 0; i < s; ++i) {
        const std::size_t i0 = static_cast<std::size_t>(i);
        const std::size_t i1 = static_cast<std::size_t>((i + 1) % s);
        const glm::vec3 p0 = bot[i0];
        const glm::vec3 p1 = bot[i1];
        const glm::vec3 p2 = top[i1];
        const glm::vec3 p3 = top[i0];
        glm::vec3 n = glm::cross(p3 - p0, p1 - p0);
        const f32 nl = glm::length(n);
        n = (nl > 1e-6f) ? (n / nl) : glm::vec3{0.0f, 0.0f, 1.0f};
        const f32 u0 = static_cast<f32>(i) / static_cast<f32>(s);
        const f32 u1 = static_cast<f32>(i + 1) / static_cast<f32>(s);
        const SliceVertex v0{p0, n, {u0, 0.0f}, outerMaterialId};
        const SliceVertex v1{p1, n, {u1, 0.0f}, outerMaterialId};
        const SliceVertex v2{p2, n, {u1, 1.0f}, outerMaterialId};
        const SliceVertex v3{p3, n, {u0, 1.0f}, outerMaterialId};
        pushTri(mesh, v0, v3, v2);
        pushTri(mesh, v0, v2, v1);
    }

    // Bottom end cap (-Y) and Top end cap (+Y)
    buildConvexCap(mesh, bot, glm::vec3{0.0f, 0.0f, 0.0f}, glm::vec3{0.0f, -1.0f, 0.0f}, endCapMaterialId);
    buildConvexCap(mesh, top, glm::vec3{0.0f, h,    0.0f}, glm::vec3{0.0f,  1.0f, 0.0f}, endCapMaterialId);
    return mesh;
}

void translateSliceMesh(SliceMesh& mesh, const glm::vec3& offset) noexcept {
    for (auto& v : mesh.vertices) {
        v.pos += offset;
    }
}

namespace {

[[nodiscard]] f32 hash01(u32& state) noexcept {
    state = state * 1664525U + 1013904223U;
    return static_cast<f32>((state >> 8U) & 0xFFFFU) / 65535.0f;
}

[[nodiscard]] glm::vec3 computeCentroid(const SliceMesh& m) noexcept {
    if (m.vertices.empty()) {
        return glm::vec3{0.0f};
    }
    glm::vec3 sum{0.0f};
    for (const auto& v : m.vertices) {
        sum += v.pos;
    }
    return sum / static_cast<f32>(m.vertices.size());
}

[[nodiscard]] f32 computeBoundingRadius(const SliceMesh& m) noexcept {
    f32 maxR2 = 0.01f;
    for (const auto& v : m.vertices) {
        maxR2 = std::max(maxR2, glm::dot(v.pos, v.pos));
    }
    return std::sqrt(maxR2);
}

} // namespace

SliceMesh makeBoulderSliceMesh(f32 radius, u32 seed, u8 outerMaterialId) {
    const f32 r = std::max(0.25f, radius);
    // Base icosahedron (12 verts, 20 tris) -> subdivide once -> 80 flat-shaded low-poly tris
    constexpr f32 t = 1.61803398875f;
    std::vector<glm::vec3> verts{
        {-1,  t,  0}, { 1,  t,  0}, {-1, -t,  0}, { 1, -t,  0},
        { 0, -1,  t}, { 0,  1,  t}, { 0, -1, -t}, { 0,  1, -t},
        { t,  0, -1}, { t,  0,  1}, {-t,  0, -1}, {-t,  0,  1},
    };
    for (auto& v : verts) {
        v = glm::normalize(v);
    }
    std::vector<std::array<u32, 3>> faces{{
        {0, 11, 5},  {0, 5, 1},   {0, 1, 7},   {0, 7, 10},  {0, 10, 11},
        {1, 5, 9},   {5, 11, 4},  {11, 10, 2}, {10, 7, 6},  {7, 1, 8},
        {3, 9, 4},   {3, 4, 2},   {3, 2, 6},   {3, 6, 8},   {3, 8, 9},
        {4, 9, 5},   {2, 4, 11},  {6, 2, 10},  {8, 6, 7},   {9, 8, 1},
    }};

    auto midpointIdx = [&](u32 a, u32 b) -> u32 {
        const glm::vec3 mid = glm::normalize(verts[a] + verts[b]);
        verts.push_back(mid);
        return static_cast<u32>(verts.size() - 1U);
    };

    std::vector<std::array<u32, 3>> subFaces;
    subFaces.reserve(faces.size() * 4U);
    for (const auto& f : faces) {
        const u32 ab = midpointIdx(f[0], f[1]);
        const u32 bc = midpointIdx(f[1], f[2]);
        const u32 ca = midpointIdx(f[2], f[0]);
        subFaces.push_back({f[0], ab, ca});
        subFaces.push_back({f[1], bc, ab});
        subFaces.push_back({f[2], ca, bc});
        subFaces.push_back({ab, bc, ca});
    }

    // Deterministic rock facet displacement + slight squat/stretch for natural boulder silhouette
    u32 rng = seed ^ 0x9E3779B9U;
    const f32 sx = 0.88f + hash01(rng) * 0.34f;
    const f32 sy = 0.72f + hash01(rng) * 0.24f;
    const f32 sz = 0.88f + hash01(rng) * 0.34f;
    // Generate 5 random ridge directions to flatten facets like real fractured granite
    std::array<glm::vec3, 5> planes{};
    std::array<f32, 5> planeDist{};
    for (std::size_t k = 0; k < planes.size(); ++k) {
        const glm::vec3 d{
            hash01(rng) * 2.0f - 1.0f,
            hash01(rng) * 2.0f - 1.0f,
            hash01(rng) * 2.0f - 1.0f,
        };
        const f32 dl = glm::length(d);
        planes[k] = (dl > 1e-4f) ? (d / dl) : glm::vec3{0.0f, 1.0f, 0.0f};
        planeDist[k] = r * (0.72f + hash01(rng) * 0.22f);
    }

    // Displace each unique vertex consistently so mesh stays 100% closed/watertight
    std::vector<glm::vec3> displaced(verts.size());
    for (std::size_t i = 0; i < verts.size(); ++i) {
        glm::vec3 p = verts[i] * glm::vec3{r * sx, r * sy, r * sz};
        for (std::size_t k = 0; k < planes.size(); ++k) {
            const f32 proj = glm::dot(p, planes[k]);
            if (proj > planeDist[k]) {
                p -= planes[k] * (proj - planeDist[k]) * 0.72f;
            }
        }
        // Subtle grounding flatten on the underside
        if (p.y < -r * sy * 0.62f) {
            p.y = -r * sy * 0.62f;
        }
        displaced[i] = p;
    }

    SliceMesh mesh{};
    mesh.vertices.reserve(subFaces.size() * 3U);
    mesh.indices.reserve(subFaces.size() * 3U);
    for (const auto& f : subFaces) {
        const glm::vec3 p0 = displaced[f[0]];
        const glm::vec3 p1 = displaced[f[1]];
        const glm::vec3 p2 = displaced[f[2]];
        glm::vec3 n = glm::cross(p1 - p0, p2 - p0);
        const f32 nl = glm::length(n);
        n = (nl > 1e-6f) ? (n / nl) : glm::vec3{0.0f, 1.0f, 0.0f};
        pushTri(
            mesh,
            SliceVertex{p0, n, {0.0f, 0.0f}, outerMaterialId},
            SliceVertex{p1, n, {1.0f, 0.0f}, outerMaterialId},
            SliceVertex{p2, n, {0.5f, 1.0f}, outerMaterialId});
    }
    return mesh;
}

std::vector<VoronoiShard> voronoiFractureMesh(
    const SliceMesh& src,
    i32 cellCount,
    u32 seed,
    u8 capMaterialId) {
    std::vector<VoronoiShard> shards;
    if (src.empty() || cellCount <= 0) {
        return shards;
    }
    if (cellCount == 1) {
        VoronoiShard one{};
        one.mesh = src;
        one.centroid = computeCentroid(one.mesh);
        translateSliceMesh(one.mesh, -one.centroid);
        one.boundingRadius = computeBoundingRadius(one.mesh);
        shards.push_back(std::move(one));
        return shards;
    }

    // Compute source AABB
    glm::vec3 bMin = src.vertices.front().pos;
    glm::vec3 bMax = bMin;
    for (const auto& v : src.vertices) {
        bMin = glm::vec3{std::min(bMin.x, v.pos.x), std::min(bMin.y, v.pos.y), std::min(bMin.z, v.pos.z)};
        bMax = glm::vec3{std::max(bMax.x, v.pos.x), std::max(bMax.y, v.pos.y), std::max(bMax.z, v.pos.z)};
    }
    const glm::vec3 bSize = bMax - bMin;
    const glm::vec3 bCenter = 0.5f * (bMin + bMax);

    // Generate deterministic, reasonably separated 3D Voronoi seed sites inside the boulder
    u32 rng = seed ^ 0xA511E9B3U;
    const i32 count = std::clamp(cellCount, 2, 12);
    std::vector<glm::vec3> sites;
    sites.reserve(static_cast<std::size_t>(count));
    const f32 minSep = std::max(0.05f, std::min({bSize.x, bSize.y, bSize.z}) * 0.22f);
    for (i32 i = 0; i < count; ++i) {
        glm::vec3 candidate = bCenter;
        for (i32 attempt = 0; attempt < 16; ++attempt) {
            candidate = bCenter + glm::vec3{
                (hash01(rng) - 0.5f) * bSize.x * 0.78f,
                (hash01(rng) - 0.5f) * bSize.y * 0.72f,
                (hash01(rng) - 0.5f) * bSize.z * 0.78f,
            };
            bool ok = true;
            for (const glm::vec3& s : sites) {
                if (glm::length(candidate - s) < minSep) {
                    ok = false;
                    break;
                }
            }
            if (ok) {
                break;
            }
        }
        sites.push_back(candidate);
    }

    // Half-space clip the boulder against every bisector plane for each Voronoi cell
    shards.reserve(sites.size());
    for (std::size_t i = 0; i < sites.size(); ++i) {
        SliceMesh current = src;
        for (std::size_t j = 0; j < sites.size(); ++j) {
            if (i == j) {
                continue;
            }
            const glm::vec3 diff = sites[j] - sites[i];
            const f32 dist = glm::length(diff);
            if (dist < 1e-5f) {
                continue;
            }
            const SlicePlane bisector{0.5f * (sites[i] + sites[j]), diff / dist};
            SliceResult sr = sliceMeshByPlane(current, bisector, capMaterialId);
            if (sr.below.empty()) {
                current = SliceMesh{};
                break;
            }
            current = std::move(sr.below);
        }
        if (current.indices.size() < 12U) {
            continue;
        }
        VoronoiShard shard{};
        shard.centroid = computeCentroid(current);
        translateSliceMesh(current, -shard.centroid);
        shard.boundingRadius = computeBoundingRadius(current);
        shard.mesh = std::move(current);
        shards.push_back(std::move(shard));
    }
    return shards;
}

SliceMesh carveWedgeNotches(
    const SliceMesh& src,
    f32 trunkRadius,
    const std::vector<WedgeNotch>& notches,
    u8 capMaterialId) {
    if (src.empty() || notches.empty()) {
        return src;
    }

    std::vector<SliceMesh> pieces;
    pieces.push_back(src);

    for (const WedgeNotch& notch : notches) {
        if (notch.depth <= 0.01f) {
            continue;
        }
        const f32 dLen = glm::length(notch.dirXZ);
        const glm::vec2 dir = (dLen > 1e-5f) ? (notch.dirXZ / dLen) : glm::vec2{1.0f, 0.0f};
        // Outer square face sits near ±0.82 * trunkRadius; clamp depth so hinge stays solid inside trunk
        const f32 faceDist = trunkRadius * 0.82f;
        const f32 hingeAlong = std::max(-faceDist * 0.65f, faceDist - notch.depth);
        const glm::vec3 pHinge{dir.x * hingeAlong, notch.heightY, dir.y * hingeAlong};
        const f32 s = std::clamp(notch.halfAngleSlope, 0.12f, 1.2f);
        const glm::vec3 nUp = glm::normalize(glm::vec3{-dir.x * s,  1.0f, -dir.y * s});
        const glm::vec3 nDn = glm::normalize(glm::vec3{-dir.x * s, -1.0f, -dir.y * s});

        std::vector<SliceMesh> nextPieces;
        nextPieces.reserve(pieces.size() * 2U);
        for (const SliceMesh& piece : pieces) {
            if (piece.empty()) {
                continue;
            }
            const SliceResult r1 = sliceMeshByPlane(piece, SlicePlane{pHinge, nUp}, capMaterialId);
            if (!r1.above.empty()) {
                nextPieces.push_back(r1.above);
            }
            if (!r1.below.empty()) {
                const SliceResult r2 = sliceMeshByPlane(r1.below, SlicePlane{pHinge, nDn}, capMaterialId);
                if (!r2.above.empty()) {
                    nextPieces.push_back(r2.above);
                }
                // r2.below is the exact interior of the V-wedge opening -> discarded!
            }
        }
        if (!nextPieces.empty()) {
            pieces = std::move(nextPieces);
        }
        // Safety cap on convex piece count to prevent explosion if many notches overlap
        if (pieces.size() > 24U) {
            break;
        }
    }

    SliceMesh merged{};
    for (const SliceMesh& piece : pieces) {
        const u32 base = static_cast<u32>(merged.vertices.size());
        merged.vertices.insert(merged.vertices.end(), piece.vertices.begin(), piece.vertices.end());
        merged.indices.reserve(merged.indices.size() + piece.indices.size());
        for (u32 idx : piece.indices) {
            merged.indices.push_back(base + idx);
        }
    }
    return merged;
}

SliceResult sliceMeshByPlane(
    const SliceMesh& src,
    const SlicePlane& plane,
    u8 capMaterialId) {
    SliceResult res{};
    if (src.indices.size() < 3U) {
        return res;
    }
    const f32 nLen = glm::length(plane.normal);
    if (nLen < 1e-6f) {
        res.above = src;
        return res;
    }
    const glm::vec3 pn = plane.normal / nLen;
    const glm::vec3 po = plane.origin;

    std::vector<glm::vec3> cutPoints;
    cutPoints.reserve(16U);

    bool anyAbove = false;
    bool anyBelow = false;

    for (std::size_t i = 0; i + 2 < src.indices.size(); i += 3) {
        const SliceVertex& v0 = src.vertices[src.indices[i + 0]];
        const SliceVertex& v1 = src.vertices[src.indices[i + 1]];
        const SliceVertex& v2 = src.vertices[src.indices[i + 2]];

        const f32 d0 = glm::dot(pn, v0.pos - po);
        const f32 d1 = glm::dot(pn, v1.pos - po);
        const f32 d2 = glm::dot(pn, v2.pos - po);

        const bool s0 = (d0 >= -kPlaneEps);
        const bool s1 = (d1 >= -kPlaneEps);
        const bool s2 = (d2 >= -kPlaneEps);

        if (s0 && s1 && s2) {
            pushTri(res.above, v0, v1, v2);
            anyAbove = true;
            if (std::abs(d0) <= kPlaneEps) addUniquePoint(cutPoints, v0.pos);
            if (std::abs(d1) <= kPlaneEps) addUniquePoint(cutPoints, v1.pos);
            if (std::abs(d2) <= kPlaneEps) addUniquePoint(cutPoints, v2.pos);
            continue;
        }
        if (!s0 && !s1 && !s2) {
            pushTri(res.below, v0, v1, v2);
            anyBelow = true;
            continue;
        }

        // Split triangle: rotate vertices so `lone` is the single vertex on its side
        res.didSlice = true;
        anyAbove = true;
        anyBelow = true;

        std::array<SliceVertex, 3> tv{{v0, v1, v2}};
        std::array<f32, 3> td{{d0, d1, d2}};
        std::array<bool, 3> ts{{s0, s1, s2}};

        // Find lone vertex
        std::size_t loneIdx = 0;
        if (ts[0] == ts[1]) loneIdx = 2;
        else if (ts[0] == ts[2]) loneIdx = 1;
        else loneIdx = 0;

        const SliceVertex a = tv[loneIdx];
        const SliceVertex b = tv[(loneIdx + 1) % 3];
        const SliceVertex c = tv[(loneIdx + 2) % 3];
        const f32 da = td[loneIdx];
        const f32 db = td[(loneIdx + 1) % 3];
        const f32 dc = td[(loneIdx + 2) % 3];

        const f32 tab = std::clamp(da / (da - db), 0.0f, 1.0f);
        const f32 tac = std::clamp(da / (da - dc), 0.0f, 1.0f);
        const SliceVertex iab = lerpVertex(a, b, tab);
        const SliceVertex iac = lerpVertex(a, c, tac);

        addUniquePoint(cutPoints, iab.pos);
        addUniquePoint(cutPoints, iac.pos);

        if (ts[loneIdx]) {
            pushTri(res.above, a, iab, iac);
            pushTri(res.below, iab, b, c);
            pushTri(res.below, iab, c, iac);
        } else {
            pushTri(res.below, a, iab, iac);
            pushTri(res.above, iab, b, c);
            pushTri(res.above, iab, c, iac);
        }
    }

    if (anyAbove && anyBelow && cutPoints.size() >= 3U) {
        res.didSlice = true;
        glm::vec3 centroid{0.0f};
        for (const glm::vec3& p : cutPoints) {
            centroid += p;
        }
        centroid /= static_cast<f32>(cutPoints.size());
        res.capCenter = centroid;
        res.capVertexCount = static_cast<u32>(cutPoints.size());

        // Cap both cut halves cleanly with opposite normals so both stay 100% solid & closed!
        buildConvexCap(res.below, cutPoints, centroid,  pn, capMaterialId);
        buildConvexCap(res.above, cutPoints, centroid, -pn, capMaterialId);
    }

    return res;
}

} // namespace voxel
