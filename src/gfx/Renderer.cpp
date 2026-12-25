#include "gfx/Renderer.hpp"
#include "gfx/Frustum.hpp"
#include "gfx/Shader.hpp"
#include "world/PlanetFrame.hpp"

#include <glm/gtc/constants.hpp>
#include <glm/gtc/matrix_transform.hpp>
#include <glm/gtc/type_ptr.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstring>
#include <stdexcept>
#include <utility>
#include <vector>

namespace voxel {

namespace {

// Selection outline: 12 cube edges, each rendered as a thin cuboid (triangles).
// Core-profile GL deprecates glLineWidth > 1.0, so thick lines are real geometry.
constexpr f32 kLo = -0.004f;
constexpr f32 kHi = 1.004f;
constexpr f32 kEdgeHalfThickness = 0.012f;
constexpr std::size_t kVertsPerCuboid = 36;
constexpr std::size_t kBoxTriVertCount = 12 * kVertsPerCuboid;

constexpr std::array<std::pair<glm::vec3, glm::vec3>, 12> kBoxEdges = {{
    // Bottom face
    {{kLo, kLo, kLo}, {kHi, kLo, kLo}},
    {{kHi, kLo, kLo}, {kHi, kLo, kHi}},
    {{kLo, kLo, kHi}, {kHi, kLo, kHi}},
    {{kLo, kLo, kLo}, {kLo, kLo, kHi}},
    // Top face
    {{kLo, kHi, kLo}, {kHi, kHi, kLo}},
    {{kHi, kHi, kLo}, {kHi, kHi, kHi}},
    {{kLo, kHi, kHi}, {kHi, kHi, kHi}},
    {{kLo, kHi, kLo}, {kLo, kHi, kHi}},
    // Vertical edges
    {{kLo, kLo, kLo}, {kLo, kHi, kLo}},
    {{kHi, kLo, kLo}, {kHi, kHi, kLo}},
    {{kHi, kLo, kHi}, {kHi, kHi, kHi}},
    {{kLo, kLo, kHi}, {kLo, kHi, kHi}},
}};

void appendCuboid(std::vector<glm::vec3>& out, const glm::vec3& mn, const glm::vec3& mx) {
    const std::array<glm::vec3, 8> c = {{
        {mn.x, mn.y, mn.z}, {mx.x, mn.y, mn.z}, {mx.x, mx.y, mn.z}, {mn.x, mx.y, mn.z},
        {mn.x, mn.y, mx.z}, {mx.x, mn.y, mx.z}, {mx.x, mx.y, mx.z}, {mn.x, mx.y, mx.z},
    }};
    constexpr std::array<int, kVertsPerCuboid> kIdx = {{
        0, 1, 2, 2, 3, 0, // -Z
        4, 6, 5, 6, 4, 7, // +Z
        0, 3, 7, 7, 4, 0, // -X
        1, 5, 6, 6, 2, 1, // +X
        0, 4, 5, 5, 1, 0, // -Y
        3, 2, 6, 6, 7, 3, // +Y
    }};
    for (const int i : kIdx) {
        out.push_back(c[static_cast<std::size_t>(i)]);
    }
}

[[nodiscard]] std::vector<glm::vec3> buildSelectionBoxTris() {
    std::vector<glm::vec3> verts;
    verts.reserve(kBoxTriVertCount);
    const glm::vec3 t{kEdgeHalfThickness};
    for (const auto& [a, b] : kBoxEdges) {
        appendCuboid(verts, glm::min(a, b) - t, glm::max(a, b) + t);
    }
    return verts;
}

struct CpuBranchVertex {
    glm::vec3 pos{};
    glm::vec3 normal{};
};

struct CpuFoliageVertex {
    glm::vec3 pos{};
    glm::vec2 uv{};
    glm::vec3 normal{}; // Flat per-face normal (axis-aligned in local space).
};

struct BranchMeshData {
    std::vector<CpuBranchVertex> vertices;
    std::vector<u32> indices;
};

struct FoliageMeshData {
    std::vector<CpuFoliageVertex> vertices;
    std::vector<u32> indices;
};

[[nodiscard]] BranchMeshData buildBranchUnitMesh() {
    BranchMeshData mesh;
    // Crisp 4-sided square voxel trunk/branch (radius 1 in XZ, height 0..1 in Y)
    // with flat per-face normals so branches match the stepped micro-voxel terrain.
    constexpr std::array<glm::vec3, 4> kBot = {{
        {-0.82f, 0.0f, -0.82f},
        { 0.82f, 0.0f, -0.82f},
        { 0.82f, 0.0f,  0.82f},
        {-0.82f, 0.0f,  0.82f},
    }};
    constexpr std::array<glm::vec3, 4> kTop = {{
        {-0.82f, 1.0f, -0.82f},
        { 0.82f, 1.0f, -0.82f},
        { 0.82f, 1.0f,  0.82f},
        {-0.82f, 1.0f,  0.82f},
    }};

    mesh.vertices.reserve(24U);
    mesh.indices.reserve(36U);

    auto appendFace = [&](const glm::vec3& a, const glm::vec3& b, const glm::vec3& c, const glm::vec3& d, const glm::vec3& n) {
        const u32 base = static_cast<u32>(mesh.vertices.size());
        mesh.vertices.push_back(CpuBranchVertex{a, n});
        mesh.vertices.push_back(CpuBranchVertex{b, n});
        mesh.vertices.push_back(CpuBranchVertex{c, n});
        mesh.vertices.push_back(CpuBranchVertex{d, n});
        mesh.indices.push_back(base + 0U);
        mesh.indices.push_back(base + 1U);
        mesh.indices.push_back(base + 2U);
        mesh.indices.push_back(base + 0U);
        mesh.indices.push_back(base + 2U);
        mesh.indices.push_back(base + 3U);
    };

    appendFace(kBot[1], kBot[0], kTop[0], kTop[1], { 0.0f, 0.0f, -1.0f}); // -Z
    appendFace(kBot[2], kBot[1], kTop[1], kTop[2], { 1.0f, 0.0f,  0.0f}); // +X
    appendFace(kBot[3], kBot[2], kTop[2], kTop[3], { 0.0f, 0.0f,  1.0f}); // +Z
    appendFace(kBot[0], kBot[3], kTop[3], kTop[0], {-1.0f, 0.0f,  0.0f}); // -X
    appendFace(kTop[0], kTop[3], kTop[2], kTop[1], { 0.0f, 1.0f,  0.0f}); // +Y cap
    appendFace(kBot[0], kBot[1], kBot[2], kBot[3], { 0.0f, -1.0f, 0.0f}); // -Y solid bottom cap (never hollow!)
    return mesh;
}

[[nodiscard]] FoliageMeshData buildFoliageCrossMesh() {
    FoliageMeshData mesh;
    mesh.vertices.reserve(12U);
    mesh.indices.reserve(18U);

    // 3 intersecting 2D foliage cards arranged at 0, 60, and 120 degrees around Y,
    // each gently tilted (~17 deg) so clusters read as full 3D leafy bushes from
    // side, 3/4, bottom-up, and top-down views alike.
    auto appendQuad = [&](const glm::vec3& botLeft,
                          const glm::vec3& botRight,
                          const glm::vec3& topRight,
                          const glm::vec3& topLeft) {
        const glm::vec3 normal = glm::normalize(glm::cross(botRight - botLeft, topLeft - botLeft));
        const u32 base = static_cast<u32>(mesh.vertices.size());
        mesh.vertices.push_back(CpuFoliageVertex{botLeft,  {0.0f, 1.0f}, normal});
        mesh.vertices.push_back(CpuFoliageVertex{botRight, {1.0f, 1.0f}, normal});
        mesh.vertices.push_back(CpuFoliageVertex{topRight, {1.0f, 0.0f}, normal});
        mesh.vertices.push_back(CpuFoliageVertex{topLeft,  {0.0f, 0.0f}, normal});
        mesh.indices.push_back(base + 0U);
        mesh.indices.push_back(base + 1U);
        mesh.indices.push_back(base + 2U);
        mesh.indices.push_back(base + 0U);
        mesh.indices.push_back(base + 2U);
        mesh.indices.push_back(base + 3U);
    };

    constexpr f32 kHalfW = 0.80f;
    constexpr f32 kHalfH = 0.74f;
    constexpr std::array<f32, 3> kYaws = {0.0f, 1.04719755f, 2.09439510f};
    constexpr std::array<f32, 3> kTilts = {0.29f, -0.31f, 0.27f};

    for (std::size_t p = 0; p < 3; ++p) {
        const f32 cy = std::cos(kYaws[p]);
        const f32 sy = std::sin(kYaws[p]);
        const f32 ct = std::cos(kTilts[p]);
        const f32 st = std::sin(kTilts[p]);

        const glm::vec3 rightAxis{cy * kHalfW, 0.0f, sy * kHalfW};
        const glm::vec3 upAxis{-sy * st * kHalfH, ct * kHalfH, cy * st * kHalfH};

        appendQuad(
            -rightAxis - upAxis,
             rightAxis - upAxis,
             rightAxis + upAxis,
            -rightAxis + upAxis);
    }

    return mesh;
}

// Crosshair in pixel units (scaled to NDC per frame): two 18x2 px rectangles.
constexpr f32 kCrossHalfLen = 9.0f;
constexpr f32 kCrossHalfThick = 1.0f;
constexpr std::array<glm::vec3, 12> kCrosshairTris = {{
    // Horizontal bar
    {-kCrossHalfLen, -kCrossHalfThick, 0.0f}, {kCrossHalfLen, -kCrossHalfThick, 0.0f}, {kCrossHalfLen, kCrossHalfThick, 0.0f},
    {kCrossHalfLen, kCrossHalfThick, 0.0f}, {-kCrossHalfLen, kCrossHalfThick, 0.0f}, {-kCrossHalfLen, -kCrossHalfThick, 0.0f},
    // Vertical bar
    {-kCrossHalfThick, -kCrossHalfLen, 0.0f}, {kCrossHalfThick, -kCrossHalfLen, 0.0f}, {kCrossHalfThick, kCrossHalfLen, 0.0f},
    {kCrossHalfThick, kCrossHalfLen, 0.0f}, {-kCrossHalfThick, kCrossHalfLen, 0.0f}, {-kCrossHalfThick, -kCrossHalfLen, 0.0f},
}};

struct MapQuadVertex {
    glm::vec3 pos;
    glm::vec2 uv;
};

constexpr std::array<MapQuadVertex, 6> kMapQuadVerts = {{
    {{-1.0f, -1.0f, 0.0f}, {0.0f, 0.0f}},
    {{ 1.0f, -1.0f, 0.0f}, {1.0f, 0.0f}},
    {{ 1.0f,  1.0f, 0.0f}, {1.0f, 1.0f}},
    {{ 1.0f,  1.0f, 0.0f}, {1.0f, 1.0f}},
    {{-1.0f,  1.0f, 0.0f}, {0.0f, 1.0f}},
    {{-1.0f, -1.0f, 0.0f}, {0.0f, 0.0f}},
}};

// Player marker arrow in pixel units pointing +Y (North)
constexpr std::array<glm::vec3, 6> kArrowTris = {{
    { 0.0f,  9.0f, 0.0f}, {-6.5f, -7.0f, 0.0f}, {0.0f, -3.5f, 0.0f},
    { 0.0f,  9.0f, 0.0f}, { 0.0f, -3.5f, 0.0f}, {6.5f, -7.0f, 0.0f},
}};

struct TextVertex {
    glm::vec2 posPx;
    glm::vec2 uv;
    glm::vec4 color;
};

constexpr std::size_t kMaxTextQuads = 4096;
constexpr std::size_t kMaxTextVerts = kMaxTextQuads * 6;

void appendTextQuad(
    std::vector<TextVertex>& verts,
    f32 x,
    f32 y,
    f32 w,
    f32 h,
    u8 glyph,
    const glm::vec4& color) {
    if (verts.size() + 6 > kMaxTextVerts) {
        return;
    }

    (void)glyph; // UI rectangles sample the solid cell in the font atlas.
    const i32 gx = (kUiFontSolidCell % kUiFontAtlasColumns) * kUiFontCellWidth;
    const i32 gy = (kUiFontSolidCell / kUiFontAtlasColumns) * kUiFontCellHeight;
    const f32 u0 = static_cast<f32>(gx + 2) / static_cast<f32>(kUiFontAtlasWidth);
    const f32 v0 = static_cast<f32>(gy + 2) / static_cast<f32>(kUiFontAtlasHeight);
    const f32 u1 = static_cast<f32>(gx + kUiFontCellWidth - 2) / static_cast<f32>(kUiFontAtlasWidth);
    const f32 v1 = static_cast<f32>(gy + kUiFontCellHeight - 2) / static_cast<f32>(kUiFontAtlasHeight);

    verts.push_back(TextVertex{{x, y}, {u0, v0}, color});
    verts.push_back(TextVertex{{x + w, y}, {u1, v0}, color});
    verts.push_back(TextVertex{{x + w, y + h}, {u1, v1}, color});
    verts.push_back(TextVertex{{x + w, y + h}, {u1, v1}, color});
    verts.push_back(TextVertex{{x, y + h}, {u0, v1}, color});
    verts.push_back(TextVertex{{x, y}, {u0, v0}, color});
}

void appendTextString(
    const UiFontAtlas& font,
    std::vector<TextVertex>& verts,
    f32 x,
    f32 y,
    f32 scale,
    std::string_view text,
    const glm::vec4& color) {
    const f32 unit = scale * (kUiFontLogicalSize / static_cast<f32>(kUiFontRasterHeight));
    const glm::vec4 shadowColor{0.0f, 0.0f, 0.0f, color.a * 0.75f};
    auto appendGlyph = [&](const UiGlyph& glyph, f32 left, f32 top, const glm::vec4& tint) {
        if (glyph.width <= 0 || glyph.height <= 0 || verts.size() + 6 > kMaxTextVerts) return;
        const f32 x0 = left + glyph.xOffset * unit;
        const f32 y0 = top + glyph.yOffset * unit;
        const f32 x1 = x0 + static_cast<f32>(glyph.width) * unit;
        const f32 y1 = y0 + static_cast<f32>(glyph.height) * unit;
        const f32 u0 = static_cast<f32>(glyph.x) / static_cast<f32>(kUiFontAtlasWidth);
        const f32 v0 = static_cast<f32>(glyph.y) / static_cast<f32>(kUiFontAtlasHeight);
        const f32 u1 = static_cast<f32>(glyph.x + glyph.width) / static_cast<f32>(kUiFontAtlasWidth);
        const f32 v1 = static_cast<f32>(glyph.y + glyph.height) / static_cast<f32>(kUiFontAtlasHeight);
        verts.push_back(TextVertex{{x0, y0}, {u0, v0}, tint});
        verts.push_back(TextVertex{{x1, y0}, {u1, v0}, tint});
        verts.push_back(TextVertex{{x1, y1}, {u1, v1}, tint});
        verts.push_back(TextVertex{{x1, y1}, {u1, v1}, tint});
        verts.push_back(TextVertex{{x0, y1}, {u0, v1}, tint});
        verts.push_back(TextVertex{{x0, y0}, {u0, v0}, tint});
    };
    const f32 baseline = y + font.ascent * unit;
    for (const UiGlyphPlacement& placement : font.shape(text).glyphs) {
        if (placement.index >= font.glyphs.size()) continue;
        const UiGlyph& glyph = font.glyphs[placement.index];
        const f32 gx = x + placement.x * unit;
        const f32 gy = baseline + placement.y * unit;
        appendGlyph(glyph, gx + scale * 0.45f, gy + scale * 0.45f, shadowColor);
        appendGlyph(glyph, gx, gy, color);
    }
}

[[nodiscard]] glm::vec3 hotbarSwatchColor(BlockId id) noexcept {
    switch (baseBlock(id)) {
        case BlockId::Grass:      return {0.32f, 0.68f, 0.26f};
        case BlockId::Dirt:       return {0.49f, 0.35f, 0.22f};
        case BlockId::Stone:      return {0.52f, 0.54f, 0.58f};
        case BlockId::Sand:       return {0.86f, 0.80f, 0.56f};
        case BlockId::Water:      return {0.18f, 0.48f, 0.78f};
        case BlockId::Wood:       return {0.46f, 0.31f, 0.18f};
        case BlockId::Leaves:     return {0.20f, 0.52f, 0.20f};
        case BlockId::Snow:       return {0.92f, 0.95f, 0.98f};
        case BlockId::LampWarm:   return {1.00f, 0.78f, 0.38f};
        case BlockId::LampBlue:   return {0.35f, 0.82f, 1.00f};
        case BlockId::LampGreen:  return {0.35f, 1.00f, 0.48f};
        case BlockId::LampPurple: return {0.86f, 0.42f, 1.00f};
        case BlockId::LampRed:    return {1.00f, 0.34f, 0.32f};
        case BlockId::DeepStone:  return {0.30f, 0.32f, 0.37f};
        case BlockId::Gravel:     return {0.57f, 0.55f, 0.52f};
        case BlockId::Ice:        return {0.66f, 0.86f, 0.96f};
        case BlockId::Bedrock:    return {0.14f, 0.14f, 0.17f};
        case BlockId::MineShaft:  return {0.95f, 0.72f, 0.25f};
        case BlockId::OreCopper:  return {0.76f, 0.44f, 0.24f};
        case BlockId::OreIron:    return {0.78f, 0.72f, 0.66f};
        case BlockId::OreCoal:    return {0.18f, 0.19f, 0.22f};
        case BlockId::OreTin:     return {0.64f, 0.67f, 0.70f};
        case BlockId::OreSilver:  return {0.83f, 0.88f, 0.94f};
        case BlockId::OreGold:    return {0.94f, 0.78f, 0.26f};
        case BlockId::Clay:        return {0.62f, 0.47f, 0.38f};
        case BlockId::Charcoal:    return {0.12f, 0.11f, 0.11f};
        case BlockId::Farmland:    return {0.36f, 0.24f, 0.14f};
        case BlockId::FarmlandWet: return {0.20f, 0.13f, 0.08f};
        case BlockId::Air:        return {0.0f, 0.0f, 0.0f};
    }
    return {1.0f, 0.0f, 1.0f};
}

struct EntityVertex {
    glm::vec3 pos;
    glm::vec3 normal;
};

[[nodiscard]] glm::mat4 playerDetailModel(const glm::mat4& joint, const RigDetail& detail) {
    glm::mat4 m=glm::translate(joint,detail.offset);
    m=glm::rotate(m,glm::radians(detail.rotation.z),glm::vec3{0,0,1});
    m=glm::rotate(m,glm::radians(detail.rotation.y),glm::vec3{0,1,0});
    m=glm::rotate(m,glm::radians(detail.rotation.x),glm::vec3{1,0,0});
    m=glm::translate(m,glm::vec3{0,-detail.size.y*.5f,0});
    return glm::scale(m,detail.size);
}

// Unit cube with feet centered at (0, 0, 0), spanning X,Z in [-0.5, 0.5] and Y in [0, 1] (CCW)
constexpr std::array<EntityVertex, 36> kUnitCubeVerts = {{
    // +X
    {{ 0.5f, 0.0f,  0.5f}, { 1, 0, 0}}, {{ 0.5f, 0.0f, -0.5f}, { 1, 0, 0}}, {{ 0.5f, 1.0f, -0.5f}, { 1, 0, 0}},
    {{ 0.5f, 1.0f, -0.5f}, { 1, 0, 0}}, {{ 0.5f, 1.0f,  0.5f}, { 1, 0, 0}}, {{ 0.5f, 0.0f,  0.5f}, { 1, 0, 0}},
    // -X
    {{-0.5f, 0.0f, -0.5f}, {-1, 0, 0}}, {{-0.5f, 0.0f,  0.5f}, {-1, 0, 0}}, {{-0.5f, 1.0f,  0.5f}, {-1, 0, 0}},
    {{-0.5f, 1.0f,  0.5f}, {-1, 0, 0}}, {{-0.5f, 1.0f, -0.5f}, {-1, 0, 0}}, {{-0.5f, 0.0f, -0.5f}, {-1, 0, 0}},
    // +Y
    {{-0.5f, 1.0f,  0.5f}, { 0, 1, 0}}, {{ 0.5f, 1.0f,  0.5f}, { 0, 1, 0}}, {{ 0.5f, 1.0f, -0.5f}, { 0, 1, 0}},
    {{ 0.5f, 1.0f, -0.5f}, { 0, 1, 0}}, {{-0.5f, 1.0f, -0.5f}, { 0, 1, 0}}, {{-0.5f, 1.0f,  0.5f}, { 0, 1, 0}},
    // -Y
    {{-0.5f, 0.0f, -0.5f}, { 0,-1, 0}}, {{ 0.5f, 0.0f, -0.5f}, { 0,-1, 0}}, {{ 0.5f, 0.0f,  0.5f}, { 0,-1, 0}},
    {{ 0.5f, 0.0f,  0.5f}, { 0,-1, 0}}, {{-0.5f, 0.0f,  0.5f}, { 0,-1, 0}}, {{-0.5f, 0.0f, -0.5f}, { 0,-1, 0}},
    // +Z
    {{-0.5f, 0.0f,  0.5f}, { 0, 0, 1}}, {{ 0.5f, 0.0f,  0.5f}, { 0, 0, 1}}, {{ 0.5f, 1.0f,  0.5f}, { 0, 0, 1}},
    {{ 0.5f, 1.0f,  0.5f}, { 0, 0, 1}}, {{-0.5f, 1.0f,  0.5f}, { 0, 0, 1}}, {{-0.5f, 0.0f,  0.5f}, { 0, 0, 1}},
    // -Z
    {{ 0.5f, 0.0f, -0.5f}, { 0, 0,-1}}, {{-0.5f, 0.0f, -0.5f}, { 0, 0,-1}}, {{-0.5f, 1.0f, -0.5f}, { 0, 0,-1}},
    {{-0.5f, 1.0f, -0.5f}, { 0, 0,-1}}, {{ 0.5f, 1.0f, -0.5f}, { 0, 0,-1}}, {{ 0.5f, 0.0f, -0.5f}, { 0, 0,-1}},
}};

void uploadEntityCubeMesh(gl::VertexArray& vao, gl::Buffer& vbo) {
    vao = gl::createVertexArray();
    vbo = gl::createBuffer();

    const auto bytes = static_cast<GLsizeiptr>(kUnitCubeVerts.size() * sizeof(EntityVertex));
    glNamedBufferStorage(vbo.id(), bytes, kUnitCubeVerts.data(), 0);

    glVertexArrayVertexBuffer(
        vao.id(), 0, vbo.id(), 0, static_cast<GLsizei>(sizeof(EntityVertex)));
    glEnableVertexArrayAttrib(vao.id(), 0);
    glVertexArrayAttribFormat(vao.id(), 0, 3, GL_FLOAT, GL_FALSE, 0);
    glVertexArrayAttribBinding(vao.id(), 0, 0);

    glEnableVertexArrayAttrib(vao.id(), 1);
    glVertexArrayAttribFormat(
        vao.id(), 1, 3, GL_FLOAT, GL_FALSE, static_cast<GLuint>(sizeof(glm::vec3)));
    glVertexArrayAttribBinding(vao.id(), 1, 0);
}

void uploadEntityVertList(
    gl::VertexArray& vao,
    gl::Buffer& vbo,
    u32& outCount,
    const std::vector<EntityVertex>& verts) {
    vao = gl::createVertexArray();
    vbo = gl::createBuffer();

    const auto bytes = static_cast<GLsizeiptr>(verts.size() * sizeof(EntityVertex));
    glNamedBufferStorage(vbo.id(), bytes, verts.data(), 0);

    glVertexArrayVertexBuffer(
        vao.id(), 0, vbo.id(), 0, static_cast<GLsizei>(sizeof(EntityVertex)));
    glEnableVertexArrayAttrib(vao.id(), 0);
    glVertexArrayAttribFormat(vao.id(), 0, 3, GL_FLOAT, GL_FALSE, 0);
    glVertexArrayAttribBinding(vao.id(), 0, 0);

    glEnableVertexArrayAttrib(vao.id(), 1);
    glVertexArrayAttribFormat(
        vao.id(), 1, 3, GL_FLOAT, GL_FALSE, static_cast<GLuint>(sizeof(glm::vec3)));
    glVertexArrayAttribBinding(vao.id(), 1, 0);

    outCount = static_cast<u32>(verts.size());
}

void appendEntityQuad(
    std::vector<EntityVertex>& out,
    const glm::vec3& a,
    const glm::vec3& b,
    const glm::vec3& c,
    const glm::vec3& d) {
    const glm::vec3 e1 = b - a;
    const glm::vec3 e2 = c - a;
    const glm::vec3 nRaw = glm::cross(e1, e2);
    const f32 len = glm::length(nRaw);
    const glm::vec3 n = (len > 1e-6f) ? (nRaw / len) : glm::vec3{0.0f, 1.0f, 0.0f};
    out.push_back(EntityVertex{a, n});
    out.push_back(EntityVertex{b, n});
    out.push_back(EntityVertex{c, n});
    out.push_back(EntityVertex{c, n});
    out.push_back(EntityVertex{d, n});
    out.push_back(EntityVertex{a, n});
}

// Beveled, extruded convex profiles for the first-person tool models.
void appendToolProfile(std::vector<EntityVertex>& out, std::vector<glm::vec2> points,
    f32 thickness, f32 inset, f32 z = 0.0f) {
    f32 area = 0.0f;
    glm::vec2 center{0.0f};
    for (std::size_t i = 0; i < points.size(); ++i) {
        const auto a = points[i];
        const auto b = points[(i + 1U) % points.size()];
        area += a.x * b.y - b.x * a.y;
        center += a;
    }
    center /= static_cast<f32>(points.size());
    if (area < 0.0f) std::reverse(points.begin(), points.end());
    const auto at = [](glm::vec2 p, f32 depth) { return glm::vec3{p.x, p.y, depth}; };
    const f32 front = z + thickness * 0.5f, back = z - thickness * 0.5f;
    const f32 bevel = thickness * 0.20f;
    for (std::size_t i = 0; i < points.size(); ++i) {
        const std::size_t j = (i + 1U) % points.size();
        const glm::vec2 a = points[i], b = points[j];
        const glm::vec2 ai = center + (a - center) * inset, bi = center + (b - center) * inset;
        appendEntityQuad(out, at(a, front - bevel), at(b, front - bevel), at(bi, front), at(ai, front));
        appendEntityQuad(out, at(b, back + bevel), at(a, back + bevel), at(ai, back), at(bi, back));
        appendEntityQuad(out, at(a, front - bevel), at(a, back + bevel), at(b, back + bevel), at(b, front - bevel));
    }
    for (std::size_t i = 1; i + 1U < points.size(); ++i) {
        const auto inner = [&](std::size_t j) { return center + (points[j] - center) * inset; };
        for (const std::size_t j : {std::size_t{0}, i, i + 1U}) out.push_back({at(inner(j), front), {0, 0, 1}});
        for (const std::size_t j : {std::size_t{0}, i + 1U, i}) out.push_back({at(inner(j), back), {0, 0, -1}});
    }
}

[[nodiscard]] std::array<std::vector<EntityVertex>, 5> makeToolModel(ToolType tool) {
    std::array<std::vector<EntityVertex>, 5> parts;
    const auto profile = [&](std::size_t material, std::initializer_list<glm::vec2> outline, f32 depth, f32 inset = 0.88f, f32 z = 0.0f) {
        appendToolProfile(parts[material], std::vector<glm::vec2>(outline), depth, inset, z);
    };
    const f32 top = tool == ToolType::Chisel ? 0.43f : (tool == ToolType::Shovel ? 0.61f : 0.66f);
    const f32 width = tool == ToolType::Chisel ? 0.055f : 0.035f;
    profile(0, {{-width, 0}, {width * 1.15f, 0}, {width, top}, {-width * 0.8f, top}}, width * 1.8f);
    profile(1, {{-width, 0.07f}, {width, 0.07f}, {width, 0.23f}, {-width, 0.23f}}, width * 1.9f);
    for (const f32 y : {0.09f, 0.15f, 0.21f}) {
        profile(4, {{-width, y}, {width, y}, {width, y + 0.012f}, {-width, y + 0.012f}}, width * 2.0f);
    }
    if (tool == ToolType::Axe) {
        profile(2, {{-0.10f, 0.54f}, {0.08f, 0.51f}, {0.15f, 0.67f}, {-0.10f, 0.69f}}, 0.14f);
        profile(2, {{0.02f, 0.52f}, {0.22f, 0.42f}, {0.29f, 0.57f}, {0.24f, 0.73f}, {0.07f, 0.68f}}, 0.10f);
        profile(3, {{0.20f, 0.43f}, {0.26f, 0.46f}, {0.32f, 0.58f}, {0.27f, 0.73f}, {0.23f, 0.72f}}, 0.045f);
    } else if (tool == ToolType::Pickaxe) {
        profile(2, {{-0.12f, 0.55f}, {0.12f, 0.55f}, {0.10f, 0.70f}, {-0.10f, 0.70f}}, 0.14f);
        for (const f32 s : {-1.0f, 1.0f}) {
            profile(2, {{s * 0.06f, 0.56f}, {s * 0.25f, 0.52f}, {s * 0.30f, 0.61f}, {s * 0.07f, 0.69f}}, 0.105f);
            profile(3, {{s * 0.23f, 0.53f}, {s * 0.34f, 0.43f}, {s * 0.30f, 0.62f}}, 0.07f);
        }
    } else if (tool == ToolType::Shovel) {
        profile(2, {{-0.10f, 0.52f}, {0.10f, 0.52f}, {0.17f, 0.75f}, {0.10f, 0.84f}, {-0.10f, 0.84f}, {-0.17f, 0.75f}}, 0.06f);
        profile(3, {{-0.10f, 0.80f}, {0.10f, 0.80f}, {0.07f, 0.88f}, {-0.07f, 0.88f}}, 0.035f);
        profile(3, {{-0.025f, 0.53f}, {0.025f, 0.53f}, {0.018f, 0.77f}, {-0.018f, 0.77f}}, 0.018f, 0.88f, 0.034f);
    } else {
        profile(4, {{-0.064f, 0.37f}, {0.064f, 0.37f}, {0.064f, 0.44f}, {-0.064f, 0.44f}}, 0.115f);
        profile(2, {{-0.037f, 0.42f}, {0.037f, 0.42f}, {0.042f, 0.65f}, {-0.042f, 0.65f}}, 0.055f);
        profile(3, {{-0.042f, 0.62f}, {0.042f, 0.62f}, {0.06f, 0.71f}, {-0.06f, 0.71f}}, 0.026f);
    }
    return parts;
}

[[nodiscard]] std::vector<EntityVertex> buildBoxPieceVerts(
    f32 minX, f32 maxX, f32 minY, f32 maxY, f32 minZ, f32 maxZ) {
    std::vector<EntityVertex> out;
    out.reserve(36);
    const glm::vec3 p000{minX, minY, minZ};
    const glm::vec3 p100{maxX, minY, minZ};
    const glm::vec3 p110{maxX, maxY, minZ};
    const glm::vec3 p010{minX, maxY, minZ};
    const glm::vec3 p001{minX, minY, maxZ};
    const glm::vec3 p101{maxX, minY, maxZ};
    const glm::vec3 p111{maxX, maxY, maxZ};
    const glm::vec3 p011{minX, maxY, maxZ};

    appendEntityQuad(out, p101, p100, p110, p111); // +X
    appendEntityQuad(out, p000, p001, p011, p010); // -X
    appendEntityQuad(out, p011, p111, p110, p010); // +Y
    appendEntityQuad(out, p000, p100, p101, p001); // -Y
    appendEntityQuad(out, p001, p101, p111, p011); // +Z
    appendEntityQuad(out, p100, p000, p010, p110); // -Z
    return out;
}

[[nodiscard]] std::vector<EntityVertex> buildSlopedPieceVerts(f32 halfSpan, f32 rise, f32 thick) {
    std::vector<EntityVertex> out;
    out.reserve(36);
    const f32 halfT = thick * 0.5f;
    // Slope rises linearly along +Z from y=0 at z=-halfSpan to y=rise at z=+halfSpan
    const glm::vec3 b00{-halfSpan, -halfT, -halfSpan};
    const glm::vec3 b10{ halfSpan, -halfT, -halfSpan};
    const glm::vec3 b11{ halfSpan, rise - halfT,  halfSpan};
    const glm::vec3 b01{-halfSpan, rise - halfT,  halfSpan};
    const glm::vec3 t00{-halfSpan,  halfT, -halfSpan};
    const glm::vec3 t10{ halfSpan,  halfT, -halfSpan};
    const glm::vec3 t11{ halfSpan, rise + halfT,  halfSpan};
    const glm::vec3 t01{-halfSpan, rise + halfT,  halfSpan};

    appendEntityQuad(out, t01, t11, t10, t00); // Top slope (+Y)
    appendEntityQuad(out, b00, b10, b11, b01); // Bottom slope (-Y)
    appendEntityQuad(out, b10, b11, t11, t10); // +X side
    appendEntityQuad(out, b01, b00, t00, t01); // -X side
    appendEntityQuad(out, b01, b11, t11, t01); // High edge (+Z)
    appendEntityQuad(out, b10, b00, t00, t10); // Low edge (-Z)
    return out;
}

[[nodiscard]] glm::vec3 buildPieceColor(BuildPieceType type, BuildMaterial material = BuildMaterial::Wood) noexcept {
    if (material == BuildMaterial::Stone) {
        switch (type) {
            case BuildPieceType::Floor:      return {0.57f, 0.58f, 0.60f};
            case BuildPieceType::Wall:       return {0.49f, 0.51f, 0.54f};
            case BuildPieceType::Ramp:       return {0.54f, 0.55f, 0.58f};
            case BuildPieceType::Roof:       return {0.44f, 0.46f, 0.49f};
            case BuildPieceType::Pillar:     return {0.46f, 0.47f, 0.50f};
            case BuildPieceType::DoorWall:   return {0.52f, 0.53f, 0.56f};
            case BuildPieceType::WindowWall: return {0.50f, 0.52f, 0.55f};
            case BuildPieceType::Beam:       return {0.46f, 0.47f, 0.50f};
        }
        return {0.52f, 0.53f, 0.56f};
    }
    if (material == BuildMaterial::Dirt) {
        switch (type) {
            case BuildPieceType::Floor:      return {0.48f, 0.34f, 0.21f};
            case BuildPieceType::Wall:       return {0.42f, 0.29f, 0.18f};
            case BuildPieceType::Ramp:       return {0.52f, 0.37f, 0.23f};
            case BuildPieceType::Roof:       return {0.38f, 0.26f, 0.16f};
            case BuildPieceType::Pillar:     return {0.36f, 0.25f, 0.15f};
            case BuildPieceType::DoorWall:   return {0.44f, 0.31f, 0.19f};
            case BuildPieceType::WindowWall: return {0.43f, 0.30f, 0.18f};
            case BuildPieceType::Beam:       return {0.36f, 0.25f, 0.15f};
        }
        return {0.45f, 0.32f, 0.20f};
    }
    switch (type) {
        case BuildPieceType::Floor:      return {0.66f, 0.46f, 0.27f};
        case BuildPieceType::Wall:       return {0.58f, 0.39f, 0.22f};
        case BuildPieceType::Ramp:       return {0.72f, 0.51f, 0.30f};
        case BuildPieceType::Roof:       return {0.50f, 0.32f, 0.19f};
        case BuildPieceType::Pillar:     return {0.46f, 0.30f, 0.16f};
        case BuildPieceType::DoorWall:   return {0.60f, 0.41f, 0.23f};
        case BuildPieceType::WindowWall: return {0.59f, 0.40f, 0.23f};
        case BuildPieceType::Beam:       return {0.46f, 0.30f, 0.16f};
    }
    return {0.62f, 0.43f, 0.25f};
}

[[nodiscard]] f32 lightLevelToFloat(u8 level) noexcept {
    return std::pow(static_cast<f32>(level) / 15.0f, 1.45f);
}

constexpr std::size_t kMaxPathVerts = 2048;

void appendRibbonSegment(
    std::vector<glm::vec3>& out,
    const glm::vec3& a,
    const glm::vec3& b,
    f32 halfWidth) {
    if (out.size() + 6 > kMaxPathVerts) {
        return;
    }
    glm::vec3 seg = b - a;
    glm::vec3 side{-seg.z, 0.0f, seg.x};
    const f32 sideLen = glm::length(side);
    if (sideLen <= 1e-5f) {
        side = glm::vec3{halfWidth, 0.0f, 0.0f};
    } else {
        side = (side / sideLen) * halfWidth;
    }

    const glm::vec3 a0 = a - side;
    const glm::vec3 a1 = a + side;
    const glm::vec3 b0 = b - side;
    const glm::vec3 b1 = b + side;

    out.push_back(a0);
    out.push_back(a1);
    out.push_back(b1);
    out.push_back(b1);
    out.push_back(b0);
    out.push_back(a0);
}

void appendTargetMarker(std::vector<glm::vec3>& out, const glm::vec3& center, f32 radius) {
    if (out.size() + 6 > kMaxPathVerts) {
        return;
    }
    const glm::vec3 p0 = center + glm::vec3{-radius, 0.02f, -radius};
    const glm::vec3 p1 = center + glm::vec3{ radius, 0.02f, -radius};
    const glm::vec3 p2 = center + glm::vec3{ radius, 0.02f,  radius};
    const glm::vec3 p3 = center + glm::vec3{-radius, 0.02f,  radius};
    out.push_back(p0);
    out.push_back(p1);
    out.push_back(p2);
    out.push_back(p2);
    out.push_back(p3);
    out.push_back(p0);
}

void uploadMapQuadMesh(gl::VertexArray& vao, gl::Buffer& vbo) {
    vao = gl::createVertexArray();
    vbo = gl::createBuffer();

    const auto bytes = static_cast<GLsizeiptr>(kMapQuadVerts.size() * sizeof(MapQuadVertex));
    glNamedBufferStorage(vbo.id(), bytes, kMapQuadVerts.data(), 0);

    glVertexArrayVertexBuffer(
        vao.id(), 0, vbo.id(), 0, static_cast<GLsizei>(sizeof(MapQuadVertex)));
    glEnableVertexArrayAttrib(vao.id(), 0);
    glVertexArrayAttribFormat(vao.id(), 0, 3, GL_FLOAT, GL_FALSE, 0);
    glVertexArrayAttribBinding(vao.id(), 0, 0);

    glEnableVertexArrayAttrib(vao.id(), 1);
    glVertexArrayAttribFormat(
        vao.id(), 1, 2, GL_FLOAT, GL_FALSE, static_cast<GLuint>(sizeof(glm::vec3)));
    glVertexArrayAttribBinding(vao.id(), 1, 0);
}

void uploadOverlayMesh(
    gl::VertexArray& vao,
    gl::Buffer& vbo,
    const glm::vec3* verts,
    std::size_t count) {
    vao = gl::createVertexArray();
    vbo = gl::createBuffer();

    const auto bytes = static_cast<GLsizeiptr>(count * sizeof(glm::vec3));
    glNamedBufferStorage(vbo.id(), bytes, verts, 0);

    glVertexArrayVertexBuffer(vao.id(), 0, vbo.id(), 0, static_cast<GLsizei>(sizeof(glm::vec3)));
    glEnableVertexArrayAttrib(vao.id(), 0);
    glVertexArrayAttribFormat(vao.id(), 0, 3, GL_FLOAT, GL_FALSE, 0);
    glVertexArrayAttribBinding(vao.id(), 0, 0);
}

} // namespace

void Renderer::uploadSubMesh(
    GpuSubMesh& out,
    const std::vector<PackedVoxelVertex>& vertices,
    const std::vector<u32>& indices) {
    if (indices.empty()) {
        return;
    }

    out.vao = gl::createVertexArray();
    out.vbo = gl::createBuffer();
    out.ebo = gl::createBuffer();

    const auto vertexBytes = static_cast<GLsizeiptr>(vertices.size() * sizeof(PackedVoxelVertex));
    const auto indexBytes = static_cast<GLsizeiptr>(indices.size() * sizeof(u32));

    glNamedBufferStorage(out.vbo.id(), vertexBytes, vertices.data(), 0);
    glNamedBufferStorage(out.ebo.id(), indexBytes, indices.data(), 0);

    glVertexArrayVertexBuffer(
        out.vao.id(), 0, out.vbo.id(), 0, static_cast<GLsizei>(sizeof(PackedVoxelVertex)));
    glVertexArrayElementBuffer(out.vao.id(), out.ebo.id());

    glEnableVertexArrayAttrib(out.vao.id(), 0);
    glVertexArrayAttribIFormat(out.vao.id(), 0, 2, GL_UNSIGNED_INT, 0);
    glVertexArrayAttribBinding(out.vao.id(), 0, 0);

    out.indexCount = static_cast<u32>(indices.size());
}

void Renderer::uploadTerrainSubMesh(
    GpuSubMesh& out,
    const std::vector<TerrainVertex>& vertices,
    const std::vector<u32>& indices) {
    if (indices.empty()) {
        return;
    }

    out.vao = gl::createVertexArray();
    out.vbo = gl::createBuffer();
    out.ebo = gl::createBuffer();

    const auto vertexBytes = static_cast<GLsizeiptr>(vertices.size() * sizeof(TerrainVertex));
    const auto indexBytes = static_cast<GLsizeiptr>(indices.size() * sizeof(u32));

    glNamedBufferStorage(out.vbo.id(), vertexBytes, vertices.data(), 0);
    glNamedBufferStorage(out.ebo.id(), indexBytes, indices.data(), 0);

    glVertexArrayVertexBuffer(
        out.vao.id(), 0, out.vbo.id(), 0, static_cast<GLsizei>(sizeof(TerrainVertex)));
    glVertexArrayElementBuffer(out.vao.id(), out.ebo.id());

    glEnableVertexArrayAttrib(out.vao.id(), 0);
    glVertexArrayAttribFormat(out.vao.id(), 0, 3, GL_FLOAT, GL_FALSE, static_cast<GLuint>(offsetof(TerrainVertex, position)));
    glVertexArrayAttribBinding(out.vao.id(), 0, 0);

    glEnableVertexArrayAttrib(out.vao.id(), 1);
    glVertexArrayAttribFormat(out.vao.id(), 1, 3, GL_FLOAT, GL_FALSE, static_cast<GLuint>(offsetof(TerrainVertex, normal)));
    glVertexArrayAttribBinding(out.vao.id(), 1, 0);

    glEnableVertexArrayAttrib(out.vao.id(), 2);
    glVertexArrayAttribFormat(out.vao.id(), 2, 1, GL_FLOAT, GL_FALSE, static_cast<GLuint>(offsetof(TerrainVertex, paintDirt)));
    glVertexArrayAttribBinding(out.vao.id(), 2, 0);

    glEnableVertexArrayAttrib(out.vao.id(), 3);
    glVertexArrayAttribFormat(out.vao.id(), 3, 1, GL_FLOAT, GL_FALSE, static_cast<GLuint>(offsetof(TerrainVertex, waterDepth)));
    glVertexArrayAttribBinding(out.vao.id(), 3, 0);

    glEnableVertexArrayAttrib(out.vao.id(), 4);
    glVertexArrayAttribFormat(out.vao.id(), 4, 2, GL_FLOAT, GL_FALSE, static_cast<GLuint>(offsetof(TerrainVertex, flowVel)));
    glVertexArrayAttribBinding(out.vao.id(), 4, 0);

    glEnableVertexArrayAttrib(out.vao.id(), 5);
    glVertexArrayAttribFormat(out.vao.id(), 5, 2, GL_FLOAT, GL_FALSE, static_cast<GLuint>(offsetof(TerrainVertex, climate)));
    glVertexArrayAttribBinding(out.vao.id(), 5, 0);

    out.indexCount = static_cast<u32>(indices.size());
}

gl::Texture Renderer::buildFoliageArray() const {
    ensureMockFoliageTexturesExist(foliageTextureDir_);

    const RgbaImage oak = loadRgbaImage(foliageTextureDir_ / "foliage_oak.png");
    const RgbaImage pine = loadRgbaImage(foliageTextureDir_ / "foliage_pine.png");
    if (oak.width <= 0 || pine.width <= 0 || oak.width != pine.width ||
        oak.height != pine.height) {
        throw std::runtime_error(
            "foliage_oak.png and foliage_pine.png must have identical non-zero dimensions");
    }

    i32 levels = 1;
    const i32 maxDim = std::max(oak.width, oak.height);
    while ((1 << levels) < maxDim) {
        ++levels;
    }

    gl::Texture texture = gl::createTexture(GL_TEXTURE_2D_ARRAY);
    glTextureStorage3D(
        texture.id(),
        levels,
        GL_RGBA8,
        static_cast<GLsizei>(oak.width),
        static_cast<GLsizei>(oak.height),
        2);

    const GLsizei w = static_cast<GLsizei>(oak.width);
    const GLsizei h = static_cast<GLsizei>(oak.height);
    glPixelStorei(GL_UNPACK_ALIGNMENT, 1);
    glTextureSubImage3D(
        texture.id(), 0, 0, 0, 0, w, h, 1, GL_RGBA, GL_UNSIGNED_BYTE, oak.pixels.data());
    glTextureSubImage3D(
        texture.id(), 0, 0, 0, 1, w, h, 1, GL_RGBA, GL_UNSIGNED_BYTE, pine.pixels.data());
    glPixelStorei(GL_UNPACK_ALIGNMENT, 4);
    glGenerateTextureMipmap(texture.id());

    // Smooth painterly filtering (RGB edges are dilated in loadRgbaImage so zero dark halos).
    glTextureParameteri(texture.id(), GL_TEXTURE_MIN_FILTER, GL_LINEAR_MIPMAP_LINEAR);
    glTextureParameteri(texture.id(), GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    glTextureParameteri(texture.id(), GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
    glTextureParameteri(texture.id(), GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
    return texture;
}

Renderer::Renderer(
    const std::filesystem::path& shaderDir,
    const std::filesystem::path& textureDir)
    : voxelProgram_(gl::loadShaderProgram(
          shaderDir / "voxel.vert",
          shaderDir / "voxel.frag")),
      overlayProgram_(gl::loadShaderProgram(
          shaderDir / "overlay.vert",
          shaderDir / "overlay.frag")),
      mapProgram_(gl::loadShaderProgram(
          shaderDir / "map.vert",
          shaderDir / "map.frag")),
      textProgram_(gl::loadShaderProgram(
          shaderDir / "text.vert",
          shaderDir / "text.frag")),
      entityProgram_(gl::loadShaderProgram(
          shaderDir / "entity.vert",
          shaderDir / "entity.frag")),
      skyProgram_(gl::loadShaderProgram(shaderDir / "sky.vert", shaderDir / "sky.frag")),
      skyVao_(gl::createVertexArray()),
      terrainProgram_(gl::loadShaderProgram(
          shaderDir / "terrain.vert",
          shaderDir / "terrain.frag")),
      shadowTerrainProgram_(gl::loadShaderProgram(
          shaderDir / "shadow_terrain.vert",
          shaderDir / "shadow.frag")),
      riverProgram_(gl::loadShaderProgram(
          shaderDir / "river.vert",
          shaderDir / "river.frag")),
      foliageTextureDir_(textureDir),
      foliageArray_(buildFoliageArray()),
      treeProgram_(gl::loadShaderProgram(
          shaderDir / "tree.vert",
          shaderDir / "tree.frag")),
      shadowProgram_(gl::loadShaderProgram(
          shaderDir / "shadow.vert",
          shaderDir / "shadow.frag")),
      shadowTreeProgram_(gl::loadShaderProgram(
          shaderDir / "shadow_tree.vert",
          shaderDir / "shadow_tree.frag")),
      animalProgram_(gl::loadShaderProgram(
          shaderDir / "animal.vert",
          shaderDir / "animal.frag")),
      clayProgram_(gl::loadShaderProgram(
          shaderDir / "clay.vert",
          shaderDir / "clay.frag")),
      planetProgram_(gl::loadShaderProgram(
          shaderDir / "planet.vert",
          shaderDir / "planet.frag")),
      planetSurfaceProgram_(gl::loadShaderProgram(
          shaderDir / "planet_surface.vert",
          shaderDir / "planet_surface.frag")) {
    locViewProj_ = glGetUniformLocation(voxelProgram_.id(), "u_ViewProj");
    locChunkOrigin_ = glGetUniformLocation(voxelProgram_.id(), "u_ChunkOrigin");
    locCameraPos_ = glGetUniformLocation(voxelProgram_.id(), "u_CameraPos");
    locSkyColor_ = glGetUniformLocation(voxelProgram_.id(), "u_SkyColor");
    locSunDir_ = glGetUniformLocation(voxelProgram_.id(), "u_SunDir");
    locSunIntensity_ = glGetUniformLocation(voxelProgram_.id(), "u_SunIntensity");
    locFogStart_ = glGetUniformLocation(voxelProgram_.id(), "u_FogStart");
    locFogEnd_ = glGetUniformLocation(voxelProgram_.id(), "u_FogEnd");
    locAlpha_ = glGetUniformLocation(voxelProgram_.id(), "u_Alpha");
    locVoxelLightSpace_ = glGetUniformLocation(voxelProgram_.id(), "u_LightSpace");
    locVoxelShadowsEnabled_ = glGetUniformLocation(voxelProgram_.id(), "u_ShadowsEnabled");
    const GLint locVoxelShadowMap = glGetUniformLocation(voxelProgram_.id(), "u_ShadowMap");
    if (locVoxelShadowMap >= 0) {
        glProgramUniform1i(voxelProgram_.id(), locVoxelShadowMap, 1);
    }

    if (locViewProj_ < 0 || locChunkOrigin_ < 0 || locCameraPos_ < 0 || locSkyColor_ < 0 ||
        locSunDir_ < 0 || locSunIntensity_ < 0 || locFogStart_ < 0 || locFogEnd_ < 0 ||
        locAlpha_ < 0 || locVoxelLightSpace_ < 0 || locVoxelShadowsEnabled_ < 0) {
        throw std::runtime_error("Missing required uniform in voxel shader program");
    }

    locOverlayMvp_ = glGetUniformLocation(overlayProgram_.id(), "u_Mvp");
    locOverlayColor_ = glGetUniformLocation(overlayProgram_.id(), "u_Color");
    if (locOverlayMvp_ < 0 || locOverlayColor_ < 0) {
        throw std::runtime_error("Missing required uniform in overlay shader program");
    }

    locMapMvp_ = glGetUniformLocation(mapProgram_.id(), "u_Mvp");
    if (locMapMvp_ < 0) {
        throw std::runtime_error("Missing required uniform in map shader program");
    }

    locTextViewport_ = glGetUniformLocation(textProgram_.id(), "u_Viewport");
    if (locTextViewport_ < 0) {
        throw std::runtime_error("Missing required uniform in text shader program");
    }

    locEntityViewProj_ = glGetUniformLocation(entityProgram_.id(), "u_ViewProj");
    locEntityModel_ = glGetUniformLocation(entityProgram_.id(), "u_Model");
    locEntityColor_ = glGetUniformLocation(entityProgram_.id(), "u_Color");
    locUsePlayerSkin_=glGetUniformLocation(entityProgram_.id(),"u_UsePlayerSkin");
    locSkinNode_=glGetUniformLocation(entityProgram_.id(),"u_SkinNode");
    locEntitySurfacePattern_=glGetUniformLocation(entityProgram_.id(),"u_SurfacePattern");
    if (locEntitySurfacePattern_ >= 0) {
        glProgramUniform1i(entityProgram_.id(), locEntitySurfacePattern_, 0);
    }
    glProgramUniform1i(entityProgram_.id(),glGetUniformLocation(entityProgram_.id(),"u_PlayerSkin"),3);
    playerSkinTexture_=gl::createTexture(GL_TEXTURE_2D);
    glTextureStorage2D(playerSkinTexture_.id(),1,GL_RGBA8,kSkinWidth,kSkinHeight);
    glTextureParameteri(playerSkinTexture_.id(),GL_TEXTURE_MIN_FILTER,GL_NEAREST);
    glTextureParameteri(playerSkinTexture_.id(),GL_TEXTURE_MAG_FILTER,GL_NEAREST);
    locEntityCameraPos_ = glGetUniformLocation(entityProgram_.id(), "u_CameraPos");
    locEntitySkyColor_ = glGetUniformLocation(entityProgram_.id(), "u_SkyColor");
    locEntitySunDir_ = glGetUniformLocation(entityProgram_.id(), "u_SunDir");
    locEntitySunIntensity_ = glGetUniformLocation(entityProgram_.id(), "u_SunIntensity");
    locEntityFogStart_ = glGetUniformLocation(entityProgram_.id(), "u_FogStart");
    locEntityFogEnd_ = glGetUniformLocation(entityProgram_.id(), "u_FogEnd");
    locEntityBlockLight_ = glGetUniformLocation(entityProgram_.id(), "u_BlockLight");
    locEntitySkyLight_ = glGetUniformLocation(entityProgram_.id(), "u_SkyLight");
    locEntityLightSpace_ = glGetUniformLocation(entityProgram_.id(), "u_LightSpace");
    locEntityShadowsEnabled_ = glGetUniformLocation(entityProgram_.id(), "u_ShadowsEnabled");
    const GLint locEntityShadowMap = glGetUniformLocation(entityProgram_.id(), "u_ShadowMap");
    if (locEntityShadowMap >= 0) {
        glProgramUniform1i(entityProgram_.id(), locEntityShadowMap, 1);
    }
    if (locEntityViewProj_ < 0 || locEntityModel_ < 0 || locEntityColor_ < 0 ||
        locEntityCameraPos_ < 0 || locEntitySkyColor_ < 0 || locEntitySunDir_ < 0 ||
        locEntitySunIntensity_ < 0 || locEntityFogStart_ < 0 || locEntityFogEnd_ < 0 ||
        locEntityBlockLight_ < 0 || locEntitySkyLight_ < 0 || locEntityLightSpace_ < 0 ||
        locEntityShadowsEnabled_ < 0) {
        throw std::runtime_error("Missing required uniform in entity shader program");
    }

    locTreeViewProj_ = glGetUniformLocation(treeProgram_.id(), "u_ViewProj");
    locTreeTimeSec_ = glGetUniformLocation(treeProgram_.id(), "u_TimeSec");
    locTreeCameraPos_ = glGetUniformLocation(treeProgram_.id(), "u_CameraPos");
    locTreeSkyColor_ = glGetUniformLocation(treeProgram_.id(), "u_SkyColor");
    locTreeSunDir_ = glGetUniformLocation(treeProgram_.id(), "u_SunDir");
    locTreeSunIntensity_ = glGetUniformLocation(treeProgram_.id(), "u_SunIntensity");
    locTreeFogStart_ = glGetUniformLocation(treeProgram_.id(), "u_FogStart");
    locTreeFogEnd_ = glGetUniformLocation(treeProgram_.id(), "u_FogEnd");
    locTreeLightSpace_ = glGetUniformLocation(treeProgram_.id(), "u_LightSpace");
    locTreeShadowsEnabled_ = glGetUniformLocation(treeProgram_.id(), "u_ShadowsEnabled");
    locTreeIsFoliage_ = glGetUniformLocation(treeProgram_.id(), "u_IsFoliage");
    const GLint locTreeShadowMap = glGetUniformLocation(treeProgram_.id(), "u_ShadowMap");
    const GLint locTreeFoliageArray =
        glGetUniformLocation(treeProgram_.id(), "u_FoliageArray");
    if (locTreeShadowMap >= 0) {
        glProgramUniform1i(treeProgram_.id(), locTreeShadowMap, 1);
    }
    if (locTreeFoliageArray >= 0) {
        glProgramUniform1i(treeProgram_.id(), locTreeFoliageArray, 0);
    }
    if (locTreeViewProj_ < 0 || locTreeTimeSec_ < 0 || locTreeCameraPos_ < 0 ||
        locTreeSkyColor_ < 0 || locTreeSunDir_ < 0 || locTreeSunIntensity_ < 0 ||
        locTreeFogStart_ < 0 || locTreeFogEnd_ < 0 || locTreeLightSpace_ < 0 ||
        locTreeShadowsEnabled_ < 0 || locTreeIsFoliage_ < 0 || locTreeFoliageArray < 0) {
        throw std::runtime_error("Missing required uniform in tree shader program");
    }

    // Shadow map FBO + 2048x2048 hardware PCF depth texture (OpenGL 4.6 DSA)
    locShadowLightSpace_ = glGetUniformLocation(shadowProgram_.id(), "u_LightSpace");
    locShadowChunkOrigin_ = glGetUniformLocation(shadowProgram_.id(), "u_ChunkOrigin");
    locShadowTreeLightSpace_ = glGetUniformLocation(shadowTreeProgram_.id(), "u_LightSpace");
    locShadowTreeTimeSec_ = glGetUniformLocation(shadowTreeProgram_.id(), "u_TimeSec");
    locShadowTreeIsFoliage_ = glGetUniformLocation(shadowTreeProgram_.id(), "u_IsFoliage");
    const GLint locShadowTreeFoliageArray =
        glGetUniformLocation(shadowTreeProgram_.id(), "u_FoliageArray");
    if (locShadowTreeFoliageArray >= 0) {
        glProgramUniform1i(shadowTreeProgram_.id(), locShadowTreeFoliageArray, 0);
    }
    if (locShadowLightSpace_ < 0 || locShadowChunkOrigin_ < 0 ||
        locShadowTreeLightSpace_ < 0 || locShadowTreeTimeSec_ < 0 ||
        locShadowTreeIsFoliage_ < 0 || locShadowTreeFoliageArray < 0) {
        throw std::runtime_error("Missing required uniform in shadow shader program");
    }

    // Valheim-style continuous heightmap terrain & shadow shaders
    locTerrainViewProj_ = glGetUniformLocation(terrainProgram_.id(), "u_ViewProj");
    locTerrainChunkOrigin_ = glGetUniformLocation(terrainProgram_.id(), "u_ChunkOrigin");
    locTerrainCameraPos_ = glGetUniformLocation(terrainProgram_.id(), "u_CameraPos");
    locTerrainSkyColor_ = glGetUniformLocation(terrainProgram_.id(), "u_SkyColor");
    locTerrainSunDir_ = glGetUniformLocation(terrainProgram_.id(), "u_SunDir");
    locTerrainSunIntensity_ = glGetUniformLocation(terrainProgram_.id(), "u_SunIntensity");
    locTerrainFogStart_ = glGetUniformLocation(terrainProgram_.id(), "u_FogStart");
    locTerrainFogEnd_ = glGetUniformLocation(terrainProgram_.id(), "u_FogEnd");
    locTerrainWaterLevel_ = glGetUniformLocation(terrainProgram_.id(), "u_WaterLevel");
    locTerrainSnowLevel_ = glGetUniformLocation(terrainProgram_.id(), "u_SnowLevel");
    locTerrainTimeSec_ = glGetUniformLocation(terrainProgram_.id(), "u_TimeSec");
    locTerrainIsWaterPass_ = glGetUniformLocation(terrainProgram_.id(), "u_IsWaterPass");
    locTerrainLightSpace_ = glGetUniformLocation(terrainProgram_.id(), "u_LightSpace");
    locTerrainShadowsEnabled_ = glGetUniformLocation(terrainProgram_.id(), "u_ShadowsEnabled");
    locTerrainLowPolyAmount_ = glGetUniformLocation(terrainProgram_.id(), "u_LowPolyAmount");
    locTerrainMoistureDebug_ = glGetUniformLocation(terrainProgram_.id(), "u_MoistureDebug");
    locTerrainIsMinePass_ = glGetUniformLocation(terrainProgram_.id(), "u_IsMinePass");
    locTerrainPointLightCount_ = glGetUniformLocation(terrainProgram_.id(), "u_PointLightCount");
    locTerrainPointLights_ = glGetUniformLocation(terrainProgram_.id(), "u_PointLights");
    locTerrainPointLightColors_ = glGetUniformLocation(terrainProgram_.id(), "u_PointLightColors");
    const GLint locTerrainShadowMap = glGetUniformLocation(terrainProgram_.id(), "u_ShadowMap");
    if (locTerrainShadowMap >= 0) {
        glProgramUniform1i(terrainProgram_.id(), locTerrainShadowMap, 1);
    }
    if (locTerrainViewProj_ < 0 || locTerrainChunkOrigin_ < 0 || locTerrainCameraPos_ < 0 ||
        locTerrainSkyColor_ < 0 || locTerrainSunDir_ < 0 || locTerrainSunIntensity_ < 0 ||
        locTerrainFogStart_ < 0 || locTerrainFogEnd_ < 0 || locTerrainWaterLevel_ < 0 ||
        locTerrainSnowLevel_ < 0 || locTerrainTimeSec_ < 0 || locTerrainIsWaterPass_ < 0 ||
        locTerrainLightSpace_ < 0 || locTerrainShadowsEnabled_ < 0) {
        throw std::runtime_error("Missing required uniform in terrain shader program");
    }

    locShadowTerrainLightSpace_ = glGetUniformLocation(shadowTerrainProgram_.id(), "u_LightSpace");
    locShadowTerrainChunkOrigin_ = glGetUniformLocation(shadowTerrainProgram_.id(), "u_ChunkOrigin");
    if (locShadowTerrainLightSpace_ < 0 || locShadowTerrainChunkOrigin_ < 0) {
        throw std::runtime_error("Missing required uniform in shadow_terrain shader program");
    }

    locPlanetViewProj_ = glGetUniformLocation(planetProgram_.id(), "u_ViewProj");
    locPlanetOffset_ = glGetUniformLocation(planetProgram_.id(), "u_PlanetOffset");
    locPlanetCameraRelPos_ = glGetUniformLocation(planetProgram_.id(), "u_CameraRelPos");
    locPlanetSunDir_ = glGetUniformLocation(planetProgram_.id(), "u_SunDir");
    locPlanetIsWaterPass_ = glGetUniformLocation(planetProgram_.id(), "u_IsWaterPass");
    locPlanetWireframe_ = glGetUniformLocation(planetProgram_.id(), "u_Wireframe");
    locPlanetHasDemTex_ = glGetUniformLocation(planetProgram_.id(), "u_HasDemTex");
    locPlanetAltitudeKm_ = glGetUniformLocation(planetProgram_.id(), "u_AltitudeKm");
    locPlanetDemMinElev_ = glGetUniformLocation(planetProgram_.id(), "u_DemMinElev");
    locPlanetDemMaxElev_ = glGetUniformLocation(planetProgram_.id(), "u_DemMaxElev");
    locPlanetDemTex_ = glGetUniformLocation(planetProgram_.id(), "u_DemTex");
    locPlanetHasHiDemTex_ = glGetUniformLocation(planetProgram_.id(), "u_HasHiDemTex");
    locPlanetHiDemBounds_ = glGetUniformLocation(planetProgram_.id(), "u_HiDemBounds");
    locPlanetHiDemTex_ = glGetUniformLocation(planetProgram_.id(), "u_HiDemTex");
    locPlanetPatchActive_ = glGetUniformLocation(planetProgram_.id(), "u_PatchActive");
    locPlanetPatchCenterRel_ = glGetUniformLocation(planetProgram_.id(), "u_PatchCenterRel");
    locPlanetCoreHideRadius_ = glGetUniformLocation(planetProgram_.id(), "u_CoreHideRadius");
    if (locPlanetDemTex_ >= 0) {
        glProgramUniform1i(planetProgram_.id(), locPlanetDemTex_, 0);
    }
    if (locPlanetHiDemTex_ >= 0) {
        glProgramUniform1i(planetProgram_.id(), locPlanetHiDemTex_, 1);
    }
    if (locPlanetViewProj_ < 0 || locPlanetOffset_ < 0 || locPlanetCameraRelPos_ < 0 ||
        locPlanetSunDir_ < 0 || locPlanetIsWaterPass_ < 0 || locPlanetWireframe_ < 0) {
        throw std::runtime_error("Missing required uniform in planet shader program");
    }

    locPSurfViewProj_ = glGetUniformLocation(planetSurfaceProgram_.id(), "u_ViewProj");
    locPSurfPatchOffset_ = glGetUniformLocation(planetSurfaceProgram_.id(), "u_PatchOffset");
    locPSurfPlanetCenter_ = glGetUniformLocation(planetSurfaceProgram_.id(), "u_PlanetCenter");
    locPSurfCameraRelPos_ = glGetUniformLocation(planetSurfaceProgram_.id(), "u_CameraRelPos");
    locPSurfSunDir_ = glGetUniformLocation(planetSurfaceProgram_.id(), "u_SunDir");
    locPSurfPatchAlpha_ = glGetUniformLocation(planetSurfaceProgram_.id(), "u_PatchAlpha");
    locPSurfSkirtRadius_ = glGetUniformLocation(planetSurfaceProgram_.id(), "u_SkirtRadius");
    locPSurfCoreHalfExtent_ = glGetUniformLocation(planetSurfaceProgram_.id(), "u_CoreHalfExtent");
    locPSurfTimeSec_ = glGetUniformLocation(planetSurfaceProgram_.id(), "u_TimeSec");
    locPSurfIsWaterPass_ = glGetUniformLocation(planetSurfaceProgram_.id(), "u_IsWaterPass");
    locPSurfWireframe_ = glGetUniformLocation(planetSurfaceProgram_.id(), "u_Wireframe");
    if (locPSurfViewProj_ < 0 || locPSurfPatchOffset_ < 0 || locPSurfPlanetCenter_ < 0 ||
        locPSurfCameraRelPos_ < 0 || locPSurfSunDir_ < 0 || locPSurfPatchAlpha_ < 0 ||
        locPSurfSkirtRadius_ < 0 || locPSurfTimeSec_ < 0 ||
        locPSurfIsWaterPass_ < 0 || locPSurfWireframe_ < 0) {
        throw std::runtime_error("Missing required uniform in planet_surface shader program");
    }

    locRiverViewProj_ = glGetUniformLocation(riverProgram_.id(), "u_ViewProj");
    locRiverCameraPos_ = glGetUniformLocation(riverProgram_.id(), "u_CameraPos");
    locRiverSkyColor_ = glGetUniformLocation(riverProgram_.id(), "u_SkyColor");
    locRiverSunDir_ = glGetUniformLocation(riverProgram_.id(), "u_SunDir");
    locRiverSunIntensity_ = glGetUniformLocation(riverProgram_.id(), "u_SunIntensity");
    locRiverFogStart_ = glGetUniformLocation(riverProgram_.id(), "u_FogStart");
    locRiverFogEnd_ = glGetUniformLocation(riverProgram_.id(), "u_FogEnd");
    locRiverTimeSec_ = glGetUniformLocation(riverProgram_.id(), "u_TimeSec");
    if (locRiverViewProj_ < 0 || locRiverCameraPos_ < 0 || locRiverSkyColor_ < 0 ||
        locRiverSunDir_ < 0 || locRiverSunIntensity_ < 0 || locRiverFogStart_ < 0 ||
        locRiverFogEnd_ < 0 || locRiverTimeSec_ < 0) {
        throw std::runtime_error("Missing required uniform in river shader program");
    }

    locAnimalViewProj_ = glGetUniformLocation(animalProgram_.id(), "uViewProj");
    locAnimalModel_ = glGetUniformLocation(animalProgram_.id(), "uModel");
    locAnimalBones_ = glGetUniformLocation(animalProgram_.id(), "uBones[0]");
    locAnimalTex_ = glGetUniformLocation(animalProgram_.id(), "uTexture");
    locAnimalCameraPos_ = glGetUniformLocation(animalProgram_.id(), "uCameraPos");
    locAnimalSkyColor_ = glGetUniformLocation(animalProgram_.id(), "uSkyColor");
    locAnimalSunDir_ = glGetUniformLocation(animalProgram_.id(), "uSunDir");
    locAnimalSunIntensity_ = glGetUniformLocation(animalProgram_.id(), "uSunIntensity");
    locAnimalFogStart_ = glGetUniformLocation(animalProgram_.id(), "uFogStart");
    locAnimalFogEnd_ = glGetUniformLocation(animalProgram_.id(), "uFogEnd");
    locAnimalSkyLight_ = glGetUniformLocation(animalProgram_.id(), "uSkyLight");
    locAnimalBlockLight_ = glGetUniformLocation(animalProgram_.id(), "uBlockLight");
    if (locAnimalTex_ >= 0) {
        glProgramUniform1i(animalProgram_.id(), locAnimalTex_, 0);
    }

    auto loadAnimalGpu = [&](const std::filesystem::path& modelPath) -> BbModelGpu {
        BbModelGpu out{};
        auto loaded = loadBbModel(modelPath);
        if (!loaded) {
            return out;
        }
        out.cpu = std::move(*loaded);
        out.texture = loadRgbaTexture2DFromMemory(out.cpu.texturePngBytes, true);
        if (out.texture.id() == 0U || out.cpu.indices.empty()) {
            return out;
        }
        out.vao = gl::createVertexArray();
        out.vbo = gl::createBuffer();
        out.ebo = gl::createBuffer();
        glNamedBufferStorage(
            out.vbo.id(),
            static_cast<GLsizeiptr>(out.cpu.vertices.size() * sizeof(BbVertex)),
            out.cpu.vertices.data(),
            0);
        glNamedBufferStorage(
            out.ebo.id(),
            static_cast<GLsizeiptr>(out.cpu.indices.size() * sizeof(u32)),
            out.cpu.indices.data(),
            0);
        glVertexArrayVertexBuffer(out.vao.id(), 0, out.vbo.id(), 0, static_cast<GLsizei>(sizeof(BbVertex)));
        glVertexArrayElementBuffer(out.vao.id(), out.ebo.id());
        // location 0: position
        glEnableVertexArrayAttrib(out.vao.id(), 0);
        glVertexArrayAttribFormat(out.vao.id(), 0, 3, GL_FLOAT, GL_FALSE, static_cast<GLuint>(offsetof(BbVertex, position)));
        glVertexArrayAttribBinding(out.vao.id(), 0, 0);
        // location 1: normal
        glEnableVertexArrayAttrib(out.vao.id(), 1);
        glVertexArrayAttribFormat(out.vao.id(), 1, 3, GL_FLOAT, GL_FALSE, static_cast<GLuint>(offsetof(BbVertex, normal)));
        glVertexArrayAttribBinding(out.vao.id(), 1, 0);
        // location 2: uv
        glEnableVertexArrayAttrib(out.vao.id(), 2);
        glVertexArrayAttribFormat(out.vao.id(), 2, 2, GL_FLOAT, GL_FALSE, static_cast<GLuint>(offsetof(BbVertex, uv)));
        glVertexArrayAttribBinding(out.vao.id(), 2, 0);
        // location 3: uint boneIndex
        glEnableVertexArrayAttrib(out.vao.id(), 3);
        glVertexArrayAttribIFormat(out.vao.id(), 3, 1, GL_UNSIGNED_INT, static_cast<GLuint>(offsetof(BbVertex, boneIndex)));
        glVertexArrayAttribBinding(out.vao.id(), 3, 0);
        out.indexCount = static_cast<u32>(out.cpu.indices.size());
        out.stateAnimIdx[0] = out.cpu.findAnimation("idle");
        out.stateAnimIdx[1] = out.cpu.findAnimation("walk");
        out.stateAnimIdx[2] = out.cpu.findAnimation("run");
        out.stateAnimIdx[3] = out.cpu.findAnimation("eat");
        return out;
    };
    const std::filesystem::path modelsDir = textureDir.parent_path() / "models";
    animalModels_[0] = loadAnimalGpu(modelsDir / "deer.bbmodel");
    animalModels_[1] = loadAnimalGpu(modelsDir / "rabbit.bbmodel");

    locClayViewProj_ = glGetUniformLocation(clayProgram_.id(), "uViewProj");
    locClayModel_ = glGetUniformLocation(clayProgram_.id(), "uModel");
    locClayBaseColor_ = glGetUniformLocation(clayProgram_.id(), "uBaseColor");
    locClayAlpha_ = glGetUniformLocation(clayProgram_.id(), "uAlpha");
    locClayCameraPos_ = glGetUniformLocation(clayProgram_.id(), "uCameraPos");
    locClaySkyColor_ = glGetUniformLocation(clayProgram_.id(), "uSkyColor");
    locClaySunDir_ = glGetUniformLocation(clayProgram_.id(), "uSunDir");
    locClaySunIntensity_ = glGetUniformLocation(clayProgram_.id(), "uSunIntensity");
    locClayFogStart_ = glGetUniformLocation(clayProgram_.id(), "uFogStart");
    locClayFogEnd_ = glGetUniformLocation(clayProgram_.id(), "uFogEnd");
    for (std::size_t ri = 0; ri < kClayRecipeCount; ++ri) {
        clayGhostMeshes_[ri] = uploadClayMesh(buildClayGhostMesh(allClayRecipeIds()[ri]));
    }

    shadowDepthTex_ = gl::createTexture(GL_TEXTURE_2D);
    glTextureStorage2D(
        shadowDepthTex_.id(), 1, GL_DEPTH_COMPONENT24, kShadowMapSize, kShadowMapSize);
    glTextureParameteri(shadowDepthTex_.id(), GL_TEXTURE_MIN_FILTER, GL_LINEAR);
    glTextureParameteri(shadowDepthTex_.id(), GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    glTextureParameteri(shadowDepthTex_.id(), GL_TEXTURE_WRAP_S, GL_CLAMP_TO_BORDER);
    glTextureParameteri(shadowDepthTex_.id(), GL_TEXTURE_WRAP_T, GL_CLAMP_TO_BORDER);
    constexpr std::array<f32, 4> kShadowBorder = {1.0f, 1.0f, 1.0f, 1.0f};
    glTextureParameterfv(shadowDepthTex_.id(), GL_TEXTURE_BORDER_COLOR, kShadowBorder.data());
    glTextureParameteri(
        shadowDepthTex_.id(), GL_TEXTURE_COMPARE_MODE, GL_COMPARE_REF_TO_TEXTURE);
    glTextureParameteri(shadowDepthTex_.id(), GL_TEXTURE_COMPARE_FUNC, GL_LEQUAL);

    shadowFbo_ = gl::createFramebuffer();
    glNamedFramebufferTexture(
        shadowFbo_.id(), GL_DEPTH_ATTACHMENT, shadowDepthTex_.id(), 0);
    glNamedFramebufferDrawBuffer(shadowFbo_.id(), GL_NONE);
    glNamedFramebufferReadBuffer(shadowFbo_.id(), GL_NONE);
    if (glCheckNamedFramebufferStatus(shadowFbo_.id(), GL_FRAMEBUFFER) !=
        GL_FRAMEBUFFER_COMPLETE) {
        throw std::runtime_error("Shadow map framebuffer is incomplete");
    }

    auto initBranchMesh = [](InstancedTreeMesh& out, const BranchMeshData& data) {
        out.vao = gl::createVertexArray();
        out.vbo = gl::createBuffer();
        out.ebo = gl::createBuffer();
        out.instanceVbo = gl::createBuffer();

        glNamedBufferStorage(
            out.vbo.id(),
            static_cast<GLsizeiptr>(data.vertices.size() * sizeof(CpuBranchVertex)),
            data.vertices.data(),
            0);
        glNamedBufferStorage(
            out.ebo.id(),
            static_cast<GLsizeiptr>(data.indices.size() * sizeof(u32)),
            data.indices.data(),
            0);

        out.instanceCapacity = 4096U;
        glNamedBufferData(
            out.instanceVbo.id(),
            static_cast<GLsizeiptr>(out.instanceCapacity * sizeof(BranchInstanceData)),
            nullptr,
            GL_DYNAMIC_DRAW);

        glVertexArrayVertexBuffer(
            out.vao.id(), 0, out.vbo.id(), 0, static_cast<GLsizei>(sizeof(CpuBranchVertex)));
        glVertexArrayElementBuffer(out.vao.id(), out.ebo.id());

        glEnableVertexArrayAttrib(out.vao.id(), 0);
        glVertexArrayAttribFormat(out.vao.id(), 0, 3, GL_FLOAT, GL_FALSE, 0);
        glVertexArrayAttribBinding(out.vao.id(), 0, 0);

        glEnableVertexArrayAttrib(out.vao.id(), 1);
        glVertexArrayAttribFormat(
            out.vao.id(), 1, 3, GL_FLOAT, GL_FALSE, static_cast<GLuint>(sizeof(glm::vec3)));
        glVertexArrayAttribBinding(out.vao.id(), 1, 0);

        glVertexArrayVertexBuffer(
            out.vao.id(),
            1,
            out.instanceVbo.id(),
            0,
            static_cast<GLsizei>(sizeof(BranchInstanceData)));
        glVertexArrayBindingDivisor(out.vao.id(), 1, 1);
        for (GLuint col = 0U; col < 6U; ++col) {
            glEnableVertexArrayAttrib(out.vao.id(), 3U + col);
            glVertexArrayAttribFormat(
                out.vao.id(),
                3U + col,
                4,
                GL_FLOAT,
                GL_FALSE,
                static_cast<GLuint>(col * sizeof(glm::vec4)));
            glVertexArrayAttribBinding(out.vao.id(), 3U + col, 1);
        }
        out.indexCount = static_cast<u32>(data.indices.size());
    };

    auto initFoliageMesh = [](InstancedTreeMesh& out, const FoliageMeshData& data) {
        out.vao = gl::createVertexArray();
        out.vbo = gl::createBuffer();
        out.ebo = gl::createBuffer();
        out.instanceVbo = gl::createBuffer();

        glNamedBufferStorage(
            out.vbo.id(),
            static_cast<GLsizeiptr>(data.vertices.size() * sizeof(CpuFoliageVertex)),
            data.vertices.data(),
            0);
        glNamedBufferStorage(
            out.ebo.id(),
            static_cast<GLsizeiptr>(data.indices.size() * sizeof(u32)),
            data.indices.data(),
            0);

        out.instanceCapacity = 4096U;
        glNamedBufferData(
            out.instanceVbo.id(),
            static_cast<GLsizeiptr>(out.instanceCapacity * sizeof(FoliageInstanceData)),
            nullptr,
            GL_DYNAMIC_DRAW);

        glVertexArrayVertexBuffer(
            out.vao.id(), 0, out.vbo.id(), 0, static_cast<GLsizei>(sizeof(CpuFoliageVertex)));
        glVertexArrayElementBuffer(out.vao.id(), out.ebo.id());

        glEnableVertexArrayAttrib(out.vao.id(), 0);
        glVertexArrayAttribFormat(out.vao.id(), 0, 3, GL_FLOAT, GL_FALSE, 0);
        glVertexArrayAttribBinding(out.vao.id(), 0, 0);

        glEnableVertexArrayAttrib(out.vao.id(), 1);
        glVertexArrayAttribFormat(
            out.vao.id(), 1, 2, GL_FLOAT, GL_FALSE, static_cast<GLuint>(sizeof(glm::vec3)));
        glVertexArrayAttribBinding(out.vao.id(), 1, 0);

        glEnableVertexArrayAttrib(out.vao.id(), 2);
        glVertexArrayAttribFormat(
            out.vao.id(), 2, 3, GL_FLOAT, GL_FALSE,
            static_cast<GLuint>(sizeof(glm::vec3) + sizeof(glm::vec2)));
        glVertexArrayAttribBinding(out.vao.id(), 2, 0);

        glVertexArrayVertexBuffer(
            out.vao.id(),
            1,
            out.instanceVbo.id(),
            0,
            static_cast<GLsizei>(sizeof(FoliageInstanceData)));
        glVertexArrayBindingDivisor(out.vao.id(), 1, 1);
        for (GLuint col = 0U; col < 5U; ++col) {
            glEnableVertexArrayAttrib(out.vao.id(), 3U + col);
            glVertexArrayAttribFormat(
                out.vao.id(),
                3U + col,
                4,
                GL_FLOAT,
                GL_FALSE,
                static_cast<GLuint>(col * sizeof(glm::vec4)));
            glVertexArrayAttribBinding(out.vao.id(), 3U + col, 1);
        }
        out.indexCount = static_cast<u32>(data.indices.size());
    };

    initBranchMesh(branchMesh_, buildBranchUnitMesh());
    initFoliageMesh(foliageMesh_, buildFoliageCrossMesh());

    const std::vector<glm::vec3> boxTris = buildSelectionBoxTris();
    uploadOverlayMesh(boxVao_, boxVbo_, boxTris.data(), boxTris.size());
    uploadOverlayMesh(crosshairVao_, crosshairVbo_, kCrosshairTris.data(), kCrosshairTris.size());
    uploadOverlayMesh(arrowVao_, arrowVbo_, kArrowTris.data(), kArrowTris.size());
    uploadMapQuadMesh(mapQuadVao_, mapQuadVbo_);
    // Upload procedural 3D Capsule mesh (height=1.0, radius=0.32, bottom at y=0) for NPC colonists.
    auto buildCapsuleVerts = [](i32 slices, i32 rings) -> std::vector<EntityVertex> {
        constexpr f32 kRadius = 0.32f;
        constexpr f32 kCylHalf = 0.18f;
        constexpr f32 kCenterY = 0.50f;
        constexpr f32 kPi = 3.14159265359f;
        constexpr f32 kTwoPi = 6.28318530718f;

        auto makeSpherePt = [](f32 phi, f32 theta, f32 centerY) noexcept -> EntityVertex {
            const f32 nx = std::sin(phi) * std::cos(theta);
            const f32 ny = std::cos(phi);
            const f32 nz = std::sin(phi) * std::sin(theta);
            return EntityVertex{
                glm::vec3{nx * kRadius, centerY + ny * kRadius, nz * kRadius},
                glm::vec3{nx, ny, nz},
            };
        };

        std::vector<EntityVertex> verts;
        verts.reserve(static_cast<std::size_t>(slices * (rings * 2 + 1) * 6));

        // Upper hemisphere (phi: 0 .. pi/2)
        const f32 topCenter = kCenterY + kCylHalf;
        for (i32 r = 0; r < rings; ++r) {
            const f32 phi0 = (0.5f * kPi) * static_cast<f32>(r) / static_cast<f32>(rings);
            const f32 phi1 = (0.5f * kPi) * static_cast<f32>(r + 1) / static_cast<f32>(rings);
            for (i32 s = 0; s < slices; ++s) {
                const f32 t0 = kTwoPi * static_cast<f32>(s) / static_cast<f32>(slices);
                const f32 t1 = kTwoPi * static_cast<f32>(s + 1) / static_cast<f32>(slices);
                const EntityVertex a = makeSpherePt(phi0, t0, topCenter);
                const EntityVertex b = makeSpherePt(phi0, t1, topCenter);
                const EntityVertex c = makeSpherePt(phi1, t1, topCenter);
                const EntityVertex d = makeSpherePt(phi1, t0, topCenter);
                verts.push_back(a); verts.push_back(b); verts.push_back(c);
                verts.push_back(c); verts.push_back(d); verts.push_back(a);
            }
        }

        // Cylinder body
        const f32 botCenter = kCenterY - kCylHalf;
        for (i32 s = 0; s < slices; ++s) {
            const f32 t0 = kTwoPi * static_cast<f32>(s) / static_cast<f32>(slices);
            const f32 t1 = kTwoPi * static_cast<f32>(s + 1) / static_cast<f32>(slices);
            const glm::vec3 n0{std::cos(t0), 0.0f, std::sin(t0)};
            const glm::vec3 n1{std::cos(t1), 0.0f, std::sin(t1)};
            const EntityVertex a{glm::vec3{n0.x * kRadius, topCenter, n0.z * kRadius}, n0};
            const EntityVertex b{glm::vec3{n1.x * kRadius, topCenter, n1.z * kRadius}, n1};
            const EntityVertex c{glm::vec3{n1.x * kRadius, botCenter, n1.z * kRadius}, n1};
            const EntityVertex d{glm::vec3{n0.x * kRadius, botCenter, n0.z * kRadius}, n0};
            verts.push_back(a); verts.push_back(b); verts.push_back(c);
            verts.push_back(c); verts.push_back(d); verts.push_back(a);
        }

        // Lower hemisphere (phi: pi/2 .. pi)
        for (i32 r = 0; r < rings; ++r) {
            const f32 phi0 = 0.5f * kPi + (0.5f * kPi) * static_cast<f32>(r) / static_cast<f32>(rings);
            const f32 phi1 = 0.5f * kPi + (0.5f * kPi) * static_cast<f32>(r + 1) / static_cast<f32>(rings);
            for (i32 s = 0; s < slices; ++s) {
                const f32 t0 = kTwoPi * static_cast<f32>(s) / static_cast<f32>(slices);
                const f32 t1 = kTwoPi * static_cast<f32>(s + 1) / static_cast<f32>(slices);
                const EntityVertex a = makeSpherePt(phi0, t0, botCenter);
                const EntityVertex b = makeSpherePt(phi0, t1, botCenter);
                const EntityVertex c = makeSpherePt(phi1, t1, botCenter);
                const EntityVertex d = makeSpherePt(phi1, t0, botCenter);
                verts.push_back(a); verts.push_back(b); verts.push_back(c);
                verts.push_back(c); verts.push_back(d); verts.push_back(a);
            }
        }
        return verts;
    };

    uploadEntityVertList(capsuleVao_, capsuleVbo_, capsuleVertCount_, buildCapsuleVerts(16, 6));
    uploadEntityCubeMesh(cubeVao_, cubeVbo_);
    for (std::size_t tool = 0; tool < toolMeshes_.size(); ++tool) {
        const auto parts = makeToolModel(static_cast<ToolType>(tool + 1U));
        for (std::size_t material = 0; material < parts.size(); ++material) {
            if (parts[material].empty()) continue;
            auto& mesh = toolMeshes_[tool][material];
            uploadEntityVertList(mesh.vao, mesh.vbo, mesh.vertexCount, parts[material]);
        }
    }

    // Build-piece unit meshes matching src/world/BuildSystem.cpp dimensions
    {
        const f32 half = kBuildGridSize * 0.5f;
        const f32 halfThick = kBuildThickness * 0.5f;
        uploadEntityVertList(
            buildMeshes_[0].vao, buildMeshes_[0].vbo, buildMeshes_[0].vertexCount,
            buildBoxPieceVerts(-half, half, 0.0f, kBuildThickness, -half, half));
        uploadEntityVertList(
            buildMeshes_[1].vao, buildMeshes_[1].vbo, buildMeshes_[1].vertexCount,
            buildBoxPieceVerts(-half, half, 0.0f, kBuildWallHeight, -halfThick, halfThick));
        uploadEntityVertList(
            buildMeshes_[2].vao, buildMeshes_[2].vbo, buildMeshes_[2].vertexCount,
            buildSlopedPieceVerts(half, kBuildWallHeight, kBuildThickness));
        uploadEntityVertList(
            buildMeshes_[3].vao, buildMeshes_[3].vbo, buildMeshes_[3].vertexCount,
            buildSlopedPieceVerts(half, kBuildWallHeight * 0.5f, kBuildThickness));
        uploadEntityVertList(
            buildMeshes_[4].vao, buildMeshes_[4].vbo, buildMeshes_[4].vertexCount,
            buildBoxPieceVerts(-0.1875f, 0.1875f, 0.0f, kBuildWallHeight, -0.1875f, 0.1875f));
        // DoorWall (index 5) & WindowWall (index 6) cutout ghost meshes matching voxel cutouts
        {
            auto appendBox = [](std::vector<EntityVertex>& out, f32 x0, f32 x1, f32 y0, f32 y1, f32 z0, f32 z1) {
                const auto v = buildBoxPieceVerts(x0, x1, y0, y1, z0, z1);
                out.insert(out.end(), v.begin(), v.end());
            };
            std::vector<EntityVertex> doorVerts;
            appendBox(doorVerts, -half, -0.75f, 0.0f, kBuildWallHeight, -halfThick, halfThick);
            appendBox(doorVerts,  0.75f, half,  0.0f, kBuildWallHeight, -halfThick, halfThick);
            appendBox(doorVerts, -0.75f, 0.75f, 2.25f, kBuildWallHeight, -halfThick, halfThick);
            uploadEntityVertList(buildMeshes_[5].vao, buildMeshes_[5].vbo, buildMeshes_[5].vertexCount, doorVerts);

            std::vector<EntityVertex> winVerts;
            appendBox(winVerts, -half, -0.875f, 0.0f, kBuildWallHeight, -halfThick, halfThick);
            appendBox(winVerts,  0.875f, half,  0.0f, kBuildWallHeight, -halfThick, halfThick);
            appendBox(winVerts, -0.875f, 0.875f, 0.0f, 1.125f, -halfThick, halfThick);
            appendBox(winVerts, -0.875f, 0.875f, 2.25f, kBuildWallHeight, -halfThick, halfThick);
            uploadEntityVertList(buildMeshes_[6].vao, buildMeshes_[6].vbo, buildMeshes_[6].vertexCount, winVerts);
        }
        // Beam (index 7): horizontal log/timber beam spanning [-half, +half] along X
        uploadEntityVertList(
            buildMeshes_[7].vao, buildMeshes_[7].vbo, buildMeshes_[7].vertexCount,
            buildBoxPieceVerts(-half, half, -0.1875f, 0.1875f, -0.1875f, 0.1875f));
    }

    // Soft-brush ground ring (32 segments flat ribbon around origin, radius = 1.0)
    {
        constexpr i32 kSegments = 40;
        constexpr f32 kTwoPi = 6.28318530717958647692f;
        constexpr f32 kInner = 0.94f;
        constexpr f32 kOuter = 1.04f;
        std::vector<glm::vec3> ringTris;
        ringTris.reserve(static_cast<std::size_t>(kSegments * 6));
        for (i32 i = 0; i < kSegments; ++i) {
            const f32 a0 = (kTwoPi * static_cast<f32>(i)) / static_cast<f32>(kSegments);
            const f32 a1 = (kTwoPi * static_cast<f32>(i + 1)) / static_cast<f32>(kSegments);
            const glm::vec3 p0i{std::cos(a0) * kInner, 0.08f, std::sin(a0) * kInner};
            const glm::vec3 p0o{std::cos(a0) * kOuter, 0.08f, std::sin(a0) * kOuter};
            const glm::vec3 p1i{std::cos(a1) * kInner, 0.08f, std::sin(a1) * kInner};
            const glm::vec3 p1o{std::cos(a1) * kOuter, 0.08f, std::sin(a1) * kOuter};
            ringTris.push_back(p0i);
            ringTris.push_back(p0o);
            ringTris.push_back(p1o);
            ringTris.push_back(p1o);
            ringTris.push_back(p1i);
            ringTris.push_back(p0i);
        }
        brushRingVertCount_ = static_cast<u32>(ringTris.size());
        uploadOverlayMesh(brushRingVao_, brushRingVbo_, ringTris.data(), ringTris.size());
    }

    // Dynamic VBO for 3D mob path ribbons
    pathVao_ = gl::createVertexArray();
    pathVbo_ = gl::createBuffer();
    glNamedBufferStorage(
        pathVbo_.id(),
        static_cast<GLsizeiptr>(kMaxPathVerts * sizeof(glm::vec3)),
        nullptr,
        GL_DYNAMIC_STORAGE_BIT);
    glVertexArrayVertexBuffer(
        pathVao_.id(), 0, pathVbo_.id(), 0, static_cast<GLsizei>(sizeof(glm::vec3)));
    glEnableVertexArrayAttrib(pathVao_.id(), 0);
    glVertexArrayAttribFormat(pathVao_.id(), 0, 3, GL_FLOAT, GL_FALSE, 0);
    glVertexArrayAttribBinding(pathVao_.id(), 0, 0);

    // IBM Plex Sans Thai, rasterized once into a shared UI atlas.
    uiFont_ = loadUiFont(textureDir.parent_path() / "fonts" / "IBMPlexSansThai-Regular.ttf");
    fontTexture_ = gl::createTexture(GL_TEXTURE_2D);
    glTextureStorage2D(fontTexture_.id(), 1, GL_R8, kUiFontAtlasWidth, kUiFontAtlasHeight);
    glTextureParameteri(fontTexture_.id(), GL_TEXTURE_MIN_FILTER, GL_LINEAR);
    glTextureParameteri(fontTexture_.id(), GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    glTextureParameteri(fontTexture_.id(), GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
    glTextureParameteri(fontTexture_.id(), GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
    glPixelStorei(GL_UNPACK_ALIGNMENT, 1);
    glTextureSubImage2D(
        fontTexture_.id(), 0, 0, 0, kUiFontAtlasWidth, kUiFontAtlasHeight,
        GL_RED, GL_UNSIGNED_BYTE, uiFont_.pixels.data());
    glPixelStorei(GL_UNPACK_ALIGNMENT, 4);

    // Dynamic batched text/panel VBO
    textVao_ = gl::createVertexArray();
    textVbo_ = gl::createBuffer();
    glNamedBufferStorage(
        textVbo_.id(),
        static_cast<GLsizeiptr>(kMaxTextVerts * sizeof(TextVertex)),
        nullptr,
        GL_DYNAMIC_STORAGE_BIT);
    glVertexArrayVertexBuffer(
        textVao_.id(), 0, textVbo_.id(), 0, static_cast<GLsizei>(sizeof(TextVertex)));

    glEnableVertexArrayAttrib(textVao_.id(), 0);
    glVertexArrayAttribFormat(textVao_.id(), 0, 2, GL_FLOAT, GL_FALSE, 0);
    glVertexArrayAttribBinding(textVao_.id(), 0, 0);

    glEnableVertexArrayAttrib(textVao_.id(), 1);
    glVertexArrayAttribFormat(
        textVao_.id(), 1, 2, GL_FLOAT, GL_FALSE, static_cast<GLuint>(sizeof(glm::vec2)));
    glVertexArrayAttribBinding(textVao_.id(), 1, 0);

    glEnableVertexArrayAttrib(textVao_.id(), 2);
    glVertexArrayAttribFormat(
        textVao_.id(), 2, 4, GL_FLOAT, GL_FALSE, static_cast<GLuint>(sizeof(glm::vec2) * 2));
    glVertexArrayAttribBinding(textVao_.id(), 2, 0);

    glEnable(GL_DEPTH_TEST);
    glEnable(GL_CULL_FACE);
    glCullFace(GL_BACK);
    glFrontFace(GL_CCW);
    glEnable(GL_BLEND);
    glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
}

void Renderer::reloadFoliageTextures() {
    gl::Texture next = buildFoliageArray();
    foliageArray_ = std::move(next);
}

ChunkGpuMesh Renderer::uploadChunkMesh(const ChunkMeshData& meshData) const {
    ChunkGpuMesh gpu;
    uploadSubMesh(gpu.opaque, meshData.vertices, meshData.indices);
    uploadSubMesh(gpu.water, meshData.waterVertices, meshData.waterIndices);
    return gpu;
}

TerrainChunkGpuMesh Renderer::uploadTerrainMesh(const TerrainMeshData& meshData) const {
    TerrainChunkGpuMesh gpu;
    uploadTerrainSubMesh(gpu.terrain, meshData.vertices, meshData.indices);
    uploadTerrainSubMesh(gpu.water, meshData.waterVertices, meshData.waterIndices);
    return gpu;
}

RiverGpuMesh Renderer::uploadRiverMesh(const RiverRibbonMeshData& meshData) const {
    RiverGpuMesh gpu;
    if (meshData.empty()) {
        return gpu;
    }

    gpu.vao = gl::createVertexArray();
    gpu.vbo = gl::createBuffer();
    gpu.ebo = gl::createBuffer();

    const auto vertexBytes = static_cast<GLsizeiptr>(meshData.vertices.size() * sizeof(RiverRibbonVertex));
    const auto indexBytes = static_cast<GLsizeiptr>(meshData.indices.size() * sizeof(u32));
    glNamedBufferStorage(gpu.vbo.id(), vertexBytes, meshData.vertices.data(), 0);
    glNamedBufferStorage(gpu.ebo.id(), indexBytes, meshData.indices.data(), 0);

    glVertexArrayVertexBuffer(
        gpu.vao.id(), 0, gpu.vbo.id(), 0, static_cast<GLsizei>(sizeof(RiverRibbonVertex)));
    glVertexArrayElementBuffer(gpu.vao.id(), gpu.ebo.id());

    glEnableVertexArrayAttrib(gpu.vao.id(), 0);
    glVertexArrayAttribFormat(gpu.vao.id(), 0, 3, GL_FLOAT, GL_FALSE, static_cast<GLuint>(offsetof(RiverRibbonVertex, position)));
    glVertexArrayAttribBinding(gpu.vao.id(), 0, 0);

    glEnableVertexArrayAttrib(gpu.vao.id(), 1);
    glVertexArrayAttribFormat(gpu.vao.id(), 1, 2, GL_FLOAT, GL_FALSE, static_cast<GLuint>(offsetof(RiverRibbonVertex, uv)));
    glVertexArrayAttribBinding(gpu.vao.id(), 1, 0);

    glEnableVertexArrayAttrib(gpu.vao.id(), 2);
    glVertexArrayAttribFormat(gpu.vao.id(), 2, 1, GL_FLOAT, GL_FALSE, static_cast<GLuint>(offsetof(RiverRibbonVertex, steepness)));
    glVertexArrayAttribBinding(gpu.vao.id(), 2, 0);

    glEnableVertexArrayAttrib(gpu.vao.id(), 3);
    glVertexArrayAttribFormat(gpu.vao.id(), 3, 1, GL_FLOAT, GL_FALSE, static_cast<GLuint>(offsetof(RiverRibbonVertex, edgeFade)));
    glVertexArrayAttribBinding(gpu.vao.id(), 3, 0);

    gpu.indexCount = static_cast<u32>(meshData.indices.size());
    return gpu;
}

ClayMeshGpu Renderer::uploadClayMesh(const ClayMeshData& meshData) const {
    ClayMeshGpu gpu{};
    if (meshData.empty()) {
        return gpu;
    }
    gpu.vao = gl::createVertexArray();
    gpu.vbo = gl::createBuffer();
    gpu.ebo = gl::createBuffer();
    glNamedBufferStorage(
        gpu.vbo.id(),
        static_cast<GLsizeiptr>(meshData.vertices.size() * sizeof(ClayVertex)),
        meshData.vertices.data(),
        0);
    glNamedBufferStorage(
        gpu.ebo.id(),
        static_cast<GLsizeiptr>(meshData.indices.size() * sizeof(u32)),
        meshData.indices.data(),
        0);
    glVertexArrayVertexBuffer(gpu.vao.id(), 0, gpu.vbo.id(), 0, static_cast<GLsizei>(sizeof(ClayVertex)));
    glVertexArrayElementBuffer(gpu.vao.id(), gpu.ebo.id());
    glEnableVertexArrayAttrib(gpu.vao.id(), 0);
    glVertexArrayAttribFormat(gpu.vao.id(), 0, 3, GL_FLOAT, GL_FALSE, static_cast<GLuint>(offsetof(ClayVertex, pos)));
    glVertexArrayAttribBinding(gpu.vao.id(), 0, 0);
    glEnableVertexArrayAttrib(gpu.vao.id(), 1);
    glVertexArrayAttribFormat(gpu.vao.id(), 1, 3, GL_FLOAT, GL_FALSE, static_cast<GLuint>(offsetof(ClayVertex, normal)));
    glVertexArrayAttribBinding(gpu.vao.id(), 1, 0);
    glEnableVertexArrayAttrib(gpu.vao.id(), 2);
    glVertexArrayAttribFormat(gpu.vao.id(), 2, 1, GL_FLOAT, GL_FALSE, static_cast<GLuint>(offsetof(ClayVertex, excess)));
    glVertexArrayAttribBinding(gpu.vao.id(), 2, 0);
    gpu.indexCount = static_cast<u32>(meshData.indices.size());
    return gpu;
}

SlicedMeshGpu Renderer::uploadSlicedMesh(const SliceMesh& meshData) const {
    SlicedMeshGpu gpu{};
    if (meshData.empty()) {
        return gpu;
    }

    auto uploadGroup = [](const std::vector<SliceVertex>& srcVerts,
                          const std::vector<u32>& srcIdx,
                          u8 targetMat,
                          GpuSubMesh& out) {
        std::vector<BuildPieceVertex> verts;
        std::vector<u32> idx;
        for (std::size_t i = 0; i + 2 < srcIdx.size(); i += 3) {
            const SliceVertex& v0 = srcVerts[srcIdx[i + 0]];
            const SliceVertex& v1 = srcVerts[srcIdx[i + 1]];
            const SliceVertex& v2 = srcVerts[srcIdx[i + 2]];
            if (v0.materialId != targetMat) {
                continue;
            }
            const u32 base = static_cast<u32>(verts.size());
            verts.push_back(BuildPieceVertex{v0.pos, v0.normal});
            verts.push_back(BuildPieceVertex{v1.pos, v1.normal});
            verts.push_back(BuildPieceVertex{v2.pos, v2.normal});
            idx.push_back(base + 0U);
            idx.push_back(base + 1U);
            idx.push_back(base + 2U);
        }
        if (idx.empty()) {
            return;
        }
        out.vao = gl::createVertexArray();
        out.vbo = gl::createBuffer();
        out.ebo = gl::createBuffer();
        glNamedBufferStorage(
            out.vbo.id(),
            static_cast<GLsizeiptr>(verts.size() * sizeof(BuildPieceVertex)),
            verts.data(),
            GL_NONE);
        glNamedBufferStorage(
            out.ebo.id(),
            static_cast<GLsizeiptr>(idx.size() * sizeof(u32)),
            idx.data(),
            GL_NONE);
        glVertexArrayVertexBuffer(
            out.vao.id(), 0, out.vbo.id(), 0, static_cast<GLsizei>(sizeof(BuildPieceVertex)));
        glVertexArrayElementBuffer(out.vao.id(), out.ebo.id());
        glEnableVertexArrayAttrib(out.vao.id(), 0);
        glVertexArrayAttribFormat(out.vao.id(), 0, 3, GL_FLOAT, GL_FALSE, 0);
        glVertexArrayAttribBinding(out.vao.id(), 0, 0);
        glEnableVertexArrayAttrib(out.vao.id(), 1);
        glVertexArrayAttribFormat(
            out.vao.id(), 1, 3, GL_FLOAT, GL_FALSE, static_cast<GLuint>(offsetof(BuildPieceVertex, normal)));
        glVertexArrayAttribBinding(out.vao.id(), 1, 0);
        out.indexCount = static_cast<u32>(idx.size());
    };

    uploadGroup(meshData.vertices, meshData.indices, 0U, gpu.outer);
    uploadGroup(meshData.vertices, meshData.indices, 1U, gpu.cap);
    return gpu;
}

BuildPieceGpuMesh Renderer::uploadBuildPieceMesh(const BuildPieceMeshData& meshData) const {
    BuildPieceGpuMesh gpu;
    if (meshData.empty()) {
        return gpu;
    }

    gpu.vao = gl::createVertexArray();
    gpu.vbo = gl::createBuffer();
    gpu.ebo = gl::createBuffer();

    const auto vBytes = static_cast<GLsizeiptr>(meshData.vertices.size() * sizeof(BuildPieceVertex));
    const auto iBytes = static_cast<GLsizeiptr>(meshData.indices.size() * sizeof(u32));
    glNamedBufferStorage(gpu.vbo.id(), vBytes, meshData.vertices.data(), 0);
    glNamedBufferStorage(gpu.ebo.id(), iBytes, meshData.indices.data(), 0);

    glVertexArrayVertexBuffer(
        gpu.vao.id(), 0, gpu.vbo.id(), 0, static_cast<GLsizei>(sizeof(BuildPieceVertex)));
    glVertexArrayElementBuffer(gpu.vao.id(), gpu.ebo.id());

    glEnableVertexArrayAttrib(gpu.vao.id(), 0);
    glVertexArrayAttribFormat(gpu.vao.id(), 0, 3, GL_FLOAT, GL_FALSE, static_cast<GLuint>(offsetof(BuildPieceVertex, pos)));
    glVertexArrayAttribBinding(gpu.vao.id(), 0, 0);

    glEnableVertexArrayAttrib(gpu.vao.id(), 1);
    glVertexArrayAttribFormat(gpu.vao.id(), 1, 3, GL_FLOAT, GL_FALSE, static_cast<GLuint>(offsetof(BuildPieceVertex, normal)));
    glVertexArrayAttribBinding(gpu.vao.id(), 1, 0);

    gpu.indexCount = static_cast<u32>(meshData.indices.size());
    return gpu;
}

void Renderer::updateMapTexture(i32 width, i32 height, const u8* rgbaPixels) {
    if (width <= 0 || height <= 0 || !rgbaPixels) {
        return;
    }

    if (!mapTexture_ || mapTexWidth_ != width || mapTexHeight_ != height) {
        mapTexture_ = gl::createTexture(GL_TEXTURE_2D);
        glTextureStorage2D(mapTexture_.id(), 1, GL_RGBA8, width, height);
        glTextureParameteri(mapTexture_.id(), GL_TEXTURE_MIN_FILTER, GL_NEAREST);
        glTextureParameteri(mapTexture_.id(), GL_TEXTURE_MAG_FILTER, GL_NEAREST);
        glTextureParameteri(mapTexture_.id(), GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
        glTextureParameteri(mapTexture_.id(), GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
        mapTexWidth_ = width;
        mapTexHeight_ = height;
    }

    glTextureSubImage2D(
        mapTexture_.id(), 0, 0, 0, width, height, GL_RGBA, GL_UNSIGNED_BYTE, rgbaPixels);
}

RenderStats Renderer::renderFrame(
    const entt::registry& registry,
    entt::entity cameraEntity,
    i32 viewportWidth,
    i32 viewportHeight,
    bool wireframe,
    std::optional<glm::ivec3> selectedBlock,
    bool drawCrosshair,
    bool drawMap,
    const DaylightState& daylight,
    const ChatSystem* chat,
    f64 nowSec,
    bool drawMobPaths,
    const WorldGenUi* worldGenUi,
    std::optional<BrushRingOverlay> brushRing,
    const CraftUi* craftUi,
    std::optional<BuildGhostOverlay> buildGhost,
    const HotbarHudState* hotbarHud,
    const MainMenuUi* mainMenuUi,
    std::optional<PrefabBoundsOverlay> prefabBounds,
    bool prefabEditorMode,
    bool renderWorldScene,
    const LoadingOverlayState* loadingOverlay,
    const ColonyManager* colony,
    const ColonyUi* colonyUi,
    const StorageUi* storageUi,
    std::optional<u32> targetedCrateId,
    const char* clockText,
    const BuildWheelUi* buildWheelUi,
    const SpringSettingsUi* springSettingsUi,
    const std::vector<WaterwheelState>* waterwheels,
    const WaterwheelUi* waterwheelUi,
    std::optional<WaterwheelState> waterwheelGhost) const {
    const i32 safeWidth = std::max(viewportWidth, 1);
    const i32 safeHeight = std::max(viewportHeight, 1);

    struct OverheadLabel {
        f32 screenX = 0.0f;
        f32 screenY = 0.0f;
        std::string line1;
        std::string line2;
        bool highlighted = false;
    };
    std::vector<OverheadLabel> overheadLabels;

    RenderStats stats{};
    Transform camTransform = registry.get<Transform>(cameraEntity);
    const auto* playerController = registry.try_get<PlayerController>(cameraEntity);
    if (playerController && playerController->thirdPerson && renderWorldScene) {
        camTransform.position -= camTransform.forward() * 3.5f;
        camTransform.position.y += 0.45f;
    }
    const auto& camera = registry.get<Camera>(cameraEntity);

    if (renderWorldScene) {
        const f32 aspect = static_cast<f32>(safeWidth) / static_cast<f32>(safeHeight);
        const glm::mat4 viewProj = camera.projectionMatrix(aspect) * camera.viewMatrix(camTransform);
        const Frustum frustum = Frustum::fromViewProj(viewProj);
        const glm::vec3 chunkExtent{static_cast<f32>(kChunkSize)};

        auto projectLabel = [&](const glm::vec3& worldPos,
                                f32 maxDist,
                                std::string line1,
                                std::string line2,
                                bool highlighted) {
            const glm::vec3 delta = worldPos - camTransform.position;
            if (glm::dot(delta, delta) > maxDist * maxDist) {
                return;
            }
            const glm::vec4 clip = viewProj * glm::vec4(worldPos, 1.0f);
            if (clip.w <= 0.1f) {
                return;
            }
            const glm::vec3 ndc = glm::vec3(clip) / clip.w;
            if (ndc.x < -1.05f || ndc.x > 1.05f || ndc.y < -1.05f || ndc.y > 1.05f || ndc.z < -1.0f || ndc.z > 1.0f) {
                return;
            }
            const f32 sx = (ndc.x * 0.5f + 0.5f) * static_cast<f32>(safeWidth);
            const f32 sy = (1.0f - (ndc.y * 0.5f + 0.5f)) * static_cast<f32>(safeHeight);
            overheadLabels.push_back(OverheadLabel{sx, sy, std::move(line1), std::move(line2), highlighted});
        };

    // CPU-expands every visible tree skeleton into two shared instance streams:
    // all boxy branch segments in one buffer, all blocky foliage cubes in another.
    branchInstances_.clear();
    foliageInstances_.clear();
    const auto treeView = registry.view<const TreeEntity>();
    for (const auto [entity, tree] : treeView.each()) {
        const TreeSkeleton& skeleton = tree.skeleton;
        if (skeleton.branches.empty() && skeleton.foliage.empty()) {
            continue;
        }

        glm::mat4 model = glm::translate(glm::mat4{1.0f}, tree.basePos);
        if (tree.falling) {
            const f32 t = std::clamp(tree.fallProgress, 0.0f, 1.0f);
            const f32 eased = t * t;
            const f32 fallAngle = eased * glm::radians(88.0f);
            const glm::vec3 axis{-tree.fallDir.y, 0.0f, tree.fallDir.x};
            if (glm::dot(axis, axis) > 1e-4f) {
                model = glm::rotate(model, fallAngle, glm::normalize(axis));
            }
        } else if (tree.shakeTimer > 0.0f) {
            const f32 wobble = std::sin(tree.shakeTimer * 48.0f) * tree.shakeTimer * 0.45f;
            model = glm::rotate(model, wobble, glm::vec3{0.0f, 0.0f, 1.0f});
            model = glm::rotate(model, wobble * 0.6f, glm::vec3{1.0f, 0.0f, 0.0f});
        }
        model = glm::rotate(model, tree.yawRad, glm::vec3{0.0f, 1.0f, 0.0f});

        glm::vec3 aabbMin{1.0e9f};
        glm::vec3 aabbMax{-1.0e9f};
        for (i32 corner = 0; corner < 8; ++corner) {
            const glm::vec3 local{
                ((corner & 1) != 0) ? skeleton.localBoundsMax.x : skeleton.localBoundsMin.x,
                ((corner & 2) != 0) ? skeleton.localBoundsMax.y : skeleton.localBoundsMin.y,
                ((corner & 4) != 0) ? skeleton.localBoundsMax.z : skeleton.localBoundsMin.z,
            };
            const glm::vec3 world = glm::vec3(model * glm::vec4(local, 1.0f));
            aabbMin = glm::min(aabbMin, world);
            aabbMax = glm::max(aabbMax, world);
        }

        const glm::vec3 toTree = tree.basePos - camTransform.position;
        const f32 distSq = glm::dot(toTree, toTree);
        constexpr f32 kMaxTreeDist = 175.0f;
        if (distSq > kMaxTreeDist * kMaxTreeDist) {
            continue;
        }
        const bool inShadowRange = (distSq < 52.0f * 52.0f);
        if (!inShadowRange && !frustum.intersectsAabb(aabbMin, aabbMax)) {
            continue;
        }
        const bool midLod = (distSq > 55.0f * 55.0f);
        const bool farLod = (distSq > 95.0f * 95.0f);

        const LightChannels lc = unpackLight(tree.light);
        const glm::vec4 lightVec{
            lightLevelToFloat(lc.r),
            lightLevelToFloat(lc.g),
            lightLevelToFloat(lc.b),
            lightLevelToFloat(lc.sky),
        };
        const TreePalette pal = treePaletteFor(tree.species, static_cast<u32>(tree.treeSeed));
        const f32 speciesLayer = pal.foliageLayer;

        auto notchToVec4 = [&](const TreeEntity::ChopNotchSlot& slot) -> glm::vec4 {
            if (!slot.active || slot.hits <= 0) {
                return glm::vec4{0.0f};
            }
            const f32 prog = std::clamp(
                static_cast<f32>(slot.hits) / static_cast<f32>(std::max(1, tree.maxHp)),
                0.18f,
                0.96f);
            return glm::vec4{slot.dirXZ.x, tree.basePos.y + slot.heightLocal, slot.dirXZ.y, prog};
        };
        glm::vec4 trunkChop1 = notchToVec4(tree.chopNotches[0]);
        glm::vec4 trunkChop2 = notchToVec4(tree.chopNotches[1]);
        if (trunkChop1.w <= 0.0f && trunkChop2.w <= 0.0f && tree.hasChopNotch && tree.hp < tree.maxHp) {
            trunkChop1 = glm::vec4{
                tree.chopDirXZ.x,
                tree.basePos.y + tree.chopHeightLocal,
                tree.chopDirXZ.y,
                std::clamp(1.0f - static_cast<f32>(tree.hp) / static_cast<f32>(std::max(1, tree.maxHp)), 0.18f, 0.96f),
            };
        }
        const bool skipBaseTrunk = tree.hasSlicedTrunk && !tree.slicedTrunkMesh.empty();
        bool skippedFirstTrunk = false;
        f32 firstTrunkEndY = 0.0f;
        for (const TreeBranchSegment& branch : skeleton.branches) {
            if (skipBaseTrunk && !skippedFirstTrunk && branch.depth == 0U) {
                skippedFirstTrunk = true;
                firstTrunkEndY = branch.end.y;
                continue;
            }
            if (farLod && branch.depth >= 1U) {
                continue;
            }
            if (midLod && branch.depth >= 2U) {
                continue;
            }
            glm::vec3 bStart = branch.start;
            // Prevent the second trunk segment's `jointSink` in tree.vert from poking down into the carved 3D wedge!
            if (skipBaseTrunk && branch.depth == 0U && bStart.y <= firstTrunkEndY + 0.1f) {
                bStart.y += branch.radiusStart * 0.46f;
            }
            const glm::vec3 start = glm::vec3(model * glm::vec4(bStart, 1.0f));
            const glm::vec3 end = glm::vec3(model * glm::vec4(branch.end, 1.0f));
            glm::vec3 bark = pal.barkColor;
            if (branch.depth == 1U) {
                bark *= 0.92f;
            } else if (branch.depth >= 2U) {
                bark *= 0.82f;
            }
            branchInstances_.push_back(BranchInstanceData{
                glm::vec4{start, branch.radiusStart},
                glm::vec4{end, branch.radiusEnd},
                glm::vec4{bark, static_cast<f32>(branch.phase) / 15.0f},
                lightVec,
                (branch.depth == 0U) ? trunkChop1 : glm::vec4{0.0f},
                (branch.depth == 0U) ? trunkChop2 : glm::vec4{0.0f},
            });
        }

        const glm::vec3 foliageTint = pal.foliageTint;
        const std::size_t foliageStep = farLod ? 3U : (midLod ? 2U : 1U);
        const f32 foliageScale = farLod ? 1.48f : (midLod ? 1.24f : 1.0f);
        for (std::size_t ci = 0; ci < skeleton.foliage.size(); ci += foliageStep) {
            const TreeFoliageCluster& cluster = skeleton.foliage[ci];
            const glm::vec3 center = glm::vec3(model * glm::vec4(cluster.center, 1.0f));
            const glm::vec3 crown = glm::vec3(model * glm::vec4(cluster.crownCenter, 1.0f));
            foliageInstances_.push_back(FoliageInstanceData{
                glm::vec4{center, cluster.radius * foliageScale},
                glm::vec4{crown, cluster.rotationRad},
                glm::vec4{foliageTint, cluster.shade},
                lightVec,
                glm::vec4{
                    static_cast<f32>(cluster.phase) / 15.0f,
                    speciesLayer,
                    static_cast<f32>(cluster.variant),
                    tree.growth,
                },
            });
        }
    }

    // Also render branches & foliage canopy attached to freshly felled ragdoll trees until first split
    const auto felledCanopyView = registry.view<const FelledLogEntity>();
    for (const auto [entity, fle] : felledCanopyView.each()) {
        if (!fle.hasCanopy || (fle.canopySkeleton.branches.empty() && fle.canopySkeleton.foliage.empty())) {
            continue;
        }
        const FelledLog& log = fle.log;
        if (glm::length(log.posB - log.posA) < 0.05f) continue;

        glm::mat4 model = log.baseWorldMatrix();
        if (log.shakeTimer > 0.0f) {
            const glm::vec3 shakeRight = log.orientation * glm::vec3{1.0f, 0.0f, 0.0f};
            const glm::vec3 shakeOffset = shakeRight * (std::sin(log.shakeTimer * 48.0f) * 0.05f * (log.shakeTimer / 0.18f));
            model[3] += glm::vec4{shakeOffset, 0.0f};
        }
        model = glm::rotate(model, fle.canopyYawRad, glm::vec3{0.0f, 1.0f, 0.0f});

        const LightChannels lc = unpackLight(fle.light);
        const glm::vec4 lightVec{
            lightLevelToFloat(lc.r),
            lightLevelToFloat(lc.g),
            lightLevelToFloat(lc.b),
            lightLevelToFloat(lc.sky),
        };
        const TreePalette pal = treePaletteFor(log.species, log.treeSeed);
        const f32 speciesLayer = pal.foliageLayer;

        for (const TreeBranchSegment& branch : fle.canopySkeleton.branches) {
            const glm::vec3 start = glm::vec3(model * glm::vec4(branch.start, 1.0f));
            const glm::vec3 end = glm::vec3(model * glm::vec4(branch.end, 1.0f));
            glm::vec3 bark = pal.barkColor;
            if (branch.depth == 1U) bark *= 0.92f;
            else if (branch.depth >= 2U) bark *= 0.82f;
            if (log.highlighted) bark = bark * 1.38f + glm::vec3{0.08f};
            branchInstances_.push_back(BranchInstanceData{
                glm::vec4{start, branch.radiusStart},
                glm::vec4{end, branch.radiusEnd},
                glm::vec4{bark, static_cast<f32>(branch.phase) / 15.0f},
                lightVec,
            });
        }

        const glm::vec3 foliageTint = pal.foliageTint;
        for (const TreeFoliageCluster& cluster : fle.canopySkeleton.foliage) {
            const glm::vec3 center = glm::vec3(model * glm::vec4(cluster.center, 1.0f));
            const glm::vec3 crown = glm::vec3(model * glm::vec4(cluster.crownCenter, 1.0f));
            foliageInstances_.push_back(FoliageInstanceData{
                glm::vec4{center, cluster.radius},
                glm::vec4{crown, cluster.rotationRad},
                glm::vec4{foliageTint, cluster.shade},
                lightVec,
                glm::vec4{
                    static_cast<f32>(cluster.phase) / 15.0f,
                    speciesLayer,
                    static_cast<f32>(cluster.variant),
                    fle.canopyGrowth,
                },
            });
        }
    }

    auto uploadTreeInstances = []<typename T>(
                                   InstancedTreeMesh& mesh,
                                   const std::vector<T>& instances) noexcept -> u32 {
        if (instances.empty()) {
            return 0U;
        }
        const auto count = static_cast<u32>(instances.size());
        if (count > mesh.instanceCapacity) {
            mesh.instanceCapacity = std::max(count, mesh.instanceCapacity * 2U);
            glNamedBufferData(
                mesh.instanceVbo.id(),
                static_cast<GLsizeiptr>(mesh.instanceCapacity * sizeof(T)),
                nullptr,
                GL_DYNAMIC_DRAW);
        }
        glNamedBufferSubData(
            mesh.instanceVbo.id(),
            0,
            static_cast<GLsizeiptr>(count * sizeof(T)),
            instances.data());
        return count;
    };
    // Push leftover stumps straight into branchInstances_ ONLY when not using a sliced diagonal mesh!
    for (const auto [entity, stump] : registry.view<const TreeStumpEntity>().each()) {
        if (stump.hasSlicedMesh && !stump.slicedMesh.empty()) {
            continue;
        }
        const glm::vec3 barkCol = treePaletteFor(stump.species, stump.treeSeed).barkColor;
        const LightChannels lc = unpackLight(stump.light);
        const glm::vec4 lightVec{
            lightLevelToFloat(lc.r), lightLevelToFloat(lc.g),
            lightLevelToFloat(lc.b), lightLevelToFloat(lc.sky),
        };
        branchInstances_.push_back(BranchInstanceData{
            glm::vec4{stump.basePos, stump.radius * 1.12f},
            glm::vec4{stump.basePos + glm::vec3{0.0f, stump.height, 0.0f}, stump.radius},
            glm::vec4{barkCol, 0.0f},
            lightVec,
            glm::vec4{0.0f},
        });
    }

    const u32 branchCount = uploadTreeInstances(branchMesh_, branchInstances_);
    const u32 foliageCount = uploadTreeInstances(foliageMesh_, foliageInstances_);

    // ---------------- Pass 0: Directional Sun Shadow Map ----------------
    const bool shadowsEnabled = (daylight.sunIntensity >= 0.1f);
    glm::mat4 lightSpace{1.0f};
    const auto chunkView = registry.view<const ChunkTag, const ChunkGpuMesh>();
    const auto terrainView = registry.view<const TerrainChunkTag, const TerrainChunkGpuMesh>();
    const auto terrain3dView = registry.view<const TerrainChunk3DTag, const TerrainChunkGpuMesh>();

    if (shadowsEnabled) {
        constexpr f32 kShadowHalfExtent = 56.0f;
        const glm::vec3 sunDir = glm::normalize(daylight.sunDir);
        const glm::vec3 upHint = (std::abs(sunDir.y) > 0.95f)
            ? glm::vec3{0.0f, 0.0f, 1.0f}
            : glm::vec3{0.0f, 1.0f, 0.0f};
        const glm::mat4 lightRotView = glm::lookAt(sunDir * 140.0f, glm::vec3{0.0f}, upHint);

        // Snap shadow frustum center to shadow-texel grid to prevent shimmering when moving
        const f32 worldUnitsPerTexel = (kShadowHalfExtent * 2.0f) / static_cast<f32>(kShadowMapSize);
        glm::vec3 snappedLightTarget = glm::vec3(lightRotView * glm::vec4(camTransform.position, 1.0f));
        snappedLightTarget.x = std::floor(snappedLightTarget.x / worldUnitsPerTexel) * worldUnitsPerTexel;
        snappedLightTarget.y = std::floor(snappedLightTarget.y / worldUnitsPerTexel) * worldUnitsPerTexel;
        const glm::vec3 worldFocus = glm::vec3(glm::inverse(lightRotView) * glm::vec4(snappedLightTarget, 1.0f));

        const glm::mat4 lightView = glm::lookAt(worldFocus + sunDir * 140.0f, worldFocus, upHint);
        const glm::mat4 lightProj = glm::ortho(
            -kShadowHalfExtent, kShadowHalfExtent,
            -kShadowHalfExtent, kShadowHalfExtent,
            1.0f, 340.0f);
        lightSpace = lightProj * lightView;
        const Frustum shadowFrustum = Frustum::fromViewProj(lightSpace);

        glBindFramebuffer(GL_FRAMEBUFFER, shadowFbo_.id());
        glViewport(0, 0, kShadowMapSize, kShadowMapSize);
        glClear(GL_DEPTH_BUFFER_BIT);
        glEnable(GL_DEPTH_TEST);
        glPolygonMode(GL_FRONT_AND_BACK, GL_FILL);

        // Opaque voxel chunks into shadow map
        glUseProgram(shadowProgram_.id());
        glProgramUniformMatrix4fv(
            shadowProgram_.id(), locShadowLightSpace_, 1, GL_FALSE, glm::value_ptr(lightSpace));
        for (const auto [entity, tag, gpuMesh] : chunkView.each()) {
            if (gpuMesh.opaque.empty()) {
                continue;
            }
            const glm::vec3 origin{
                static_cast<f32>(tag.coord.x * kChunkSize),
                static_cast<f32>(tag.coord.y * kChunkSize),
                static_cast<f32>(tag.coord.z * kChunkSize),
            };
            if (!shadowFrustum.intersectsAabb(origin, origin + chunkExtent)) {
                continue;
            }
            glProgramUniform3fv(
                shadowProgram_.id(), locShadowChunkOrigin_, 1, glm::value_ptr(origin));
            glBindVertexArray(gpuMesh.opaque.vao.id());
            glDrawElements(
                GL_TRIANGLES,
                static_cast<GLsizei>(gpuMesh.opaque.indexCount),
                GL_UNSIGNED_INT,
                nullptr);
        }

        // Heightmap Overworld + 3D voxel Surface Nets terrain chunks into shadow map
        if (terrainView.begin() != terrainView.end() || terrain3dView.begin() != terrain3dView.end()) {
            glUseProgram(shadowTerrainProgram_.id());
            glProgramUniformMatrix4fv(
                shadowTerrainProgram_.id(), locShadowTerrainLightSpace_, 1, GL_FALSE,
                glm::value_ptr(lightSpace));
            for (const auto [entity, tag, gpuMesh] : terrainView.each()) {
                if (gpuMesh.terrain.empty()) {
                    continue;
                }
                const glm::vec3 origin{
                    static_cast<f32>(tag.coord.x * kChunkSize),
                    0.0f,
                    static_cast<f32>(tag.coord.z * kChunkSize),
                };
                const glm::vec3 mn{origin.x, tag.minHeight - 1.0f, origin.z};
                const glm::vec3 mx{origin.x + chunkExtent.x, tag.maxHeight + 1.0f, origin.z + chunkExtent.z};
                if (!shadowFrustum.intersectsAabb(mn, mx)) {
                    continue;
                }
                glProgramUniform3fv(
                    shadowTerrainProgram_.id(), locShadowTerrainChunkOrigin_, 1, glm::value_ptr(origin));
                glBindVertexArray(gpuMesh.terrain.vao.id());
                glDrawElements(
                    GL_TRIANGLES,
                    static_cast<GLsizei>(gpuMesh.terrain.indexCount),
                    GL_UNSIGNED_INT,
                    nullptr);
            }

            for (const auto [entity, tag, gpuMesh] : terrain3dView.each()) {
                if (gpuMesh.terrain.empty()) {
                    continue;
                }
                const glm::vec3 origin{
                    static_cast<f32>(tag.coord.x * kChunkSize),
                    static_cast<f32>(tag.coord.y * kChunkSize),
                    static_cast<f32>(tag.coord.z * kChunkSize),
                };
                if (!shadowFrustum.intersectsAabb(origin, origin + chunkExtent)) {
                    continue;
                }
                glProgramUniform3fv(
                    shadowTerrainProgram_.id(), locShadowTerrainChunkOrigin_, 1, glm::value_ptr(origin));
                glBindVertexArray(gpuMesh.terrain.vao.id());
                glDrawElements(
                    GL_TRIANGLES,
                    static_cast<GLsizei>(gpuMesh.terrain.indexCount),
                    GL_UNSIGNED_INT,
                    nullptr);
            }
        }

        // Instanced boxy branches and blocky foliage into shadow map.
        if (branchCount > 0U || foliageCount > 0U) {
            glUseProgram(shadowTreeProgram_.id());
            glProgramUniformMatrix4fv(
                shadowTreeProgram_.id(), locShadowTreeLightSpace_, 1, GL_FALSE,
                glm::value_ptr(lightSpace));
            glProgramUniform1f(
                shadowTreeProgram_.id(), locShadowTreeTimeSec_, static_cast<f32>(nowSec));
            glBindTextureUnit(0, foliageArray_.id());

            glEnable(GL_CULL_FACE);
            glProgramUniform1i(shadowTreeProgram_.id(), locShadowTreeIsFoliage_, 0);
            if (branchCount > 0U) {
                glBindVertexArray(branchMesh_.vao.id());
                glDrawElementsInstanced(
                    GL_TRIANGLES,
                    static_cast<GLsizei>(branchMesh_.indexCount),
                    GL_UNSIGNED_INT,
                    nullptr,
                    static_cast<GLsizei>(branchCount));
            }

            // Foliage blocks are double-sided; alpha cutout creates dappled shadows.
            glDisable(GL_CULL_FACE);
            glProgramUniform1i(shadowTreeProgram_.id(), locShadowTreeIsFoliage_, 1);
            if (foliageCount > 0U) {
                glBindVertexArray(foliageMesh_.vao.id());
                glDrawElementsInstanced(
                    GL_TRIANGLES,
                    static_cast<GLsizei>(foliageMesh_.indexCount),
                    GL_UNSIGNED_INT,
                    nullptr,
                    static_cast<GLsizei>(foliageCount));
            }
            glEnable(GL_CULL_FACE);
        }

        glBindFramebuffer(GL_FRAMEBUFFER, 0);
    }

    glViewport(0, 0, safeWidth, safeHeight);
    glClearColor(daylight.skyColor.r, daylight.skyColor.g, daylight.skyColor.b, 1.0f);
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);

    if (daylight.showSky) {
        const glm::mat4 inverseViewProj = glm::inverse(viewProj);
        glProgramUniformMatrix4fv(skyProgram_.id(), glGetUniformLocation(skyProgram_.id(), "u_InverseViewProj"),
            1, GL_FALSE, glm::value_ptr(inverseViewProj));
        glProgramUniform3fv(skyProgram_.id(), glGetUniformLocation(skyProgram_.id(), "u_CameraPos"),
            1, glm::value_ptr(camTransform.position));
        glProgramUniform3fv(skyProgram_.id(), glGetUniformLocation(skyProgram_.id(), "u_SunDir"),
            1, glm::value_ptr(daylight.sunDir));
        glProgramUniform3fv(skyProgram_.id(), glGetUniformLocation(skyProgram_.id(), "u_SkyColor"),
            1, glm::value_ptr(daylight.skyColor));
        glProgramUniform1i(skyProgram_.id(), glGetUniformLocation(skyProgram_.id(), "u_Night"), daylight.night ? 1 : 0);
        glDisable(GL_DEPTH_TEST);
        glDisable(GL_CULL_FACE);
        glPolygonMode(GL_FRONT_AND_BACK, GL_FILL);
        glUseProgram(skyProgram_.id());
        glBindVertexArray(skyVao_.id());
        glDrawArrays(GL_TRIANGLES, 0, 3);
        glEnable(GL_CULL_FACE);
    }

    glEnable(GL_DEPTH_TEST);
    glPolygonMode(GL_FRONT_AND_BACK, wireframe ? GL_LINE : GL_FILL);
    glBindTextureUnit(1, shadowDepthTex_.id());

    glUseProgram(voxelProgram_.id());
    glProgramUniformMatrix4fv(
        voxelProgram_.id(), locViewProj_, 1, GL_FALSE, glm::value_ptr(viewProj));
    glProgramUniform3fv(
        voxelProgram_.id(), locCameraPos_, 1, glm::value_ptr(camTransform.position));
    glProgramUniform3fv(
        voxelProgram_.id(), locSkyColor_, 1, glm::value_ptr(daylight.skyColor));
    glProgramUniform3fv(
        voxelProgram_.id(), locSunDir_, 1, glm::value_ptr(daylight.sunDir));
    glProgramUniform1f(voxelProgram_.id(), locSunIntensity_, daylight.sunIntensity);
    glProgramUniform1f(voxelProgram_.id(), locFogStart_, daylight.fogStart);
    glProgramUniform1f(voxelProgram_.id(), locFogEnd_, daylight.fogEnd);
    glProgramUniformMatrix4fv(
        voxelProgram_.id(), locVoxelLightSpace_, 1, GL_FALSE, glm::value_ptr(lightSpace));
    glProgramUniform1i(voxelProgram_.id(), locVoxelShadowsEnabled_, shadowsEnabled ? 1 : 0);

    waterDraws_.clear();
    terrainWaterDraws_.clear();

    // ---------------- Pass 1A: Valheim-style Overworld Heightmap + 3D Surface Nets chunks ----------------
    if (terrainView.begin() != terrainView.end() || terrain3dView.begin() != terrain3dView.end()) {
        glUseProgram(terrainProgram_.id());
        glProgramUniformMatrix4fv(
            terrainProgram_.id(), locTerrainViewProj_, 1, GL_FALSE, glm::value_ptr(viewProj));
        glProgramUniform3fv(
            terrainProgram_.id(), locTerrainCameraPos_, 1, glm::value_ptr(camTransform.position));
        glProgramUniform3fv(
            terrainProgram_.id(), locTerrainSkyColor_, 1, glm::value_ptr(daylight.skyColor));
        glProgramUniform3fv(
            terrainProgram_.id(), locTerrainSunDir_, 1, glm::value_ptr(daylight.sunDir));
        glProgramUniform1f(terrainProgram_.id(), locTerrainSunIntensity_, daylight.sunIntensity);
        glProgramUniform1f(terrainProgram_.id(), locTerrainFogStart_, daylight.fogStart);
        glProgramUniform1f(terrainProgram_.id(), locTerrainFogEnd_, daylight.fogEnd);
        glProgramUniform1f(terrainProgram_.id(), locTerrainWaterLevel_, daylight.waterLevel);
        glProgramUniform1f(terrainProgram_.id(), locTerrainSnowLevel_, daylight.snowLevel);
        glProgramUniform1f(terrainProgram_.id(), locTerrainTimeSec_, static_cast<f32>(nowSec));
        glProgramUniform1i(terrainProgram_.id(), locTerrainIsWaterPass_, 0);
        glProgramUniform1f(terrainProgram_.id(), locTerrainLowPolyAmount_,
            worldGenUi != nullptr ? worldGenUi->draft().lowPolyAmount : 0.0f);
        glProgramUniform1i(terrainProgram_.id(), locTerrainMoistureDebug_, daylight.moistureDebug ? 1 : 0);
        if (locTerrainIsMinePass_ >= 0) {
            glProgramUniform1i(terrainProgram_.id(), locTerrainIsMinePass_, daylight.isMineLayer ? 1 : 0);
        }
        if (daylight.isMineLayer && locTerrainPointLightCount_ >= 0 &&
            locTerrainPointLights_ >= 0 && locTerrainPointLightColors_ >= 0) {
            std::array<glm::vec4, 32> ptLights{};
            std::array<glm::vec3, 32> ptColors{};
            int ptCount = 0;
            // Light 0: Player personal cavern lantern
            ptLights[static_cast<std::size_t>(ptCount)] =
                glm::vec4{camTransform.position + glm::vec3{0.0f, -0.22f, 0.0f}, 16.5f};
            ptColors[static_cast<std::size_t>(ptCount)] = glm::vec3{1.00f, 0.86f, 0.68f};
            ++ptCount;

            // Mine Shaft Exit Pillars (cool-gold beacon glow so exits are easy to spot)
            if (daylight.mineShafts != nullptr) {
                for (const glm::vec3& sp : *daylight.mineShafts) {
                    if (ptCount >= 32) break;
                    const glm::vec3 lp = sp + glm::vec3{0.0f, 1.85f, 0.0f};
                    if (glm::length(lp - camTransform.position) > 65.0f) continue;
                    ptLights[static_cast<std::size_t>(ptCount)] = glm::vec4{lp, 14.5f};
                    ptColors[static_cast<std::size_t>(ptCount)] = glm::vec3{0.58f, 0.90f, 1.00f};
                    ++ptCount;
                }
            }

            // Placed Torches (sorted by distance, warm flickering firelight)
            if (daylight.mineTorches != nullptr && !daylight.mineTorches->empty()) {
                std::vector<std::pair<f32, glm::vec3>> sortedTorches;
                sortedTorches.reserve(daylight.mineTorches->size());
                for (const glm::vec3& tp : *daylight.mineTorches) {
                    const glm::vec3 d = tp - camTransform.position;
                    const f32 distSq = glm::dot(d, d);
                    if (distSq <= 75.0f * 75.0f) {
                        sortedTorches.emplace_back(distSq, tp);
                    }
                }
                std::sort(sortedTorches.begin(), sortedTorches.end(),
                    [](const auto& a, const auto& b) noexcept { return a.first < b.first; });
                for (std::size_t ti = 0; ti < sortedTorches.size() && ptCount < 32; ++ti) {
                    const glm::vec3& tp = sortedTorches[ti].second;
                    const f32 flicker = 0.92f + 0.08f * std::sin(static_cast<f32>(nowSec) * 9.5f + tp.x * 3.1f + tp.z * 2.7f);
                    ptLights[static_cast<std::size_t>(ptCount)] =
                        glm::vec4{tp + glm::vec3{0.0f, 1.05f, 0.0f}, 17.0f * flicker};
                    ptColors[static_cast<std::size_t>(ptCount)] =
                        glm::vec3{1.00f, 0.64f, 0.26f} * (1.15f * flicker);
                    ++ptCount;
                }
            }

            glProgramUniform1i(terrainProgram_.id(), locTerrainPointLightCount_, ptCount);
            glProgramUniform4fv(terrainProgram_.id(), locTerrainPointLights_, ptCount, glm::value_ptr(ptLights[0]));
            glProgramUniform3fv(terrainProgram_.id(), locTerrainPointLightColors_, ptCount, glm::value_ptr(ptColors[0]));
        } else if (locTerrainPointLightCount_ >= 0) {
            glProgramUniform1i(terrainProgram_.id(), locTerrainPointLightCount_, 0);
        }
        glProgramUniformMatrix4fv(
            terrainProgram_.id(), locTerrainLightSpace_, 1, GL_FALSE, glm::value_ptr(lightSpace));
        glProgramUniform1i(terrainProgram_.id(), locTerrainShadowsEnabled_, shadowsEnabled ? 1 : 0);

        for (const auto [entity, tag, gpuMesh] : terrainView.each()) {
            if (gpuMesh.empty()) {
                continue;
            }
            ++stats.chunksTotal;

            const glm::vec3 origin{
                static_cast<f32>(tag.coord.x * kChunkSize),
                0.0f,
                static_cast<f32>(tag.coord.z * kChunkSize),
            };
            const glm::vec3 mn{origin.x, std::min(tag.minHeight, daylight.waterLevel) - 1.0f, origin.z};
            const glm::vec3 mx{origin.x + chunkExtent.x, std::max(tag.maxHeight, daylight.waterLevel) + 1.0f, origin.z + chunkExtent.z};
            if (!frustum.intersectsAabb(mn, mx)) {
                ++stats.chunksCulled;
                continue;
            }
            ++stats.chunksDrawn;

            if (!gpuMesh.water.empty()) {
                const glm::vec3 center{origin.x + 8.0f, daylight.waterLevel, origin.z + 8.0f};
                const glm::vec3 d = center - camTransform.position;
                terrainWaterDraws_.push_back(WaterDraw{&gpuMesh.water, origin, glm::dot(d, d)});
            }

            if (gpuMesh.terrain.empty()) {
                continue;
            }

            glProgramUniform3fv(
                terrainProgram_.id(), locTerrainChunkOrigin_, 1, glm::value_ptr(origin));
            glBindVertexArray(gpuMesh.terrain.vao.id());
            glDrawElements(
                GL_TRIANGLES,
                static_cast<GLsizei>(gpuMesh.terrain.indexCount),
                GL_UNSIGNED_INT,
                nullptr);
            stats.trianglesDrawn += gpuMesh.terrain.indexCount / 3U;
        }

        // 3D voxel Surface Nets chunks (same terrain program, 3D origin + culling).
        for (const auto [entity, tag, gpuMesh] : terrain3dView.each()) {
            if (gpuMesh.empty()) {
                continue;
            }
            ++stats.chunksTotal;

            const glm::vec3 origin{
                static_cast<f32>(tag.coord.x * kChunkSize),
                static_cast<f32>(tag.coord.y * kChunkSize),
                static_cast<f32>(tag.coord.z * kChunkSize),
            };
            if (!frustum.intersectsAabb(origin, origin + chunkExtent)) {
                ++stats.chunksCulled;
                continue;
            }
            ++stats.chunksDrawn;

            // Queue Surface Nets water sub-mesh (even for pure-ocean chunks with empty terrain!).
            if (!gpuMesh.water.empty()) {
                const glm::vec3 center = origin + chunkExtent * 0.5f;
                const glm::vec3 d = center - camTransform.position;
                terrainWaterDraws_.push_back(WaterDraw{&gpuMesh.water, origin, glm::dot(d, d)});
            }

            if (gpuMesh.terrain.empty()) {
                continue;
            }

            glProgramUniform3fv(
                terrainProgram_.id(), locTerrainChunkOrigin_, 1, glm::value_ptr(origin));
            glBindVertexArray(gpuMesh.terrain.vao.id());
            glDrawElements(
                GL_TRIANGLES,
                static_cast<GLsizei>(gpuMesh.terrain.indexCount),
                GL_UNSIGNED_INT,
                nullptr);
            stats.trianglesDrawn += gpuMesh.terrain.indexCount / 3U;
        }
    }

    // ---------------- Pass 1B: Voxel Mine/Dungeon opaque geometry ----------------
    if (chunkView.begin() != chunkView.end()) {
        glUseProgram(voxelProgram_.id());
        glProgramUniform1f(voxelProgram_.id(), locAlpha_, 1.0f);

        for (const auto [entity, tag, gpuMesh] : chunkView.each()) {
            if (gpuMesh.empty()) {
                continue;
            }
            ++stats.chunksTotal;

            const glm::vec3 origin{
                static_cast<f32>(tag.coord.x * kChunkSize),
                static_cast<f32>(tag.coord.y * kChunkSize),
                static_cast<f32>(tag.coord.z * kChunkSize),
            };

            if (!frustum.intersectsAabb(origin, origin + chunkExtent)) {
                ++stats.chunksCulled;
                continue;
            }
            ++stats.chunksDrawn;

            if (!gpuMesh.water.empty()) {
                const glm::vec3 d = (origin + chunkExtent * 0.5f) - camTransform.position;
                waterDraws_.push_back(WaterDraw{&gpuMesh.water, origin, glm::dot(d, d)});
            }

            if (gpuMesh.opaque.empty()) {
                continue;
            }

            glProgramUniform3fv(
                voxelProgram_.id(), locChunkOrigin_, 1, glm::value_ptr(origin));

            glBindVertexArray(gpuMesh.opaque.vao.id());
            glDrawElements(
                GL_TRIANGLES,
                static_cast<GLsizei>(gpuMesh.opaque.indexCount),
                GL_UNSIGNED_INT,
                nullptr);

            stats.trianglesDrawn += gpuMesh.opaque.indexCount / 3U;
        }
    }

    // ---------------- Pass 1.5: opaque cube mob entities ----------------
    {
        const auto mobView = registry.view<const MobBody, const MobVisual>();
        bool boundEntityShader = false;

        for (const auto [entity, mob, vis] : mobView.each()) {
            const glm::vec3 halfExt{vis.size.x * 0.5f, 0.0f, vis.size.z * 0.5f};
            const glm::vec3 minPt = mob.body.position - halfExt;
            const glm::vec3 maxPt = mob.body.position + glm::vec3{halfExt.x, vis.size.y, halfExt.z};
            if (!frustum.intersectsAabb(minPt, maxPt)) {
                continue;
            }

            if (!boundEntityShader) {
                glUseProgram(entityProgram_.id());
                glProgramUniformMatrix4fv(
                    entityProgram_.id(), locEntityViewProj_, 1, GL_FALSE, glm::value_ptr(viewProj));
                glProgramUniform3fv(
                    entityProgram_.id(), locEntityCameraPos_, 1, glm::value_ptr(camTransform.position));
                glProgramUniform3fv(
                    entityProgram_.id(), locEntitySkyColor_, 1, glm::value_ptr(daylight.skyColor));
                glProgramUniform3fv(
                    entityProgram_.id(), locEntitySunDir_, 1, glm::value_ptr(daylight.sunDir));
                glProgramUniform1f(entityProgram_.id(), locEntitySunIntensity_, daylight.sunIntensity);
                glProgramUniform1f(entityProgram_.id(), locEntityFogStart_, daylight.fogStart);
                glProgramUniform1f(entityProgram_.id(), locEntityFogEnd_, daylight.fogEnd);
                glProgramUniformMatrix4fv(
                    entityProgram_.id(), locEntityLightSpace_, 1, GL_FALSE, glm::value_ptr(lightSpace));
                glProgramUniform1i(
                    entityProgram_.id(), locEntityShadowsEnabled_, shadowsEnabled ? 1 : 0);
                glBindVertexArray(cubeVao_.id());
                boundEntityShader = true;
            }

            glm::mat4 model = glm::translate(glm::mat4{1.0f}, mob.body.position);
            if (const auto* ai = registry.try_get<WanderAi>(entity)) {
                if (ai->walking) {
                    const f32 yaw = std::atan2(ai->moveDirX, ai->moveDirZ);
                    model = glm::rotate(model, yaw, glm::vec3{0.0f, 1.0f, 0.0f});
                }
            }
            model = glm::scale(model, vis.size);

            const LightChannels lc = unpackLight(vis.light);
            const glm::vec3 blockLight{
                lightLevelToFloat(lc.r),
                lightLevelToFloat(lc.g),
                lightLevelToFloat(lc.b),
            };
            const f32 skyLight = lightLevelToFloat(lc.sky);

            glProgramUniformMatrix4fv(
                entityProgram_.id(), locEntityModel_, 1, GL_FALSE, glm::value_ptr(model));
            glProgramUniform3fv(entityProgram_.id(), locEntityColor_, 1, glm::value_ptr(vis.color));
            glProgramUniform3fv(
                entityProgram_.id(), locEntityBlockLight_, 1, glm::value_ptr(blockLight));
            glProgramUniform1f(entityProgram_.id(), locEntitySkyLight_, skyLight);

            glDrawArrays(GL_TRIANGLES, 0, static_cast<GLsizei>(kUnitCubeVerts.size()));
            stats.trianglesDrawn += static_cast<u32>(kUnitCubeVerts.size() / 3U);
        }

        if (playerController && playerController->thirdPerson) {
            glUseProgram(entityProgram_.id());
            glProgramUniformMatrix4fv(entityProgram_.id(), locEntityViewProj_, 1, GL_FALSE, glm::value_ptr(viewProj));
            glProgramUniform3fv(entityProgram_.id(), locEntityCameraPos_, 1, glm::value_ptr(camTransform.position));
            glProgramUniform3fv(entityProgram_.id(), locEntitySkyColor_, 1, glm::value_ptr(daylight.skyColor));
            glProgramUniform3fv(entityProgram_.id(), locEntitySunDir_, 1, glm::value_ptr(daylight.sunDir));
            glProgramUniform1f(entityProgram_.id(), locEntitySunIntensity_, daylight.sunIntensity);
            glProgramUniform1f(entityProgram_.id(), locEntityFogStart_, daylight.fogStart);
            glProgramUniform1f(entityProgram_.id(), locEntityFogEnd_, daylight.fogEnd);
            glProgramUniformMatrix4fv(entityProgram_.id(), locEntityLightSpace_, 1, GL_FALSE, glm::value_ptr(lightSpace));
            glProgramUniform1i(entityProgram_.id(), locEntityShadowsEnabled_, shadowsEnabled ? 1 : 0);
            glProgramUniform3f(entityProgram_.id(), locEntityBlockLight_, 0.0f, 0.0f, 0.0f);
            glProgramUniform1f(entityProgram_.id(), locEntitySkyLight_, 1.0f);
            glBindVertexArray(cubeVao_.id());
            const glm::vec3 forward = camTransform.forwardXZ();
            glm::mat4 root = glm::translate(glm::mat4{1.0f}, playerController->body.position);
            root = glm::rotate(root, std::atan2(forward.x, forward.z), glm::vec3{0, 1, 0});
            auto pose=playerAnimationPose(animations_, playerController->walkPhase, playerController->walkBlend,
                playerController->actionPhase, playerController->actionBlend, static_cast<f32>(nowSec), camTransform.pitchDeg,
                playerController->holdStyle, &playerController->swing);
            if (playerController->carriedLogCount > 0) {
                // Raise left arm up onto the shoulder to support carried logs (The Forest stance!)
                pose[5].rotation = {-58.0f, -12.0f, -18.0f};
                pose[6].rotation = {-72.0f, 0.0f, 0.0f};
            }
            const auto rig=evaluateRig(AnimationTarget::PlayerIdle,pose);
            const auto& nodes=animationRig(AnimationTarget::PlayerIdle);
            for (std::size_t i=0;i<nodes.size();++i) {
                if (nodes[i].boxSize.x <= 0) continue;
                setSkinNode(static_cast<i32>(i));
                const glm::mat4 model=glm::scale(glm::translate(root*rig[i],nodes[i].boxOffset),nodes[i].boxSize);
                glProgramUniformMatrix4fv(entityProgram_.id(),locEntityModel_,1,GL_FALSE,glm::value_ptr(model));
                glProgramUniform3fv(entityProgram_.id(),locEntityColor_,1,glm::value_ptr(nodes[i].color));
                glDrawArrays(GL_TRIANGLES,0,static_cast<GLsizei>(kUnitCubeVerts.size()));
                stats.trianglesDrawn += static_cast<u32>(kUnitCubeVerts.size()/3U);
            }
            setSkinNode(-1);
            for (const auto& detail : playerDetails()) {
                const glm::mat4 model=playerDetailModel(root*rig[detail.node],detail);
                glProgramUniformMatrix4fv(entityProgram_.id(),locEntityModel_,1,GL_FALSE,glm::value_ptr(model));
                glProgramUniform3fv(entityProgram_.id(),locEntityColor_,1,glm::value_ptr(detail.color));
                glDrawArrays(GL_TRIANGLES,0,static_cast<GLsizei>(kUnitCubeVerts.size()));
                stats.trianglesDrawn += static_cast<u32>(kUnitCubeVerts.size()/3U);
            }
            const ToolType held = toolForHotbarSlot(playerController->hotbarIndex);
            if (playerController->carriedLogCount == 0 && held >= ToolType::Axe && held <= ToolType::Chisel) {
                glm::mat4 grip = root * toolGrip(rig);
                const auto profile = assetCatalog_ ? assetCatalog_->profileFor(held) :
                    static_cast<AssetProfile>(static_cast<u8>(held));
                const auto target = profileTarget(profile);
                if (playerController->holdStyle == HoldStyle::Empty &&
                target != AnimationTarget::Count && animations_ && animations_->get(target)) {
                    const auto& clip = *animations_->get(target);
                    const f32 f = playerController->actionBlend > .01f ?
                        playerController->actionPhase/6.2831853f*static_cast<f32>(clip.frames) : 0;
                    grip *= evaluateRig(target,sampleAnimation(clip,f,true))[0];
                }
                if (const auto* mesh=importedTool(held)) {
                    const glm::vec3 color{.55f,.58f,.62f};
                    glProgramUniformMatrix4fv(entityProgram_.id(),locEntityModel_,1,GL_FALSE,glm::value_ptr(grip));
                    glProgramUniform3fv(entityProgram_.id(),locEntityColor_,1,glm::value_ptr(color));
                    glBindVertexArray(mesh->vao.id());
                    glDrawArrays(GL_TRIANGLES,0,static_cast<GLsizei>(mesh->vertexCount));
                    stats.trianglesDrawn+=mesh->vertexCount/3U;
                } else {
                constexpr std::array<glm::vec3,5> colors{{{.44f,.25f,.12f},{.20f,.12f,.07f},{.39f,.45f,.49f},{.69f,.75f,.78f},{.55f,.37f,.18f}}};
                const auto& parts=toolMeshes_[static_cast<std::size_t>(held)-1U];
                for (std::size_t i=0;i<parts.size();++i) {
                    if (!parts[i].vertexCount) continue;
                    glProgramUniformMatrix4fv(entityProgram_.id(),locEntityModel_,1,GL_FALSE,glm::value_ptr(grip));
                    glProgramUniform3fv(entityProgram_.id(),locEntityColor_,1,glm::value_ptr(colors[i]));
                    glBindVertexArray(parts[i].vao.id());
                    glDrawArrays(GL_TRIANGLES,0,static_cast<GLsizei>(parts[i].vertexCount));
                    stats.trianglesDrawn += parts[i].vertexCount/3U;
                }
                }
                glBindVertexArray(cubeVao_.id());
            }
            // Third-person carried log seated snugly on the shoulder with flush pixelated end caps!
            // Note: kUnitCubeVerts spans Y in [0, 1], so shift by -0.5*len to center on the shoulder.
            if (playerController->carriedLogCount > 0) {
                const auto& slot = playerController->carriedLogs[0];
                const glm::vec3 bark = treePaletteFor(slot.species, slot.treeSeed).barkColor;
                const glm::vec3 endCol = glm::mix(bark, glm::vec3{0.82f, 0.68f, 0.46f}, 0.58f);
                const f32 rad = 0.375f; // Exact flush match to placed Pillar & Beam cross-section!
                const f32 len = std::clamp(slot.length * 0.65f, 1.85f, 2.15f);
                glm::mat4 mBase = glm::translate(root * rig[1], glm::vec3{0.24f, 0.72f, 0.04f});
                mBase = glm::rotate(mBase, glm::radians(-90.0f), glm::vec3{1.0f, 0.0f, 0.0f});
                mBase = glm::rotate(mBase, glm::radians(-3.0f), glm::vec3{0.0f, 0.0f, 1.0f});
                glm::mat4 mLog = glm::scale(glm::translate(mBase, glm::vec3{0.0f, -0.5f * len, 0.0f}), glm::vec3{rad, len, rad});
                if (locEntitySurfacePattern_ >= 0) glProgramUniform1i(entityProgram_.id(), locEntitySurfacePattern_, 1);
                glProgramUniformMatrix4fv(entityProgram_.id(), locEntityModel_, 1, GL_FALSE, glm::value_ptr(mLog));
                glProgramUniform3fv(entityProgram_.id(), locEntityColor_, 1, glm::value_ptr(bark));
                glDrawArrays(GL_TRIANGLES, 0, static_cast<GLsizei>(kUnitCubeVerts.size()));
                stats.trianglesDrawn += static_cast<u32>(kUnitCubeVerts.size() / 3U);

                // Flush pixelated growth-ring end caps on both front (+len/2) & rear (-len/2) ends
                if (locEntitySurfacePattern_ >= 0) glProgramUniform1i(entityProgram_.id(), locEntitySurfacePattern_, 2);
                for (const f32 capY : {-0.5f * len - 0.015f, 0.5f * len - 0.015f}) {
                    glm::mat4 mCap = glm::scale(glm::translate(mBase, glm::vec3{0.0f, capY, 0.0f}), glm::vec3{rad * 0.94f, 0.03f, rad * 0.94f});
                    glProgramUniformMatrix4fv(entityProgram_.id(), locEntityModel_, 1, GL_FALSE, glm::value_ptr(mCap));
                    glProgramUniform3fv(entityProgram_.id(), locEntityColor_, 1, glm::value_ptr(endCol));
                    glDrawArrays(GL_TRIANGLES, 0, static_cast<GLsizei>(kUnitCubeVerts.size()));
                    stats.trianglesDrawn += static_cast<u32>(kUnitCubeVerts.size() / 3U);
                }
                if (locEntitySurfacePattern_ >= 0) glProgramUniform1i(entityProgram_.id(), locEntitySurfacePattern_, 0);
            }
            boundEntityShader = true;
        }

        // ---------------- Pass 1.54: Colony NPC Humanoid Rigs (role-based skins) + Storage Crates ----------------
        if (colony != nullptr && colony->initialized() && (hotbarHud == nullptr || hotbarHud->isHeightmap)) {
            const auto colonistView = registry.view<const ColonistTag, const MobBody>();
            {
                glUseProgram(entityProgram_.id());
                glProgramUniformMatrix4fv(
                    entityProgram_.id(), locEntityViewProj_, 1, GL_FALSE, glm::value_ptr(viewProj));
                glProgramUniform3fv(
                    entityProgram_.id(), locEntityCameraPos_, 1, glm::value_ptr(camTransform.position));
                glProgramUniform3fv(
                    entityProgram_.id(), locEntitySkyColor_, 1, glm::value_ptr(daylight.skyColor));
                glProgramUniform3fv(
                    entityProgram_.id(), locEntitySunDir_, 1, glm::value_ptr(daylight.sunDir));
                glProgramUniform1f(entityProgram_.id(), locEntitySunIntensity_, daylight.sunIntensity);
                glProgramUniform1f(entityProgram_.id(), locEntityFogStart_, daylight.fogStart);
                glProgramUniform1f(entityProgram_.id(), locEntityFogEnd_, daylight.fogEnd);
                glProgramUniformMatrix4fv(
                    entityProgram_.id(), locEntityLightSpace_, 1, GL_FALSE, glm::value_ptr(lightSpace));
                glProgramUniform1i(
                    entityProgram_.id(), locEntityShadowsEnabled_, shadowsEnabled ? 1 : 0);
                glBindVertexArray(cubeVao_.id());
                setSkinNode(-1);
                boundEntityShader = true;

                const auto& nodes = animationRig(AnimationTarget::PlayerIdle);
                const auto& details = playerDetails();
                const glm::vec3 zeroLight{0.0f};
                glProgramUniform3fv(entityProgram_.id(), locEntityBlockLight_, 1, glm::value_ptr(zeroLight));
                glProgramUniform1f(entityProgram_.id(), locEntitySkyLight_, 1.0f);

                for (const auto [entity, tag, mob] : colonistView.each()) {
                    const NpcRecord* npc = colony->findNpc(tag.npcId);
                    if (!npc) {
                        continue;
                    }
                    const glm::vec3 pos = mob.body.position;
                    if (!frustum.intersectsAabb(pos - glm::vec3{0.7f, 0.0f, 0.7f}, pos + glm::vec3{0.7f, 2.2f, 0.7f})) {
                        continue;
                    }

                    // Deterministic per-NPC randomized skin colors based on role + npcId
                    u32 h = npc->npcId * 2654435761U ^ (static_cast<u32>(npc->role) * 2246822519U);
                    auto rand01 = [&h]() noexcept -> f32 {
                        h = h * 1664525U + 1013904223U;
                        return static_cast<f32>((h >> 8U) & 0xFFFFU) / 65535.0f;
                    };
                    static constexpr std::array<glm::vec3, 4> kSkinTones{{
                        {0.82f, 0.63f, 0.48f},
                        {0.72f, 0.50f, 0.35f},
                        {0.60f, 0.40f, 0.27f},
                        {0.46f, 0.31f, 0.21f},
                    }};
                    static constexpr std::array<glm::vec3, 5> kHairTones{{
                        {0.14f, 0.10f, 0.08f},
                        {0.26f, 0.15f, 0.08f},
                        {0.44f, 0.24f, 0.10f},
                        {0.62f, 0.50f, 0.30f},
                        {0.48f, 0.48f, 0.50f},
                    }};
                    const glm::vec3 skinCol = kSkinTones[static_cast<std::size_t>(rand01() * 3.99f)];
                    const glm::vec3 hairCol = kHairTones[static_cast<std::size_t>(rand01() * 4.99f)];
                    const f32 shadeVar = 0.88f + rand01() * 0.24f;
                    glm::vec3 shirtCol = npcRoleColor(npc->role) * shadeVar;
                    glm::vec3 pantsCol{0.22f, 0.22f, 0.25f};
                    glm::vec3 sleeveCol{0.62f, 0.54f, 0.40f};
                    glm::vec3 bootCol{0.22f, 0.15f, 0.10f};
                    switch (npc->role) {
                        case NpcRole::Lumberjack:
                            shirtCol = ((npc->npcId & 1U) == 0U)
                                ? glm::vec3{0.58f, 0.20f, 0.18f} * shadeVar
                                : glm::vec3{0.22f, 0.38f, 0.24f} * shadeVar;
                            pantsCol = glm::vec3{0.20f, 0.24f, 0.32f} * shadeVar;
                            break;
                        case NpcRole::Miner:
                            shirtCol = glm::vec3{0.28f, 0.32f, 0.38f} * shadeVar;
                            pantsCol = glm::vec3{0.18f, 0.19f, 0.22f} * shadeVar;
                            sleeveCol = glm::vec3{0.52f, 0.50f, 0.46f};
                            break;
                        case NpcRole::Farmer:
                            shirtCol = glm::vec3{0.34f, 0.46f, 0.26f} * shadeVar;
                            pantsCol = glm::vec3{0.34f, 0.26f, 0.18f} * shadeVar;
                            sleeveCol = glm::vec3{0.72f, 0.64f, 0.46f};
                            break;
                        case NpcRole::Builder:
                            shirtCol = glm::vec3{0.62f, 0.44f, 0.22f} * shadeVar;
                            pantsCol = glm::vec3{0.26f, 0.22f, 0.18f} * shadeVar;
                            break;
                        case NpcRole::Idle:
                            shirtCol = glm::vec3{0.40f, 0.44f, 0.48f} * shadeVar;
                            pantsCol = glm::vec3{0.24f, 0.24f, 0.26f} * shadeVar;
                            break;
                    }

                    const f32 speedXZ = std::hypot(mob.body.velocity.x, mob.body.velocity.z);
                    const f32 walkBlend = std::clamp(speedXZ / 2.2f, 0.0f, 1.0f);
                    const f32 npcWalkPhase = static_cast<f32>(nowSec) * (2.6f + speedXZ * 2.1f) +
                                             static_cast<f32>(npc->npcId) * 1.37f;
                    const f32 yawRad = (speedXZ > 0.15f)
                        ? std::atan2(mob.body.velocity.x, mob.body.velocity.z)
                        : (static_cast<f32>(npc->npcId) * 0.9f);

                    glm::mat4 root = glm::translate(glm::mat4{1.0f}, pos);
                    root = glm::rotate(root, yawRad, glm::vec3{0.0f, 1.0f, 0.0f});
                    const auto pose = playerAnimationPose(
                        nullptr, npcWalkPhase, walkBlend, 0.0f, 0.0f,
                        static_cast<f32>(nowSec), 0.0f, HoldStyle::Empty, nullptr);
                    const auto rig = evaluateRig(AnimationTarget::PlayerIdle, pose);

                    for (std::size_t i = 0; i < nodes.size(); ++i) {
                        if (nodes[i].boxSize.x <= 0.0f) continue;
                        glm::vec3 col = nodes[i].color;
                        if (i == 1U || i == 5U || i == 7U) col = shirtCol;
                        else if (i == 2U) col = skinCol;
                        else if (i == 3U) col = hairCol;
                        else if (i == 6U || i == 8U) col = sleeveCol;
                        else if (i == 9U || i == 10U || i == 12U || i == 13U) col = pantsCol;
                        else if (i == 11U || i == 14U) col = bootCol;
                        const glm::mat4 m = glm::scale(glm::translate(root * rig[i], nodes[i].boxOffset), nodes[i].boxSize);
                        glProgramUniformMatrix4fv(entityProgram_.id(), locEntityModel_, 1, GL_FALSE, glm::value_ptr(m));
                        glProgramUniform3fv(entityProgram_.id(), locEntityColor_, 1, glm::value_ptr(col));
                        glDrawArrays(GL_TRIANGLES, 0, static_cast<GLsizei>(kUnitCubeVerts.size()));
                        stats.trianglesDrawn += static_cast<u32>(kUnitCubeVerts.size() / 3U);
                    }
                    for (const auto& detail : details) {
                        glm::vec3 dCol = detail.color;
                        if (detail.node == 2U && detail.color.r < 0.35f) dCol = hairCol;
                        else if (detail.node == 3U) dCol = hairCol;
                        else if (detail.node == 6U || detail.node == 8U) {
                            if (detail.color.r > 0.55f) dCol = skinCol;
                        }
                        const glm::mat4 m = playerDetailModel(root * rig[detail.node], detail);
                        glProgramUniformMatrix4fv(entityProgram_.id(), locEntityModel_, 1, GL_FALSE, glm::value_ptr(m));
                        glProgramUniform3fv(entityProgram_.id(), locEntityColor_, 1, glm::value_ptr(dCol));
                        glDrawArrays(GL_TRIANGLES, 0, static_cast<GLsizei>(kUnitCubeVerts.size()));
                        stats.trianglesDrawn += static_cast<u32>(kUnitCubeVerts.size() / 3U);
                    }

                    projectLabel(
                        pos + glm::vec3{0.0f, 2.08f, 0.0f},
                        36.0f,
                        npc->name + " [" + npcRoleName(npc->role) + "]",
                        npc->statusText,
                        false);
                }
            }

            // 9-slot Storage Crates rendered as wooden boxes (distinct shade per kind)
            glBindVertexArray(cubeVao_.id());
            const glm::vec3 zeroLight{0.0f};
            for (const StorageCrate& crate : colony->crates()) {
                const glm::vec3 boxCenter = crate.worldPos + glm::vec3{0.0f, 0.46f, 0.0f};
                if (!frustum.intersectsAabb(boxCenter - glm::vec3{0.6f}, boxCenter + glm::vec3{0.6f})) {
                    continue;
                }
                if (!boundEntityShader) {
                    glUseProgram(entityProgram_.id());
                    glProgramUniformMatrix4fv(
                        entityProgram_.id(), locEntityViewProj_, 1, GL_FALSE, glm::value_ptr(viewProj));
                    glProgramUniform3fv(
                        entityProgram_.id(), locEntityCameraPos_, 1, glm::value_ptr(camTransform.position));
                    glProgramUniform3fv(
                        entityProgram_.id(), locEntitySkyColor_, 1, glm::value_ptr(daylight.skyColor));
                    glProgramUniform3fv(
                        entityProgram_.id(), locEntitySunDir_, 1, glm::value_ptr(daylight.sunDir));
                    glProgramUniform1f(entityProgram_.id(), locEntitySunIntensity_, daylight.sunIntensity);
                    glProgramUniform1f(entityProgram_.id(), locEntityFogStart_, daylight.fogStart);
                    glProgramUniform1f(entityProgram_.id(), locEntityFogEnd_, daylight.fogEnd);
                    glProgramUniformMatrix4fv(
                        entityProgram_.id(), locEntityLightSpace_, 1, GL_FALSE, glm::value_ptr(lightSpace));
                    glProgramUniform1i(
                        entityProgram_.id(), locEntityShadowsEnabled_, shadowsEnabled ? 1 : 0);
                    boundEntityShader = true;
                }
                const bool isTarget = targetedCrateId.has_value() && (*targetedCrateId == crate.crateId);
                glm::vec3 col{0.58f, 0.40f, 0.22f}; // Player crate
                if (crate.kind == StorageCrateKind::VillageStockpile) {
                    col = glm::vec3{0.76f, 0.56f, 0.26f}; // Golden oak stockpile
                } else if (crate.kind == StorageCrateKind::NpcHomeCrate) {
                    col = glm::vec3{0.46f, 0.34f, 0.24f}; // Darker home crate
                }
                if (isTarget) {
                    col = glm::min(col * 1.35f + glm::vec3{0.08f}, glm::vec3{1.0f});
                }
                glm::mat4 model = glm::translate(glm::mat4{1.0f}, boxCenter);
                model = glm::scale(model, glm::vec3{0.92f, 0.92f, 0.92f});
                glProgramUniformMatrix4fv(
                    entityProgram_.id(), locEntityModel_, 1, GL_FALSE, glm::value_ptr(model));
                glProgramUniform3fv(entityProgram_.id(), locEntityColor_, 1, glm::value_ptr(col));
                glProgramUniform3fv(
                    entityProgram_.id(), locEntityBlockLight_, 1, glm::value_ptr(zeroLight));
                glProgramUniform1f(entityProgram_.id(), locEntitySkyLight_, 1.0f);
                glDrawArrays(GL_TRIANGLES, 0, static_cast<GLsizei>(kUnitCubeVerts.size()));
                stats.trianglesDrawn += static_cast<u32>(kUnitCubeVerts.size() / 3U);

                if (isTarget || glm::dot(boxCenter - camTransform.position, boxCenter - camTransform.position) < 14.0f * 14.0f) {
                    char crateSub[48]{};
                    std::snprintf(crateSub, sizeof(crateSub), "[E] Open (%d items)", crate.totalCount());
                    projectLabel(
                        crate.worldPos + glm::vec3{0.0f, 1.30f, 0.0f},
                        16.0f,
                        crate.label,
                        isTarget ? crateSub : std::string{},
                        isTarget);
                }
            }
        }

        // ---------------- Pass 1.55: spinning dropped item entities ----------------
        const auto dropView = registry.view<const DroppedItem>();
        for (const auto [entity, drop] : dropView.each()) {
            const glm::vec3 dropPos = drop.position;
            if (!frustum.intersectsAabb(dropPos - glm::vec3{0.45f}, dropPos + glm::vec3{0.45f})) {
                continue;
            }
            if (!boundEntityShader) {
                glUseProgram(entityProgram_.id());
                glProgramUniformMatrix4fv(
                    entityProgram_.id(), locEntityViewProj_, 1, GL_FALSE, glm::value_ptr(viewProj));
                glProgramUniform3fv(
                    entityProgram_.id(), locEntityCameraPos_, 1, glm::value_ptr(camTransform.position));
                glProgramUniform3fv(
                    entityProgram_.id(), locEntitySkyColor_, 1, glm::value_ptr(daylight.skyColor));
                glProgramUniform3fv(
                    entityProgram_.id(), locEntitySunDir_, 1, glm::value_ptr(daylight.sunDir));
                glProgramUniform1f(entityProgram_.id(), locEntitySunIntensity_, daylight.sunIntensity);
                glProgramUniform1f(entityProgram_.id(), locEntityFogStart_, daylight.fogStart);
                glProgramUniform1f(entityProgram_.id(), locEntityFogEnd_, daylight.fogEnd);
                glProgramUniformMatrix4fv(
                    entityProgram_.id(), locEntityLightSpace_, 1, GL_FALSE, glm::value_ptr(lightSpace));
                glProgramUniform1i(
                    entityProgram_.id(), locEntityShadowsEnabled_, shadowsEnabled ? 1 : 0);
                glBindVertexArray(cubeVao_.id());
                boundEntityShader = true;
            }
            glm::mat4 model = glm::translate(glm::mat4{1.0f}, drop.position);
            model = glm::rotate(model, drop.yawRad, glm::vec3{0.0f, 1.0f, 0.0f});
            model = glm::rotate(model, drop.pitchRad, glm::vec3{1.0f, 0.0f, 0.0f});
            model = glm::rotate(model, drop.rollRad, glm::vec3{0.0f, 0.0f, 1.0f});

            const LightChannels lc = unpackLight(drop.light);
            const glm::vec3 blockLight{
                lightLevelToFloat(lc.r),
                lightLevelToFloat(lc.g),
                lightLevelToFloat(lc.b),
            };
            const f32 skyLight = lightLevelToFloat(lc.sky);
            glProgramUniformMatrix4fv(
                entityProgram_.id(), locEntityModel_, 1, GL_FALSE, glm::value_ptr(model));
            glProgramUniform3fv(
                entityProgram_.id(), locEntityBlockLight_, 1, glm::value_ptr(blockLight));
            glProgramUniform1f(entityProgram_.id(), locEntitySkyLight_, skyLight);

            if (const auto* shard = registry.try_get<const DroppedShardMesh>(entity);
                shard != nullptr && !shard->mesh.empty()) {
                const f32 boost = drop.highlighted ? 1.28f : 1.0f;
                if (!shard->mesh.outer.empty()) {
                    const glm::vec3 c = glm::clamp(shard->outerColor * boost, glm::vec3{0.0f}, glm::vec3{1.0f});
                    glProgramUniform3fv(entityProgram_.id(), locEntityColor_, 1, glm::value_ptr(c));
                    glBindVertexArray(shard->mesh.outer.vao.id());
                    glDrawElements(GL_TRIANGLES, static_cast<GLsizei>(shard->mesh.outer.indexCount), GL_UNSIGNED_INT, nullptr);
                    stats.trianglesDrawn += shard->mesh.outer.indexCount / 3U;
                }
                if (!shard->mesh.cap.empty()) {
                    const glm::vec3 c = glm::clamp(shard->innerColor * boost, glm::vec3{0.0f}, glm::vec3{1.0f});
                    glProgramUniform3fv(entityProgram_.id(), locEntityColor_, 1, glm::value_ptr(c));
                    glBindVertexArray(shard->mesh.cap.vao.id());
                    glDrawElements(GL_TRIANGLES, static_cast<GLsizei>(shard->mesh.cap.indexCount), GL_UNSIGNED_INT, nullptr);
                    stats.trianglesDrawn += shard->mesh.cap.indexCount / 3U;
                }
                glBindVertexArray(cubeVao_.id());
                continue;
            }

            model = glm::scale(model, drop.scale);
            glProgramUniformMatrix4fv(
                entityProgram_.id(), locEntityModel_, 1, GL_FALSE, glm::value_ptr(model));
            glm::vec3 col = hotbarSwatchColor(drop.block);
            if (drop.resource == ResourceId::Stick) {
                col = glm::vec3{0.48f, 0.31f, 0.16f};
            } else if (drop.resource == ResourceId::Stone) {
                col = glm::vec3{0.56f, 0.58f, 0.62f};
            } else if (drop.resource == ResourceId::Flint) {
                col = glm::vec3{0.20f, 0.22f, 0.26f};
            } else if (drop.hasSpeciesColor) {
                col = treePaletteFor(drop.species, drop.treeSeed).barkColor;
            }
            if (locEntitySurfacePattern_ >= 0 && drop.hasSpeciesColor) {
                glProgramUniform1i(entityProgram_.id(), locEntitySurfacePattern_, 1);
            }
            glProgramUniform3fv(entityProgram_.id(), locEntityColor_, 1, glm::value_ptr(col));

            glDrawArrays(GL_TRIANGLES, 0, static_cast<GLsizei>(kUnitCubeVerts.size()));
            stats.trianglesDrawn += static_cast<u32>(kUnitCubeVerts.size() / 3U);
            if (locEntitySurfacePattern_ >= 0 && drop.hasSpeciesColor) {
                glProgramUniform1i(entityProgram_.id(), locEntitySurfacePattern_, 0);
            }
        }

        // ---------------- Pass 1.58: Fortnite-style placed build pieces ----------------
        const auto buildView = registry.view<const BuildPieceEntity>();
        for (const auto [entity, bp] : buildView.each()) {
            const auto& data = bp.data;
            const auto typeIdx = static_cast<std::size_t>(data.key.type);
            if (typeIdx >= buildMeshes_.size() || buildMeshes_[typeIdx].vertexCount == 0U) {
                continue;
            }
            const f32 half = kBuildGridSize * 0.5f;
            const glm::vec3 aabbMin = data.worldCenter - glm::vec3{half, 0.3f, half};
            const glm::vec3 aabbMax = data.worldCenter + glm::vec3{half, kBuildWallHeight + 0.3f, half};
            if (!frustum.intersectsAabb(aabbMin, aabbMax)) {
                continue;
            }
            if (!boundEntityShader) {
                glUseProgram(entityProgram_.id());
                glProgramUniformMatrix4fv(
                    entityProgram_.id(), locEntityViewProj_, 1, GL_FALSE, glm::value_ptr(viewProj));
                glProgramUniform3fv(
                    entityProgram_.id(), locEntityCameraPos_, 1, glm::value_ptr(camTransform.position));
                glProgramUniform3fv(
                    entityProgram_.id(), locEntitySkyColor_, 1, glm::value_ptr(daylight.skyColor));
                glProgramUniform3fv(
                    entityProgram_.id(), locEntitySunDir_, 1, glm::value_ptr(daylight.sunDir));
                glProgramUniform1f(entityProgram_.id(), locEntitySunIntensity_, daylight.sunIntensity);
                glProgramUniform1f(entityProgram_.id(), locEntityFogStart_, daylight.fogStart);
                glProgramUniform1f(entityProgram_.id(), locEntityFogEnd_, daylight.fogEnd);
                glProgramUniformMatrix4fv(
                    entityProgram_.id(), locEntityLightSpace_, 1, GL_FALSE, glm::value_ptr(lightSpace));
                glProgramUniform1i(
                    entityProgram_.id(), locEntityShadowsEnabled_, shadowsEnabled ? 1 : 0);
                boundEntityShader = true;
            }
            glm::mat4 model = glm::translate(glm::mat4{1.0f}, data.worldCenter);
            model = glm::rotate(model, data.yawRad, glm::vec3{0.0f, 1.0f, 0.0f});

            const glm::vec3 blockLight{0.0f};
            const bool useWoodSpecies = (data.material == BuildMaterial::Wood && data.hasWoodSpecies);
            const glm::vec3 col = useWoodSpecies
                ? treePaletteFor(data.woodSpecies, data.woodTreeSeed).barkColor
                : buildPieceColor(data.key.type, data.material);
            glProgramUniformMatrix4fv(
                entityProgram_.id(), locEntityModel_, 1, GL_FALSE, glm::value_ptr(model));
            glProgramUniform3fv(entityProgram_.id(), locEntityColor_, 1, glm::value_ptr(col));
            if (locEntitySurfacePattern_ >= 0) {
                glProgramUniform1i(entityProgram_.id(), locEntitySurfacePattern_, useWoodSpecies ? 1 : 0);
            }
            glProgramUniform3fv(
                entityProgram_.id(), locEntityBlockLight_, 1, glm::value_ptr(blockLight));
            glProgramUniform1f(entityProgram_.id(), locEntitySkyLight_, 1.0f);

            if (!bp.mesh.empty()) {
                glBindVertexArray(bp.mesh.vao.id());
                glDrawElements(
                    GL_TRIANGLES,
                    static_cast<GLsizei>(bp.mesh.indexCount),
                    GL_UNSIGNED_INT,
                    nullptr);
                stats.trianglesDrawn += bp.mesh.indexCount / 3U;
            } else {
                const auto& mesh = buildMeshes_[typeIdx];
                glBindVertexArray(mesh.vao.id());
                glDrawArrays(GL_TRIANGLES, 0, static_cast<GLsizei>(mesh.vertexCount));
                stats.trianglesDrawn += mesh.vertexCount / 3U;
            }
            if (locEntitySurfacePattern_ >= 0 && useWoodSpecies) {
                glProgramUniform1i(entityProgram_.id(), locEntitySurfacePattern_, 0);
            }
        }
        if (boundEntityShader) {
            glBindVertexArray(cubeVao_.id());
        }

        // ---------------- Pass 1.584: physical felled tree trunks & bucked logs ----------------
        const auto logView = registry.view<const FelledLogEntity>();
        for (const auto [entity, fle] : logView.each()) {
            const FelledLog& log = fle.log;
            const glm::vec3 axis = log.posB - log.posA;
            const f32 len = glm::length(axis);
            if (len < 0.05f) continue;

            const glm::vec3 mid = 0.5f * (log.posA + log.posB);
            const f32 halfExtent = len * 0.5f + log.radius + 0.5f;
            if (!frustum.intersectsAabb(mid - glm::vec3{halfExtent}, mid + glm::vec3{halfExtent})) {
                continue;
            }
            if (!boundEntityShader) {
                glUseProgram(entityProgram_.id());
                glProgramUniformMatrix4fv(
                    entityProgram_.id(), locEntityViewProj_, 1, GL_FALSE, glm::value_ptr(viewProj));
                glProgramUniform3fv(
                    entityProgram_.id(), locEntityCameraPos_, 1, glm::value_ptr(camTransform.position));
                glProgramUniform3fv(
                    entityProgram_.id(), locEntitySkyColor_, 1, glm::value_ptr(daylight.skyColor));
                glProgramUniform3fv(
                    entityProgram_.id(), locEntitySunDir_, 1, glm::value_ptr(daylight.sunDir));
                glProgramUniform1f(entityProgram_.id(), locEntitySunIntensity_, daylight.sunIntensity);
                glProgramUniform1f(entityProgram_.id(), locEntityFogStart_, daylight.fogStart);
                glProgramUniform1f(entityProgram_.id(), locEntityFogEnd_, daylight.fogEnd);
                glProgramUniformMatrix4fv(
                    entityProgram_.id(), locEntityLightSpace_, 1, GL_FALSE, glm::value_ptr(lightSpace));
                glProgramUniform1i(
                    entityProgram_.id(), locEntityShadowsEnabled_, shadowsEnabled ? 1 : 0);
                glBindVertexArray(cubeVao_.id());
                boundEntityShader = true;
            }
            if (locUsePlayerSkin_ >= 0) {
                glProgramUniform1i(entityProgram_.id(), locUsePlayerSkin_, 0);
            }

            // Full 6-DOF rigid-body transform (local +Y along trunk axis; free roll/twist preserved!)
            glm::mat4 basis = log.worldMatrix();
            if (log.shakeTimer > 0.0f) {
                const glm::vec3 shakeRight = log.orientation * glm::vec3{1.0f, 0.0f, 0.0f};
                const f32 s = std::sin(log.shakeTimer * 48.0f) * 0.05f * (log.shakeTimer / 0.18f);
                basis[3] += glm::vec4{shakeRight * s, 0.0f};
            }

            const glm::vec3 barkCol = treePaletteFor(log.species, log.treeSeed).barkColor;
            const glm::vec3 drawBark = log.highlighted ? (barkCol * 1.38f + glm::vec3{0.08f}) : barkCol;
            // Species-matched inner heartwood derived from the tree's actual bark color (matches tree.frag!)
            const glm::vec3 heartBase = glm::mix(barkCol, glm::vec3{0.76f, 0.58f, 0.36f}, 0.52f);
            const glm::vec3 heartOuter = glm::mix(heartBase, glm::vec3{0.90f, 0.78f, 0.54f}, 0.42f);
            const glm::vec3 heartwood = log.highlighted
                ? glm::clamp(heartOuter * 1.24f, glm::vec3{0.0f}, glm::vec3{1.0f})
                : glm::mix(heartBase, heartOuter, 0.55f);
            const f32 diam = log.radius * 1.95f;
            const glm::vec3 zeroLight{0.0f};
            glProgramUniform3fv(entityProgram_.id(), locEntityBlockLight_, 1, glm::value_ptr(zeroLight));
            glProgramUniform1f(entityProgram_.id(), locEntitySkyLight_, 1.0f);

            // Outer bark timber body (use real sliced diagonal mesh if present!)
            if (fle.hasSlicedMesh && !fle.slicedMesh.empty() && !fle.hasCanopy) {
                glProgramUniformMatrix4fv(entityProgram_.id(), locEntityModel_, 1, GL_FALSE, glm::value_ptr(basis));
                if (!fle.slicedMesh.outer.empty()) {
                    if (locEntitySurfacePattern_ >= 0) glProgramUniform1i(entityProgram_.id(), locEntitySurfacePattern_, 1);
                    glProgramUniform3fv(entityProgram_.id(), locEntityColor_, 1, glm::value_ptr(drawBark));
                    glBindVertexArray(fle.slicedMesh.outer.vao.id());
                    glDrawElements(GL_TRIANGLES, static_cast<GLsizei>(fle.slicedMesh.outer.indexCount), GL_UNSIGNED_INT, nullptr);
                    stats.trianglesDrawn += fle.slicedMesh.outer.indexCount / 3U;
                }
                if (!fle.slicedMesh.cap.empty()) {
                    if (locEntitySurfacePattern_ >= 0) glProgramUniform1i(entityProgram_.id(), locEntitySurfacePattern_, 2);
                    glProgramUniform3fv(entityProgram_.id(), locEntityColor_, 1, glm::value_ptr(heartwood));
                    glBindVertexArray(fle.slicedMesh.cap.vao.id());
                    glDrawElements(GL_TRIANGLES, static_cast<GLsizei>(fle.slicedMesh.cap.indexCount), GL_UNSIGNED_INT, nullptr);
                    stats.trianglesDrawn += fle.slicedMesh.cap.indexCount / 3U;
                }
                if (locEntitySurfacePattern_ >= 0) glProgramUniform1i(entityProgram_.id(), locEntitySurfacePattern_, 0);
                glBindVertexArray(cubeVao_.id());
                continue;
            }
            if (!fle.hasCanopy) {
                const glm::mat4 mBody = glm::scale(basis, glm::vec3{diam, len, diam});
                glProgramUniformMatrix4fv(entityProgram_.id(), locEntityModel_, 1, GL_FALSE, glm::value_ptr(mBody));
                glProgramUniform3fv(entityProgram_.id(), locEntityColor_, 1, glm::value_ptr(drawBark));
                glDrawArrays(GL_TRIANGLES, 0, static_cast<GLsizei>(kUnitCubeVerts.size()));
                stats.trianglesDrawn += static_cast<u32>(kUnitCubeVerts.size() / 3U);

                // Solid end caps for detached non-canopy log segments (aligned with `basis`)
                const glm::mat4 mEndA = glm::scale(
                    glm::translate(basis, glm::vec3{0.0f, -len * 0.5f, 0.0f}),
                    glm::vec3{diam * 0.86f, 0.05f, diam * 0.86f});
                glProgramUniformMatrix4fv(entityProgram_.id(), locEntityModel_, 1, GL_FALSE, glm::value_ptr(mEndA));
                glProgramUniform3fv(entityProgram_.id(), locEntityColor_, 1, glm::value_ptr(heartwood));
                glDrawArrays(GL_TRIANGLES, 0, static_cast<GLsizei>(kUnitCubeVerts.size()));
                stats.trianglesDrawn += static_cast<u32>(kUnitCubeVerts.size() / 3U);

                const glm::mat4 mEndB = glm::scale(
                    glm::translate(basis, glm::vec3{0.0f, len * 0.5f, 0.0f}),
                    glm::vec3{diam * 0.86f, 0.05f, diam * 0.86f});
                glProgramUniformMatrix4fv(entityProgram_.id(), locEntityModel_, 1, GL_FALSE, glm::value_ptr(mEndB));
                glProgramUniform3fv(entityProgram_.id(), locEntityColor_, 1, glm::value_ptr(heartwood));
                glDrawArrays(GL_TRIANGLES, 0, static_cast<GLsizei>(kUnitCubeVerts.size()));
                stats.trianglesDrawn += static_cast<u32>(kUnitCubeVerts.size() / 3U);
            }
            // Note: canopy felled trunks use the newly closed 6-face `buildBranchUnitMesh()`,
            // so their bottom end is 100% solid and flush with zero floating diamond caps!
        }

        // ---------------- Pass 1.5835: Real 3D CSG wedge-carved standing tree trunks ----------------
        for (const auto [entity, tree] : registry.view<const TreeEntity>().each()) {
            (void)entity;
            if (!tree.hasSlicedTrunk || tree.slicedTrunkMesh.empty() || tree.falling) {
                continue;
            }
            if (!frustum.intersectsAabb(tree.basePos - glm::vec3{1.5f}, tree.basePos + glm::vec3{1.5f, 8.0f, 1.5f})) {
                continue;
            }
            if (!boundEntityShader) {
                glUseProgram(entityProgram_.id());
                glProgramUniformMatrix4fv(
                    entityProgram_.id(), locEntityViewProj_, 1, GL_FALSE, glm::value_ptr(viewProj));
                glProgramUniform3fv(
                    entityProgram_.id(), locEntityCameraPos_, 1, glm::value_ptr(camTransform.position));
                glProgramUniform3fv(
                    entityProgram_.id(), locEntitySkyColor_, 1, glm::value_ptr(daylight.skyColor));
                glProgramUniform3fv(
                    entityProgram_.id(), locEntitySunDir_, 1, glm::value_ptr(daylight.sunDir));
                glProgramUniform1f(entityProgram_.id(), locEntitySunIntensity_, daylight.sunIntensity);
                glProgramUniform1f(entityProgram_.id(), locEntityFogStart_, daylight.fogStart);
                glProgramUniform1f(entityProgram_.id(), locEntityFogEnd_, daylight.fogEnd);
                glProgramUniformMatrix4fv(
                    entityProgram_.id(), locEntityLightSpace_, 1, GL_FALSE, glm::value_ptr(lightSpace));
                glProgramUniform1i(
                    entityProgram_.id(), locEntityShadowsEnabled_, shadowsEnabled ? 1 : 0);
                boundEntityShader = true;
            }
            const glm::vec3 barkCol = treePaletteFor(tree.species, static_cast<u32>(tree.treeSeed)).barkColor * 0.90f;
            const glm::vec3 heartBase = glm::mix(barkCol, glm::vec3{0.76f, 0.58f, 0.36f}, 0.52f);
            const glm::vec3 heartwood = glm::mix(heartBase, glm::vec3{0.90f, 0.78f, 0.54f}, 0.40f);
            const glm::mat4 mTrunk = glm::translate(glm::mat4{1.0f}, tree.basePos);
            const glm::vec3 zeroLight{0.0f};
            glProgramUniformMatrix4fv(entityProgram_.id(), locEntityModel_, 1, GL_FALSE, glm::value_ptr(mTrunk));
            glProgramUniform3fv(entityProgram_.id(), locEntityBlockLight_, 1, glm::value_ptr(zeroLight));
            glProgramUniform1f(entityProgram_.id(), locEntitySkyLight_, 1.0f);
            if (!tree.slicedTrunkMesh.outer.empty()) {
                if (locEntitySurfacePattern_ >= 0) glProgramUniform1i(entityProgram_.id(), locEntitySurfacePattern_, 1);
                glProgramUniform3fv(entityProgram_.id(), locEntityColor_, 1, glm::value_ptr(barkCol));
                glBindVertexArray(tree.slicedTrunkMesh.outer.vao.id());
                glDrawElements(GL_TRIANGLES, static_cast<GLsizei>(tree.slicedTrunkMesh.outer.indexCount), GL_UNSIGNED_INT, nullptr);
                stats.trianglesDrawn += tree.slicedTrunkMesh.outer.indexCount / 3U;
            }
            if (!tree.slicedTrunkMesh.cap.empty()) {
                if (locEntitySurfacePattern_ >= 0) glProgramUniform1i(entityProgram_.id(), locEntitySurfacePattern_, 2);
                glProgramUniform3fv(entityProgram_.id(), locEntityColor_, 1, glm::value_ptr(heartwood));
                glBindVertexArray(tree.slicedTrunkMesh.cap.vao.id());
                glDrawElements(GL_TRIANGLES, static_cast<GLsizei>(tree.slicedTrunkMesh.cap.indexCount), GL_UNSIGNED_INT, nullptr);
                stats.trianglesDrawn += tree.slicedTrunkMesh.cap.indexCount / 3U;
            }
            if (locEntitySurfacePattern_ >= 0) glProgramUniform1i(entityProgram_.id(), locEntitySurfacePattern_, 0);
            glBindVertexArray(cubeVao_.id());
        }

        // ---------------- Pass 1.584: pale fresh-cut heartwood top cap on leftover stumps ----------------
        for (const auto [entity, stump] : registry.view<const TreeStumpEntity>().each()) {
            if (!frustum.intersectsAabb(stump.basePos - glm::vec3{1.0f}, stump.basePos + glm::vec3{1.0f, 1.8f, 1.0f})) {
                continue;
            }
            if (!boundEntityShader) {
                glUseProgram(entityProgram_.id());
                glProgramUniformMatrix4fv(
                    entityProgram_.id(), locEntityViewProj_, 1, GL_FALSE, glm::value_ptr(viewProj));
                glProgramUniform3fv(
                    entityProgram_.id(), locEntityCameraPos_, 1, glm::value_ptr(camTransform.position));
                glProgramUniform3fv(
                    entityProgram_.id(), locEntitySkyColor_, 1, glm::value_ptr(daylight.skyColor));
                glProgramUniform3fv(
                    entityProgram_.id(), locEntitySunDir_, 1, glm::value_ptr(daylight.sunDir));
                glProgramUniform1f(entityProgram_.id(), locEntitySunIntensity_, daylight.sunIntensity);
                glProgramUniform1f(entityProgram_.id(), locEntityFogStart_, daylight.fogStart);
                glProgramUniform1f(entityProgram_.id(), locEntityFogEnd_, daylight.fogEnd);
                boundEntityShader = true;
            }
            const glm::vec3 stumpBark = treePaletteFor(stump.species, stump.treeSeed).barkColor;
            const glm::vec3 heartBase = glm::mix(stumpBark, glm::vec3{0.76f, 0.58f, 0.36f}, 0.52f);
            const glm::vec3 sapwood = glm::mix(heartBase, glm::vec3{0.90f, 0.78f, 0.54f}, 0.35f);
            const glm::vec3 zeroLight{0.0f};
            glProgramUniform3fv(entityProgram_.id(), locEntityBlockLight_, 1, glm::value_ptr(zeroLight));
            glProgramUniform1f(entityProgram_.id(), locEntitySkyLight_, 1.0f);

            if (stump.hasSlicedMesh && !stump.slicedMesh.empty()) {
                glm::vec3 sp = stump.basePos;
                if (stump.shakeTimer > 0.0f) {
                    const f32 amp = stump.shakeTimer * 0.22f;
                    sp.x += std::sin(stump.shakeTimer * 58.0f) * amp;
                    sp.z += std::cos(stump.shakeTimer * 50.0f) * amp;
                }
                const glm::mat4 mStump = glm::translate(glm::mat4{1.0f}, sp);
                const glm::vec3 barkCol = treePaletteFor(stump.species, stump.treeSeed).barkColor;
                glProgramUniformMatrix4fv(entityProgram_.id(), locEntityModel_, 1, GL_FALSE, glm::value_ptr(mStump));
                if (!stump.slicedMesh.outer.empty()) {
                    if (locEntitySurfacePattern_ >= 0) glProgramUniform1i(entityProgram_.id(), locEntitySurfacePattern_, 1);
                    glProgramUniform3fv(entityProgram_.id(), locEntityColor_, 1, glm::value_ptr(barkCol));
                    glBindVertexArray(stump.slicedMesh.outer.vao.id());
                    glDrawElements(GL_TRIANGLES, static_cast<GLsizei>(stump.slicedMesh.outer.indexCount), GL_UNSIGNED_INT, nullptr);
                    stats.trianglesDrawn += stump.slicedMesh.outer.indexCount / 3U;
                }
                if (!stump.slicedMesh.cap.empty()) {
                    if (locEntitySurfacePattern_ >= 0) glProgramUniform1i(entityProgram_.id(), locEntitySurfacePattern_, 2);
                    glProgramUniform3fv(entityProgram_.id(), locEntityColor_, 1, glm::value_ptr(sapwood));
                    glBindVertexArray(stump.slicedMesh.cap.vao.id());
                    glDrawElements(GL_TRIANGLES, static_cast<GLsizei>(stump.slicedMesh.cap.indexCount), GL_UNSIGNED_INT, nullptr);
                    stats.trianglesDrawn += stump.slicedMesh.cap.indexCount / 3U;
                }
                if (locEntitySurfacePattern_ >= 0) glProgramUniform1i(entityProgram_.id(), locEntitySurfacePattern_, 0);
                continue;
            }

            const f32 diam = stump.radius * 1.82f;
            const glm::vec3 ringCore{0.66f, 0.50f, 0.30f};
            glBindVertexArray(cubeVao_.id());
            glm::mat4 mCap = glm::translate(glm::mat4{1.0f}, stump.basePos + glm::vec3{0.0f, stump.height + 0.01f, 0.0f});
            mCap = glm::scale(mCap, glm::vec3{diam, 0.028f, diam});
            glProgramUniformMatrix4fv(entityProgram_.id(), locEntityModel_, 1, GL_FALSE, glm::value_ptr(mCap));
            glProgramUniform3fv(entityProgram_.id(), locEntityColor_, 1, glm::value_ptr(sapwood));
            glDrawArrays(GL_TRIANGLES, 0, static_cast<GLsizei>(kUnitCubeVerts.size()));
            stats.trianglesDrawn += static_cast<u32>(kUnitCubeVerts.size() / 3U);
            glm::mat4 mCore = glm::translate(glm::mat4{1.0f}, stump.basePos + glm::vec3{0.0f, stump.height + 0.018f, 0.0f});
            mCore = glm::scale(mCore, glm::vec3{diam * 0.48f, 0.024f, diam * 0.48f});
            glProgramUniformMatrix4fv(entityProgram_.id(), locEntityModel_, 1, GL_FALSE, glm::value_ptr(mCore));
            glProgramUniform3fv(entityProgram_.id(), locEntityColor_, 1, glm::value_ptr(ringCore));
            glDrawArrays(GL_TRIANGLES, 0, static_cast<GLsizei>(kUnitCubeVerts.size()));
            stats.trianglesDrawn += static_cast<u32>(kUnitCubeVerts.size() / 3U);
        }

        // ---------------- Pass 1.584: Large mineable boulders (progressive Voronoi Fracture!) ----------------
        for (const auto [entity, boulder] : registry.view<const BoulderEntity>().each()) {
            (void)entity;
            if (!boulder.fractured && boulder.gpuMesh.empty()) {
                continue;
            }
            if (!frustum.intersectsAabb(
                    boulder.basePos - glm::vec3{boulder.radius * 1.3f},
                    boulder.basePos + glm::vec3{boulder.radius * 1.3f})) {
                continue;
            }
            if (!boundEntityShader) {
                glUseProgram(entityProgram_.id());
                glProgramUniformMatrix4fv(
                    entityProgram_.id(), locEntityViewProj_, 1, GL_FALSE, glm::value_ptr(viewProj));
                glProgramUniform3fv(
                    entityProgram_.id(), locEntityCameraPos_, 1, glm::value_ptr(camTransform.position));
                glProgramUniform3fv(
                    entityProgram_.id(), locEntitySkyColor_, 1, glm::value_ptr(daylight.skyColor));
                glProgramUniform3fv(
                    entityProgram_.id(), locEntitySunDir_, 1, glm::value_ptr(daylight.sunDir));
                glProgramUniform1f(entityProgram_.id(), locEntitySunIntensity_, daylight.sunIntensity);
                glProgramUniform1f(entityProgram_.id(), locEntityFogStart_, daylight.fogStart);
                glProgramUniform1f(entityProgram_.id(), locEntityFogEnd_, daylight.fogEnd);
                glProgramUniformMatrix4fv(
                    entityProgram_.id(), locEntityLightSpace_, 1, GL_FALSE, glm::value_ptr(lightSpace));
                glProgramUniform1i(
                    entityProgram_.id(), locEntityShadowsEnabled_, shadowsEnabled ? 1 : 0);
                boundEntityShader = true;
            }
            glm::vec3 pos = boulder.basePos;
            if (boulder.shakeTimer > 0.0f) {
                const f32 amp = boulder.shakeTimer * 0.25f;
                pos.x += std::sin(boulder.shakeTimer * 60.0f) * amp;
                pos.z += std::cos(boulder.shakeTimer * 52.0f) * amp;
            }
            const glm::vec3 zeroLight{0.0f};
            glProgramUniform3fv(entityProgram_.id(), locEntityBlockLight_, 1, glm::value_ptr(zeroLight));
            glProgramUniform1f(entityProgram_.id(), locEntitySkyLight_, 1.0f);

            if (boulder.fractured) {
                for (const BoulderShardSlot& sh : boulder.remainingShards) {
                    const glm::mat4 mSh = glm::translate(glm::mat4{1.0f}, pos + sh.centroid);
                    glProgramUniformMatrix4fv(entityProgram_.id(), locEntityModel_, 1, GL_FALSE, glm::value_ptr(mSh));
                    if (!sh.gpuMesh.outer.empty()) {
                        glProgramUniform3fv(entityProgram_.id(), locEntityColor_, 1, glm::value_ptr(boulder.outerColor));
                        glBindVertexArray(sh.gpuMesh.outer.vao.id());
                        glDrawElements(GL_TRIANGLES, static_cast<GLsizei>(sh.gpuMesh.outer.indexCount), GL_UNSIGNED_INT, nullptr);
                        stats.trianglesDrawn += sh.gpuMesh.outer.indexCount / 3U;
                    }
                    if (!sh.gpuMesh.cap.empty()) {
                        glProgramUniform3fv(entityProgram_.id(), locEntityColor_, 1, glm::value_ptr(boulder.innerColor));
                        glBindVertexArray(sh.gpuMesh.cap.vao.id());
                        glDrawElements(GL_TRIANGLES, static_cast<GLsizei>(sh.gpuMesh.cap.indexCount), GL_UNSIGNED_INT, nullptr);
                        stats.trianglesDrawn += sh.gpuMesh.cap.indexCount / 3U;
                    }
                }
            } else {
                const glm::mat4 mBoulder = glm::translate(glm::mat4{1.0f}, pos);
                glProgramUniformMatrix4fv(entityProgram_.id(), locEntityModel_, 1, GL_FALSE, glm::value_ptr(mBoulder));
                if (!boulder.gpuMesh.outer.empty()) {
                    glProgramUniform3fv(entityProgram_.id(), locEntityColor_, 1, glm::value_ptr(boulder.outerColor));
                    glBindVertexArray(boulder.gpuMesh.outer.vao.id());
                    glDrawElements(GL_TRIANGLES, static_cast<GLsizei>(boulder.gpuMesh.outer.indexCount), GL_UNSIGNED_INT, nullptr);
                    stats.trianglesDrawn += boulder.gpuMesh.outer.indexCount / 3U;
                }
                if (!boulder.gpuMesh.cap.empty()) {
                    glProgramUniform3fv(entityProgram_.id(), locEntityColor_, 1, glm::value_ptr(boulder.innerColor));
                    glBindVertexArray(boulder.gpuMesh.cap.vao.id());
                    glDrawElements(GL_TRIANGLES, static_cast<GLsizei>(boulder.gpuMesh.cap.indexCount), GL_UNSIGNED_INT, nullptr);
                    stats.trianglesDrawn += boulder.gpuMesh.cap.indexCount / 3U;
                }
            }
        }

        // ---------------- Pass 1.584b: Animated Blockbench animals (Deer / Rabbit) ----------------
        {
            bool boundAnimalShader = false;
            const auto animalView = registry.view<const AnimalEntity>();
            for (const auto [entity, animal] : animalView.each()) {
                (void)entity;
                const std::size_t idx = std::min(static_cast<std::size_t>(animal.species), animalModels_.size() - 1U);
                const BbModelGpu& gpu = animalModels_[idx];
                if (!gpu.valid()) {
                    continue;
                }
                if (!frustum.intersectsAabb(
                        animal.position - glm::vec3{1.8f * animal.scale, 0.2f, 1.8f * animal.scale},
                        animal.position + glm::vec3{1.8f * animal.scale, 2.6f * animal.scale, 1.8f * animal.scale})) {
                    continue;
                }
                if (!boundAnimalShader) {
                    glUseProgram(animalProgram_.id());
                    glProgramUniformMatrix4fv(animalProgram_.id(), locAnimalViewProj_, 1, GL_FALSE, glm::value_ptr(viewProj));
                    glProgramUniform3fv(animalProgram_.id(), locAnimalCameraPos_, 1, glm::value_ptr(camTransform.position));
                    glProgramUniform3fv(animalProgram_.id(), locAnimalSkyColor_, 1, glm::value_ptr(daylight.skyColor));
                    glProgramUniform3fv(animalProgram_.id(), locAnimalSunDir_, 1, glm::value_ptr(daylight.sunDir));
                    glProgramUniform1f(animalProgram_.id(), locAnimalSunIntensity_, daylight.sunIntensity);
                    glProgramUniform1f(animalProgram_.id(), locAnimalFogStart_, daylight.fogStart);
                    glProgramUniform1f(animalProgram_.id(), locAnimalFogEnd_, daylight.fogEnd);
                    boundAnimalShader = true;
                    boundEntityShader = false;
                }
                const std::size_t stIdx = std::min(static_cast<std::size_t>(std::max(0, animal.animState)), gpu.stateAnimIdx.size() - 1U);
                evaluateBbPose(gpu.cpu, gpu.stateAnimIdx[stIdx], animal.animTime, animalBoneScratch_);
                if (animalBoneScratch_.size() < kMaxBbBones) {
                    animalBoneScratch_.resize(kMaxBbBones, glm::mat4{1.0f});
                }
                glProgramUniformMatrix4fv(
                    animalProgram_.id(),
                    locAnimalBones_,
                    static_cast<GLsizei>(kMaxBbBones),
                    GL_FALSE,
                    glm::value_ptr(animalBoneScratch_[0]));

                glm::mat4 mAnimal{1.0f};
                mAnimal = glm::translate(mAnimal, animal.position);
                mAnimal = glm::rotate(mAnimal, animal.yawRad, glm::vec3{0.0f, 1.0f, 0.0f});
                mAnimal = glm::scale(mAnimal, glm::vec3{animal.scale});
                glProgramUniformMatrix4fv(animalProgram_.id(), locAnimalModel_, 1, GL_FALSE, glm::value_ptr(mAnimal));
                glProgramUniform1f(animalProgram_.id(), locAnimalSkyLight_, static_cast<f32>(lightChannel(animal.light, 3)) / 15.0f);
                const f32 blk = static_cast<f32>(std::max({lightChannel(animal.light, 0), lightChannel(animal.light, 1), lightChannel(animal.light, 2)})) / 15.0f;
                glProgramUniform1f(animalProgram_.id(), locAnimalBlockLight_, blk);

                glBindTextureUnit(0, gpu.texture.id());
                glBindVertexArray(gpu.vao.id());
                glDrawElements(GL_TRIANGLES, static_cast<GLsizei>(gpu.indexCount), GL_UNSIGNED_INT, nullptr);
                stats.trianglesDrawn += gpu.indexCount / 3U;
            }
        }

        // ---------------- Pass 1.584c: Clay Forming Plates & Permanent Kilns ----------------
        {
            const auto plateView = registry.view<const ClayPlateEntity>();
            const auto kilnView = registry.view<const KilnEntity>();

            // Draw solid wooden/stone Forming Plate bases and Kiln blocks using entityProgram_
            const auto ensureEntityShader = [&]() {
                if (!boundEntityShader) {
                    glUseProgram(entityProgram_.id());
                    glProgramUniformMatrix4fv(entityProgram_.id(), locEntityViewProj_, 1, GL_FALSE, glm::value_ptr(viewProj));
                    glProgramUniform3fv(entityProgram_.id(), locEntityCameraPos_, 1, glm::value_ptr(camTransform.position));
                    glProgramUniform3fv(entityProgram_.id(), locEntitySkyColor_, 1, glm::value_ptr(daylight.skyColor));
                    glProgramUniform3fv(entityProgram_.id(), locEntitySunDir_, 1, glm::value_ptr(daylight.sunDir));
                    glProgramUniform1f(entityProgram_.id(), locEntitySunIntensity_, daylight.sunIntensity);
                    glProgramUniform1f(entityProgram_.id(), locEntityFogStart_, daylight.fogStart);
                    glProgramUniform1f(entityProgram_.id(), locEntityFogEnd_, daylight.fogEnd);
                    glProgramUniformMatrix4fv(entityProgram_.id(), locEntityLightSpace_, 1, GL_FALSE, glm::value_ptr(lightSpace));
                    glProgramUniform1i(entityProgram_.id(), locEntityShadowsEnabled_, shadowsEnabled ? 1 : 0);
                    glProgramUniform3f(entityProgram_.id(), locEntityBlockLight_, 0.0f, 0.0f, 0.0f);
                    glProgramUniform1f(entityProgram_.id(), locEntitySkyLight_, 1.0f);
                    boundEntityShader = true;
                }
            };

            for (const auto [entity, plate] : plateView.each()) {
                (void)entity;
                if (!frustum.intersectsAabb(
                        plate.basePos - glm::vec3{0.6f, 0.1f, 0.6f},
                        plate.basePos + glm::vec3{0.6f, 0.8f, 0.6f})) {
                    continue;
                }
                ensureEntityShader();
                glBindVertexArray(cubeVao_.id());
                glm::mat4 mBase = glm::translate(glm::mat4{1.0f}, plate.basePos);
                mBase = glm::scale(mBase, glm::vec3{0.72f, 0.055f, 0.72f});
                glProgramUniformMatrix4fv(entityProgram_.id(), locEntityModel_, 1, GL_FALSE, glm::value_ptr(mBase));
                const glm::vec3 plateCol{0.62f, 0.54f, 0.44f};
                glProgramUniform3fv(entityProgram_.id(), locEntityColor_, 1, glm::value_ptr(plateCol));
                glDrawArrays(GL_TRIANGLES, 0, static_cast<GLsizei>(kUnitCubeVerts.size()));
                stats.trianglesDrawn += static_cast<u32>(kUnitCubeVerts.size() / 3U);
            }

            // Grid-snapped 1m x 1m tilled farmland plots (furrowed soil + wheat growth stages)
            const auto farmView = registry.view<const FarmlandPlotEntity>();
            for (const auto [entity, plot] : farmView.each()) {
                (void)entity;
                if (!frustum.intersectsAabb(
                        plot.worldPos - glm::vec3{0.6f, 0.1f, 0.6f},
                        plot.worldPos + glm::vec3{0.6f, 1.0f, 0.6f})) {
                    continue;
                }
                ensureEntityShader();
                glBindVertexArray(cubeVao_.id());
                const glm::vec3 baseCol = plot.wet
                    ? glm::vec3{0.19f, 0.12f, 0.08f}
                    : glm::vec3{0.34f, 0.22f, 0.13f};
                const glm::vec3 ridgeCol = plot.wet
                    ? glm::vec3{0.25f, 0.16f, 0.10f}
                    : glm::vec3{0.42f, 0.28f, 0.17f};

                // Base soil pad
                glm::mat4 mPad = glm::translate(glm::mat4{1.0f}, plot.worldPos);
                mPad = glm::scale(mPad, glm::vec3{0.94f, 0.055f, 0.94f});
                glProgramUniformMatrix4fv(entityProgram_.id(), locEntityModel_, 1, GL_FALSE, glm::value_ptr(mPad));
                glProgramUniform3fv(entityProgram_.id(), locEntityColor_, 1, glm::value_ptr(baseCol));
                glDrawArrays(GL_TRIANGLES, 0, static_cast<GLsizei>(kUnitCubeVerts.size()));
                stats.trianglesDrawn += static_cast<u32>(kUnitCubeVerts.size() / 3U);

                // 3 crisp plowed ridges along X
                for (i32 ri = -1; ri <= 1; ++ri) {
                    glm::mat4 mRidge = glm::translate(
                        glm::mat4{1.0f},
                        plot.worldPos + glm::vec3{0.0f, 0.045f, static_cast<f32>(ri) * 0.28f});
                    mRidge = glm::scale(mRidge, glm::vec3{0.90f, 0.055f, 0.16f});
                    glProgramUniformMatrix4fv(entityProgram_.id(), locEntityModel_, 1, GL_FALSE, glm::value_ptr(mRidge));
                    glProgramUniform3fv(entityProgram_.id(), locEntityColor_, 1, glm::value_ptr(ridgeCol));
                    glDrawArrays(GL_TRIANGLES, 0, static_cast<GLsizei>(kUnitCubeVerts.size()));
                    stats.trianglesDrawn += static_cast<u32>(kUnitCubeVerts.size() / 3U);
                }

                // Crop stalks when planted
                if (plot.planted) {
                    const f32 cropH = (plot.growthStage == 0) ? 0.14f
                                    : (plot.growthStage == 1) ? 0.28f
                                    : (plot.growthStage == 2) ? 0.48f
                                                              : 0.64f;
                    const bool lowN = (plot.soil.n < 70U);
                    const glm::vec3 cropCol = (plot.growthStage >= 3)
                        ? glm::vec3{0.92f, 0.78f, 0.24f}  // Ripe golden grain
                        : lowN
                            ? glm::vec3{0.78f, 0.76f, 0.28f} // Pale yellow (Nitrogen deficiency!)
                            : (plot.growthStage >= 2)
                                ? glm::vec3{0.46f, 0.76f, 0.24f}
                                : glm::vec3{0.34f, 0.68f, 0.28f};
                    for (i32 cz = -1; cz <= 1; cz += 2) {
                        for (i32 cx = -1; cx <= 1; cx += 2) {
                            glm::mat4 mCrop = glm::translate(
                                glm::mat4{1.0f},
                                plot.worldPos + glm::vec3{static_cast<f32>(cx) * 0.22f, 0.08f, static_cast<f32>(cz) * 0.22f});
                            mCrop = glm::scale(mCrop, glm::vec3{0.11f, cropH, 0.11f});
                            glProgramUniformMatrix4fv(entityProgram_.id(), locEntityModel_, 1, GL_FALSE, glm::value_ptr(mCrop));
                            glProgramUniform3fv(entityProgram_.id(), locEntityColor_, 1, glm::value_ptr(cropCol));
                            glDrawArrays(GL_TRIANGLES, 0, static_cast<GLsizei>(kUnitCubeVerts.size()));
                            stats.trianglesDrawn += static_cast<u32>(kUnitCubeVerts.size() / 3U);
                        }
                    }
                }
            }

            for (const auto [entity, ke] : kilnView.each()) {
                (void)entity;
                const KilnStation& k = ke.kiln;
                if (!frustum.intersectsAabb(
                        k.worldPos - glm::vec3{0.8f, 0.1f, 0.8f},
                        k.worldPos + glm::vec3{0.8f, 1.5f, 0.8f})) {
                    continue;
                }
                ensureEntityShader();
                glBindVertexArray(cubeVao_.id());
                // Outer stone/terracotta kiln body
                glm::mat4 mBody = glm::translate(glm::mat4{1.0f}, k.worldPos);
                mBody = glm::scale(mBody, glm::vec3{1.12f, 0.92f, 1.12f});
                glProgramUniformMatrix4fv(entityProgram_.id(), locEntityModel_, 1, GL_FALSE, glm::value_ptr(mBody));
                const glm::vec3 kilnCol{0.48f, 0.36f, 0.28f};
                glProgramUniform3fv(entityProgram_.id(), locEntityColor_, 1, glm::value_ptr(kilnCol));
                glDrawArrays(GL_TRIANGLES, 0, static_cast<GLsizei>(kUnitCubeVerts.size()));
                stats.trianglesDrawn += static_cast<u32>(kUnitCubeVerts.size() / 3U);
                // Tapered chimney cap
                glm::mat4 mCap = glm::translate(glm::mat4{1.0f}, k.worldPos + glm::vec3{0.0f, 0.92f, 0.0f});
                mCap = glm::scale(mCap, glm::vec3{0.72f, 0.36f, 0.72f});
                glProgramUniformMatrix4fv(entityProgram_.id(), locEntityModel_, 1, GL_FALSE, glm::value_ptr(mCap));
                const glm::vec3 capCol{0.38f, 0.29f, 0.23f};
                glProgramUniform3fv(entityProgram_.id(), locEntityColor_, 1, glm::value_ptr(capCol));
                glDrawArrays(GL_TRIANGLES, 0, static_cast<GLsizei>(kUnitCubeVerts.size()));
                stats.trianglesDrawn += static_cast<u32>(kUnitCubeVerts.size() / 3U);
                // Glowing firebox window when lit
                glm::mat4 mFire = glm::translate(glm::mat4{1.0f}, k.worldPos + glm::vec3{0.0f, 0.16f, 0.56f});
                mFire = glm::scale(mFire, glm::vec3{0.44f, 0.34f, 0.05f});
                glProgramUniformMatrix4fv(entityProgram_.id(), locEntityModel_, 1, GL_FALSE, glm::value_ptr(mFire));
                const glm::vec3 fireCol = k.burning() ? glm::vec3{1.0f, 0.52f, 0.14f} : glm::vec3{0.10f, 0.08f, 0.08f};
                glProgramUniform3fv(entityProgram_.id(), locEntityColor_, 1, glm::value_ptr(fireCol));
                glDrawArrays(GL_TRIANGLES, 0, static_cast<GLsizei>(kUnitCubeVerts.size()));
                stats.trianglesDrawn += static_cast<u32>(kUnitCubeVerts.size() / 3U);
            }

            // Draw smooth Surface Nets sculpted clay + translucent ghost guides
            bool boundClayShader = false;
            const auto ensureClayShader = [&]() {
                if (!boundClayShader) {
                    glUseProgram(clayProgram_.id());
                    glProgramUniformMatrix4fv(clayProgram_.id(), locClayViewProj_, 1, GL_FALSE, glm::value_ptr(viewProj));
                    glProgramUniform3fv(clayProgram_.id(), locClayCameraPos_, 1, glm::value_ptr(camTransform.position));
                    glProgramUniform3fv(clayProgram_.id(), locClaySkyColor_, 1, glm::value_ptr(daylight.skyColor));
                    glProgramUniform3fv(clayProgram_.id(), locClaySunDir_, 1, glm::value_ptr(daylight.sunDir));
                    glProgramUniform1f(clayProgram_.id(), locClaySunIntensity_, daylight.sunIntensity);
                    glProgramUniform1f(clayProgram_.id(), locClayFogStart_, daylight.fogStart);
                    glProgramUniform1f(clayProgram_.id(), locClayFogEnd_, daylight.fogEnd);
                    boundClayShader = true;
                    boundEntityShader = false;
                }
            };

            // Opaque sculpted clay first
            for (const auto [entity, plate] : plateView.each()) {
                (void)entity;
                if (!plate.work.has_value() || plate.workMesh.empty()) {
                    continue;
                }
                ensureClayShader();
                const glm::mat4 mClay = glm::translate(glm::mat4{1.0f}, plate.basePos + glm::vec3{0.0f, 0.055f, 0.0f});
                glProgramUniformMatrix4fv(clayProgram_.id(), locClayModel_, 1, GL_FALSE, glm::value_ptr(mClay));
                const glm::vec3 wetClay{0.62f, 0.49f, 0.40f};
                glProgramUniform3fv(clayProgram_.id(), locClayBaseColor_, 1, glm::value_ptr(wetClay));
                glProgramUniform1f(clayProgram_.id(), locClayAlpha_, 1.0f);
                glBindVertexArray(plate.workMesh.vao.id());
                glDrawElements(GL_TRIANGLES, static_cast<GLsizei>(plate.workMesh.indexCount), GL_UNSIGNED_INT, nullptr);
                stats.trianglesDrawn += plate.workMesh.indexCount / 3U;
            }

            // Translucent current-layer ghost guide (Vintage Story style: only missing cells on active layer!)
            glEnable(GL_BLEND);
            glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
            glDepthMask(GL_FALSE);
            for (const auto [entity, plate] : plateView.each()) {
                (void)entity;
                if (!plate.work.has_value() || plate.layerGhostMesh.empty()) {
                    continue;
                }
                ensureClayShader();
                const glm::mat4 mGhost = glm::translate(glm::mat4{1.0f}, plate.basePos + glm::vec3{0.0f, 0.055f, 0.0f});
                glProgramUniformMatrix4fv(clayProgram_.id(), locClayModel_, 1, GL_FALSE, glm::value_ptr(mGhost));
                const glm::vec3 ghostCol{0.96f, 0.96f, 0.99f};
                glProgramUniform3fv(clayProgram_.id(), locClayBaseColor_, 1, glm::value_ptr(ghostCol));
                glProgramUniform1f(clayProgram_.id(), locClayAlpha_, 0.34f);
                glBindVertexArray(plate.layerGhostMesh.vao.id());
                glDrawElements(GL_TRIANGLES, static_cast<GLsizei>(plate.layerGhostMesh.indexCount), GL_UNSIGNED_INT, nullptr);
                stats.trianglesDrawn += plate.layerGhostMesh.indexCount / 3U;
            }
            glDepthMask(GL_TRUE);
            glDisable(GL_BLEND);
        }

        // ---------------- Pass 1.585: flying 0.125m Teardown-style wood debris chips ----------------
        const auto debrisView = registry.view<const WoodDebris>();
        for (const auto [entity, deb] : debrisView.each()) {
            if (!boundEntityShader) {
                glUseProgram(entityProgram_.id());
                glProgramUniformMatrix4fv(
                    entityProgram_.id(), locEntityViewProj_, 1, GL_FALSE, glm::value_ptr(viewProj));
                glProgramUniform3fv(
                    entityProgram_.id(), locEntityCameraPos_, 1, glm::value_ptr(camTransform.position));
                glProgramUniform3fv(
                    entityProgram_.id(), locEntitySkyColor_, 1, glm::value_ptr(daylight.skyColor));
                glProgramUniform3fv(
                    entityProgram_.id(), locEntitySunDir_, 1, glm::value_ptr(daylight.sunDir));
                glProgramUniform1f(entityProgram_.id(), locEntitySunIntensity_, daylight.sunIntensity);
                glProgramUniform1f(entityProgram_.id(), locEntityFogStart_, daylight.fogStart);
                glProgramUniform1f(entityProgram_.id(), locEntityFogEnd_, daylight.fogEnd);
                glProgramUniformMatrix4fv(
                    entityProgram_.id(), locEntityLightSpace_, 1, GL_FALSE, glm::value_ptr(lightSpace));
                glProgramUniform1i(
                    entityProgram_.id(), locEntityShadowsEnabled_, shadowsEnabled ? 1 : 0);
                glBindVertexArray(cubeVao_.id());
                boundEntityShader = true;
            }
            const f32 remain = 1.0f - std::clamp(deb.ageSec / deb.maxAgeSec, 0.0f, 1.0f);
            const f32 shrink = std::clamp(remain / 0.25f, 0.0f, 1.0f);
            const f32 sz = kBuildVoxelSize * shrink;
            const bool isMoving = (glm::dot(deb.velocity, deb.velocity) > 0.08f);
            glm::mat4 m = glm::translate(glm::mat4{1.0f}, deb.position);
            m = glm::rotate(m, isMoving ? (deb.spin + deb.ageSec * 7.5f) : deb.spin, glm::vec3{0.6f, 0.8f, 0.3f});
            m = glm::scale(m, glm::vec3{sz});
            const glm::vec3 zeroLight{0.0f};
            glProgramUniformMatrix4fv(entityProgram_.id(), locEntityModel_, 1, GL_FALSE, glm::value_ptr(m));
            glProgramUniform3fv(entityProgram_.id(), locEntityColor_, 1, glm::value_ptr(deb.color));
            glProgramUniform3fv(entityProgram_.id(), locEntityBlockLight_, 1, glm::value_ptr(zeroLight));
            glProgramUniform1f(entityProgram_.id(), locEntitySkyLight_, 1.0f);
            glDrawArrays(GL_TRIANGLES, 0, static_cast<GLsizei>(kUnitCubeVerts.size()));
            stats.trianglesDrawn += static_cast<u32>(kUnitCubeVerts.size() / 3U);
        }

        // ---------------- Pass 1.586: intact falling cut-out voxel chunks ----------------
        const auto chunkFallView = registry.view<const FallingBuildChunk>();
        for (const auto [entity, fc] : chunkFallView.each()) {
            if (fc.mesh.empty()) {
                continue;
            }
            if (!boundEntityShader) {
                glUseProgram(entityProgram_.id());
                glProgramUniformMatrix4fv(
                    entityProgram_.id(), locEntityViewProj_, 1, GL_FALSE, glm::value_ptr(viewProj));
                glProgramUniform3fv(
                    entityProgram_.id(), locEntityCameraPos_, 1, glm::value_ptr(camTransform.position));
                glProgramUniform3fv(
                    entityProgram_.id(), locEntitySkyColor_, 1, glm::value_ptr(daylight.skyColor));
                glProgramUniform3fv(
                    entityProgram_.id(), locEntitySunDir_, 1, glm::value_ptr(daylight.sunDir));
                glProgramUniform1f(entityProgram_.id(), locEntitySunIntensity_, daylight.sunIntensity);
                glProgramUniform1f(entityProgram_.id(), locEntityFogStart_, daylight.fogStart);
                glProgramUniform1f(entityProgram_.id(), locEntityFogEnd_, daylight.fogEnd);
                glProgramUniformMatrix4fv(
                    entityProgram_.id(), locEntityLightSpace_, 1, GL_FALSE, glm::value_ptr(lightSpace));
                glProgramUniform1i(
                    entityProgram_.id(), locEntityShadowsEnabled_, shadowsEnabled ? 1 : 0);
                boundEntityShader = true;
            }
            const f32 remain = 1.0f - std::clamp(fc.ageSec / fc.maxAgeSec, 0.0f, 1.0f);
            const f32 shrink = std::clamp(remain / 0.20f, 0.0f, 1.0f);
            glm::mat4 m = glm::translate(glm::mat4{1.0f}, fc.position);
            m = glm::rotate(m, fc.yawRad + fc.euler.y, glm::vec3{0.0f, 1.0f, 0.0f});
            m = glm::rotate(m, fc.euler.x, glm::vec3{1.0f, 0.0f, 0.0f});
            m = glm::rotate(m, fc.euler.z, glm::vec3{0.0f, 0.0f, 1.0f});
            m = glm::scale(m, glm::vec3{shrink});

            const glm::vec3 zeroLight{0.0f};
            glProgramUniformMatrix4fv(entityProgram_.id(), locEntityModel_, 1, GL_FALSE, glm::value_ptr(m));
            glProgramUniform3fv(entityProgram_.id(), locEntityColor_, 1, glm::value_ptr(fc.color));
            glProgramUniform3fv(entityProgram_.id(), locEntityBlockLight_, 1, glm::value_ptr(zeroLight));
            glProgramUniform1f(entityProgram_.id(), locEntitySkyLight_, 1.0f);
            glBindVertexArray(fc.mesh.vao.id());
            glDrawElements(
                GL_TRIANGLES,
                static_cast<GLsizei>(fc.mesh.indexCount),
                GL_UNSIGNED_INT,
                nullptr);
            stats.trianglesDrawn += fc.mesh.indexCount / 3U;
        }
        if (boundEntityShader) {
            glBindVertexArray(cubeVao_.id());
        }

        // ---------------- Pass 1.588: medieval wooden waterwheels ----------------
        if (waterwheels != nullptr && !waterwheels->empty()) {
            auto ensureEntityBound = [&]() {
                if (!boundEntityShader) {
                    glUseProgram(entityProgram_.id());
                    glProgramUniformMatrix4fv(
                        entityProgram_.id(), locEntityViewProj_, 1, GL_FALSE, glm::value_ptr(viewProj));
                    glProgramUniform3fv(
                        entityProgram_.id(), locEntityCameraPos_, 1, glm::value_ptr(camTransform.position));
                    glProgramUniform3fv(
                        entityProgram_.id(), locEntitySkyColor_, 1, glm::value_ptr(daylight.skyColor));
                    glProgramUniform3fv(
                        entityProgram_.id(), locEntitySunDir_, 1, glm::value_ptr(daylight.sunDir));
                    glProgramUniform1f(entityProgram_.id(), locEntitySunIntensity_, daylight.sunIntensity);
                    glProgramUniform1f(entityProgram_.id(), locEntityFogStart_, daylight.fogStart);
                    glProgramUniform1f(entityProgram_.id(), locEntityFogEnd_, daylight.fogEnd);
                    glProgramUniformMatrix4fv(
                        entityProgram_.id(), locEntityLightSpace_, 1, GL_FALSE, glm::value_ptr(lightSpace));
                    glProgramUniform1i(
                        entityProgram_.id(), locEntityShadowsEnabled_, shadowsEnabled ? 1 : 0);
                    glBindVertexArray(cubeVao_.id());
                    boundEntityShader = true;
                }
            };
            auto drawBox = [&](const glm::mat4& m, const glm::vec3& col) {
                glProgramUniformMatrix4fv(entityProgram_.id(), locEntityModel_, 1, GL_FALSE, glm::value_ptr(m));
                glProgramUniform3fv(entityProgram_.id(), locEntityColor_, 1, glm::value_ptr(col));
                glDrawArrays(GL_TRIANGLES, 0, static_cast<GLsizei>(kUnitCubeVerts.size()));
                stats.trianglesDrawn += static_cast<u32>(kUnitCubeVerts.size() / 3U);
            };

            const glm::vec3 darkWood{0.34f, 0.22f, 0.13f};
            const glm::vec3 midWood{0.52f, 0.35f, 0.20f};
            const glm::vec3 paddleWood{0.64f, 0.44f, 0.26f};
            const glm::vec3 ironCol{0.28f, 0.30f, 0.33f};
            const glm::vec3 zeroLight{0.0f};

            for (const WaterwheelState& wh : *waterwheels) {
                if (!frustum.intersectsAabb(
                        wh.worldPos - glm::vec3{wh.radius + 1.0f},
                        wh.worldPos + glm::vec3{wh.radius + 1.0f, wh.radius * 2.2f, wh.radius + 1.0f})) {
                    continue;
                }
                ensureEntityBound();
                glProgramUniform3fv(entityProgram_.id(), locEntityBlockLight_, 1, glm::value_ptr(zeroLight));
                glProgramUniform1f(entityProgram_.id(), locEntitySkyLight_, 1.0f);

                const glm::vec3 hubPos = wh.worldPos + glm::vec3{0.0f, wh.radius * 0.92f, 0.0f};
                const glm::mat4 baseFrame = glm::rotate(
                    glm::translate(glm::mat4{1.0f}, hubPos),
                    wh.yawRad,
                    glm::vec3{0.0f, 1.0f, 0.0f});

                // Support posts flanking the wheel along local X
                for (f32 side : {-1.0f, 1.0f}) {
                    const f32 sx = side * (wh.width * 0.5f + 0.20f);
                    glm::mat4 post = glm::translate(baseFrame, glm::vec3{sx, -wh.radius * 0.92f, 0.0f});
                    post = glm::scale(post, glm::vec3{0.20f, wh.radius * 1.15f, 0.24f});
                    drawBox(post, darkWood);
                }

                // Rotating hub & axle
                const glm::mat4 spinFrame = glm::rotate(
                    baseFrame, wh.angleRad, glm::vec3{1.0f, 0.0f, 0.0f});
                {
                    glm::mat4 axle = glm::translate(spinFrame, glm::vec3{0.0f, -0.14f, 0.0f});
                    axle = glm::scale(axle, glm::vec3{wh.width + 0.65f, 0.28f, 0.28f});
                    drawBox(axle, ironCol);
                }

                // 8 radial spokes & wide paddles
                constexpr i32 kPaddles = 8;
                constexpr f32 kTwoPi = 6.28318530717958647692f;
                for (i32 p = 0; p < kPaddles; ++p) {
                    const f32 ang = (kTwoPi * static_cast<f32>(p)) / static_cast<f32>(kPaddles);
                    const glm::mat4 arm = glm::rotate(spinFrame, ang, glm::vec3{1.0f, 0.0f, 0.0f});
                    // Left & right timber rim spokes
                    for (f32 side : {-0.46f, 0.46f}) {
                        glm::mat4 spoke = glm::translate(arm, glm::vec3{side * wh.width, 0.0f, 0.0f});
                        spoke = glm::scale(spoke, glm::vec3{0.11f, wh.radius, 0.14f});
                        drawBox(spoke, midWood);
                    }
                    // Flat paddle blade catching the water current
                    glm::mat4 blade = glm::translate(arm, glm::vec3{0.0f, wh.radius - 0.16f, -0.06f});
                    blade = glm::scale(blade, glm::vec3{wh.width, 0.34f, 0.11f});
                    drawBox(blade, paddleWood);
                }
            }
        }

        // ---------------- Pass 1.59: water spring markers ----------------
        const auto springTerrainView = registry.view<const TerrainChunkTag>();
        for (const auto [entity, tTag] : springTerrainView.each()) {
            if (tTag.springHeads.empty()) {
                continue;
            }
            for (const auto& head : tTag.springHeads) {
                const glm::vec3& spPos = head.position;
                if (!frustum.intersectsAabb(spPos - glm::vec3{2.0f}, spPos + glm::vec3{2.0f})) {
                    continue;
                }
                if (!boundEntityShader) {
                    glUseProgram(entityProgram_.id());
                    glProgramUniformMatrix4fv(
                        entityProgram_.id(), locEntityViewProj_, 1, GL_FALSE, glm::value_ptr(viewProj));
                    glProgramUniform3fv(
                        entityProgram_.id(), locEntityCameraPos_, 1, glm::value_ptr(camTransform.position));
                    glProgramUniform3fv(
                        entityProgram_.id(), locEntitySkyColor_, 1, glm::value_ptr(daylight.skyColor));
                    glProgramUniform3fv(
                        entityProgram_.id(), locEntitySunDir_, 1, glm::value_ptr(daylight.sunDir));
                    glProgramUniform1f(entityProgram_.id(), locEntitySunIntensity_, daylight.sunIntensity);
                    glProgramUniform1f(entityProgram_.id(), locEntityFogStart_, daylight.fogStart);
                    glProgramUniform1f(entityProgram_.id(), locEntityFogEnd_, daylight.fogEnd);
                    glProgramUniformMatrix4fv(
                        entityProgram_.id(), locEntityLightSpace_, 1, GL_FALSE, glm::value_ptr(lightSpace));
                    glProgramUniform1i(
                        entityProgram_.id(), locEntityShadowsEnabled_, shadowsEnabled ? 1 : 0);
                    glBindVertexArray(cubeVao_.id());
                    boundEntityShader = true;
                }

                const glm::vec3 springColor{0.12f, 0.60f, 0.82f};
                const glm::vec3 zeroLight{0.0f};
                glProgramUniform3fv(entityProgram_.id(), locEntityBlockLight_, 1, glm::value_ptr(zeroLight));
                glProgramUniform1f(entityProgram_.id(), locEntitySkyLight_, 1.0f);
                const glm::mat4 model = glm::scale(
                    glm::translate(glm::mat4{1.0f}, spPos + glm::vec3{0.0f, 0.10f, 0.0f}),
                    glm::vec3{0.8f});
                glBindVertexArray(cubeVao_.id());
                glProgramUniform3fv(entityProgram_.id(), locEntityColor_, 1, glm::value_ptr(springColor));
                glProgramUniformMatrix4fv(
                    entityProgram_.id(), locEntityModel_, 1, GL_FALSE, glm::value_ptr(model));
                glDrawArrays(GL_TRIANGLES, 0, static_cast<GLsizei>(kUnitCubeVerts.size()));
                stats.trianglesDrawn += static_cast<u32>(kUnitCubeVerts.size() / 3U);
            }
        }

        // ---------------- Pass 1.6: two instanced tree draws ----------------
        // All branch segments share one VAO; all foliage clusters share another.
        if (branchCount > 0U || foliageCount > 0U) {
            glUseProgram(treeProgram_.id());
            glProgramUniformMatrix4fv(
                treeProgram_.id(), locTreeViewProj_, 1, GL_FALSE, glm::value_ptr(viewProj));
            glProgramUniform1f(treeProgram_.id(), locTreeTimeSec_, static_cast<f32>(nowSec));
            glProgramUniform3fv(
                treeProgram_.id(), locTreeCameraPos_, 1, glm::value_ptr(camTransform.position));
            glProgramUniform3fv(
                treeProgram_.id(), locTreeSkyColor_, 1, glm::value_ptr(daylight.skyColor));
            glProgramUniform3fv(
                treeProgram_.id(), locTreeSunDir_, 1, glm::value_ptr(daylight.sunDir));
            glProgramUniform1f(treeProgram_.id(), locTreeSunIntensity_, daylight.sunIntensity);
            glProgramUniform1f(treeProgram_.id(), locTreeFogStart_, daylight.fogStart);
            glProgramUniform1f(treeProgram_.id(), locTreeFogEnd_, daylight.fogEnd);
            glProgramUniformMatrix4fv(
                treeProgram_.id(), locTreeLightSpace_, 1, GL_FALSE, glm::value_ptr(lightSpace));
            glProgramUniform1i(treeProgram_.id(), locTreeShadowsEnabled_, shadowsEnabled ? 1 : 0);
            glBindTextureUnit(0, foliageArray_.id());

            glEnable(GL_CULL_FACE); // Solid closed branch geometry (no hollow discard carving!)
            glProgramUniform1i(treeProgram_.id(), locTreeIsFoliage_, 0);
            if (branchCount > 0U) {
                glBindVertexArray(branchMesh_.vao.id());
                glDrawElementsInstanced(
                    GL_TRIANGLES,
                    static_cast<GLsizei>(branchMesh_.indexCount),
                    GL_UNSIGNED_INT,
                    nullptr,
                    static_cast<GLsizei>(branchCount));
                stats.trianglesDrawn += (branchMesh_.indexCount / 3U) * branchCount;
            }

            // Crossed-X foliage planes are two-sided and use alpha cutout instead of blending.
            glDisable(GL_CULL_FACE);
            glProgramUniform1i(treeProgram_.id(), locTreeIsFoliage_, 1);
            if (foliageCount > 0U) {
                glBindVertexArray(foliageMesh_.vao.id());
                glDrawElementsInstanced(
                    GL_TRIANGLES,
                    static_cast<GLsizei>(foliageMesh_.indexCount),
                    GL_UNSIGNED_INT,
                    nullptr,
                    static_cast<GLsizei>(foliageCount));
                stats.trianglesDrawn += (foliageMesh_.indexCount / 3U) * foliageCount;
            }
            glEnable(GL_CULL_FACE);

            if (!waterDraws_.empty()) {
                glUseProgram(voxelProgram_.id());
            }
        } else if (boundEntityShader && !waterDraws_.empty()) {
            glUseProgram(voxelProgram_.id());
        }
    }

    // ---------------- Pass 2: translucent water (back-to-front) ----------------
    if (!waterDraws_.empty()) {
        std::sort(
            waterDraws_.begin(),
            waterDraws_.end(),
            [](const WaterDraw& a, const WaterDraw& b) noexcept { return a.distSq > b.distSq; });

        glDepthMask(GL_FALSE);   // Water must not hide what's behind other water
        glDisable(GL_CULL_FACE); // Surface visible from below while swimming
        glProgramUniform1f(voxelProgram_.id(), locAlpha_, waterAlpha_);

        for (const WaterDraw& w : waterDraws_) {
            glProgramUniform3fv(
                voxelProgram_.id(), locChunkOrigin_, 1, glm::value_ptr(w.origin));
            glBindVertexArray(w.mesh->vao.id());
            glDrawElements(
                GL_TRIANGLES,
                static_cast<GLsizei>(w.mesh->indexCount),
                GL_UNSIGNED_INT,
                nullptr);
            stats.trianglesDrawn += w.mesh->indexCount / 3U;
        }

        glEnable(GL_CULL_FACE);
        glDepthMask(GL_TRUE);
    }

    // ---------------- Pass 2B: Overworld heightmap water (with shoreline foam) ----------------
    if (!terrainWaterDraws_.empty()) {
        std::sort(
            terrainWaterDraws_.begin(),
            terrainWaterDraws_.end(),
            [](const WaterDraw& a, const WaterDraw& b) noexcept { return a.distSq > b.distSq; });

        glUseProgram(terrainProgram_.id());
        glProgramUniformMatrix4fv(
            terrainProgram_.id(), locTerrainViewProj_, 1, GL_FALSE, glm::value_ptr(viewProj));
        glProgramUniform3fv(
            terrainProgram_.id(), locTerrainCameraPos_, 1, glm::value_ptr(camTransform.position));
        glProgramUniform3fv(
            terrainProgram_.id(), locTerrainSkyColor_, 1, glm::value_ptr(daylight.skyColor));
        glProgramUniform3fv(
            terrainProgram_.id(), locTerrainSunDir_, 1, glm::value_ptr(daylight.sunDir));
        glProgramUniform1f(terrainProgram_.id(), locTerrainSunIntensity_, daylight.sunIntensity);
        glProgramUniform1f(terrainProgram_.id(), locTerrainFogStart_, daylight.fogStart);
        glProgramUniform1f(terrainProgram_.id(), locTerrainFogEnd_, daylight.fogEnd);
        glProgramUniform1f(terrainProgram_.id(), locTerrainWaterLevel_, daylight.waterLevel);
        glProgramUniform1f(terrainProgram_.id(), locTerrainSnowLevel_, daylight.snowLevel);
        glProgramUniform1f(terrainProgram_.id(), locTerrainTimeSec_, static_cast<f32>(nowSec));
        glProgramUniform1i(terrainProgram_.id(), locTerrainIsWaterPass_, 1);
        glProgramUniform1f(terrainProgram_.id(), locTerrainLowPolyAmount_, 0.0f);
        glProgramUniform1i(terrainProgram_.id(), locTerrainMoistureDebug_, 0);
        glProgramUniformMatrix4fv(
            terrainProgram_.id(), locTerrainLightSpace_, 1, GL_FALSE, glm::value_ptr(lightSpace));
        glProgramUniform1i(terrainProgram_.id(), locTerrainShadowsEnabled_, shadowsEnabled ? 1 : 0);

        glEnable(GL_BLEND);
        glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
        glDepthMask(GL_FALSE);
        glDisable(GL_CULL_FACE);

        for (const WaterDraw& w : terrainWaterDraws_) {
            glProgramUniform3fv(
                terrainProgram_.id(), locTerrainChunkOrigin_, 1, glm::value_ptr(w.origin));
            glBindVertexArray(w.mesh->vao.id());
            glDrawElements(
                GL_TRIANGLES,
                static_cast<GLsizei>(w.mesh->indexCount),
                GL_UNSIGNED_INT,
                nullptr);
            stats.trianglesDrawn += w.mesh->indexCount / 3U;
        }

        glEnable(GL_CULL_FACE);
        glDepthMask(GL_TRUE);
    }

    // ---------------- Pass 2C: Flowing spline mountain rivers & waterfalls ----------------
    {
        const auto riverView = registry.view<const RiverRegionTag, const RiverGpuMesh>();
        if (riverView.begin() != riverView.end()) {
            glUseProgram(riverProgram_.id());
            glProgramUniformMatrix4fv(
                riverProgram_.id(), locRiverViewProj_, 1, GL_FALSE, glm::value_ptr(viewProj));
            glProgramUniform3fv(
                riverProgram_.id(), locRiverCameraPos_, 1, glm::value_ptr(camTransform.position));
            glProgramUniform3fv(
                riverProgram_.id(), locRiverSkyColor_, 1, glm::value_ptr(daylight.skyColor));
            glProgramUniform3fv(
                riverProgram_.id(), locRiverSunDir_, 1, glm::value_ptr(daylight.sunDir));
            glProgramUniform1f(riverProgram_.id(), locRiverSunIntensity_, daylight.sunIntensity);
            glProgramUniform1f(riverProgram_.id(), locRiverFogStart_, daylight.fogStart);
            glProgramUniform1f(riverProgram_.id(), locRiverFogEnd_, daylight.fogEnd);
            glProgramUniform1f(riverProgram_.id(), locRiverTimeSec_, static_cast<f32>(nowSec));

            glDepthMask(GL_FALSE);
            glDisable(GL_CULL_FACE);

            for (const auto [entity, rTag, rMesh] : riverView.each()) {
                if (rMesh.empty()) {
                    continue;
                }
                if (!frustum.intersectsAabb(rTag.boundsMin, rTag.boundsMax)) {
                    continue;
                }
                glBindVertexArray(rMesh.vao.id());
                glDrawElements(
                    GL_TRIANGLES,
                    static_cast<GLsizei>(rMesh.indexCount),
                    GL_UNSIGNED_INT,
                    nullptr);
                stats.trianglesDrawn += rMesh.indexCount / 3U;
            }

            glEnable(GL_CULL_FACE);
            glDepthMask(GL_TRUE);
        }
    }

    if (renderWorldScene && playerController && !playerController->thirdPerson && !drawMap &&
        !(mainMenuUi && mainMenuUi->isOpen()) && !(loadingOverlay && loadingOverlay->active)) {
        const auto pose=playerAnimationPose(animations_,playerController->walkPhase,playerController->walkBlend,
            playerController->actionPhase,playerController->actionBlend,static_cast<f32>(nowSec),camTransform.pitchDeg,
            playerController->holdStyle,&playerController->swing);
        const auto arms=firstPersonArms(
            pose,
            playerController->holdStyle,
            &playerController->swing,
            playerController->walkPhase,
            playerController->walkBlend);
        const auto& nodes=animationRig(AnimationTarget::PlayerIdle);
        const glm::mat4 projection=camera.projectionMatrix(static_cast<f32>(safeWidth)/static_cast<f32>(safeHeight));
        glUseProgram(entityProgram_.id());
        glProgramUniformMatrix4fv(entityProgram_.id(),locEntityViewProj_,1,GL_FALSE,glm::value_ptr(projection));
        glProgramUniform3f(entityProgram_.id(),locEntityCameraPos_,0,0,0);
        glProgramUniform3fv(entityProgram_.id(),locEntitySkyColor_,1,glm::value_ptr(daylight.skyColor));
        glProgramUniform3fv(entityProgram_.id(),locEntitySunDir_,1,glm::value_ptr(daylight.sunDir));
        glProgramUniform1f(entityProgram_.id(),locEntitySunIntensity_,std::max(daylight.sunIntensity,.55f));
        glProgramUniform1f(entityProgram_.id(),locEntityFogStart_,100);
        glProgramUniform1f(entityProgram_.id(),locEntityFogEnd_,200);
        glProgramUniform1i(entityProgram_.id(),locEntityShadowsEnabled_,0);
        glProgramUniform3f(entityProgram_.id(),locEntityBlockLight_,0,0,0);
        glProgramUniform1f(entityProgram_.id(),locEntitySkyLight_,1);
        glDepthRange(0,.01);
        glBindVertexArray(cubeVao_.id());
        if (playerController->carriedLogCount == 0) {
            for (std::size_t i=5;i<=8;++i) {
                setSkinNode(static_cast<i32>(i));
                const glm::mat4 model=glm::scale(glm::translate(arms[i],nodes[i].boxOffset),nodes[i].boxSize);
                glProgramUniformMatrix4fv(entityProgram_.id(),locEntityModel_,1,GL_FALSE,glm::value_ptr(model));
                glProgramUniform3fv(entityProgram_.id(),locEntityColor_,1,glm::value_ptr(nodes[i].color));
                glDrawArrays(GL_TRIANGLES,0,static_cast<GLsizei>(kUnitCubeVerts.size()));
                stats.trianglesDrawn += static_cast<u32>(kUnitCubeVerts.size()/3U);
            }
            setSkinNode(-1);
            for (const auto& detail : playerDetails()) {
                if (detail.node<5 || detail.node>8) continue;
                const glm::mat4 model=playerDetailModel(arms[detail.node],detail);
                glProgramUniformMatrix4fv(entityProgram_.id(),locEntityModel_,1,GL_FALSE,glm::value_ptr(model));
                glProgramUniform3fv(entityProgram_.id(),locEntityColor_,1,glm::value_ptr(detail.color));
                glDrawArrays(GL_TRIANGLES,0,static_cast<GLsizei>(kUnitCubeVerts.size()));
                stats.trianglesDrawn += static_cast<u32>(kUnitCubeVerts.size()/3U);
            }
        }
        const ToolType tool=toolForHotbarSlot(playerController->hotbarIndex);
        auto drawHeldCube = [&](const glm::mat4& m, const glm::vec3& col) {
            glBindVertexArray(cubeVao_.id());
            glProgramUniformMatrix4fv(entityProgram_.id(),locEntityModel_,1,GL_FALSE,glm::value_ptr(m));
            glProgramUniform3fv(entityProgram_.id(),locEntityColor_,1,glm::value_ptr(col));
            glDrawArrays(GL_TRIANGLES,0,static_cast<GLsizei>(kUnitCubeVerts.size()));
            stats.trianglesDrawn += static_cast<u32>(kUnitCubeVerts.size()/3U);
        };
        if (playerController->carriedLogCount > 0) {
            // Hide held tools while carrying logs!
        } else if (tool == ToolType::Chisel) {
            // Dual-wield: Chisel in Left hand + Hammer in Right hand!
            const glm::mat4 leftGrip = leftToolGrip(arms);
            const auto& chiselParts = toolMeshes_[static_cast<std::size_t>(ToolType::Chisel) - 1U];
            constexpr std::array<glm::vec3, 5> colors{{{.44f,.25f,.12f},{.20f,.12f,.07f},{.39f,.45f,.49f},{.69f,.75f,.78f},{.55f,.37f,.18f}}};
            for (std::size_t i = 0; i < chiselParts.size(); ++i) {
                if (!chiselParts[i].vertexCount) continue;
                glProgramUniformMatrix4fv(entityProgram_.id(), locEntityModel_, 1, GL_FALSE, glm::value_ptr(leftGrip));
                glProgramUniform3fv(entityProgram_.id(), locEntityColor_, 1, glm::value_ptr(colors[i]));
                glBindVertexArray(chiselParts[i].vao.id());
                glDrawArrays(GL_TRIANGLES, 0, static_cast<GLsizei>(chiselParts[i].vertexCount));
                stats.trianglesDrawn += chiselParts[i].vertexCount / 3U;
            }
            // Right-hand 3D Hammer seated firmly inside the palm (kUnitCubeVerts is [0..1] in Y!)
            const glm::mat4 rightGrip = toolGrip(arms);
            drawHeldCube(glm::scale(glm::translate(rightGrip, glm::vec3{0.0f, -0.06f, 0.0f}), glm::vec3{0.055f, 0.36f, 0.055f}),
                         glm::vec3{0.46f, 0.28f, 0.14f});
            drawHeldCube(glm::scale(glm::translate(rightGrip, glm::vec3{0.0f, 0.24f, 0.0f}), glm::vec3{0.22f, 0.10f, 0.10f}),
                         glm::vec3{0.42f, 0.46f, 0.52f});
            drawHeldCube(glm::scale(glm::translate(rightGrip, glm::vec3{0.10f, 0.235f, 0.0f}), glm::vec3{0.04f, 0.11f, 0.11f}),
                         glm::vec3{0.68f, 0.72f, 0.78f});
        } else if (tool >= ToolType::Axe && tool <= ToolType::Shovel) {
            const auto profile=assetCatalog_ ? assetCatalog_->profileFor(tool) :
                static_cast<AssetProfile>(static_cast<u8>(tool));
            const auto target=profileTarget(profile);
            glm::mat4 grip=toolGrip(arms);
            if (playerController->holdStyle == HoldStyle::Empty &&
                target != AnimationTarget::Count && animations_ && animations_->get(target)) {
                const auto& clip=*animations_->get(target);
                const f32 f=playerController->actionBlend>.01f ?
                    playerController->actionPhase/6.2831853f*static_cast<f32>(clip.frames) : 0;
                grip *= evaluateRig(target,sampleAnimation(clip,f,true))[0];
            }
            if (const auto* mesh=importedTool(tool)) {
                const glm::vec3 color{.55f,.58f,.62f};
                glProgramUniformMatrix4fv(entityProgram_.id(),locEntityModel_,1,GL_FALSE,glm::value_ptr(grip));
                glProgramUniform3fv(entityProgram_.id(),locEntityColor_,1,glm::value_ptr(color));
                glBindVertexArray(mesh->vao.id());
                glDrawArrays(GL_TRIANGLES,0,static_cast<GLsizei>(mesh->vertexCount));
                stats.trianglesDrawn+=mesh->vertexCount/3U;
            } else {
                constexpr std::array<glm::vec3,5> colors{{{.44f,.25f,.12f},{.20f,.12f,.07f},{.39f,.45f,.49f},{.69f,.75f,.78f},{.55f,.37f,.18f}}};
                const auto& parts=toolMeshes_[static_cast<std::size_t>(tool)-1U];
                for (std::size_t i=0;i<parts.size();++i) {
                    if (!parts[i].vertexCount) continue;
                    glProgramUniformMatrix4fv(entityProgram_.id(),locEntityModel_,1,GL_FALSE,glm::value_ptr(grip));
                    glProgramUniform3fv(entityProgram_.id(),locEntityColor_,1,glm::value_ptr(colors[i]));
                    glBindVertexArray(parts[i].vao.id());
                    glDrawArrays(GL_TRIANGLES,0,static_cast<GLsizei>(parts[i].vertexCount));
                    stats.trianglesDrawn += parts[i].vertexCount/3U;
                }
            }
        } else if (tool == ToolType::Torch) {
            // One-handed Torch seated solidly inside the right hand with flickering flame
            const glm::mat4 grip = toolGrip(arms);
            const f32 flick = 0.88f + 0.16f * std::sin(static_cast<f32>(nowSec) * 11.5f);
            drawHeldCube(glm::scale(glm::translate(grip, glm::vec3{0.0f, -0.06f, 0.0f}), glm::vec3{0.06f, 0.38f, 0.06f}),
                         glm::vec3{0.48f, 0.29f, 0.14f});
            glProgramUniform3f(entityProgram_.id(), locEntityBlockLight_, 1.0f, 0.72f, 0.30f);
            drawHeldCube(glm::scale(glm::translate(grip, glm::vec3{0.0f, 0.30f, 0.0f}), glm::vec3{0.11f * flick, 0.15f * flick, 0.11f * flick}),
                         glm::vec3{1.00f, 0.76f, 0.24f});
            glProgramUniform3f(entityProgram_.id(), locEntityBlockLight_, 0.0f, 0.0f, 0.0f);
        } else if (tool == ToolType::CratePlacer || tool == ToolType::Waterwheel || tool == ToolType::MineShaft) {
            // One-handed compact item seated in right hand
            const glm::mat4 grip = toolGrip(arms);
            const glm::vec3 col = (tool == ToolType::CratePlacer)
                ? glm::vec3{0.64f, 0.46f, 0.25f}
                : ((tool == ToolType::Waterwheel) ? glm::vec3{0.56f, 0.38f, 0.20f} : glm::vec3{0.48f, 0.52f, 0.58f});
            drawHeldCube(glm::scale(glm::translate(grip, glm::vec3{0.0f, 0.0f, 0.0f}), glm::vec3{0.20f, 0.20f, 0.20f}), col);
        }
        // First-person carried log resting firmly on the left shoulder with supporting forearm & flush end caps!
        // Note: kUnitCubeVerts spans Y in [0, 1], so rotating -85 deg around X sends +Y forward downrange (-Z).
        if (playerController->carriedLogCount > 0) {
            const f32 bobY = std::sin(playerController->walkPhase * 2.0f) * 0.014f * playerController->walkBlend;
            const f32 bobX = std::cos(playerController->walkPhase) * 0.008f * playerController->walkBlend;
            const auto& slot = playerController->carriedLogs[0];
            const glm::vec3 bark = treePaletteFor(slot.species, slot.treeSeed).barkColor;
            const glm::vec3 endCol = glm::mix(bark, glm::vec3{0.82f, 0.68f, 0.46f}, 0.58f);
            constexpr f32 kFpRad = 0.165f;
            constexpr f32 kFpLen = 1.05f;
            glm::mat4 mBase = glm::translate(glm::mat4{1.0f}, glm::vec3{-0.40f + bobX, -0.17f + bobY, -0.34f});
            mBase = glm::rotate(mBase, glm::radians(-85.0f), glm::vec3{1.0f, 0.0f, 0.0f});
            mBase = glm::rotate(mBase, glm::radians(8.0f), glm::vec3{0.0f, 0.0f, 1.0f});
            glm::mat4 mFp = glm::scale(mBase, glm::vec3{kFpRad, kFpLen, kFpRad});
            if (locEntitySurfacePattern_ >= 0) glProgramUniform1i(entityProgram_.id(), locEntitySurfacePattern_, 1);
            drawHeldCube(mFp, bark);
            // Flush pixelated growth-ring end caps on BOTH near (camera-facing) and far ends!
            if (locEntitySurfacePattern_ >= 0) glProgramUniform1i(entityProgram_.id(), locEntitySurfacePattern_, 2);
            for (const f32 capY : {-0.014f, kFpLen - 0.011f}) {
                glm::mat4 mCap = glm::scale(glm::translate(mBase, glm::vec3{0.0f, capY, 0.0f}), glm::vec3{kFpRad * 0.94f, 0.025f, kFpRad * 0.94f});
                drawHeldCube(mCap, endCol);
            }
            if (locEntitySurfacePattern_ >= 0) glProgramUniform1i(entityProgram_.id(), locEntitySurfacePattern_, 0);
            // Left forearm + hand cradling the underside/front of the carried log (The Forest style!)
            glm::mat4 mArm = glm::translate(glm::mat4{1.0f}, glm::vec3{-0.26f + bobX, -0.31f + bobY, -0.52f});
            mArm = glm::rotate(mArm, glm::radians(-26.0f), glm::vec3{0.0f, 1.0f, 0.0f});
            mArm = glm::rotate(mArm, glm::radians(24.0f), glm::vec3{0.0f, 0.0f, 1.0f});
            drawHeldCube(glm::scale(mArm, glm::vec3{0.11f, 0.20f, 0.11f}), glm::vec3{0.18f, 0.36f, 0.30f}); // Sleeve
            drawHeldCube(glm::scale(glm::translate(mArm, glm::vec3{0.0f, 0.19f, 0.0f}), glm::vec3{0.095f, 0.10f, 0.095f}), glm::vec3{0.82f, 0.67f, 0.54f}); // Hand
        }
        glDepthRange(0,1);
    }

    // -------------------------------------------------------------------------
    // Overlays: 3D targeted block wireframe + soft brush ring + 2D center crosshair
    // -------------------------------------------------------------------------
    glPolygonMode(GL_FRONT_AND_BACK, GL_FILL);
    glDisable(GL_CULL_FACE); // Overlay geometry is double-sided
    glUseProgram(overlayProgram_.id());

    const auto springOutlineView = registry.view<const TerrainChunkTag>();
    const glm::vec4 springOutlineColor{0.20f, 0.92f, 1.0f, 0.95f};

    // Highlight wireframe around aimed physical DroppedItem ([F] to pick up)
    {
        const glm::vec4 dropHiColor{1.0f, 0.92f, 0.42f, 0.98f};
        glBindVertexArray(boxVao_.id());
        for (const auto [entity, drop] : registry.view<const DroppedItem>().each()) {
            if (!drop.highlighted) continue;
            glm::mat4 m = glm::translate(glm::mat4{1.0f}, drop.position);
            m = glm::rotate(m, drop.yawRad, glm::vec3{0.0f, 1.0f, 0.0f});
            m = glm::scale(m, drop.scale + glm::vec3{0.08f, 0.08f, 0.08f});
            m = glm::translate(m, glm::vec3{-0.5f, -0.5f, -0.5f});
            const glm::mat4 mvp = viewProj * m;
            glProgramUniformMatrix4fv(overlayProgram_.id(), locOverlayMvp_, 1, GL_FALSE, glm::value_ptr(mvp));
            glProgramUniform4fv(overlayProgram_.id(), locOverlayColor_, 1, glm::value_ptr(dropHiColor));
            glDrawArrays(GL_TRIANGLES, 0, static_cast<GLsizei>(kBoxTriVertCount));
        }
    }

    // 3D placed Mine Shafts (stone-rimmed pit entrance with wooden timber frame)
    if (renderWorldScene && daylight.mineShafts != nullptr && !daylight.mineShafts->empty()) {
        glUseProgram(entityProgram_.id());
        glProgramUniformMatrix4fv(entityProgram_.id(), locEntityViewProj_, 1, GL_FALSE, glm::value_ptr(viewProj));
        glProgramUniform3fv(entityProgram_.id(), locEntityCameraPos_, 1, glm::value_ptr(camTransform.position));
        glProgramUniform3fv(entityProgram_.id(), locEntitySkyColor_, 1, glm::value_ptr(daylight.skyColor));
        glProgramUniform3fv(entityProgram_.id(), locEntitySunDir_, 1, glm::value_ptr(daylight.sunDir));
        glProgramUniform1f(entityProgram_.id(), locEntitySunIntensity_, daylight.sunIntensity);
        glProgramUniform1f(entityProgram_.id(), locEntityFogStart_, daylight.fogStart);
        glProgramUniform1f(entityProgram_.id(), locEntityFogEnd_, daylight.fogEnd);
        glProgramUniform3fv(entityProgram_.id(), locEntityBlockLight_, 1, glm::value_ptr(glm::vec3{0.0f}));
        glProgramUniform1f(entityProgram_.id(), locEntitySkyLight_, 1.0f);
        glProgramUniform1i(entityProgram_.id(), locEntityShadowsEnabled_, 0);
        if (locUsePlayerSkin_ >= 0) {
            glProgramUniform1i(entityProgram_.id(), locUsePlayerSkin_, 0);
        }
        glBindVertexArray(cubeVao_.id());
        auto drawShaftBox = [&](const glm::vec3& base, const glm::vec3& offset, const glm::vec3& scale, const glm::vec3& color) {
            glm::mat4 m = glm::translate(glm::mat4{1.0f}, base + offset);
            m = glm::scale(m, scale);
            glProgramUniformMatrix4fv(entityProgram_.id(), locEntityModel_, 1, GL_FALSE, glm::value_ptr(m));
            glProgramUniform3fv(entityProgram_.id(), locEntityColor_, 1, glm::value_ptr(color));
            glDrawArrays(GL_TRIANGLES, 0, static_cast<GLsizei>(kUnitCubeVerts.size()));
        };
        const glm::vec3 stoneRim{0.44f, 0.46f, 0.50f};
        const glm::vec3 pitDark{0.03f, 0.03f, 0.04f};
        const glm::vec3 timber{0.42f, 0.27f, 0.14f};
        for (std::size_t i = 0; i < daylight.mineShafts->size(); ++i) {
            const glm::vec3& p = (*daylight.mineShafts)[i];
            if (!frustum.intersectsAabb(p - glm::vec3{1.5f}, p + glm::vec3{1.5f, 4.5f, 1.5f})) continue;
            if (daylight.isMineLayer) {
                // Underground Return Shaft Ladder & Glowing Beacon Frame
                drawShaftBox(p, {0.0f, 0.14f, 0.0f}, {1.8f, 0.28f, 1.8f}, stoneRim);
                drawShaftBox(p, {-0.46f, 1.90f, 0.0f}, {0.14f, 3.80f, 0.14f}, timber);
                drawShaftBox(p, { 0.46f, 1.90f, 0.0f}, {0.14f, 3.80f, 0.14f}, timber);
                for (int r = 0; r < 7; ++r) {
                    drawShaftBox(p, {0.0f, 0.45f + static_cast<f32>(r) * 0.48f, 0.0f}, {0.86f, 0.10f, 0.10f}, timber * 1.15f);
                }
                drawShaftBox(p, {0.0f, 3.85f, 0.0f}, {0.55f, 0.45f, 0.55f}, glm::vec3{0.58f, 0.92f, 1.00f});
            } else {
                drawShaftBox(p, {0.0f, 0.04f, 0.0f}, {1.6f, 0.08f, 1.6f}, pitDark);
                drawShaftBox(p, {0.0f, 0.22f, -0.82f}, {1.9f, 0.44f, 0.28f}, stoneRim);
                drawShaftBox(p, {0.0f, 0.22f,  0.82f}, {1.9f, 0.44f, 0.28f}, stoneRim);
                drawShaftBox(p, {-0.82f, 0.22f, 0.0f}, {0.28f, 0.44f, 1.38f}, stoneRim);
                drawShaftBox(p, { 0.82f, 0.22f, 0.0f}, {0.28f, 0.44f, 1.38f}, stoneRim);
                drawShaftBox(p, {-0.82f, 1.05f, -0.82f}, {0.22f, 1.90f, 0.22f}, timber);
                drawShaftBox(p, { 0.82f, 1.05f, -0.82f}, {0.22f, 1.90f, 0.22f}, timber);
                drawShaftBox(p, {0.0f, 1.96f, -0.82f}, {1.96f, 0.24f, 0.26f}, timber);
            }
        }
        glUseProgram(overlayProgram_.id());
        if (daylight.targetedMineShaft.has_value() && *daylight.targetedMineShaft < daylight.mineShafts->size()) {
            const glm::vec3& tp = (*daylight.mineShafts)[*daylight.targetedMineShaft];
            glBindVertexArray(boxVao_.id());
            glm::mat4 m = glm::translate(glm::mat4{1.0f}, tp + glm::vec3{0.0f, daylight.isMineLayer ? 1.85f : 0.95f, 0.0f});
            m = glm::scale(m, glm::vec3{2.1f, daylight.isMineLayer ? 3.8f : 2.2f, 2.1f});
            m = glm::translate(m, glm::vec3{-0.5f, -0.5f, -0.5f});
            const glm::mat4 mvp = viewProj * m;
            const glm::vec4 hi{1.0f, 0.92f, 0.42f, 0.95f};
            glProgramUniformMatrix4fv(overlayProgram_.id(), locOverlayMvp_, 1, GL_FALSE, glm::value_ptr(mvp));
            glProgramUniform4fv(overlayProgram_.id(), locOverlayColor_, 1, glm::value_ptr(hi));
            glDrawArrays(GL_TRIANGLES, 0, static_cast<GLsizei>(kBoxTriVertCount));
        }
    }

    // 3D placed Torches (wooden handle + flickering warm flame)
    if (renderWorldScene && daylight.mineTorches != nullptr && !daylight.mineTorches->empty()) {
        glUseProgram(entityProgram_.id());
        glProgramUniformMatrix4fv(entityProgram_.id(), locEntityViewProj_, 1, GL_FALSE, glm::value_ptr(viewProj));
        glProgramUniform3fv(entityProgram_.id(), locEntityCameraPos_, 1, glm::value_ptr(camTransform.position));
        glProgramUniform3fv(entityProgram_.id(), locEntitySkyColor_, 1, glm::value_ptr(daylight.skyColor));
        glProgramUniform3fv(entityProgram_.id(), locEntitySunDir_, 1, glm::value_ptr(daylight.sunDir));
        glProgramUniform1f(entityProgram_.id(), locEntitySunIntensity_, 1.0f);
        glProgramUniform1f(entityProgram_.id(), locEntityFogStart_, daylight.fogStart);
        glProgramUniform1f(entityProgram_.id(), locEntityFogEnd_, daylight.fogEnd);
        glProgramUniform3fv(entityProgram_.id(), locEntityBlockLight_, 1, glm::value_ptr(glm::vec3{1.0f, 0.72f, 0.35f}));
        glProgramUniform1f(entityProgram_.id(), locEntitySkyLight_, 1.0f);
        glProgramUniform1i(entityProgram_.id(), locEntityShadowsEnabled_, 0);
        if (locUsePlayerSkin_ >= 0) {
            glProgramUniform1i(entityProgram_.id(), locUsePlayerSkin_, 0);
        }
        glBindVertexArray(cubeVao_.id());
        for (const glm::vec3& tp : *daylight.mineTorches) {
            if (!frustum.intersectsAabb(tp - glm::vec3{0.5f}, tp + glm::vec3{0.5f, 1.5f, 0.5f})) continue;
            const f32 flick = 0.88f + 0.16f * std::sin(static_cast<f32>(nowSec) * 11.0f + tp.x * 2.3f + tp.z * 3.7f);
            glm::mat4 mStick = glm::translate(glm::mat4{1.0f}, tp + glm::vec3{0.0f, 0.45f, 0.0f});
            mStick = glm::scale(mStick, glm::vec3{0.10f, 0.90f, 0.10f});
            glProgramUniformMatrix4fv(entityProgram_.id(), locEntityModel_, 1, GL_FALSE, glm::value_ptr(mStick));
            glProgramUniform3fv(entityProgram_.id(), locEntityColor_, 1, glm::value_ptr(glm::vec3{0.46f, 0.28f, 0.14f}));
            glDrawArrays(GL_TRIANGLES, 0, static_cast<GLsizei>(kUnitCubeVerts.size()));

            glm::mat4 mFlame = glm::translate(glm::mat4{1.0f}, tp + glm::vec3{0.0f, 0.96f, 0.0f});
            mFlame = glm::scale(mFlame, glm::vec3{0.18f * flick, 0.26f * flick, 0.18f * flick});
            glProgramUniformMatrix4fv(entityProgram_.id(), locEntityModel_, 1, GL_FALSE, glm::value_ptr(mFlame));
            glProgramUniform3fv(entityProgram_.id(), locEntityColor_, 1, glm::value_ptr(glm::vec3{1.00f, 0.72f, 0.22f}));
            glDrawArrays(GL_TRIANGLES, 0, static_cast<GLsizei>(kUnitCubeVerts.size()));
        }
    }

    // 3D Rain / Storm streak particles wrapped smoothly in a box around the camera
    if (renderWorldScene && daylight.rainIntensity > 0.05f && daylight.showSky) {
        const f32 intensity = std::clamp(daylight.rainIntensity, 0.0f, 1.0f);
        const i32 dropCount = static_cast<i32>(60.0f + intensity * 240.0f);
        const f32 fallSpeed = 14.0f + intensity * 12.0f;
        const f32 windTilt = 0.06f + intensity * 0.16f;
        const f32 streakLen = 0.55f + intensity * 0.85f;
        const f32 streakThick = 0.016f + intensity * 0.010f;
        constexpr f32 kBoxXZ = 36.0f;
        constexpr f32 kBoxY = 22.0f;
        const f32 t = static_cast<f32>(nowSec);

        const glm::vec4 rainColor{0.78f, 0.88f, 0.98f, 0.24f + intensity * 0.28f};
        glDepthMask(GL_FALSE);
        glBindVertexArray(cubeVao_.id());
        glProgramUniform4fv(overlayProgram_.id(), locOverlayColor_, 1, glm::value_ptr(rainColor));

        for (i32 i = 0; i < dropCount; ++i) {
            const u32 h1 = static_cast<u32>(i) * 747796405U + 2891336453U;
            const u32 h2 = h1 * 277803737U + 1013904223U;
            const u32 h3 = h2 * 1664525U + 1013904223U;
            const f32 fx = static_cast<f32>(h1 & 0xFFFFU) / 65535.0f;
            const f32 fz = static_cast<f32>(h2 & 0xFFFFU) / 65535.0f;
            const f32 fy = static_cast<f32>(h3 & 0xFFFFU) / 65535.0f;

            // Anchor wrapping grid in world space so streaks don't swim with camera rotation
            const f32 baseX = std::floor(camTransform.position.x / kBoxXZ) * kBoxXZ + fx * kBoxXZ;
            const f32 baseZ = std::floor(camTransform.position.z / kBoxXZ) * kBoxXZ + fz * kBoxXZ;
            f32 wx = baseX - camTransform.position.x;
            f32 wz = baseZ - camTransform.position.z;
            wx = wx - kBoxXZ * std::floor((wx + kBoxXZ * 0.5f) / kBoxXZ);
            wz = wz - kBoxXZ * std::floor((wz + kBoxXZ * 0.5f) / kBoxXZ);

            const f32 fall = std::fmod(fy * kBoxY + t * fallSpeed * (0.85f + 0.30f * fx), kBoxY);
            const glm::vec3 pos{
                camTransform.position.x + wx + std::sin(t * 0.7f + fz * 6.0f) * 0.25f,
                camTransform.position.y + (kBoxY * 0.5f) - fall,
                camTransform.position.z + wz,
            };
            glm::mat4 m = glm::translate(glm::mat4{1.0f}, pos);
            m = glm::rotate(m, windTilt, glm::vec3{0.0f, 0.0f, 1.0f});
            m = glm::scale(m, glm::vec3{streakThick, streakLen, streakThick});
            const glm::mat4 mvp = viewProj * m;
            glProgramUniformMatrix4fv(overlayProgram_.id(), locOverlayMvp_, 1, GL_FALSE, glm::value_ptr(mvp));
            glDrawArrays(GL_TRIANGLES, 0, static_cast<GLsizei>(kUnitCubeVerts.size()));
        }
        glDepthMask(GL_TRUE);
    }
    for (const auto [entity, tag] : springOutlineView.each()) {
        (void)entity;
        for (const auto& head : tag.springHeads) {
            if (!head.active || !frustum.intersectsAabb(
                    head.position - glm::vec3{0.5f}, head.position + glm::vec3{0.6f})) continue;
            const auto model = glm::scale(
                glm::translate(glm::mat4{1.0f}, head.position + glm::vec3{-0.4f, -0.3f, -0.4f}),
                glm::vec3{0.8f});
            const auto mvp = viewProj * model;
            glProgramUniformMatrix4fv(overlayProgram_.id(), locOverlayMvp_, 1, GL_FALSE, glm::value_ptr(mvp));
            glProgramUniform4fv(overlayProgram_.id(), locOverlayColor_, 1, glm::value_ptr(springOutlineColor));
            glBindVertexArray(boxVao_.id());
            glDrawArrays(GL_TRIANGLES, 0, static_cast<GLsizei>(kBoxTriVertCount));
        }
    }

    if (brushRing.has_value() && brushRingVertCount_ > 0U) {
        const f32 nLen = glm::length(brushRing->normal);
        const glm::vec3 up = (nLen > 1e-4f) ? (brushRing->normal / nLen) : glm::vec3{0.0f, 1.0f, 0.0f};
        const glm::vec3 ref = (std::abs(up.y) < 0.95f) ? glm::vec3{0.0f, 1.0f, 0.0f} : glm::vec3{1.0f, 0.0f, 0.0f};
        const glm::vec3 right = glm::normalize(glm::cross(ref, up));
        const glm::vec3 fwd = glm::normalize(glm::cross(up, right));
        glm::mat4 rot{1.0f};
        rot[0] = glm::vec4(right, 0.0f);
        rot[1] = glm::vec4(up, 0.0f);
        rot[2] = glm::vec4(fwd, 0.0f);
        glm::mat4 model = glm::translate(glm::mat4{1.0f}, brushRing->center) * rot;
        model = glm::scale(model, glm::vec3{brushRing->radius, 1.0f, brushRing->radius});
        const glm::mat4 mvp = viewProj * model;
        const glm::vec4 ringColor{brushRing->color, 0.72f};
        glProgramUniformMatrix4fv(
            overlayProgram_.id(), locOverlayMvp_, 1, GL_FALSE, glm::value_ptr(mvp));
        glProgramUniform4fv(overlayProgram_.id(), locOverlayColor_, 1, glm::value_ptr(ringColor));
        glBindVertexArray(brushRingVao_.id());
        glDrawArrays(GL_TRIANGLES, 0, static_cast<GLsizei>(brushRingVertCount_));
    }

    // Render placed Blueprint ghosts (The Forest style — fill alpha increases as logs are placed!)
    for (const auto [be, bp] : registry.view<const BuildBlueprintEntity>().each()) {
        (void)be;
        const auto typeIdx = static_cast<std::size_t>(bp.key.type);
        if (typeIdx >= buildMeshes_.size() || buildMeshes_[typeIdx].vertexCount == 0U) {
            continue;
        }
        glm::mat4 model = glm::translate(glm::mat4{1.0f}, bp.worldCenter);
        model = glm::rotate(model, bp.yawRad, glm::vec3{0.0f, 1.0f, 0.0f});
        const glm::mat4 mvp = viewProj * model;
        const f32 pct = (bp.requiredCount > 0) ? (static_cast<f32>(bp.filledCount) / static_cast<f32>(bp.requiredCount)) : 0.0f;
        glm::vec3 baseTint = bp.highlighted
            ? glm::vec3{0.92f, 0.98f, 1.00f}
            : glm::vec3{0.32f, 0.78f, 1.00f};
        if (bp.material == BuildMaterial::Wood && bp.hasWoodSpecies) {
            const glm::vec3 bark = treePaletteFor(bp.woodSpecies, bp.woodTreeSeed).barkColor;
            baseTint = glm::mix(baseTint, bark, 0.45f + pct * 0.45f);
        }
        const glm::vec4 col{baseTint, (bp.highlighted ? 0.42f : 0.24f) + pct * 0.28f};
        glDepthMask(GL_FALSE);
        glProgramUniformMatrix4fv(overlayProgram_.id(), locOverlayMvp_, 1, GL_FALSE, glm::value_ptr(mvp));
        glProgramUniform4fv(overlayProgram_.id(), locOverlayColor_, 1, glm::value_ptr(col));
        glBindVertexArray(buildMeshes_[typeIdx].vao.id());
        glDrawArrays(GL_TRIANGLES, 0, static_cast<GLsizei>(buildMeshes_[typeIdx].vertexCount));
        glDepthMask(GL_TRUE);

        if (bp.highlighted) {
            char bpTitle[64]{};
            char bpSub[48]{};
            if (bp.material == BuildMaterial::Wood && bp.hasWoodSpecies) {
                std::snprintf(bpTitle, sizeof(bpTitle), "%s %s %d/%d",
                              treeSpeciesName(bp.woodSpecies), buildPieceName(bp.key.type, bp.material),
                              bp.filledCount, bp.requiredCount);
            } else {
                std::snprintf(bpTitle, sizeof(bpTitle), "%s %d/%d",
                              buildPieceName(bp.key.type, bp.material), bp.filledCount, bp.requiredCount);
            }
            std::snprintf(bpSub, sizeof(bpSub), "[E] Add %s  |  [X] Cancel",
                          (bp.material == BuildMaterial::Wood) ? "Log" : buildMaterialName(bp.material));
            projectLabel(bp.worldCenter + glm::vec3{0.0f, 1.8f, 0.0f}, 24.0f, bpTitle, bpSub, true);
        }
    }

    if (buildGhost.has_value()) {
        const auto typeIdx = static_cast<std::size_t>(buildGhost->piece.key.type);
        if (typeIdx < buildMeshes_.size() && buildMeshes_[typeIdx].vertexCount > 0U) {
            glm::mat4 model = glm::translate(glm::mat4{1.0f}, buildGhost->piece.worldCenter);
            model = glm::rotate(model, buildGhost->piece.yawRad, glm::vec3{0.0f, 1.0f, 0.0f});
            const glm::mat4 mvp = viewProj * model;
            // Valheim stability color tint on ghost preview:
            //   Grounded/strong (blue/green) -> Mid (yellow) -> Weak (orange) -> Invalid (red)
            glm::vec4 ghostColor{0.96f, 0.24f, 0.22f, 0.50f};
            if (buildGhost->valid) {
                const f32 st = buildGhost->piece.stability;
                if (st >= 0.85f) {
                    ghostColor = glm::vec4{0.22f, 0.78f, 1.00f, 0.45f};
                } else if (st >= 0.55f) {
                    ghostColor = glm::vec4{0.32f, 0.88f, 0.46f, 0.45f};
                } else if (st >= 0.30f) {
                    ghostColor = glm::vec4{0.98f, 0.84f, 0.24f, 0.46f};
                } else {
                    ghostColor = glm::vec4{0.98f, 0.48f, 0.18f, 0.48f};
                }
            }
            glDepthMask(GL_FALSE);
            glProgramUniformMatrix4fv(
                overlayProgram_.id(), locOverlayMvp_, 1, GL_FALSE, glm::value_ptr(mvp));
            glProgramUniform4fv(overlayProgram_.id(), locOverlayColor_, 1, glm::value_ptr(ghostColor));
            glBindVertexArray(buildMeshes_[typeIdx].vao.id());
            glDrawArrays(GL_TRIANGLES, 0, static_cast<GLsizei>(buildMeshes_[typeIdx].vertexCount));
            glDepthMask(GL_TRUE);
        }

        // Sons of the Forest style 3D white dashed directional arrow when snapping a horizontal Beam off a Pillar corner!
        if (buildGhost->hasArrowGuide) {
            const glm::vec3 start = buildGhost->arrowStart + glm::vec3{0.0f, 0.06f, 0.0f};
            const glm::vec3 end = buildGhost->arrowEnd + glm::vec3{0.0f, 0.06f, 0.0f};
            const glm::vec3 delta = end - start;
            const f32 len = glm::length(delta);
            if (len > 0.25f) {
                const glm::vec3 dir = delta / len;
                const glm::vec3 up{0.0f, 1.0f, 0.0f};
                glm::vec3 side = glm::cross(dir, up);
                if (glm::length(side) < 1e-4f) {
                    side = glm::vec3{1.0f, 0.0f, 0.0f};
                } else {
                    side = glm::normalize(side);
                }
                const glm::vec4 arrowCol{1.0f, 1.0f, 1.0f, 0.94f};
                glDisable(GL_DEPTH_TEST);
                glDepthMask(GL_FALSE);
                glBindVertexArray(cubeVao_.id());
                glProgramUniform4fv(overlayProgram_.id(), locOverlayColor_, 1, glm::value_ptr(arrowCol));

                auto drawSegment = [&](const glm::vec3& a, const glm::vec3& b, f32 thickness) {
                    const glm::vec3 mid = 0.5f * (a + b);
                    const glm::vec3 d = b - a;
                    const f32 segLen = glm::length(d);
                    if (segLen < 1e-3f) return;
                    const f32 yaw = std::atan2(d.x, d.z);
                    glm::mat4 m = glm::translate(glm::mat4{1.0f}, mid);
                    m = glm::rotate(m, yaw, glm::vec3{0.0f, 1.0f, 0.0f});
                    m = glm::scale(m, glm::vec3{thickness, thickness, segLen});
                    const glm::mat4 mvp = viewProj * m;
                    glProgramUniformMatrix4fv(overlayProgram_.id(), locOverlayMvp_, 1, GL_FALSE, glm::value_ptr(mvp));
                    glDrawArrays(GL_TRIANGLES, 0, static_cast<GLsizei>(kUnitCubeVerts.size()));
                };

                // Dashed shaft
                constexpr i32 kDashes = 6;
                for (i32 i = 0; i < kDashes; ++i) {
                    const f32 t0 = (static_cast<f32>(i) + 0.08f) / static_cast<f32>(kDashes);
                    const f32 t1 = (static_cast<f32>(i) + 0.62f) / static_cast<f32>(kDashes);
                    drawSegment(start + delta * t0, start + delta * t1, 0.055f);
                }
                // Crisp chevron arrowhead '>' near the end pointing along dir
                const glm::vec3 tip = end - dir * 0.25f;
                const glm::vec3 wingL = tip - dir * 0.48f - side * 0.34f;
                const glm::vec3 wingR = tip - dir * 0.48f + side * 0.34f;
                drawSegment(tip, wingL, 0.065f);
                drawSegment(tip, wingR, 0.065f);

                glDepthMask(GL_TRUE);
                glEnable(GL_DEPTH_TEST);
            }
        }
    }

    if (waterwheelGhost.has_value()) {
        const WaterwheelState& wh = *waterwheelGhost;
        const glm::vec3 hubPos = wh.worldPos + glm::vec3{0.0f, wh.radius * 0.92f, 0.0f};
        const glm::mat4 baseFrame = glm::rotate(
            glm::translate(glm::mat4{1.0f}, hubPos),
            wh.yawRad,
            glm::vec3{0.0f, 1.0f, 0.0f});
        const glm::vec4 ghostCol{0.28f, 0.85f, 1.00f, 0.48f};
        const glm::vec4 dirCol{1.0f, 1.0f, 1.0f, 0.85f};
        glDepthMask(GL_FALSE);
        glBindVertexArray(cubeVao_.id());
        // Wheel bounding ghost
        const glm::mat4 mWheel = baseFrame * glm::scale(
            glm::translate(glm::mat4{1.0f}, glm::vec3{0.0f, -wh.radius * 0.9f, 0.0f}),
            glm::vec3{wh.width, wh.radius * 1.85f, wh.radius * 1.85f});
        const glm::mat4 mvpWheel = viewProj * mWheel;
        glProgramUniformMatrix4fv(overlayProgram_.id(), locOverlayMvp_, 1, GL_FALSE, glm::value_ptr(mvpWheel));
        glProgramUniform4fv(overlayProgram_.id(), locOverlayColor_, 1, glm::value_ptr(ghostCol));
        glDrawArrays(GL_TRIANGLES, 0, static_cast<GLsizei>(kUnitCubeVerts.size()));
        // Flow intake direction arrow (+Z in local frame)
        const glm::mat4 mArrow = baseFrame * glm::scale(
            glm::translate(glm::mat4{1.0f}, glm::vec3{0.0f, -wh.radius * 0.9f, wh.radius + 0.7f}),
            glm::vec3{0.26f, 0.14f, 1.25f});
        const glm::mat4 mvpArrow = viewProj * mArrow;
        glProgramUniformMatrix4fv(overlayProgram_.id(), locOverlayMvp_, 1, GL_FALSE, glm::value_ptr(mvpArrow));
        glProgramUniform4fv(overlayProgram_.id(), locOverlayColor_, 1, glm::value_ptr(dirCol));
        glDrawArrays(GL_TRIANGLES, 0, static_cast<GLsizei>(kUnitCubeVerts.size()));
        glDepthMask(GL_TRUE);
    }

    if (selectedBlock.has_value()) {
        const glm::mat4 model = glm::translate(
            glm::mat4{1.0f},
            glm::vec3{
                static_cast<f32>(selectedBlock->x),
                static_cast<f32>(selectedBlock->y),
                static_cast<f32>(selectedBlock->z),
            });
        const glm::mat4 mvp = viewProj * model;
        const glm::vec4 boxColor{0.08f, 0.08f, 0.08f, 0.85f};

        glProgramUniformMatrix4fv(
            overlayProgram_.id(), locOverlayMvp_, 1, GL_FALSE, glm::value_ptr(mvp));
        glProgramUniform4fv(overlayProgram_.id(), locOverlayColor_, 1, glm::value_ptr(boxColor));

        glBindVertexArray(boxVao_.id());
        glDrawArrays(GL_TRIANGLES, 0, static_cast<GLsizei>(kBoxTriVertCount));
    }

    if (prefabBounds.has_value()) {
        const glm::vec3 ext = glm::max(prefabBounds->worldMax - prefabBounds->worldMin, glm::vec3{0.1f});
        glm::mat4 model = glm::translate(glm::mat4{1.0f}, prefabBounds->worldMin);
        model = glm::scale(model, ext);
        const glm::mat4 mvp = viewProj * model;
        const glm::vec4 boxColor{0.22f, 1.0f, 0.62f, 0.95f};
        glProgramUniformMatrix4fv(
            overlayProgram_.id(), locOverlayMvp_, 1, GL_FALSE, glm::value_ptr(mvp));
        glProgramUniform4fv(overlayProgram_.id(), locOverlayColor_, 1, glm::value_ptr(boxColor));
        glBindVertexArray(boxVao_.id());
        glDrawArrays(GL_TRIANGLES, 0, static_cast<GLsizei>(kBoxTriVertCount));
    }

    // 3D terrain-following mob path ribbons + destination markers
    if (drawMobPaths) {
        std::vector<glm::vec3> pathVerts;
        pathVerts.reserve(256);
        glProgramUniformMatrix4fv(
            overlayProgram_.id(), locOverlayMvp_, 1, GL_FALSE, glm::value_ptr(viewProj));
        glBindVertexArray(pathVao_.id());

        const auto pathView = registry.view<const WanderAi, const MobVisual>();
        for (const auto [entity, ai, vis] : pathView.each()) {
            if (ai.plannedPath.size() < 2U) {
                continue;
            }
            pathVerts.clear();
            for (std::size_t i = 0; i + 1 < ai.plannedPath.size(); ++i) {
                appendRibbonSegment(pathVerts, ai.plannedPath[i], ai.plannedPath[i + 1], 0.055f);
            }
            appendTargetMarker(pathVerts, ai.plannedPath.back(), 0.16f);

                if (!pathVerts.empty()) {
                    glNamedBufferSubData(
                        pathVbo_.id(),
                        0,
                        static_cast<GLsizeiptr>(pathVerts.size() * sizeof(glm::vec3)),
                        pathVerts.data());
                    const glm::vec3 bright = glm::min(vis.color * 1.25f + glm::vec3{0.1f}, glm::vec3{1.0f});
                    const glm::vec4 pathColor{bright, 0.88f};
                    glProgramUniform4fv(
                        overlayProgram_.id(), locOverlayColor_, 1, glm::value_ptr(pathColor));
                    glDrawArrays(GL_TRIANGLES, 0, static_cast<GLsizei>(pathVerts.size()));
                }
            }

            if (colony != nullptr && colony->initialized()) {
                for (const NpcRecord& npc : colony->npcs()) {
                    if (npc.plannedPath.size() < 2U) {
                        continue;
                    }
                    pathVerts.clear();
                    for (std::size_t i = 0; i + 1 < npc.plannedPath.size(); ++i) {
                        appendRibbonSegment(pathVerts, npc.plannedPath[i], npc.plannedPath[i + 1], 0.055f);
                    }
                    appendTargetMarker(pathVerts, npc.plannedPath.back(), 0.16f);
                    if (!pathVerts.empty()) {
                        glNamedBufferSubData(
                            pathVbo_.id(),
                            0,
                            static_cast<GLsizeiptr>(pathVerts.size() * sizeof(glm::vec3)),
                            pathVerts.data());
                        const glm::vec3 bright = glm::min(npcRoleColor(npc.role) * 1.2f + glm::vec3{0.12f}, glm::vec3{1.0f});
                        const glm::vec4 pathColor{bright, 0.88f};
                        glProgramUniform4fv(
                            overlayProgram_.id(), locOverlayColor_, 1, glm::value_ptr(pathColor));
                        glDrawArrays(GL_TRIANGLES, 0, static_cast<GLsizei>(pathVerts.size()));
                    }
                }
            }
        }

    if (drawCrosshair && !drawMap) {
        glDisable(GL_DEPTH_TEST);
        // Pixel units -> NDC
        const f32 sx = 2.0f / static_cast<f32>(safeWidth);
        const f32 sy = 2.0f / static_cast<f32>(safeHeight);
        const glm::mat4 mvp = glm::scale(glm::mat4{1.0f}, glm::vec3{sx, sy, 1.0f});
        const glm::vec4 crossColor{1.0f, 1.0f, 1.0f, 0.90f};

        glProgramUniformMatrix4fv(
            overlayProgram_.id(), locOverlayMvp_, 1, GL_FALSE, glm::value_ptr(mvp));
        glProgramUniform4fv(overlayProgram_.id(), locOverlayColor_, 1, glm::value_ptr(crossColor));

        glBindVertexArray(crosshairVao_.id());
        glDrawArrays(GL_TRIANGLES, 0, static_cast<GLsizei>(kCrosshairTris.size()));
        glEnable(GL_DEPTH_TEST);
    }

    if (drawMap && mapTexture_) {
        glDisable(GL_DEPTH_TEST);

        const f32 minDim = static_cast<f32>(std::min(safeWidth, safeHeight));
        const f32 mapPx = minDim * 0.78f;
        const f32 borderPx = mapPx + 10.0f;

        const f32 mapSx = mapPx / static_cast<f32>(safeWidth);
        const f32 mapSy = mapPx / static_cast<f32>(safeHeight);
        const f32 borderSx = borderPx / static_cast<f32>(safeWidth);
        const f32 borderSy = borderPx / static_cast<f32>(safeHeight);

        // Dark frame behind the map
        const glm::mat4 borderMvp = glm::scale(glm::mat4{1.0f}, glm::vec3{borderSx, borderSy, 1.0f});
        const glm::vec4 borderColor{0.05f, 0.06f, 0.09f, 0.92f};
        glUseProgram(overlayProgram_.id());
        glProgramUniformMatrix4fv(
            overlayProgram_.id(), locOverlayMvp_, 1, GL_FALSE, glm::value_ptr(borderMvp));
        glProgramUniform4fv(overlayProgram_.id(), locOverlayColor_, 1, glm::value_ptr(borderColor));
        glBindVertexArray(mapQuadVao_.id());
        glDrawArrays(GL_TRIANGLES, 0, static_cast<GLsizei>(kMapQuadVerts.size()));

        // Top-down terrain map texture
        const glm::mat4 mapMvp = glm::scale(glm::mat4{1.0f}, glm::vec3{mapSx, mapSy, 1.0f});
        glUseProgram(mapProgram_.id());
        glProgramUniformMatrix4fv(
            mapProgram_.id(), locMapMvp_, 1, GL_FALSE, glm::value_ptr(mapMvp));
        glBindTextureUnit(0, mapTexture_.id());
        glBindVertexArray(mapQuadVao_.id());
        glDrawArrays(GL_TRIANGLES, 0, static_cast<GLsizei>(kMapQuadVerts.size()));

        // Directional player arrow at center (points along player's XZ facing on the map)
        const f32 yawRad = glm::radians(camTransform.yawDeg);
        const f32 arrowAngle = -yawRad - glm::half_pi<f32>();
        const f32 pxToNdcX = 2.0f / static_cast<f32>(safeWidth);
        const f32 pxToNdcY = 2.0f / static_cast<f32>(safeHeight);
        const glm::mat4 arrowMvp =
            glm::scale(glm::mat4{1.0f}, glm::vec3{pxToNdcX, pxToNdcY, 1.0f}) *
            glm::rotate(glm::mat4{1.0f}, arrowAngle, glm::vec3{0.0f, 0.0f, 1.0f});
        const glm::vec4 arrowColor{1.0f, 0.22f, 0.18f, 1.0f};

        glUseProgram(overlayProgram_.id());
        glProgramUniformMatrix4fv(
            overlayProgram_.id(), locOverlayMvp_, 1, GL_FALSE, glm::value_ptr(arrowMvp));
        glProgramUniform4fv(overlayProgram_.id(), locOverlayColor_, 1, glm::value_ptr(arrowColor));
        glBindVertexArray(arrowVao_.id());
        glDrawArrays(GL_TRIANGLES, 0, static_cast<GLsizei>(kArrowTris.size()));

        glEnable(GL_DEPTH_TEST);
    }
    } else {
        glBindFramebuffer(GL_FRAMEBUFFER, 0);
        glViewport(0, 0, safeWidth, safeHeight);
        glPolygonMode(GL_FRONT_AND_BACK, GL_FILL);
        glClearColor(0.03f, 0.03f, 0.04f, 1.0f);
        glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
    }

    // -------------------------------------------------------------------------
    // Batched 2D HUD Pass: 10-Slot Hotbar + Chat Console (1 draw call)
    // -------------------------------------------------------------------------
    std::vector<TextVertex> uiVerts;
    uiVerts.reserve(1536);

    const f32 vw = static_cast<f32>(safeWidth);
    const f32 vh = static_cast<f32>(safeHeight);

    const bool menuOpen = (mainMenuUi != nullptr && mainMenuUi->isOpen());
    const bool loadingOpen = (loadingOverlay != nullptr && loadingOverlay->active);

    // 1. Bottom-Center 10-Slot Hotbar (hidden while full map, main menu, or loading is open)
    if (renderWorldScene && !drawMap && !menuOpen && !loadingOpen) {
        if (const auto* ctrl = registry.try_get<PlayerController>(cameraEntity)) {
            const auto& v = ctrl->vitals;
            constexpr f32 kBarW = 228.0f;
            constexpr f32 kBarH = 22.0f;
            constexpr f32 kBarGap = 6.0f;
            constexpr f32 kPad = 10.0f;
            constexpr f32 kPanelW = kBarW + kPad * 2.0f;
            constexpr f32 kPanelH = kBarH * 3.0f + kBarGap * 2.0f + kPad * 2.0f;
            const f32 px = 16.0f;
            const f32 py = vh - kPanelH - 16.0f;
            const glm::vec4 borderCol = (v.hurtFlash > 0.01f)
                ? glm::mix(glm::vec4{1.0f, 1.0f, 1.0f, 0.24f}, glm::vec4{0.96f, 0.22f, 0.20f, 0.90f}, std::clamp(v.hurtFlash * 2.2f, 0.0f, 1.0f))
                : glm::vec4{1.0f, 1.0f, 1.0f, 0.24f};
            appendTextQuad(uiVerts, px - 1.0f, py - 1.0f, kPanelW + 2.0f, kPanelH + 2.0f, kFontSolidGlyph, borderCol);
            appendTextQuad(uiVerts, px, py, kPanelW, kPanelH, kFontSolidGlyph, glm::vec4{0.02f, 0.02f, 0.03f, 0.78f});

            auto drawVitalBar = [&](i32 row, const char* label, f32 val, f32 maxVal, const glm::vec4& fillCol) {
                const f32 ratio = (maxVal > 0.01f) ? std::clamp(val / maxVal, 0.0f, 1.0f) : 0.0f;
                const f32 bx = px + kPad;
                const f32 by = py + kPad + static_cast<f32>(row) * (kBarH + kBarGap);
                appendTextQuad(uiVerts, bx, by, kBarW, kBarH, kFontSolidGlyph, glm::vec4{0.09f, 0.09f, 0.11f, 0.88f});
                if (ratio > 0.001f) {
                    appendTextQuad(uiVerts, bx + 1.0f, by + 1.0f, (kBarW - 2.0f) * ratio, kBarH - 2.0f, kFontSolidGlyph, fillCol);
                }
                char vBuf[32]{};
                std::snprintf(vBuf, sizeof(vBuf), "%s %d", label, static_cast<int>(std::lround(val)));
                appendTextString(uiFont_, uiVerts, bx + 8.0f, by + 4.5f, 1.45f, vBuf, glm::vec4{1.0f, 1.0f, 1.0f, 0.96f});
            };
            drawVitalBar(0, "HP",   v.health,  v.maxHealth,  glm::vec4{0.84f, 0.24f, 0.24f, 0.94f});
            drawVitalBar(1, "FOOD", v.hunger,  v.maxHunger,  glm::vec4{0.86f, 0.58f, 0.20f, 0.94f});
            drawVitalBar(2, "STAM", v.stamina, v.maxStamina, v.exhausted
                ? glm::vec4{0.72f, 0.36f, 0.28f, 0.94f}
                : glm::vec4{0.26f, 0.78f, 0.54f, 0.94f});
        }
    }

    if (renderWorldScene && drawMap && daylight.isMineLayer && !menuOpen && !loadingOpen) {
        constexpr glm::vec4 kCaveMapBg{0.02f, 0.02f, 0.03f, 0.78f};
        constexpr glm::vec4 kCaveMapBorder{1.0f, 1.0f, 1.0f, 0.24f};
        constexpr glm::vec4 kCaveMapText{1.0f, 1.0f, 1.0f, 0.96f};
        constexpr glm::vec4 kCaveMapTextDim{0.76f, 0.76f, 0.78f, 0.88f};

        const f32 minDim = std::min(vw, vh);
        const f32 mapPx = minDim * 0.78f;
        const f32 mapTop = std::floor((vh - mapPx) * 0.5f);
        const f32 mapBot = std::floor((vh + mapPx) * 0.5f);

        char hdrBuf[96]{};
        std::snprintf(hdrBuf, sizeof(hdrBuf), "CAVE MAP  -  LAYER %d: %s",
                      std::max(daylight.mineFloor, 1),
                      daylight.mineBiomeLabel ? daylight.mineBiomeLabel : "Underground");
        const f32 hw = uiFont_.textWidth(hdrBuf, 1.1f) + 28.0f;
        const f32 hh = 30.0f;
        const f32 hx = std::floor((vw - hw) * 0.5f);
        const f32 hy = std::max(8.0f, mapTop - hh - 10.0f);
        appendTextQuad(uiVerts, hx - 1.0f, hy - 1.0f, hw + 2.0f, hh + 2.0f, kFontSolidGlyph, kCaveMapBorder);
        appendTextQuad(uiVerts, hx, hy, hw, hh, kFontSolidGlyph, kCaveMapBg);
        appendTextString(uiFont_, uiVerts, hx + 14.0f, hy + 7.0f, 1.1f, hdrBuf, kCaveMapText);

        const char* leg = "Exit (Cyan)   |   Torch (Orange)   |   Ore (Amber/Blue)   |   [Scroll] Zoom   |   [M] Close";
        const f32 lw = uiFont_.textWidth(leg, 0.9f) + 24.0f;
        const f32 lh = 26.0f;
        const f32 lx = std::floor((vw - lw) * 0.5f);
        const f32 ly = std::min(vh - lh - 8.0f, mapBot + 10.0f);
        appendTextQuad(uiVerts, lx - 1.0f, ly - 1.0f, lw + 2.0f, lh + 2.0f, kFontSolidGlyph, kCaveMapBorder);
        appendTextQuad(uiVerts, lx, ly, lw, lh, kFontSolidGlyph, kCaveMapBg);
        appendTextString(uiFont_, uiVerts, lx + 12.0f, ly + 6.0f, 0.9f, leg, kCaveMapTextDim);
    }

    if (renderWorldScene && !drawMap && !menuOpen && !loadingOpen) {
        if (const auto* ctrl = registry.try_get<PlayerController>(cameraEntity)) {
            constexpr u32 kSlotCount = static_cast<u32>(kHotbarBlocks.size());
            constexpr f32 kSlotSize = 44.0f;
            constexpr f32 kSlotGap = 4.0f;
            constexpr f32 kPad = 6.0f;
            constexpr f32 kTotalW =
                static_cast<f32>(kSlotCount) * kSlotSize +
                static_cast<f32>(kSlotCount - 1U) * kSlotGap +
                kPad * 2.0f;
            constexpr f32 kTotalH = kSlotSize + kPad * 2.0f;

            const f32 barX = std::floor((vw - kTotalW) * 0.5f);
            const f32 barY = vh - kTotalH - 14.0f;
            const u32 selectedIdx = ctrl->hotbarIndex % kSlotCount;

            // Outer frame
            appendTextQuad(
                uiVerts,
                barX,
                barY,
                kTotalW,
                kTotalH,
                kFontSolidGlyph,
                glm::vec4{0.04f, 0.05f, 0.08f, 0.82f});

            for (u32 i = 0; i < kSlotCount; ++i) {
                const f32 sx = barX + kPad + static_cast<f32>(i) * (kSlotSize + kSlotGap);
                const f32 sy = barY + kPad;
                const bool isSelected = (i == selectedIdx);

                if (isSelected) {
                    appendTextQuad(
                        uiVerts,
                        sx - 2.0f,
                        sy - 2.0f,
                        kSlotSize + 4.0f,
                        kSlotSize + 4.0f,
                        kFontSolidGlyph,
                        glm::vec4{1.0f, 0.92f, 0.45f, 1.0f});
                }

                // Slot cell background
                appendTextQuad(
                    uiVerts,
                    sx,
                    sy,
                    kSlotSize,
                    kSlotSize,
                    kFontSolidGlyph,
                    isSelected
                        ? glm::vec4{0.18f, 0.21f, 0.28f, 0.95f}
                        : glm::vec4{0.09f, 0.11f, 0.16f, 0.90f});

                // Tool hotbar (1:Axe, 2:Pickaxe, 3:Shovel, 4:Chisel, 5:Box, 6:Waterwheel, 7:Mine Shaft) in Heightmap Overworld
                // 3D models are rendered cleanly in the post-UI 3D Hotbar Model Pass below.
                const bool showHmHotbar = (hotbarHud != nullptr && hotbarHud->isHeightmap);
                if (showHmHotbar && i < 8U) {
                    const ToolType tool = toolForHotbarSlot(i);
                    if (playerController->carriedLogCount > 0) {
            // Hide held tools while carrying logs!
        } else if (tool == ToolType::Chisel) {
                        char szBuf[8]{};
                        std::snprintf(szBuf, sizeof(szBuf), "%dx", hotbarHud->chiselSizeIndex + 1);
                        appendTextString(uiFont_,
                            uiVerts, sx + kSlotSize - 21.0f, sy + kSlotSize - 13.0f, 0.72f,
                            szBuf, glm::vec4{1.0f, 1.0f, 1.0f, 0.96f});
                    } else if (tool == ToolType::Shovel) {
                        appendTextString(uiFont_,
                            uiVerts, sx + kSlotSize - 26.0f, sy + kSlotSize - 13.0f, 0.68f,
                            hotbarHud->shovelFlattenMode ? "FLT" : "DIG",
                            glm::vec4{1.0f, 1.0f, 1.0f, 0.92f});
                    } else if (tool == ToolType::MineShaft) {
                        char shBuf[8]{};
                        std::snprintf(shBuf, sizeof(shBuf), "%d", hotbarHud->mineShaftCount);
                        appendTextString(uiFont_,
                            uiVerts, sx + kSlotSize - 15.0f, sy + kSlotSize - 13.0f, 0.72f,
                            shBuf, hotbarHud->mineShaftCount > 0
                                ? glm::vec4{1.0f, 1.0f, 1.0f, 0.96f}
                                : glm::vec4{0.92f, 0.52f, 0.45f, 0.92f});
                    } else if (tool == ToolType::Torch) {
                        char trBuf[8]{};
                        std::snprintf(trBuf, sizeof(trBuf), "%d", hotbarHud->torchCount);
                        appendTextString(uiFont_,
                            uiVerts, sx + kSlotSize - 17.0f, sy + kSlotSize - 13.0f, 0.72f,
                            trBuf, hotbarHud->torchCount > 0
                                ? glm::vec4{1.0f, 0.88f, 0.52f, 0.98f}
                                : glm::vec4{0.92f, 0.52f, 0.45f, 0.92f});
                    }
                }

                // Key label ("1".."9", "0") at top-left of slot
                const char keyChar = (i < 9U) ? static_cast<char>('1' + i) : '0';
                const std::string_view keyLabel(&keyChar, 1);
                appendTextString(uiFont_,
                    uiVerts,
                    sx + 3.0f,
                    sy + 2.0f,
                    0.72f,
                    keyLabel,
                    isSelected
                        ? glm::vec4{1.0f, 1.0f, 1.0f, 1.0f}
                        : glm::vec4{0.75f, 0.75f, 0.78f, 0.88f});
            }

            // Materials summary & Build Mode / Tool hint above the hotbar
            if (hotbarHud != nullptr && hotbarHud->isHeightmap) {
                char badge[96]{};
                std::snprintf(
                    badge, sizeof(badge),
                    "WOOD:%d  STONE:%d  DIRT:%d  |  [C] Bag  |  [B] Build",
                    hotbarHud->materials.get(ResourceId::Wood),
                    hotbarHud->materials.get(ResourceId::Stone),
                    hotbarHud->materials.get(ResourceId::Dirt));
                appendTextString(uiFont_,
                    uiVerts, barX, barY - 34.0f, 1.25f, badge,
                    glm::vec4{1.0f, 1.0f, 1.0f, 0.96f});

                if (hotbarHud->buildMode) {
                    const ResourceId res = buildMaterialToResource(hotbarHud->buildMaterial);
                    char hint[120]{};
                    std::snprintf(
                        hint, sizeof(hint),
                        "BUILD: %s (Cost:%d / Have:%d) | [R] Rot | [Q] Mat | Hold [B] Wheel",
                        buildPieceName(hotbarHud->buildType, hotbarHud->buildMaterial),
                        buildPieceWoodCost(hotbarHud->buildType),
                        hotbarHud->materials.get(res));
                    appendTextString(uiFont_,
                        uiVerts, barX, barY - 18.0f, 1.25f,
                        hint, glm::vec4{1.0f, 0.96f, 0.72f, 0.96f});
                } else {
                    const ToolType activeTool = toolForHotbarSlot(selectedIdx);
                    char hint[96]{};
                    if (activeTool == ToolType::Axe) {
                        std::snprintf(hint, sizeof(hint), "Axe | LMB: Chop Trees (+Wood)");
                    } else if (activeTool == ToolType::Pickaxe) {
                        std::snprintf(hint, sizeof(hint), "Pickaxe | LMB: Mine Rock/Ore (+Stone)");
                    } else if (activeTool == ToolType::Shovel) {
                        std::snprintf(
                            hint, sizeof(hint),
                            "Shovel (%s) | LMB: %s | RMB: Raise | [T] Mode",
                            hotbarHud->shovelFlattenMode ? "Flatten" : "Dig",
                            hotbarHud->shovelFlattenMode ? "Flatten" : "Lower (+Dirt)");
                    } else if (activeTool == ToolType::Chisel) {
                        std::snprintf(
                            hint, sizeof(hint),
                            "Chisel (%dx) | LMB: Carve | RMB: Add | [T] Size",
                            hotbarHud->chiselSizeIndex + 1);
                    } else if (activeTool == ToolType::CratePlacer) {
                        std::snprintf(hint, sizeof(hint), "Storage Crate (9 Slots) | LMB: Place | [E]: Open");
                    } else if (activeTool == ToolType::Waterwheel) {
                        std::snprintf(hint, sizeof(hint), "Waterwheel (6 Wood) | LMB: Place | [R]: Rot | [E]: Inspect");
                    } else {
                        std::snprintf(hint, sizeof(hint), "Hold [B] for Build Wheel");
                    }
                    appendTextString(uiFont_,
                        uiVerts, barX, barY - 18.0f, 1.25f,
                        hint, glm::vec4{1.0f, 1.0f, 1.0f, 0.92f});
                }
            } else if (ctrl->selectedBlock() != BlockId::Air) {
                const std::string_view label = blockName(ctrl->selectedBlock());
                constexpr f32 kLabelScale = 1.5f;
                const f32 labelW = uiFont_.textWidth(label, kLabelScale);
                appendTextString(uiFont_,
                    uiVerts,
                    std::floor((vw - labelW) * 0.5f),
                    barY - 18.0f,
                    kLabelScale,
                    label,
                    glm::vec4{1.0f, 1.0f, 1.0f, 0.95f});
            }
        }
    }

    // Standard fixed UI theme: translucent black panels + crisp white text
    constexpr glm::vec4 kUiBg{0.02f, 0.02f, 0.03f, 0.78f};
    constexpr glm::vec4 kUiBorder{1.0f, 1.0f, 1.0f, 0.24f};
    constexpr glm::vec4 kUiBtn{0.09f, 0.09f, 0.11f, 0.80f};
    constexpr glm::vec4 kUiBtnHover{0.22f, 0.22f, 0.25f, 0.92f};
    constexpr glm::vec4 kUiText{1.0f, 1.0f, 1.0f, 0.96f};
    constexpr glm::vec4 kUiTextDim{0.76f, 0.76f, 0.78f, 0.88f};

    // 1B. Floating overhead nameplates for NPCs & nearby Storage Crates
    if (renderWorldScene && !drawMap && !menuOpen && !loadingOpen) {
        constexpr f32 kScale1 = 1.25f;
        constexpr f32 kScale2 = 1.05f;
        for (const OverheadLabel& lbl : overheadLabels) {
            const f32 w1 = uiFont_.textWidth(lbl.line1, kScale1);
            const f32 w2 = uiFont_.textWidth(lbl.line2, kScale2);
            const f32 boxW = std::max(w1, w2) + 12.0f;
            const f32 boxH = lbl.line2.empty() ? 18.0f : 31.0f;
            const f32 bx = std::floor(lbl.screenX - boxW * 0.5f);
            const f32 by = std::floor(lbl.screenY - boxH * 0.5f);
            appendTextQuad(uiVerts, bx - 1.0f, by - 1.0f, boxW + 2.0f, boxH + 2.0f,
                           kFontSolidGlyph, lbl.highlighted ? glm::vec4{1.0f, 1.0f, 1.0f, 0.55f} : kUiBorder);
            appendTextQuad(uiVerts, bx, by, boxW, boxH, kFontSolidGlyph, kUiBg);
            appendTextString(uiFont_, uiVerts, std::floor(lbl.screenX - w1 * 0.5f), by + 4.0f,
                             kScale1, lbl.line1, kUiText);
            if (!lbl.line2.empty()) {
                appendTextString(uiFont_, uiVerts, std::floor(lbl.screenX - w2 * 0.5f), by + 17.0f,
                                 kScale2, lbl.line2, kUiTextDim);
            }
        }
    }

    // 1C. Top-right Day/Night clock badge during gameplay
    if (renderWorldScene && clockText != nullptr && !drawMap && !menuOpen && !loadingOpen) {
        constexpr f32 kClkScale = 1.35f;
        const f32 textW = uiFont_.textWidth(clockText, kClkScale);
        const f32 boxW = textW + 20.0f;
        const f32 boxH = 26.0f;
        const f32 bx = vw - boxW - 14.0f;
        const f32 by = 14.0f;
        appendTextQuad(uiVerts, bx - 1.0f, by - 1.0f, boxW + 2.0f, boxH + 2.0f, kFontSolidGlyph, kUiBorder);
        appendTextQuad(uiVerts, bx, by, boxW, boxH, kFontSolidGlyph, kUiBg);
        appendTextString(uiFont_, uiVerts, bx + 10.0f, by + 7.0f, kClkScale, clockText, kUiText);
    }

    // 1D. Soil Moisture Debug Overlay (toggled with [F9])
    if (renderWorldScene && daylight.moistureDebug && !drawMap && !menuOpen && !loadingOpen) {
        char mBuf[96]{};
        if (daylight.probedMoisture >= 0.0f) {
            std::snprintf(mBuf, sizeof(mBuf), "MOISTURE DEBUG [F9]  |  Soil: %.0f%%",
                static_cast<f64>(std::clamp(daylight.probedMoisture, 0.0f, 1.0f) * 100.0f));
        } else {
            std::snprintf(mBuf, sizeof(mBuf), "MOISTURE DEBUG [F9]");
        }
        constexpr f32 kMScale = 1.40f;
        const f32 textW = uiFont_.textWidth(mBuf, kMScale);
        const f32 boxW = std::max(textW + 28.0f, 290.0f);
        const f32 boxH = 52.0f;
        const f32 bx = 14.0f;
        const f32 by = 14.0f;
        appendTextQuad(uiVerts, bx - 1.0f, by - 1.0f, boxW + 2.0f, boxH + 2.0f, kFontSolidGlyph, kUiBorder);
        appendTextQuad(uiVerts, bx, by, boxW, boxH, kFontSolidGlyph, kUiBg);
        appendTextString(uiFont_, uiVerts, bx + 10.0f, by + 6.0f, kMScale, mBuf, kUiText);

        // Dry (amber) -> Moist (emerald) -> Saturated (blue) legend bar
        const f32 barX = bx + 10.0f;
        const f32 barY = by + 28.0f;
        const f32 barW = boxW - 20.0f;
        constexpr i32 kSteps = 16;
        const f32 segW = barW / static_cast<f32>(kSteps);
        for (i32 s = 0; s < kSteps; ++s) {
            const f32 t = static_cast<f32>(s) / static_cast<f32>(kSteps - 1);
            const glm::vec3 c = (t < 0.5f)
                ? glm::mix(glm::vec3{0.72f, 0.48f, 0.22f}, glm::vec3{0.18f, 0.76f, 0.44f}, t * 2.0f)
                : glm::mix(glm::vec3{0.18f, 0.76f, 0.44f}, glm::vec3{0.10f, 0.46f, 1.00f}, (t - 0.5f) * 2.0f);
            appendTextQuad(uiVerts, barX + static_cast<f32>(s) * segW, barY, segW + 0.5f, 8.0f,
                kFontSolidGlyph, glm::vec4{c, 0.95f});
        }
        if (daylight.probedMoisture >= 0.0f) {
            const f32 mx = barX + std::clamp(daylight.probedMoisture, 0.0f, 1.0f) * barW - 1.5f;
            appendTextQuad(uiVerts, mx, barY - 2.0f, 3.0f, 12.0f, kFontSolidGlyph, kUiText);
        }
    }

    // 1E. Targeted DroppedItem pickup prompt ([F] Pick up) near crosshair
    if (renderWorldScene && !drawMap && !menuOpen && !loadingOpen) {
        for (const auto [entity, drop] : registry.view<const DroppedItem>().each()) {
            if (!drop.highlighted) continue;
            const char* itemName = (drop.block == BlockId::Wood) ? "Wood" : "Item";
            char pBuf[64]{};
            std::snprintf(pBuf, sizeof(pBuf), "[F] Pick up %s x%d", itemName, drop.amount);
            constexpr f32 kPScale = 1.40f;
            const f32 tw = uiFont_.textWidth(pBuf, kPScale);
            const f32 boxW = tw + 24.0f;
            const f32 boxH = 32.0f;
            const f32 bx = std::floor((vw - boxW) * 0.5f);
            const f32 by = std::floor(vh * 0.5f + 26.0f);
            appendTextQuad(uiVerts, bx - 1.0f, by - 1.0f, boxW + 2.0f, boxH + 2.0f, kFontSolidGlyph, kUiBorder);
            appendTextQuad(uiVerts, bx, by, boxW, boxH, kFontSolidGlyph, kUiBg);
            appendTextString(uiFont_, uiVerts, bx + 10.0f, by + 6.0f, kPScale, pBuf, kUiText);
            break;
        }
    }

    // 1F. Targeted Mine Shaft prompt ([E] Enter Mine / Return to Overworld) near crosshair
    if (renderWorldScene && daylight.targetedMineShaft.has_value() && !drawMap && !menuOpen && !loadingOpen) {
        const char* pBuf = daylight.isMineLayer
            ? "[E] Return to Overworld"
            : "[E] Enter Mine  |  [Shift+X] Pick up";
        constexpr f32 kPScale = 1.40f;
        const f32 tw = uiFont_.textWidth(pBuf, kPScale);
        const f32 boxW = tw + 24.0f;
        const f32 boxH = 32.0f;
        const f32 bx = std::floor((vw - boxW) * 0.5f);
        const f32 by = std::floor(vh * 0.5f + 56.0f);
        appendTextQuad(uiVerts, bx - 1.0f, by - 1.0f, boxW + 2.0f, boxH + 2.0f, kFontSolidGlyph, kUiBorder);
        appendTextQuad(uiVerts, bx, by, boxW, boxH, kFontSolidGlyph, kUiBg);
        appendTextString(uiFont_, uiVerts, bx + 10.0f, by + 6.0f, kPScale, pBuf, kUiText);
    }

    // 2. Chat & Command Console Overlay (bottom-left, above hotbar clearance)
    if (renderWorldScene && chat != nullptr && !menuOpen && !loadingOpen) {
        constexpr f32 kScale = 2.0f;
        constexpr f32 kLineHeight = 20.0f;
        constexpr f32 kMarginX = 16.0f;
        constexpr f32 kMarginBottom = 92.0f;
        constexpr f32 kPanelWidth = 660.0f;
        constexpr std::size_t kMaxVisibleLines = 10;
        constexpr f64 kFadeDelaySec = 7.0;
        constexpr f64 kFadeDurSec = 2.0;

        const bool open = chat->isOpen();
        const auto& msgs = chat->messages();

        struct VisibleLine {
            const ChatMessage* msg;
            f32 alpha;
        };
        std::vector<VisibleLine> visible;
        visible.reserve(kMaxVisibleLines);

        for (auto it = msgs.rbegin(); it != msgs.rend() && visible.size() < kMaxVisibleLines; ++it) {
            f32 alpha = 1.0f;
            if (!open) {
                const f64 age = nowSec - it->timestampSec;
                if (age > kFadeDelaySec + kFadeDurSec) {
                    continue;
                }
                if (age > kFadeDelaySec) {
                    alpha = static_cast<f32>(1.0 - (age - kFadeDelaySec) / kFadeDurSec);
                }
            }
            visible.push_back(VisibleLine{&(*it), alpha});
        }

        if (open || !visible.empty()) {
            const f32 inputBoxHeight = 28.0f;
            const f32 inputY = vh - kMarginBottom - inputBoxHeight;

            if (!visible.empty()) {
                const f32 histHeight = static_cast<f32>(visible.size()) * kLineHeight + 12.0f;
                const f32 histTop = (open ? (inputY - 6.0f) : (vh - kMarginBottom)) - histHeight;

                const f32 bgAlpha = open ? 0.78f : 0.48f * visible.front().alpha;
                appendTextQuad(
                    uiVerts,
                    kMarginX,
                    histTop,
                    kPanelWidth,
                    histHeight,
                    kFontSolidGlyph,
                    glm::vec4{0.02f, 0.02f, 0.03f, bgAlpha});

                for (std::size_t i = 0; i < visible.size(); ++i) {
                    const auto& vl = visible[visible.size() - 1 - i];
                    const f32 lineY = histTop + 6.0f + static_cast<f32>(i) * kLineHeight;
                    appendTextString(uiFont_,
                        uiVerts,
                        kMarginX + 8.0f,
                        lineY,
                        kScale,
                        vl.msg->text,
                        glm::vec4{1.0f, 1.0f, 1.0f, vl.alpha * 0.95f});
                }
            }

            if (open) {
                appendTextQuad(
                    uiVerts,
                    kMarginX,
                    inputY,
                    kPanelWidth,
                    inputBoxHeight,
                    kFontSolidGlyph,
                    kUiBg);

                const bool blinkOn = (static_cast<i64>(nowSec * 2.0) % 2) == 0;
                std::string prompt = "> " + chat->input();
                if (blinkOn) {
                    prompt.push_back('_');
                }
                appendTextString(uiFont_,
                    uiVerts,
                    kMarginX + 8.0f,
                    inputY + 6.0f,
                    kScale,
                    prompt,
                    kUiText);
            }
        }
    }

    // 3. World Gen Sliders Panel (top-right, toggled via [G])
    if (worldGenUi != nullptr && worldGenUi->isOpen()) {
        const WorldGenPanelLayout layout = worldGenUi->computeLayout(safeWidth, safeHeight);
        const UiRect& pr = layout.panelRect;

        appendTextQuad(
            uiVerts, pr.x - 1.0f, pr.y - 1.0f, pr.w + 2.0f, pr.h + 2.0f,
            kFontSolidGlyph, kUiBorder);
        appendTextQuad(
            uiVerts, pr.x, pr.y, pr.w, pr.h,
            kFontSolidGlyph, kUiBg);

        appendTextString(uiFont_,
            uiVerts, pr.x + 14.0f, pr.y + 16.0f, 1.75f,
            "WORLD GEN [G]", kUiText);

        const bool hoverClose = (worldGenUi->hoveredButton() == 3);
        appendTextQuad(
            uiVerts,
            layout.closeButtonRect.x, layout.closeButtonRect.y,
            layout.closeButtonRect.w, layout.closeButtonRect.h,
            kFontSolidGlyph, hoverClose ? kUiBtnHover : kUiBtn);
        appendTextString(uiFont_,
            uiVerts, layout.closeButtonRect.x + 7.0f, layout.closeButtonRect.y + 5.0f, 1.5f,
            "X", kUiText);

        char seedBuf[40]{};
        std::snprintf(seedBuf, sizeof(seedBuf), "Seed: %d", worldGenUi->draft().seed);
        appendTextString(uiFont_,
            uiVerts, pr.x + 14.0f, layout.seedButtonRect.y + 5.0f, 1.5f,
            seedBuf, kUiText);

        const bool hoverSeed = (worldGenUi->hoveredButton() == 0);
        appendTextQuad(
            uiVerts,
            layout.seedButtonRect.x, layout.seedButtonRect.y,
            layout.seedButtonRect.w, layout.seedButtonRect.h,
            kFontSolidGlyph, hoverSeed ? kUiBtnHover : kUiBtn);
        appendTextString(uiFont_,
            uiVerts, layout.seedButtonRect.x + 12.0f, layout.seedButtonRect.y + 6.0f, 1.5f,
            "New Seed", kUiText);

        for (std::size_t i = 0; i < WorldGenPanelLayout::kSliderCount; ++i) {
            const SliderVisualInfo& s = layout.sliders[i];
            const bool active = (worldGenUi->activeSlider() == static_cast<int>(i));

            appendTextString(uiFont_,
                uiVerts, s.trackRect.x, s.trackRect.y - 16.0f, 1.5f,
                s.label, kUiTextDim);

            const f32 valW = uiFont_.textWidth(s.valueText, 1.5f);
            appendTextString(uiFont_,
                uiVerts, s.trackRect.x + s.trackRect.w - valW, s.trackRect.y - 16.0f, 1.5f,
                s.valueText, kUiText);

            appendTextQuad(
                uiVerts, s.trackRect.x, s.trackRect.y, s.trackRect.w, s.trackRect.h,
                kFontSolidGlyph, glm::vec4{0.12f, 0.12f, 0.14f, 0.90f});

            const f32 fillW = s.trackRect.w * s.normalized;
            if (fillW > 0.5f) {
                appendTextQuad(
                    uiVerts, s.trackRect.x, s.trackRect.y, fillW, s.trackRect.h,
                    kFontSolidGlyph,
                    active ? glm::vec4{1.0f, 1.0f, 1.0f, 0.95f}
                           : glm::vec4{0.72f, 0.72f, 0.75f, 0.90f});
            }

            constexpr f32 kKnobW = 10.0f;
            constexpr f32 kKnobH = 16.0f;
            const f32 knobX = std::clamp(
                s.trackRect.x + fillW - kKnobW * 0.5f,
                s.trackRect.x,
                s.trackRect.x + s.trackRect.w - kKnobW);
            const f32 knobY = s.trackRect.y + (s.trackRect.h - kKnobH) * 0.5f;
            appendTextQuad(
                uiVerts, knobX, knobY, kKnobW, kKnobH,
                kFontSolidGlyph, kUiText);
        }

        const bool hoverApply = (worldGenUi->hoveredButton() == 1);
        appendTextQuad(
            uiVerts,
            layout.applyButtonRect.x, layout.applyButtonRect.y,
            layout.applyButtonRect.w, layout.applyButtonRect.h,
            kFontSolidGlyph, hoverApply ? kUiBtnHover : kUiBtn);
        appendTextString(uiFont_,
            uiVerts, layout.applyButtonRect.x + 28.0f, layout.applyButtonRect.y + 8.0f, 1.5f,
            "Apply & Regen", kUiText);

        const bool hoverReset = (worldGenUi->hoveredButton() == 2);
        appendTextQuad(
            uiVerts,
            layout.resetButtonRect.x, layout.resetButtonRect.y,
            layout.resetButtonRect.w, layout.resetButtonRect.h,
            kFontSolidGlyph, hoverReset ? kUiBtnHover : kUiBtn);
        appendTextString(uiFont_,
            uiVerts, layout.resetButtonRect.x + 36.0f, layout.resetButtonRect.y + 8.0f, 1.5f,
            "Reset", kUiText);
    }

    if (renderWorldScene && springSettingsUi != nullptr && springSettingsUi->isOpen() && !menuOpen && !loadingOpen) {
        const SpringSettingsLayout layout = springSettingsUi->computeLayout(safeWidth, safeHeight);
        appendTextQuad(uiVerts, layout.panel.x - 1.0f, layout.panel.y - 1.0f,
            layout.panel.w + 2.0f, layout.panel.h + 2.0f, kFontSolidGlyph, kUiBorder);
        appendTextQuad(uiVerts, layout.panel.x, layout.panel.y, layout.panel.w, layout.panel.h,
            kFontSolidGlyph, kUiBg);
        char title[64]{};
        std::snprintf(title, sizeof(title), "SPRING  %d, %d", springSettingsUi->worldX(), springSettingsUi->worldZ());
        appendTextString(uiFont_, uiVerts, layout.panel.x + 14.0f, layout.panel.y + 13.0f, 1.35f,
            title, kUiText);
        appendTextQuad(uiVerts, layout.panel.x + 12.0f, layout.panel.y + 34.0f,
            layout.panel.w - 24.0f, 1.0f, kFontSolidGlyph, kUiBorder);
        appendTextQuad(uiVerts, layout.close.x, layout.close.y, layout.close.w, layout.close.h,
            kFontSolidGlyph, kUiBtn);
        appendTextString(uiFont_, uiVerts, layout.close.x + 7.0f, layout.close.y + 5.0f, 1.25f, "X", kUiText);

        const WaterSpringSettings& settings = springSettingsUi->settings();
        appendTextString(uiFont_, uiVerts, layout.enabled.x + 4.0f, layout.enabled.y + 7.0f, 1.25f,
            "SOURCE", kUiTextDim);
        appendTextString(uiFont_, uiVerts, layout.enabled.x + layout.enabled.w - 54.0f, layout.enabled.y + 7.0f, 1.25f,
            settings.enabled ? "ON" : "OFF", kUiText);
        appendTextString(uiFont_, uiVerts, layout.stopWhenFull.x + 4.0f, layout.stopWhenFull.y + 7.0f, 1.25f,
            "STOP WHEN FULL", kUiTextDim);
        appendTextString(uiFont_, uiVerts, layout.stopWhenFull.x + layout.stopWhenFull.w - 54.0f,
            layout.stopWhenFull.y + 7.0f, 1.25f, settings.stopWhenFull ? "ON" : "OFF", kUiText);
        appendTextQuad(uiVerts, layout.panel.x + 12.0f, layout.panel.y + 108.0f,
            layout.panel.w - 24.0f, 1.0f, kFontSolidGlyph, kUiBorder);

        char flowBuf[48]{};
        std::snprintf(flowBuf, sizeof(flowBuf), "Flow rate: %.2fx", static_cast<f64>(settings.flowRate));
        appendTextString(uiFont_, uiVerts, layout.flowTrack.x, layout.flowTrack.y - 20.0f, 1.15f, flowBuf, kUiTextDim);
        appendTextQuad(uiVerts, layout.flowTrack.x, layout.flowTrack.y, layout.flowTrack.w,
            layout.flowTrack.h, kFontSolidGlyph, glm::vec4{0.12f, 0.12f, 0.14f, 0.90f});
        const f32 fill = layout.flowTrack.w * std::clamp(settings.flowRate / 2.0f, 0.0f, 1.0f);
        appendTextQuad(uiVerts, layout.flowTrack.x, layout.flowTrack.y, fill, layout.flowTrack.h,
            kFontSolidGlyph, kUiText);
        const f32 knobX = layout.flowTrack.x + fill - 3.0f;
        appendTextQuad(uiVerts, std::clamp(knobX, layout.flowTrack.x - 1.0f,
            layout.flowTrack.x + layout.flowTrack.w - 5.0f), layout.flowTrack.y - 3.0f,
            6.0f, 14.0f, kFontSolidGlyph, kUiText);
    }

    // 3.5. Waterwheel Inspector Panel (monochrome theme, opened with [E])
    if (renderWorldScene && waterwheelUi != nullptr && waterwheelUi->isOpen() &&
        waterwheels != nullptr && !menuOpen && !loadingOpen) {
        const WaterwheelState* activeWheel = nullptr;
        for (const WaterwheelState& wh : *waterwheels) {
            if (wh.wheelId == waterwheelUi->wheelId()) {
                activeWheel = &wh;
                break;
            }
        }
        if (activeWheel != nullptr) {
            const WaterwheelUiLayout layout = waterwheelUi->computeLayout(safeWidth, safeHeight);
            const UiRect& pr = layout.panelRect;
            appendTextQuad(uiVerts, pr.x - 1.0f, pr.y - 1.0f, pr.w + 2.0f, pr.h + 2.0f, kFontSolidGlyph, kUiBorder);
            appendTextQuad(uiVerts, pr.x, pr.y, pr.w, pr.h, kFontSolidGlyph, kUiBg);

            char header[64]{};
            std::snprintf(header, sizeof(header), "WATERWHEEL #%u", activeWheel->wheelId);
            appendTextString(uiFont_, uiVerts, pr.x + 16.0f, pr.y + 14.0f, 1.55f, header, kUiText);

            const bool hoverClose = (waterwheelUi->hoveredButton() == 4);
            appendTextQuad(uiVerts, layout.closeButtonRect.x, layout.closeButtonRect.y,
                layout.closeButtonRect.w, layout.closeButtonRect.h, kFontSolidGlyph,
                hoverClose ? kUiBtnHover : kUiBtn);
            appendTextString(uiFont_, uiVerts, layout.closeButtonRect.x + 7.0f, layout.closeButtonRect.y + 5.0f, 1.3f, "X", kUiText);

            appendTextQuad(uiVerts, pr.x + 14.0f, pr.y + 40.0f, pr.w - 28.0f, 1.0f, kFontSolidGlyph, kUiBorder);

            const char* simState = activeWheel->offloaded
                ? "OFFLOADED (COLD SIM)"
                : (activeWheel->warmupTicksRemaining > 0 ? "WARM-UP" : "LIVE 20 Hz");
            char lineBuf[96]{};
            f32 rowY = pr.y + 52.0f;
            std::snprintf(lineBuf, sizeof(lineBuf), "State: %s  |  %s", simState, wheelSubmergedName(activeWheel->submerged));
            appendTextString(uiFont_, uiVerts, pr.x + 16.0f, rowY, 1.25f, lineBuf, kUiTextDim);
            rowY += 22.0f;
            std::snprintf(lineBuf, sizeof(lineBuf), "RPM: %.1f  (omega: %.2f rad/s)",
                static_cast<f64>(activeWheel->rpm()), static_cast<f64>(activeWheel->omega));
            appendTextString(uiFont_, uiVerts, pr.x + 16.0f, rowY, 1.30f, lineBuf, kUiText);
            rowY += 22.0f;
            std::snprintf(lineBuf, sizeof(lineBuf), "Torque: %.1f / Load: %.1f",
                static_cast<f64>(activeWheel->rawTorque), static_cast<f64>(activeWheel->loadTorque));
            appendTextString(uiFont_, uiVerts, pr.x + 16.0f, rowY, 1.30f, lineBuf, kUiText);
            rowY += 22.0f;
            std::snprintf(lineBuf, sizeof(lineBuf), "Flow Q: %.3f m3/s  |  Head dH: %.2f m",
                static_cast<f64>(activeWheel->qSmooth), static_cast<f64>(activeWheel->headDrop));
            appendTextString(uiFont_, uiVerts, pr.x + 16.0f, rowY, 1.25f, lineBuf, kUiTextDim);
            rowY += 22.0f;
            std::snprintf(lineBuf, sizeof(lineBuf), "Depth h: %.2f m  |  Power: %.1f",
                static_cast<f64>(activeWheel->depth), static_cast<f64>(activeWheel->smoothedPower));
            appendTextString(uiFont_, uiVerts, pr.x + 16.0f, rowY, 1.25f, lineBuf, kUiTextDim);

            appendTextString(uiFont_, uiVerts, pr.x + 16.0f, layout.loadButtons[0].y - 18.0f, 1.15f,
                "Test Machine Load (tau_load):", kUiTextDim);

            constexpr std::array<const char*, 4> kLabels = {{"Idle 0", "Flume 15", "Saw 40", "Mill 75"}};
            for (std::size_t i = 0; i < 4U; ++i) {
                const UiRect& br = layout.loadButtons[i];
                const bool isSel = std::abs(activeWheel->loadTorque - WaterwheelUi::kLoadPresets[i]) < 0.5f;
                const bool isHov = (waterwheelUi->hoveredButton() == static_cast<int>(i));
                appendTextQuad(uiVerts, br.x - 1.0f, br.y - 1.0f, br.w + 2.0f, br.h + 2.0f,
                    kFontSolidGlyph, isSel ? kUiText : kUiBorder);
                appendTextQuad(uiVerts, br.x, br.y, br.w, br.h,
                    kFontSolidGlyph, (isHov || isSel) ? kUiBtnHover : kUiBtn);
                const f32 tw = uiFont_.textWidth(kLabels[i], 1.1f);
                appendTextString(uiFont_, uiVerts, std::floor(br.x + (br.w - tw) * 0.5f), br.y + 9.0f,
                    1.1f, kLabels[i], kUiText);
            }
        }
    }

    // 4. Unified 8x4 Grid Inventory + Terraria-Style Crafting List (toggled via [C])
    if (renderWorldScene && craftUi != nullptr && craftUi->isOpen() &&
        hotbarHud != nullptr && hotbarHud->inventory != nullptr && !menuOpen && !loadingOpen) {
        const PlayerInventory& inv = *hotbarHud->inventory;
        const InventoryCraftLayout layout = craftUi->computeInventoryLayout(safeWidth, safeHeight, inv);
        const UiRect& pr = layout.panelRect;
        const UiRect& closeRect = layout.closeButtonRect;

        // Outer monochrome backdrop + border
        appendTextQuad(uiVerts, pr.x - 1.0f, pr.y - 1.0f, pr.w + 2.0f, pr.h + 2.0f, kFontSolidGlyph, kUiBorder);
        appendTextQuad(uiVerts, pr.x, pr.y, pr.w, pr.h, kFontSolidGlyph, kUiBg);
        appendTextString(uiFont_, uiVerts, pr.x + 16.0f, pr.y + 14.0f, 1.25f, "INVENTORY & CRAFTING [C]", kUiText);

        // Close [X] button
        appendTextQuad(uiVerts, closeRect.x - 1.0f, closeRect.y - 1.0f, closeRect.w + 2.0f, closeRect.h + 2.0f,
                       kFontSolidGlyph, kUiBorder);
        appendTextQuad(uiVerts, closeRect.x, closeRect.y, closeRect.w, closeRect.h,
                       kFontSolidGlyph, craftUi->hoveredClose() ? kUiBtnHover : kUiBtn);
        appendTextString(uiFont_, uiVerts, closeRect.x + 8.0f, closeRect.y + 4.0f, 1.0f, "X", kUiText);

        // Top section: 8x4 (32-slot) Inventory Grid
        for (std::size_t i = 0U; i < PlayerInventory::kSlotCount; ++i) {
            const UiRect& sr = layout.gridSlotRects[i];
            const InventorySlot& slot = inv.slot(i);
            const bool hovered = (craftUi->hoveredGridSlot() == static_cast<int>(i));

            appendTextQuad(uiVerts, sr.x - 1.0f, sr.y - 1.0f, sr.w + 2.0f, sr.h + 2.0f,
                           kFontSolidGlyph, hovered ? kUiText : kUiBorder);
            appendTextQuad(uiVerts, sr.x, sr.y, sr.w, sr.h,
                           kFontSolidGlyph, hovered ? kUiBtnHover : kUiBtn);

            if (!slot.empty()) {
                const glm::vec3 sw = inventoryItemSwatchColor(slot.item);
                const f32 swSize = 18.0f;
                appendTextQuad(uiVerts,
                               std::floor(sr.x + (sr.w - swSize) * 0.5f),
                               sr.y + 7.0f,
                               swSize, swSize,
                               kFontSolidGlyph, glm::vec4{sw.r, sw.g, sw.b, 0.96f});
                const char* code = inventoryItemShortCode(slot.item);
                const f32 codeW = uiFont_.textWidth(code, 0.78f);
                appendTextString(uiFont_, uiVerts,
                                 std::floor(sr.x + (sr.w - codeW) * 0.5f),
                                 sr.y + 28.0f,
                                 0.78f, code, kUiText);
                char cntBuf[16]{};
                std::snprintf(cntBuf, sizeof(cntBuf), "%d", slot.count);
                const f32 cw = uiFont_.textWidth(cntBuf, 0.80f);
                appendTextString(uiFont_, uiVerts,
                                 std::floor(sr.x + sr.w - cw - 5.0f),
                                 sr.y + sr.h - 15.0f,
                                 0.80f, cntBuf, kUiTextDim);
            }
        }

        // Bottom-Left: Terraria-Style Scrollable Crafting List
        const UiRect& lp = layout.listPanelRect;
        appendTextQuad(uiVerts, lp.x - 1.0f, lp.y - 1.0f, lp.w + 2.0f, lp.h + 2.0f, kFontSolidGlyph, kUiBorder);
        appendTextQuad(uiVerts, lp.x, lp.y, lp.w, lp.h, kFontSolidGlyph, glm::vec4{0.03f, 0.03f, 0.04f, 0.84f});
        appendTextString(uiFont_, uiVerts, lp.x + 10.0f, lp.y + 11.0f, 1.05f, "CRAFTING", kUiText);

        // Filter buttons: ALL / ABLE
        const auto drawFilterBtn = [&](const UiRect& r, const char* txt, bool active, bool hov) {
            appendTextQuad(uiVerts, r.x - 1.0f, r.y - 1.0f, r.w + 2.0f, r.h + 2.0f,
                           kFontSolidGlyph, active ? kUiText : kUiBorder);
            appendTextQuad(uiVerts, r.x, r.y, r.w, r.h,
                           kFontSolidGlyph, (hov || active) ? kUiBtnHover : kUiBtn);
            const f32 tw = uiFont_.textWidth(txt, 0.82f);
            appendTextString(uiFont_, uiVerts, std::floor(r.x + (r.w - tw) * 0.5f), r.y + 5.0f,
                             0.82f, txt, active ? kUiText : kUiTextDim);
        };
        drawFilterBtn(layout.filterAllRect, "ALL", !craftUi->craftableOnly(), craftUi->hoveredFilterAll());
        drawFilterBtn(layout.filterCraftableRect, "ABLE", craftUi->craftableOnly(), craftUi->hoveredFilterCraftable());

        const auto& recipes = defaultCraftRecipes();
        if (layout.visibleRows.empty()) {
            appendTextString(uiFont_, uiVerts, lp.x + 12.0f, lp.y + 52.0f, 0.92f,
                             "No craftable items.", kUiTextDim);
        } else {
            for (std::size_t i = 0U; i < layout.visibleRows.size(); ++i) {
                const VisibleCraftRow& row = layout.visibleRows[i];
                const CraftRecipe& rec = recipes[row.recipeIndex];
                const bool hov = (craftUi->hoveredListRow() == static_cast<int>(i));
                appendTextQuad(uiVerts, row.rect.x - 1.0f, row.rect.y - 1.0f, row.rect.w + 2.0f, row.rect.h + 2.0f,
                               kFontSolidGlyph, row.selected ? kUiText : kUiBorder);
                appendTextQuad(uiVerts, row.rect.x, row.rect.y, row.rect.w, row.rect.h,
                               kFontSolidGlyph, (row.selected || hov) ? kUiBtnHover : kUiBtn);

                const glm::vec3 sw = inventoryItemSwatchColor(rec.outputItem);
                appendTextQuad(uiVerts, row.rect.x + 8.0f, row.rect.y + 10.0f, 14.0f, 14.0f,
                               kFontSolidGlyph, glm::vec4{sw.r, sw.g, sw.b, row.craftable ? 0.98f : 0.45f});

                char rowBuf[64]{};
                std::snprintf(rowBuf, sizeof(rowBuf), "%s  x%d", rec.name, rec.outputCount);
                appendTextString(uiFont_, uiVerts, row.rect.x + 28.0f, row.rect.y + 10.0f, 0.95f,
                                 rowBuf, row.craftable ? kUiText : kUiTextDim);

                if (row.craftable) {
                    const char* ok = "OK";
                    const f32 ow = uiFont_.textWidth(ok, 0.80f);
                    appendTextString(uiFont_, uiVerts, row.rect.x + row.rect.w - ow - 8.0f, row.rect.y + 11.0f,
                                     0.80f, ok, glm::vec4{0.62f, 0.96f, 0.72f, 0.95f});
                }
            }
        }

        // Bottom-Right: Selected Recipe Detail & CRAFT buttons
        const UiRect& dp = layout.detailPanelRect;
        appendTextQuad(uiVerts, dp.x - 1.0f, dp.y - 1.0f, dp.w + 2.0f, dp.h + 2.0f, kFontSolidGlyph, kUiBorder);
        appendTextQuad(uiVerts, dp.x, dp.y, dp.w, dp.h, kFontSolidGlyph, glm::vec4{0.03f, 0.03f, 0.04f, 0.84f});

        if (layout.selectedRecipeIndex.has_value() && *layout.selectedRecipeIndex < recipes.size()) {
            const CraftRecipe& rec = recipes[*layout.selectedRecipeIndex];
            const glm::vec3 sw = inventoryItemSwatchColor(rec.outputItem);
            appendTextQuad(uiVerts, dp.x + 12.0f, dp.y + 12.0f, 18.0f, 18.0f,
                           kFontSolidGlyph, glm::vec4{sw.r, sw.g, sw.b, 0.98f});
            char titleBuf[64]{};
            std::snprintf(titleBuf, sizeof(titleBuf), "%s (x%d)", rec.name, rec.outputCount);
            appendTextString(uiFont_, uiVerts, dp.x + 38.0f, dp.y + 13.0f, 1.12f, titleBuf, kUiText);

            if (rec.hint != nullptr && rec.hint[0] != '\0') {
                appendTextString(uiFont_, uiVerts, dp.x + 12.0f, dp.y + 38.0f, 0.82f, rec.hint, kUiTextDim);
            }

            appendTextString(uiFont_, uiVerts, dp.x + 12.0f, dp.y + 62.0f, 0.88f, "INGREDIENTS:", kUiTextDim);
            for (u8 k = 0U; k < rec.ingredientCount && k < rec.ingredients.size(); ++k) {
                const CraftIngredient& ing = rec.ingredients[k];
                const i32 owned = inv.countOf(ing.item);
                const bool enough = (owned >= ing.count);
                char ingBuf[64]{};
                std::snprintf(ingBuf, sizeof(ingBuf), "%-14s  %d / %d",
                              inventoryItemName(ing.item), owned, ing.count);
                appendTextString(uiFont_, uiVerts, dp.x + 16.0f, dp.y + 84.0f + static_cast<f32>(k) * 22.0f,
                                 0.94f, ingBuf,
                                 enough ? kUiText : glm::vec4{0.96f, 0.50f, 0.45f, 0.95f});
            }

            char ownedBuf[48]{};
            std::snprintf(ownedBuf, sizeof(ownedBuf), "In Bag: %d", inv.countOf(rec.outputItem));
            appendTextString(uiFont_, uiVerts, dp.x + 12.0f, layout.craftOneRect.y - 22.0f, 0.88f, ownedBuf, kUiTextDim);

            // CRAFT (1x) and x5 buttons
            const auto drawCraftBtn = [&](const UiRect& br, const char* label, bool hov) {
                appendTextQuad(uiVerts, br.x - 1.0f, br.y - 1.0f, br.w + 2.0f, br.h + 2.0f,
                               kFontSolidGlyph, layout.canCraftSelected ? kUiText : kUiBorder);
                appendTextQuad(uiVerts, br.x, br.y, br.w, br.h,
                               kFontSolidGlyph, (hov && layout.canCraftSelected) ? kUiBtnHover : kUiBtn);
                const f32 bw = uiFont_.textWidth(label, 0.96f);
                appendTextString(uiFont_, uiVerts, std::floor(br.x + (br.w - bw) * 0.5f), br.y + 9.0f,
                                 0.96f, label, layout.canCraftSelected ? kUiText : kUiTextDim);
            };
            drawCraftBtn(layout.craftOneRect, "CRAFT", craftUi->hoveredCraftOne());
            drawCraftBtn(layout.craftFiveRect, "x5", craftUi->hoveredCraftFive());
        } else {
            appendTextString(uiFont_, uiVerts, dp.x + 14.0f, dp.y + 20.0f, 0.95f,
                             "Select a recipe from the list.", kUiTextDim);
        }

        // Hover Tooltip for Grid Slots (when not dragging)
        if (hotbarHud->cursorHeld.empty() && craftUi->hoveredGridSlot() >= 0 &&
            craftUi->hoveredGridSlot() < static_cast<int>(PlayerInventory::kSlotCount)) {
            const InventorySlot& hs = inv.slot(static_cast<std::size_t>(craftUi->hoveredGridSlot()));
            if (!hs.empty()) {
                char tipBuf[64]{};
                std::snprintf(tipBuf, sizeof(tipBuf), "%s  x%d", inventoryItemName(hs.item), hs.count);
                const f32 tw = uiFont_.textWidth(tipBuf, 0.92f) + 18.0f;
                const f32 th = 24.0f;
                const f32 tx = std::clamp(craftUi->mouseX() + 14.0f, 6.0f, vw - tw - 6.0f);
                const f32 ty = std::clamp(craftUi->mouseY() - 28.0f, 6.0f, vh - th - 6.0f);
                appendTextQuad(uiVerts, tx - 1.0f, ty - 1.0f, tw + 2.0f, th + 2.0f, kFontSolidGlyph, kUiBorder);
                appendTextQuad(uiVerts, tx, ty, tw, th, kFontSolidGlyph, kUiBg);
                appendTextString(uiFont_, uiVerts, tx + 9.0f, ty + 5.0f, 0.92f, tipBuf, kUiText);
            }
        }

        // Floating Held Item following cursor during click-to-move/swap
        if (!hotbarHud->cursorHeld.empty()) {
            const InventorySlot& ch = hotbarHud->cursorHeld;
            const f32 cx = craftUi->mouseX() + 10.0f;
            const f32 cy = craftUi->mouseY() + 10.0f;
            const f32 cw = 68.0f;
            const f32 chH = 38.0f;
            const glm::vec3 sw = inventoryItemSwatchColor(ch.item);
            appendTextQuad(uiVerts, cx - 1.0f, cy - 1.0f, cw + 2.0f, chH + 2.0f, kFontSolidGlyph, kUiText);
            appendTextQuad(uiVerts, cx, cy, cw, chH, kFontSolidGlyph, kUiBg);
            appendTextQuad(uiVerts, cx + 6.0f, cy + 7.0f, 10.0f, 10.0f,
                           kFontSolidGlyph, glm::vec4{sw.r, sw.g, sw.b, 0.98f});
            appendTextString(uiFont_, uiVerts, cx + 20.0f, cy + 6.0f, 0.88f, inventoryItemShortCode(ch.item), kUiText);
            char hBuf[16]{};
            std::snprintf(hBuf, sizeof(hBuf), "%d", ch.count);
            appendTextString(uiFont_, uiVerts, cx + 20.0f, cy + 21.0f, 0.82f, hBuf, kUiTextDim);
        }
    }

    // 4A. Radial Build Wheel Overlay (shown while holding [B])
    if (renderWorldScene && buildWheelUi != nullptr && buildWheelUi->isOpen() && hotbarHud != nullptr && !menuOpen && !loadingOpen) {
        const BuildWheelLayout wl = buildWheelUi->computeLayout(safeWidth, safeHeight);
        const UiRect& br = wl.panelBackdropRect;
        appendTextQuad(uiVerts, br.x - 1.0f, br.y - 1.0f, br.w + 2.0f, br.h + 2.0f, kFontSolidGlyph, kUiBorder);
        appendTextQuad(uiVerts, br.x, br.y, br.w, br.h, kFontSolidGlyph, kUiBg);

        const char* title = "BUILD WHEEL  (Release [B] to Equip)";
        const f32 tw = uiFont_.textWidth(title, 1.25f);
        appendTextString(uiFont_, uiVerts, std::floor(wl.centerX - tw * 0.5f), br.y + 12.0f, 1.25f, title, kUiText);

        // Center hub displaying selected piece & cost
        const BuildPieceType selType = buildWheelUi->selectedType();
        const BuildMaterial selMat = buildWheelUi->selectedMaterial();
        const ResourceId selRes = buildMaterialToResource(selMat);
        const i32 have = hotbarHud->materials.get(selRes);
        const i32 cost = buildPieceWoodCost(selType);
        appendTextQuad(uiVerts, wl.centerX - 66.0f, wl.centerY - 26.0f, 132.0f, 52.0f, kFontSolidGlyph, kUiBtn);
        const char* centerLbl = buildPieceName(selType, selMat);
        const f32 clw = uiFont_.textWidth(centerLbl, 1.15f);
        appendTextString(uiFont_, uiVerts, std::floor(wl.centerX - clw * 0.5f), wl.centerY - 12.0f, 1.15f, centerLbl, kUiText);
        char costBuf[32]{};
        std::snprintf(costBuf, sizeof(costBuf), "Cost %d / %d", cost, have);
        const f32 cbw = uiFont_.textWidth(costBuf, 1.0f);
        appendTextString(uiFont_, uiVerts, std::floor(wl.centerX - cbw * 0.5f), wl.centerY + 8.0f, 1.0f,
                         costBuf, (have >= cost) ? kUiTextDim : glm::vec4{1.0f, 0.55f, 0.45f, 0.95f});

        constexpr std::array<const char*, 7> kPieceLabels = {{"FLOOR", "WALL", "RAMP", "ROOF", "PILLAR", "DOOR", "WINDOW"}};
        for (std::size_t i = 0; i < 7U; ++i) {
            const UiRect& r = wl.pieceRects[i];
            const bool active = (static_cast<std::size_t>(selType) == i);
            appendTextQuad(uiVerts, r.x - 1.0f, r.y - 1.0f, r.w + 2.0f, r.h + 2.0f,
                           kFontSolidGlyph, active ? glm::vec4{1.0f, 1.0f, 1.0f, 0.72f} : kUiBorder);
            appendTextQuad(uiVerts, r.x, r.y, r.w, r.h,
                           kFontSolidGlyph, active ? kUiBtnHover : kUiBtn);
            const f32 lw = uiFont_.textWidth(kPieceLabels[i], 1.5f);
            appendTextString(uiFont_, uiVerts, std::floor(r.x + (r.w - lw) * 0.5f), r.y + 15.0f, 1.5f, kPieceLabels[i], kUiText);
        }

        constexpr std::array<BuildMaterial, 3> kMats = {{BuildMaterial::Wood, BuildMaterial::Stone, BuildMaterial::Dirt}};
        for (std::size_t i = 0; i < 3U; ++i) {
            const UiRect& r = wl.materialRects[i];
            const bool active = (selMat == kMats[i]);
            const i32 cnt = hotbarHud->materials.get(buildMaterialToResource(kMats[i]));
            appendTextQuad(uiVerts, r.x - 1.0f, r.y - 1.0f, r.w + 2.0f, r.h + 2.0f,
                           kFontSolidGlyph, active ? glm::vec4{1.0f, 1.0f, 1.0f, 0.72f} : kUiBorder);
            appendTextQuad(uiVerts, r.x, r.y, r.w, r.h,
                           kFontSolidGlyph, active ? kUiBtnHover : kUiBtn);
            char mBuf[32]{};
            std::snprintf(mBuf, sizeof(mBuf), "%s:%d", buildMaterialName(kMats[i]), cnt);
            const f32 mw = uiFont_.textWidth(mBuf, 1.15f);
            appendTextString(uiFont_, uiVerts, std::floor(r.x + (r.w - mw) * 0.5f), r.y + 12.0f, 1.15f,
                             mBuf, (cnt > 0 || active) ? kUiText : kUiTextDim);
        }
    }

    // 4B. Colony Roster & NPC Inspector UI (toggled with [V])
    if (renderWorldScene && colonyUi != nullptr && colonyUi->isOpen() && colony != nullptr && !menuOpen && !loadingOpen) {
        const auto& npcs = colony->npcs();
        const ColonyPanelLayout layout = colonyUi->computeLayout(safeWidth, safeHeight, npcs.size());
        const UiRect& pr = layout.panelRect;

        appendTextQuad(uiVerts, pr.x - 1.0f, pr.y - 1.0f, pr.w + 2.0f, pr.h + 2.0f, kFontSolidGlyph, kUiBorder);
        appendTextQuad(uiVerts, pr.x, pr.y, pr.w, pr.h, kFontSolidGlyph, kUiBg);

        appendTextString(uiFont_, uiVerts, pr.x + 16.0f, pr.y + 14.0f, 1.8f, colony->villageName(), kUiText);
        char summaryBuf[128]{};
        std::snprintf(
            summaryBuf, sizeof(summaryBuf),
            "Wood: %d  |  NPCs: %zu  |  Tasks: %d  |  %s",
            colony->totalResourceCount(ResourceId::Wood),
            npcs.size(),
            colony->activeTaskCount(),
            clockText ? clockText : "");
        appendTextString(uiFont_, uiVerts, pr.x + 16.0f, pr.y + 44.0f, 1.25f, summaryBuf, kUiTextDim);

        appendTextQuad(uiVerts, layout.closeButtonRect.x, layout.closeButtonRect.y,
                       layout.closeButtonRect.w, layout.closeButtonRect.h,
                       kFontSolidGlyph, (colonyUi->hoveredButton() == 0) ? kUiBtnHover : kUiBtn);
        appendTextString(uiFont_, uiVerts, layout.closeButtonRect.x + 7.0f, layout.closeButtonRect.y + 5.0f, 1.5f, "X", kUiText);

        for (std::size_t i = 0; i < npcs.size(); ++i) {
            const NpcRecord& npc = npcs[i];
            const UiRect& rr = layout.npcRowRects[i];
            const bool selected = (npc.npcId == colonyUi->selectedNpcId());
            const bool hovered = (colonyUi->hoveredRow() == static_cast<int>(i));
            appendTextQuad(uiVerts, rr.x - 1.0f, rr.y - 1.0f, rr.w + 2.0f, rr.h + 2.0f,
                           kFontSolidGlyph, selected ? glm::vec4{1.0f, 1.0f, 1.0f, 0.55f} : kUiBorder);
            appendTextQuad(uiVerts, rr.x, rr.y, rr.w, rr.h,
                           kFontSolidGlyph, (selected || hovered) ? kUiBtnHover : kUiBtn);

            const glm::vec3 rc = npcRoleColor(npc.role);
            appendTextQuad(uiVerts, rr.x + 8.0f, rr.y + 12.0f, 10.0f, 24.0f, kFontSolidGlyph, glm::vec4{rc, 1.0f});
            appendTextString(uiFont_, uiVerts, rr.x + 26.0f, rr.y + 9.0f, 1.4f, npc.name + " [" + npcRoleName(npc.role) + "]", kUiText);
            appendTextString(uiFont_, uiVerts, rr.x + 26.0f, rr.y + 28.0f, 1.1f, npc.statusText, kUiTextDim);
        }

        if (const NpcRecord* sel = colony->findNpc(colonyUi->selectedNpcId())) {
            const f32 rx = pr.x + 284.0f;
            const f32 ry = pr.y + 84.0f;
            appendTextString(uiFont_, uiVerts, rx, ry, 1.6f, sel->name + " - " + npcRoleName(sel->role), kUiText);

            char stat1[96]{}, stat2[96]{}, stat3[96]{};
            std::snprintf(stat1, sizeof(stat1), "HP: %d/%d   Stamina: %.0f/%.0f",
                          sel->stats.hp, sel->stats.maxHp,
                          static_cast<f64>(sel->stats.stamina), static_cast<f64>(sel->stats.maxStamina));
            std::snprintf(stat2, sizeof(stat2), "Move: %.1fm/s  Work: %.2fx  Carry: %d/%d",
                          static_cast<f64>(sel->stats.moveSpeed), static_cast<f64>(sel->stats.workSpeed),
                          sel->inventory.totalCount(), sel->stats.carryCapacity);
            std::snprintf(stat3, sizeof(stat3), "Skills  Wood:%u  Mine:%u  Farm:%u  Build:%u",
                          sel->stats.woodcuttingSkill, sel->stats.miningSkill,
                          sel->stats.farmingSkill, sel->stats.buildingSkill);
            appendTextString(uiFont_, uiVerts, rx, ry + 30.0f, 1.2f, stat1, kUiTextDim);
            appendTextString(uiFont_, uiVerts, rx, ry + 50.0f, 1.2f, stat2, kUiTextDim);
            appendTextString(uiFont_, uiVerts, rx, ry + 70.0f, 1.2f, stat3, kUiTextDim);

            appendTextString(uiFont_, uiVerts, rx, ry + 102.0f, 1.3f, "Personal Inventory (6 Slots):", kUiText);
            for (std::size_t s = 0; s < NpcInventory::kMaxSlots; ++s) {
                const ItemSlot& slot = sel->inventory.slots[s];
                const f32 sx = rx + static_cast<f32>(s % 3U) * 124.0f;
                const f32 sy = ry + 124.0f + static_cast<f32>(s / 3U) * 34.0f;
                appendTextQuad(uiVerts, sx - 1.0f, sy - 1.0f, 118.0f, 28.0f, kFontSolidGlyph, kUiBorder);
                appendTextQuad(uiVerts, sx, sy, 116.0f, 26.0f, kFontSolidGlyph, kUiBtn);
                char slBuf[40]{};
                if (slot.empty()) {
                    std::snprintf(slBuf, sizeof(slBuf), "Empty");
                } else {
                    std::snprintf(slBuf, sizeof(slBuf), "%s x%d", resourceName(slot.item), slot.count);
                }
                appendTextString(uiFont_, uiVerts, sx + 6.0f, sy + 8.0f, 1.1f, slBuf, slot.empty() ? kUiTextDim : kUiText);
            }

            const char* prefLabel = sel->preferHomeStorage ? "Deposit: Home Crate" : "Deposit: Stockpile";
            appendTextString(uiFont_, uiVerts, rx, ry + 206.0f, 1.2f,
                             std::string("State: ") + npcAiStateName(sel->state) + " | " + prefLabel, kUiTextDim);

            appendTextQuad(uiVerts, layout.cycleRoleRect.x, layout.cycleRoleRect.y,
                           layout.cycleRoleRect.w, layout.cycleRoleRect.h,
                           kFontSolidGlyph, (colonyUi->hoveredButton() == 1) ? kUiBtnHover : kUiBtn);
            appendTextString(uiFont_, uiVerts, layout.cycleRoleRect.x + 18.0f, layout.cycleRoleRect.y + 9.0f,
                             1.3f, "Cycle Role", kUiText);

            appendTextQuad(uiVerts, layout.toggleDepositRect.x, layout.toggleDepositRect.y,
                           layout.toggleDepositRect.w, layout.toggleDepositRect.h,
                           kFontSolidGlyph, (colonyUi->hoveredButton() == 2) ? kUiBtnHover : kUiBtn);
            appendTextString(uiFont_, uiVerts, layout.toggleDepositRect.x + 12.0f, layout.toggleDepositRect.y + 9.0f,
                             1.25f, "Toggle Home/Stock", kUiText);
        }
    }

    // 4C. 9-Slot Storage Crate UI (3x3 grid opened with [E])
    if (renderWorldScene && storageUi != nullptr && storageUi->isOpen() && colony != nullptr && !menuOpen && !loadingOpen) {
        if (const StorageCrate* crate = colony->findCrate(storageUi->activeCrateId())) {
            const StoragePanelLayout layout = storageUi->computeLayout(safeWidth, safeHeight);
            const UiRect& pr = layout.panelRect;

            appendTextQuad(uiVerts, pr.x - 1.0f, pr.y - 1.0f, pr.w + 2.0f, pr.h + 2.0f, kFontSolidGlyph, kUiBorder);
            appendTextQuad(uiVerts, pr.x, pr.y, pr.w, pr.h, kFontSolidGlyph, kUiBg);
            appendTextString(uiFont_, uiVerts, pr.x + 18.0f, pr.y + 18.0f, 1.45f, crate->label, kUiText);

            appendTextQuad(uiVerts, layout.closeButtonRect.x, layout.closeButtonRect.y,
                           layout.closeButtonRect.w, layout.closeButtonRect.h,
                           kFontSolidGlyph, storageUi->hoveredClose() ? kUiBtnHover : kUiBtn);
            appendTextString(uiFont_, uiVerts, layout.closeButtonRect.x + 7.0f, layout.closeButtonRect.y + 5.0f, 1.5f, "X", kUiText);

            for (std::size_t i = 0; i < StorageCrate::kSlotCount; ++i) {
                const UiRect& sr = layout.slotRects[i];
                const ItemSlot& slot = crate->slots[i];
                const bool hovered = (storageUi->hoveredSlot() == static_cast<int>(i));
                appendTextQuad(uiVerts, sr.x - 1.0f, sr.y - 1.0f, sr.w + 2.0f, sr.h + 2.0f, kFontSolidGlyph, kUiBorder);
                appendTextQuad(uiVerts, sr.x, sr.y, sr.w, sr.h, kFontSolidGlyph, hovered ? kUiBtnHover : kUiBtn);
                if (!slot.empty()) {
                    appendTextString(uiFont_, uiVerts, sr.x + 8.0f, sr.y + 18.0f, 1.2f, resourceName(slot.item), kUiText);
                    char cntBuf[24]{};
                    std::snprintf(cntBuf, sizeof(cntBuf), "x%d", slot.count);
                    appendTextString(uiFont_, uiVerts, sr.x + 8.0f, sr.y + 40.0f, 1.25f, cntBuf, kUiTextDim);
                } else {
                    appendTextString(uiFont_, uiVerts, sr.x + 14.0f, sr.y + 28.0f, 1.0f, "Empty", kUiTextDim);
                }
            }

            appendTextString(uiFont_, uiVerts, pr.x + 18.0f, layout.depositResourceRects[0].y - 16.0f,
                             1.0f, "Deposit from Bag:", kUiTextDim);

            constexpr std::array<const char*, StoragePanelLayout::kDepositResourceCount> kShortResNames = {{
                "Wood", "Stone", "Dirt", "Copper", "Iron", "Food",
            }};
            const auto resList = storageDepositResources();
            for (std::size_t i = 0; i < StoragePanelLayout::kDepositResourceCount; ++i) {
                const UiRect& dr = layout.depositResourceRects[i];
                const bool hov = (storageUi->hoveredDepositIdx() == static_cast<int>(i));
                const i32 have = hotbarHud ? hotbarHud->materials.get(resList[i]) : 0;
                appendTextQuad(uiVerts, dr.x - 1.0f, dr.y - 1.0f, dr.w + 2.0f, dr.h + 2.0f,
                               kFontSolidGlyph, kUiBorder);
                appendTextQuad(uiVerts, dr.x, dr.y, dr.w, dr.h,
                               kFontSolidGlyph, hov ? kUiBtnHover : kUiBtn);
                const f32 nw = uiFont_.textWidth(kShortResNames[i], 1.0f);
                appendTextString(uiFont_, uiVerts, std::floor(dr.x + (dr.w - nw) * 0.5f), dr.y + 4.0f,
                                 1.0f, kShortResNames[i], (have > 0) ? kUiText : kUiTextDim);
                char cntBuf[16]{};
                std::snprintf(cntBuf, sizeof(cntBuf), "+%d", have);
                const f32 cw = uiFont_.textWidth(cntBuf, 1.0f);
                appendTextString(uiFont_, uiVerts, std::floor(dr.x + (dr.w - cw) * 0.5f), dr.y + 15.0f,
                                 1.0f, cntBuf, (have > 0) ? kUiText : kUiTextDim);
            }

            appendTextQuad(uiVerts, layout.depositAllRect.x - 1.0f, layout.depositAllRect.y - 1.0f,
                           layout.depositAllRect.w + 2.0f, layout.depositAllRect.h + 2.0f,
                           kFontSolidGlyph, kUiBorder);
            appendTextQuad(uiVerts, layout.depositAllRect.x, layout.depositAllRect.y,
                           layout.depositAllRect.w, layout.depositAllRect.h,
                           kFontSolidGlyph, storageUi->hoveredDepositAll() ? kUiBtnHover : kUiBtn);
            constexpr const char* kDepAll = "Deposit All Materials";
            const f32 daw = uiFont_.textWidth(kDepAll, 1.15f);
            appendTextString(uiFont_, uiVerts, std::floor(layout.depositAllRect.x + (layout.depositAllRect.w - daw) * 0.5f),
                             layout.depositAllRect.y + 9.0f, 1.15f, kDepAll, kUiText);
        }
    }

    // 5. Main Menu Overlay (standalone clean backdrop: Play / Prefab / Exit)
    if (menuOpen) {
        const MainMenuLayout layout = mainMenuUi->computeLayout(safeWidth, safeHeight);
        const UiRect& pr = layout.panelRect;

        appendTextQuad(
            uiVerts, pr.x - 1.0f, pr.y - 1.0f, pr.w + 2.0f, pr.h + 2.0f,
            kFontSolidGlyph, kUiBorder);
        appendTextQuad(
            uiVerts, pr.x, pr.y, pr.w, pr.h,
            kFontSolidGlyph, kUiBg);

        constexpr const char* kTitle = "VOXEL GAME";
        constexpr f32 kTitleScale = 3.0f;
        const f32 titleW = uiFont_.textWidth(kTitle, kTitleScale);
        appendTextString(uiFont_,
            uiVerts, std::floor(pr.x + (pr.w - titleW) * 0.5f), pr.y + 28.0f,
            kTitleScale, kTitle, kUiText);

        constexpr const char* kSub = "Explore  |  Build  |  Survive";
        constexpr f32 kSubScale = 1.25f;
        const f32 subW = uiFont_.textWidth(kSub, kSubScale);
        appendTextString(uiFont_,
            uiVerts, std::floor(pr.x + (pr.w - subW) * 0.5f), pr.y + 64.0f,
            kSubScale, kSub, kUiTextDim);

        constexpr f32 kBtnScale = 2.0f;
        auto drawMenuBtn = [&](const UiRect& r, const char* lbl, bool hovered) {
            appendTextQuad(uiVerts, r.x - 1.0f, r.y - 1.0f, r.w + 2.0f, r.h + 2.0f, kFontSolidGlyph, kUiBorder);
            appendTextQuad(uiVerts, r.x, r.y, r.w, r.h, kFontSolidGlyph, hovered ? kUiBtnHover : kUiBtn);
            const f32 lw = uiFont_.textWidth(lbl, kBtnScale);
            appendTextString(uiFont_, uiVerts, std::floor(r.x + (r.w - lw) * 0.5f), r.y + 14.0f, kBtnScale, lbl, kUiText);
        };

        drawMenuBtn(layout.playButtonRect, "PLAY", mainMenuUi->hoveredButton() == 0);
        drawMenuBtn(layout.previewButtonRect, "PREVIEW", mainMenuUi->hoveredButton() == 6);
        drawMenuBtn(layout.prefabButtonRect, "PREFAB", mainMenuUi->hoveredButton() == 1);
        drawMenuBtn(layout.animationButtonRect, "ANIMATION", mainMenuUi->hoveredButton() == 2);
        drawMenuBtn(layout.skinButtonRect, "SKIN EDITOR", mainMenuUi->hoveredButton() == 3);
        drawMenuBtn(layout.assetButtonRect, "ASSET BROWSER", mainMenuUi->hoveredButton() == 4);
        drawMenuBtn(layout.exitButtonRect, "EXIT", mainMenuUi->hoveredButton() == 5);
    }

    // 5B. World Loading Bar Overlay (centered monochrome card)
    if (loadingOpen && !menuOpen) {
        const LoadingBarLayout layout =
            computeLoadingBarLayout(safeWidth, safeHeight, loadingOverlay->progress);
        const UiRect& pr = layout.panelRect;
        const UiRect& tr = layout.trackRect;
        const UiRect& fr = layout.fillRect;

        appendTextQuad(
            uiVerts, pr.x - 1.0f, pr.y - 1.0f, pr.w + 2.0f, pr.h + 2.0f,
            kFontSolidGlyph, kUiBorder);
        appendTextQuad(
            uiVerts, pr.x, pr.y, pr.w, pr.h,
            kFontSolidGlyph, kUiBg);

        const char* title = loadingOverlay->title ? loadingOverlay->title : "LOADING WORLD";
        constexpr f32 kTitleScale = 2.0f;
        const f32 titleW =
            uiFont_.textWidth(title, kTitleScale);
        appendTextString(uiFont_,
            uiVerts, std::floor(pr.x + (pr.w - titleW) * 0.5f), pr.y + 24.0f,
            kTitleScale, title, kUiText);

        const char* sub = loadingOverlay->subtitle
            ? loadingOverlay->subtitle
            : "Generating surrounding terrain...";
        constexpr f32 kSubScale = 1.25f;
        const f32 subW =
            uiFont_.textWidth(sub, kSubScale);
        appendTextString(uiFont_,
            uiVerts, std::floor(pr.x + (pr.w - subW) * 0.5f), pr.y + 52.0f,
            kSubScale, sub, kUiTextDim);

        // Progress bar track + crisp white border + fill bar
        appendTextQuad(
            uiVerts, tr.x - 1.0f, tr.y - 1.0f, tr.w + 2.0f, tr.h + 2.0f,
            kFontSolidGlyph, kUiBorder);
        appendTextQuad(
            uiVerts, tr.x, tr.y, tr.w, tr.h,
            kFontSolidGlyph, kUiBtn);
        if (fr.w >= 1.0f) {
            appendTextQuad(
                uiVerts, fr.x, fr.y, fr.w, fr.h,
                kFontSolidGlyph, kUiText);
        }

        const i32 pct = static_cast<i32>(std::lround(
            std::clamp(loadingOverlay->progress, 0.0f, 1.0f) * 100.0f));
        char pctBuf[64]{};
        if (loadingOverlay->totalChunks > 0U) {
            std::snprintf(
                pctBuf,
                sizeof(pctBuf),
                "%d%%  (%u / %u chunks)",
                pct,
                loadingOverlay->loadedChunks,
                loadingOverlay->totalChunks);
        } else {
            std::snprintf(pctBuf, sizeof(pctBuf), "%d%%", pct);
        }
        constexpr f32 kPctScale = 1.35f;
        const f32 pctW =
            uiFont_.textWidth(pctBuf, kPctScale);
        appendTextString(uiFont_,
            uiVerts, std::floor(pr.x + (pr.w - pctW) * 0.5f), tr.y + tr.h + 14.0f,
            kPctScale, pctBuf, kUiTextDim);
    }

    // 6. Prefab Editor top banner (when active)
    if (renderWorldScene && prefabEditorMode && !menuOpen && !loadingOpen) {
        constexpr const char* kBar = "PREFAB EDITOR  |  [F6] CAL & Center  |  [F7] SAVE  |  [F8] Menu";
        constexpr f32 kScale = 1.45f;
        const f32 textW = uiFont_.textWidth(kBar, kScale);
        const f32 boxW = textW + 28.0f;
        const f32 boxH = 30.0f;
        const f32 bx = std::floor((vw - boxW) * 0.5f);
        const f32 by = 14.0f;
        appendTextQuad(
            uiVerts, bx - 1.0f, by - 1.0f, boxW + 2.0f, boxH + 2.0f,
            kFontSolidGlyph, kUiBorder);
        appendTextQuad(
            uiVerts, bx, by, boxW, boxH,
            kFontSolidGlyph, kUiBg);
        appendTextString(uiFont_,
            uiVerts, bx + 14.0f, by + 9.0f, kScale, kBar, kUiText);
    }

    if (!uiVerts.empty()) {
        glDisable(GL_DEPTH_TEST);
        glDisable(GL_CULL_FACE);
        glPolygonMode(GL_FRONT_AND_BACK, GL_FILL);
        glNamedBufferSubData(
            textVbo_.id(),
            0,
            static_cast<GLsizeiptr>(uiVerts.size() * sizeof(TextVertex)),
            uiVerts.data());

        glUseProgram(textProgram_.id());
        glProgramUniform2f(
            textProgram_.id(),
            locTextViewport_,
            vw,
            vh);
        glBindTextureUnit(0, fontTexture_.id());
        glBindVertexArray(textVao_.id());
        glDrawArrays(GL_TRIANGLES, 0, static_cast<GLsizei>(uiVerts.size()));
        glEnable(GL_DEPTH_TEST);
    }

    // 3D Hotbar Item Models (renders real tool / imported .obj / crate / waterwheel / voxel block meshes)
    if (renderWorldScene && !drawMap && !menuOpen && !loadingOpen) {
        if (const auto* ctrl = registry.try_get<PlayerController>(cameraEntity)) {
            constexpr u32 kSlotCount = static_cast<u32>(kHotbarBlocks.size());
            constexpr f32 kSlotSize = 44.0f;
            constexpr f32 kSlotGap = 4.0f;
            constexpr f32 kPad = 6.0f;
            constexpr f32 kTotalW =
                static_cast<f32>(kSlotCount) * kSlotSize +
                static_cast<f32>(kSlotCount - 1U) * kSlotGap +
                kPad * 2.0f;
            constexpr f32 kTotalH = kSlotSize + kPad * 2.0f;
            const f32 barX = std::floor((vw - kTotalW) * 0.5f);
            const f32 barY = vh - kTotalH - 14.0f;
            const u32 selectedIdx = ctrl->hotbarIndex % kSlotCount;
            const bool showHmHotbar = (hotbarHud != nullptr && hotbarHud->isHeightmap);

            glEnable(GL_DEPTH_TEST);
            glDisable(GL_CULL_FACE);
            glEnable(GL_SCISSOR_TEST);
            glPolygonMode(GL_FRONT_AND_BACK, GL_FILL);
            glUseProgram(entityProgram_.id());
            const glm::mat4 proj = glm::ortho(-1.0f, 1.0f, -1.0f, 1.0f, -4.0f, 4.0f);
            const glm::mat4 view = glm::mat4{1.0f};
            const glm::mat4 vp = proj * view;
            const glm::vec3 camOrigin{0.0f, 0.0f, 2.5f};
            const glm::vec3 studioSun = glm::normalize(glm::vec3{0.45f, 0.78f, 0.62f});
            const glm::vec3 studioSky{0.82f, 0.86f, 0.92f};
            const glm::vec3 zeroLight{0.0f};
            glProgramUniformMatrix4fv(entityProgram_.id(), locEntityViewProj_, 1, GL_FALSE, glm::value_ptr(vp));
            glProgramUniform3fv(entityProgram_.id(), locEntityCameraPos_, 1, glm::value_ptr(camOrigin));
            glProgramUniform3fv(entityProgram_.id(), locEntitySkyColor_, 1, glm::value_ptr(studioSky));
            glProgramUniform3fv(entityProgram_.id(), locEntitySunDir_, 1, glm::value_ptr(studioSun));
            glProgramUniform1f(entityProgram_.id(), locEntitySunIntensity_, 1.25f);
            glProgramUniform1f(entityProgram_.id(), locEntityFogStart_, 100.0f);
            glProgramUniform1f(entityProgram_.id(), locEntityFogEnd_, 200.0f);
            glProgramUniform3fv(entityProgram_.id(), locEntityBlockLight_, 1, glm::value_ptr(zeroLight));
            glProgramUniform1f(entityProgram_.id(), locEntitySkyLight_, 1.0f);
            glProgramUniform1i(entityProgram_.id(), locEntityShadowsEnabled_, 0);
            if (locUsePlayerSkin_ >= 0) {
                glProgramUniform1i(entityProgram_.id(), locUsePlayerSkin_, 0);
            }

            auto drawCubePart = [&](const glm::mat4& m, const glm::vec3& color) {
                glProgramUniformMatrix4fv(entityProgram_.id(), locEntityModel_, 1, GL_FALSE, glm::value_ptr(m));
                glProgramUniform3fv(entityProgram_.id(), locEntityColor_, 1, glm::value_ptr(color));
                glBindVertexArray(cubeVao_.id());
                glDrawArrays(GL_TRIANGLES, 0, static_cast<GLsizei>(kUnitCubeVerts.size()));
            };

            constexpr std::array<glm::vec3, 5> kToolPartColors{{
                {0.44f, 0.25f, 0.12f},
                {0.20f, 0.12f, 0.07f},
                {0.39f, 0.45f, 0.49f},
                {0.69f, 0.75f, 0.78f},
                {0.55f, 0.37f, 0.18f},
            }};

            for (u32 i = 0; i < kSlotCount; ++i) {
                const bool isToolSlot = (showHmHotbar && i < 8U);
                const BlockId bid = kHotbarBlocks[i];
                if (!isToolSlot && bid == BlockId::Air) {
                    continue;
                }
                const bool isSelected = (i == selectedIdx);
                const f32 sx = barX + kPad + static_cast<f32>(i) * (kSlotSize + kSlotGap);
                const f32 sy = barY + kPad;
                const i32 vx = static_cast<i32>(std::floor(sx + 2.0f));
                const i32 vy = static_cast<i32>(std::floor(vh - (sy + kSlotSize - 2.0f)));
                const i32 vs = static_cast<i32>(std::floor(kSlotSize - 4.0f));
                glViewport(vx, vy, vs, vs);
                glScissor(vx, vy, vs, vs);
                glClear(GL_DEPTH_BUFFER_BIT);

                const f32 spin = isSelected ? static_cast<f32>(nowSec * 1.15) : 0.0f;

                if (isToolSlot) {
                    const ToolType tool = toolForHotbarSlot(i);
                    if (tool >= ToolType::Axe && tool <= ToolType::Chisel) {
                        glm::mat4 model = glm::mat4{1.0f};
                        model = glm::translate(model, glm::vec3{0.05f, -0.58f, 0.0f});
                        model = glm::rotate(model, glm::radians(-34.0f), glm::vec3{0.0f, 0.0f, 1.0f});
                        model = glm::rotate(model, glm::radians(24.0f) + spin, glm::vec3{0.0f, 1.0f, 0.0f});
                        const f32 scale = (tool == ToolType::Chisel) ? 1.85f : 1.65f;
                        model = glm::scale(model, glm::vec3{scale});

                        if (const auto* mesh = importedTool(tool)) {
                            const glm::vec3 color{0.62f, 0.66f, 0.72f};
                            glProgramUniformMatrix4fv(entityProgram_.id(), locEntityModel_, 1, GL_FALSE, glm::value_ptr(model));
                            glProgramUniform3fv(entityProgram_.id(), locEntityColor_, 1, glm::value_ptr(color));
                            glBindVertexArray(mesh->vao.id());
                            glDrawArrays(GL_TRIANGLES, 0, static_cast<GLsizei>(mesh->vertexCount));
                        } else {
                            const auto& parts = toolMeshes_[static_cast<std::size_t>(tool) - 1U];
                            for (std::size_t p = 0; p < parts.size(); ++p) {
                                if (!parts[p].vertexCount) continue;
                                glProgramUniformMatrix4fv(entityProgram_.id(), locEntityModel_, 1, GL_FALSE, glm::value_ptr(model));
                                glProgramUniform3fv(entityProgram_.id(), locEntityColor_, 1, glm::value_ptr(kToolPartColors[p]));
                                glBindVertexArray(parts[p].vao.id());
                                glDrawArrays(GL_TRIANGLES, 0, static_cast<GLsizei>(parts[p].vertexCount));
                            }
                        }
                    } else if (tool == ToolType::CratePlacer) {
                        glm::mat4 base = glm::mat4{1.0f};
                        base = glm::rotate(base, glm::radians(24.0f), glm::vec3{1.0f, 0.0f, 0.0f});
                        base = glm::rotate(base, glm::radians(38.0f) + spin, glm::vec3{0.0f, 1.0f, 0.0f});
                        base = glm::scale(base, glm::vec3{0.88f});
                        drawCubePart(base, glm::vec3{0.58f, 0.39f, 0.21f});
                        drawCubePart(glm::scale(base, glm::vec3{1.06f, 0.16f, 1.06f}), glm::vec3{0.34f, 0.22f, 0.11f});
                        drawCubePart(glm::translate(glm::scale(base, glm::vec3{1.08f, 0.12f, 1.08f}), glm::vec3{0.0f, 3.0f, 0.0f}),
                                     glm::vec3{0.28f, 0.18f, 0.09f});
                    } else if (tool == ToolType::Waterwheel) {
                        glm::mat4 base = glm::mat4{1.0f};
                        base = glm::rotate(base, glm::radians(20.0f), glm::vec3{1.0f, 0.0f, 0.0f});
                        base = glm::rotate(base, glm::radians(-34.0f) + spin * 0.4f, glm::vec3{0.0f, 1.0f, 0.0f});
                        base = glm::rotate(base, static_cast<f32>(nowSec * (isSelected ? 1.8 : 0.7)), glm::vec3{0.0f, 0.0f, 1.0f});
                        const glm::vec3 woodDark{0.38f, 0.24f, 0.12f};
                        const glm::vec3 woodLight{0.58f, 0.38f, 0.20f};
                        const glm::vec3 iron{0.28f, 0.30f, 0.34f};
                        // Hub & axle
                        drawCubePart(glm::scale(base, glm::vec3{0.26f, 0.26f, 0.56f}), iron);
                        // 8 spokes + paddles
                        for (int k = 0; k < 8; ++k) {
                            const f32 ang = static_cast<f32>(k) * 0.78539816f;
                            const glm::mat4 spoke = glm::rotate(base, ang, glm::vec3{0.0f, 0.0f, 1.0f});
                            drawCubePart(glm::scale(spoke, glm::vec3{0.10f, 1.24f, 0.16f}), woodDark);
                            const glm::mat4 paddle = glm::translate(spoke, glm::vec3{0.0f, 0.62f, 0.0f});
                            drawCubePart(glm::scale(paddle, glm::vec3{0.32f, 0.10f, 0.44f}), woodLight);
                        }
                    } else if (tool == ToolType::MineShaft) {
                        glm::mat4 base = glm::mat4{1.0f};
                        base = glm::rotate(base, glm::radians(26.0f), glm::vec3{1.0f, 0.0f, 0.0f});
                        base = glm::rotate(base, glm::radians(38.0f) + spin, glm::vec3{0.0f, 1.0f, 0.0f});
                        base = glm::scale(base, glm::vec3{0.58f});
                        const glm::vec3 stone{0.46f, 0.48f, 0.52f};
                        const glm::vec3 dark{0.05f, 0.05f, 0.07f};
                        const glm::vec3 timber{0.44f, 0.28f, 0.15f};
                        drawCubePart(glm::scale(base, glm::vec3{1.3f, 0.16f, 1.3f}), dark);
                        drawCubePart(glm::translate(glm::scale(base, glm::vec3{1.5f, 0.38f, 0.26f}), glm::vec3{0.0f, 0.25f, -2.5f}), stone);
                        drawCubePart(glm::translate(glm::scale(base, glm::vec3{1.5f, 0.38f, 0.26f}), glm::vec3{0.0f, 0.25f,  2.5f}), stone);
                        drawCubePart(glm::translate(glm::scale(base, glm::vec3{0.26f, 0.38f, 1.0f}), glm::vec3{-2.5f, 0.25f, 0.0f}), stone);
                        drawCubePart(glm::translate(glm::scale(base, glm::vec3{0.26f, 0.38f, 1.0f}), glm::vec3{ 2.5f, 0.25f, 0.0f}), stone);
                        drawCubePart(glm::translate(glm::scale(base, glm::vec3{0.18f, 1.15f, 0.18f}), glm::vec3{-3.4f, 0.42f, -3.4f}), timber);
                        drawCubePart(glm::translate(glm::scale(base, glm::vec3{0.18f, 1.15f, 0.18f}), glm::vec3{ 3.4f, 0.42f, -3.4f}), timber);
                        drawCubePart(glm::translate(glm::scale(base, glm::vec3{1.45f, 0.18f, 0.22f}), glm::vec3{0.0f, 5.2f, -2.8f}), timber);
                    } else if (tool == ToolType::Torch) {
                        glm::mat4 base = glm::mat4{1.0f};
                        base = glm::rotate(base, glm::radians(18.0f), glm::vec3{1.0f, 0.0f, 0.0f});
                        base = glm::rotate(base, glm::radians(-22.0f), glm::vec3{0.0f, 0.0f, 1.0f});
                        base = glm::rotate(base, spin, glm::vec3{0.0f, 1.0f, 0.0f});
                        drawCubePart(glm::translate(glm::scale(base, glm::vec3{0.18f, 1.05f, 0.18f}), glm::vec3{0.0f, -0.10f, 0.0f}),
                                     glm::vec3{0.48f, 0.29f, 0.14f});
                        drawCubePart(glm::translate(glm::scale(base, glm::vec3{0.30f, 0.34f, 0.30f}), glm::vec3{0.0f, 1.75f, 0.0f}),
                                     glm::vec3{1.00f, 0.72f, 0.20f});
                    }
                } else {
                    const glm::vec3 col = hotbarSwatchColor(bid);
                    glm::mat4 base = glm::mat4{1.0f};
                    base = glm::rotate(base, glm::radians(26.0f), glm::vec3{1.0f, 0.0f, 0.0f});
                    base = glm::rotate(base, glm::radians(40.0f) + spin, glm::vec3{0.0f, 1.0f, 0.0f});
                    base = glm::scale(base, glm::vec3{0.84f});
                    if (bid == BlockId::Grass) {
                        drawCubePart(glm::translate(glm::scale(base, glm::vec3{1.0f, 0.72f, 1.0f}), glm::vec3{0.0f, -0.19f, 0.0f}),
                                     glm::vec3{0.49f, 0.35f, 0.22f});
                        drawCubePart(glm::translate(glm::scale(base, glm::vec3{1.0f, 0.28f, 1.0f}), glm::vec3{0.0f, 1.28f, 0.0f}),
                                     col);
                    } else if (isLightEmitter(bid)) {
                        drawCubePart(base, col * 1.15f);
                        drawCubePart(glm::scale(base, glm::vec3{0.55f}), glm::vec3{1.0f, 0.98f, 0.92f});
                    } else {
                        drawCubePart(base, col);
                    }
                }
            }
            glDisable(GL_SCISSOR_TEST);
            glViewport(0, 0, safeWidth, safeHeight);
        }
    }

    glEnable(GL_CULL_FACE);
    glBindVertexArray(0);
    return stats;
}

void Renderer::renderAnimationEditor(const AnimationEditor& editor, i32 width, i32 height, const std::string& number,
    std::optional<std::size_t> imported) const {
    constexpr glm::vec4 kUiBg{.02f,.02f,.03f,.78f}, kUiBorder{1,1,1,.24f};
    constexpr glm::vec4 kUiBtn{.09f,.09f,.11f,.80f}, kUiBtnHover{.22f,.22f,.25f,.92f};
    constexpr glm::vec4 kUiText{1,1,1,.96f};
    const i32 w=std::max(width,1), h=std::max(height,1);
    const auto l=animationEditorLayout(w,h);
    glViewport(0,0,w,h);
    glPolygonMode(GL_FRONT_AND_BACK, GL_FILL);
    glClearColor(.035f,.035f,.045f,1);
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
    const i32 vx=static_cast<i32>(l.viewport.x), vy=h-static_cast<i32>(l.viewport.y+l.viewport.h);
    const i32 vw=std::max(static_cast<i32>(l.viewport.w),1), vh=std::max(static_cast<i32>(l.viewport.h),1);
    glEnable(GL_SCISSOR_TEST); glScissor(vx,vy,vw,vh);
    glClearColor(.10f,.12f,.15f,1); glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
    glViewport(vx,vy,vw,vh);
    glEnable(GL_DEPTH_TEST); glEnable(GL_CULL_FACE);
    const glm::mat4 vp=editor.viewProjection(w,h);
    glUseProgram(entityProgram_.id());
    glProgramUniformMatrix4fv(entityProgram_.id(),locEntityViewProj_,1,GL_FALSE,glm::value_ptr(vp));
    const glm::vec3 eye=editor.eye(), sun{.55f,.8f,.35f}, sky{.65f,.77f,.9f};
    glProgramUniform3fv(entityProgram_.id(),locEntityCameraPos_,1,glm::value_ptr(eye));
    glProgramUniform3fv(entityProgram_.id(),locEntitySunDir_,1,glm::value_ptr(sun));
    glProgramUniform3fv(entityProgram_.id(),locEntitySkyColor_,1,glm::value_ptr(sky));
    glProgramUniform1f(entityProgram_.id(),locEntitySunIntensity_,1);
    glProgramUniform1f(entityProgram_.id(),locEntityFogStart_,100);
    glProgramUniform1f(entityProgram_.id(),locEntityFogEnd_,200);
    glProgramUniform1i(entityProgram_.id(),locEntityShadowsEnabled_,0);
    glProgramUniform3f(entityProgram_.id(),locEntityBlockLight_,0,0,0);
    glProgramUniform1f(entityProgram_.id(),locEntitySkyLight_,1);
    const auto draw=[&](const glm::mat4& model, glm::vec3 col, GLuint vao, u32 count) {
        glProgramUniformMatrix4fv(entityProgram_.id(),locEntityModel_,1,GL_FALSE,glm::value_ptr(model));
        glProgramUniform3fv(entityProgram_.id(),locEntityColor_,1,glm::value_ptr(col));
        glBindVertexArray(vao); glDrawArrays(GL_TRIANGLES,0,static_cast<GLsizei>(count));
    };
    const auto cube=[&](glm::vec3 p, glm::vec3 s, glm::vec3 col) {
        draw(glm::scale(glm::translate(glm::mat4{1},p),s),col,cubeVao_.id(),static_cast<u32>(kUnitCubeVerts.size()));
    };
    if (!editor.firstPerson()) for (i32 i=-10; i<=10; ++i) {
        const f32 f=static_cast<f32>(i)*.25f;
        cube({f,-.025f,0},{.008f,.008f,5},{.20f,.23f,.27f});
        cube({0,-.025f,f},{5,.008f,.008f},{.20f,.23f,.27f});
    }
    const auto rig=editor.previewPlayerRig();
    const auto& nodes=animationRig(AnimationTarget::PlayerIdle);
    {
        const std::size_t start=editor.firstPerson() ? 5U : 0U;
        const std::size_t end=editor.firstPerson() ? 9U : nodes.size();
        for (std::size_t i=start; i<end; ++i) {
            const auto& n=nodes[i];
            if (n.boxSize.x<=0) continue;
            const glm::mat4 m=glm::scale(glm::translate(rig[i],n.boxOffset),n.boxSize);
            setSkinNode(static_cast<i32>(i));
            draw(m,n.color,cubeVao_.id(),static_cast<u32>(kUnitCubeVerts.size()));
        }
        setSkinNode(-1);
        for (const auto& detail : playerDetails()) {
            if (editor.firstPerson() && (detail.node<5 || detail.node>8)) continue;
            draw(playerDetailModel(rig[detail.node],detail),detail.color,cubeVao_.id(),static_cast<u32>(kUnitCubeVerts.size()));
        }
    }
    if (!editor.isPlayer() && imported && *imported>=kAssetCount && *imported-kAssetCount<importedMeshes_.size()) {
        const auto& mesh=importedMeshes_[*imported-kAssetCount];
        draw(editor.previewTool(),{.55f,.58f,.62f},mesh.vao.id(),mesh.vertexCount);
    } else if (!editor.isPlayer()) {
        constexpr std::array<glm::vec3,5> colors{{{.44f,.25f,.12f},{.20f,.12f,.07f},{.39f,.45f,.49f},{.69f,.75f,.78f},{.55f,.37f,.18f}}};
        const auto& parts=toolMeshes_[static_cast<std::size_t>(editor.target())-2U];
        for (std::size_t i=0; i<parts.size(); ++i) if (parts[i].vertexCount)
            draw(editor.previewTool(),colors[i],parts[i].vao.id(),parts[i].vertexCount);
    }
    const glm::vec3 origin=editor.jointOrigin();
    const auto line=[&](glm::vec3 a, glm::vec3 b, glm::vec3 col, f32 thick) {
        const glm::vec3 delta=b-a; const f32 len=glm::length(delta);
        if (len<.0001f) return;
        const glm::vec3 dir=delta/len, up{0,1,0};
        glm::mat4 m=glm::translate(glm::mat4{1},a);
        const f32 dot=std::clamp(glm::dot(up,dir),-1.0f,1.0f);
        if (dot<-.999f) m=glm::rotate(m,glm::pi<f32>(),glm::vec3{1,0,0});
        else if (dot<.999f) m=glm::rotate(m,std::acos(dot),glm::normalize(glm::cross(up,dir)));
        m=glm::scale(m,glm::vec3{thick,len,thick});
        draw(m,col,cubeVao_.id(),static_cast<u32>(kUnitCubeVerts.size()));
    };
    constexpr std::array<glm::vec3,3> axisColors{{{.95f,.22f,.20f},{.25f,.85f,.30f},{.25f,.48f,1.0f}}};
    glDisable(GL_DEPTH_TEST);
    for (i32 axis=0; axis<3; ++axis) {
        glm::vec3 d{0}; d[axis]=.35f;
        if (editor.moving()) line(origin,origin+d,axisColors[static_cast<std::size_t>(axis)],.012f);
        else {
            for (i32 j=0;j<32;++j) {
                const auto point=[&](i32 k) {
                    const f32 a=static_cast<f32>(k)*.19634954f;
                    glm::vec3 p{0}; p[(axis+1)%3]=std::cos(a)*.35f; p[(axis+2)%3]=std::sin(a)*.35f;
                    return origin+p;
                };
                line(point(j),point(j+1),axisColors[static_cast<std::size_t>(axis)],.009f);
            }
        }
    }
    glDisable(GL_SCISSOR_TEST); glViewport(0,0,w,h); glDisable(GL_CULL_FACE);
    std::vector<TextVertex> verts;
    const auto rect=[&](UiRect r, glm::vec4 col){ appendTextQuad(verts,r.x,r.y,r.w,r.h,kFontSolidGlyph,col); };
    constexpr f32 kAnimTextScale = 1.15f;
    constexpr f32 kAnimHeaderScale = 1.25f;
    constexpr f32 kAnimBtnScale = 1.05f;
    constexpr glm::vec4 kAnimTextDim{0.76f, 0.76f, 0.78f, 0.88f};
    const auto labelScaledCol=[&](f32 x,f32 y,f32 sc,const std::string& s,glm::vec4 col) {
        appendTextString(uiFont_,verts,std::floor(x),std::floor(y),sc,s.c_str(),col);
    };
    const auto labelScaled=[&](f32 x,f32 y,f32 sc,const std::string& s) {
        labelScaledCol(x,y,sc,s,kUiText);
    };
    const auto label=[&](f32 x,f32 y,const std::string& s) {
        labelScaled(x,y,kAnimTextScale,s);
    };
    const auto labelCentered=[&](UiRect r,f32 sc,const std::string& s) {
        const f32 tw = uiFont_.textWidth(s, sc);
        const f32 textH = kUiFontLogicalSize * sc;
        labelScaled(r.x + (r.w - tw) * 0.5f, r.y + (r.h - textH) * 0.5f - 1.0f, sc, s);
    };
    rect(l.hierarchy,kUiBg); rect(l.properties,kUiBg); rect(l.timeline,kUiBg);
    for (i32 i=0;i<static_cast<i32>(kAnimationTargetCount);++i) {
        auto r=l.target(i); rect(r,static_cast<i32>(editor.target())==i ? kUiBtnHover : kUiBtn);
        labelCentered(r,kAnimBtnScale,animationName(static_cast<AnimationTarget>(i)));
    }
    rect(l.control(11),kUiBtn); labelCentered(l.control(11),kAnimBtnScale,"Menu");
    rect(l.control(12),kUiBtnHover); labelCentered(l.control(12),kAnimBtnScale,editor.firstPerson() ? "FPS" : "TPS");
    labelScaled(12,l.hierarchy.y+12,kAnimHeaderScale,"HIERARCHY");
    const auto& nodesForUi=animationRig(editor.target());
    for (i32 row=0;row<editor.jointCount();++row) {
        const auto i=static_cast<std::size_t>(editor.jointIndex(row));
        auto r=l.joint(row);
        if (static_cast<i32>(i)==editor.joint()) rect(r,kUiBtnHover);
        labelScaled(r.x+6+static_cast<f32>(nodesForUi[i].parent>=0 ? 12 : 0),r.y+4,kAnimTextScale,nodesForUi[i].name);
    }
    labelScaled(l.properties.x+14,l.properties.y+14,kAnimHeaderScale,editor.moving() ? "MOVE / LOCAL OFFSET" : "ROTATE / DEGREES");
    const auto pose=editor.pose();
    if (!pose.empty()) for (i32 i=0;i<3;++i) {
        auto r=l.field(i); rect(r,editor.activeField()==i ? kUiBtnHover : kUiBtn);
        char buf[64]{};
        const auto& v=editor.moving() ? pose[static_cast<std::size_t>(editor.joint())].translation : pose[static_cast<std::size_t>(editor.joint())].rotation;
        std::snprintf(buf,sizeof(buf),"%c  %.3f",static_cast<int>('X'+i),static_cast<double>(v[i]));
        labelScaled(r.x+10,r.y+9,kAnimTextScale,editor.activeField()==i ? number : buf);
    }
    labelScaledCol(l.properties.x+14,l.properties.y+204,kAnimBtnScale,"F: FPS / TPS",kAnimTextDim);
    labelScaledCol(l.properties.x+14,l.properties.y+230,kAnimBtnScale,editor.firstPerson() ? "Camera locked to eyes" : "RMB: orbit",kAnimTextDim);
    labelScaledCol(l.properties.x+14,l.properties.y+256,kAnimBtnScale,editor.firstPerson() ? "Shared player rig" : "MMB: pan / wheel: zoom",kAnimTextDim);
    labelScaledCol(l.properties.x+14,l.properties.y+282,kAnimBtnScale,"Drag axis to edit",kAnimTextDim);
    label(l.properties.x+14,l.properties.y+318,editor.status());
    constexpr std::array<const char*,11> labels{{"Play/Pause","Key","Delete","Move","Rotate","Save","Load","Speed","- Frame","+ Frame","Loop"}};
    for (i32 i=0;i<11;++i) {
        auto r=l.control(i);
        const bool active=(i==0 && editor.playing()) || (i==3 && editor.moving()) ||
            (i==4 && !editor.moving()) || (i==10 && editor.looping());
        rect(r,active ? kUiBtnHover : kUiBtn); labelCentered(r,kAnimBtnScale,labels[static_cast<std::size_t>(i)]);
    }
    char info[100]{};
    std::snprintf(info,sizeof(info),"Frame %.0f / %d   24 FPS   %.1fx",static_cast<double>(editor.frame()),editor.clip().frames,static_cast<double>(editor.speed()));
    label(14,l.timeline.y+54,info);
    const f32 y=l.timeline.y+106;
    rect({18,y,l.timeline.w-36,2},kUiBorder);
    for (const auto& key:editor.clip().keys) rect({l.frameX(static_cast<f32>(key.frame),editor.clip().frames)-4,y-5,8,12},kUiText);
    rect({l.frameX(editor.frame(),editor.clip().frames)-1,y-16,2,36},glm::vec4{1,.72f,.22f,1});
    glDisable(GL_DEPTH_TEST); glEnable(GL_BLEND); glBlendFunc(GL_SRC_ALPHA,GL_ONE_MINUS_SRC_ALPHA);
    if (!verts.empty()) {
        glNamedBufferSubData(textVbo_.id(),0,static_cast<GLsizeiptr>(verts.size()*sizeof(TextVertex)),verts.data());
        glUseProgram(textProgram_.id()); glProgramUniform2f(textProgram_.id(),locTextViewport_,static_cast<f32>(w),static_cast<f32>(h));
        glBindTextureUnit(0,fontTexture_.id()); glBindVertexArray(textVao_.id());
        glDrawArrays(GL_TRIANGLES,0,static_cast<GLsizei>(verts.size()));
    }
    glEnable(GL_DEPTH_TEST); glEnable(GL_CULL_FACE); glBindVertexArray(0);
}

void Renderer::renderSkinEditor(const SkinEditor& editor,i32 width,i32 height) const {
    constexpr glm::vec4 bg{.02f,.02f,.03f,.78f}, btn{.09f,.09f,.11f,.80f}, active{.22f,.22f,.25f,.92f};
    constexpr glm::vec4 white{1,1,1,.96f};
    const i32 w=std::max(width,1), h=std::max(height,1);
    const auto l=skinLayout(w,h);
    glViewport(0,0,w,h); glPolygonMode(GL_FRONT_AND_BACK,GL_FILL);
    glClearColor(.035f,.035f,.045f,1); glClear(GL_COLOR_BUFFER_BIT|GL_DEPTH_BUFFER_BIT);
    const i32 vx=static_cast<i32>(l.viewport.x), vy=h-static_cast<i32>(l.viewport.y+l.viewport.h);
    const i32 vw=std::max(static_cast<i32>(l.viewport.w),1), vh=std::max(static_cast<i32>(l.viewport.h),1);
    glEnable(GL_SCISSOR_TEST); glScissor(vx,vy,vw,vh);
    glClearColor(.10f,.12f,.15f,1); glClear(GL_COLOR_BUFFER_BIT|GL_DEPTH_BUFFER_BIT);
    glViewport(vx,vy,vw,vh); glEnable(GL_DEPTH_TEST); glEnable(GL_CULL_FACE);
    glUseProgram(entityProgram_.id());
    const auto vp=editor.viewProjection(w,h);
    const auto eye=editor.eye();
    const glm::vec3 sun{.55f,.8f,.35f}, sky{.65f,.77f,.9f};
    glProgramUniformMatrix4fv(entityProgram_.id(),locEntityViewProj_,1,GL_FALSE,glm::value_ptr(vp));
    glProgramUniform3fv(entityProgram_.id(),locEntityCameraPos_,1,glm::value_ptr(eye));
    glProgramUniform3fv(entityProgram_.id(),locEntitySunDir_,1,glm::value_ptr(sun));
    glProgramUniform3fv(entityProgram_.id(),locEntitySkyColor_,1,glm::value_ptr(sky));
    glProgramUniform1f(entityProgram_.id(),locEntitySunIntensity_,1);
    glProgramUniform1f(entityProgram_.id(),locEntityFogStart_,100);
    glProgramUniform1f(entityProgram_.id(),locEntityFogEnd_,200);
    glProgramUniform1i(entityProgram_.id(),locEntityShadowsEnabled_,0);
    glProgramUniform3f(entityProgram_.id(),locEntityBlockLight_,0,0,0);
    glProgramUniform1f(entityProgram_.id(),locEntitySkyLight_,1);
    glBindVertexArray(cubeVao_.id());
    const auto cube=[&](const glm::mat4& model,glm::vec3 color) {
        glProgramUniformMatrix4fv(entityProgram_.id(),locEntityModel_,1,GL_FALSE,glm::value_ptr(model));
        glProgramUniform3fv(entityProgram_.id(),locEntityColor_,1,glm::value_ptr(color));
        glDrawArrays(GL_TRIANGLES,0,static_cast<GLsizei>(kUnitCubeVerts.size()));
    };
    const auto rig=editor.rig();
    const auto& nodes=animationRig(AnimationTarget::PlayerIdle);
    for (std::size_t i=editor.fps() ? 5U : 0U;i<(editor.fps() ? 9U : nodes.size());++i) {
        if (nodes[i].boxSize.x<=0) continue;
        setSkinNode(static_cast<i32>(i));
        cube(glm::scale(glm::translate(rig[i],nodes[i].boxOffset),nodes[i].boxSize),nodes[i].color);
    }
    setSkinNode(-1);
    for (const auto& detail:playerDetails()) {
        if (editor.fps() && (detail.node<5 || detail.node>8)) continue;
        cube(playerDetailModel(rig[detail.node],detail),detail.color);
    }
    glDisable(GL_SCISSOR_TEST); glViewport(0,0,w,h); glDisable(GL_CULL_FACE); glDisable(GL_DEPTH_TEST);
    std::vector<TextVertex> verts;
    const auto rect=[&](UiRect r,glm::vec4 c){ appendTextQuad(verts,r.x,r.y,r.w,r.h,kFontSolidGlyph,c); };
    const auto label=[&](f32 x,f32 y,const std::string& s) { appendTextString(uiFont_,verts,x,y,1.0f,s.c_str(),white); };
    rect({0,48,170,l.viewport.h+4},bg);
    rect({l.grid.x-12,48,static_cast<f32>(w)-l.grid.x+12,l.viewport.h+4},bg);
    rect(l.timeline,bg);
    constexpr std::array<const char*,5> buttons{{"Save","Load","Reset","FPS / TPS","Menu"}};
    for (i32 i=0;i<5;++i) {
        const auto r=l.button(i); rect(r,i==3 ? active : btn); label(r.x+8,r.y+6,buttons[static_cast<std::size_t>(i)]);
    }
    label(10,48,"BODY PART");
    for (i32 i=1;i<kSkinNodes;++i) {
        const auto r=l.node(i); rect(r,i==editor.node() ? active : btn);
        label(r.x+5,r.y+2,nodes[static_cast<std::size_t>(i)].name);
    }
    constexpr std::array<const char*,6> faces{{"+X","-X","+Y","-Y","+Z","-Z"}};
    for (i32 i=0;i<6;++i) {
        const auto r=l.face(i); rect(r,editor.face()==i ? active : btn); label(r.x+3,r.y+5,faces[static_cast<std::size_t>(i)]);
    }
    const f32 cell=l.grid.w/static_cast<f32>(kSkinTile);
    for (i32 y=0;y<kSkinTile;++y) for (i32 x=0;x<kSkinTile;++x) {
        const auto p=editor.skin().composite(editor.node(),editor.face(),x,kSkinTile-1-y);
        const f32 check=((x+y)&1) ? .23f : .16f;
        const glm::vec4 col=p.a ? glm::vec4{static_cast<f32>(p.r)/255,static_cast<f32>(p.g)/255,static_cast<f32>(p.b)/255,1}
                                : glm::vec4{check,check,check,1};
        rect({l.grid.x+static_cast<f32>(x)*cell,l.grid.y+static_cast<f32>(y)*cell,cell+.1f,cell+.1f},col);
    }
    constexpr std::array<const char*,3> layers{{"Base","Clothing","Details"}};
    for (i32 i=0;i<3;++i) {
        const auto r=l.layer(i); rect(r,i==editor.layer() ? active : btn); label(r.x+6,r.y+3,layers[static_cast<std::size_t>(i)]);
    }
    label(12,l.timeline.y+8,"Palette   |   LMB paint   RMB erase");
    for (i32 i=0;i<16;++i) {
        auto r=l.swatch(i);
        if (i==editor.color()) rect({r.x-2,r.y-2,r.w+4,r.h+4},white);
        const auto p=skinPalette()[static_cast<std::size_t>(i)];
        rect(r,{static_cast<f32>(p.r)/255,static_cast<f32>(p.g)/255,static_cast<f32>(p.b)/255,1});
    }
    label(12,l.timeline.y+86,"RMB in preview: orbit  |  Wheel: zoom  |  F: FPS/TPS  |  Ctrl+S: save");
    label(450,16,editor.status());
    glEnable(GL_BLEND); glBlendFunc(GL_SRC_ALPHA,GL_ONE_MINUS_SRC_ALPHA);
    if (!verts.empty()) {
        glNamedBufferSubData(textVbo_.id(),0,static_cast<GLsizeiptr>(verts.size()*sizeof(TextVertex)),verts.data());
        glUseProgram(textProgram_.id()); glProgramUniform2f(textProgram_.id(),locTextViewport_,static_cast<f32>(w),static_cast<f32>(h));
        glBindTextureUnit(0,fontTexture_.id()); glBindVertexArray(textVao_.id());
        glDrawArrays(GL_TRIANGLES,0,static_cast<GLsizei>(verts.size()));
    }
    glEnable(GL_DEPTH_TEST); glEnable(GL_CULL_FACE); glBindVertexArray(0);
}

void Renderer::updateImportedAssets(const AssetCatalog& catalog) {
    std::vector<BuildUnitMesh> meshes;
    meshes.reserve(catalog.size()-kAssetCount);
    for (std::size_t i=kAssetCount;i<catalog.size();++i) {
        const auto* model=catalog.model(i);
        if (!model) continue;
        std::vector<EntityVertex> vertices;
        vertices.reserve(model->vertices.size());
        for (const auto& v:model->vertices) vertices.push_back({v.position,v.normal});
        BuildUnitMesh mesh;
        uploadEntityVertList(mesh.vao,mesh.vbo,mesh.vertexCount,vertices);
        meshes.push_back(std::move(mesh));
    }
    importedMeshes_=std::move(meshes);
}
const Renderer::BuildUnitMesh* Renderer::importedTool(ToolType tool) const noexcept {
    if (!assetCatalog_) return nullptr;
    const auto index=assetCatalog_->replacement(tool);
    if (!index || *index<kAssetCount || *index-kAssetCount>=importedMeshes_.size()) return nullptr;
    return &importedMeshes_[*index-kAssetCount];
}
void Renderer::renderAssetBrowser(const AssetBrowser& browser,i32 width,i32 height) const {
    const i32 w=std::max(width,1), h=std::max(height,1);
    const auto layout=assetBrowserLayout(w,h);
    constexpr glm::vec4 bg{.02f,.02f,.03f,.78f}, button{.09f,.09f,.11f,.80f};
    constexpr glm::vec4 active{.22f,.22f,.25f,.92f}, border{1,1,1,.24f}, white{1,1,1,.96f};
    constexpr std::array<glm::vec3,5> colors{{{.44f,.25f,.12f},{.20f,.12f,.07f},{.39f,.45f,.49f},{.69f,.75f,.78f},{.55f,.37f,.18f}}};
    glViewport(0,0,w,h); glPolygonMode(GL_FRONT_AND_BACK,GL_FILL);
    glClearColor(.035f,.035f,.045f,1); glClear(GL_COLOR_BUFFER_BIT|GL_DEPTH_BUFFER_BIT);
    glEnable(GL_SCISSOR_TEST); glEnable(GL_DEPTH_TEST); glEnable(GL_CULL_FACE);
    glUseProgram(entityProgram_.id());
    const glm::vec3 sun{.55f,.8f,.35f}, sky{.65f,.77f,.9f};
    glProgramUniform3fv(entityProgram_.id(),locEntitySunDir_,1,glm::value_ptr(sun));
    glProgramUniform3fv(entityProgram_.id(),locEntitySkyColor_,1,glm::value_ptr(sky));
    glProgramUniform1f(entityProgram_.id(),locEntitySunIntensity_,1);
    glProgramUniform1f(entityProgram_.id(),locEntityFogStart_,100);
    glProgramUniform1f(entityProgram_.id(),locEntityFogEnd_,200);
    glProgramUniform1i(entityProgram_.id(),locEntityShadowsEnabled_,0);
    glProgramUniform3f(entityProgram_.id(),locEntityBlockLight_,0,0,0);
    glProgramUniform1f(entityProgram_.id(),locEntitySkyLight_,1);
    const auto draw=[&](const glm::mat4& model,glm::vec3 color,GLuint vao,u32 count) {
        glProgramUniformMatrix4fv(entityProgram_.id(),locEntityModel_,1,GL_FALSE,glm::value_ptr(model));
        glProgramUniform3fv(entityProgram_.id(),locEntityColor_,1,glm::value_ptr(color));
        glBindVertexArray(vao); glDrawArrays(GL_TRIANGLES,0,static_cast<GLsizei>(count));
    };
    const auto cube=[&](const glm::mat4& m,glm::vec3 c) {
        draw(m,c,cubeVao_.id(),static_cast<u32>(kUnitCubeVerts.size()));
    };
    const auto tool=[&](std::size_t index,const glm::mat4& m) {
        const auto& parts=toolMeshes_[index];
        for (std::size_t j=0;j<parts.size();++j) if (parts[j].vertexCount)
            draw(m,colors[j],parts[j].vao.id(),parts[j].vertexCount);
    };
    const auto crate=[&](const glm::mat4& m) {
        cube(glm::scale(m,{.92f,.92f,.92f}),{.58f,.40f,.22f});
    };
    const auto imported=[&](std::size_t index,const glm::mat4& m) {
        if (index<kAssetCount || index-kAssetCount>=importedMeshes_.size()) return;
        const auto& mesh=importedMeshes_[index-kAssetCount];
        draw(m,{.55f,.58f,.62f},mesh.vao.id(),mesh.vertexCount);
    };
    const auto viewport=[&](UiRect r,glm::vec3 eye,const glm::mat4& view) {
        const i32 x=std::clamp(static_cast<i32>(r.x),0,w-1);
        const i32 y=std::clamp(h-static_cast<i32>(r.y+r.h),0,h-1);
        const i32 rw=std::clamp(static_cast<i32>(r.w),1,w-x), rh=std::clamp(static_cast<i32>(r.h),1,h-y);
        glScissor(x,y,rw,rh); glViewport(x,y,rw,rh);
        glClearColor(.085f,.09f,.105f,1); glClear(GL_COLOR_BUFFER_BIT|GL_DEPTH_BUFFER_BIT);
        const auto proj=glm::perspective(glm::radians(55.0f),static_cast<f32>(rw)/static_cast<f32>(rh),.05f,100.0f);
        const auto vp=proj*view;
        glProgramUniformMatrix4fv(entityProgram_.id(),locEntityViewProj_,1,GL_FALSE,glm::value_ptr(vp));
        glProgramUniform3fv(entityProgram_.id(),locEntityCameraPos_,1,glm::value_ptr(eye));
        setSkinNode(-1);
    };
    for (std::size_t slot=0;slot<6 && browser.page()*6+slot<browser.catalog().size();++slot) {
        const auto i=browser.page()*6+slot;
        auto r=layout.card(static_cast<i32>(slot)); r.h=std::max(1.0f,r.h-24);
        const glm::vec3 eye{1.1f,.6f,2.0f};
        viewport(r,eye,glm::lookAt(eye,glm::vec3{0},glm::vec3{0,1,0}));
        if (i<4) tool(i,glm::translate(glm::mat4{1},{-.06f,-.44f,0}));
        else if (i==4) crate(glm::mat4{1});
        else imported(i,glm::translate(glm::mat4{1},{0,-.35f,0}));
    }
    const auto selected=browser.selected();
    if (browser.fps() && selected!=4) {
        viewport(layout.preview,{0,0,0},glm::mat4{1});
    } else {
        const auto eye=browser.eye();
        viewport(layout.preview,eye,glm::lookAt(eye,glm::vec3{0,.9f,0},glm::vec3{0,1,0}));
    }
    if (selected==4) {
        crate(glm::translate(glm::mat4{1},{0,.9f,0}));
    } else {
        const f32 t=browser.time();
        const f32 action=browser.catalog().binding(selected).profile==AssetProfile::None ? 0.0f : 1.0f;
        const auto pose=playerAnimationPose(animations_,0,0,t*6.2831853f,action,t,0);
        const auto rig=browser.fps() ? firstPersonArms(pose) : evaluateRig(AnimationTarget::PlayerIdle,pose);
        const auto& nodes=animationRig(AnimationTarget::PlayerIdle);
        for (std::size_t i=0;i<nodes.size();++i) {
            if (nodes[i].boxSize.x<=0 || (browser.fps() && (i<5 || i>8))) continue;
            setSkinNode(static_cast<i32>(i));
            cube(glm::scale(glm::translate(rig[i],nodes[i].boxOffset),nodes[i].boxSize),nodes[i].color);
        }
        setSkinNode(-1);
        for (const auto& d:playerDetails()) {
            if (browser.fps() && (d.node<5 || d.node>8)) continue;
            cube(playerDetailModel(rig[d.node],d),d.color);
        }
        auto grip=toolGrip(rig);
        const auto target=profileTarget(browser.catalog().binding(selected).profile);
        if (target!=AnimationTarget::Count && animations_ && animations_->get(target)) {
            const auto& clip=*animations_->get(target);
            grip*=evaluateRig(target,sampleAnimation(clip,t*24,true))[0];
        }
        if (selected<4) tool(selected,grip);
        else imported(selected,grip);
    }
    glDisable(GL_SCISSOR_TEST); glViewport(0,0,w,h);
    glDisable(GL_DEPTH_TEST); glDisable(GL_CULL_FACE);
    std::vector<TextVertex> verts;
    const auto rect=[&](UiRect r,glm::vec4 c){ appendTextQuad(verts,r.x,r.y,r.w,r.h,kFontSolidGlyph,c); };
    const auto label=[&](f32 x,f32 y,const std::string& s) { appendTextString(uiFont_,verts,x,y,1.0f,s.c_str(),white); };
    rect({0,0,static_cast<f32>(w),50},bg); rect(layout.settings,bg);
    constexpr std::array<const char*,14> labels{{"Save","Load","Menu","FPS / TPS","Play / Pause","-","+","-","+","Edit animation","Import","<",">","Use in game"}};
    for (i32 i=0;i<14;++i) {
        const auto r=layout.button(i); rect(r,button);
        label(r.x+5,r.y+std::max(2.0f,(r.h-18)*.5f),i==4 ? (browser.playing() ? "Pause" : "Play") : labels[static_cast<std::size_t>(i)]);
    }
    for (std::size_t slot=0;slot<6 && browser.page()*6+slot<browser.catalog().size();++slot) {
        const auto i=browser.page()*6+slot;
        const auto r=layout.card(static_cast<i32>(slot));
        rect({r.x,r.y+r.h-24,r.w,24},i==selected ? active : bg);
        if (i==selected) {
            rect({r.x,r.y,r.w,2},border); rect({r.x,r.y,2,r.h},border);
            rect({r.x+r.w-2,r.y,2,r.h},border);
        }
        label(r.x+5,r.y+r.h-21,browser.catalog().name(i));
    }
    const auto b=browser.catalog().binding(selected);
    label(layout.settings.x+8,layout.settings.y+layout.settings.h*.12f,
          std::string("Type: ")+assetTypeName(b.type));
    label(layout.settings.x+8,layout.settings.y+layout.settings.h*.58f,
          std::string("Profile: ")+assetProfileName(b.profile));
    label(layout.settings.x+8,layout.settings.y+layout.settings.h-18,
          std::string(browser.usingInGame() ? "Active game model" : "Asset settings")+
          "  |  Page "+std::to_string(browser.page()+1)+" / "+std::to_string((browser.catalog().size()+5)/6));
    label(12,static_cast<f32>(h)-30,"RMB drag: orbit   |   Wheel: zoom   |   F: view   |   Ctrl+S: save");
    label(std::max(12.0f,static_cast<f32>(w)*.68f),static_cast<f32>(h)-30,browser.status());
    glEnable(GL_BLEND); glBlendFunc(GL_SRC_ALPHA,GL_ONE_MINUS_SRC_ALPHA);
    if (!verts.empty()) {
        glNamedBufferSubData(textVbo_.id(),0,static_cast<GLsizeiptr>(verts.size()*sizeof(TextVertex)),verts.data());
        glUseProgram(textProgram_.id()); glProgramUniform2f(textProgram_.id(),locTextViewport_,static_cast<f32>(w),static_cast<f32>(h));
        glBindTextureUnit(0,fontTexture_.id()); glBindVertexArray(textVao_.id());
        glDrawArrays(GL_TRIANGLES,0,static_cast<GLsizei>(verts.size()));
    }
    glEnable(GL_DEPTH_TEST); glEnable(GL_CULL_FACE); glBindVertexArray(0);
}

void Renderer::renderIsoMapPreview(const IsoMapView& view, i32 width, i32 height) const {
    if (view.tiles == nullptr) {
        return;
    }
    const i32 w = std::max(width, 1);
    const i32 h = std::max(height, 1);
    const f32 fw = static_cast<f32>(w);
    const f32 fh = static_cast<f32>(h);

    glDisable(GL_DEPTH_TEST);
    glDisable(GL_CULL_FACE);
    glEnable(GL_BLEND);
    glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);

    std::vector<TextVertex> verts;
    verts.reserve(kMaxTextVerts);
    auto flushVerts = [&]() {
        if (verts.empty()) {
            return;
        }
        glNamedBufferSubData(
            textVbo_.id(), 0,
            static_cast<GLsizeiptr>(verts.size() * sizeof(TextVertex)),
            verts.data());
        glUseProgram(textProgram_.id());
        glProgramUniform2f(textProgram_.id(), locTextViewport_, fw, fh);
        glBindTextureUnit(0, fontTexture_.id());
        glBindVertexArray(textVao_.id());
        glDrawArrays(GL_TRIANGLES, 0, static_cast<GLsizei>(verts.size()));
        verts.clear();
    };

    const i32 gxSolid = (kUiFontSolidCell % kUiFontAtlasColumns) * kUiFontCellWidth;
    const i32 gySolid = (kUiFontSolidCell / kUiFontAtlasColumns) * kUiFontCellHeight;
    const glm::vec2 solidUv{
        static_cast<f32>(gxSolid + 4) / static_cast<f32>(kUiFontAtlasWidth),
        static_cast<f32>(gySolid + 4) / static_cast<f32>(kUiFontAtlasHeight),
    };
    auto pushTri = [&](glm::vec2 a, glm::vec2 b, glm::vec2 c, const glm::vec4& col) {
        if (verts.size() + 3 > kMaxTextVerts) {
            flushVerts();
        }
        verts.push_back(TextVertex{a, solidUv, col});
        verts.push_back(TextVertex{b, solidUv, col});
        verts.push_back(TextVertex{c, solidUv, col});
    };
    auto pushRect = [&](f32 x, f32 y, f32 rw, f32 rh, const glm::vec4& col) {
        if (verts.size() + 6 > kMaxTextVerts) {
            flushVerts();
        }
        appendTextQuad(verts, x, y, rw, rh, kFontSolidGlyph, col);
    };

    // Unified monochrome frame (AGENTS.md standard)
    const f32 pad = 28.0f;
    const f32 px = pad;
    const f32 py = pad;
    const f32 pw = fw - pad * 2.0f;
    const f32 ph = fh - pad * 2.0f;
    const glm::vec4 bg{0.02f, 0.02f, 0.03f, 0.88f};
    const glm::vec4 border{1.0f, 1.0f, 1.0f, 0.24f};
    pushRect(px, py, pw, ph, bg);
    pushRect(px, py, pw, 1.5f, border);
    pushRect(px, py + ph - 1.5f, pw, 1.5f, border);
    pushRect(px, py, 1.5f, ph, border);
    pushRect(px + pw - 1.5f, py, 1.5f, ph, border);

    // Clip to inner preview frame using scissor
    const f32 headerH = 42.0f;
    const f32 footerH = 30.0f;
    const i32 scX = static_cast<i32>(px + 2.0f);
    const i32 scY = static_cast<i32>(fh - (py + ph - footerH));
    const i32 scW = std::max(1, static_cast<i32>(pw - 4.0f));
    const i32 scH = std::max(1, static_cast<i32>(ph - headerH - footerH));
    flushVerts();

    glEnable(GL_SCISSOR_TEST);
    glScissor(scX, scY, scW, scH);

    const f32 cx = fw * 0.5f;
    const f32 cy = fh * 0.54f;
    const f32 span = static_cast<f32>(std::max(8, view.gridRadius * 2 + 1));
    const f32 tileW = std::clamp((pw * 0.78f) / span, 6.0f, 28.0f);
    const f32 tileH = tileW * 0.50f;
    const f32 elevScale = tileW * 0.14f;

    auto isoColor = [&](const IsoMapTile& t) noexcept -> glm::vec3 {
        const f32 rel = t.height - view.seaLevel;
        glm::vec3 col{};
        if (rel < -3.5f) {
            col = {0.09f, 0.28f, 0.50f}; // Deep ocean
        } else if (rel < 0.0f) {
            col = {0.16f, 0.48f, 0.68f}; // Shallow water
        } else if (rel < 1.3f) {
            col = {0.76f, 0.70f, 0.50f}; // Beach sand
        } else if (rel > 22.0f) {
            col = {0.88f, 0.90f, 0.93f}; // Snow peak
        } else if (rel > 14.5f) {
            col = {0.44f, 0.46f, 0.48f}; // Mountain rock
        } else {
            switch (t.biome) {
                case BiomeId::Ocean:         col = {0.14f, 0.42f, 0.64f}; break;
                case BiomeId::Beach:         col = {0.76f, 0.70f, 0.50f}; break;
                case BiomeId::Desert:        col = {0.82f, 0.70f, 0.44f}; break;
                case BiomeId::Savanna:       col = {0.68f, 0.62f, 0.28f}; break;
                case BiomeId::Swamp:         col = {0.22f, 0.36f, 0.20f}; break;
                case BiomeId::SnowyTundra:   col = {0.74f, 0.80f, 0.84f}; break;
                case BiomeId::Taiga:         col = {0.20f, 0.40f, 0.32f}; break;
                case BiomeId::BirchGrove:    col = {0.38f, 0.64f, 0.28f}; break;
                case BiomeId::AutumnForest:  col = {0.64f, 0.48f, 0.20f}; break;
                case BiomeId::RedwoodForest: col = {0.14f, 0.36f, 0.20f}; break;
                case BiomeId::Alpine:        col = {0.56f, 0.59f, 0.62f}; break;
                case BiomeId::Forest:        col = {0.18f, 0.48f, 0.22f}; break;
                case BiomeId::Plains:        col = {0.34f, 0.64f, 0.26f}; break;
            }
            const f32 elevBoost = std::clamp(rel / 22.0f, 0.0f, 1.0f);
            col = glm::mix(col, glm::vec3{0.58f, 0.62f, 0.50f}, elevBoost * 0.22f);
        }
        return glm::clamp(col * t.shade, glm::vec3{0.0f}, glm::vec3{1.0f});
    };

    // Build fast grid lookup so neighboring samples stitch into a smooth continuous terrain mesh
    const i32 rMax = view.gridRadius;
    const i32 side = rMax * 2 + 1;
    std::vector<i32> gridIndex(static_cast<std::size_t>(side * side), -1);
    for (std::size_t i = 0; i < view.tiles->size(); ++i) {
        const IsoMapTile& t = (*view.tiles)[i];
        const i32 ix = t.gx + rMax;
        const i32 iz = t.gz + rMax;
        if (ix >= 0 && ix < side && iz >= 0 && iz < side) {
            gridIndex[static_cast<std::size_t>(ix + iz * side)] = static_cast<i32>(i);
        }
    }
    auto vertexAt = [&](i32 ix, i32 iz) noexcept -> const IsoMapTile* {
        if (ix < 0 || ix >= side || iz < 0 || iz >= side) {
            return nullptr;
        }
        const i32 idx = gridIndex[static_cast<std::size_t>(ix + iz * side)];
        return (idx >= 0) ? &(*view.tiles)[static_cast<std::size_t>(idx)] : nullptr;
    };
    auto projectPt = [&](const IsoMapTile& t) noexcept -> glm::vec2 {
        const f32 fx = static_cast<f32>(t.gx);
        const f32 fz = static_cast<f32>(t.gz);
        const f32 sx = cx + (fx - fz) * (tileW * 0.5f);
        const f32 relH = std::max(-4.5f, t.height - view.seaLevel);
        const f32 sy = cy + (fx + fz) * (tileH * 0.5f) - relH * elevScale;
        return glm::vec2{sx, sy};
    };

    // Draw smooth continuous isometric terrain surface back-to-front (painter's order by ix + iz)
    for (i32 sum = 0; sum <= (side - 2) * 2; ++sum) {
        for (i32 ix = 0; ix < side - 1; ++ix) {
            const i32 iz = sum - ix;
            if (iz < 0 || iz >= side - 1) {
                continue;
            }
            const IsoMapTile* t00 = vertexAt(ix, iz);
            const IsoMapTile* t10 = vertexAt(ix + 1, iz);
            const IsoMapTile* t11 = vertexAt(ix + 1, iz + 1);
            const IsoMapTile* t01 = vertexAt(ix, iz + 1);
            if (!t00 || !t10 || !t11 || !t01) {
                continue;
            }
            const glm::vec2 p00 = projectPt(*t00);
            const glm::vec2 p10 = projectPt(*t10);
            const glm::vec2 p11 = projectPt(*t11);
            const glm::vec2 p01 = projectPt(*t01);

            const glm::vec3 c00 = isoColor(*t00);
            const glm::vec3 c10 = isoColor(*t10);
            const glm::vec3 c11 = isoColor(*t11);
            const glm::vec3 c01 = isoColor(*t01);
            const glm::vec4 qColA{(c00 + c10 + c11) / 3.0f, 1.0f};
            const glm::vec4 qColB{(c00 + c11 + c01) / 3.0f, 1.0f};

            pushTri(p00, p10, p11, qColA);
            pushTri(p00, p11, p01, qColB);
        }
    }

    // Player marker (crisp white diamond over center/player coordinate)
    {
        const f32 pgx = (view.playerX - view.centerX) / std::max(1.0f, view.cellStepMeters);
        const f32 pgz = (view.playerZ - view.centerZ) / std::max(1.0f, view.cellStepMeters);
        const f32 psx = cx + (pgx - pgz) * (tileW * 0.5f);
        const f32 psy = cy + (pgx + pgz) * (tileH * 0.5f) - 18.0f;
        const f32 mr = 7.0f;
        pushTri({psx, psy - mr}, {psx + mr, psy}, {psx, psy + mr}, {1.0f, 1.0f, 1.0f, 0.98f});
        pushTri({psx, psy - mr}, {psx, psy + mr}, {psx - mr, psy}, {1.0f, 1.0f, 1.0f, 0.98f});
        pushRect(psx - 1.0f, psy + mr - 1.0f, 2.0f, 14.0f, {1.0f, 1.0f, 1.0f, 0.75f});
    }

    flushVerts();
    glDisable(GL_SCISSOR_TEST);

    // Header & footer text
    const i32 pct = (view.totalTiles > 0)
        ? std::clamp(static_cast<i32>(100.0f * static_cast<f32>(view.loadedTiles) / static_cast<f32>(view.totalTiles)), 0, 100)
        : 100;
    char title[128]{};
    std::snprintf(title, sizeof(title),
                  "ISOMETRIC HEIGHTMAP PREVIEW  |  Center (%.0f, %.0f)  |  Scale %.0fm/tile  |  Loaded %d/%d (%d%%)",
                  view.centerX, view.centerZ, view.cellStepMeters, view.loadedTiles, view.totalTiles, pct);
    appendTextString(uiFont_, verts, px + 14.0f, py + 13.0f, 1.0f, title, {1.0f, 1.0f, 1.0f, 0.96f});
    appendTextString(uiFont_, verts, px + 14.0f, py + ph - 21.0f, 0.88f,
                     "WASD / Arrows: Pan   |   Wheel: Zoom   |   [<] / [,]: Close   |   ESC: Close",
                     {0.76f, 0.76f, 0.78f, 0.88f});
    flushVerts();

    glEnable(GL_DEPTH_TEST);
    glEnable(GL_CULL_FACE);
    glBindVertexArray(0);
}

void Renderer::uploadPlanetDemTexture(const EarthDemSource& dem) {
    if (!dem.hasDemData() || dem.rawSamples().empty()) {
        planetDemUploaded_ = false;
        return;
    }
    gl::Texture tex = gl::createTexture(GL_TEXTURE_2D);
    glTextureStorage2D(tex.id(), 1, GL_R16, dem.width(), dem.height());
    glPixelStorei(GL_UNPACK_ALIGNMENT, 2);
    glTextureSubImage2D(
        tex.id(), 0, 0, 0,
        dem.width(), dem.height(),
        GL_RED, GL_UNSIGNED_SHORT,
        dem.rawSamples().data());
    glPixelStorei(GL_UNPACK_ALIGNMENT, 4);
    glTextureParameteri(tex.id(), GL_TEXTURE_MIN_FILTER, GL_LINEAR);
    glTextureParameteri(tex.id(), GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    glTextureParameteri(tex.id(), GL_TEXTURE_WRAP_S, GL_REPEAT);
    glTextureParameteri(tex.id(), GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
    planetDemTex_ = std::move(tex);
    planetDemMinElev_ = static_cast<f32>(dem.minElevMeters());
    planetDemMaxElev_ = static_cast<f32>(dem.maxElevMeters());
    planetDemUploaded_ = true;
}

void Renderer::uploadPlanetHiDemTile(const Etopo15sTile& tile) {
    if (tile.samples.empty()) {
        planetHiDemUploaded_ = false;
        return;
    }
    if (planetHiDemUploaded_ && planetHiDemUploadedGen_ == tile.generation) {
        return;
    }
    if (planetHiDemTex_.id() == 0U) {
        gl::Texture tex = gl::createTexture(GL_TEXTURE_2D);
        glTextureStorage2D(tex.id(), 1, GL_R16, Etopo15sTile::kWidth, Etopo15sTile::kHeight);
        glTextureParameteri(tex.id(), GL_TEXTURE_MIN_FILTER, GL_LINEAR);
        glTextureParameteri(tex.id(), GL_TEXTURE_MAG_FILTER, GL_LINEAR);
        glTextureParameteri(tex.id(), GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
        glTextureParameteri(tex.id(), GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
        planetHiDemTex_ = std::move(tex);
    }
    glPixelStorei(GL_UNPACK_ALIGNMENT, 2);
    glTextureSubImage2D(
        planetHiDemTex_.id(), 0, 0, 0,
        Etopo15sTile::kWidth, Etopo15sTile::kHeight,
        GL_RED, GL_UNSIGNED_SHORT,
        tile.samples.data());
    glPixelStorei(GL_UNPACK_ALIGNMENT, 4);

    constexpr f64 kDeg = kPi64 / 180.0;
    planetHiDemBounds_ = glm::vec4{
        static_cast<f32>(static_cast<f64>(tile.lonMinDeg) * kDeg),
        static_cast<f32>(static_cast<f64>(tile.latMaxDeg - 15) * kDeg),
        static_cast<f32>(static_cast<f64>(tile.lonMinDeg + 15) * kDeg),
        static_cast<f32>(static_cast<f64>(tile.latMaxDeg) * kDeg),
    };
    planetHiDemUploadedGen_ = tile.generation;
    planetHiDemUploaded_ = true;
}

void Renderer::clearPlanetHiDemTile() noexcept {
    planetHiDemUploaded_ = false;
    planetHiDemUploadedGen_ = 0U;
}

void Renderer::renderPlanetOrbit(
    const TerrainChunkGpuMesh& planetMesh,
    const glm::mat4& viewProj,
    const glm::vec3& planetCenterRel,
    const glm::vec3& cameraRelPos,
    const glm::vec3& sunDir,
    const PlanetOrbitHud& hud,
    i32 width,
    i32 height,
    const PlanetSurfaceOverlay* surfaceOverlay) const {
    const i32 w = std::max(width, 1);
    const i32 h = std::max(height, 1);
    const f32 fw = static_cast<f32>(w);
    const f32 fh = static_cast<f32>(h);

    glViewport(0, 0, w, h);
    // Deep orbital space backdrop transitioning cleanly into sky-blue atmosphere near ground
    const f32 atmoFade = std::clamp(static_cast<f32>(1.0 - hud.altitudeKm / 120.0), 0.0f, 1.0f);
    glClearColor(
        0.01f + 0.34f * atmoFade,
        0.015f + 0.56f * atmoFade,
        0.03f + 0.84f * atmoFade,
        1.0f);
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);

    glEnable(GL_DEPTH_TEST);
    glDepthFunc(GL_LESS);
    glDisable(GL_CULL_FACE);
    glPolygonMode(GL_FRONT_AND_BACK, hud.wireframe ? GL_LINE : GL_FILL);

    glUseProgram(planetProgram_.id());
    glProgramUniformMatrix4fv(planetProgram_.id(), locPlanetViewProj_, 1, GL_FALSE, glm::value_ptr(viewProj));
    glProgramUniform3fv(planetProgram_.id(), locPlanetOffset_, 1, glm::value_ptr(planetCenterRel));
    glProgramUniform3fv(planetProgram_.id(), locPlanetCameraRelPos_, 1, glm::value_ptr(cameraRelPos));
    glProgramUniform3fv(planetProgram_.id(), locPlanetSunDir_, 1, glm::value_ptr(sunDir));
    glProgramUniform1i(planetProgram_.id(), locPlanetWireframe_, hud.wireframe ? 1 : 0);
    const bool useDemTex = planetDemUploaded_ && planetDemTex_.id() != 0U;
    if (locPlanetHasDemTex_ >= 0) {
        glProgramUniform1i(planetProgram_.id(), locPlanetHasDemTex_, useDemTex ? 1 : 0);
    }
    if (locPlanetAltitudeKm_ >= 0) {
        glProgramUniform1f(planetProgram_.id(), locPlanetAltitudeKm_, static_cast<f32>(hud.altitudeKm));
    }
    if (locPlanetDemMinElev_ >= 0) {
        glProgramUniform1f(planetProgram_.id(), locPlanetDemMinElev_, planetDemMinElev_);
    }
    if (locPlanetDemMaxElev_ >= 0) {
        glProgramUniform1f(planetProgram_.id(), locPlanetDemMaxElev_, planetDemMaxElev_);
    }
    const bool hideCore = surfaceOverlay != nullptr && surfaceOverlay->patchAlpha >= 0.99f;
    if (locPlanetPatchActive_ >= 0) {
        glProgramUniform1i(planetProgram_.id(), locPlanetPatchActive_, hideCore ? 1 : 0);
    }
    if (locPlanetPatchCenterRel_ >= 0 && surfaceOverlay != nullptr) {
        glProgramUniform3fv(planetProgram_.id(), locPlanetPatchCenterRel_, 1, glm::value_ptr(surfaceOverlay->patchOffsetRel));
    }
    if (locPlanetCoreHideRadius_ >= 0 && surfaceOverlay != nullptr) {
        glProgramUniform1f(planetProgram_.id(), locPlanetCoreHideRadius_, std::max(0.0f, surfaceOverlay->coreHalfExtentM - 4.0f));
    }
    if (useDemTex) {
        glBindTextureUnit(0, planetDemTex_.id());
    }
    const bool useHiDem = planetHiDemUploaded_ && planetHiDemTex_.id() != 0U;
    if (locPlanetHasHiDemTex_ >= 0) {
        glProgramUniform1i(planetProgram_.id(), locPlanetHasHiDemTex_, useHiDem ? 1 : 0);
    }
    if (locPlanetHiDemBounds_ >= 0 && useHiDem) {
        glProgramUniform4fv(planetProgram_.id(), locPlanetHiDemBounds_, 1, glm::value_ptr(planetHiDemBounds_));
    }
    if (useHiDem) {
        glBindTextureUnit(1, planetHiDemTex_.id());
    }

    // Watertight planet surface pass (per-pixel DEM coastlines + bathymetry when DEM texture is bound!)
    if (!planetMesh.terrain.empty()) {
        glDisable(GL_BLEND);
        glProgramUniform1i(planetProgram_.id(), locPlanetIsWaterPass_, 0);
        glBindVertexArray(planetMesh.terrain.vao.id());
        glDrawElements(GL_TRIANGLES, static_cast<GLsizei>(planetMesh.terrain.indexCount), GL_UNSIGNED_INT, nullptr);
    }

    // Legacy spherical sea-level water shell pass only when no GPU DEM texture is uploaded
    if (!useDemTex && !planetMesh.water.empty()) {
        glEnable(GL_BLEND);
        glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
        glProgramUniform1i(planetProgram_.id(), locPlanetIsWaterPass_, 1);
        glBindVertexArray(planetMesh.water.vao.id());
        glDrawElements(GL_TRIANGLES, static_cast<GLsizei>(planetMesh.water.indexCount), GL_UNSIGNED_INT, nullptr);
    }

    // Seamless < 2.2 km Real 3D Surface Nets Voxel Terrain + curved outer skirt
    if (surfaceOverlay != nullptr && surfaceOverlay->patchAlpha > 0.01f) {
        glEnable(GL_BLEND);
        glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
        glDepthFunc(GL_LEQUAL);
        glUseProgram(planetSurfaceProgram_.id());
        glProgramUniformMatrix4fv(planetSurfaceProgram_.id(), locPSurfViewProj_, 1, GL_FALSE, glm::value_ptr(viewProj));
        glProgramUniform3fv(planetSurfaceProgram_.id(), locPSurfPatchOffset_, 1, glm::value_ptr(surfaceOverlay->patchOffsetRel));
        glProgramUniform3fv(planetSurfaceProgram_.id(), locPSurfPlanetCenter_, 1, glm::value_ptr(planetCenterRel));
        glProgramUniform3fv(planetSurfaceProgram_.id(), locPSurfCameraRelPos_, 1, glm::value_ptr(cameraRelPos));
        glProgramUniform3fv(planetSurfaceProgram_.id(), locPSurfSunDir_, 1, glm::value_ptr(sunDir));
        glProgramUniform1f(planetSurfaceProgram_.id(), locPSurfPatchAlpha_, surfaceOverlay->patchAlpha);
        glProgramUniform1f(planetSurfaceProgram_.id(), locPSurfSkirtRadius_, surfaceOverlay->skirtRadiusM);
        if (locPSurfCoreHalfExtent_ >= 0) {
            glProgramUniform1f(planetSurfaceProgram_.id(), locPSurfCoreHalfExtent_, surfaceOverlay->coreHalfExtentM);
        }
        glProgramUniform1f(planetSurfaceProgram_.id(), locPSurfTimeSec_, surfaceOverlay->timeSec);
        glProgramUniform1i(planetSurfaceProgram_.id(), locPSurfWireframe_, hud.wireframe ? 1 : 0);

        // Seamless curved outer DEM + micro-relief skirt ring
        if (surfaceOverlay->skirtMesh != nullptr && !surfaceOverlay->skirtMesh->terrain.empty()) {
            glProgramUniform1i(planetSurfaceProgram_.id(), locPSurfIsWaterPass_, 0);
            glBindVertexArray(surfaceOverlay->skirtMesh->terrain.vao.id());
            glDrawElements(
                GL_TRIANGLES,
                static_cast<GLsizei>(surfaceOverlay->skirtMesh->terrain.indexCount),
                GL_UNSIGNED_INT,
                nullptr);
        }
        // Real 1m 3D Surface Nets voxel core (overhangs, caves, strata)
        if (surfaceOverlay->voxelMesh != nullptr && !surfaceOverlay->voxelMesh->terrain.empty()) {
            if (surfaceOverlay->patchAlpha >= 0.99f) {
                glDisable(GL_BLEND);
            } else {
                glEnable(GL_BLEND);
            }
            glProgramUniform1i(planetSurfaceProgram_.id(), locPSurfIsWaterPass_, 0);
            glBindVertexArray(surfaceOverlay->voxelMesh->terrain.vao.id());
            glDrawElements(
                GL_TRIANGLES,
                static_cast<GLsizei>(surfaceOverlay->voxelMesh->terrain.indexCount),
                GL_UNSIGNED_INT,
                nullptr);
        }
        // Sea-level water surface clipped to underwater voxel columns
        if (surfaceOverlay->voxelMesh != nullptr && !surfaceOverlay->voxelMesh->water.empty()) {
            glEnable(GL_BLEND);
            glProgramUniform1i(planetSurfaceProgram_.id(), locPSurfIsWaterPass_, 1);
            glBindVertexArray(surfaceOverlay->voxelMesh->water.vao.id());
            glDrawElements(
                GL_TRIANGLES,
                static_cast<GLsizei>(surfaceOverlay->voxelMesh->water.indexCount),
                GL_UNSIGNED_INT,
                nullptr);
        }
        glDepthFunc(GL_LESS);
    }

    glPolygonMode(GL_FRONT_AND_BACK, GL_FILL);
    glBindVertexArray(0);

    // Unified monochrome HUD overlay (AGENTS.md §6)
    glDisable(GL_DEPTH_TEST);
    glEnable(GL_BLEND);
    glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);

    std::vector<TextVertex> verts;
    verts.reserve(1280);
    const glm::vec4 bg{0.02f, 0.02f, 0.03f, 0.78f};
    const glm::vec4 border{1.0f, 1.0f, 1.0f, 0.24f};
    const glm::vec4 textPrimary{1.0f, 1.0f, 1.0f, 0.96f};
    const glm::vec4 textMuted{0.76f, 0.76f, 0.78f, 0.88f};

    auto pushBox = [&](f32 x, f32 y, f32 bw, f32 bh) {
        appendTextQuad(verts, x, y, bw, bh, kFontSolidGlyph, bg);
        appendTextQuad(verts, x, y, bw, 1.0f, kFontSolidGlyph, border);
        appendTextQuad(verts, x, y + bh - 1.0f, bw, 1.0f, kFontSolidGlyph, border);
        appendTextQuad(verts, x, y, 1.0f, bh, kFontSolidGlyph, border);
        appendTextQuad(verts, x + bw - 1.0f, y, 1.0f, bh, kFontSolidGlyph, border);
    };

    const char* modeLabel = hud.grounded
        ? "GROUNDED - SURFACE NETS VOXELS"
        : (hud.surfaceNetsActive
            ? "SURFACE NETS + ETOPO2v2c DEM"
            : (hud.usingDem ? "16-bit ETOPO2v2c DEM" : "3D Procedural"));
    char line1[192]{};
    if (hud.hiDemTileKey != nullptr && hud.hiDemTileCount > 0U) {
        std::snprintf(
            line1, sizeof(line1),
            "EARTH PREVIEW  R=6,371 km  [%s | 15s:%s (%zu/288)]",
            modeLabel, hud.hiDemTileKey, hud.hiDemTileCount);
    } else {
        std::snprintf(line1, sizeof(line1), "EARTH PREVIEW  R=6,371 km  [%s]", modeLabel);
    }
    char line2[160]{};
    if (hud.altitudeKm < 10.0) {
        std::snprintf(
            line2, sizeof(line2),
            "ALT: %.0f m   |   GND: %+.0f m   |   LAT: %+.4f  LON: %+.4f",
            hud.altitudeKm * 1000.0, hud.groundElevM, hud.latDeg, hud.lonDeg);
    } else {
        std::snprintf(
            line2, sizeof(line2),
            "ALT: %.1f km   |   GND: %+.0f m   |   LAT: %+.2f  LON: %+.2f",
            hud.altitudeKm, hud.groundElevM, hud.latDeg, hud.lonDeg);
    }
    char line3[160]{};
    std::snprintf(
        line3, sizeof(line3),
        "TILT: %.0f deg   |   HDG: %.0f deg   |   LOD: %zu (d%d)   |   Tris: %u   |   Wire: %s",
        hud.tiltDeg, hud.headingDeg, hud.leafCount, hud.maxDepth, hud.triangles, hud.wireframe ? "ON" : "OFF");

    pushBox(18.0f, 18.0f, 680.0f, 88.0f);
    appendTextString(uiFont_, verts, 30.0f, 30.0f, 1.25f, line1, textPrimary);
    appendTextString(uiFont_, verts, 30.0f, 56.0f, 1.12f, line2, textPrimary);
    appendTextString(uiFont_, verts, 30.0f, 80.0f, 1.02f, line3, textMuted);

    // Subtle center reticle (solid crosshair when grounded, soft ring guide in Google Earth view)
    const f32 cx = std::floor(fw * 0.5f);
    const f32 cy = std::floor(fh * 0.5f);
    const glm::vec4 retCol{1.0f, 1.0f, 1.0f, hud.grounded ? 0.85f : 0.42f};
    appendTextQuad(verts, cx - 7.0f, cy - 0.5f, 5.0f, 1.0f, kFontSolidGlyph, retCol);
    appendTextQuad(verts, cx + 2.0f, cy - 0.5f, 5.0f, 1.0f, kFontSolidGlyph, retCol);
    appendTextQuad(verts, cx - 0.5f, cy - 7.0f, 1.0f, 5.0f, kFontSolidGlyph, retCol);
    appendTextQuad(verts, cx - 0.5f, cy + 2.0f, 1.0f, 5.0f, kFontSolidGlyph, retCol);

    // Prompt pill when close enough to land directly on real Surface Nets terrain
    if (hud.canLand && !hud.grounded) {
        const f32 pillW = 310.0f;
        pushBox((fw - pillW) * 0.5f, fh - 86.0f, pillW, 30.0f);
        appendTextString(
            uiFont_, verts,
            (fw - pillW) * 0.5f + 16.0f, fh - 78.0f, 1.10f,
            "[ENTER]  LAND & WALK ON TERRAIN",
            textPrimary);
    }

    const char* footer = hud.grounded
        ? "WASD: Walk  |  Shift: Sprint  |  Space: Jump  |  Mouse: Look  |  X: Wire  |  ENTER/ESC: Lift Off"
        : "LMB/WASD: Pan  |  RMB: Tilt  |  Wheel: Zoom  |  1:Inthanon 2:Fuji 3:Everest 4:Alps 5:Bangkok  |  ESC: Back";
    const f32 footerW = 940.0f;
    pushBox((fw - footerW) * 0.5f, fh - 46.0f, footerW, 30.0f);
    appendTextString(
        uiFont_, verts,
        (fw - footerW) * 0.5f + 16.0f, fh - 38.0f, 1.02f,
        footer,
        textPrimary);

    if (!verts.empty()) {
        glNamedBufferSubData(
            textVbo_.id(), 0,
            static_cast<GLsizeiptr>(verts.size() * sizeof(TextVertex)),
            verts.data());
        glUseProgram(textProgram_.id());
        glProgramUniform2f(textProgram_.id(), locTextViewport_, fw, fh);
        glBindTextureUnit(0, fontTexture_.id());
        glBindVertexArray(textVao_.id());
        glDrawArrays(GL_TRIANGLES, 0, static_cast<GLsizei>(verts.size()));
    }

    glEnable(GL_DEPTH_TEST);
    glEnable(GL_CULL_FACE);
    glBindVertexArray(0);
}

void Renderer::updatePlayerSkin(const PlayerSkin& skin) {
    const auto pixels=skin.atlas();
    glTextureSubImage2D(playerSkinTexture_.id(),0,0,0,kSkinWidth,kSkinHeight,GL_RGBA,GL_UNSIGNED_BYTE,pixels.data());
}
void Renderer::setSkinNode(i32 node) const {
    glProgramUniform1i(entityProgram_.id(),locUsePlayerSkin_,node>=0 ? 1 : 0);
    if (node>=0) {
        glBindTextureUnit(3,playerSkinTexture_.id());
        glProgramUniform1i(entityProgram_.id(),locSkinNode_,node);
    }
}

} // namespace voxel
