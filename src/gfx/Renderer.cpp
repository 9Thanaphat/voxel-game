#include "gfx/Renderer.hpp"
#include "gfx/Frustum.hpp"
#include "gfx/Shader.hpp"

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

    mesh.vertices.reserve(20U);
    mesh.indices.reserve(30U);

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
    const f32 unit = scale * (static_cast<f32>(kFontGlyphSize) / static_cast<f32>(kUiFontRasterHeight));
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
            case BuildPieceType::Floor: return {0.57f, 0.58f, 0.60f};
            case BuildPieceType::Wall:  return {0.49f, 0.51f, 0.54f};
            case BuildPieceType::Ramp:  return {0.54f, 0.55f, 0.58f};
            case BuildPieceType::Roof:  return {0.44f, 0.46f, 0.49f};
        }
        return {0.52f, 0.53f, 0.56f};
    }
    if (material == BuildMaterial::Dirt) {
        switch (type) {
            case BuildPieceType::Floor: return {0.48f, 0.34f, 0.21f};
            case BuildPieceType::Wall:  return {0.42f, 0.29f, 0.18f};
            case BuildPieceType::Ramp:  return {0.52f, 0.37f, 0.23f};
            case BuildPieceType::Roof:  return {0.38f, 0.26f, 0.16f};
        }
        return {0.45f, 0.32f, 0.20f};
    }
    switch (type) {
        case BuildPieceType::Floor: return {0.66f, 0.46f, 0.27f};
        case BuildPieceType::Wall:  return {0.58f, 0.39f, 0.22f};
        case BuildPieceType::Ramp:  return {0.72f, 0.51f, 0.30f};
        case BuildPieceType::Roof:  return {0.50f, 0.32f, 0.19f};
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
          shaderDir / "shadow_tree.frag")) {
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
        for (GLuint col = 0U; col < 4U; ++col) {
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
    const SpringSettingsUi* springSettingsUi) const {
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
        const bool inShadowRange = (distSq < 95.0f * 95.0f);
        if (!inShadowRange && !frustum.intersectsAabb(aabbMin, aabbMax)) {
            continue;
        }

        const LightChannels lc = unpackLight(tree.light);
        const glm::vec4 lightVec{
            lightLevelToFloat(lc.r),
            lightLevelToFloat(lc.g),
            lightLevelToFloat(lc.b),
            lightLevelToFloat(lc.sky),
        };
        const bool pine = (tree.species == TreeSpecies::Pine);
        const f32 speciesLayer = pine ? 1.0f : 0.0f;

        for (const TreeBranchSegment& branch : skeleton.branches) {
            const glm::vec3 start = glm::vec3(model * glm::vec4(branch.start, 1.0f));
            const glm::vec3 end = glm::vec3(model * glm::vec4(branch.end, 1.0f));
            glm::vec3 bark{0.40f, 0.27f, 0.16f};
            if (pine) {
                bark = glm::vec3{0.32f, 0.22f, 0.14f};
            }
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
            });
        }

        const glm::vec3 foliageTint =
            pine ? glm::vec3{0.78f, 0.94f, 0.88f} : glm::vec3{0.92f, 0.98f, 0.82f};
        for (const TreeFoliageCluster& cluster : skeleton.foliage) {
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
                    tree.growth,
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
    const u32 branchCount = uploadTreeInstances(branchMesh_, branchInstances_);
    const u32 foliageCount = uploadTreeInstances(foliageMesh_, foliageInstances_);

    // ---------------- Pass 0: Directional Sun Shadow Map ----------------
    const bool shadowsEnabled = (daylight.sunIntensity >= 0.1f);
    glm::mat4 lightSpace{1.0f};
    const auto chunkView = registry.view<const ChunkTag, const ChunkGpuMesh>();
    const auto terrainView = registry.view<const TerrainChunkTag, const TerrainChunkGpuMesh>();

    if (shadowsEnabled) {
        constexpr f32 kShadowHalfExtent = 78.0f;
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

        // Heightmap Overworld terrain chunks into shadow map
        if (terrainView.begin() != terrainView.end()) {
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

    // ---------------- Pass 1A: Valheim-style Overworld Heightmap chunks ----------------
    if (terrainView.begin() != terrainView.end()) {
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
            const auto pose=playerAnimationPose(animations_, playerController->walkPhase, playerController->walkBlend,
                playerController->actionPhase, playerController->actionBlend, static_cast<f32>(nowSec), camTransform.pitchDeg);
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
            if (held >= ToolType::Axe && held <= ToolType::Chisel) {
                glm::mat4 grip = root * toolGrip(rig);
                const auto profile = assetCatalog_ ? assetCatalog_->profileFor(held) :
                    static_cast<AssetProfile>(static_cast<u8>(held));
                const auto target = profileTarget(profile);
                if (target != AnimationTarget::Count && animations_ && animations_->get(target)) {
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
            boundEntityShader = true;
        }

        // ---------------- Pass 1.54: Colony NPC Capsules + Storage Crates (Overworld only) ----------------
        if (colony != nullptr && colony->initialized() && (hotbarHud == nullptr || hotbarHud->isHeightmap)) {
            const auto colonistView = registry.view<const ColonistTag, const MobBody>();
            if (capsuleVertCount_ > 0U) {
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
                glBindVertexArray(capsuleVao_.id());
                boundEntityShader = true;

                const glm::vec3 zeroLight{0.0f};
                for (const auto [entity, tag, mob] : colonistView.each()) {
                    const NpcRecord* npc = colony->findNpc(tag.npcId);
                    if (!npc) {
                        continue;
                    }
                    const glm::vec3 pos = mob.body.position;
                    if (!frustum.intersectsAabb(pos - glm::vec3{0.6f, 0.0f, 0.6f}, pos + glm::vec3{0.6f, 2.0f, 0.6f})) {
                        continue;
                    }
                    const f32 capHeight = 1.65f;
                    glm::mat4 model = glm::translate(glm::mat4{1.0f}, pos);
                    model = glm::scale(model, glm::vec3{1.15f, capHeight, 1.15f});
                    const glm::vec3 col = npcRoleColor(npc->role);
                    glProgramUniformMatrix4fv(
                        entityProgram_.id(), locEntityModel_, 1, GL_FALSE, glm::value_ptr(model));
                    glProgramUniform3fv(entityProgram_.id(), locEntityColor_, 1, glm::value_ptr(col));
                    glProgramUniform3fv(
                        entityProgram_.id(), locEntityBlockLight_, 1, glm::value_ptr(zeroLight));
                    glProgramUniform1f(entityProgram_.id(), locEntitySkyLight_, 1.0f);
                    glDrawArrays(GL_TRIANGLES, 0, static_cast<GLsizei>(capsuleVertCount_));
                    stats.trianglesDrawn += capsuleVertCount_ / 3U;

                    projectLabel(
                        pos + glm::vec3{0.0f, capHeight + 0.42f, 0.0f},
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
            const glm::vec3 bobPos = drop.position + glm::vec3{
                0.0f,
                0.18f + std::sin(static_cast<f32>(nowSec) * 3.2f + drop.bobPhase) * 0.08f,
                0.0f,
            };
            if (!frustum.intersectsAabb(bobPos - glm::vec3{0.35f}, bobPos + glm::vec3{0.35f})) {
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
            glm::mat4 model = glm::translate(glm::mat4{1.0f}, bobPos);
            model = glm::rotate(
                model,
                static_cast<f32>(nowSec) * 1.9f + drop.bobPhase,
                glm::vec3{0.0f, 1.0f, 0.0f});
            model = glm::scale(model, glm::vec3{0.32f, 0.32f, 0.56f});

            const LightChannels lc = unpackLight(drop.light);
            const glm::vec3 blockLight{
                lightLevelToFloat(lc.r),
                lightLevelToFloat(lc.g),
                lightLevelToFloat(lc.b),
            };
            const f32 skyLight = lightLevelToFloat(lc.sky);
            glProgramUniformMatrix4fv(
                entityProgram_.id(), locEntityModel_, 1, GL_FALSE, glm::value_ptr(model));
            const glm::vec3 col = hotbarSwatchColor(drop.block);
            glProgramUniform3fv(entityProgram_.id(), locEntityColor_, 1, glm::value_ptr(col));
            glProgramUniform3fv(
                entityProgram_.id(), locEntityBlockLight_, 1, glm::value_ptr(blockLight));
            glProgramUniform1f(entityProgram_.id(), locEntitySkyLight_, skyLight);

            glDrawArrays(GL_TRIANGLES, 0, static_cast<GLsizei>(kUnitCubeVerts.size()));
            stats.trianglesDrawn += static_cast<u32>(kUnitCubeVerts.size() / 3U);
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
            const glm::vec3 col = buildPieceColor(data.key.type, data.material);
            glProgramUniformMatrix4fv(
                entityProgram_.id(), locEntityModel_, 1, GL_FALSE, glm::value_ptr(model));
            glProgramUniform3fv(entityProgram_.id(), locEntityColor_, 1, glm::value_ptr(col));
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
        }
        if (boundEntityShader) {
            glBindVertexArray(cubeVao_.id());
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

        // ---------------- Pass 1.59: water spring markers ----------------
        const auto springTerrainView = registry.view<const TerrainChunkTag>();
        for (const auto [entity, tTag] : springTerrainView.each()) {
            if (tTag.springHeads.empty()) {
                continue;
            }
            for (const glm::vec3& spPos : tTag.springHeads) {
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

            glEnable(GL_CULL_FACE);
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
        glProgramUniformMatrix4fv(
            terrainProgram_.id(), locTerrainLightSpace_, 1, GL_FALSE, glm::value_ptr(lightSpace));
        glProgramUniform1i(terrainProgram_.id(), locTerrainShadowsEnabled_, shadowsEnabled ? 1 : 0);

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
            playerController->actionPhase,playerController->actionBlend,static_cast<f32>(nowSec),camTransform.pitchDeg);
        const auto arms=firstPersonArms(pose);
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
        const ToolType tool=toolForHotbarSlot(playerController->hotbarIndex);
        if (tool>=ToolType::Axe && tool<=ToolType::Chisel) {
            const auto profile=assetCatalog_ ? assetCatalog_->profileFor(tool) :
                static_cast<AssetProfile>(static_cast<u8>(tool));
            const auto target=profileTarget(profile);
            glm::mat4 grip=toolGrip(arms);
            if (target != AnimationTarget::Count && animations_ && animations_->get(target)) {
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
        }
        glDepthRange(0,1);
    }

    // -------------------------------------------------------------------------
    // Overlays: 3D targeted block wireframe + soft brush ring + 2D center crosshair
    // -------------------------------------------------------------------------
    glPolygonMode(GL_FRONT_AND_BACK, GL_FILL);
    glDisable(GL_CULL_FACE); // Overlay geometry is double-sided
    glUseProgram(overlayProgram_.id());

    if (brushRing.has_value() && brushRingVertCount_ > 0U) {
        glm::mat4 model = glm::translate(glm::mat4{1.0f}, brushRing->center);
        model = glm::scale(model, glm::vec3{brushRing->radius, 1.0f, brushRing->radius});
        const glm::mat4 mvp = viewProj * model;
        const glm::vec4 ringColor{brushRing->color, 0.85f};
        glProgramUniformMatrix4fv(
            overlayProgram_.id(), locOverlayMvp_, 1, GL_FALSE, glm::value_ptr(mvp));
        glProgramUniform4fv(overlayProgram_.id(), locOverlayColor_, 1, glm::value_ptr(ringColor));
        glBindVertexArray(brushRingVao_.id());
        glDrawArrays(GL_TRIANGLES, 0, static_cast<GLsizei>(brushRingVertCount_));
    }

    if (buildGhost.has_value()) {
        const auto typeIdx = static_cast<std::size_t>(buildGhost->piece.key.type);
        if (typeIdx < buildMeshes_.size() && buildMeshes_[typeIdx].vertexCount > 0U) {
            glm::mat4 model = glm::translate(glm::mat4{1.0f}, buildGhost->piece.worldCenter);
            model = glm::rotate(model, buildGhost->piece.yawRad, glm::vec3{0.0f, 1.0f, 0.0f});
            const glm::mat4 mvp = viewProj * model;
            const glm::vec4 ghostColor = buildGhost->valid
                ? glm::vec4{0.20f, 0.72f, 1.00f, 0.45f}
                : glm::vec4{0.96f, 0.24f, 0.22f, 0.48f};
            glDepthMask(GL_FALSE);
            glProgramUniformMatrix4fv(
                overlayProgram_.id(), locOverlayMvp_, 1, GL_FALSE, glm::value_ptr(mvp));
            glProgramUniform4fv(overlayProgram_.id(), locOverlayColor_, 1, glm::value_ptr(ghostColor));
            glBindVertexArray(buildMeshes_[typeIdx].vao.id());
            glDrawArrays(GL_TRIANGLES, 0, static_cast<GLsizei>(buildMeshes_[typeIdx].vertexCount));
            glDepthMask(GL_TRUE);
        }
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

                // Tool hotbar (1:Axe, 2:Pickaxe, 3:Shovel, 4:Chisel, 5:Box) in Heightmap Overworld
                const bool showHmHotbar = (hotbarHud != nullptr && hotbarHud->isHeightmap);
                if (showHmHotbar && i < 5U) {
                    const ToolType tool = toolForHotbarSlot(i);
                    glm::vec4 badgeCol{0.18f, 0.18f, 0.20f, 0.88f};
                    if (tool == ToolType::Axe) {
                        badgeCol = glm::vec4{0.34f, 0.24f, 0.14f, 0.92f};
                    } else if (tool == ToolType::Pickaxe) {
                        badgeCol = glm::vec4{0.26f, 0.30f, 0.36f, 0.92f};
                    } else if (tool == ToolType::Shovel) {
                        badgeCol = glm::vec4{0.30f, 0.24f, 0.18f, 0.92f};
                    } else if (tool == ToolType::CratePlacer) {
                        badgeCol = glm::vec4{0.38f, 0.28f, 0.16f, 0.92f};
                    }
                    appendTextQuad(
                        uiVerts, sx + 7.0f, sy + 12.0f, kSlotSize - 14.0f, 18.0f,
                        kFontSolidGlyph, badgeCol);
                    appendTextString(uiFont_,
                        uiVerts, sx + 10.0f, sy + 17.0f, 1.0f,
                        toolShortName(tool), glm::vec4{1.0f, 1.0f, 1.0f, 0.96f});
                    if (tool == ToolType::Chisel) {
                        char szBuf[8]{};
                        std::snprintf(szBuf, sizeof(szBuf), "%dx", hotbarHud->chiselSizeIndex + 1);
                        appendTextString(uiFont_,
                            uiVerts, sx + kSlotSize - 19.0f, sy + kSlotSize - 11.0f, 1.0f,
                            szBuf, glm::vec4{1.0f, 1.0f, 1.0f, 0.96f});
                    } else if (tool == ToolType::Shovel) {
                        appendTextString(uiFont_,
                            uiVerts, sx + kSlotSize - 24.0f, sy + kSlotSize - 11.0f, 0.95f,
                            hotbarHud->shovelFlattenMode ? "FLT" : "DIG",
                            glm::vec4{1.0f, 1.0f, 1.0f, 0.92f});
                    }
                } else {
                    const BlockId bid = kHotbarBlocks[i];
                    if (bid != BlockId::Air) {
                        const glm::vec3 col = hotbarSwatchColor(bid);
                        constexpr f32 kIconSize = 24.0f;
                        const f32 ix = sx + (kSlotSize - kIconSize) * 0.5f;
                        const f32 iy = sy + (kSlotSize - kIconSize) * 0.5f + 2.0f;

                        if (bid == BlockId::Grass) {
                            appendTextQuad(
                                uiVerts, ix, iy, kIconSize, kIconSize, kFontSolidGlyph,
                                glm::vec4{0.49f, 0.35f, 0.22f, 1.0f});
                            appendTextQuad(
                                uiVerts, ix, iy, kIconSize, 8.0f, kFontSolidGlyph,
                                glm::vec4{col, 1.0f});
                        } else {
                            appendTextQuad(
                                uiVerts, ix, iy, kIconSize, kIconSize, kFontSolidGlyph,
                                glm::vec4{col, 1.0f});
                            if (isLightEmitter(bid)) {
                                appendTextQuad(
                                    uiVerts, ix + 6.0f, iy + 6.0f, 12.0f, 12.0f, kFontSolidGlyph,
                                    glm::vec4{1.0f, 0.98f, 0.92f, 0.85f});
                            } else {
                                appendTextQuad(
                                    uiVerts, ix, iy + kIconSize - 6.0f, kIconSize, 6.0f, kFontSolidGlyph,
                                    glm::vec4{col * 0.72f, 1.0f});
                            }
                        }
                    }
                }

                // Key label ("1".."9", "0") at top-left of slot
                const char keyChar = (i < 9U) ? static_cast<char>('1' + i) : '0';
                const std::string_view keyLabel(&keyChar, 1);
                appendTextString(uiFont_,
                    uiVerts,
                    sx + 3.0f,
                    sy + 3.0f,
                    1.0f,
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

    // 4. Player Materials Bag Panel (repurposed from CraftUi, toggled via [C])
    if (renderWorldScene && craftUi != nullptr && craftUi->isOpen() && hotbarHud != nullptr && !menuOpen && !loadingOpen) {
        constexpr f32 kPanelW = 340.0f;
        constexpr f32 kPanelH = 266.0f;
        const f32 px = std::floor((vw - kPanelW) * 0.5f);
        const f32 py = std::floor((vh - kPanelH) * 0.5f);
        const UiRect closeRect = CraftUi::computeResourcesCloseRect(safeWidth, safeHeight);

        appendTextQuad(uiVerts, px - 1.0f, py - 1.0f, kPanelW + 2.0f, kPanelH + 2.0f, kFontSolidGlyph, kUiBorder);
        appendTextQuad(uiVerts, px, py, kPanelW, kPanelH, kFontSolidGlyph, kUiBg);
        appendTextString(uiFont_, uiVerts, px + 16.0f, py + 15.0f, 1.75f, "RESOURCES [C]", kUiText);

        appendTextQuad(uiVerts, closeRect.x, closeRect.y, closeRect.w, closeRect.h,
                       kFontSolidGlyph, craftUi->hoveredClose() ? kUiBtnHover : kUiBtn);
        appendTextString(uiFont_, uiVerts, closeRect.x + 7.0f, closeRect.y + 5.0f, 1.5f, "X", kUiText);

        constexpr std::array<ResourceId, 6> kList = {{
            ResourceId::Wood,
            ResourceId::Stone,
            ResourceId::Dirt,
            ResourceId::CopperOre,
            ResourceId::IronOre,
            ResourceId::Food,
        }};
        for (std::size_t i = 0; i < kList.size(); ++i) {
            const f32 ry = py + 54.0f + static_cast<f32>(i) * 32.0f;
            appendTextQuad(uiVerts, px + 16.0f, ry, kPanelW - 32.0f, 26.0f, kFontSolidGlyph, kUiBtn);
            char rBuf[64]{};
            std::snprintf(rBuf, sizeof(rBuf), "%-14s  x%d",
                          resourceName(kList[i]), hotbarHud->materials.get(kList[i]));
            appendTextString(uiFont_, uiVerts, px + 26.0f, ry + 8.0f, 1.35f, rBuf, kUiText);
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

        constexpr std::array<const char*, 4> kPieceLabels = {{"FLOOR", "WALL", "RAMP", "ROOF"}};
        for (std::size_t i = 0; i < 4U; ++i) {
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
    const auto label=[&](f32 x,f32 y,const std::string& s) {
        appendTextString(uiFont_,verts,x,y,1.0f,s.c_str(),kUiText);
    };
    rect(l.hierarchy,kUiBg); rect(l.properties,kUiBg); rect(l.timeline,kUiBg);
    for (i32 i=0;i<static_cast<i32>(kAnimationTargetCount);++i) {
        auto r=l.target(i); rect(r,static_cast<i32>(editor.target())==i ? kUiBtnHover : kUiBtn);
        label(r.x+5,r.y+8,animationName(static_cast<AnimationTarget>(i)));
    }
    rect(l.control(11),kUiBtn); label(l.control(11).x+12,16,"Menu");
    rect(l.control(12),kUiBtnHover); label(l.control(12).x+8,16,editor.firstPerson() ? "FPS" : "TPS");
    label(10,l.hierarchy.y+10,"HIERARCHY");
    const auto& nodesForUi=animationRig(editor.target());
    for (i32 row=0;row<editor.jointCount();++row) {
        const auto i=static_cast<std::size_t>(editor.jointIndex(row));
        auto r=l.joint(row);
        if (static_cast<i32>(i)==editor.joint()) rect(r,kUiBtnHover);
        label(r.x+6+static_cast<f32>(nodesForUi[i].parent>=0 ? 10 : 0),r.y+2,nodesForUi[i].name);
    }
    label(l.properties.x+12,l.properties.y+12,editor.moving() ? "MOVE / LOCAL OFFSET" : "ROTATE / DEGREES");
    const auto pose=editor.pose();
    if (!pose.empty()) for (i32 i=0;i<3;++i) {
        auto r=l.field(i); rect(r,editor.activeField()==i ? kUiBtnHover : kUiBtn);
        char buf[64]{};
        const auto& v=editor.moving() ? pose[static_cast<std::size_t>(editor.joint())].translation : pose[static_cast<std::size_t>(editor.joint())].rotation;
        std::snprintf(buf,sizeof(buf),"%c  %.3f",static_cast<int>('X'+i),static_cast<double>(v[i]));
        label(r.x+8,r.y+5,editor.activeField()==i ? number : buf);
    }
    label(l.properties.x+12,l.properties.y+180,"F: FPS / TPS");
    label(l.properties.x+12,l.properties.y+202,editor.firstPerson() ? "Camera locked to eyes" : "RMB: orbit");
    label(l.properties.x+12,l.properties.y+224,editor.firstPerson() ? "Shared player rig" : "MMB: pan / wheel: zoom");
    label(l.properties.x+12,l.properties.y+246,"Drag axis to edit");
    label(l.properties.x+12,l.properties.y+278,editor.status());
    constexpr std::array<const char*,11> labels{{"Play/Pause","Key","Delete","Move","Rotate","Save","Load","Speed","- Frame","+ Frame","Loop"}};
    for (i32 i=0;i<11;++i) {
        auto r=l.control(i);
        const bool active=(i==0 && editor.playing()) || (i==3 && editor.moving()) ||
            (i==4 && !editor.moving()) || (i==10 && editor.looping());
        rect(r,active ? kUiBtnHover : kUiBtn); label(r.x+4,r.y+5,labels[static_cast<std::size_t>(i)]);
    }
    char info[100]{};
    std::snprintf(info,sizeof(info),"Frame %.0f / %d   24 FPS   %.1fx",static_cast<double>(editor.frame()),editor.clip().frames,static_cast<double>(editor.speed()));
    label(12,l.timeline.y+42,info);
    const f32 y=l.timeline.y+94;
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
