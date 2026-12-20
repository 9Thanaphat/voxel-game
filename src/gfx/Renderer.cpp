#include "gfx/Renderer.hpp"
#include "gfx/BitmapFont.hpp"
#include "gfx/Frustum.hpp"
#include "gfx/Shader.hpp"

#include <glm/gtc/constants.hpp>
#include <glm/gtc/matrix_transform.hpp>
#include <glm/gtc/type_ptr.hpp>

#include <algorithm>
#include <array>
#include <stdexcept>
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

    const i32 gx = glyph % kFontAtlasCols;
    const i32 gy = glyph / kFontAtlasCols;
    const f32 u0 = static_cast<f32>(gx * kFontGlyphSize) / static_cast<f32>(kFontAtlasWidth);
    const f32 v0 = static_cast<f32>(gy * kFontGlyphSize) / static_cast<f32>(kFontAtlasHeight);
    const f32 u1 = static_cast<f32>((gx + 1) * kFontGlyphSize) / static_cast<f32>(kFontAtlasWidth);
    const f32 v1 = static_cast<f32>((gy + 1) * kFontGlyphSize) / static_cast<f32>(kFontAtlasHeight);

    verts.push_back(TextVertex{{x, y}, {u0, v0}, color});
    verts.push_back(TextVertex{{x + w, y}, {u1, v0}, color});
    verts.push_back(TextVertex{{x + w, y + h}, {u1, v1}, color});
    verts.push_back(TextVertex{{x + w, y + h}, {u1, v1}, color});
    verts.push_back(TextVertex{{x, y + h}, {u0, v1}, color});
    verts.push_back(TextVertex{{x, y}, {u0, v0}, color});
}

void appendTextString(
    std::vector<TextVertex>& verts,
    f32 x,
    f32 y,
    f32 scale,
    std::string_view text,
    const glm::vec4& color) {
    const f32 glyphPx = static_cast<f32>(kFontGlyphSize) * scale;
    const glm::vec4 shadowColor{0.0f, 0.0f, 0.0f, color.a * 0.75f};

    f32 cursorX = x;
    for (const char ch : text) {
        const auto uch = static_cast<unsigned char>(ch);
        if (uch >= 32U && uch <= 126U) {
            if (uch != 32U) {
                appendTextQuad(verts, cursorX + scale, y + scale, glyphPx, glyphPx, uch, shadowColor);
                appendTextQuad(verts, cursorX, y, glyphPx, glyphPx, uch, color);
            }
            cursorX += glyphPx;
        }
    }
}

[[nodiscard]] glm::vec3 hotbarSwatchColor(BlockId id) noexcept {
    switch (id) {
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
        case BlockId::Air:        return {0.0f, 0.0f, 0.0f};
    }
    return {1.0f, 0.0f, 1.0f};
}

struct EntityVertex {
    glm::vec3 pos;
    glm::vec3 normal;
};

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

Renderer::Renderer(const std::filesystem::path& shaderDir)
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
      lodProgram_(gl::loadShaderProgram(
          shaderDir / "lod.vert",
          shaderDir / "lod.frag")) {
    locViewProj_ = glGetUniformLocation(voxelProgram_.id(), "u_ViewProj");
    locChunkOrigin_ = glGetUniformLocation(voxelProgram_.id(), "u_ChunkOrigin");
    locCameraPos_ = glGetUniformLocation(voxelProgram_.id(), "u_CameraPos");
    locSkyColor_ = glGetUniformLocation(voxelProgram_.id(), "u_SkyColor");
    locSunDir_ = glGetUniformLocation(voxelProgram_.id(), "u_SunDir");
    locSunIntensity_ = glGetUniformLocation(voxelProgram_.id(), "u_SunIntensity");
    locFogStart_ = glGetUniformLocation(voxelProgram_.id(), "u_FogStart");
    locFogEnd_ = glGetUniformLocation(voxelProgram_.id(), "u_FogEnd");
    locAlpha_ = glGetUniformLocation(voxelProgram_.id(), "u_Alpha");

    if (locViewProj_ < 0 || locChunkOrigin_ < 0 || locCameraPos_ < 0 || locSkyColor_ < 0 ||
        locSunDir_ < 0 || locSunIntensity_ < 0 || locFogStart_ < 0 || locFogEnd_ < 0 ||
        locAlpha_ < 0) {
        throw std::runtime_error("Missing required uniform in voxel shader program");
    }

    locLodViewProj_ = glGetUniformLocation(lodProgram_.id(), "u_ViewProj");
    locLodCameraPos_ = glGetUniformLocation(lodProgram_.id(), "u_CameraPos");
    locLodSkyColor_ = glGetUniformLocation(lodProgram_.id(), "u_SkyColor");
    locLodSunDir_ = glGetUniformLocation(lodProgram_.id(), "u_SunDir");
    locLodSunIntensity_ = glGetUniformLocation(lodProgram_.id(), "u_SunIntensity");
    locLodFogStart_ = glGetUniformLocation(lodProgram_.id(), "u_FogStart");
    locLodFogEnd_ = glGetUniformLocation(lodProgram_.id(), "u_FogEnd");
    locLodMaskOrigin_ = glGetUniformLocation(lodProgram_.id(), "u_MaskOriginChunk");
    locLodMaskSize_ = glGetUniformLocation(lodProgram_.id(), "u_MaskSize");
    if (locLodViewProj_ < 0 || locLodCameraPos_ < 0 || locLodSkyColor_ < 0 ||
        locLodSunDir_ < 0 || locLodSunIntensity_ < 0 || locLodFogStart_ < 0 ||
        locLodFogEnd_ < 0 || locLodMaskOrigin_ < 0 || locLodMaskSize_ < 0) {
        throw std::runtime_error("Missing required uniform in lod shader program");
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
    locEntityCameraPos_ = glGetUniformLocation(entityProgram_.id(), "u_CameraPos");
    locEntitySkyColor_ = glGetUniformLocation(entityProgram_.id(), "u_SkyColor");
    locEntitySunDir_ = glGetUniformLocation(entityProgram_.id(), "u_SunDir");
    locEntitySunIntensity_ = glGetUniformLocation(entityProgram_.id(), "u_SunIntensity");
    locEntityFogStart_ = glGetUniformLocation(entityProgram_.id(), "u_FogStart");
    locEntityFogEnd_ = glGetUniformLocation(entityProgram_.id(), "u_FogEnd");
    locEntityBlockLight_ = glGetUniformLocation(entityProgram_.id(), "u_BlockLight");
    locEntitySkyLight_ = glGetUniformLocation(entityProgram_.id(), "u_SkyLight");
    if (locEntityViewProj_ < 0 || locEntityModel_ < 0 || locEntityColor_ < 0 ||
        locEntityCameraPos_ < 0 || locEntitySkyColor_ < 0 || locEntitySunDir_ < 0 ||
        locEntitySunIntensity_ < 0 || locEntityFogStart_ < 0 || locEntityFogEnd_ < 0 ||
        locEntityBlockLight_ < 0 || locEntitySkyLight_ < 0) {
        throw std::runtime_error("Missing required uniform in entity shader program");
    }

    const std::vector<glm::vec3> boxTris = buildSelectionBoxTris();
    uploadOverlayMesh(boxVao_, boxVbo_, boxTris.data(), boxTris.size());
    uploadOverlayMesh(crosshairVao_, crosshairVbo_, kCrosshairTris.data(), kCrosshairTris.size());
    uploadOverlayMesh(arrowVao_, arrowVbo_, kArrowTris.data(), kArrowTris.size());
    uploadMapQuadMesh(mapQuadVao_, mapQuadVbo_);
    uploadEntityCubeMesh(cubeVao_, cubeVbo_);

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

    // Embedded 8x8 bitmap font atlas (GL_R8, crisp GL_NEAREST)
    const std::vector<u8> fontPixels = buildFontAtlasR8();
    fontTexture_ = gl::createTexture(GL_TEXTURE_2D);
    glTextureStorage2D(fontTexture_.id(), 1, GL_R8, kFontAtlasWidth, kFontAtlasHeight);
    glTextureParameteri(fontTexture_.id(), GL_TEXTURE_MIN_FILTER, GL_NEAREST);
    glTextureParameteri(fontTexture_.id(), GL_TEXTURE_MAG_FILTER, GL_NEAREST);
    glTextureParameteri(fontTexture_.id(), GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
    glTextureParameteri(fontTexture_.id(), GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
    glPixelStorei(GL_UNPACK_ALIGNMENT, 1);
    glTextureSubImage2D(
        fontTexture_.id(), 0, 0, 0, kFontAtlasWidth, kFontAtlasHeight,
        GL_RED, GL_UNSIGNED_BYTE, fontPixels.data());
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

ChunkGpuMesh Renderer::uploadChunkMesh(const ChunkMeshData& meshData) const {
    ChunkGpuMesh gpu;
    uploadSubMesh(gpu.opaque, meshData.vertices, meshData.indices);
    uploadSubMesh(gpu.water, meshData.waterVertices, meshData.waterIndices);
    return gpu;
}

LodGpuMesh Renderer::uploadLodMesh(const LodMeshData& meshData) const {
    LodGpuMesh gpu;
    if (meshData.empty()) {
        return gpu;
    }

    gpu.vao = gl::createVertexArray();
    gpu.vbo = gl::createBuffer();
    gpu.ebo = gl::createBuffer();

    const auto vertexBytes = static_cast<GLsizeiptr>(meshData.vertices.size() * sizeof(LodVertex));
    const auto indexBytes = static_cast<GLsizeiptr>(meshData.indices.size() * sizeof(u32));

    glNamedBufferStorage(gpu.vbo.id(), vertexBytes, meshData.vertices.data(), 0);
    glNamedBufferStorage(gpu.ebo.id(), indexBytes, meshData.indices.data(), 0);

    glVertexArrayVertexBuffer(
        gpu.vao.id(), 0, gpu.vbo.id(), 0, static_cast<GLsizei>(sizeof(LodVertex)));
    glVertexArrayElementBuffer(gpu.vao.id(), gpu.ebo.id());

    glEnableVertexArrayAttrib(gpu.vao.id(), 0);
    glVertexArrayAttribFormat(gpu.vao.id(), 0, 3, GL_FLOAT, GL_FALSE, 0);
    glVertexArrayAttribBinding(gpu.vao.id(), 0, 0);

    glEnableVertexArrayAttrib(gpu.vao.id(), 1);
    glVertexArrayAttribFormat(
        gpu.vao.id(), 1, 3, GL_FLOAT, GL_FALSE, static_cast<GLuint>(sizeof(glm::vec3)));
    glVertexArrayAttribBinding(gpu.vao.id(), 1, 0);

    glEnableVertexArrayAttrib(gpu.vao.id(), 2);
    glVertexArrayAttribFormat(
        gpu.vao.id(), 2, 3, GL_FLOAT, GL_FALSE, static_cast<GLuint>(sizeof(glm::vec3) * 2));
    glVertexArrayAttribBinding(gpu.vao.id(), 2, 0);

    gpu.indexCount = static_cast<u32>(meshData.indices.size());
    return gpu;
}

void Renderer::updateNearMaskTexture(
    i32 originChunkX,
    i32 originChunkZ,
    i32 size,
    const u8* maskData) {
    if (size <= 0 || !maskData) {
        return;
    }

    if (!nearMaskTexture_ || nearMaskSize_ != size) {
        nearMaskTexture_ = gl::createTexture(GL_TEXTURE_2D);
        glTextureStorage2D(nearMaskTexture_.id(), 1, GL_R8, size, size);
        glTextureParameteri(nearMaskTexture_.id(), GL_TEXTURE_MIN_FILTER, GL_NEAREST);
        glTextureParameteri(nearMaskTexture_.id(), GL_TEXTURE_MAG_FILTER, GL_NEAREST);
        glTextureParameteri(nearMaskTexture_.id(), GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
        glTextureParameteri(nearMaskTexture_.id(), GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
        nearMaskSize_ = size;
    }

    nearMaskOriginX_ = originChunkX;
    nearMaskOriginZ_ = originChunkZ;
    glPixelStorei(GL_UNPACK_ALIGNMENT, 1);
    glTextureSubImage2D(
        nearMaskTexture_.id(), 0, 0, 0, size, size, GL_RED, GL_UNSIGNED_BYTE, maskData);
    glPixelStorei(GL_UNPACK_ALIGNMENT, 4);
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
    bool drawHorizonLod,
    const WorldGenUi* worldGenUi) const {
    const i32 safeWidth = std::max(viewportWidth, 1);
    const i32 safeHeight = std::max(viewportHeight, 1);

    glViewport(0, 0, safeWidth, safeHeight);
    glClearColor(daylight.skyColor.r, daylight.skyColor.g, daylight.skyColor.b, 1.0f);
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);

    glEnable(GL_DEPTH_TEST);
    glPolygonMode(GL_FRONT_AND_BACK, wireframe ? GL_LINE : GL_FILL);

    const auto& camTransform = registry.get<Transform>(cameraEntity);
    const auto& camera = registry.get<Camera>(cameraEntity);

    const f32 aspect = static_cast<f32>(safeWidth) / static_cast<f32>(safeHeight);
    const glm::mat4 viewProj = camera.projectionMatrix(aspect) * camera.viewMatrix(camTransform);
    const Frustum frustum = Frustum::fromViewProj(viewProj);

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

    RenderStats stats{};
    const glm::vec3 chunkExtent{static_cast<f32>(kChunkSize)};

    struct WaterDraw {
        const GpuSubMesh* mesh;
        glm::vec3 origin;
        f32 distSq;
    };
    std::vector<WaterDraw> waterDraws;

    // ---------------- Pass 1: opaque geometry ----------------
    glProgramUniform1f(voxelProgram_.id(), locAlpha_, 1.0f);

    const auto view = registry.view<const ChunkTag, const ChunkGpuMesh>();
    for (const auto [entity, tag, gpuMesh] : view.each()) {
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
            waterDraws.push_back(WaterDraw{&gpuMesh.water, origin, glm::dot(d, d)});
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

        if (boundEntityShader) {
            glUseProgram(voxelProgram_.id());
        }
    }

    // ---------------- Pass 1.75: distant Horizon LOD terrain ----------------
    if (drawHorizonLod && nearMaskTexture_) {
        const auto lodView = registry.view<const LodTileTag, const LodGpuMesh>();
        bool boundLodShader = false;

        for (const auto [entity, tag, lodMesh] : lodView.each()) {
            if (lodMesh.empty()) {
                continue;
            }
            const f32 x0 = static_cast<f32>(tag.coord.x * kLodTileBlocks);
            const f32 z0 = static_cast<f32>(tag.coord.z * kLodTileBlocks);
            const glm::vec3 minPt{x0, tag.minY, z0};
            const glm::vec3 maxPt{
                x0 + static_cast<f32>(kLodTileBlocks),
                tag.maxY,
                z0 + static_cast<f32>(kLodTileBlocks),
            };
            if (!frustum.intersectsAabb(minPt, maxPt)) {
                continue;
            }

            if (!boundLodShader) {
                glUseProgram(lodProgram_.id());
                glProgramUniformMatrix4fv(
                    lodProgram_.id(), locLodViewProj_, 1, GL_FALSE, glm::value_ptr(viewProj));
                glProgramUniform3fv(
                    lodProgram_.id(), locLodCameraPos_, 1, glm::value_ptr(camTransform.position));
                glProgramUniform3fv(
                    lodProgram_.id(), locLodSkyColor_, 1, glm::value_ptr(daylight.skyColor));
                glProgramUniform3fv(
                    lodProgram_.id(), locLodSunDir_, 1, glm::value_ptr(daylight.sunDir));
                glProgramUniform1f(lodProgram_.id(), locLodSunIntensity_, daylight.sunIntensity);
                glProgramUniform1f(lodProgram_.id(), locLodFogStart_, daylight.fogStart);
                glProgramUniform1f(lodProgram_.id(), locLodFogEnd_, daylight.fogEnd);
                glProgramUniform2i(
                    lodProgram_.id(), locLodMaskOrigin_, nearMaskOriginX_, nearMaskOriginZ_);
                glProgramUniform1i(lodProgram_.id(), locLodMaskSize_, nearMaskSize_);
                glBindTextureUnit(0, nearMaskTexture_.id());
                boundLodShader = true;
            }

            glBindVertexArray(lodMesh.vao.id());
            glDrawElements(
                GL_TRIANGLES,
                static_cast<GLsizei>(lodMesh.indexCount),
                GL_UNSIGNED_INT,
                nullptr);
            stats.trianglesDrawn += lodMesh.indexCount / 3U;
        }

        if (boundLodShader) {
            glUseProgram(voxelProgram_.id());
        }
    }

    // ---------------- Pass 2: translucent water (back-to-front) ----------------
    if (!waterDraws.empty()) {
        std::sort(
            waterDraws.begin(),
            waterDraws.end(),
            [](const WaterDraw& a, const WaterDraw& b) noexcept { return a.distSq > b.distSq; });

        glDepthMask(GL_FALSE);   // Water must not hide what's behind other water
        glDisable(GL_CULL_FACE); // Surface visible from below while swimming
        glProgramUniform1f(voxelProgram_.id(), locAlpha_, waterAlpha_);

        for (const WaterDraw& w : waterDraws) {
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

    // -------------------------------------------------------------------------
    // Overlays: 3D targeted block wireframe + 2D center crosshair
    // -------------------------------------------------------------------------
    glPolygonMode(GL_FRONT_AND_BACK, GL_FILL);
    glDisable(GL_CULL_FACE); // Overlay geometry is double-sided
    glUseProgram(overlayProgram_.id());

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

    // -------------------------------------------------------------------------
    // Batched 2D HUD Pass: 10-Slot Hotbar + Chat Console (1 draw call)
    // -------------------------------------------------------------------------
    std::vector<TextVertex> uiVerts;
    uiVerts.reserve(1536);

    const f32 vw = static_cast<f32>(safeWidth);
    const f32 vh = static_cast<f32>(safeHeight);

    // 1. Bottom-Center 10-Slot Hotbar (hidden while full map is open)
    if (!drawMap) {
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

                // Block color icon swatch
                const BlockId bid = kHotbarBlocks[i];
                const glm::vec3 col = hotbarSwatchColor(bid);
                constexpr f32 kIconSize = 24.0f;
                const f32 ix = sx + (kSlotSize - kIconSize) * 0.5f;
                const f32 iy = sy + (kSlotSize - kIconSize) * 0.5f + 2.0f;

                if (bid == BlockId::Grass) {
                    // Dirt base + green grass top strip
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
                    // Subtle lower bevel or glowing core for lamps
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

                // Key label ("1".."9", "0") at top-left of slot
                const char keyChar = (i < 9U) ? static_cast<char>('1' + i) : '0';
                const std::string_view keyLabel(&keyChar, 1);
                appendTextString(
                    uiVerts,
                    sx + 3.0f,
                    sy + 3.0f,
                    1.0f,
                    keyLabel,
                    isSelected
                        ? glm::vec4{1.0f, 0.96f, 0.72f, 1.0f}
                        : glm::vec4{0.72f, 0.76f, 0.84f, 0.90f});
            }

            // Selected block name centered right above the hotbar
            const std::string_view label = blockName(ctrl->selectedBlock());
            constexpr f32 kLabelScale = 1.5f;
            const f32 labelW = static_cast<f32>(label.size()) *
                               static_cast<f32>(kFontGlyphSize) * kLabelScale;
            appendTextString(
                uiVerts,
                std::floor((vw - labelW) * 0.5f),
                barY - 18.0f,
                kLabelScale,
                label,
                glm::vec4{1.0f, 0.98f, 0.88f, 0.95f});
        }
    }

    // 2. Chat & Command Console Overlay (bottom-left, above hotbar clearance)
    if (chat != nullptr) {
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

                const f32 bgAlpha = open ? 0.68f : 0.42f * visible.front().alpha;
                appendTextQuad(
                    uiVerts,
                    kMarginX,
                    histTop,
                    kPanelWidth,
                    histHeight,
                    kFontSolidGlyph,
                    glm::vec4{0.04f, 0.05f, 0.08f, bgAlpha});

                for (std::size_t i = 0; i < visible.size(); ++i) {
                    const auto& vl = visible[visible.size() - 1 - i];
                    const f32 lineY = histTop + 6.0f + static_cast<f32>(i) * kLineHeight;
                    appendTextString(
                        uiVerts,
                        kMarginX + 8.0f,
                        lineY,
                        kScale,
                        vl.msg->text,
                        glm::vec4{vl.msg->color, vl.alpha});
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
                    glm::vec4{0.03f, 0.04f, 0.07f, 0.85f});

                const bool blinkOn = (static_cast<i64>(nowSec * 2.0) % 2) == 0;
                std::string prompt = "> " + chat->input();
                if (blinkOn) {
                    prompt.push_back('_');
                }
                appendTextString(
                    uiVerts,
                    kMarginX + 8.0f,
                    inputY + 6.0f,
                    kScale,
                    prompt,
                    glm::vec4{1.0f, 1.0f, 0.92f, 1.0f});
            }
        }
    }

    // 3. World Gen Sliders Panel (top-right, toggled via [G])
    if (worldGenUi != nullptr && worldGenUi->isOpen()) {
        const WorldGenPanelLayout layout = worldGenUi->computeLayout(safeWidth, safeHeight);
        const UiRect& pr = layout.panelRect;

        // Outer border & background
        appendTextQuad(
            uiVerts, pr.x - 2.0f, pr.y - 2.0f, pr.w + 4.0f, pr.h + 4.0f,
            kFontSolidGlyph, glm::vec4{0.30f, 0.54f, 0.85f, 0.85f});
        appendTextQuad(
            uiVerts, pr.x, pr.y, pr.w, pr.h,
            kFontSolidGlyph, glm::vec4{0.05f, 0.07f, 0.11f, 0.90f});

        // Header
        appendTextString(
            uiVerts, pr.x + 14.0f, pr.y + 16.0f, 1.75f,
            "WORLD GEN [G]", glm::vec4{0.62f, 0.88f, 1.0f, 1.0f});

        // Close button [X]
        const bool hoverClose = (worldGenUi->hoveredButton() == 3);
        appendTextQuad(
            uiVerts,
            layout.closeButtonRect.x, layout.closeButtonRect.y,
            layout.closeButtonRect.w, layout.closeButtonRect.h,
            kFontSolidGlyph,
            hoverClose ? glm::vec4{0.82f, 0.25f, 0.25f, 0.95f}
                       : glm::vec4{0.20f, 0.16f, 0.20f, 0.90f});
        appendTextString(
            uiVerts, layout.closeButtonRect.x + 7.0f, layout.closeButtonRect.y + 5.0f, 1.5f,
            "X", glm::vec4{1.0f, 0.92f, 0.92f, 1.0f});

        // Seed display + [Random Seed] button
        char seedBuf[40]{};
        std::snprintf(seedBuf, sizeof(seedBuf), "Seed: %d", worldGenUi->draft().seed);
        appendTextString(
            uiVerts, pr.x + 14.0f, layout.seedButtonRect.y + 5.0f, 1.5f,
            seedBuf, glm::vec4{0.94f, 0.95f, 0.98f, 1.0f});

        const bool hoverSeed = (worldGenUi->hoveredButton() == 0);
        appendTextQuad(
            uiVerts,
            layout.seedButtonRect.x, layout.seedButtonRect.y,
            layout.seedButtonRect.w, layout.seedButtonRect.h,
            kFontSolidGlyph,
            hoverSeed ? glm::vec4{0.28f, 0.46f, 0.72f, 0.95f}
                      : glm::vec4{0.16f, 0.26f, 0.42f, 0.92f});
        appendTextString(
            uiVerts, layout.seedButtonRect.x + 12.0f, layout.seedButtonRect.y + 6.0f, 1.5f,
            "New Seed", glm::vec4{0.96f, 0.98f, 1.0f, 1.0f});

        // 8 Parameter Sliders
        for (std::size_t i = 0; i < WorldGenPanelLayout::kSliderCount; ++i) {
            const SliderVisualInfo& s = layout.sliders[i];
            const bool active = (worldGenUi->activeSlider() == static_cast<int>(i));

            // Label on left, formatted value on right
            appendTextString(
                uiVerts, s.trackRect.x, s.trackRect.y - 16.0f, 1.5f,
                s.label, glm::vec4{0.86f, 0.90f, 0.96f, 1.0f});

            const f32 valW = static_cast<f32>(s.valueText.size()) *
                             static_cast<f32>(kFontGlyphSize) * 1.5f;
            appendTextString(
                uiVerts, s.trackRect.x + s.trackRect.w - valW, s.trackRect.y - 16.0f, 1.5f,
                s.valueText,
                active ? glm::vec4{1.0f, 0.90f, 0.45f, 1.0f}
                       : glm::vec4{0.58f, 0.92f, 0.72f, 1.0f});

            // Track background
            appendTextQuad(
                uiVerts, s.trackRect.x, s.trackRect.y, s.trackRect.w, s.trackRect.h,
                kFontSolidGlyph, glm::vec4{0.14f, 0.17f, 0.24f, 1.0f});

            // Active fill
            const f32 fillW = s.trackRect.w * s.normalized;
            if (fillW > 0.5f) {
                appendTextQuad(
                    uiVerts, s.trackRect.x, s.trackRect.y, fillW, s.trackRect.h,
                    kFontSolidGlyph,
                    active ? glm::vec4{1.0f, 0.78f, 0.30f, 1.0f}
                           : glm::vec4{0.32f, 0.68f, 0.96f, 1.0f});
            }

            // Knob handle
            constexpr f32 kKnobW = 10.0f;
            constexpr f32 kKnobH = 16.0f;
            const f32 knobX = std::clamp(
                s.trackRect.x + fillW - kKnobW * 0.5f,
                s.trackRect.x,
                s.trackRect.x + s.trackRect.w - kKnobW);
            const f32 knobY = s.trackRect.y + (s.trackRect.h - kKnobH) * 0.5f;
            appendTextQuad(
                uiVerts, knobX, knobY, kKnobW, kKnobH,
                kFontSolidGlyph,
                active ? glm::vec4{1.0f, 0.96f, 0.75f, 1.0f}
                       : glm::vec4{0.92f, 0.95f, 1.0f, 1.0f});
        }

        // Bottom buttons: [Apply & Regen] [Reset]
        const bool hoverApply = (worldGenUi->hoveredButton() == 1);
        appendTextQuad(
            uiVerts,
            layout.applyButtonRect.x, layout.applyButtonRect.y,
            layout.applyButtonRect.w, layout.applyButtonRect.h,
            kFontSolidGlyph,
            hoverApply ? glm::vec4{0.24f, 0.66f, 0.40f, 0.98f}
                       : glm::vec4{0.16f, 0.48f, 0.30f, 0.95f});
        appendTextString(
            uiVerts, layout.applyButtonRect.x + 28.0f, layout.applyButtonRect.y + 8.0f, 1.5f,
            "Apply & Regen", glm::vec4{0.96f, 1.0f, 0.96f, 1.0f});

        const bool hoverReset = (worldGenUi->hoveredButton() == 2);
        appendTextQuad(
            uiVerts,
            layout.resetButtonRect.x, layout.resetButtonRect.y,
            layout.resetButtonRect.w, layout.resetButtonRect.h,
            kFontSolidGlyph,
            hoverReset ? glm::vec4{0.46f, 0.36f, 0.24f, 0.98f}
                       : glm::vec4{0.30f, 0.24f, 0.18f, 0.95f});
        appendTextString(
            uiVerts, layout.resetButtonRect.x + 36.0f, layout.resetButtonRect.y + 8.0f, 1.5f,
            "Reset", glm::vec4{1.0f, 0.94f, 0.88f, 1.0f});
    }

    if (!uiVerts.empty()) {
        glDisable(GL_DEPTH_TEST);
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

} // namespace voxel
