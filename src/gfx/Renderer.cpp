#include "gfx/Renderer.hpp"
#include "gfx/Frustum.hpp"
#include "gfx/Shader.hpp"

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
    glVertexArrayAttribIFormat(out.vao.id(), 0, 1, GL_UNSIGNED_INT, 0);
    glVertexArrayAttribBinding(out.vao.id(), 0, 0);

    out.indexCount = static_cast<u32>(indices.size());
}

Renderer::Renderer(const std::filesystem::path& shaderDir)
    : voxelProgram_(gl::loadShaderProgram(
          shaderDir / "voxel.vert",
          shaderDir / "voxel.frag")),
      overlayProgram_(gl::loadShaderProgram(
          shaderDir / "overlay.vert",
          shaderDir / "overlay.frag")) {
    locViewProj_ = glGetUniformLocation(voxelProgram_.id(), "u_ViewProj");
    locChunkOrigin_ = glGetUniformLocation(voxelProgram_.id(), "u_ChunkOrigin");
    locCameraPos_ = glGetUniformLocation(voxelProgram_.id(), "u_CameraPos");
    locSkyColor_ = glGetUniformLocation(voxelProgram_.id(), "u_SkyColor");
    locAlpha_ = glGetUniformLocation(voxelProgram_.id(), "u_Alpha");

    if (locViewProj_ < 0 || locChunkOrigin_ < 0 || locCameraPos_ < 0 || locSkyColor_ < 0 ||
        locAlpha_ < 0) {
        throw std::runtime_error("Missing required uniform in voxel shader program");
    }

    locOverlayMvp_ = glGetUniformLocation(overlayProgram_.id(), "u_Mvp");
    locOverlayColor_ = glGetUniformLocation(overlayProgram_.id(), "u_Color");
    if (locOverlayMvp_ < 0 || locOverlayColor_ < 0) {
        throw std::runtime_error("Missing required uniform in overlay shader program");
    }

    const std::vector<glm::vec3> boxTris = buildSelectionBoxTris();
    uploadOverlayMesh(boxVao_, boxVbo_, boxTris.data(), boxTris.size());
    uploadOverlayMesh(crosshairVao_, crosshairVbo_, kCrosshairTris.data(), kCrosshairTris.size());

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

RenderStats Renderer::renderFrame(
    const entt::registry& registry,
    entt::entity cameraEntity,
    i32 viewportWidth,
    i32 viewportHeight,
    bool wireframe,
    std::optional<glm::ivec3> selectedBlock,
    bool drawCrosshair) const {
    const i32 safeWidth = std::max(viewportWidth, 1);
    const i32 safeHeight = std::max(viewportHeight, 1);

    glViewport(0, 0, safeWidth, safeHeight);
    glClearColor(skyColor_.r, skyColor_.g, skyColor_.b, 1.0f);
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
        voxelProgram_.id(), locSkyColor_, 1, glm::value_ptr(skyColor_));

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

    if (drawCrosshair) {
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

    glEnable(GL_CULL_FACE);
    glBindVertexArray(0);
    return stats;
}

} // namespace voxel
