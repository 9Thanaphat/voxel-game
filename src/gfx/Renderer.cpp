#include "gfx/Renderer.hpp"
#include "gfx/Shader.hpp"

#include <glm/gtc/type_ptr.hpp>

#include <algorithm>
#include <stdexcept>

namespace voxel {

Renderer::Renderer(const std::filesystem::path& shaderDir)
    : voxelProgram_(gl::loadShaderProgram(
          shaderDir / "voxel.vert",
          shaderDir / "voxel.frag")) {
    locViewProj_ = glGetUniformLocation(voxelProgram_.id(), "u_ViewProj");
    locChunkOrigin_ = glGetUniformLocation(voxelProgram_.id(), "u_ChunkOrigin");
    locCameraPos_ = glGetUniformLocation(voxelProgram_.id(), "u_CameraPos");
    locSkyColor_ = glGetUniformLocation(voxelProgram_.id(), "u_SkyColor");

    if (locViewProj_ < 0 || locChunkOrigin_ < 0 || locCameraPos_ < 0 || locSkyColor_ < 0) {
        throw std::runtime_error("Missing required uniform in voxel shader program");
    }

    glEnable(GL_DEPTH_TEST);
    glEnable(GL_CULL_FACE);
    glCullFace(GL_BACK);
    glFrontFace(GL_CCW);
}

ChunkGpuMesh Renderer::uploadChunkMesh(const ChunkMeshData& meshData) const {
    ChunkGpuMesh gpu;
    if (meshData.empty()) {
        return gpu;
    }

    gpu.vao = gl::createVertexArray();
    gpu.vbo = gl::createBuffer();
    gpu.ebo = gl::createBuffer();

    const auto vertexBytes = static_cast<GLsizeiptr>(
        meshData.vertices.size() * sizeof(PackedVoxelVertex));
    const auto indexBytes = static_cast<GLsizeiptr>(
        meshData.indices.size() * sizeof(u32));

    glNamedBufferStorage(gpu.vbo.id(), vertexBytes, meshData.vertices.data(), 0);
    glNamedBufferStorage(gpu.ebo.id(), indexBytes, meshData.indices.data(), 0);

    glVertexArrayVertexBuffer(
        gpu.vao.id(), 0, gpu.vbo.id(), 0, static_cast<GLsizei>(sizeof(PackedVoxelVertex)));
    glVertexArrayElementBuffer(gpu.vao.id(), gpu.ebo.id());

    glEnableVertexArrayAttrib(gpu.vao.id(), 0);
    glVertexArrayAttribIFormat(gpu.vao.id(), 0, 1, GL_UNSIGNED_INT, 0);
    glVertexArrayAttribBinding(gpu.vao.id(), 0, 0);

    gpu.indexCount = static_cast<u32>(meshData.indices.size());
    return gpu;
}

void Renderer::renderFrame(
    const entt::registry& registry,
    entt::entity cameraEntity,
    i32 viewportWidth,
    i32 viewportHeight,
    bool wireframe) const {
    const i32 safeWidth = std::max(viewportWidth, 1);
    const i32 safeHeight = std::max(viewportHeight, 1);

    glViewport(0, 0, safeWidth, safeHeight);
    glClearColor(skyColor_.r, skyColor_.g, skyColor_.b, 1.0f);
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);

    glPolygonMode(GL_FRONT_AND_BACK, wireframe ? GL_LINE : GL_FILL);

    const auto& camTransform = registry.get<Transform>(cameraEntity);
    const auto& camera = registry.get<Camera>(cameraEntity);

    const f32 aspect = static_cast<f32>(safeWidth) / static_cast<f32>(safeHeight);
    const glm::mat4 viewProj = camera.projectionMatrix(aspect) * camera.viewMatrix(camTransform);

    glUseProgram(voxelProgram_.id());
    glProgramUniformMatrix4fv(
        voxelProgram_.id(), locViewProj_, 1, GL_FALSE, glm::value_ptr(viewProj));
    glProgramUniform3fv(
        voxelProgram_.id(), locCameraPos_, 1, glm::value_ptr(camTransform.position));
    glProgramUniform3fv(
        voxelProgram_.id(), locSkyColor_, 1, glm::value_ptr(skyColor_));

    const auto view = registry.view<const ChunkTag, const ChunkGpuMesh>();
    for (const auto [entity, tag, gpuMesh] : view.each()) {
        if (gpuMesh.empty()) {
            continue;
        }

        const glm::vec3 origin{
            static_cast<f32>(tag.coord.x * kChunkSize),
            static_cast<f32>(tag.coord.y * kChunkSize),
            static_cast<f32>(tag.coord.z * kChunkSize),
        };
        glProgramUniform3fv(
            voxelProgram_.id(), locChunkOrigin_, 1, glm::value_ptr(origin));

        glBindVertexArray(gpuMesh.vao.id());
        glDrawElements(
            GL_TRIANGLES,
            static_cast<GLsizei>(gpuMesh.indexCount),
            GL_UNSIGNED_INT,
            nullptr);
    }

    glBindVertexArray(0);
}

} // namespace voxel
