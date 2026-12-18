#pragma once

#include "ecs/Components.hpp"
#include "gfx/GlHandle.hpp"
#include "world/ChunkMesher.hpp"

#include <entt/entt.hpp>
#include <glm/vec3.hpp>

#include <filesystem>

namespace voxel {

struct RenderStats {
    u32 chunksTotal = 0;
    u32 chunksDrawn = 0;
    u32 chunksCulled = 0;
    u32 trianglesDrawn = 0;
};

/// Main-thread OpenGL 4.6 DSA renderer with 3D view-frustum culling.
/// All methods MUST be called on the thread owning the OpenGL context.
class Renderer {
public:
    explicit Renderer(const std::filesystem::path& shaderDir);

    /// Uploads CPU-generated chunk mesh data into immutable GPU buffers (DSA).
    [[nodiscard]] ChunkGpuMesh uploadChunkMesh(const ChunkMeshData& meshData) const;

    /// Renders all visible chunk entities in the registry from the active camera.
    RenderStats renderFrame(
        const entt::registry& registry,
        entt::entity cameraEntity,
        i32 viewportWidth,
        i32 viewportHeight,
        bool wireframe) const;

private:
    gl::Program voxelProgram_;
    GLint locViewProj_ = -1;
    GLint locChunkOrigin_ = -1;
    GLint locCameraPos_ = -1;
    GLint locSkyColor_ = -1;
    glm::vec3 skyColor_{0.56f, 0.78f, 0.96f};
};

} // namespace voxel
