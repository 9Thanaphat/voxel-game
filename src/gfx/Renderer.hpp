#pragma once

#include "core/ChatSystem.hpp"
#include "core/WorldGenUi.hpp"
#include "ecs/Components.hpp"
#include "gfx/GlHandle.hpp"
#include "world/ChunkMesher.hpp"
#include "world/HorizonLod.hpp"

#include <entt/entt.hpp>
#include <glm/vec3.hpp>

#include <filesystem>
#include <optional>

namespace voxel {

struct RenderStats {
    u32 chunksTotal = 0;
    u32 chunksDrawn = 0;
    u32 chunksCulled = 0;
    u32 trianglesDrawn = 0;
};

struct DaylightState {
    glm::vec3 skyColor{0.56f, 0.78f, 0.96f};
    glm::vec3 sunDir{0.55f, 0.80f, 0.35f};
    f32 sunIntensity = 1.0f;
    f32 fogStart = 280.0f;
    f32 fogEnd = 510.0f;
};

/// Main-thread OpenGL 4.6 DSA renderer with 3D view-frustum culling,
/// block selection outline, and HUD crosshair.
/// All methods MUST be called on the thread owning the OpenGL context.
class Renderer {
public:
    explicit Renderer(const std::filesystem::path& shaderDir);

    /// Uploads CPU-generated chunk mesh data into immutable GPU buffers (DSA).
    [[nodiscard]] ChunkGpuMesh uploadChunkMesh(const ChunkMeshData& meshData) const;

    /// Uploads a distant Horizon LOD tile mesh into immutable GPU buffers (DSA).
    [[nodiscard]] LodGpuMesh uploadLodMesh(const LodMeshData& meshData) const;

    /// Updates the near-chunk coverage mask texture used by the Horizon LOD shader.
    void updateNearMaskTexture(i32 originChunkX, i32 originChunkZ, i32 size, const u8* maskData);

    /// Uploads or updates the 2D RGBA8 top-down map texture on the main thread.
    void updateMapTexture(i32 width, i32 height, const u8* rgbaPixels);

    /// Renders all visible chunk entities, overlays, map, and chat/command UI.
    RenderStats renderFrame(
        const entt::registry& registry,
        entt::entity cameraEntity,
        i32 viewportWidth,
        i32 viewportHeight,
        bool wireframe,
        std::optional<glm::ivec3> selectedBlock = std::nullopt,
        bool drawCrosshair = true,
        bool drawMap = false,
        const DaylightState& daylight = {},
        const ChatSystem* chat = nullptr,
        f64 nowSec = 0.0,
        bool drawMobPaths = true,
        bool drawHorizonLod = true,
        const WorldGenUi* worldGenUi = nullptr) const;

private:
    static void uploadSubMesh(
        GpuSubMesh& out,
        const std::vector<PackedVoxelVertex>& vertices,
        const std::vector<u32>& indices);

    gl::Program voxelProgram_;
    GLint locViewProj_ = -1;
    GLint locChunkOrigin_ = -1;
    GLint locCameraPos_ = -1;
    GLint locSkyColor_ = -1;
    GLint locSunDir_ = -1;
    GLint locSunIntensity_ = -1;
    GLint locFogStart_ = -1;
    GLint locFogEnd_ = -1;
    GLint locAlpha_ = -1;
    f32 waterAlpha_ = 0.6f;

    gl::Program overlayProgram_;
    GLint locOverlayMvp_ = -1;
    GLint locOverlayColor_ = -1;
    gl::VertexArray boxVao_;
    gl::Buffer boxVbo_;
    gl::VertexArray crosshairVao_;
    gl::Buffer crosshairVbo_;

    gl::Program mapProgram_;
    GLint locMapMvp_ = -1;
    gl::VertexArray mapQuadVao_;
    gl::Buffer mapQuadVbo_;
    gl::VertexArray arrowVao_;
    gl::Buffer arrowVbo_;
    gl::Texture mapTexture_;
    i32 mapTexWidth_ = 0;
    i32 mapTexHeight_ = 0;

    gl::Program textProgram_;
    GLint locTextViewport_ = -1;
    gl::Texture fontTexture_;
    gl::VertexArray textVao_;
    gl::Buffer textVbo_;

    gl::Program entityProgram_;
    GLint locEntityViewProj_ = -1;
    GLint locEntityModel_ = -1;
    GLint locEntityColor_ = -1;
    GLint locEntityCameraPos_ = -1;
    GLint locEntitySkyColor_ = -1;
    GLint locEntitySunDir_ = -1;
    GLint locEntitySunIntensity_ = -1;
    GLint locEntityFogStart_ = -1;
    GLint locEntityFogEnd_ = -1;
    GLint locEntityBlockLight_ = -1;
    GLint locEntitySkyLight_ = -1;
    gl::VertexArray cubeVao_;
    gl::Buffer cubeVbo_;
    gl::VertexArray pathVao_;
    gl::Buffer pathVbo_;

    gl::Program lodProgram_;
    GLint locLodViewProj_ = -1;
    GLint locLodCameraPos_ = -1;
    GLint locLodSkyColor_ = -1;
    GLint locLodSunDir_ = -1;
    GLint locLodSunIntensity_ = -1;
    GLint locLodFogStart_ = -1;
    GLint locLodFogEnd_ = -1;
    GLint locLodMaskOrigin_ = -1;
    GLint locLodMaskSize_ = -1;
    gl::Texture nearMaskTexture_;
    i32 nearMaskOriginX_ = 0;
    i32 nearMaskOriginZ_ = 0;
    i32 nearMaskSize_ = 0;

    glm::vec3 skyColor_{0.56f, 0.78f, 0.96f};
};

} // namespace voxel
