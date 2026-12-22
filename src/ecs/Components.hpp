#pragma once

#include "core/Types.hpp"
#include "gfx/GlHandle.hpp"
#include "world/BuildSystem.hpp"
#include "world/MobSystem.hpp"
#include "world/Physics.hpp"
#include "world/RiverSystem.hpp"
#include "world/TreeSystem.hpp"

#include <glm/gtc/matrix_transform.hpp>
#include <glm/vec3.hpp>

#include <array>
#include <cmath>
#include <vector>

namespace voxel {

struct Transform {
    glm::vec3 position{0.0f, 0.0f, 0.0f}; // Eye/camera world position
    f32 yawDeg = -90.0f;
    f32 pitchDeg = -20.0f;

    [[nodiscard]] glm::vec3 forward() const noexcept {
        const f32 yaw = glm::radians(yawDeg);
        const f32 pitch = glm::radians(pitchDeg);
        return glm::normalize(glm::vec3{
            std::cos(yaw) * std::cos(pitch),
            std::sin(pitch),
            std::sin(yaw) * std::cos(pitch),
        });
    }

    [[nodiscard]] glm::vec3 forwardXZ() const noexcept {
        const f32 yaw = glm::radians(yawDeg);
        return glm::normalize(glm::vec3{std::cos(yaw), 0.0f, std::sin(yaw)});
    }

    [[nodiscard]] glm::vec3 right() const noexcept {
        return glm::normalize(glm::cross(forward(), glm::vec3{0.0f, 1.0f, 0.0f}));
    }

    [[nodiscard]] glm::vec3 rightXZ() const noexcept {
        return glm::normalize(glm::cross(forwardXZ(), glm::vec3{0.0f, 1.0f, 0.0f}));
    }
};

struct Camera {
    f32 fovDeg = 70.0f;
    f32 nearPlane = 0.1f;
    f32 farPlane = 1600.0f;

    [[nodiscard]] glm::mat4 viewMatrix(const Transform& t) const noexcept {
        return glm::lookAt(t.position, t.position + t.forward(), glm::vec3{0.0f, 1.0f, 0.0f});
    }

    [[nodiscard]] glm::mat4 projectionMatrix(f32 aspect) const noexcept {
        return glm::perspective(glm::radians(fovDeg), aspect, nearPlane, farPlane);
    }
};

inline constexpr std::array<BlockId, 10> kHotbarBlocks = {{
    BlockId::Air,
    BlockId::Air,
    BlockId::Air,
    BlockId::Air,
    BlockId::Air,
    BlockId::Air,
    BlockId::Air,
    BlockId::Air,
    BlockId::Air,
    BlockId::Air,
}};

struct PlayerController {
    PlayerBody body{};
    PhysicsParams physics{};
    bool flyMode = false;
    bool thirdPerson = false;
    f32 walkPhase = 0.0f;
    f32 walkBlend = 0.0f;
    f32 actionPhase = 0.0f;
    f32 actionBlend = 0.0f;
    f32 flySpeed = 24.0f;
    f32 flyFastMultiplier = 2.5f;
    f32 mouseSensitivity = 0.12f;
    f32 reachDistance = 6.5f;
    u32 hotbarIndex = 0;

    [[nodiscard]] BlockId selectedBlock() const noexcept {
        return kHotbarBlocks[hotbarIndex % kHotbarBlocks.size()];
    }
};

struct ChunkTag {
    ChunkCoord coord{};
};

/// Tag for an Overworld Valheim-style heightmap chunk entity.
struct TerrainChunkTag {
    ColumnCoord coord{};
    f32 minHeight = 0.0f;
    f32 maxHeight = 0.0f;
    std::vector<glm::vec3> springHeads; // World positions of visible riverhead water springs
};

/// Move-only GPU buffers for one draw (VAO + VBO + EBO).
struct GpuSubMesh {
    gl::VertexArray vao;
    gl::Buffer vbo;
    gl::Buffer ebo;
    u32 indexCount = 0;

    [[nodiscard]] bool empty() const noexcept { return indexCount == 0; }
};

/// Move-only GPU mesh owned by a chunk entity on the main OpenGL thread.
/// Opaque geometry is drawn first; water is drawn later in a blended pass.
struct ChunkGpuMesh {
    GpuSubMesh opaque;
    GpuSubMesh water;

    [[nodiscard]] bool empty() const noexcept { return opaque.empty() && water.empty(); }
};

/// Move-only GPU mesh owned by an Overworld heightmap chunk entity.
struct TerrainChunkGpuMesh {
    GpuSubMesh terrain;
    GpuSubMesh water;

    [[nodiscard]] bool empty() const noexcept { return terrain.empty() && water.empty(); }
};

/// Move-only GPU ribbon mesh for flowing mountain rivers & waterfalls in one 512x512 region.
struct RiverRegionTag {
    RegionCoord coord{};
    glm::vec3 boundsMin{0.0f};
    glm::vec3 boundsMax{0.0f};
};

struct RiverGpuMesh {
    gl::VertexArray vao;
    gl::Buffer vbo;
    gl::Buffer ebo;
    u32 indexCount = 0;

    [[nodiscard]] bool empty() const noexcept { return indexCount == 0; }
};

struct TreeEntity {
    u64 key = 0;
    u64 treeSeed = 0;
    ColumnCoord column{};
    TreeSpecies species = TreeSpecies::Oak;
    glm::vec3 basePos{0.0f};
    f32 scale = 1.0f;
    f32 yawRad = 0.0f;

    // Continuous procedural growth state. The skeleton is rebuilt in stages and
    // cached on the main thread; workers never see this component.
    f32 growth = 1.0f;
    f32 growthRate = 0.012f;
    f32 skeletonGrowth = -1.0f;
    TreeSkeleton skeleton{};

    i32 hp = 3;
    i32 maxHp = 3;
    i32 woodYield = 3;
    f32 shakeTimer = 0.0f;
    bool falling = false;
    f32 fallProgress = 0.0f;
    glm::vec2 fallDir{1.0f, 0.0f};
    LightSample light = packLight(0, 0, 0, 15);
};

struct DroppedItem {
    BlockId block = BlockId::Wood;
    i32 amount = 1;
    glm::vec3 position{0.0f};
    glm::vec3 velocity{0.0f};
    f32 bobPhase = 0.0f;
    f32 ageSec = 0.0f;
    LightSample light = packLight(0, 0, 0, 15);
};

struct BuildPieceGpuMesh {
    gl::VertexArray vao;
    gl::Buffer vbo;
    gl::Buffer ebo;
    u32 indexCount = 0;

    [[nodiscard]] bool empty() const noexcept { return indexCount == 0; }
};

struct BuildPieceEntity {
    BuildPieceData data{};
    BuildPieceGpuMesh mesh{};
};

struct WoodDebris {
    glm::vec3 position{0.0f};
    glm::vec3 velocity{0.0f};
    glm::vec3 color{0.62f, 0.43f, 0.25f};
    f32 spin = 0.0f;
    f32 ageSec = 0.0f;
    f32 maxAgeSec = 1.6f;
};

/// Intact falling rigid-body voxel chunk detached by chiseling around it
/// (e.g., a circular cutout falling out of a wall as one solid piece!).
struct FallingBuildChunk {
    glm::vec3 position{0.0f};
    glm::vec3 velocity{0.0f};
    glm::vec3 angularVel{0.0f};
    glm::vec3 euler{0.0f};
    f32 yawRad = 0.0f;
    f32 halfHeight = 0.2f;
    glm::vec3 color{0.60f, 0.41f, 0.24f};
    f32 ageSec = 0.0f;
    f32 maxAgeSec = 7.5f;
    BuildPieceGpuMesh mesh{};
};

/// Tag linking a physical NPC capsule entity to its canonical NpcRecord in ColonyManager.
struct ColonistTag {
    u32 npcId = 0U;
};

} // namespace voxel
