#pragma once

#include "core/Types.hpp"
#include "gfx/GlHandle.hpp"
#include "world/HorizonLod.hpp"
#include "world/MobSystem.hpp"
#include "world/Physics.hpp"

#include <glm/gtc/matrix_transform.hpp>
#include <glm/vec3.hpp>

#include <array>
#include <cmath>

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
    BlockId::Grass,
    BlockId::Dirt,
    BlockId::Stone,
    BlockId::Sand,
    BlockId::Wood,
    BlockId::LampWarm,
    BlockId::LampBlue,
    BlockId::LampGreen,
    BlockId::LampPurple,
    BlockId::LampRed,
}};

struct PlayerController {
    PlayerBody body{};
    PhysicsParams physics{};
    bool flyMode = false;
    f32 flySpeed = 24.0f;
    f32 flyFastMultiplier = 2.5f;
    f32 mouseSensitivity = 0.12f;
    f32 reachDistance = 6.5f;
    u32 hotbarIndex = 2; // Default: Stone

    [[nodiscard]] BlockId selectedBlock() const noexcept {
        return kHotbarBlocks[hotbarIndex % kHotbarBlocks.size()];
    }
};

struct ChunkTag {
    ChunkCoord coord{};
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

struct LodTileTag {
    LodCoord coord{};
    f32 minY = -64.0f;
    f32 maxY = 256.0f;
};

using LodGpuMesh = GpuSubMesh;

} // namespace voxel
