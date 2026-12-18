#pragma once

#include "core/Types.hpp"
#include "gfx/GlHandle.hpp"

#include <glm/gtc/matrix_transform.hpp>
#include <glm/vec3.hpp>

#include <cmath>

namespace voxel {

struct Transform {
    glm::vec3 position{0.0f, 0.0f, 0.0f};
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

    [[nodiscard]] glm::vec3 right() const noexcept {
        return glm::normalize(glm::cross(forward(), glm::vec3{0.0f, 1.0f, 0.0f}));
    }
};

struct Camera {
    f32 fovDeg = 70.0f;
    f32 nearPlane = 0.1f;
    f32 farPlane = 400.0f;

    [[nodiscard]] glm::mat4 viewMatrix(const Transform& t) const noexcept {
        return glm::lookAt(t.position, t.position + t.forward(), glm::vec3{0.0f, 1.0f, 0.0f});
    }

    [[nodiscard]] glm::mat4 projectionMatrix(f32 aspect) const noexcept {
        return glm::perspective(glm::radians(fovDeg), aspect, nearPlane, farPlane);
    }
};

struct FlyController {
    f32 moveSpeed = 16.0f;
    f32 fastMultiplier = 2.5f;
    f32 mouseSensitivity = 0.12f;
};

struct ChunkTag {
    ChunkCoord coord{};
};

/// Move-only GPU mesh owned by a chunk entity on the main OpenGL thread.
struct ChunkGpuMesh {
    gl::VertexArray vao;
    gl::Buffer vbo;
    gl::Buffer ebo;
    u32 indexCount = 0;

    [[nodiscard]] bool empty() const noexcept { return indexCount == 0; }
};

} // namespace voxel
