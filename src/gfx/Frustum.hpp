#pragma once

#include <glm/geometric.hpp>
#include <glm/mat4x4.hpp>
#include <glm/vec3.hpp>
#include <glm/vec4.hpp>

#include <array>

namespace voxel {

/// 6-plane 3D view frustum extracted from an OpenGL view-projection matrix.
/// Pure math type with zero OpenGL dependencies.
class Frustum {
public:
    [[nodiscard]] static Frustum fromViewProj(const glm::mat4& vp) noexcept {
        // Extract rows from column-major GLM matrix (vp[col][row])
        const glm::vec4 row0{vp[0][0], vp[1][0], vp[2][0], vp[3][0]};
        const glm::vec4 row1{vp[0][1], vp[1][1], vp[2][1], vp[3][1]};
        const glm::vec4 row2{vp[0][2], vp[1][2], vp[2][2], vp[3][2]};
        const glm::vec4 row3{vp[0][3], vp[1][3], vp[2][3], vp[3][3]};

        Frustum f;
        f.planes_[0] = normalizePlane(row3 + row0); // Left
        f.planes_[1] = normalizePlane(row3 - row0); // Right
        f.planes_[2] = normalizePlane(row3 + row1); // Bottom
        f.planes_[3] = normalizePlane(row3 - row1); // Top
        f.planes_[4] = normalizePlane(row3 + row2); // Near
        f.planes_[5] = normalizePlane(row3 - row2); // Far
        return f;
    }

    /// Returns true if the world-space AABB [minPt, maxPt] is inside or intersects the frustum.
    [[nodiscard]] bool intersectsAabb(
        const glm::vec3& minPt,
        const glm::vec3& maxPt) const noexcept {
        for (const glm::vec4& p : planes_) {
            const glm::vec3 pVertex{
                p.x >= 0.0f ? maxPt.x : minPt.x,
                p.y >= 0.0f ? maxPt.y : minPt.y,
                p.z >= 0.0f ? maxPt.z : minPt.z,
            };
            if (glm::dot(glm::vec3(p), pVertex) + p.w < 0.0f) {
                return false;
            }
        }
        return true;
    }

private:
    [[nodiscard]] static glm::vec4 normalizePlane(const glm::vec4& plane) noexcept {
        const float len = glm::length(glm::vec3(plane));
        if (len <= 1e-6f) {
            return plane;
        }
        return plane / len;
    }

    std::array<glm::vec4, 6> planes_{};
};

} // namespace voxel
