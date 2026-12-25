#pragma once

#include "core/Types.hpp"

#include <glm/mat4x4.hpp>
#include <glm/vec2.hpp>
#include <glm/vec3.hpp>

#include <filesystem>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

namespace voxel {

inline constexpr std::size_t kMaxBbBones = 24U;

struct BbVertex {
    glm::vec3 position{0.0f};   // Bone-local meters (relative to bone pivot)
    glm::vec3 normal{0.0f, 1.0f, 0.0f};
    glm::vec2 uv{0.0f};         // Normalized [0, 1], top-left origin matching PNG rows
    u32 boneIndex = 0U;
};

struct BbBone {
    std::string name;
    std::string uuid;
    i32 parentIndex = -1;
    glm::vec3 pivot{0.0f};          // Model-space pivot in meters (bb / 16)
    glm::vec3 restRotDeg{0.0f};     // Rest rotation in degrees
};

struct BbKeyframe {
    f32 time = 0.0f;
    glm::vec3 value{0.0f};
};

struct BbBoneChannel {
    i32 boneIndex = -1;
    std::vector<BbKeyframe> rotation; // Degrees delta
    std::vector<BbKeyframe> position; // Meters delta (bb / 16)
    std::vector<BbKeyframe> scale;    // Multiplier
};

struct BbAnimation {
    std::string name;
    f32 length = 1.0f;
    bool loop = true;
    bool hold = false;
    std::vector<BbBoneChannel> channels;
};

/// Pure-CPU Blockbench 5.0 (.bbmodel) rig, mesh, animation, and embedded PNG bytes.
struct BbModel {
    std::string name;
    i32 texWidth = 64;
    i32 texHeight = 64;
    std::vector<u8> texturePngBytes; // Decoded raw PNG bytes from embedded base64 data URI
    std::vector<BbBone> bones;
    std::vector<BbVertex> vertices;
    std::vector<u32> indices;
    std::vector<BbAnimation> animations;

    [[nodiscard]] bool empty() const noexcept { return indices.empty(); }
    [[nodiscard]] i32 findAnimation(std::string_view nameContains) const noexcept;
};

/// Loads a Blockbench 4.x/5.0 .bbmodel JSON file (pure CPU, zero GL/SDL dependencies).
[[nodiscard]] std::optional<BbModel> loadBbModel(const std::filesystem::path& path);

/// Evaluates world/model-space bone matrices for `animIndex` at `timeSec`.
/// `animIndex < 0` evaluates the rest pose.
void evaluateBbPose(
    const BbModel& model,
    i32 animIndex,
    f32 timeSec,
    std::vector<glm::mat4>& outBoneMatrices);

} // namespace voxel
