#pragma once

#include "core/Types.hpp"
#include "world/ToolSystem.hpp"
#include <glm/vec3.hpp>
#include <glm/mat4x4.hpp>
#include <array>
#include <filesystem>
#include <optional>
#include <vector>

namespace voxel {

class AnimationLibrary;

enum class AnimationTarget : u8 { PlayerIdle, PlayerWalk, Axe, Pickaxe, Shovel, Chisel, Count };
inline constexpr std::size_t kAnimationTargetCount = static_cast<std::size_t>(AnimationTarget::Count);
[[nodiscard]] const char* animationName(AnimationTarget target) noexcept;

struct RigNode {
    const char* name;
    i32 parent;
    glm::vec3 pivot;
    glm::vec3 boxOffset;
    glm::vec3 boxSize;
    glm::vec3 color;
};
struct RigDetail {
    std::size_t node;
    glm::vec3 offset, size, color;
    glm::vec3 rotation{0.0f};
};
[[nodiscard]] const std::vector<RigDetail>& playerDetails();
[[nodiscard]] const std::vector<RigNode>& animationRig(AnimationTarget target);
struct JointPose {
    glm::vec3 translation{0.0f};
    glm::vec3 rotation{0.0f}; // Local Euler angles in degrees
};
struct AnimationKey {
    i32 frame = 0;
    std::vector<JointPose> joints;
};
struct AnimationClip {
    i32 frames = 24;
    std::vector<AnimationKey> keys;
};
[[nodiscard]] AnimationClip makeAnimationClip(AnimationTarget target);
[[nodiscard]] std::vector<JointPose> sampleAnimation(const AnimationClip& clip, f32 frame, bool loop);
[[nodiscard]] std::vector<glm::mat4> evaluateRig(AnimationTarget target, const std::vector<JointPose>& pose);
enum class SwingPhase : u8 {
    Idle = 0,
    WindUp = 1,
    Strike = 2,
    FollowThrough = 3,
    Recover = 4,
};

struct SwingState {
    SwingPhase phase = SwingPhase::Idle;
    f32 phaseTimer = 0.0f;
    f32 phaseProgress = 0.0f; // [0..1] within current phase
    bool impactTriggered = false;
};

struct SwingStepResult {
    bool impactNow = false;
    bool finished = false;
};

/// Advances the Unturned-style WindUp -> Strike (Impact) -> FollowThrough -> Recover loop.
[[nodiscard]] SwingStepResult stepSwingState(
    SwingState& state,
    bool triggerHeld,
    HoldStyle style,
    f32 dt) noexcept;

// The same player pose drives the body and the camera-space arms.
[[nodiscard]] std::vector<JointPose> playerAnimationPose(const AnimationLibrary* library,
    f32 walkPhase, f32 walkBlend, f32 actionPhase, f32 actionBlend, f32 seconds, f32 pitch,
    HoldStyle holdStyle = HoldStyle::Empty, const SwingState* swing = nullptr);
[[nodiscard]] glm::mat4 firstPersonRoot();
[[nodiscard]] std::vector<glm::mat4> firstPersonArms(
    const std::vector<JointPose>& pose,
    HoldStyle holdStyle = HoldStyle::Empty,
    const SwingState* swing = nullptr,
    f32 walkPhase = 0.0f,
    f32 walkBlend = 0.0f);
[[nodiscard]] glm::mat4 toolGrip(const std::vector<glm::mat4>& playerRig);
[[nodiscard]] glm::mat4 leftToolGrip(const std::vector<glm::mat4>& playerRig);
[[nodiscard]] bool saveAnimation(const std::filesystem::path& path, AnimationTarget target, const AnimationClip& clip);
[[nodiscard]] std::optional<AnimationClip> loadAnimation(const std::filesystem::path& path, AnimationTarget target);

class AnimationLibrary {
public:
    void reload(const std::filesystem::path& directory);
    [[nodiscard]] const std::optional<AnimationClip>& get(AnimationTarget target) const noexcept;
private:
    std::array<std::optional<AnimationClip>, kAnimationTargetCount> clips_;
};
} // namespace voxel
