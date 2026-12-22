#pragma once
#include "core/WorldGenUi.hpp"
#include "world/AnimationSystem.hpp"
#include <glm/mat4x4.hpp>
#include <string>

namespace voxel {
struct AnimationEditorLayout {
    UiRect viewport, hierarchy, properties, timeline;
    [[nodiscard]] UiRect target(i32 i) const noexcept;
    [[nodiscard]] UiRect joint(i32 i) const noexcept;
    [[nodiscard]] UiRect field(i32 i) const noexcept;
    [[nodiscard]] UiRect control(i32 i) const noexcept;
    [[nodiscard]] f32 frameX(f32 frame, i32 duration) const noexcept;
    [[nodiscard]] i32 frameAt(f32 x, i32 duration) const noexcept;
};
[[nodiscard]] AnimationEditorLayout animationEditorLayout(i32 width, i32 height) noexcept;

class AnimationEditor {
public:
    void open(const std::filesystem::path& directory);
    void openTarget(const std::filesystem::path& directory, AnimationTarget target);
    void tick(f32 dt);
    void pointerDown(f32 x, f32 y, u8 button, i32 w, i32 h);
    void pointerUp() noexcept;
    void pointerMove(f32 x, f32 y, f32 dx, f32 dy, i32 w, i32 h);
    void wheel(f32 amount);
    void addKey();
    void deleteKey();
    void save();
    void load();
    void acceptNumber(const std::string& text);
    void setMove(bool move) noexcept { move_ = move; }
    void togglePerspective() noexcept;
    void togglePlay() noexcept { playing_ = !playing_; }
    [[nodiscard]] bool requestExit(); // first request arms discard when dirty
    [[nodiscard]] bool confirmingExit() const noexcept { return confirmExit_; }
    [[nodiscard]] bool editingNumber() const noexcept { return field_ >= 0; }
    void cancelInput() noexcept { field_ = -1; confirmExit_ = false; }
    [[nodiscard]] glm::mat4 viewProjection(i32 w, i32 h) const;
    [[nodiscard]] glm::vec3 eye() const;
    [[nodiscard]] std::vector<JointPose> pose() const { return sampleAnimation(clip_, frame_, false); }
    [[nodiscard]] AnimationTarget target() const noexcept { return target_; }
    [[nodiscard]] const AnimationClip& clip() const noexcept { return clip_; }
    [[nodiscard]] i32 joint() const noexcept { return joint_; }
    [[nodiscard]] f32 frame() const noexcept { return frame_; }
    [[nodiscard]] i32 selectedKey() const noexcept { return selectedKey_; }
    [[nodiscard]] bool playing() const noexcept { return playing_; }
    [[nodiscard]] bool looping() const noexcept { return loop_; }
    [[nodiscard]] bool moving() const noexcept { return move_; }
    [[nodiscard]] bool firstPerson() const noexcept { return firstPerson_; }
    [[nodiscard]] bool isPlayer() const noexcept { return target_ == AnimationTarget::PlayerIdle || target_ == AnimationTarget::PlayerWalk; }
    [[nodiscard]] i32 jointCount() const;
    [[nodiscard]] i32 jointIndex(i32 row) const;
    [[nodiscard]] std::vector<glm::mat4> previewPlayerRig() const;
    [[nodiscard]] glm::mat4 previewTool() const;
    [[nodiscard]] bool dirty() const noexcept { return dirty_; }
    [[nodiscard]] f32 speed() const noexcept { return speed_; }
    [[nodiscard]] const std::string& status() const noexcept { return status_; }
    [[nodiscard]] i32 activeField() const noexcept { return field_; }
    [[nodiscard]] glm::vec3 jointOrigin() const;
private:
    void chooseTarget(AnimationTarget target);
    void commitPose(const std::vector<JointPose>& p);
    AnimationTarget target_ = AnimationTarget::PlayerIdle;
    AnimationClip clip_ = makeAnimationClip(target_);
    std::filesystem::path directory_;
    i32 joint_ = 0, selectedKey_ = 0, field_ = -1, drag_ = -1, axis_ = -1;
    f32 frame_ = 0, speed_ = 1, yaw_ = 0.7f, pitch_ = 0.25f, distance_ = 3.5f;
    glm::vec3 focus_{0, .9f, 0};
    glm::vec2 axisScreen_{1, -1};
    bool playing_ = false, move_ = true, dirty_ = false, confirmExit_ = false, loop_ = true, firstPerson_ = false;
    std::string status_;
};
} // namespace voxel
