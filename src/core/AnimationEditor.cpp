#include "core/AnimationEditor.hpp"
#include <glm/gtc/matrix_transform.hpp>
#include <glm/gtc/quaternion.hpp>
#include <algorithm>
#include <cmath>
#include <cstdlib>

namespace voxel {
AnimationEditorLayout animationEditorLayout(i32 w, i32 h) noexcept {
    const f32 fw = static_cast<f32>(std::max(w, 640)), fh = static_cast<f32>(std::max(h, 480));
    const f32 left = 228, right = 276, bottom = 158, top = 56;
    return {{left, top, fw-left-right, fh-top-bottom}, {0, top, left, fh-top-bottom},
            {fw-right, top, right, fh-top-bottom}, {0, fh-bottom, fw, bottom}};
}
UiRect AnimationEditorLayout::target(i32 i) const noexcept {
    const f32 step=std::min(148.0f,(timeline.w-196.0f)/6.0f);
    return {8.0f+static_cast<f32>(i)*step,8,step-6,38};
}
UiRect AnimationEditorLayout::joint(i32 i) const noexcept { return {8, hierarchy.y+42+static_cast<f32>(i)*25, 212, 23}; }
UiRect AnimationEditorLayout::field(i32 i) const noexcept { return {properties.x+14, properties.y+64+static_cast<f32>(i)*40, 248, 34}; }
UiRect AnimationEditorLayout::control(i32 i) const noexcept {
    if (i == 11) return {timeline.w-88, 8, 80, 38};
    if (i == 12) return {timeline.w-178, 8, 82, 38};
    const f32 step=std::min(110.0f,(timeline.w-16.0f)/11.0f);
    return {8+static_cast<f32>(i)*step, timeline.y+10, step-6, 32};
}
f32 AnimationEditorLayout::frameX(f32 f, i32 duration) const noexcept {
    return 18+(timeline.w-36)*f/static_cast<f32>(std::max(duration, 1));
}
i32 AnimationEditorLayout::frameAt(f32 x, i32 duration) const noexcept {
    return std::clamp(static_cast<i32>(std::round((x-18)/std::max(timeline.w-36, 1.0f)*static_cast<f32>(duration))), 0, duration);
}
void AnimationEditor::open(const std::filesystem::path& directory) {
    directory_ = directory; dirty_ = false; confirmExit_ = false; chooseTarget(AnimationTarget::PlayerIdle);
}
void AnimationEditor::openTarget(const std::filesystem::path& directory, AnimationTarget target) {
    open(directory);
    if (target<AnimationTarget::Count) chooseTarget(target);
}
void AnimationEditor::chooseTarget(AnimationTarget target) {
    target_ = target; joint_ = 0; frame_ = 0; selectedKey_ = 0; playing_ = false; field_ = -1;
    focus_ = {0,.9f,0};
    distance_ = 3.5f;
    if (firstPerson_ && isPlayer()) joint_=7;
    clip_ = makeAnimationClip(target);
    if (auto saved = loadAnimation(directory_/(std::string(animationName(target))+".anim"), target)) clip_ = std::move(*saved);
    dirty_ = false; confirmExit_ = false; status_ = "Ready";
}
void AnimationEditor::tick(f32 dt) {
    if (playing_) {
        frame_ += dt*24*speed_;
        if (frame_ > static_cast<f32>(clip_.frames)) {
            if (loop_) frame_ = std::fmod(frame_, static_cast<f32>(clip_.frames));
            else { frame_ = static_cast<f32>(clip_.frames); playing_ = false; }
        }
    }
}
glm::vec3 AnimationEditor::eye() const {
    if (firstPerson_) return {0,0,0};
    return focus_ + distance_*glm::vec3{std::cos(pitch_)*std::sin(yaw_), std::sin(pitch_), std::cos(pitch_)*std::cos(yaw_)};
}
glm::mat4 AnimationEditor::viewProjection(i32 w, i32 h) const {
    const auto l = animationEditorLayout(w,h);
    const auto projection=glm::perspective(glm::radians(firstPerson_ ? 70.0f : 45.0f),
        std::max(l.viewport.w,1.0f)/std::max(l.viewport.h,1.0f), .05f, 100.0f);
    return firstPerson_ ? projection : projection*glm::lookAt(eye(), focus_, glm::vec3{0,1,0});
}
void AnimationEditor::togglePerspective() noexcept {
    firstPerson_=!firstPerson_; drag_=-1; axis_=-1;
    if (firstPerson_ && isPlayer() && (joint_<5 || joint_>8)) joint_=7;
    status_=firstPerson_ ? "FPS preview" : "TPS preview";
}
i32 AnimationEditor::jointCount() const {
    return firstPerson_ && isPlayer() ? 4 : static_cast<i32>(animationRig(target_).size());
}
i32 AnimationEditor::jointIndex(i32 row) const {
    return firstPerson_ && isPlayer() ? row+5 : row;
}
std::vector<glm::mat4> AnimationEditor::previewPlayerRig() const {
    const f32 phase=frame_/static_cast<f32>(std::max(clip_.frames,1))*6.2831853f;
    auto p=isPlayer() ? pose() : playerAnimationPose(nullptr,0,0,phase,1,0,0);
    return firstPerson_ ? firstPersonArms(p) : evaluateRig(AnimationTarget::PlayerIdle,p);
}
glm::mat4 AnimationEditor::previewTool() const {
    return toolGrip(previewPlayerRig())*evaluateRig(target_,pose())[0];
}
glm::vec3 AnimationEditor::jointOrigin() const {
    if (!isPlayer()) return glm::vec3(previewTool()[3]);
    const auto matrices = previewPlayerRig();
    return glm::vec3(matrices[static_cast<std::size_t>(joint_)][3]);
}
void AnimationEditor::commitPose(const std::vector<JointPose>& p) {
    const i32 f = static_cast<i32>(std::round(frame_));
    auto it = std::lower_bound(clip_.keys.begin(), clip_.keys.end(), f, [](const AnimationKey& k, i32 v){ return k.frame < v; });
    if (it != clip_.keys.end() && it->frame == f) it->joints = p;
    else it = clip_.keys.insert(it, AnimationKey{f, p});
    selectedKey_ = static_cast<i32>(it - clip_.keys.begin()); frame_ = static_cast<f32>(f); dirty_ = true; playing_ = false;
}
void AnimationEditor::addKey() { commitPose(pose()); status_ = "Keyframe added"; }
void AnimationEditor::deleteKey() {
    if (selectedKey_ < 0 || clip_.keys.size() <= 1) return;
    clip_.keys.erase(clip_.keys.begin()+selectedKey_);
    selectedKey_ = -1; dirty_ = true; status_ = "Keyframe deleted";
}
void AnimationEditor::save() {
    if (saveAnimation(directory_/(std::string(animationName(target_))+".anim"), target_, clip_)) {
        dirty_ = false; status_ = "Saved";
    } else status_ = "Save failed";
}
void AnimationEditor::load() {
    if (dirty_ && status_ != "Load again to discard edits") { status_ = "Load again to discard edits"; return; }
    const auto data = loadAnimation(directory_/(std::string(animationName(target_))+".anim"), target_);
    if (!data) { status_ = "No valid saved clip"; return; }
    clip_ = *data; frame_ = 0; selectedKey_ = 0; playing_ = false; dirty_ = false; status_ = "Loaded";
}
bool AnimationEditor::requestExit() {
    if (dirty_ && !confirmExit_) { confirmExit_ = true; status_ = "Esc again to discard, Ctrl+S to save"; return false; }
    confirmExit_ = false; return true;
}
void AnimationEditor::acceptNumber(const std::string& text) {
    if (field_ < 0) return;
    try {
        const f32 value = std::stof(text);
        if (!std::isfinite(value) || std::abs(value) > 10000) throw std::out_of_range("value");
        auto p = pose(); auto& v = move_ ? p[static_cast<std::size_t>(joint_)].translation : p[static_cast<std::size_t>(joint_)].rotation;
        v[field_] = value; commitPose(p); status_ = "Value updated";
    } catch (const std::exception&) { status_ = "Invalid number"; }
    field_ = -1;
}
void AnimationEditor::pointerUp() noexcept { drag_ = -1; axis_ = -1; }
void AnimationEditor::pointerDown(f32 x, f32 y, u8 button, i32 w, i32 h) {
    const auto l = animationEditorLayout(w,h);
    field_ = -1;
    if (button == 2 && l.viewport.contains(x,y)) { drag_ = 0; return; }
    if (button == 3 && l.viewport.contains(x,y)) { drag_ = 1; return; }
    if (button != 1) return;
    for (i32 i=0; i<static_cast<i32>(kAnimationTargetCount); ++i) if (l.target(i).contains(x,y)) {
        if (dirty_) status_ = "Save or load before switching"; else chooseTarget(static_cast<AnimationTarget>(i));
        return;
    }
    for (i32 i=0; i<jointCount(); ++i)
        if (l.joint(i).contains(x,y)) { joint_ = jointIndex(i); return; }
    for (i32 i=0; i<3; ++i) if (l.field(i).contains(x,y)) { field_ = i; return; }
    if (l.control(11).contains(x,y)) { confirmExit_ = true; status_ = "Press Esc to return"; return; }
    if (l.control(12).contains(x,y)) { togglePerspective(); return; }
    for (i32 i=0; i<=10; ++i) if (l.control(i).contains(x,y)) {
        switch(i) {
            case 0: togglePlay(); break; case 1: addKey(); break; case 2: deleteKey(); break;
            case 3: move_=true; break; case 4: move_=false; break; case 5: save(); break; case 6: load(); break;
            case 7: speed_ = speed_ >= 2 ? .5f : speed_*2; break;
            case 8: case 9: {
                const i32 next = std::clamp(clip_.frames+(i==8 ? -1 : 1), 1, 240);
                if (next >= clip_.keys.back().frame) { clip_.frames = next; frame_ = std::min(frame_, static_cast<f32>(next)); dirty_=true; }
                break;
            }
            case 10: loop_=!loop_; break;
            default: break;
        }
        return;
    }
    if (y >= l.timeline.y+42) {
        playing_=false; frame_=static_cast<f32>(l.frameAt(x,clip_.frames)); selectedKey_=-1;
        for (std::size_t i=0; i<clip_.keys.size(); ++i) if (std::abs(l.frameX(static_cast<f32>(clip_.keys[i].frame),clip_.frames)-x)<8) {
            selectedKey_=static_cast<i32>(i); frame_=static_cast<f32>(clip_.keys[i].frame); drag_=2; return;
        }
        drag_=3; return;
    }
    if (l.viewport.contains(x,y)) {
        const auto project = [&](glm::vec3 p) {
            const glm::vec4 c = viewProjection(w,h)*glm::vec4(p,1);
            const glm::vec2 n = glm::vec2(c)/c.w;
            return glm::vec2{l.viewport.x+(n.x+1)*l.viewport.w*.5f, l.viewport.y+(1-n.y)*l.viewport.h*.5f};
        };
        const glm::vec3 origin = jointOrigin(); const glm::vec2 a = project(origin);
        for (i32 i=0; i<3; ++i) {
            if (!move_) {
                for (i32 j=0;j<32;++j) {
                    const auto ring = [&](i32 k) {
                        const f32 angle=static_cast<f32>(k)*.19634954f;
                        glm::vec3 p{0}; p[(i+1)%3]=std::cos(angle)*.35f; p[(i+2)%3]=std::sin(angle)*.35f;
                        return project(origin+p);
                    };
                    const glm::vec2 start=ring(j), d=ring(j+1)-start;
                    const f32 t=std::clamp(glm::dot(glm::vec2{x,y}-start,d)/std::max(glm::dot(d,d),.001f),0.0f,1.0f);
                    if (glm::length(glm::vec2{x,y}-(start+d*t))<8) {
                        axis_=i; drag_=4; playing_=false; return;
                    }
                }
                continue;
            }
            glm::vec3 dir{0}; dir[i]=.35f;
            const glm::vec2 b=project(origin+dir), d=b-a;
            const f32 t=std::clamp(glm::dot(glm::vec2{x,y}-a,d)/std::max(glm::dot(d,d),.001f),0.0f,1.0f);
            if (glm::length(glm::vec2{x,y}-(a+d*t))<12) {
                axis_=i; axisScreen_=d/std::max(glm::length(d),1.0f); drag_=4; playing_=false; return;
            }
        }
    }
}
void AnimationEditor::pointerMove(f32 x, f32, f32 dx, f32 dy, i32 w, i32 h) {
    const auto l=animationEditorLayout(w,h);
    if (drag_==0 && !firstPerson_) { yaw_-=dx*.008f; pitch_=std::clamp(pitch_+dy*.008f,-1.4f,1.4f); }
    if (drag_==1 && !firstPerson_) {
        const glm::vec3 right = glm::normalize(glm::cross(glm::normalize(focus_-eye()), glm::vec3{0,1,0}));
        focus_ += (-right*dx + glm::vec3{0,dy,0})*(distance_*.0015f);
    }
    if (drag_==3) frame_=static_cast<f32>(l.frameAt(x,clip_.frames));
    if (drag_==2 && selectedKey_>=0) {
        const auto i=static_cast<std::size_t>(selectedKey_);
        const i32 lo=i==0 ? 0 : clip_.keys[i-1].frame+1;
        const i32 hi=i+1==clip_.keys.size() ? clip_.frames : clip_.keys[i+1].frame-1;
        clip_.keys[i].frame=std::clamp(l.frameAt(x,clip_.frames),lo,hi);
        frame_=static_cast<f32>(clip_.keys[i].frame); dirty_=true;
    }
    if (drag_==4 && axis_>=0) {
        auto p=pose();
        auto& joint=p[static_cast<std::size_t>(joint_)];
        const i32 parent=animationRig(target_)[static_cast<std::size_t>(joint_)].parent;
        glm::mat4 parentMatrix{1};
        if (!isPlayer()) parentMatrix=toolGrip(previewPlayerRig());
        else if (parent>=0) parentMatrix=previewPlayerRig()[static_cast<std::size_t>(parent)];
        else if (firstPerson_) parentMatrix=firstPersonRoot();
        glm::vec3 worldAxis{0}; worldAxis[axis_]=1;
        const glm::vec3 localAxis=glm::transpose(glm::mat3(parentMatrix))*worldAxis;
        if (move_) joint.translation += localAxis * glm::dot(glm::vec2{dx,dy},axisScreen_) * distance_*.002f;
        else {
            const auto q=glm::angleAxis(glm::radians((dx-dy)*.6f),glm::normalize(localAxis)) *
                glm::quat(glm::radians(joint.rotation));
            joint.rotation=glm::degrees(glm::eulerAngles(q));
        }
        commitPose(p);
    }
}
void AnimationEditor::wheel(f32 amount) {
    if (!firstPerson_) distance_=std::clamp(distance_*std::exp(-amount*.15f),.5f,30.0f);
}
} // namespace voxel
