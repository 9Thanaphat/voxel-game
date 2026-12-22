#include "world/AnimationSystem.hpp"

#include <glm/gtc/matrix_transform.hpp>
#include <glm/gtc/quaternion.hpp>
#include <algorithm>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <string>

namespace voxel {
const char* animationName(AnimationTarget target) noexcept {
    constexpr std::array names{"player_idle", "player_walk", "axe", "pickaxe", "shovel", "chisel"};
    const auto i = static_cast<std::size_t>(target);
    return i < names.size() ? names[i] : "unknown";
}

const std::vector<RigNode>& animationRig(AnimationTarget target) {
    static const glm::vec3 skin{0.69f, 0.46f, 0.32f}, hair{0.22f, 0.12f, 0.065f};
    static const glm::vec3 shirt{0.30f, 0.38f, 0.24f}, pants{0.27f, 0.25f, 0.19f}, boot{0.30f, 0.18f, 0.10f};
    static const glm::vec3 linen{.57f,.48f,.34f};
    static const std::vector<RigNode> player{
        {"Root", -1, {}, {}, {}, {}},
        {"Torso", 0, {0, .84f, 0}, {0, 0, 0}, {.48f, .57f, .28f}, shirt},
        {"Head", 1, {0, .55f, 0}, {0, 0, 0}, {.38f, .34f, .34f}, skin},
        {"Hair", 2, {0, .29f, 0}, {0, 0, 0}, {.40f, .13f, .37f}, hair},
        {"Backpack", 1, {0, .07f, -.23f}, {0, 0, 0}, {.36f, .43f, .18f}, boot},
        {"Left arm", 1, {.34f, .52f, 0}, {0, -.27f, 0}, {.18f, .27f, .23f}, shirt},
        {"Left elbow", 5, {0, -.26f, 0}, {0, -.23f, 0}, {.16f, .23f, .19f}, linen},
        {"Right arm", 1, {-.34f, .52f, 0}, {0, -.27f, 0}, {.18f, .27f, .23f}, shirt},
        {"Right elbow", 7, {0, -.26f, 0}, {0, -.23f, 0}, {.16f, .23f, .19f}, linen},
        {"Left thigh", 0, {.125f, .84f, 0}, {0, -.41f, 0}, {.21f, .41f, .24f}, pants},
        {"Left knee", 9, {0, -.40f, 0}, {0, -.31f, 0}, {.19f, .32f, .21f}, pants},
        {"Left foot", 10, {0, -.44f, .035f}, {0, 0, 0}, {.22f, .15f, .33f}, boot},
        {"Right thigh", 0, {-.125f, .84f, 0}, {0, -.41f, 0}, {.21f, .41f, .24f}, pants},
        {"Right knee", 12, {0, -.40f, 0}, {0, -.31f, 0}, {.19f, .32f, .21f}, pants},
        {"Right foot", 13, {0, -.44f, .035f}, {0, 0, 0}, {.22f, .15f, .33f}, boot},
    };
    static const std::vector<RigNode> tool{{"Tool", -1, {}, {}, {}, {}}};
    return target == AnimationTarget::PlayerIdle || target == AnimationTarget::PlayerWalk ? player : tool;
}

const std::vector<RigDetail>& playerDetails() {
    static const std::vector<RigDetail> details = [] {
        const glm::vec3 leather{.32f,.19f,.10f}, edge{.45f,.28f,.14f}, dark{.16f,.105f,.065f};
        const glm::vec3 linen{.65f,.55f,.38f}, trim{.48f,.43f,.24f}, brass{.63f,.47f,.20f};
        const glm::vec3 cloth{.30f,.38f,.24f};
        const glm::vec3 skin{.69f,.46f,.32f}, hair{.22f,.12f,.065f}, highlight{.31f,.17f,.08f};
        std::vector<RigDetail> d;
        const auto add=[&](std::size_t n,glm::vec3 p,glm::vec3 s,glm::vec3 c,glm::vec3 r=glm::vec3{0}) {
            d.push_back({n,p,s,c,r});
        };
        // Woven hem, collar, leather belt and buckle.
        add(1,{0,-.015f,0},{.51f,.085f,.30f},trim);
        add(1,{0,.10f,0},{.50f,.075f,.30f},leather);
        add(1,{0,.112f,.16f},{.10f,.055f,.028f},brass);
        add(1,{0,.52f,0},{.30f,.085f,.29f},linen);
        add(1,{-.19f,.43f,.15f},{.045f,.32f,.025f},edge,{0,0,-18});
        add(1,{.19f,.43f,.15f},{.045f,.32f,.025f},edge,{0,0,18});
        for (const f32 y : {.24f,.34f,.44f}) add(1,{0,y,.151f},{.035f,.035f,.025f},brass);
        add(1,{.26f,.04f,-.02f},{.12f,.19f,.17f},leather);
        add(1,{.26f,.16f,-.02f},{.13f,.045f,.18f},edge);
        add(4,{0,.30f,-.09f},{.39f,.13f,.20f},edge);
        add(4,{0,.22f,-.105f},{.055f,.13f,.025f},brass);
        // Face, ears and layered hair.
        add(2,{0,.12f,.185f},{.075f,.09f,.065f},skin);
        add(2,{0,.055f,.175f},{.11f,.025f,.018f},edge);
        add(2,{0,.02f,-.17f},{.39f,.27f,.08f},hair);
        for (const f32 s : {-1.0f,1.0f}) {
            add(2,{s*.09f,.16f,.177f},{.065f,.048f,.025f},dark);
            add(2,{s*.09f,.22f,.177f},{.10f,.025f,.027f},hair);
            add(2,{s*.20f,.09f,0},{.055f,.12f,.11f},skin);
            add(2,{s*.185f,.17f,-.055f},{.055f,.17f,.24f},hair);
            add(3,{s*.12f,.01f,.14f},{.12f,.055f,.09f},highlight);
            add(3,{s*.18f,-.07f,-.10f},{.055f,.16f,.10f},highlight);
        }
        for (const std::size_t n : {5U,7U}) {
            add(n,{0,-.25f,0},{.19f,.055f,.24f},trim);
            add(n,{0,-.025f,0},{.19f,.055f,.245f},cloth);
        }
        for (const std::size_t n : {6U,8U}) {
            add(n,{0,-.26f,0},{.17f,.06f,.20f},edge);
            add(n,{0,-.34f,0},{.15f,.12f,.17f},skin);
            add(n,{n==6U ? -.075f : .075f,-.32f,.04f},{.06f,.085f,.08f},skin);
        }
        for (const std::size_t n : {9U,12U}) {
            add(n,{0,-.33f,.115f},{.17f,.12f,.025f},trim);
            add(n,{0,-.39f,0},{.21f,.055f,.24f},dark);
        }
        for (const std::size_t n : {10U,13U}) {
            add(n,{0,-.31f,0},{.20f,.22f,.22f},leather);
            add(n,{0,-.10f,0},{.21f,.065f,.23f},edge);
            add(n,{0,-.22f,.115f},{.065f,.05f,.025f},brass);
        }
        for (const std::size_t n : {11U,14U}) {
            add(n,{0,0,0},{.23f,.045f,.34f},dark);
            add(n,{0,.065f,.12f},{.19f,.035f,.06f},edge);
        }
        return d;
    }();
    return details;
}

AnimationClip makeAnimationClip(AnimationTarget target) {
    AnimationClip clip;
    const auto count = animationRig(target).size();
    clip.keys.push_back({0, std::vector<JointPose>(count)});
    clip.keys.push_back({24, std::vector<JointPose>(count)});
    if (target == AnimationTarget::PlayerWalk) {
        clip.keys.clear();
        for (const i32 frame : {0, 6, 12, 18, 24}) {
            std::vector<JointPose> p(count);
            const f32 swing = std::sin(static_cast<f32>(frame) * 0.2617994f) * 38.0f;
            p[5].rotation.x = swing; p[7].rotation.x = -swing;
            p[9].rotation.x = -swing; p[12].rotation.x = swing;
            p[10].rotation.x = std::max(0.0f, swing) * .6f;
            p[13].rotation.x = std::max(0.0f, -swing) * .6f;
            clip.keys.push_back({frame, std::move(p)});
        }
    } else if (target >= AnimationTarget::Axe) {
        clip.keys.clear();
        for (const i32 frame : {0, 6, 12, 18, 24}) {
            std::vector<JointPose> p(count);
            if (frame == 6) p[0].rotation.x = -25;
            if (frame == 12) p[0].rotation.x = 40;
            if (frame == 18) p[0].rotation.x = 12;
            clip.keys.push_back({frame, std::move(p)});
        }
    }
    return clip;
}

std::vector<JointPose> sampleAnimation(const AnimationClip& clip, f32 frame, bool loop) {
    if (clip.keys.empty()) return {};
    const f32 duration = static_cast<f32>(std::max(clip.frames, 1));
    frame = loop ? std::fmod(std::max(frame, 0.0f), duration) : std::clamp(frame, 0.0f, duration);
    if (frame <= static_cast<f32>(clip.keys.front().frame)) return clip.keys.front().joints;
    for (std::size_t i = 1; i < clip.keys.size(); ++i) {
        const auto& a = clip.keys[i - 1U];
        const auto& b = clip.keys[i];
        if (frame > static_cast<f32>(b.frame)) continue;
        const f32 t = (frame - static_cast<f32>(a.frame)) / static_cast<f32>(std::max(b.frame - a.frame, 1));
        auto out = a.joints;
        for (std::size_t j = 0; j < out.size(); ++j) {
            out[j].translation = glm::mix(a.joints[j].translation, b.joints[j].translation, t);
            const auto q = glm::slerp(glm::quat(glm::radians(a.joints[j].rotation)),
                                      glm::quat(glm::radians(b.joints[j].rotation)), t);
            out[j].rotation = glm::degrees(glm::eulerAngles(q));
        }
        return out;
    }
    return clip.keys.back().joints;
}

std::vector<glm::mat4> evaluateRig(AnimationTarget target, const std::vector<JointPose>& pose) {
    const auto& rig = animationRig(target);
    std::vector<glm::mat4> result;
    result.reserve(rig.size());
    for (std::size_t i = 0; i < rig.size(); ++i) {
        const JointPose p = i < pose.size() ? pose[i] : JointPose{};
        glm::mat4 local = glm::translate(glm::mat4{1}, rig[i].pivot + p.translation);
        local *= glm::mat4_cast(glm::quat(glm::radians(p.rotation)));
        result.push_back(rig[i].parent < 0 ? local : result[static_cast<std::size_t>(rig[i].parent)] * local);
    }
    return result;
}

std::vector<JointPose> playerAnimationPose(const AnimationLibrary* library,
    f32 walkPhase, f32 walkBlend, f32 actionPhase, f32 actionBlend, f32 seconds, f32 pitch) {
    const auto count = animationRig(AnimationTarget::PlayerIdle).size();
    std::vector<JointPose> idle(count), walk(count);
    const auto sample = [&](AnimationTarget target, f32 phase, bool loopingPhase, std::vector<JointPose>& out) {
        if (!library || !library->get(target)) return false;
        const auto& clip = *library->get(target);
        const f32 frame = loopingPhase ? phase / 6.2831853f * static_cast<f32>(clip.frames) : phase * 24.0f;
        out = sampleAnimation(clip, frame, true);
        return out.size() == count;
    };
    sample(AnimationTarget::PlayerIdle, seconds, false, idle);
    if (!sample(AnimationTarget::PlayerWalk, walkPhase, true, walk)) {
        const f32 gait = std::sin(walkPhase);
        walk[1].rotation = {7, gait*10, 0};
        walk[5].rotation.x = -gait*49; walk[7].rotation.x = gait*49;
        walk[9].rotation.x = gait*49; walk[12].rotation.x = -gait*49;
        walk[10].rotation.x = std::max(0.0f,-gait)*25;
        walk[13].rotation.x = std::max(0.0f,gait)*25;
    }
    const f32 blend = std::clamp(walkBlend, 0.0f, 1.0f);
    for (std::size_t i=0; i<count; ++i) {
        idle[i].translation = glm::mix(idle[i].translation, walk[i].translation, blend);
        const auto q=glm::slerp(glm::quat(glm::radians(idle[i].rotation)), glm::quat(glm::radians(walk[i].rotation)), blend);
        idle[i].rotation=glm::degrees(glm::eulerAngles(q));
    }
    const f32 attack=actionBlend*(.5f+.5f*std::cos(actionPhase));
    idle[1].rotation.y += attack*10;
    idle[7].rotation.x -= attack*95;
    idle[8].rotation.x -= attack*12;
    idle[2].rotation.x -= pitch*.65f;
    return idle;
}

glm::mat4 firstPersonRoot() {
    glm::mat4 root=glm::translate(glm::mat4{1},glm::vec3{.10f,-1.63f,-.65f});
    return glm::rotate(root,glm::pi<f32>(),glm::vec3{0,1,0});
}

std::vector<glm::mat4> firstPersonArms(const std::vector<JointPose>& pose) {
    auto corrected=pose;
    if (corrected.size() >= 9U) {
        corrected[5].rotation.x -= 48;
        corrected[7].rotation.x -= 48;
        corrected[6].rotation.x -= 12;
        corrected[8].rotation.x -= 12;
    }
    auto rig=evaluateRig(AnimationTarget::PlayerIdle,corrected);
    const auto root=firstPersonRoot();
    for (auto& joint:rig) joint=root*joint;
    return rig;
}

glm::mat4 toolGrip(const std::vector<glm::mat4>& playerRig) {
    glm::mat4 grip=glm::translate(playerRig[8],glm::vec3{0,-.33f,0});
    return glm::rotate(grip,glm::radians(110.0f),glm::vec3{1,0,0});
}

bool saveAnimation(const std::filesystem::path& path, AnimationTarget target, const AnimationClip& clip) {
    std::error_code ec;
    std::filesystem::create_directories(path.parent_path(), ec);
    if (ec) return false;
    const auto temp = path.string() + ".tmp";
    std::ofstream out(temp, std::ios::trunc);
    if (!out) return false;
    out << "VOXEL_ANIMATION_V1 " << animationName(target) << ' ' << clip.frames << ' ' << clip.keys.size() << '\n';
    out << std::setprecision(9);
    for (const auto& key : clip.keys) {
        out << key.frame << '\n';
        for (const auto& p : key.joints) {
            out << p.translation.x << ' ' << p.translation.y << ' ' << p.translation.z << ' '
                << p.rotation.x << ' ' << p.rotation.y << ' ' << p.rotation.z << '\n';
        }
    }
    out.close();
    if (!out) return false;
    std::filesystem::rename(temp, path, ec);
    if (ec) {
        // Preserve the previous file if replacement fails on Windows.
        const auto backup = path.string() + ".bak";
        ec.clear();
        std::filesystem::rename(path, backup, ec);
        if (ec) return false;
        std::filesystem::rename(temp, path, ec);
        if (ec) {
            std::error_code restoreError;
            std::filesystem::rename(backup, path, restoreError);
            return false;
        }
        std::filesystem::remove(backup, ec);
        return true;
    }
    return !ec;
}

std::optional<AnimationClip> loadAnimation(const std::filesystem::path& path, AnimationTarget target) {
    std::ifstream in(path);
    std::string magic, name;
    AnimationClip clip;
    std::size_t count = 0;
    if (!(in >> magic >> name >> clip.frames >> count) || magic != "VOXEL_ANIMATION_V1" ||
        name != animationName(target) || clip.frames < 1 || clip.frames > 240 || count < 1 || count > 241) return std::nullopt;
    const auto joints = animationRig(target).size();
    for (std::size_t i = 0; i < count; ++i) {
        AnimationKey key;
        if (!(in >> key.frame) || key.frame < 0 || key.frame > clip.frames ||
            (!clip.keys.empty() && key.frame <= clip.keys.back().frame)) return std::nullopt;
        key.joints.resize(joints);
        for (auto& p : key.joints) {
            if (!(in >> p.translation.x >> p.translation.y >> p.translation.z >>
                  p.rotation.x >> p.rotation.y >> p.rotation.z)) return std::nullopt;
            for (const f32 v : {p.translation.x, p.translation.y, p.translation.z, p.rotation.x, p.rotation.y, p.rotation.z})
                if (!std::isfinite(v) || std::abs(v) > 10000.0f) return std::nullopt;
        }
        clip.keys.push_back(std::move(key));
    }
    return clip;
}

void AnimationLibrary::reload(const std::filesystem::path& directory) {
    for (std::size_t i = 0; i < clips_.size(); ++i) {
        const auto target = static_cast<AnimationTarget>(i);
        clips_[i] = loadAnimation(directory / (std::string(animationName(target)) + ".anim"), target);
    }
}
const std::optional<AnimationClip>& AnimationLibrary::get(AnimationTarget target) const noexcept {
    return clips_[static_cast<std::size_t>(target)];
}
} // namespace voxel
