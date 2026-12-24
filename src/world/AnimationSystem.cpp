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
        {"Backpack", 1, {0, .07f, -.23f}, {0, 0, 0}, {0, 0, 0}, boot},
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

SwingStepResult stepSwingState(
    SwingState& state,
    bool triggerHeld,
    HoldStyle style,
    f32 dt) noexcept {
    SwingStepResult res{};
    if (dt <= 0.0f) {
        return res;
    }

    const bool heavy = (style == HoldStyle::TwoHanded);
    const f32 windUpDur = heavy ? 0.17f : 0.11f;
    const f32 strikeDur = heavy ? 0.09f : 0.07f;
    const f32 followDur = heavy ? 0.07f : 0.05f;
    const f32 recoverDur = heavy ? 0.16f : 0.11f;

    if (state.phase == SwingPhase::Idle) {
        state.phaseTimer = 0.0f;
        state.phaseProgress = 0.0f;
        state.impactTriggered = false;
        if (triggerHeld && style != HoldStyle::Empty) {
            state.phase = SwingPhase::WindUp;
        }
        return res;
    }

    state.phaseTimer += dt;
    switch (state.phase) {
        case SwingPhase::WindUp:
            state.phaseProgress = std::clamp(state.phaseTimer / windUpDur, 0.0f, 1.0f);
            if (state.phaseTimer >= windUpDur) {
                state.phase = SwingPhase::Strike;
                state.phaseTimer = 0.0f;
                state.phaseProgress = 0.0f;
                state.impactTriggered = false;
            }
            break;
        case SwingPhase::Strike:
            state.phaseProgress = std::clamp(state.phaseTimer / strikeDur, 0.0f, 1.0f);
            if (!state.impactTriggered && state.phaseProgress >= 0.72f) {
                state.impactTriggered = true;
                res.impactNow = true;
            }
            if (state.phaseTimer >= strikeDur) {
                if (!state.impactTriggered) {
                    state.impactTriggered = true;
                    res.impactNow = true;
                }
                state.phase = SwingPhase::FollowThrough;
                state.phaseTimer = 0.0f;
                state.phaseProgress = 0.0f;
            }
            break;
        case SwingPhase::FollowThrough:
            state.phaseProgress = std::clamp(state.phaseTimer / followDur, 0.0f, 1.0f);
            if (state.phaseTimer >= followDur) {
                state.phase = SwingPhase::Recover;
                state.phaseTimer = 0.0f;
                state.phaseProgress = 0.0f;
            }
            break;
        case SwingPhase::Recover:
            state.phaseProgress = std::clamp(state.phaseTimer / recoverDur, 0.0f, 1.0f);
            if (state.phaseTimer >= recoverDur) {
                res.finished = true;
                state.phaseTimer = 0.0f;
                state.phaseProgress = 0.0f;
                state.impactTriggered = false;
                state.phase = (triggerHeld && style != HoldStyle::Empty)
                    ? SwingPhase::WindUp
                    : SwingPhase::Idle;
            }
            break;
        case SwingPhase::Idle:
            break;
    }
    return res;
}

namespace {

// Maps Unturned 4-phase swing into signed pitch offset:
// negative = raised back (WindUp), positive = swung forward/down (Strike/FollowThrough)
[[nodiscard]] f32 evaluateSwingCurve(const SwingState& s) noexcept {
    const f32 t = std::clamp(s.phaseProgress, 0.0f, 1.0f);
    const f32 smooth = t * t * (3.0f - 2.0f * t);
    switch (s.phase) {
        case SwingPhase::Idle:
            return 0.0f;
        case SwingPhase::WindUp:
            // Ease-out pull back & up (-1.0 at peak windup)
            return -std::sin(t * 1.5707963f);
        case SwingPhase::Strike: {
            // Snappy acceleration from -1.0 -> +1.15 impact peak
            const f32 snap = t * t * (2.2f - 1.2f * t);
            return -1.0f + 2.15f * std::clamp(snap, 0.0f, 1.0f);
        }
        case SwingPhase::FollowThrough:
            // Brief heavy impact settle (+1.15 -> +0.92)
            return 1.15f - 0.23f * smooth;
        case SwingPhase::Recover:
            // Smooth return from +0.92 -> 0.0
            return 0.92f * (1.0f - smooth);
    }
    return 0.0f;
}

} // namespace

std::vector<JointPose> playerAnimationPose(const AnimationLibrary* library,
    f32 walkPhase, f32 walkBlend, f32 actionPhase, f32 actionBlend, f32 seconds, f32 pitch,
    HoldStyle holdStyle, const SwingState* swing) {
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
        const f32 s = std::sin(walkPhase);
        const f32 c = std::cos(walkPhase);
        const f32 bob = std::abs(s);

        // Smooth human stride: subtle bounce, forward lean, torso counter-twist, and relaxed bends
        walk[0].translation.y = bob * 0.048f - 0.015f;
        walk[1].rotation = {5.5f + std::abs(c) * 1.8f, s * 6.5f, -s * 2.4f};
        walk[2].rotation = {-3.0f, -s * 4.5f, s * 1.2f};

        // Opposite arm swing with natural forward elbow bend
        walk[5].rotation = {-s * 34.0f, 0.0f, -4.0f};
        walk[6].rotation.x = -14.0f - std::max(0.0f, s) * 24.0f;
        walk[7].rotation = { s * 34.0f, 0.0f,  4.0f};
        walk[8].rotation.x = -14.0f - std::max(0.0f, -s) * 24.0f;

        // Smooth leg stride with knee bend on lift/trailing phase
        walk[9].rotation.x  =  s * 38.0f;
        walk[10].rotation.x =  6.0f + std::max(0.0f, -s) * 42.0f;
        walk[11].rotation.x = -s * 10.0f;

        walk[12].rotation.x = -s * 38.0f;
        walk[13].rotation.x =  6.0f + std::max(0.0f,  s) * 42.0f;
        walk[14].rotation.x =  s * 10.0f;
    }
    const f32 blend = std::clamp(walkBlend, 0.0f, 1.0f);
    for (std::size_t i=0; i<count; ++i) {
        idle[i].translation = glm::mix(idle[i].translation, walk[i].translation, blend);
        const auto q=glm::slerp(glm::quat(glm::radians(idle[i].rotation)), glm::quat(glm::radians(walk[i].rotation)), blend);
        idle[i].rotation=glm::degrees(glm::eulerAngles(q));
    }

    const bool useSwing = (swing != nullptr && swing->phase != SwingPhase::Idle);
    const f32 curve = useSwing ? evaluateSwingCurve(*swing) : 0.0f;

    if (holdStyle == HoldStyle::TwoHanded) {
        // Third-person 2H ready stance: arms angled forward-inward gripping the long handle
        idle[5].rotation.x = -38.0f;
        idle[5].rotation.y = -28.0f;
        idle[5].rotation.z = -18.0f;
        idle[6].rotation.x = -24.0f;

        idle[7].rotation.x = -46.0f;
        idle[7].rotation.y = 14.0f;
        idle[7].rotation.z = 12.0f;
        idle[8].rotation.x = -22.0f;

        if (useSwing) {
            const f32 raise = std::max(0.0f, -curve);
            const f32 chop = std::max(0.0f, curve);
            idle[1].rotation.y += (chop * 14.0f - raise * 14.0f);
            idle[5].rotation.x += (-raise * 46.0f + chop * 36.0f);
            idle[7].rotation.x += (-raise * 50.0f + chop * 40.0f);
            idle[6].rotation.x += (-raise * 16.0f + chop * 12.0f);
            idle[8].rotation.x += (-raise * 18.0f + chop * 14.0f);
        }
    } else if (holdStyle == HoldStyle::DualChiselHammer) {
        idle[5].rotation.x = -44.0f;
        idle[5].rotation.y = -18.0f;
        idle[6].rotation.x = -20.0f;

        idle[7].rotation.x = -48.0f;
        idle[7].rotation.y = 16.0f;
        idle[8].rotation.x = -24.0f;

        if (useSwing) {
            const f32 raise = std::max(0.0f, -curve);
            const f32 strike = std::max(0.0f, curve);
            idle[7].rotation.x += (-raise * 42.0f + strike * 34.0f);
            idle[8].rotation.x += (-raise * 20.0f + strike * 16.0f);
            idle[5].rotation.x += strike * 5.0f;
        }
    } else if (holdStyle == HoldStyle::OneHanded) {
        idle[7].rotation.x = -42.0f;
        idle[8].rotation.x = -16.0f;
        if (useSwing) {
            const f32 raise = std::max(0.0f, -curve);
            const f32 strike = std::max(0.0f, curve);
            idle[7].rotation.x += (-raise * 24.0f + strike * 28.0f);
            idle[8].rotation.x += (-raise * 10.0f + strike * 12.0f);
        }
    } else {
        const f32 attack = actionBlend * (.5f + .5f * std::cos(actionPhase));
        idle[1].rotation.y += attack * 10.0f;
        idle[7].rotation.x -= attack * 95.0f;
        idle[8].rotation.x -= attack * 12.0f;
    }

    idle[2].rotation.x -= pitch * .65f;
    return idle;
}

glm::mat4 firstPersonRoot() {
    glm::mat4 root=glm::translate(glm::mat4{1},glm::vec3{0.0f,-1.62f,-.38f});
    return glm::rotate(root,glm::pi<f32>(),glm::vec3{0,1,0});
}

std::vector<glm::mat4> firstPersonArms(
    const std::vector<JointPose>& pose,
    HoldStyle holdStyle,
    const SwingState* swing,
    f32 walkPhase,
    f32 walkBlend) {
    // Dedicated camera-space FPS viewmodel rig (never double-stacks 3P shoulder pitch!)
    const auto count = animationRig(AnimationTarget::PlayerIdle).size();
    std::vector<JointPose> fp(count);

    const f32 wb = std::clamp(walkBlend, 0.0f, 1.0f);
    const f32 bobX = std::sin(walkPhase) * 0.018f * wb;
    const f32 bobY = std::abs(std::cos(walkPhase)) * 0.016f * wb;

    const bool useSwing = (swing != nullptr && swing->phase != SwingPhase::Idle);
    const f32 curve = useSwing ? evaluateSwingCurve(*swing) : 0.0f;
    const f32 raise = std::max(0.0f, -curve); // [0..1] WindUp (pull back & up)
    const f32 chop  = std::max(0.0f,  curve); // [0..1.15] Strike / FollowThrough

    if (holdStyle == HoldStyle::TwoHanded) {
        // Unturned-style 2-handed diagonal stance (Axe / Pickaxe / Shovel):
        // Held comfortably in the lower-right third so the center crosshair stays 100% clear!
        // Note: in local rig space (rotated 180° Y in firstPersonRoot), +X is screen-LEFT, -X is screen-RIGHT.
        fp[5].translation = glm::vec3{-0.06f + bobX, -0.11f - bobY, 0.08f};
        fp[5].rotation    = glm::vec3{-52.0f, -38.0f, -26.0f};
        fp[6].rotation    = glm::vec3{-20.0f, -10.0f, -8.0f};

        fp[7].translation = glm::vec3{-0.16f + bobX, -0.06f - bobY, 0.03f};
        fp[7].rotation    = glm::vec3{-58.0f, 8.0f, 16.0f};
        fp[8].rotation    = glm::vec3{-14.0f, 4.0f, 4.0f};

        if (useSwing) {
            // WindUp: both hands lift & cock back-right TOGETHER (left hand stays glued to shaft!)
            // Strike: dramatic forward-diagonal Unturned slash LEFTWARD across center screen ABOVE hotbar!
            fp[5].translation += glm::vec3{-raise * 0.19f + chop * 0.16f, raise * 0.04f + chop * 0.04f, -raise * 0.04f + chop * 0.16f};
            fp[7].translation += glm::vec3{-raise * 0.12f + chop * 0.14f, raise * 0.06f + chop * 0.04f, -raise * 0.04f + chop * 0.20f};

            fp[5].rotation.x += -raise * 18.0f - chop * 8.0f;
            fp[5].rotation.y +=  raise * 10.0f + chop * 26.0f;
            fp[5].rotation.z += -raise * 14.0f - chop * 22.0f;
            fp[6].rotation.x += -raise * 8.0f  + chop * 16.0f;

            fp[7].rotation.x += -raise * 22.0f - chop * 10.0f;
            fp[7].rotation.y +=  raise * 16.0f + chop * 30.0f;
            fp[7].rotation.z += -raise * 16.0f - chop * 34.0f;
            fp[8].rotation.x += -raise * 10.0f + chop * 24.0f;
        }
    } else if (holdStyle == HoldStyle::DualChiselHammer) {
        // Left hand braces Chisel cleanly to the left of crosshair; Right hand holds Hammer ready on the right!
        fp[5].translation = glm::vec3{0.15f + bobX * 0.7f, -0.06f - bobY, 0.06f};
        fp[5].rotation    = glm::vec3{-60.0f, -18.0f, -12.0f};
        fp[6].rotation    = glm::vec3{-12.0f, -6.0f, -4.0f};

        fp[7].translation = glm::vec3{-0.14f + bobX, -0.05f - bobY, 0.04f};
        fp[7].rotation    = glm::vec3{-62.0f, 16.0f, 14.0f};
        fp[8].rotation    = glm::vec3{-16.0f, 6.0f, 4.0f};

        if (useSwing) {
            // Right hand cocks Hammer up-right then snaps sharply LEFTWARD onto the Chisel in full view!
            fp[7].translation += glm::vec3{-raise * 0.08f + chop * 0.14f, raise * 0.06f + chop * 0.04f, -raise * 0.03f + chop * 0.10f};
            fp[7].rotation.x += -raise * 18.0f - chop * 6.0f;
            fp[7].rotation.y +=  raise * 10.0f + chop * 26.0f;
            fp[7].rotation.z += -raise * 10.0f - chop * 34.0f;
            fp[8].rotation.x += -raise * 10.0f + chop * 14.0f;

            fp[5].translation.z += chop * 0.03f;
            fp[5].rotation.x += chop * 3.0f;
        }
    } else if (holdStyle == HoldStyle::OneHanded) {
        // True 1-handed FPS stance: Right hand holds Torch/Item comfortably; Left arm tucked cleanly out of view
        fp[5].translation = glm::vec3{0.42f, -0.45f, -0.12f};
        fp[5].rotation    = glm::vec3{-10.0f, 0.0f, -8.0f};

        fp[7].translation = glm::vec3{-0.12f + bobX, -0.05f - bobY, 0.04f};
        fp[7].rotation    = glm::vec3{-60.0f, 10.0f, 10.0f};
        fp[8].rotation    = glm::vec3{-14.0f, 4.0f, 4.0f};

        if (useSwing) {
            fp[7].translation += glm::vec3{chop * 0.05f, raise * 0.04f - chop * 0.03f, chop * 0.06f};
            fp[7].rotation.x += -raise * 14.0f + chop * 16.0f;
            fp[8].rotation.x += -raise * 6.0f + chop * 6.0f;
        }
    } else {
        // Empty-handed symmetrical idle stance (preserves subtle pose motion)
        if (pose.size() == count) {
            fp = pose;
        }
        fp[5].translation.x += 0.26f;
        fp[7].translation.x -= 0.26f;
        fp[5].rotation.x -= 56.0f;
        fp[7].rotation.x -= 56.0f;
        fp[5].rotation.z -= 16.0f;
        fp[7].rotation.z += 16.0f;
        fp[6].rotation.x -= 14.0f;
        fp[8].rotation.x -= 14.0f;
        fp[6].rotation.z -= 6.0f;
        fp[8].rotation.z += 6.0f;
    }

    auto rig=evaluateRig(AnimationTarget::PlayerIdle,fp);
    const auto root=firstPersonRoot();
    for (auto& joint:rig) joint=root*joint;
    return rig;
}

glm::mat4 toolGrip(const std::vector<glm::mat4>& playerRig) {
    glm::mat4 grip=glm::translate(playerRig[8],glm::vec3{0,-.33f,0});
    grip=glm::rotate(grip,glm::radians(110.0f),glm::vec3{1,0,0});
    // Tool profiles are authored along +X (axe blade) / ±X (pickaxe head);
    // rotate -90° around Y so the blade/head points forward along player +Z.
    return glm::rotate(grip,glm::radians(-90.0f),glm::vec3{0,1,0});
}

glm::mat4 leftToolGrip(const std::vector<glm::mat4>& playerRig) {
    glm::mat4 grip=glm::translate(playerRig[6],glm::vec3{0,-.33f,0});
    grip=glm::rotate(grip,glm::radians(102.0f),glm::vec3{1,0,0});
    return glm::rotate(grip,glm::radians(-90.0f),glm::vec3{0,1,0});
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
