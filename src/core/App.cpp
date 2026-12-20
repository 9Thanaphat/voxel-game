#include "core/App.hpp"
#include "ecs/Components.hpp"
#include "gfx/DebugCallback.hpp"
#include "world/MobSystem.hpp"
#include "world/Physics.hpp"

#include <glad/gl.h>
#include <glm/glm.hpp>

#include <algorithm>
#include <array>
#include <cstdio>
#include <filesystem>
#include <stdexcept>
#include <string>

namespace voxel {

namespace {

[[nodiscard]] DaylightState daylightForPreset(i32 preset) noexcept {
    switch (preset % 3) {
        case 1: // Sunset
            return DaylightState{
                glm::vec3{0.78f, 0.44f, 0.34f},
                glm::normalize(glm::vec3{0.92f, 0.22f, 0.30f}),
                0.55f,
            };
        case 2: // Night
            return DaylightState{
                glm::vec3{0.05f, 0.07f, 0.14f},
                glm::normalize(glm::vec3{-0.35f, 0.70f, -0.45f}),
                0.10f,
            };
        default: // Day
            return DaylightState{
                glm::vec3{0.56f, 0.78f, 0.96f},
                glm::normalize(glm::vec3{0.55f, 0.80f, 0.35f}),
                1.00f,
            };
    }
}

[[nodiscard]] const char* timePresetName(i32 preset) noexcept {
    switch (preset % 3) {
        case 1: return "SUNSET";
        case 2: return "NIGHT";
        default: return "DAY";
    }
}

[[nodiscard]] std::filesystem::path resolveShaderDir() {
    const std::filesystem::path localDir = std::filesystem::current_path() / "assets" / "shaders";
    if (std::filesystem::exists(localDir / "voxel.vert")) {
        return localDir;
    }

    if (const char* basePath = SDL_GetBasePath()) {
        const std::filesystem::path exeDir =
            std::filesystem::path(basePath) / "assets" / "shaders";
        if (std::filesystem::exists(exeDir / "voxel.vert")) {
            return exeDir;
        }
    }

#ifdef VOXEL_ASSETS_DIR
    const std::filesystem::path sourceDir = std::filesystem::path(VOXEL_ASSETS_DIR) / "shaders";
    if (std::filesystem::exists(sourceDir / "voxel.vert")) {
        return sourceDir;
    }
#endif

    throw std::runtime_error("Could not locate assets/shaders/voxel.vert");
}

[[nodiscard]] SdlSession initSdlWithGlAttributes() {
    SdlSession sdl(SDL_INIT_VIDEO);

    SDL_GL_SetAttribute(SDL_GL_CONTEXT_MAJOR_VERSION, 4);
    SDL_GL_SetAttribute(SDL_GL_CONTEXT_MINOR_VERSION, 6);
    SDL_GL_SetAttribute(SDL_GL_CONTEXT_PROFILE_MASK, SDL_GL_CONTEXT_PROFILE_CORE);
    SDL_GL_SetAttribute(SDL_GL_DOUBLEBUFFER, 1);
    SDL_GL_SetAttribute(SDL_GL_DEPTH_SIZE, 24);
    SDL_GL_SetAttribute(SDL_GL_STENCIL_SIZE, 8);

#ifndef NDEBUG
    SDL_GL_SetAttribute(SDL_GL_CONTEXT_FLAGS, SDL_GL_CONTEXT_DEBUG_FLAG);
#endif

    return sdl;
}

} // namespace

App::App(const AppConfig& config)
    : config_(config),
      viewportWidth_(config.windowWidth),
      viewportHeight_(config.windowHeight),
      sdl_(initSdlWithGlAttributes()),
      window_(
          "Voxel Game (C++20 / SDL3 / OpenGL 4.6 / EnTT)",
          config.windowWidth,
          config.windowHeight,
          SDL_WINDOW_OPENGL | SDL_WINDOW_RESIZABLE |
              (config.smokeTest ? SDL_WINDOW_HIDDEN : 0U)),
      glContext_(window_.get()) {
    if (!SDL_GL_MakeCurrent(window_.get(), glContext_.get())) {
        throw std::runtime_error(
            std::string("SDL_GL_MakeCurrent failed: ") + SDL_GetError());
    }

    const int glVersion = gladLoadGL([](const char* name) -> GLADapiproc {
        return reinterpret_cast<GLADapiproc>(SDL_GL_GetProcAddress(name));
    });
    if (glVersion == 0) {
        throw std::runtime_error("gladLoadGL failed: OpenGL 4.6 Core context unavailable");
    }

    SDL_GL_SetSwapInterval(config_.smokeTest ? 0 : 1);

#ifndef NDEBUG
    gl::enableDebugOutput();
#endif

    const auto* glRenderer = reinterpret_cast<const char*>(glGetString(GL_RENDERER));
    const auto* glVerStr = reinterpret_cast<const char*>(glGetString(GL_VERSION));
    std::printf(
        "OpenGL initialized: %s | %s (GLAD %d.%d)\n",
        glRenderer ? glRenderer : "unknown",
        glVerStr ? glVerStr : "unknown",
        GLAD_VERSION_MAJOR(glVersion),
        GLAD_VERSION_MINOR(glVersion));

    renderer_ = std::make_unique<Renderer>(resolveShaderDir());
    world_ = std::make_unique<World>(config_.world);
    showHorizonLod_ = config_.world.enableHorizonLod;
    {
        TerrainConfig initialDraft = config_.world.terrain;
        initialDraft.seed = config_.world.seed;
        initialDraft.minChunkY = config_.world.minChunkY;
        initialDraft.maxChunkY = config_.world.maxChunkY;
        worldGenUi_.setDraft(initialDraft);
    }

    // Pick a scenic dry-land starting spot above sea level (spiral search if (8,8) is ocean)
    i32 spawnX = 8;
    i32 spawnZ = 8;
    i32 spawnSurfaceY = world_->surfaceHeightAt(spawnX, spawnZ);
    const i32 waterLvl = world_->waterLevel();
    if (spawnSurfaceY <= waterLvl + 1) {
        bool foundLand = false;
        for (i32 ring = 16; ring <= 320 && !foundLand; ring += 16) {
            for (i32 dz = -ring; dz <= ring && !foundLand; dz += 16) {
                for (i32 dx = -ring; dx <= ring && !foundLand; dx += 16) {
                    const i32 h = world_->surfaceHeightAt(8 + dx, 8 + dz);
                    if (h > waterLvl + 2 && h < 85) {
                        spawnX = 8 + dx;
                        spawnZ = 8 + dz;
                        spawnSurfaceY = h;
                        foundLand = true;
                    }
                }
            }
        }
    }
    const f32 spawnY = static_cast<f32>(std::max(spawnSurfaceY, waterLvl) + 4);

    playerEntity_ = registry_.create();
    auto& controller = registry_.emplace<PlayerController>(playerEntity_);
    controller.body.position = glm::vec3{static_cast<f32>(spawnX) + 0.5f, spawnY, static_cast<f32>(spawnZ) + 0.5f};

    registry_.emplace<Transform>(playerEntity_, controller.body.eyePosition(), -90.0f, -15.0f);
    registry_.emplace<Camera>(playerEntity_);

    std::printf(
        "World streaming ready: seed=%d, radius=(%dH, %dV, lod=%s), workers=%u, spawn=(%d, %.1f, %d)\n",
        config_.world.seed,
        config_.world.horizontalRadius,
        config_.world.verticalRadius,
        showHorizonLod_ ? "ON" : "OFF",
        world_->workerCount(),
        spawnX,
        static_cast<f64>(spawnY),
        spawnZ);

    chat_.addMessage(
        "Press Enter or / to chat. Press G for World Gen sliders.",
        glm::vec3{0.55f, 0.88f, 1.0f},
        0.0);

    // Spawn 8 colorful wandering cube mobs around the player's starting area
    constexpr std::array<std::pair<i32, i32>, 8> kInitialMobOffsets = {{
        { 4, -5}, {-5, -6}, { 7,  3}, {-6,  4},
        { 2, -10}, {-9, -2}, {10, -4}, {-3,  8},
    }};
    for (const auto& [ox, oz] : kInitialMobOffsets) {
        const i32 mx = spawnX + ox;
        const i32 mz = spawnZ + oz;
        const i32 my = std::max(world_->surfaceHeightAt(mx, mz), waterLvl) + 4;
        spawnCubeMob(glm::vec3{static_cast<f32>(mx) + 0.5f, static_cast<f32>(my), static_cast<f32>(mz) + 0.5f});
    }
}

void App::setMouseCaptured(bool captured) noexcept {
    mouseCaptured_ = captured;
    if (!captured) {
        leftMouseHeld_ = false;
        rightMouseHeld_ = false;
    }
    SDL_SetWindowRelativeMouseMode(window_.get(), captured);
}

void App::tryBreakBlock() {
    if (!targetedHit_.has_value()) {
        return;
    }
    if (world_->setBlock(targetedHit_->x, targetedHit_->y, targetedHit_->z, BlockId::Air)) {
        breakCooldown_ = 0.20f;
        mapDirty_ = true;
    }
}

void App::tryPlaceBlock() {
    if (!targetedHit_.has_value()) {
        return;
    }
    const auto& controller = registry_.get<PlayerController>(playerEntity_);
    const i32 px = targetedHit_->prevX;
    const i32 py = targetedHit_->prevY;
    const i32 pz = targetedHit_->prevZ;

    // Never place a solid block overlapping the player's collider
    if (aabbIntersectsBlock(controller.body, px, py, pz)) {
        return;
    }

    if (world_->setBlock(px, py, pz, controller.selectedBlock())) {
        placeCooldown_ = 0.22f;
        mapDirty_ = true;
    }
}

void App::refreshTopDownMap() {
    constexpr i32 kMapResolution = 192;
    const auto& pos = registry_.get<PlayerController>(playerEntity_).body.position;
    const i32 cx = static_cast<i32>(std::floor(pos.x));
    const i32 cz = static_cast<i32>(std::floor(pos.z));

    world_->buildTopDownMapPixels(cx, cz, kMapResolution, mapBlocksPerPixel_, mapPixels_);
    renderer_->updateMapTexture(kMapResolution, kMapResolution, mapPixels_.data());
    mapDirty_ = false;
    mapRefreshTimer_ = 0.15f;
}

void App::openChat(std::string_view initialText) {
    restoreMouseAfterChat_ = mouseCaptured_;
    if (mouseCaptured_) {
        setMouseCaptured(false);
    }
    chat_.open(initialText);
    suppressSlashTextEvent_ = (initialText == "/");
    SDL_StartTextInput(window_.get());
}

void App::closeChat() {
    chat_.close();
    suppressSlashTextEvent_ = false;
    SDL_StopTextInput(window_.get());
    if (restoreMouseAfterChat_) {
        setMouseCaptured(true);
    }
}

void App::toggleWorldGenUi() {
    if (worldGenUi_.isOpen()) {
        worldGenUi_.setOpen(false);
        if (restoreMouseAfterGenUi_) {
            setMouseCaptured(true);
        }
    } else {
        mapOpen_ = false;
        restoreMouseAfterGenUi_ = mouseCaptured_;
        if (mouseCaptured_) {
            setMouseCaptured(false);
        }
        worldGenUi_.setOpen(true);
    }
}

void App::regenerateWorld(const TerrainConfig& newTerrain) {
    config_.world.seed = newTerrain.seed;
    config_.world.terrain = newTerrain;

    // 1. Stop & join all worker threads first before releasing GPU entities
    world_.reset();

    // 2. Destroy old Chunk & Horizon LOD GPU resources while GL context is alive
    for (const entt::entity e : registry_.view<ChunkTag>()) {
        registry_.destroy(e);
    }
    for (const entt::entity e : registry_.view<LodTileTag>()) {
        registry_.destroy(e);
    }

    // 3. Spin up fresh World with updated TerrainConfig
    world_ = std::make_unique<World>(config_.world);
    mapDirty_ = true;

    // Keep player above new terrain if buried underground or underwater in Walk mode
    auto& ctrl = registry_.get<PlayerController>(playerEntity_);
    auto& transform = registry_.get<Transform>(playerEntity_);
    const i32 px = static_cast<i32>(std::floor(ctrl.body.position.x));
    const i32 pz = static_cast<i32>(std::floor(ctrl.body.position.z));
    const i32 surfY = world_->surfaceHeightAt(px, pz);
    const i32 safeY = std::max(surfY, world_->waterLevel()) + 3;
    if (ctrl.body.position.y < static_cast<f32>(surfY + 1) ||
        (!ctrl.flyMode && ctrl.body.position.y < static_cast<f32>(world_->waterLevel() + 1))) {
        ctrl.body.position.y = static_cast<f32>(safeY);
        ctrl.body.velocity = glm::vec3{0.0f};
        ctrl.body.onGround = false;
        transform.position = ctrl.body.eyePosition();
    }

    // Lift wandering mobs above the regenerated surface as well
    const auto mobView = registry_.view<MobBody>();
    for (const auto [e, mob] : mobView.each()) {
        const i32 mx = static_cast<i32>(std::floor(mob.body.position.x));
        const i32 mz = static_cast<i32>(std::floor(mob.body.position.z));
        const i32 mSurf = world_->surfaceHeightAt(mx, mz);
        const i32 mSafe = std::max(mSurf, world_->waterLevel()) + 2;
        if (mob.body.position.y < static_cast<f32>(mSafe)) {
            mob.body.position.y = static_cast<f32>(mSafe);
            mob.body.velocity = glm::vec3{0.0f};
            mob.body.onGround = false;
        }
    }
}

CommandCallbacks App::makeCommandCallbacks() {
    CommandCallbacks cb{};
    cb.setTimePreset = [this](i32 preset) {
        timePreset_ = preset % 3;
    };
    cb.setFlyMode = [this](std::optional<bool> requested) -> bool {
        auto& ctrl = registry_.get<PlayerController>(playerEntity_);
        ctrl.flyMode = requested.has_value() ? *requested : !ctrl.flyMode;
        ctrl.body.velocity = glm::vec3{0.0f};
        ctrl.body.onGround = false;
        return ctrl.flyMode;
    };
    cb.teleportPlayer = [this](f32 x, f32 y, f32 z) {
        auto& ctrl = registry_.get<PlayerController>(playerEntity_);
        auto& transform = registry_.get<Transform>(playerEntity_);
        ctrl.body.position = glm::vec3{x, y, z};
        ctrl.body.velocity = glm::vec3{0.0f};
        ctrl.body.onGround = false;
        transform.position = ctrl.body.eyePosition();
        mapDirty_ = true;
    };
    cb.spawnMobs = [this](i32 count) {
        const auto& transform = registry_.get<Transform>(playerEntity_);
        const auto& ctrl = registry_.get<PlayerController>(playerEntity_);
        const glm::vec3 fwd = transform.forwardXZ();
        const glm::vec3 right = transform.rightXZ();
        for (i32 i = 0; i < count; ++i) {
            const f32 spread = static_cast<f32>((i % 5) - 2) * 1.1f;
            const f32 dist = 3.5f + static_cast<f32>(i / 5) * 1.4f;
            const glm::vec3 pos = ctrl.body.position + fwd * dist + right * spread + glm::vec3{0.0f, 1.0f, 0.0f};
            spawnCubeMob(pos);
        }
    };
    return cb;
}

void App::spawnCubeMob(const glm::vec3& feetPos) {
    constexpr std::array<glm::vec3, 8> kMobColors = {{
        {0.94f, 0.36f, 0.34f}, // Coral Red
        {0.32f, 0.78f, 0.96f}, // Sky Cyan
        {0.98f, 0.80f, 0.28f}, // Gold
        {0.36f, 0.88f, 0.52f}, // Mint Green
        {0.78f, 0.44f, 0.96f}, // Violet
        {0.98f, 0.56f, 0.24f}, // Tangerine
        {0.96f, 0.48f, 0.76f}, // Pink
        {0.68f, 0.92f, 0.30f}, // Lime
    }};

    const entt::entity e = registry_.create();
    registry_.emplace<MobBody>(e, makeCubeMobBody(feetPos));

    WanderAi ai{};
    ai.rngState = nextMobSeed_ * 2654435761U;
    ai.stateTimer = static_cast<f32>(nextMobSeed_ % 5U) * 0.25f;
    registry_.emplace<WanderAi>(e, ai);

    MobVisual vis{};
    vis.color = kMobColors[nextMobSeed_ % kMobColors.size()];
    registry_.emplace<MobVisual>(e, vis);
    ++nextMobSeed_;
}

void App::updateMobs(f32 dt) {
    const auto view = registry_.view<MobBody, WanderAi, MobVisual>();
    for (const auto [entity, mob, ai, vis] : view.each()) {
        const ChunkCoord feetChunk = worldToChunkCoord(
            mob.body.position.x,
            mob.body.position.y - 0.1f,
            mob.body.position.z);
        const ChunkCoord bodyChunk = worldToChunkCoord(
            mob.body.position.x,
            mob.body.position.y + 0.5f,
            mob.body.position.z);

        if (!world_->isChunkLoaded(feetChunk) || !world_->isChunkLoaded(bodyChunk)) {
            mob.body.velocity = glm::vec3{0.0f};
            continue;
        }

        stepMobAiAndPhysics(
            mob,
            ai,
            dt,
            [this](i32 wx, i32 wy, i32 wz) noexcept {
                return world_->getBlock(wx, wy, wz);
            });

        const i32 lx = static_cast<i32>(std::floor(mob.body.position.x));
        const i32 ly = static_cast<i32>(std::floor(mob.body.position.y + vis.size.y * 0.5f));
        const i32 lz = static_cast<i32>(std::floor(mob.body.position.z));
        vis.light = world_->getLight(lx, ly, lz);
    }
}

void App::processEvents() {
    SDL_Event event{};
    while (SDL_PollEvent(&event)) {
        switch (event.type) {
            case SDL_EVENT_QUIT:
                running_ = false;
                break;

            case SDL_EVENT_WINDOW_RESIZED:
                viewportWidth_ = event.window.data1;
                viewportHeight_ = event.window.data2;
                break;

            case SDL_EVENT_TEXT_INPUT:
                if (chat_.isOpen() && event.text.text) {
                    const std::string_view txt(event.text.text);
                    if (suppressSlashTextEvent_ && txt == "/") {
                        suppressSlashTextEvent_ = false;
                    } else {
                        suppressSlashTextEvent_ = false;
                        chat_.appendText(txt);
                    }
                }
                break;

            case SDL_EVENT_MOUSE_BUTTON_DOWN:
                if (chat_.isOpen()) {
                    break;
                }
                if (worldGenUi_.isOpen()) {
                    if (event.button.button == SDL_BUTTON_LEFT) {
                        const WorldGenUiAction action = worldGenUi_.onMouseDown(
                            event.button.x, event.button.y, viewportWidth_, viewportHeight_);
                        if (action == WorldGenUiAction::Regenerate) {
                            regenerateWorld(worldGenUi_.draft());
                        } else if (action == WorldGenUiAction::Close) {
                            toggleWorldGenUi();
                        }
                    }
                    break;
                }
                if (!mouseCaptured_) {
                    if (event.button.button == SDL_BUTTON_LEFT) {
                        setMouseCaptured(true);
                    }
                } else {
                    if (event.button.button == SDL_BUTTON_LEFT) {
                        leftMouseHeld_ = true;
                        tryBreakBlock();
                    } else if (event.button.button == SDL_BUTTON_RIGHT) {
                        rightMouseHeld_ = true;
                        tryPlaceBlock();
                    }
                }
                break;

            case SDL_EVENT_MOUSE_BUTTON_UP:
                if (event.button.button == SDL_BUTTON_LEFT) {
                    leftMouseHeld_ = false;
                    if (worldGenUi_.isOpen() &&
                        worldGenUi_.onMouseUp() == WorldGenUiAction::Regenerate) {
                        regenerateWorld(worldGenUi_.draft());
                    }
                } else if (event.button.button == SDL_BUTTON_RIGHT) {
                    rightMouseHeld_ = false;
                }
                break;

            case SDL_EVENT_MOUSE_WHEEL: {
                if (chat_.isOpen()) {
                    break;
                }
                if (mapOpen_) {
                    if (event.wheel.y > 0.0f) {
                        mapBlocksPerPixel_ = std::max(1, mapBlocksPerPixel_ - 1);
                        mapDirty_ = true;
                    } else if (event.wheel.y < 0.0f) {
                        mapBlocksPerPixel_ = std::min(4, mapBlocksPerPixel_ + 1);
                        mapDirty_ = true;
                    }
                    break;
                }
                auto& ctrl = registry_.get<PlayerController>(playerEntity_);
                const auto count = static_cast<i32>(kHotbarBlocks.size());
                if (event.wheel.y > 0.0f) {
                    ctrl.hotbarIndex = static_cast<u32>(
                        (static_cast<i32>(ctrl.hotbarIndex) - 1 + count) % count);
                } else if (event.wheel.y < 0.0f) {
                    ctrl.hotbarIndex = static_cast<u32>(
                        (static_cast<i32>(ctrl.hotbarIndex) + 1) % count);
                }
                break;
            }

            case SDL_EVENT_MOUSE_MOTION:
                if (worldGenUi_.isOpen()) {
                    worldGenUi_.onMouseMove(
                        event.motion.x, event.motion.y, viewportWidth_, viewportHeight_);
                } else if (mouseCaptured_) {
                    auto& transform = registry_.get<Transform>(playerEntity_);
                    const auto& controller = registry_.get<PlayerController>(playerEntity_);
                    transform.yawDeg += event.motion.xrel * controller.mouseSensitivity;
                    transform.pitchDeg = std::clamp(
                        transform.pitchDeg - event.motion.yrel * controller.mouseSensitivity,
                        -89.0f,
                        89.0f);
                }
                break;

            case SDL_EVENT_KEY_DOWN: {
                const SDL_Scancode sc = event.key.scancode;
                if (chat_.isOpen()) {
                    if (sc == SDL_SCANCODE_ESCAPE) {
                        closeChat();
                    } else if (sc == SDL_SCANCODE_RETURN || sc == SDL_SCANCODE_KP_ENTER) {
                        chat_.submit(elapsedSec_, makeCommandCallbacks());
                        closeChat();
                    } else if (sc == SDL_SCANCODE_BACKSPACE) {
                        chat_.backspace();
                    } else if (sc == SDL_SCANCODE_UP) {
                        chat_.historyPrev();
                    } else if (sc == SDL_SCANCODE_DOWN) {
                        chat_.historyNext();
                    }
                    break;
                }

                if (event.key.repeat) {
                    break;
                }
                if (sc == SDL_SCANCODE_ESCAPE) {
                    if (worldGenUi_.isOpen()) {
                        toggleWorldGenUi();
                    } else if (mapOpen_) {
                        mapOpen_ = false;
                    } else if (mouseCaptured_) {
                        setMouseCaptured(false);
                    } else {
                        running_ = false;
                    }
                } else if (sc == SDL_SCANCODE_G) {
                    toggleWorldGenUi();
                } else if (sc == SDL_SCANCODE_RETURN || sc == SDL_SCANCODE_KP_ENTER) {
                    openChat("");
                } else if (sc == SDL_SCANCODE_SLASH) {
                    openChat("/");
                } else if (sc == SDL_SCANCODE_M) {
                    mapOpen_ = !mapOpen_;
                    if (mapOpen_) {
                        mapDirty_ = true;
                    }
                } else if (sc == SDL_SCANCODE_T) {
                    timePreset_ = (timePreset_ + 1) % 3;
                } else if (sc == SDL_SCANCODE_F1) {
                    wireframe_ = !wireframe_;
                } else if (sc == SDL_SCANCODE_F2) {
                    auto& ctrl = registry_.get<PlayerController>(playerEntity_);
                    ctrl.flyMode = !ctrl.flyMode;
                    ctrl.body.velocity = glm::vec3{0.0f};
                    ctrl.body.onGround = false;
                } else if (sc == SDL_SCANCODE_F3) {
                    showMobPaths_ = !showMobPaths_;
                } else if (sc == SDL_SCANCODE_F4) {
                    showHorizonLod_ = !showHorizonLod_;
                } else if (sc >= SDL_SCANCODE_1 && sc <= SDL_SCANCODE_9) {
                    auto& ctrl = registry_.get<PlayerController>(playerEntity_);
                    ctrl.hotbarIndex = static_cast<u32>(sc - SDL_SCANCODE_1);
                } else if (sc == SDL_SCANCODE_0) {
                    auto& ctrl = registry_.get<PlayerController>(playerEntity_);
                    ctrl.hotbarIndex = 9U;
                }
                break;
            }

            default:
                break;
        }
    }
}

void App::update(f32 dt) {
    const bool* keys = SDL_GetKeyboardState(nullptr);
    auto& transform = registry_.get<Transform>(playerEntity_);
    auto& ctrl = registry_.get<PlayerController>(playerEntity_);

    const bool allowInput = !chat_.isOpen() && !worldGenUi_.isOpen();

    if (ctrl.flyMode) {
        if (allowInput) {
            f32 speed = ctrl.flySpeed;
            if (keys[SDL_SCANCODE_LCTRL]) {
                speed *= ctrl.flyFastMultiplier;
            }

            const glm::vec3 fwd = transform.forward();
            const glm::vec3 right = transform.right();
            const glm::vec3 up{0.0f, 1.0f, 0.0f};

            glm::vec3 move{0.0f};
            if (keys[SDL_SCANCODE_W]) move += fwd;
            if (keys[SDL_SCANCODE_S]) move -= fwd;
            if (keys[SDL_SCANCODE_D]) move += right;
            if (keys[SDL_SCANCODE_A]) move -= right;
            if (keys[SDL_SCANCODE_SPACE]) move += up;
            if (keys[SDL_SCANCODE_LSHIFT]) move -= up;

            if (glm::dot(move, move) > 0.0001f) {
                ctrl.body.position += glm::normalize(move) * (speed * dt);
            }
        }
    } else {
        // Freeze physics until chunks around the player's feet have streamed in
        const ChunkCoord feetChunk = worldToChunkCoord(
            ctrl.body.position.x,
            ctrl.body.position.y - 0.1f,
            ctrl.body.position.z);
        const ChunkCoord bodyChunk = worldToChunkCoord(
            ctrl.body.position.x,
            ctrl.body.position.y + 0.5f,
            ctrl.body.position.z);

        const bool terrainReady =
            world_->isChunkLoaded(feetChunk) && world_->isChunkLoaded(bodyChunk);

        if (terrainReady) {
            MoveInput moveInput{};
            if (allowInput) {
                const glm::vec3 fwdXZ = transform.forwardXZ();
                const glm::vec3 rightXZ = transform.rightXZ();

                glm::vec3 wish{0.0f};
                if (keys[SDL_SCANCODE_W]) wish += fwdXZ;
                if (keys[SDL_SCANCODE_S]) wish -= fwdXZ;
                if (keys[SDL_SCANCODE_D]) wish += rightXZ;
                if (keys[SDL_SCANCODE_A]) wish -= rightXZ;

                if (glm::dot(wish, wish) > 0.0001f) {
                    wish = glm::normalize(wish);
                }

                moveInput.wishHorizontal = wish;
                moveInput.jumpPressed = keys[SDL_SCANCODE_SPACE];
                moveInput.crouchPressed = keys[SDL_SCANCODE_LSHIFT];
                moveInput.sprint = keys[SDL_SCANCODE_LCTRL];
            }

            stepPlayerPhysics(
                ctrl.body,
                moveInput,
                dt,
                [this](i32 wx, i32 wy, i32 wz) noexcept {
                    return world_->getBlock(wx, wy, wz);
                },
                ctrl.physics);
        } else {
            ctrl.body.velocity = glm::vec3{0.0f};
        }
    }

    transform.position = ctrl.body.eyePosition();
    updateMobs(dt);
    handleBlockEditing(dt);
}

void App::handleBlockEditing(f32 dt) {
    const auto& transform = registry_.get<Transform>(playerEntity_);
    const auto& ctrl = registry_.get<PlayerController>(playerEntity_);

    targetedHit_ = raycastVoxels(
        transform.position,
        transform.forward(),
        ctrl.reachDistance,
        [this](i32 wx, i32 wy, i32 wz) noexcept {
            return world_->getBlock(wx, wy, wz);
        });

    breakCooldown_ = std::max(0.0f, breakCooldown_ - dt);
    placeCooldown_ = std::max(0.0f, placeCooldown_ - dt);

    if (mouseCaptured_) {
        if (leftMouseHeld_ && breakCooldown_ <= 0.0f) {
            tryBreakBlock();
        }
        if (rightMouseHeld_ && placeCooldown_ <= 0.0f) {
            tryPlaceBlock();
        }
    }
}

void App::updateWindowTitle(
    f32 fps,
    const WorldStats& worldStats,
    const RenderStats& renderStats) {
    const auto& ctrl = registry_.get<PlayerController>(playerEntity_);
    const auto& pos = ctrl.body.position;
    const char* modeStr = ctrl.flyMode ? "FLY" : (ctrl.body.inWater ? "SWIM" : "WALK");

    char title[256]{};
    std::snprintf(
        title,
        sizeof(title),
        "Voxel Game | %.0f FPS | [%s/%s] LOD:%s (%u) | Pos (%.1f, %.1f, %.1f) | Chunks %u/%u (culled %u) | Tris %u",
        static_cast<f64>(fps),
        modeStr,
        timePresetName(timePreset_),
        showHorizonLod_ ? "ON" : "OFF",
        worldStats.loadedLodTiles,
        static_cast<f64>(pos.x),
        static_cast<f64>(pos.y),
        static_cast<f64>(pos.z),
        renderStats.chunksDrawn,
        renderStats.chunksTotal,
        renderStats.chunksCulled,
        renderStats.trianglesDrawn);
    SDL_SetWindowTitle(window_.get(), title);
}

int App::run() {
    const u64 startTicksNs = SDL_GetTicksNS();
    u64 prevTicksNs = startTicksNs;
    f64 titleTimerSec = 0.0;
    u32 fpsFrames = 0;
    u32 smokeRenderedFrames = 0;
    bool smokePassed = false;

    while (running_) {
        const u64 nowNs = SDL_GetTicksNS();
        const f64 rawDt = static_cast<f64>(nowNs - prevTicksNs) * 1e-9;
        const f32 dt = std::min(static_cast<f32>(rawDt), 0.1f);
        prevTicksNs = nowNs;
        elapsedSec_ = static_cast<f64>(nowNs - startTicksNs) * 1e-9;

        processEvents();
        update(dt);

        const glm::vec3 camPos = registry_.get<Transform>(playerEntity_).position;
        const WorldStats worldStats = world_->update(camPos, registry_, *renderer_);

        if (mapOpen_ || (config_.smokeTest && smokeRenderedFrames == 5)) {
            mapRefreshTimer_ -= dt;
            if (mapDirty_ || mapRefreshTimer_ <= 0.0f) {
                refreshTopDownMap();
            }
        }

        if (config_.smokeTest && smokeRenderedFrames == 6 && !chat_.isOpen()) {
            openChat("/help");
        } else if (config_.smokeTest && smokeRenderedFrames == 7 && chat_.isOpen()) {
            chat_.submit(elapsedSec_, makeCommandCallbacks());
            closeChat();
        } else if (config_.smokeTest && smokeRenderedFrames == 8) {
            worldGenUi_.setOpen(true);
        } else if (config_.smokeTest && smokeRenderedFrames == 9) {
            worldGenUi_.setOpen(false);
        }

        std::optional<glm::ivec3> selectedBlock;
        if (targetedHit_.has_value() && !mapOpen_ && !chat_.isOpen() && !worldGenUi_.isOpen()) {
            selectedBlock = glm::ivec3{targetedHit_->x, targetedHit_->y, targetedHit_->z};
        }

        DaylightState daylight = daylightForPreset(timePreset_);
        const f32 nearEdge = static_cast<f32>(world_->config().horizontalRadius * kChunkSize);
        const f32 maxViewDist = showHorizonLod_
            ? static_cast<f32>(world_->config().lodRadiusTiles * kLodTileBlocks)
            : nearEdge;
        daylight.fogStart = maxViewDist * 0.58f;
        daylight.fogEnd = maxViewDist * 0.96f;

        const bool showMapNow = mapOpen_ || (config_.smokeTest && smokeRenderedFrames == 5);
        const RenderStats renderStats = renderer_->renderFrame(
            registry_,
            playerEntity_,
            viewportWidth_,
            viewportHeight_,
            wireframe_,
            selectedBlock,
            !config_.smokeTest && !chat_.isOpen() && !worldGenUi_.isOpen(),
            showMapNow,
            daylight,
            &chat_,
            elapsedSec_,
            showMobPaths_,
            showHorizonLod_,
            &worldGenUi_);
        SDL_GL_SwapWindow(window_.get());

        ++fpsFrames;
        titleTimerSec += rawDt;
        if (!config_.smokeTest && titleTimerSec >= 0.25) {
            const f32 fps = static_cast<f32>(static_cast<f64>(fpsFrames) / titleTimerSec);
            updateWindowTitle(fps, worldStats, renderStats);
            titleTimerSec = 0.0;
            fpsFrames = 0;
        }

        if (config_.smokeTest) {
            if (renderStats.chunksDrawn > 0) {
                ++smokeRenderedFrames;
            }
            const f64 elapsedSec = static_cast<f64>(nowNs - startTicksNs) * 1e-9;
            if (smokeRenderedFrames >= 10) {
                const GLenum err = glGetError();
                if (err != GL_NO_ERROR) {
                    std::fprintf(stderr, "Smoke test failed: OpenGL error 0x%X\n", err);
                    return 1;
                }
                std::printf(
                    "Smoke test passed (%.2fs, loaded=%u, meshed=%u, lod=%u, drawn=%u, culled=%u, tris=%u, GL_NO_ERROR)\n",
                    elapsedSec,
                    worldStats.loadedChunks,
                    worldStats.meshedChunks,
                    worldStats.loadedLodTiles,
                    renderStats.chunksDrawn,
                    renderStats.chunksCulled,
                    renderStats.trianglesDrawn);
                smokePassed = true;
                running_ = false;
            } else if (elapsedSec > 10.0) {
                std::fprintf(
                    stderr,
                    "Smoke test timed out after %.2fs (loaded=%u, drawn=%u)\n",
                    elapsedSec,
                    worldStats.loadedChunks,
                    renderStats.chunksDrawn);
                return 1;
            }
        }
    }

    if (config_.smokeTest && !smokePassed) {
        std::fprintf(
            stderr,
            "Smoke test aborted early before reaching 10 rendered frames (frames=%u)\n",
            smokeRenderedFrames);
        return 1;
    }

    return 0;
}

} // namespace voxel
