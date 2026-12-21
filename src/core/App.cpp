#include "core/App.hpp"
#include "ecs/Components.hpp"
#include "gfx/DebugCallback.hpp"
#include "world/MobSystem.hpp"
#include "world/RegionMeta.hpp"
#include "world/Physics.hpp"
#include "world/SmoothTerrain.hpp"

#include <glad/gl.h>
#include <glm/glm.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <stdexcept>
#include <string>

namespace voxel {

namespace {

[[nodiscard]] DaylightState daylightForPreset(i32 preset) noexcept {
    switch (preset % 3) {
        case 1: // Sunset (Among Trees coral-peach & deep indigo)
            return DaylightState{
                glm::vec3{0.26f, 0.56f, 0.68f},
                glm::normalize(glm::vec3{0.92f, 0.18f, 0.34f}),
                0.78f,
            };
        case 2: // Night (Moonlit teal-indigo)
            return DaylightState{
                glm::vec3{0.04f, 0.09f, 0.18f},
                glm::normalize(glm::vec3{-0.35f, 0.65f, -0.45f}),
                0.14f,
            };
        default: // Day (Among Trees misty cyan horizon + warm golden sun)
            return DaylightState{
                glm::vec3{0.34f, 0.72f, 0.84f},
                glm::normalize(glm::vec3{0.76f, 0.42f, 0.48f}),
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

[[nodiscard]] std::filesystem::path resolveTextureDir() {
    const std::filesystem::path localDir = std::filesystem::current_path() / "assets" / "textures";
    if (std::filesystem::is_directory(localDir)) {
        return localDir;
    }

    if (const char* basePath = SDL_GetBasePath()) {
        const std::filesystem::path exeDir =
            std::filesystem::path(basePath) / "assets" / "textures";
        if (std::filesystem::is_directory(exeDir)) {
            return exeDir;
        }
    }

#ifdef VOXEL_ASSETS_DIR
    const std::filesystem::path sourceDir = std::filesystem::path(VOXEL_ASSETS_DIR) / "textures";
    if (std::filesystem::is_directory(sourceDir)) {
        return sourceDir;
    }
#endif

    // Renderer creates the editable mock PNGs here on first launch.
    return localDir;
}

/// Rebuilds the cached CPU skeleton when continuous growth crossed a small
/// threshold. The renderer only reads the cache; no OpenGL is involved here.
void refreshTreeGrowth(TreeEntity& tree, bool force = false) {
    const f32 g = clampTreeGrowth(tree.growth);
    if (!force && tree.skeletonGrowth >= 0.0f &&
        std::abs(g - tree.skeletonGrowth) < 0.006f) {
        return;
    }

    tree.skeleton = buildDynamicTreeSkeleton(
        tree.species,
        static_cast<u32>(tree.treeSeed),
        g,
        tree.scale);
    tree.skeletonGrowth = g;

    const i32 oldMaxHp = tree.maxHp;
    tree.maxHp = treeMaxHpForGrowth(tree.species, g);
    tree.hp = std::clamp(tree.hp + std::max(0, tree.maxHp - oldMaxHp), 1, tree.maxHp);
    tree.woodYield = treeWoodYieldForGrowth(tree.species, g, tree.scale);
}

[[nodiscard]] f32 growthRateForSeed(u64 seed) noexcept {
    return 0.008f + static_cast<f32>(seed % 1000U) * 0.000012f;
}

[[nodiscard]] TreePlacement placementFromTree(const TreeEntity& tree) noexcept {
    TreePlacement p{};
    p.key = tree.key;
    p.treeSeed = tree.treeSeed;
    p.species = tree.species;
    p.basePos = tree.basePos;
    p.scale = tree.scale;
    p.yawRad = tree.yawRad;
    p.initialGrowth = clampTreeGrowth(tree.growth);
    p.maxHp = tree.maxHp;
    p.woodYield = tree.woodYield;
    return p;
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

    renderer_ = std::make_unique<Renderer>(resolveShaderDir(), resolveTextureDir());
    world_ = std::make_unique<World>(config_.world);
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

    // Show Main Menu on normal launch; skip automatically in headless smoke tests.
    mainMenuUi_.setOpen(!config_.smokeTest);

    std::printf(
        "World streaming ready: seed=%d, radius=(%dH, %dV), workers=%u, spawn=(%d, %.1f, %d)\n",
        config_.world.seed,
        config_.world.horizontalRadius,
        config_.world.verticalRadius,
        world_->workerCount(),
        spawnX,
        static_cast<f64>(spawnY),
        spawnZ);

    chat_.addMessage(
        "C: Craft Build | 1-4: Floor/Wall/Ramp/Roof | R: Rot | X: Demolish | 5-7: Brush | G: World Gen",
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

bool App::tryChopTargetedTree() {
    if (activeLayer_.type != WorldLayerType::Overworld) {
        return false;
    }

    const auto& transform = registry_.get<Transform>(playerEntity_);
    const auto& ctrl = registry_.get<PlayerController>(playerEntity_);
    const glm::vec3 rayOrigin = transform.position;
    const glm::vec3 rayDir = transform.forward();

    f32 bestDist = ctrl.reachDistance;
    if (world_->isHeightmapMode()) {
        if (terrainHit_.has_value()) {
            bestDist = std::min(bestDist, terrainHit_->distance + 0.25f);
        }
    } else if (targetedHit_.has_value()) {
        const glm::vec3 blockCenter{
            static_cast<f32>(targetedHit_->x) + 0.5f,
            static_cast<f32>(targetedHit_->y) + 0.5f,
            static_cast<f32>(targetedHit_->z) + 0.5f,
        };
        bestDist = std::min(bestDist, glm::length(blockCenter - rayOrigin) + 0.35f);
    }

    entt::entity hitEntity{entt::null};
    auto treeView = registry_.view<TreeEntity>();
    for (const auto [e, tree] : treeView.each()) {
        if (tree.falling) {
            continue;
        }
        if (const auto hit = raycastTreeTrunk(
                rayOrigin,
                rayDir,
                bestDist,
                tree.basePos,
                tree.skeleton.trunkColliderRadius,
                tree.skeleton.trunkColliderHeight)) {
            bestDist = hit->distance;
            hitEntity = e;
        }
    }

    if (hitEntity == entt::null) {
        return false;
    }

    TreeEntity& tree = registry_.get<TreeEntity>(hitEntity);
    --tree.hp;
    tree.shakeTimer = 0.22f;
    breakCooldown_ = 0.28f;

    if (tree.hp <= 0) {
        tree.falling = true;
        tree.fallProgress = 0.0f;
        glm::vec2 dir{tree.basePos.x - rayOrigin.x, tree.basePos.z - rayOrigin.z};
        const f32 len = glm::length(dir);
        tree.fallDir = (len > 1e-4f) ? (dir / len) : glm::vec2{1.0f, 0.0f};
        choppedTreeKeys_.insert(tree.key);
        pendingTreeRegrowth_.push_back(
            PendingTreeRegrowth{tree.key, tree.column, placementFromTree(tree), 14.0f});
    }
    return true;
}

void App::tryBreakBlock() {
    if (tryChopTargetedTree()) {
        return;
    }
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
        if (craftUi_.isOpen()) {
            craftUi_.setOpen(false);
        }
        restoreMouseAfterGenUi_ = mouseCaptured_;
        if (mouseCaptured_) {
            setMouseCaptured(false);
        }
        worldGenUi_.setOpen(true);
    }
}

void App::toggleCraftUi() {
    if (craftUi_.isOpen()) {
        craftUi_.setOpen(false);
        if (restoreMouseAfterCraft_) {
            setMouseCaptured(true);
        }
    } else {
        mapOpen_ = false;
        if (worldGenUi_.isOpen()) {
            worldGenUi_.setOpen(false);
        }
        restoreMouseAfterCraft_ = mouseCaptured_;
        if (mouseCaptured_) {
            setMouseCaptured(false);
        }
        craftUi_.setOpen(true);
    }
}

void App::enterPrefabEditor() {
    prefabEditorMode_ = true;
    calculatedPrefab_.reset();
    clearBuildPieces();
    woodCount_ = 999;
    buildPieceCounts_ = {{99, 99, 99, 99}};

    auto& ctrl = registry_.get<PlayerController>(playerEntity_);
    ctrl.flyMode = true;
    ctrl.hotbarIndex = 0U;
    prefabAnchorWorld_ = glm::vec3{
        std::floor(ctrl.body.position.x / kBuildGridSize) * kBuildGridSize,
        world_->sampleHeightmapY(ctrl.body.position.x, ctrl.body.position.z).value_or(ctrl.body.position.y - 2.0f),
        std::floor(ctrl.body.position.z / kBuildGridSize) * kBuildGridSize,
    };

    mainMenuUi_.setOpen(false);
    setMouseCaptured(true);
    chat_.addMessage(
        "Prefab Editor: 1-4 Build | R Rotate | X Carve | F6: CAL & Center | F7: SAVE | F8: Menu",
        glm::vec3{0.48f, 0.96f, 0.78f},
        elapsedSec_);
}

void App::exitPrefabEditorToMenu() {
    prefabEditorMode_ = false;
    calculatedPrefab_.reset();
    clearBuildPieces();
    setMouseCaptured(false);
    mainMenuUi_.setOpen(true);
}

void App::calculatePrefabBounds() {
    PrefabData prefab{};
    glm::vec3 shift{0.0f};
    if (!buildAndCenterPrefab(buildPieces_, "custom_prefab", prefab, shift)) {
        chat_.addMessage(
            "CAL failed: place at least 1 build piece first!",
            glm::vec3{1.0f, 0.56f, 0.42f},
            elapsedSec_);
        return;
    }

    // Re-center every placed piece around prefabAnchorWorld_ (with bottom flush on anchor Y)
    const glm::vec3 anchorGround{
        prefabAnchorWorld_.x,
        world_->sampleHeightmapY(prefabAnchorWorld_.x, prefabAnchorWorld_.z).value_or(prefabAnchorWorld_.y),
        prefabAnchorWorld_.z,
    };
    const glm::vec3 applyDelta = shift + anchorGround;
    for (auto& [key, p] : buildPieces_) {
        p.worldCenter += applyDelta;
        if (auto eIt = buildPieceEntities_.find(key); eIt != buildPieceEntities_.end()) {
            registry_.get<BuildPieceEntity>(eIt->second).data.worldCenter = p.worldCenter;
        }
    }
    prefabAnchorWorld_ = anchorGround;
    calculatedPrefab_ = prefab;

    const glm::vec3 sz = prefab.size();
    char buf[160]{};
    std::snprintf(
        buf, sizeof(buf),
        "CAL OK! Centered & Collision Box: %.2f x %.2f x %.2f m (%zu pieces). Press F7 to SAVE.",
        static_cast<f64>(sz.x), static_cast<f64>(sz.y), static_cast<f64>(sz.z),
        prefab.pieces.size());
    chat_.addMessage(buf, glm::vec3{0.42f, 1.0f, 0.68f}, elapsedSec_);
}

void App::saveCurrentPrefab() {
    if (!calculatedPrefab_.has_value()) {
        calculatePrefabBounds();
    }
    if (!calculatedPrefab_.has_value() || calculatedPrefab_->empty()) {
        return;
    }

    char fname[64]{};
    std::snprintf(fname, sizeof(fname), "prefab_%02u.prefab", nextPrefabIndex_);
    const std::filesystem::path savePath = std::filesystem::current_path() / "assets" / "prefabs" / fname;
    calculatedPrefab_->name = std::string("prefab_") + std::to_string(nextPrefabIndex_);

    if (savePrefabToFile(savePath, *calculatedPrefab_)) {
        ++nextPrefabIndex_;
        char buf[192]{};
        std::snprintf(buf, sizeof(buf), "SAVED Prefab -> assets/prefabs/%s", fname);
        chat_.addMessage(buf, glm::vec3{0.52f, 0.96f, 1.0f}, elapsedSec_);
    } else {
        chat_.addMessage(
            "Failed to save prefab file!",
            glm::vec3{1.0f, 0.42f, 0.42f},
            elapsedSec_);
    }
}

void App::clearBuildPieces() {
    for (const entt::entity e : registry_.view<BuildPieceEntity>()) {
        registry_.destroy(e);
    }
    for (const entt::entity e : registry_.view<WoodDebris>()) {
        registry_.destroy(e);
    }
    for (const entt::entity e : registry_.view<FallingBuildChunk>()) {
        registry_.destroy(e);
    }
    buildPieces_.clear();
    buildPieceEntities_.clear();
    buildPreview_.reset();
}

void App::spawnWoodDebrisChips(const std::vector<glm::vec3>& positions, const glm::vec3& origin) {
    // Keep total active physics debris bounded for silky FPS during heavy chiseling
    constexpr std::size_t kMaxActiveDebris = 240U;
    std::vector<std::pair<f32, entt::entity>> existing;
    auto view = registry_.view<const WoodDebris>();
    for (const auto [e, d] : view.each()) {
        existing.emplace_back(d.ageSec, e);
    }
    if (existing.size() + positions.size() > kMaxActiveDebris) {
        std::sort(existing.begin(), existing.end(), [](const auto& a, const auto& b) {
            return a.first > b.first; // oldest first
        });
        const std::size_t needDrop = (existing.size() + positions.size()) - kMaxActiveDebris;
        const std::size_t dropCount = std::min(needDrop, existing.size());
        for (std::size_t i = 0; i < dropCount; ++i) {
            registry_.destroy(existing[i].second);
        }
    }

    for (std::size_t i = 0; i < positions.size(); ++i) {
        const glm::vec3& wp = positions[i];
        glm::vec3 outDir = wp - origin;
        const f32 len = glm::length(outDir);
        outDir = (len > 1e-4f) ? (outDir / len) : glm::vec3{0.0f, 1.0f, 0.0f};
        const f32 jitterX = static_cast<f32>(static_cast<i32>(i % 7U) - 3) * 0.38f;
        const f32 jitterZ = static_cast<f32>(static_cast<i32>((i * 3U) % 7U) - 3) * 0.38f;

        const entt::entity e = registry_.create();
        WoodDebris deb{};
        deb.position = wp;
        deb.velocity = glm::vec3{
            outDir.x * 1.4f + jitterX,
            1.1f + static_cast<f32>(i % 4U) * 0.45f,
            outDir.z * 1.4f + jitterZ,
        };
        deb.color = (i % 3U == 0U)
            ? glm::vec3{0.50f, 0.33f, 0.19f}
            : ((i & 1U) ? glm::vec3{0.68f, 0.48f, 0.28f} : glm::vec3{0.60f, 0.41f, 0.24f});
        deb.spin = static_cast<f32>(i) * 0.9f;
        deb.maxAgeSec = 4.5f + static_cast<f32>(i % 5U) * 0.35f;
        registry_.emplace<WoodDebris>(e, deb);
    }
}

void App::updateWoodDebris(f32 dt) {
    std::vector<entt::entity> expired;
    auto view = registry_.view<WoodDebris>();
    for (const auto [e, deb] : view.each()) {
        deb.ageSec += dt;
        if (deb.ageSec >= deb.maxAgeSec) {
            expired.push_back(e);
            continue;
        }
        deb.velocity.y = std::max(deb.velocity.y - 18.0f * dt, -20.0f);
        deb.position += deb.velocity * dt;

        // Land & bounce on BOTH terrain heightmap and placed Floors/Ramps/Roofs
        std::optional<f32> floorY;
        if (world_->isHeightmapMode()) {
            floorY = world_->sampleHeightmapY(deb.position.x, deb.position.z);
        }
        if (!buildPieces_.empty()) {
            if (const auto buildY = sampleBuildSupportY(
                    deb.position.x, deb.position.y + 0.12f, deb.position.z, buildPieces_);
                buildY.has_value()) {
                floorY = floorY.has_value() ? std::max(*floorY, *buildY) : buildY;
            }
        }
        if (floorY.has_value() && deb.position.y < *floorY + 0.0625f) {
            deb.position.y = *floorY + 0.0625f;
            if (deb.velocity.y < -0.6f) {
                deb.velocity.y = -deb.velocity.y * 0.30f;
            } else {
                deb.velocity.y = 0.0f;
            }
            deb.velocity.x *= 0.72f;
            deb.velocity.z *= 0.72f;
        }
    }
    for (const entt::entity e : expired) {
        registry_.destroy(e);
    }

    // Update intact falling rigid-body voxel chunks (e.g. circular cutouts from walls!)
    std::vector<entt::entity> expiredChunks;
    auto chunkView = registry_.view<FallingBuildChunk>();
    for (const auto [e, fc] : chunkView.each()) {
        fc.ageSec += dt;
        if (fc.ageSec >= fc.maxAgeSec) {
            expiredChunks.push_back(e);
            continue;
        }
        fc.velocity.y = std::max(fc.velocity.y - 17.5f * dt, -20.0f);
        fc.position += fc.velocity * dt;
        fc.euler += fc.angularVel * dt;

        std::optional<f32> floorY;
        if (world_->isHeightmapMode()) {
            floorY = world_->sampleHeightmapY(fc.position.x, fc.position.z);
        }
        if (!buildPieces_.empty()) {
            if (const auto buildY = sampleBuildSupportY(
                    fc.position.x, fc.position.y, fc.position.z, buildPieces_);
                buildY.has_value()) {
                floorY = floorY.has_value() ? std::max(*floorY, *buildY) : buildY;
            }
        }
        if (floorY.has_value() && fc.position.y < *floorY + fc.halfHeight) {
            fc.position.y = *floorY + fc.halfHeight;
            if (fc.velocity.y < -0.9f) {
                fc.velocity.y = -fc.velocity.y * 0.28f;
                fc.angularVel *= 0.60f;
            } else {
                fc.velocity.y = 0.0f;
                fc.angularVel *= 0.80f;
            }
            fc.velocity.x *= 0.72f;
            fc.velocity.z *= 0.72f;
        }
    }
    for (const entt::entity e : expiredChunks) {
        registry_.destroy(e);
    }
}

void App::tryPlaceBuildPiece() {
    if (!world_->isHeightmapMode() || !buildPreview_.has_value()) {
        return;
    }
    const auto& ctrl = registry_.get<PlayerController>(playerEntity_);
    if (ctrl.hotbarIndex >= 4U) {
        return;
    }
    const i32 owned = buildPieceCounts_[ctrl.hotbarIndex];
    if (owned <= 0) {
        chat_.addMessage(
            "Out of pieces! Press C to craft from Wood.",
            glm::vec3{1.0f, 0.62f, 0.42f},
            elapsedSec_);
        placeCooldown_ = 0.28f;
        return;
    }
    if (!buildPreview_->valid) {
        return;
    }

    BuildPieceData piece = buildPreview_->piece;
    piece.volume = makeBuildPieceVolume(piece.key.type);
    const BuildPieceMeshData cpuMesh = buildPieceVolumeMesh(piece.volume);
    BuildPieceGpuMesh gpuMesh = renderer_->uploadBuildPieceMesh(cpuMesh);

    const entt::entity e = registry_.create();
    registry_.emplace<BuildPieceEntity>(e, BuildPieceEntity{piece, std::move(gpuMesh)});
    buildPieces_.emplace(piece.key, std::move(piece));
    buildPieceEntities_.emplace(buildPreview_->piece.key, e);
    --buildPieceCounts_[ctrl.hotbarIndex];
    placeCooldown_ = 0.20f;
}

void App::tryChiselAddVoxel() {
    if (!world_->isHeightmapMode() || buildPieces_.empty()) {
        return;
    }
    const auto& transform = registry_.get<Transform>(playerEntity_);
    const glm::vec3 fwd = transform.forward();
    const auto hit = raycastBuildPiecesHit(transform.position, fwd, 14.0f, buildPieces_);
    if (!hit.has_value()) {
        return;
    }
    auto it = buildPieces_.find(hit->key);
    if (it == buildPieces_.end() || it->second.volume.voxels.empty()) {
        return;
    }
    constexpr std::array<f32, 4> kChiselRadii{{0.08f, 0.22f, 0.42f, 0.68f}};
    const f32 radius = kChiselRadii[static_cast<std::size_t>(std::clamp(chiselSizeIndex_, 0, 3))];
    // Nudge slightly back toward camera so added voxels stick to the visible face
    const glm::vec3 placePos = hit->hitPos - fwd * 0.08f;
    if (addBuildPieceVoxelsAtWorldPoint(it->second, placePos, radius) > 0) {
        if (auto eIt = buildPieceEntities_.find(hit->key); eIt != buildPieceEntities_.end()) {
            auto& bp = registry_.get<BuildPieceEntity>(eIt->second);
            bp.data = it->second;
            bp.mesh = renderer_->uploadBuildPieceMesh(buildPieceVolumeMesh(it->second.volume));
        }
        placeCooldown_ = 0.14f;
    }
}

void App::tryDemolishBuildPiece(bool carveOnly) {
    if (!world_->isHeightmapMode() || buildPieces_.empty()) {
        return;
    }
    const auto& transform = registry_.get<Transform>(playerEntity_);
    const auto hit = raycastBuildPiecesHit(
        transform.position, transform.forward(), 14.0f, buildPieces_);
    if (!hit.has_value()) {
        return;
    }

    auto it = buildPieces_.find(hit->key);
    if (it == buildPieces_.end()) {
        return;
    }

    // Teardown-style 0.125m micro-voxel carving (Chisel LMB or X); Shift+X demolishes whole piece.
    if (carveOnly && !it->second.volume.voxels.empty()) {
        constexpr std::array<f32, 4> kChiselRadii{{0.08f, 0.22f, 0.42f, 0.68f}};
        const f32 radius = kChiselRadii[static_cast<std::size_t>(std::clamp(chiselSizeIndex_, 0, 3))];
        const BuildCarveResult carve = carveBuildPieceAtWorldPoint(it->second, hit->hitPos, radius);
        if (carve.removedVoxels > 0) {
            spawnWoodDebrisChips(carve.debrisWorldPositions, transform.position);
            // Spawn every disconnected island as an intact tumbling rigid-body voxel chunk!
            for (const DetachedBuildChunk& dc : carve.detachedChunks) {
                const BuildPieceMeshData cpuMesh = buildPieceVolumeMesh(dc.volume);
                if (cpuMesh.empty()) {
                    continue;
                }
                glm::vec3 pushDir = dc.worldCenter - transform.position;
                pushDir.y = 0.0f;
                const f32 pLen = glm::length(pushDir);
                pushDir = (pLen > 1e-4f) ? (pushDir / pLen) : glm::vec3{1.0f, 0.0f, 0.0f};

                const entt::entity fe = registry_.create();
                FallingBuildChunk fc{};
                fc.position = dc.worldCenter;
                fc.velocity = pushDir * 1.6f + glm::vec3{0.0f, 0.8f, 0.0f};
                fc.angularVel = glm::vec3{0.85f, 0.45f, -0.55f};
                fc.yawRad = dc.yawRad;
                fc.halfHeight = dc.halfHeight;
                fc.mesh = renderer_->uploadBuildPieceMesh(cpuMesh);
                registry_.emplace<FallingBuildChunk>(fe, std::move(fc));
            }
            if (!carve.shattered) {
                if (auto eIt = buildPieceEntities_.find(hit->key); eIt != buildPieceEntities_.end()) {
                    auto& bp = registry_.get<BuildPieceEntity>(eIt->second);
                    bp.data = it->second;
                    bp.mesh = renderer_->uploadBuildPieceMesh(buildPieceVolumeMesh(it->second.volume));
                }
                breakCooldown_ = 0.16f;
                return;
            }
        } else {
            return;
        }
    }

    i32 refunded = it->second.woodCost;
    i32 collapsedCount = 0;

    if (auto eIt = buildPieceEntities_.find(hit->key); eIt != buildPieceEntities_.end()) {
        registry_.destroy(eIt->second);
        buildPieceEntities_.erase(eIt);
    }
    buildPieces_.erase(it);

    // Fortnite-style structural collapse BFS: any pieces no longer connected to terrain fall & refund wood!
    const std::vector<BuildCellKey> unsupported = findUnsupportedPieces(
        buildPieces_,
        [this](f32 wx, f32 wz) noexcept {
            return world_->sampleHeightmapY(wx, wz);
        });
    for (const BuildCellKey& uKey : unsupported) {
        if (auto uIt = buildPieces_.find(uKey); uIt != buildPieces_.end()) {
            refunded += uIt->second.woodCost;
            buildPieces_.erase(uIt);
            ++collapsedCount;
        }
        if (auto eIt = buildPieceEntities_.find(uKey); eIt != buildPieceEntities_.end()) {
            registry_.destroy(eIt->second);
            buildPieceEntities_.erase(eIt);
        }
    }

    woodCount_ += refunded;
    breakCooldown_ = 0.22f;

    char buf[128]{};
    if (collapsedCount > 0) {
        std::snprintf(
            buf, sizeof(buf),
            "Shattered! %d unsupported piece(s) collapsed (+%d Wood, Total: %d)",
            collapsedCount, refunded, woodCount_);
    } else {
        std::snprintf(
            buf, sizeof(buf),
            "Demolished (+%d Wood, Total: %d)", refunded, woodCount_);
    }
    chat_.addMessage(buf, glm::vec3{1.0f, 0.86f, 0.45f}, elapsedSec_);
}

void App::regenerateWorld(const TerrainConfig& newTerrain) {
    config_.world.seed = newTerrain.seed;
    config_.world.terrain = newTerrain;
    config_.world.layer = WorldLayerId{WorldLayerType::Overworld, 0, 0};
    activeLayer_ = config_.world.layer;

    // 1. Stop & join all worker threads first before releasing GPU entities
    world_.reset();

    // 2. Destroy old Chunk, TerrainChunk & Tree GPU/ECS resources while GL context is alive
    for (const entt::entity e : registry_.view<ChunkTag>()) {
        registry_.destroy(e);
    }
    for (const entt::entity e : registry_.view<TerrainChunkTag>()) {
        registry_.destroy(e);
    }
    for (const entt::entity e : registry_.view<RiverRegionTag>()) {
        registry_.destroy(e);
    }
    for (const entt::entity e : registry_.view<TreeEntity>()) {
        registry_.destroy(e);
    }
    for (const entt::entity e : registry_.view<DroppedItem>()) {
        registry_.destroy(e);
    }
    clearBuildPieces();
    spawnedTreeColumns_.clear();
    choppedTreeKeys_.clear();
    pendingTreeRegrowth_.clear();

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

void App::switchWorldLayer(WorldLayerId targetLayer, const glm::vec3& spawnPos) {
    activeLayer_ = targetLayer;
    WorldConfig layerCfg = config_.world;
    layerCfg.layer = targetLayer;

    // 1. Stop & join all worker threads first before releasing GPU entities
    world_.reset();

    // 2. Destroy old Chunk, TerrainChunk, Mob, Tree & Drop GPU/ECS resources while GL context is alive
    for (const entt::entity e : registry_.view<ChunkTag>()) {
        registry_.destroy(e);
    }
    for (const entt::entity e : registry_.view<TerrainChunkTag>()) {
        registry_.destroy(e);
    }
    for (const entt::entity e : registry_.view<RiverRegionTag>()) {
        registry_.destroy(e);
    }
    for (const entt::entity e : registry_.view<MobBody>()) {
        registry_.destroy(e);
    }
    for (const entt::entity e : registry_.view<TreeEntity>()) {
        registry_.destroy(e);
    }
    for (const entt::entity e : registry_.view<DroppedItem>()) {
        registry_.destroy(e);
    }
    clearBuildPieces();
    spawnedTreeColumns_.clear();
    choppedTreeKeys_.clear();
    pendingTreeRegrowth_.clear();

    // 3. Spin up fresh World for the target layer (Overworld or Mine)
    world_ = std::make_unique<World>(layerCfg);
    mapDirty_ = true;

    auto& ctrl = registry_.get<PlayerController>(playerEntity_);
    auto& transform = registry_.get<Transform>(playerEntity_);
    ctrl.body.position = spawnPos;
    ctrl.body.velocity = glm::vec3{0.0f};
    ctrl.body.onGround = false;
    transform.position = ctrl.body.eyePosition();

    if (targetLayer.type == WorldLayerType::Mine) {
        char buf[128]{};
        std::snprintf(
            buf,
            sizeof(buf),
            "Entered Underground Mine (Floor %d). Press E on Mine Shaft to return to Overworld.",
            targetLayer.floor);
        chat_.addMessage(buf, glm::vec3{1.0f, 0.85f, 0.40f}, elapsedSec_);
    } else {
        chat_.addMessage(
            "Returned to Overworld.",
            glm::vec3{0.55f, 0.95f, 0.65f},
            elapsedSec_);
    }
}

void App::tryInteractTargetedBlock() {
    const auto& ctrl = registry_.get<PlayerController>(playerEntity_);
    if (world_->isHeightmapMode()) {
        // In Valheim-style Overworld, pressing E while aiming at the ground (or holding MineShaft slot) enters the Voxel Mine!
        if (terrainHit_.has_value() || ctrl.selectedBlock() == BlockId::MineShaft) {
            overworldReturnPos_ = ctrl.body.position + glm::vec3{0.0f, 1.0f, 0.0f};
            const i32 shaftX = terrainHit_.has_value()
                ? static_cast<i32>(std::floor(terrainHit_->point.x))
                : static_cast<i32>(std::floor(ctrl.body.position.x));
            const i32 shaftZ = terrainHit_.has_value()
                ? static_cast<i32>(std::floor(terrainHit_->point.z))
                : static_cast<i32>(std::floor(ctrl.body.position.z));
            const i32 shaftId = static_cast<i32>(
                (static_cast<u32>(shaftX) * 73856093U) ^
                (static_cast<u32>(shaftZ) * 83492791U));
            switchWorldLayer(
                WorldLayerId{WorldLayerType::Mine, shaftId & 0xFFFF, 1},
                glm::vec3{2.5f, 20.1f, 0.5f});
        }
        return;
    }

    if (!targetedHit_.has_value()) {
        return;
    }
    const BlockId hitBlock = world_->getBlock(targetedHit_->x, targetedHit_->y, targetedHit_->z);
    if (baseBlock(hitBlock) != BlockId::MineShaft) {
        return;
    }

    if (activeLayer_.type == WorldLayerType::Overworld) {
        overworldReturnPos_ = ctrl.body.position + glm::vec3{0.0f, 0.5f, 0.0f};
        const i32 shaftId = static_cast<i32>(
            (static_cast<u32>(targetedHit_->x) * 73856093U) ^
            (static_cast<u32>(targetedHit_->z) * 83492791U));
        switchWorldLayer(
            WorldLayerId{WorldLayerType::Mine, shaftId & 0xFFFF, 1},
            glm::vec3{2.5f, 20.1f, 0.5f});
    } else {
        switchWorldLayer(
            WorldLayerId{WorldLayerType::Overworld, 0, 0},
            overworldReturnPos_);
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
    cb.growTrees = [this](f32 amount) { growTreesBy(amount); };
    cb.reloadTextures = [this]() { reloadFoliageTextures(); };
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
    const bool heightmapMode = world_->isHeightmapMode();
    const auto view = registry_.view<MobBody, WanderAi, MobVisual>();
    for (const auto [entity, mob, ai, vis] : view.each()) {
        if (heightmapMode) {
            if (!world_->isHeightmapLoaded(mob.body.position.x, mob.body.position.z)) {
                mob.body.velocity = glm::vec3{0.0f};
                continue;
            }
            stepMobAiAndPhysicsHeightmap(
                mob,
                ai,
                dt,
                [this](f32 wx, f32 wz) noexcept {
                    return world_->sampleHeightmapY(wx, wz);
                },
                world_->waterLevelY());
            vis.light = packLight(0, 0, 0, 15);
            continue;
        }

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
                if (mainMenuUi_.isOpen()) {
                    if (event.button.button == SDL_BUTTON_LEFT) {
                        const MainMenuAction action = mainMenuUi_.onMouseDown(
                            event.button.x, event.button.y, viewportWidth_, viewportHeight_);
                        if (action == MainMenuAction::Play) {
                            mainMenuUi_.setOpen(false);
                            setMouseCaptured(true);
                        } else if (action == MainMenuAction::PrefabEditor) {
                            enterPrefabEditor();
                        } else if (action == MainMenuAction::Exit) {
                            running_ = false;
                        }
                    }
                    break;
                }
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
                if (craftUi_.isOpen()) {
                    if (event.button.button == SDL_BUTTON_LEFT) {
                        bool closeClicked = false;
                        const auto crafted = craftUi_.onMouseDown(
                            event.button.x, event.button.y,
                            viewportWidth_, viewportHeight_,
                            woodCount_, buildPieceCounts_, closeClicked);
                        if (closeClicked) {
                            toggleCraftUi();
                        } else if (crafted.has_value()) {
                            const i32 cost = buildPieceWoodCost(*crafted);
                            if (woodCount_ >= cost) {
                                woodCount_ -= cost;
                                const auto idx = static_cast<std::size_t>(*crafted);
                                ++buildPieceCounts_[idx];
                                char buf[96]{};
                                std::snprintf(
                                    buf, sizeof(buf), "Crafted 1x %s (Owned: %d, Wood: %d)",
                                    buildPieceName(*crafted), buildPieceCounts_[idx], woodCount_);
                                chat_.addMessage(buf, glm::vec3{0.58f, 0.96f, 0.68f}, elapsedSec_);
                            }
                        }
                    }
                    break;
                }
                if (!mouseCaptured_) {
                    if (event.button.button == SDL_BUTTON_LEFT) {
                        setMouseCaptured(true);
                    }
                } else {
                    const auto& ctrl = registry_.get<PlayerController>(playerEntity_);
                    if (world_->isHeightmapMode() && ctrl.hotbarIndex < 4U) {
                        if (event.button.button == SDL_BUTTON_LEFT) {
                            leftMouseHeld_ = true;
                            tryPlaceBuildPiece();
                        }
                    } else if (world_->isHeightmapMode() && ctrl.hotbarIndex == 7U) {
                        if (event.button.button == SDL_BUTTON_LEFT) {
                            leftMouseHeld_ = true;
                            tryDemolishBuildPiece(true);
                        } else if (event.button.button == SDL_BUTTON_RIGHT) {
                            rightMouseHeld_ = true;
                            tryChiselAddVoxel();
                        }
                    } else if (event.button.button == SDL_BUTTON_LEFT) {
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
                if (mainMenuUi_.isOpen()) {
                    mainMenuUi_.onMouseMove(
                        event.motion.x, event.motion.y, viewportWidth_, viewportHeight_);
                } else if (worldGenUi_.isOpen()) {
                    worldGenUi_.onMouseMove(
                        event.motion.x, event.motion.y, viewportWidth_, viewportHeight_);
                } else if (craftUi_.isOpen()) {
                    craftUi_.onMouseMove(
                        event.motion.x, event.motion.y, viewportWidth_, viewportHeight_,
                        woodCount_, buildPieceCounts_);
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
                if (mainMenuUi_.isOpen()) {
                    if (sc == SDL_SCANCODE_RETURN || sc == SDL_SCANCODE_KP_ENTER || sc == SDL_SCANCODE_SPACE) {
                        mainMenuUi_.setOpen(false);
                        setMouseCaptured(true);
                    } else if (sc == SDL_SCANCODE_ESCAPE) {
                        running_ = false;
                    }
                    break;
                }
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
                    if (craftUi_.isOpen()) {
                        toggleCraftUi();
                    } else if (worldGenUi_.isOpen()) {
                        toggleWorldGenUi();
                    } else if (mapOpen_) {
                        mapOpen_ = false;
                    } else if (mouseCaptured_) {
                        setMouseCaptured(false);
                    } else {
                        running_ = false;
                    }
                } else if (sc == SDL_SCANCODE_C) {
                    toggleCraftUi();
                } else if (sc == SDL_SCANCODE_R) {
                    buildRotOffset_ = static_cast<u8>((buildRotOffset_ + 1U) & 3U);
                } else if (sc == SDL_SCANCODE_X) {
                    const bool shiftHeld = (SDL_GetModState() & SDL_KMOD_SHIFT) != 0;
                    tryDemolishBuildPiece(!shiftHeld);
                } else if (sc == SDL_SCANCODE_E) {
                    tryInteractTargetedBlock();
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
                    const auto& ctrl = registry_.get<PlayerController>(playerEntity_);
                    if (world_->isHeightmapMode() && ctrl.hotbarIndex == 7U) {
                        chiselSizeIndex_ = (chiselSizeIndex_ + 1) % 4;
                        char buf[64]{};
                        std::snprintf(buf, sizeof(buf), "Chisel Size: %dx", chiselSizeIndex_ + 1);
                        chat_.addMessage(buf, glm::vec3{0.62f, 0.96f, 1.0f}, elapsedSec_);
                    } else {
                        timePreset_ = (timePreset_ + 1) % 3;
                    }
                } else if (sc == SDL_SCANCODE_F1) {
                    wireframe_ = !wireframe_;
                } else if (sc == SDL_SCANCODE_F2) {
                    auto& ctrl = registry_.get<PlayerController>(playerEntity_);
                    ctrl.flyMode = !ctrl.flyMode;
                    ctrl.body.velocity = glm::vec3{0.0f};
                    ctrl.body.onGround = false;
                } else if (sc == SDL_SCANCODE_F3) {
                    showMobPaths_ = !showMobPaths_;
                } else if (sc == SDL_SCANCODE_F6 && prefabEditorMode_) {
                    calculatePrefabBounds();
                } else if (sc == SDL_SCANCODE_F7 && prefabEditorMode_) {
                    saveCurrentPrefab();
                } else if (sc == SDL_SCANCODE_F8 && prefabEditorMode_) {
                    exitPrefabEditorToMenu();
                } else if (sc == SDL_SCANCODE_F5) {
                    reloadFoliageTextures();
                    chat_.addMessage(
                        "Foliage textures reloaded from assets/textures",
                        glm::vec3{0.52f, 0.96f, 0.58f},
                        elapsedSec_);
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

    const bool allowInput = !mainMenuUi_.isOpen() && !chat_.isOpen() && !worldGenUi_.isOpen() && !craftUi_.isOpen();
    if (mainMenuUi_.isOpen()) {
        // Gentle scenic pan over the live 3D world while on the Main Menu
        transform.yawDeg += dt * 4.5f;
        transform.pitchDeg = -14.0f;
    }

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
        const bool heightmapMode = world_->isHeightmapMode();
        const bool terrainReady = heightmapMode
            ? world_->isHeightmapLoaded(ctrl.body.position.x, ctrl.body.position.z)
            : (world_->isChunkLoaded(worldToChunkCoord(
                   ctrl.body.position.x, ctrl.body.position.y - 0.1f, ctrl.body.position.z)) &&
               world_->isChunkLoaded(worldToChunkCoord(
                   ctrl.body.position.x, ctrl.body.position.y + 0.5f, ctrl.body.position.z)));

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

            if (heightmapMode) {
                const glm::vec3 prevPos = ctrl.body.position;
                stepPlayerPhysicsHeightmap(
                    ctrl.body,
                    moveInput,
                    dt,
                    [this, prevY = prevPos.y](f32 wx, f32 wz) noexcept -> std::optional<f32> {
                        const auto hmY = world_->sampleHeightmapY(wx, wz);
                        const auto buildY = sampleBuildSupportY(wx, prevY, wz, buildPieces_);
                        if (hmY.has_value() && buildY.has_value()) {
                            return std::max(*hmY, *buildY);
                        }
                        return buildY.has_value() ? buildY : hmY;
                    },
                    world_->waterLevelY(),
                    ctrl.physics);

                if (!buildPieces_.empty() &&
                    collidesWithBuildWalls(
                        ctrl.body.position.x,
                        ctrl.body.position.y,
                        ctrl.body.position.z,
                        ctrl.body.halfWidth,
                        ctrl.body.height,
                        buildPieces_)) {
                    // Slide along X or Z axis independently against solid build walls
                    const bool blockX = collidesWithBuildWalls(
                        ctrl.body.position.x,
                        ctrl.body.position.y,
                        prevPos.z,
                        ctrl.body.halfWidth,
                        ctrl.body.height,
                        buildPieces_);
                    const bool blockZ = collidesWithBuildWalls(
                        prevPos.x,
                        ctrl.body.position.y,
                        ctrl.body.position.z,
                        ctrl.body.halfWidth,
                        ctrl.body.height,
                        buildPieces_);
                    if (blockX) {
                        ctrl.body.position.x = prevPos.x;
                        ctrl.body.velocity.x = 0.0f;
                    }
                    if (blockZ) {
                        ctrl.body.position.z = prevPos.z;
                        ctrl.body.velocity.z = 0.0f;
                    }
                    if (!blockX && !blockZ) {
                        ctrl.body.position.x = prevPos.x;
                        ctrl.body.position.z = prevPos.z;
                        ctrl.body.velocity.x = 0.0f;
                        ctrl.body.velocity.z = 0.0f;
                    }
                }
            } else {
                stepPlayerPhysics(
                    ctrl.body,
                    moveInput,
                    dt,
                    [this](i32 wx, i32 wy, i32 wz) noexcept {
                        return world_->getBlock(wx, wy, wz);
                    },
                    ctrl.physics);
            }
        } else {
            ctrl.body.velocity = glm::vec3{0.0f};
        }
    }

    transform.position = ctrl.body.eyePosition();
    syncTreesWithWorld();
    updateTrees(dt);
    updateDroppedItems(dt);
    updateWoodDebris(dt);
    updateMobs(dt);
    handleBlockEditing(dt);
}

void App::syncTreesWithWorld() {
    if (activeLayer_.type != WorldLayerType::Overworld) {
        return;
    }

    const auto& loadedCols = world_->columns();

    // Remove trees belonging to unloaded columns
    std::vector<entt::entity> toDestroy;
    auto view = registry_.view<const TreeEntity>();
    for (const auto [e, tree] : view.each()) {
        if (!loadedCols.contains(tree.column)) {
            toDestroy.push_back(e);
        }
    }
    for (const entt::entity e : toDestroy) {
        registry_.destroy(e);
    }

    for (auto it = spawnedTreeColumns_.begin(); it != spawnedTreeColumns_.end();) {
        if (!loadedCols.contains(*it)) {
            it = spawnedTreeColumns_.erase(it);
        } else {
            ++it;
        }
    }

    // Spawn deterministic trees for newly loaded Overworld columns
    const i32 seed = config_.world.seed;
    const i32 waterLvl = world_->waterLevel();
    const i32 snowLvl = world_->snowLevel();
    for (const auto& [colCoord, colMeta] : loadedCols) {
        if (spawnedTreeColumns_.contains(colCoord)) {
            continue;
        }
        if (world_->isHeightmapMode() &&
            !world_->isHeightmapLoaded(
                static_cast<f32>(colCoord.x * kChunkSize + 8),
                static_cast<f32>(colCoord.z * kChunkSize + 8))) {
            continue;
        }
        spawnedTreeColumns_.insert(colCoord);

        const std::vector<TreePlacement> placements =
            generateColumnTrees(seed, *colMeta, waterLvl, snowLvl);
        for (TreePlacement p : placements) {
            if (choppedTreeKeys_.contains(p.key)) {
                continue;
            }
            if (world_->isHeightmapMode()) {
                if (world_->isInRiverChannel(p.basePos.x, p.basePos.z)) {
                    continue; // Never spawn trees inside flowing mountain rivers
                }
                if (const auto h = world_->sampleHeightmapY(p.basePos.x, p.basePos.z);
                    h.has_value()) {
                    // Seat roots slightly below the heightmap surface so slopes never show floating trunks
                    p.basePos.y = *h - 0.14f;
                }
            }
            spawnTreeEntity(p, colCoord, p.initialGrowth);
        }
    }

    // Sapling regrowth is delayed after chopping and survives column unloads.
    for (auto it = pendingTreeRegrowth_.begin(); it != pendingTreeRegrowth_.end();) {
        if (it->timerSec > 0.0f || !loadedCols.contains(it->column)) {
            ++it;
            continue;
        }
        spawnTreeEntity(it->placement, it->column, 0.15f);
        choppedTreeKeys_.erase(it->key);
        it = pendingTreeRegrowth_.erase(it);
    }
}

void App::spawnTreeEntity(
    const TreePlacement& placement,
    const ColumnCoord& column,
    f32 growth) {
    const entt::entity e = registry_.create();
    TreeEntity tree{};
    tree.key = placement.key;
    tree.treeSeed = placement.treeSeed;
    tree.column = column;
    tree.species = placement.species;
    tree.basePos = placement.basePos;
    tree.scale = placement.scale;
    tree.yawRad = placement.yawRad;
    tree.growth = clampTreeGrowth(growth);
    tree.growthRate = growthRateForSeed(placement.treeSeed);
    tree.hp = placement.maxHp;
    tree.maxHp = placement.maxHp;
    tree.woodYield = placement.woodYield;
    tree.light = packLight(0, 0, 0, 15);
    refreshTreeGrowth(tree, true);
    registry_.emplace<TreeEntity>(e, tree);
}

void App::spawnWoodDrops(const glm::vec3& basePos, const glm::vec2& fallDir, i32 count) {
    for (i32 i = 0; i < count; ++i) {
        const f32 along = 1.2f + static_cast<f32>(i) * 1.15f;
        const f32 sideJitter = (static_cast<f32>(i % 2) - 0.5f) * 0.65f;
        const glm::vec3 spawnPos{
            basePos.x + fallDir.x * along - fallDir.y * sideJitter,
            basePos.y + 0.9f,
            basePos.z + fallDir.y * along + fallDir.x * sideJitter,
        };
        const entt::entity e = registry_.create();
        DroppedItem drop{};
        drop.block = BlockId::Wood;
        drop.amount = 1;
        drop.position = spawnPos;
        drop.velocity = glm::vec3{fallDir.x * 1.2f, 2.8f + static_cast<f32>(i) * 0.3f, fallDir.y * 1.2f};
        drop.bobPhase = static_cast<f32>(i) * 1.7f;
        drop.light = packLight(0, 0, 0, 15);
        registry_.emplace<DroppedItem>(e, drop);
    }
}

void App::updateTrees(f32 dt) {
    std::vector<entt::entity> finished;
    auto view = registry_.view<TreeEntity>();
    for (const auto [e, tree] : view.each()) {
        if (tree.shakeTimer > 0.0f) {
            tree.shakeTimer = std::max(0.0f, tree.shakeTimer - dt);
        }
        if (tree.falling) {
            tree.fallProgress += dt * 1.25f;
            if (tree.fallProgress >= 1.0f) {
                spawnWoodDrops(tree.basePos, tree.fallDir, tree.woodYield);
                finished.push_back(e);
            }
            continue;
        }

        if (tree.growth < 1.0f) {
            tree.growth = std::min(1.0f, tree.growth + tree.growthRate * dt);
            refreshTreeGrowth(tree);
        }
    }
    for (const entt::entity e : finished) {
        registry_.destroy(e);
    }

    for (PendingTreeRegrowth& pending : pendingTreeRegrowth_) {
        if (pending.timerSec > 0.0f) {
            pending.timerSec = std::max(0.0f, pending.timerSec - dt);
        }
    }
}

void App::growTreesBy(f32 amount) {
    const f32 bonus = std::clamp(amount, 0.01f, 1.0f);
    for (auto [e, tree] : registry_.view<TreeEntity>().each()) {
        (void)e;
        if (tree.falling) {
            continue;
        }
        tree.growth = std::min(1.0f, tree.growth + bonus);
        refreshTreeGrowth(tree, true);
    }
}

void App::reloadFoliageTextures() {
    renderer_->reloadFoliageTextures();
}

void App::updateDroppedItems(f32 dt) {
    const glm::vec3 playerPos = registry_.get<PlayerController>(playerEntity_).body.position +
                                glm::vec3{0.0f, 0.9f, 0.0f};
    std::vector<entt::entity> pickedUp;

    auto view = registry_.view<DroppedItem>();
    for (const auto [e, drop] : view.each()) {
        drop.ageSec += dt;
        drop.velocity.y = std::max(drop.velocity.y - 16.0f * dt, -18.0f);
        drop.position += drop.velocity * dt;

        // Heightmap / Smooth terrain / Crisp block floor resting collision
        if (drop.velocity.y <= 0.0f) {
            if (world_->isHeightmapMode()) {
                const auto hmFloor = world_->sampleHeightmapY(drop.position.x, drop.position.z);
                if (hmFloor.has_value() && (drop.position.y - 0.16f) <= *hmFloor) {
                    drop.position.y = *hmFloor + 0.16f;
                    drop.velocity.y = 0.0f;
                    drop.velocity.x *= 0.82f;
                    drop.velocity.z *= 0.82f;
                }
            } else {
                const auto smoothFloor = sampleSmoothSurfaceY(
                    drop.position.x,
                    drop.position.y - 0.16f,
                    drop.position.z,
                    [this](i32 wx, i32 wy, i32 wz) noexcept {
                        return world_->getBlock(wx, wy, wz);
                    },
                    2);
                if (smoothFloor.has_value() && (drop.position.y - 0.16f) <= *smoothFloor) {
                    drop.position.y = *smoothFloor + 0.16f;
                    drop.velocity.y = 0.0f;
                    drop.velocity.x *= 0.82f;
                    drop.velocity.z *= 0.82f;
                } else {
                    const i32 bx = static_cast<i32>(std::floor(drop.position.x));
                    const i32 by = static_cast<i32>(std::floor(drop.position.y - 0.16f));
                    const i32 bz = static_cast<i32>(std::floor(drop.position.z));
                    const BlockId floorBlock = world_->getBlock(bx, by, bz);
                    if (isCollidable(floorBlock) && !isSmoothTerrain(floorBlock)) {
                        const f32 topY = static_cast<f32>(by) + blockTopHeight(floorBlock);
                        if ((drop.position.y - 0.16f) <= topY) {
                            drop.position.y = topY + 0.16f;
                            drop.velocity.y = 0.0f;
                            drop.velocity.x *= 0.82f;
                            drop.velocity.z *= 0.82f;
                        }
                    }
                }
            }
        }

        // Auto-pickup magnet when player is close
        const glm::vec3 toPlayer = playerPos - drop.position;
        const f32 dist = glm::length(toPlayer);
        if (dist < 2.8f && drop.ageSec > 0.25f) {
            if (dist < 0.95f) {
                woodCount_ += drop.amount;
                pickedUp.push_back(e);
            } else {
                drop.position += (toPlayer / dist) * (7.5f * dt);
            }
        }
    }

    if (!pickedUp.empty()) {
        for (const entt::entity e : pickedUp) {
            registry_.destroy(e);
        }
        char buf[96]{};
        std::snprintf(buf, sizeof(buf), "+%zu Wood (Total: %d)", pickedUp.size(), woodCount_);
        chat_.addMessage(buf, glm::vec3{0.82f, 0.95f, 0.55f}, elapsedSec_);
    }
}

void App::handleBlockEditing(f32 dt) {
    const auto& transform = registry_.get<Transform>(playerEntity_);
    const auto& ctrl = registry_.get<PlayerController>(playerEntity_);

    if (world_->isHeightmapMode()) {
        targetedHit_.reset();
        terrainHit_ = raycastHeightmap(
            transform.position,
            transform.forward(),
            std::max(ctrl.reachDistance, 14.0f),
            [this](f32 wx, f32 wz) noexcept {
                return world_->sampleHeightmapY(wx, wz);
            });

        breakCooldown_ = std::max(0.0f, breakCooldown_ - dt);
        placeCooldown_ = std::max(0.0f, placeCooldown_ - dt);

        if (ctrl.hotbarIndex < 4U) {
            buildPreview_ = computeBuildPlacement(
                transform.position,
                transform.forward(),
                14.0f,
                static_cast<BuildPieceType>(ctrl.hotbarIndex),
                buildRotOffset_,
                [this](f32 wx, f32 wz) noexcept {
                    return world_->sampleHeightmapY(wx, wz);
                },
                buildPieces_);
        } else {
            buildPreview_.reset();
        }

        if (mouseCaptured_ && ctrl.hotbarIndex >= 4U && ctrl.hotbarIndex <= 6U) {
            if (leftMouseHeld_ && breakCooldown_ <= 0.0f) {
                if (!tryChopTargetedTree() && terrainHit_.has_value()) {
                    const TerraformMode mode = (ctrl.hotbarIndex == 4U)
                        ? TerraformMode::Raise
                        : ((ctrl.hotbarIndex == 5U) ? TerraformMode::Lower : TerraformMode::Flatten);
                    const f32 strength = (mode == TerraformMode::Flatten) ? 0.35f : 0.28f;
                    if (world_->applyTerraformBrush(
                            terrainHit_->point.x,
                            terrainHit_->point.z,
                            terraformBrushRadius_,
                            mode,
                            strength,
                            ctrl.body.position.y,
                            registry_,
                            *renderer_)) {
                        mapDirty_ = true;
                        breakCooldown_ = 0.06f;
                    }
                }
            }
            if (rightMouseHeld_ && placeCooldown_ <= 0.0f && terrainHit_.has_value()) {
                if (world_->applyTerraformBrush(
                        terrainHit_->point.x,
                        terrainHit_->point.z,
                        terraformBrushRadius_,
                        TerraformMode::Raise,
                        0.28f,
                        ctrl.body.position.y,
                        registry_,
                        *renderer_)) {
                    mapDirty_ = true;
                    placeCooldown_ = 0.06f;
                }
            }
        } else if (mouseCaptured_ && ctrl.hotbarIndex > 6U && leftMouseHeld_ && breakCooldown_ <= 0.0f) {
            static_cast<void>(tryChopTargetedTree());
        }
        return;
    }
    buildPreview_.reset();

    terrainHit_.reset();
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
    const RenderStats& renderStats) {
    const auto& ctrl = registry_.get<PlayerController>(playerEntity_);
    const auto& pos = ctrl.body.position;
    const char* modeStr = ctrl.flyMode ? "FLY" : (ctrl.body.inWater ? "SWIM" : "WALK");

    char title[256]{};
    if (activeLayer_.type == WorldLayerType::Mine) {
        std::snprintf(
            title,
            sizeof(title),
            "Voxel Game | %.0f FPS | [MINE F%d | %s] | Pos (%.1f, %.1f, %.1f) | Chunks %u/%u | Tris %u",
            static_cast<f64>(fps),
            activeLayer_.floor,
            modeStr,
            static_cast<f64>(pos.x),
            static_cast<f64>(pos.y),
            static_cast<f64>(pos.z),
            renderStats.chunksDrawn,
            renderStats.chunksTotal,
            renderStats.trianglesDrawn);
    } else {
        const RegionInfo reg = sampleRegion(
            config_.world.seed,
            static_cast<i32>(std::floor(pos.x)),
            static_cast<i32>(std::floor(pos.z)));
        std::snprintf(
            title,
            sizeof(title),
            "Voxel Game | %.0f FPS | [%s Lv.%d-%d | %s/%s] | Wood:%d | Pos (%.1f, %.1f, %.1f) | Chunks %u/%u | Tris %u",
            static_cast<f64>(fps),
            reg.name,
            reg.levelMin,
            reg.levelMax,
            modeStr,
            timePresetName(timePreset_),
            woodCount_,
            static_cast<f64>(pos.x),
            static_cast<f64>(pos.y),
            static_cast<f64>(pos.z),
            renderStats.chunksDrawn,
            renderStats.chunksTotal,
            renderStats.trianglesDrawn);
    }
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

        const auto& camTransform = registry_.get<Transform>(playerEntity_);
        const glm::vec3 camPos = camTransform.position;
        const glm::vec3 camFwd = camTransform.forward();
        [[maybe_unused]] const WorldStats worldStats = world_->update(camPos, registry_, *renderer_, camFwd);
        world_->stepDynamicWater(dt, registry_, *renderer_);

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
        daylight.waterLevel = world_->waterLevelY();
        daylight.snowLevel = static_cast<f32>(world_->snowLevel());
        const f32 nearEdge = static_cast<f32>(world_->config().horizontalRadius * kChunkSize);
        if (activeLayer_.type == WorldLayerType::Mine) {
            daylight.skyColor = glm::vec3{0.02f, 0.02f, 0.03f};
            daylight.sunIntensity = 0.04f;
            daylight.fogStart = nearEdge * 0.25f;
            daylight.fogEnd = nearEdge * 0.75f;
        } else {
            daylight.fogStart = nearEdge * 0.58f;
            daylight.fogEnd = nearEdge * 0.96f;
        }

        std::optional<BrushRingOverlay> brushRing;
        std::optional<BuildGhostOverlay> buildGhost;
        const bool anyUiOpen = mainMenuUi_.isOpen() || mapOpen_ || chat_.isOpen() || worldGenUi_.isOpen() || craftUi_.isOpen();
        if (world_->isHeightmapMode() && !anyUiOpen) {
            const auto& ctrl = registry_.get<PlayerController>(playerEntity_);
            if (ctrl.hotbarIndex >= 4U && ctrl.hotbarIndex <= 6U && terrainHit_.has_value()) {
                const glm::vec3 ringCol = (ctrl.hotbarIndex == 6U)
                    ? glm::vec3{0.35f, 0.88f, 1.0f}   // Flatten (Cyan)
                    : ((ctrl.hotbarIndex == 4U)
                           ? glm::vec3{1.0f, 0.84f, 0.32f}  // Raise (Gold)
                           : glm::vec3{0.96f, 0.56f, 0.30f}); // Lower (Amber)
                brushRing = BrushRingOverlay{terrainHit_->point, terraformBrushRadius_, ringCol};
            } else if (ctrl.hotbarIndex < 4U && buildPreview_.has_value()) {
                const bool canAffordPiece = (buildPieceCounts_[ctrl.hotbarIndex] > 0);
                buildGhost = BuildGhostOverlay{
                    buildPreview_->piece,
                    buildPreview_->valid && canAffordPiece,
                };
            }
        }

        const HotbarHudState hotbarHud{
            buildPieceCounts_,
            woodCount_,
            world_->isHeightmapMode(),
            chiselSizeIndex_,
        };

        std::optional<PrefabBoundsOverlay> prefabBounds;
        if (prefabEditorMode_ && calculatedPrefab_.has_value()) {
            prefabBounds = PrefabBoundsOverlay{
                prefabAnchorWorld_ + calculatedPrefab_->boundsMin,
                prefabAnchorWorld_ + calculatedPrefab_->boundsMax,
            };
        }

        const bool showMapNow = mapOpen_ || (config_.smokeTest && smokeRenderedFrames == 5);
        const RenderStats renderStats = renderer_->renderFrame(
            registry_,
            playerEntity_,
            viewportWidth_,
            viewportHeight_,
            wireframe_,
            selectedBlock,
            !config_.smokeTest && !mainMenuUi_.isOpen() && !chat_.isOpen() && !worldGenUi_.isOpen() && !craftUi_.isOpen(),
            showMapNow,
            daylight,
            &chat_,
            elapsedSec_,
            showMobPaths_,
            &worldGenUi_,
            brushRing,
            &craftUi_,
            buildGhost,
            &hotbarHud,
            &mainMenuUi_,
            prefabBounds,
            prefabEditorMode_);
        SDL_GL_SwapWindow(window_.get());

        ++fpsFrames;
        titleTimerSec += rawDt;
        if (!config_.smokeTest && titleTimerSec >= 0.25) {
            const f32 fps = static_cast<f32>(static_cast<f64>(fpsFrames) / titleTimerSec);
            updateWindowTitle(fps, renderStats);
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
                    "Smoke test passed (%.2fs, loaded=%u, meshed=%u, drawn=%u, culled=%u, tris=%u, GL_NO_ERROR)\n",
                    elapsedSec,
                    worldStats.loadedChunks,
                    worldStats.meshedChunks,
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
