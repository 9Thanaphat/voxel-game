#include "core/App.hpp"
#include "ecs/Components.hpp"
#include "gfx/DebugCallback.hpp"
#include "world/MobSystem.hpp"
#include "world/RegionMeta.hpp"
#include "world/Physics.hpp"
#include "world/SmoothTerrain.hpp"

#include <glad/gl.h>
#include <SDL3/SDL_dialog.h>
#include <glm/glm.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <mutex>
#include <stdexcept>
#include <string>

namespace voxel {

namespace {

struct ModelDialogResult {
    std::mutex mutex;
    bool open=false, ready=false, failed=false;
    std::optional<std::filesystem::path> path;
};
ModelDialogResult modelDialog;
void SDLCALL modelDialogCallback(void*,const char* const* files,int) {
    std::lock_guard lock(modelDialog.mutex);
    modelDialog.failed=files==nullptr;
    modelDialog.path.reset();
    if (files && files[0]) {
        std::u8string utf8;
        for (const char* p=files[0];*p;++p) utf8.push_back(static_cast<char8_t>(static_cast<unsigned char>(*p)));
        modelDialog.path=std::filesystem::path(utf8);
    }
    modelDialog.ready=true;
}
void openModelDialog(SDL_Window* window) {
    {
        std::lock_guard lock(modelDialog.mutex);
        if (modelDialog.open) return;
        modelDialog.open=true;
    }
    static const SDL_DialogFileFilter filter{"Wavefront OBJ","obj"};
    SDL_ShowOpenFileDialog(modelDialogCallback,nullptr,window,&filter,1,nullptr,false);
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
    if (const char* data = std::getenv("LOCALAPPDATA")) animationDirectory_ = std::filesystem::path(data) / "VoxelGame" / "animations";
    else if (const char* home = std::getenv("HOME")) animationDirectory_ = std::filesystem::path(home) / ".local/share/VoxelGame/animations";
    else animationDirectory_ = std::filesystem::current_path() / "animations";
    animations_.reload(animationDirectory_);
    renderer_->setAnimationLibrary(&animations_);
    assetCatalogPath_=animationDirectory_.parent_path()/"assets.catalog";
    static_cast<void>(assetCatalog_.load(assetCatalogPath_));
    renderer_->setAssetCatalog(&assetCatalog_);
    renderer_->updateImportedAssets(assetCatalog_);
    skinPath_=animationDirectory_.parent_path()/"player.skin";
    static_cast<void>(playerSkin_.load(skinPath_));
    renderer_->updatePlayerSkin(playerSkin_);
    {
        TerrainConfig initialDraft = config_.world.terrain;
        initialDraft.seed = config_.world.seed;
        initialDraft.minChunkY = config_.world.minChunkY;
        initialDraft.maxChunkY = config_.world.maxChunkY;
        worldGenUi_.setDraft(initialDraft);
    }

    playerEntity_ = registry_.create();
    auto& controller = registry_.emplace<PlayerController>(playerEntity_);
    registry_.emplace<Transform>(playerEntity_, controller.body.eyePosition(), -90.0f, -15.0f);
    registry_.emplace<Camera>(playerEntity_);

    if (config_.smokeTest) {
        // Bypass Main Menu & Loading Screen in headless GPU smoke test.
        beginWorldSession(GameMode::Overworld, false);
    } else {
        // Main Menu renders without a background 3D world; world streams when Play/Prefab is chosen.
        screen_ = AppScreen::MainMenu;
        mainMenuUi_.setOpen(true);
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
    const ToolType activeTool = world_->isHeightmapMode() ? toolForHotbarSlot(ctrl.hotbarIndex) : ToolType::None;
    tree.hp -= toolTreeDamage(activeTool);
    tree.shakeTimer = 0.22f;
    breakCooldown_ = (activeTool == ToolType::Axe) ? 0.22f : 0.30f;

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
    const BlockId oldBlock = world_->getBlock(targetedHit_->x, targetedHit_->y, targetedHit_->z);
    if (world_->setBlock(targetedHit_->x, targetedHit_->y, targetedHit_->z, BlockId::Air)) {
        const ResourceId dropRes = blockToResource(oldBlock);
        if (dropRes != ResourceId::None) {
            materials_.add(dropRes, 1);
        }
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

    // Draw Colony territory circle & subtle tint directly on map pixels (zoom-aware)
    if (colony_.initialized() && activeLayer_.type == WorldLayerType::Overworld) {
        const ColonyTerritory& terr = colony_.territory();
        const i32 step = std::max(mapBlocksPerPixel_, 1);
        const i32 half = kMapResolution / 2;
        const f32 borderWidth = static_cast<f32>(step) * 1.45f;

        for (i32 py = 0; py < kMapResolution; ++py) {
            const f32 wz = static_cast<f32>(cz - (py - half) * step);
            for (i32 px = 0; px < kMapResolution; ++px) {
                const f32 wx = static_cast<f32>(cx + (px - half) * step);
                const f32 dx = wx - terr.centerXZ.x;
                const f32 dz = wz - terr.centerXZ.y;
                const f32 dist = std::hypot(dx, dz);
                if (dist > terr.radius + borderWidth * 0.5f) {
                    continue;
                }
                const std::size_t outIdx =
                    (static_cast<std::size_t>(px) +
                     static_cast<std::size_t>(py) * static_cast<std::size_t>(kMapResolution)) * 4U;
                const bool onBorder = std::abs(dist - terr.radius) <= borderWidth;
                if (onBorder) {
                    mapPixels_[outIdx + 0U] = 92;
                    mapPixels_[outIdx + 1U] = 236;
                    mapPixels_[outIdx + 2U] = 198;
                    mapPixels_[outIdx + 3U] = 255;
                } else {
                    mapPixels_[outIdx + 0U] = static_cast<u8>(std::min(255, static_cast<i32>(mapPixels_[outIdx + 0U]) * 82 / 100 + 18));
                    mapPixels_[outIdx + 1U] = static_cast<u8>(std::min(255, static_cast<i32>(mapPixels_[outIdx + 1U]) * 82 / 100 + 46));
                    mapPixels_[outIdx + 2U] = static_cast<u8>(std::min(255, static_cast<i32>(mapPixels_[outIdx + 2U]) * 82 / 100 + 38));
                }
            }
        }

        auto drawMarker = [&](f32 wx, f32 wz, i32 halfSz, u8 r, u8 g, u8 b) {
            const i32 mpx = half + static_cast<i32>(std::lround((wx - static_cast<f32>(cx)) / static_cast<f32>(step)));
            const i32 mpy = half - static_cast<i32>(std::lround((wz - static_cast<f32>(cz)) / static_cast<f32>(step)));
            for (i32 dy = -halfSz - 1; dy <= halfSz + 1; ++dy) {
                for (i32 dx = -halfSz - 1; dx <= halfSz + 1; ++dx) {
                    const i32 px = mpx + dx;
                    const i32 py = mpy + dy;
                    if (px < 0 || px >= kMapResolution || py < 0 || py >= kMapResolution) {
                        continue;
                    }
                    const bool isBorder = (std::abs(dx) > halfSz || std::abs(dy) > halfSz);
                    const std::size_t idx =
                        (static_cast<std::size_t>(px) +
                         static_cast<std::size_t>(py) * static_cast<std::size_t>(kMapResolution)) * 4U;
                    if (isBorder) {
                        mapPixels_[idx + 0U] = 16;
                        mapPixels_[idx + 1U] = 18;
                        mapPixels_[idx + 2U] = 22;
                        mapPixels_[idx + 3U] = 255;
                    } else {
                        mapPixels_[idx + 0U] = r;
                        mapPixels_[idx + 1U] = g;
                        mapPixels_[idx + 2U] = b;
                        mapPixels_[idx + 3U] = 255;
                    }
                }
            }
        };

        // Village Stockpile hub marker (warm gold square)
        if (const StorageCrate* stock = colony_.findCrate(colony_.stockpileCrateId())) {
            drawMarker(stock->worldPos.x, stock->worldPos.z, 1, 245, 206, 98);
        }

        // NPC markers colored by role (use live MobBody pos when loaded, else lastSafePos)
        std::unordered_map<u32, glm::vec3> liveNpcPositions;
        const auto colonistView = registry_.view<const ColonistTag, const MobBody>();
        for (const auto [e, tag, mob] : colonistView.each()) {
            (void)e;
            liveNpcPositions[tag.npcId] = mob.body.position;
        }
        for (const NpcRecord& npc : colony_.npcs()) {
            const auto liveIt = liveNpcPositions.find(npc.npcId);
            const glm::vec3 np = (liveIt != liveNpcPositions.end()) ? liveIt->second : npc.lastSafePos;
            const glm::vec3 col = npcRoleColor(npc.role);
            drawMarker(
                np.x,
                np.z,
                2,
                static_cast<u8>(std::clamp(col.r * 255.0f, 0.0f, 255.0f)),
                static_cast<u8>(std::clamp(col.g * 255.0f, 0.0f, 255.0f)),
                static_cast<u8>(std::clamp(col.b * 255.0f, 0.0f, 255.0f)));
        }
    }

    renderer_->updateMapTexture(kMapResolution, kMapResolution, mapPixels_.data());
    mapDirty_ = false;
    mapRefreshTimer_ = 0.15f;
}

void App::openChat(std::string_view initialText) {
    const bool fromWheel = buildWheelUi_.isOpen();
    restoreMouseAfterChat_ = fromWheel ? restoreMouseAfterBuildWheel_ : mouseCaptured_;
    closeBuildWheel(false);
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

void App::closeBuildWheel(bool restoreMouse) noexcept {
    bKeyHeld_ = false;
    bKeyHoldSec_ = 0.0f;
    if (buildWheelUi_.isOpen()) {
        buildWheelUi_.close();
        if (restoreMouse && restoreMouseAfterBuildWheel_) {
            setMouseCaptured(true);
        }
    }
    restoreMouseAfterBuildWheel_ = false;
}

void App::resetModalUiStates() {
    mapOpen_ = false;
    worldGenUi_.setOpen(false);
    craftUi_.setOpen(false);
    colonyUi_.setOpen(false);
    storageUi_.close();
    buildWheelUi_.close();
    if (chat_.isOpen()) {
        closeChat();
    }
    buildMode_ = false;
    bKeyHeld_ = false;
    bKeyHoldSec_ = 0.0f;
    restoreMouseAfterChat_ = false;
    restoreMouseAfterGenUi_ = false;
    restoreMouseAfterCraft_ = false;
    restoreMouseAfterColonyUi_ = false;
    restoreMouseAfterStorageUi_ = false;
    restoreMouseAfterBuildWheel_ = false;
}

void App::toggleWorldGenUi() {
    if (screen_ != AppScreen::Playing || prefabEditorMode_) {
        return;
    }
    if (worldGenUi_.isOpen()) {
        worldGenUi_.setOpen(false);
        if (restoreMouseAfterGenUi_) {
            setMouseCaptured(true);
        }
    } else {
        const bool fromCraft = craftUi_.isOpen();
        const bool fromColony = colonyUi_.isOpen();
        const bool fromStore = storageUi_.isOpen();
        const bool fromWheel = buildWheelUi_.isOpen();
        const bool shouldRestore = fromCraft ? restoreMouseAfterCraft_
            : (fromColony ? restoreMouseAfterColonyUi_
                          : (fromStore ? restoreMouseAfterStorageUi_
                                       : (fromWheel ? restoreMouseAfterBuildWheel_ : mouseCaptured_)));
        mapOpen_ = false;
        craftUi_.setOpen(false);
        colonyUi_.setOpen(false);
        storageUi_.close();
        closeBuildWheel(false);
        restoreMouseAfterGenUi_ = shouldRestore;
        if (mouseCaptured_) {
            setMouseCaptured(false);
        }
        worldGenUi_.setOpen(true);
    }
}

void App::toggleCraftUi() {
    if (screen_ != AppScreen::Playing) {
        return;
    }
    if (craftUi_.isOpen()) {
        craftUi_.setOpen(false);
        if (restoreMouseAfterCraft_) {
            setMouseCaptured(true);
        }
    } else {
        const bool fromGen = worldGenUi_.isOpen();
        const bool fromColony = colonyUi_.isOpen();
        const bool fromStore = storageUi_.isOpen();
        const bool fromWheel = buildWheelUi_.isOpen();
        const bool shouldRestore = fromGen ? restoreMouseAfterGenUi_
            : (fromColony ? restoreMouseAfterColonyUi_
                          : (fromStore ? restoreMouseAfterStorageUi_
                                       : (fromWheel ? restoreMouseAfterBuildWheel_ : mouseCaptured_)));
        mapOpen_ = false;
        worldGenUi_.setOpen(false);
        colonyUi_.setOpen(false);
        storageUi_.close();
        closeBuildWheel(false);
        restoreMouseAfterCraft_ = shouldRestore;
        if (mouseCaptured_) {
            setMouseCaptured(false);
        }
        craftUi_.setOpen(true);
    }
}

void App::toggleColonyUi() {
    if (screen_ != AppScreen::Playing || !colony_.initialized()) {
        return;
    }
    if (colonyUi_.isOpen()) {
        colonyUi_.setOpen(false);
        if (restoreMouseAfterColonyUi_) {
            setMouseCaptured(true);
        }
    } else {
        const bool fromGen = worldGenUi_.isOpen();
        const bool fromCraft = craftUi_.isOpen();
        const bool fromStore = storageUi_.isOpen();
        const bool fromWheel = buildWheelUi_.isOpen();
        const bool shouldRestore = fromGen ? restoreMouseAfterGenUi_
            : (fromCraft ? restoreMouseAfterCraft_
                         : (fromStore ? restoreMouseAfterStorageUi_
                                      : (fromWheel ? restoreMouseAfterBuildWheel_ : mouseCaptured_)));
        mapOpen_ = false;
        worldGenUi_.setOpen(false);
        craftUi_.setOpen(false);
        storageUi_.close();
        closeBuildWheel(false);
        restoreMouseAfterColonyUi_ = shouldRestore;
        if (mouseCaptured_) {
            setMouseCaptured(false);
        }
        colonyUi_.setOpen(true);
    }
}

void App::openStorageUi(u32 crateId) {
    if (screen_ != AppScreen::Playing || !colony_.findCrate(crateId)) {
        return;
    }
    const bool fromGen = worldGenUi_.isOpen();
    const bool fromCraft = craftUi_.isOpen();
    const bool fromColony = colonyUi_.isOpen();
    const bool fromWheel = buildWheelUi_.isOpen();
    const bool shouldRestore = fromGen ? restoreMouseAfterGenUi_
        : (fromCraft ? restoreMouseAfterCraft_
                     : (fromColony ? restoreMouseAfterColonyUi_
                                   : (fromWheel ? restoreMouseAfterBuildWheel_ : mouseCaptured_)));
    mapOpen_ = false;
    worldGenUi_.setOpen(false);
    craftUi_.setOpen(false);
    colonyUi_.setOpen(false);
    closeBuildWheel(false);
    restoreMouseAfterStorageUi_ = shouldRestore;
    if (mouseCaptured_) {
        setMouseCaptured(false);
    }
    storageUi_.open(crateId);
}

void App::closeStorageUi() {
    if (!storageUi_.isOpen()) {
        return;
    }
    storageUi_.close();
    if (restoreMouseAfterStorageUi_) {
        setMouseCaptured(true);
    }
}

void App::placeMockHouse(const glm::vec3& groundPos) {
    auto addPiece = [&](const glm::vec3& centerOffset, BuildPieceType type, u8 rotSteps) {
        const glm::vec3 wc = groundPos + centerOffset;
        const BuildCellKey key{
            static_cast<i32>(std::lround(wc.x / kBuildGridSize)),
            static_cast<i32>(std::lround(wc.y / kBuildWallHeight)),
            static_cast<i32>(std::lround(wc.z / kBuildGridSize)),
            type,
            static_cast<u8>(rotSteps & 3U),
        };
        if (buildPieces_.contains(key)) {
            return;
        }
        BuildPieceData data{};
        data.key = key;
        data.worldCenter = wc;
        data.yawRad = buildPieceYawRad(key);
        data.woodCost = buildPieceWoodCost(type);
        data.volume = makeBuildPieceVolume(type);
        const entt::entity e = registry_.create();
        BuildPieceEntity ent{};
        ent.data = data;
        ent.mesh = renderer_->uploadBuildPieceMesh(buildPieceVolumeMesh(data.volume));
        registry_.emplace<BuildPieceEntity>(e, std::move(ent));
        buildPieces_.emplace(key, std::move(data));
        buildPieceEntities_.emplace(key, e);
    };

    const f32 half = kBuildGridSize * 0.5f;
    // Simple 1-cell wooden hut mock: floor + 3 walls (open front) + roof cap
    addPiece(glm::vec3{0.0f, 0.0f, 0.0f}, BuildPieceType::Floor, 0);
    addPiece(glm::vec3{0.0f, 0.0f, half}, BuildPieceType::Wall, 0);
    addPiece(glm::vec3{-half, 0.0f, 0.0f}, BuildPieceType::Wall, 1);
    addPiece(glm::vec3{half, 0.0f, 0.0f}, BuildPieceType::Wall, 1);
    addPiece(glm::vec3{0.0f, kBuildWallHeight, 0.0f}, BuildPieceType::Floor, 0);
}

void App::spawnColonistEntities() {
    suspendColonistEntities();
    for (NpcRecord& npc : colony_.npcs()) {
        glm::vec3 pos = npc.lastSafePos;
        if (world_ && world_->isHeightmapMode()) {
            if (const auto h = world_->sampleHeightmapY(pos.x, pos.z); h.has_value()) {
                pos.y = *h + 0.08f;
            }
        }
        npc.lastSafePos = pos;

        const entt::entity e = registry_.create();
        MobBody mob = makeCubeMobBody(pos);
        mob.body.halfWidth = 0.36f;
        mob.body.height = 1.65f;
        mob.body.eyeHeight = 1.45f;
        mob.physics.walkSpeed = npc.stats.moveSpeed;
        registry_.emplace<MobBody>(e, mob);
        registry_.emplace<ColonistTag>(e, ColonistTag{npc.npcId});
    }
}

void App::suspendColonistEntities() {
    const auto view = registry_.view<const ColonistTag, const MobBody>();
    for (const auto [e, tag, mob] : view.each()) {
        if (NpcRecord* npc = colony_.findNpc(tag.npcId)) {
            npc->lastSafePos = mob.body.position;
            npc->plannedPath.clear();
        }
        registry_.destroy(e);
    }
}

void App::initializeStarterVillage(i32 spawnX, i32 spawnZ) {
    if (!world_ || !world_->isHeightmapMode()) {
        return;
    }

    const f32 vx = static_cast<f32>(spawnX) + 12.5f;
    const f32 vz = static_cast<f32>(spawnZ) - 16.5f;
    const f32 groundY = world_->sampleHeightmapY(vx, vz)
        .value_or(static_cast<f32>(world_->surfaceHeightAt(spawnX + 12, spawnZ - 16)) + 1.0f);
    const f32 targetY = std::max(groundY, world_->waterLevelY() + 1.5f);

    // Flatten a comfortable meadow plaza for the starter bot village
    world_->applyTerraformBrush(vx, vz, 16.0f, TerraformMode::Flatten, 0.95f, targetY, registry_, *renderer_);

    const glm::vec3 villageCenter{vx, world_->sampleHeightmapY(vx, vz).value_or(targetY), vz};
    colony_.initializeVillage(villageCenter, 28.0f, config_.world.seed);
    playerInColonyTerritory_ = colony_.territory().contains(
        registry_.get<PlayerController>(playerEntity_).body.position);

    // Seat all crates & mock houses cleanly on the flattened heightmap
    for (StorageCrate& crate : colony_.crates()) {
        crate.worldPos.y = world_->sampleHeightmapY(crate.worldPos.x, crate.worldPos.z).value_or(targetY);
    }
    for (NpcRecord& npc : colony_.npcs()) {
        npc.homePos.y = world_->sampleHeightmapY(npc.homePos.x, npc.homePos.z).value_or(targetY);
        npc.lastSafePos.y = world_->sampleHeightmapY(npc.lastSafePos.x, npc.lastSafePos.z).value_or(targetY) + 0.1f;
        placeMockHouse(npc.homePos);
    }

    spawnColonistEntities();
    chat_.addMessage(
        "Colony founded: Oakridge Village! [V]: Colony | [M]: Map | [5]: Crate | [B]: Build",
        glm::vec3{0.58f, 0.96f, 0.80f},
        elapsedSec_);
}

void App::tryPlaceStorageCrate() {
    if (!world_ || !world_->isHeightmapMode() || !terrainHit_.has_value()) {
        return;
    }
    if (!colony_.initialized()) {
        colony_.initializeVillage(terrainHit_->point, 28.0f, config_.world.seed);
    }
    const glm::vec3 pos = terrainHit_->point;
    const u32 id = colony_.addPlayerCrate(pos, "Storage Crate");
    placeCooldown_ = 0.25f;
    char buf[96]{};
    std::snprintf(buf, sizeof(buf), "Placed Storage Crate #%u (9 slots). Aim + [E] to open.", id);
    chat_.addMessage(buf, glm::vec3{0.82f, 0.92f, 0.62f}, elapsedSec_);
}

bool App::tryOpenWaterSpringSettings() {
    if (!world_ || !world_->isHeightmapMode()) return false;
    const auto& transform = registry_.get<Transform>(playerEntity_);
    const auto& ctrl = registry_.get<PlayerController>(playerEntity_);
    std::optional<glm::vec2> target;
    if (const auto buildHit = raycastBuildPiecesHit(
            transform.position, transform.forward(), std::max(ctrl.reachDistance, 14.0f), buildPieces_);
        buildHit.has_value()) {
        target = glm::vec2{buildHit->hitPos.x, buildHit->hitPos.z};
    } else if (const auto terrainHit = raycastHeightmap(
                   transform.position,
                   transform.forward(),
                   std::max(ctrl.reachDistance, 14.0f),
                   [this](f32 wx, f32 wz) noexcept { return world_->sampleHeightmapY(wx, wz); });
               terrainHit.has_value()) {
        target = glm::vec2{terrainHit->point.x, terrainHit->point.z};
    }
    if (!target.has_value()) return false;
    const auto spring = world_->findWaterSpringNear(target->x, target->y, 1.5f);
    if (!spring.has_value()) return false;
    const auto settings = world_->waterSpringSettings(spring->x, spring->y);
    if (!settings.has_value()) return false;
    springSettingsUi_.open(spring->x, spring->y, *settings);
    setMouseCaptured(false);
    return true;
}

void App::updateColony(f32 dt) {
    if (!colony_.initialized() || !world_) {
        return;
    }

    const auto& playerCtrl = registry_.get<PlayerController>(playerEntity_);
    const bool inNow = (activeLayer_.type == WorldLayerType::Overworld) &&
                       colony_.territory().contains(playerCtrl.body.position);
    if (inNow != playerInColonyTerritory_) {
        playerInColonyTerritory_ = inNow;
        chat_.addMessage(
            inNow ? ("Entered " + colony_.villageName() + " territory")
                  : ("Left " + colony_.villageName() + " territory"),
            glm::vec3{0.55f, 0.96f, 0.84f},
            elapsedSec_);
    }

    const bool villageLoaded =
        (activeLayer_.type == WorldLayerType::Overworld) &&
        world_->isHeightmapLoaded(colony_.villageCenter().x, colony_.villageCenter().z);

    if (!villageLoaded) {
        // Tier 2: Abstract background simulation when away or inside Mine
        suspendColonistEntities();
        colony_.stepAbstractBackground(dt, dayNight_.isNight());
        return;
    }

    // Tier 1: Ensure physical capsule entities exist (rehydrate when returning)
    if (registry_.view<const ColonistTag>().empty()) {
        spawnColonistEntities();
    }

    // Gather live tree candidates near the village for Lumberjacks
    std::vector<TreeCandidate> treeCandidates;
    const auto treeView = registry_.view<TreeEntity>();
    for (const auto [te, tree] : treeView.each()) {
        (void)te;
        if (tree.falling) {
            continue;
        }
        const f32 dx = tree.basePos.x - colony_.villageCenter().x;
        const f32 dz = tree.basePos.z - colony_.villageCenter().z;
        if (dx * dx + dz * dz <= 58.0f * 58.0f) {
            treeCandidates.push_back(TreeCandidate{tree.key, tree.basePos});
        }
    }

    auto findTreeByKey = [&](u64 key) -> TreeEntity* {
        for (const auto [te, tree] : treeView.each()) {
            (void)te;
            if (tree.key == key && !tree.falling) {
                return &tree;
            }
        }
        return nullptr;
    };

    const bool isNight = dayNight_.isNight();
    auto steerToward = [&](NpcRecord& npc, MobBody& mob, const glm::vec3& target, f32 stopDist) -> bool {
        const f32 dx = target.x - mob.body.position.x;
        const f32 dz = target.z - mob.body.position.z;
        const f32 dist = std::hypot(dx, dz);
        npc.plannedPath.clear();
        if (dist <= stopDist) {
            mob.body.velocity.x = 0.0f;
            mob.body.velocity.z = 0.0f;
            npc.stuckTimerSec = 0.0f;
            return true;
        }

        const f32 dirX = dx / std::max(dist, 1e-4f);
        const f32 dirZ = dz / std::max(dist, 1e-4f);
        MoveInput input{};
        input.wishHorizontal = glm::vec3{dirX, 0.0f, dirZ};
        if (mob.body.inWater) {
            input.jumpPressed = true;
        }

        // Gentle sidestep if stuck against slope or wall
        if (npc.stuckTimerSec > 1.1f) {
            input.wishHorizontal = glm::vec3{-dirZ, 0.0f, dirX};
        }

        mob.physics.walkSpeed = npc.stats.moveSpeed;
        const glm::vec3 prevPos = mob.body.position;
        stepPlayerPhysicsHeightmap(
            mob.body,
            input,
            dt,
            [this](f32 wx, f32 wz) noexcept { return world_->sampleHeightmapY(wx, wz); },
            world_->waterLevelY(),
            mob.physics);

        const f32 moved = std::hypot(mob.body.position.x - prevPos.x, mob.body.position.z - prevPos.z);
        if (moved < 0.08f * dt) {
            npc.stuckTimerSec += dt;
        } else {
            npc.stuckTimerSec = std::max(0.0f, npc.stuckTimerSec - dt * 0.5f);
        }

        npc.plannedPath.push_back(mob.body.position + glm::vec3{0.0f, 0.08f, 0.0f});
        const f32 targetY = world_->sampleHeightmapY(target.x, target.z).value_or(mob.body.position.y);
        npc.plannedPath.push_back(glm::vec3{target.x, targetY + 0.08f, target.z});
        return false;
    };

    const auto colonistView = registry_.view<const ColonistTag, MobBody>();
    for (const auto [entity, tag, mob] : colonistView.each()) {
        (void)entity;
        NpcRecord* npc = colony_.findNpc(tag.npcId);
        if (!npc) {
            continue;
        }
        npc->lastSafePos = mob.body.position;
        npc->workCooldownSec = std::max(0.0f, npc->workCooldownSec - dt);

        // Night schedule: deposit carried wood & sleep at personal mock house
        if (isNight) {
            if (!npc->inventory.isEmpty() && !npc->storageFull) {
                colony_.releaseTreeReservation(npc->npcId);
                npc->state = NpcAiState::ReturningStorage;
            } else {
                colony_.releaseTreeReservation(npc->npcId);
                npc->state = NpcAiState::Resting;
            }
        }

        if (npc->state == NpcAiState::Resting) {
            npc->statusText = isNight ? "Sleeping (Home)" : "Resting (Home)";
            if (steerToward(*npc, mob, npc->homePos, 2.2f)) {
                npc->stats.stamina = std::min(npc->stats.maxStamina, npc->stats.stamina + 11.0f * dt);
                if (!isNight && npc->stats.stamina >= npc->stats.maxStamina * 0.85f) {
                    npc->state = NpcAiState::Idle;
                    npc->statusText = "Ready";
                }
            }
            continue;
        }

        if (npc->state == NpcAiState::ReturningStorage) {
            const u32 destId = colony_.chooseDepositCrateId(*npc, ResourceId::Wood);
            const StorageCrate* dest = colony_.findCrate(destId != 0U ? destId : colony_.stockpileCrateId());
            if (!dest) {
                npc->state = NpcAiState::Idle;
                npc->statusText = "Storage Full";
                continue;
            }
            npc->statusText = (dest->kind == StorageCrateKind::NpcHomeCrate)
                ? "Depositing (Home)"
                : "Depositing (Stockpile)";
            if (steerToward(*npc, mob, dest->worldPos, 2.2f)) {
                static_cast<void>(colony_.depositNpcInventory(*npc));
                npc->state = isNight ? NpcAiState::Resting : NpcAiState::Idle;
            }
            continue;
        }

        if (npc->role == NpcRole::Lumberjack) {
            if (npc->stats.stamina < npc->stats.maxStamina * 0.16f) {
                colony_.releaseTreeReservation(npc->npcId);
                npc->state = npc->inventory.isEmpty() ? NpcAiState::Resting : NpcAiState::ReturningStorage;
                continue;
            }
            if (npc->inventory.isFull(npc->stats.carryCapacity)) {
                colony_.releaseTreeReservation(npc->npcId);
                npc->state = NpcAiState::ReturningStorage;
                continue;
            }

            if (npc->state == NpcAiState::Idle) {
                ColonyTask task{};
                if (colony_.tryReserveTree(npc->npcId, mob.body.position, treeCandidates, task)) {
                    npc->currentTask = task;
                    npc->state = NpcAiState::MovingToTask;
                    npc->statusText = "To Tree";
                } else {
                    npc->statusText = "No Trees Nearby";
                    steerToward(*npc, mob, colony_.villageCenter(), 4.5f);
                }
                continue;
            }

            TreeEntity* targetTree = findTreeByKey(npc->currentTask.targetEntityKey);
            if (!targetTree || npc->stuckTimerSec > 3.5f) {
                colony_.releaseTreeReservation(npc->npcId);
                npc->currentTask = {};
                npc->stuckTimerSec = 0.0f;
                npc->state = NpcAiState::Idle;
                continue;
            }

            if (npc->state == NpcAiState::MovingToTask) {
                npc->statusText = "Moving to Tree";
                if (steerToward(*npc, mob, targetTree->basePos, 2.1f)) {
                    npc->state = NpcAiState::Working;
                }
                continue;
            }

            if (npc->state == NpcAiState::Working) {
                npc->statusText = "Chopping Tree";
                if (npc->workCooldownSec <= 0.0f) {
                    --targetTree->hp;
                    targetTree->shakeTimer = 0.22f;
                    npc->stats.stamina = std::max(0.0f, npc->stats.stamina - 4.0f);
                    npc->workCooldownSec = 1.05f / std::max(npc->stats.workSpeed, 0.5f);

                    if (targetTree->hp <= 0) {
                        targetTree->falling = true;
                        targetTree->fallProgress = 0.0f;
                        choppedTreeKeys_.insert(targetTree->key);
                        pendingTreeRegrowth_.push_back(
                            PendingTreeRegrowth{targetTree->key, targetTree->column, placementFromTree(*targetTree), 14.0f});

                        const i32 bonus = static_cast<i32>(npc->stats.woodcuttingSkill / 2U);
                        const i32 yield = std::max(1, targetTree->woodYield + bonus);
                        static_cast<void>(npc->inventory.addItem(
                            ResourceId::Wood, yield, npc->stats.carryCapacity));
                        ++npc->stats.woodcuttingXp;
                        if (npc->stats.woodcuttingXp >= 8U && npc->stats.woodcuttingSkill < 10U) {
                            npc->stats.woodcuttingXp = 0U;
                            ++npc->stats.woodcuttingSkill;
                        }
                        colony_.releaseTreeReservation(npc->npcId);
                        npc->currentTask = {};
                        npc->state = npc->inventory.isFull(npc->stats.carryCapacity)
                            ? NpcAiState::ReturningStorage
                            : NpcAiState::Idle;
                    }
                }
                continue;
            }
        } else if (npc->role == NpcRole::Miner) {
            npc->statusText = "Patrolling (Mine Hook)";
            static_cast<void>(steerToward(*npc, mob, colony_.mineMarkerPos(), 2.8f));
        } else if (npc->role == NpcRole::Farmer) {
            npc->statusText = "Tending Plot (Farm Hook)";
            static_cast<void>(steerToward(*npc, mob, colony_.farmMarkerPos(), 2.8f));
        } else if (npc->role == NpcRole::Builder) {
            npc->statusText = "Waiting (Phase 2)";
            static_cast<void>(steerToward(*npc, mob, colony_.buildMarkerPos(), 2.8f));
        } else {
            npc->statusText = "Idle";
            static_cast<void>(steerToward(*npc, mob, npc->homePos, 3.0f));
        }
    }
}

void App::clearWorldEntities(bool destroyMobs) {
    // Stop & join worker threads before destroying any GPU/ECS handles.
    world_.reset();

    for (const entt::entity e : registry_.view<ChunkTag>()) {
        registry_.destroy(e);
    }
    for (const entt::entity e : registry_.view<TerrainChunkTag>()) {
        registry_.destroy(e);
    }
    for (const entt::entity e : registry_.view<RiverRegionTag>()) {
        registry_.destroy(e);
    }
    if (destroyMobs) {
        for (const entt::entity e : registry_.view<MobBody>()) {
            registry_.destroy(e);
        }
        colony_.clear();
        savedOverworldBuilds_.clear();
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
    targetedHit_.reset();
    terrainHit_.reset();
    targetedCrate_.reset();
}

void App::restoreOverworldBuildEntities() {
    clearBuildPieces();
    for (auto& [key, piece] : savedOverworldBuilds_) {
        if (piece.volume.voxels.empty()) {
            piece.volume = makeBuildPieceVolume(piece.key.type);
        }
        const BuildPieceMeshData cpuMesh = buildPieceVolumeMesh(piece.volume);
        BuildPieceGpuMesh gpuMesh = renderer_->uploadBuildPieceMesh(cpuMesh);
        const entt::entity e = registry_.create();
        registry_.emplace<BuildPieceEntity>(e, BuildPieceEntity{piece, std::move(gpuMesh)});
        buildPieces_.emplace(key, piece);
        buildPieceEntities_.emplace(key, e);
    }
    savedOverworldBuilds_.clear();
}

void App::resetPlayerToOverworldSpawn(bool flyMode) {
    i32 spawnX = 8;
    i32 spawnZ = 8;
    i32 spawnSurfaceY = world_->surfaceHeightAt(spawnX, spawnZ);
    const i32 waterLvl = world_->waterLevel();
    if (world_->config().terrain.preset != TerrainPreset::Superflat && spawnSurfaceY <= waterLvl + 1) {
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
    auto& ctrl = registry_.get<PlayerController>(playerEntity_);
    auto& transform = registry_.get<Transform>(playerEntity_);
    ctrl.flyMode = flyMode;
    ctrl.hotbarIndex = 0U;
    ctrl.body.position = glm::vec3{
        static_cast<f32>(spawnX) + 0.5f,
        spawnY,
        static_cast<f32>(spawnZ) + 0.5f,
    };
    ctrl.body.velocity = glm::vec3{0.0f};
    ctrl.body.onGround = false;
    transform.position = ctrl.body.eyePosition();
    transform.yawDeg = -90.0f;
    transform.pitchDeg = -15.0f;

    loadAnchorPos_ = ctrl.body.position;
}

void App::spawnInitialOverworldContent(i32 spawnX, i32 spawnZ) {
    chat_.addMessage(
        "1-5: Tools (Axe/Pickaxe/Shovel/Chisel/Crate) | [B]: Build (Hold: Wheel) | [C]: Bag | [G]: World Gen",
        glm::vec3{0.55f, 0.88f, 1.0f},
        elapsedSec_);

    constexpr std::array<std::pair<i32, i32>, 8> kInitialMobOffsets = {{
        { 4, -5}, {-5, -6}, { 7,  3}, {-6,  4},
        { 2, -10}, {-9, -2}, {10, -4}, {-3,  8},
    }};
    const i32 waterLvl = world_->waterLevel();
    for (const auto& [ox, oz] : kInitialMobOffsets) {
        const i32 mx = spawnX + ox;
        const i32 mz = spawnZ + oz;
        const i32 fallbackY = std::max(world_->surfaceHeightAt(mx, mz), waterLvl) + 4;
        const auto hmY = world_->sampleHeightmapY(
            static_cast<f32>(mx) + 0.5f,
            static_cast<f32>(mz) + 0.5f);
        const f32 my = hmY.has_value() ? (*hmY + 1.5f) : static_cast<f32>(fallbackY);
        spawnCubeMob(glm::vec3{static_cast<f32>(mx) + 0.5f, my, static_cast<f32>(mz) + 0.5f});
    }
}

void App::beginWorldSession(GameMode mode, bool showLoadingScreen) {
    clearWorldEntities(true);
    calculatedPrefab_.reset();
    resetModalUiStates();
    mapDirty_ = true;
    wireframe_ = false;

    activeGameMode_ = mode;
    prefabEditorMode_ = (mode == GameMode::PrefabSuperflat);

    WorldConfig worldCfg = config_.world;
    worldCfg.layer = WorldLayerId{WorldLayerType::Overworld, 0, 0};
    activeLayer_ = worldCfg.layer;

    if (mode == GameMode::PrefabSuperflat) {
        worldCfg.terrain.preset = TerrainPreset::Superflat;
        worldCfg.terrain.flatHeight = 15.0f;
        worldCfg.terrain.waterLevel = 4;
        worldCfg.terrain.snowLevel = 140;
        worldCfg.terrain.riverCount = 0;
        worldCfg.terrain.overhangScale = 0.0f;
        materials_.setInfiniteForPrefab();
    } else {
        worldCfg.terrain = config_.world.terrain;
        worldCfg.terrain.preset = TerrainPreset::Realistic;
        worldCfg.terrain.seed = config_.world.seed;
        worldCfg.terrain.minChunkY = config_.world.minChunkY;
        worldCfg.terrain.maxChunkY = config_.world.maxChunkY;
        materials_.clear();
    }
    buildMode_ = false;
    buildWheelUi_.close();
    bKeyHeld_ = false;
    bKeyHoldSec_ = 0.0f;

    worldGenUi_.setDraft(worldCfg.terrain);
    world_ = std::make_unique<World>(worldCfg);

    resetPlayerToOverworldSpawn(mode == GameMode::PrefabSuperflat);
    const auto& ctrl = registry_.get<PlayerController>(playerEntity_);

    if (mode == GameMode::PrefabSuperflat) {
        prefabAnchorWorld_ = glm::vec3{
            std::floor(ctrl.body.position.x / kBuildGridSize) * kBuildGridSize,
            worldCfg.terrain.flatHeight + 1.0f,
            std::floor(ctrl.body.position.z / kBuildGridSize) * kBuildGridSize,
        };
    }

    std::printf(
        "World streaming %s (%s): seed=%d, radius=(%dH, %dV), workers=%u, spawn=(%.1f, %.1f, %.1f)\n",
        showLoadingScreen ? "started" : "ready",
        (mode == GameMode::PrefabSuperflat) ? "Superflat Prefab" : "Overworld",
        worldCfg.seed,
        worldCfg.horizontalRadius,
        worldCfg.verticalRadius,
        world_->workerCount(),
        static_cast<f64>(ctrl.body.position.x),
        static_cast<f64>(ctrl.body.position.y),
        static_cast<f64>(ctrl.body.position.z));

    mainMenuUi_.setOpen(false);
    if (showLoadingScreen) {
        loadingProgress_ = 0.0f;
        loadingStatus_ = world_->loadProgress(loadAnchorPos_);
        screen_ = AppScreen::Loading;
        setMouseCaptured(false);
    } else {
        screen_ = AppScreen::Playing;
        if (mode == GameMode::Overworld) {
            const i32 sx = static_cast<i32>(std::floor(ctrl.body.position.x));
            const i32 sz = static_cast<i32>(std::floor(ctrl.body.position.z));
            spawnInitialOverworldContent(sx, sz);
        }
    }
}

void App::finishWorldLoading() {
    if (!world_) {
        exitToMainMenu();
        return;
    }

    auto& ctrl = registry_.get<PlayerController>(playerEntity_);
    auto& transform = registry_.get<Transform>(playerEntity_);
    const f32 px = ctrl.body.position.x;
    const f32 pz = ctrl.body.position.z;

    if (activeGameMode_ == GameMode::PrefabSuperflat) {
        const f32 groundY = world_->sampleHeightmapY(px, pz)
            .value_or(world_->config().terrain.flatHeight + 1.0f);
        prefabAnchorWorld_ = glm::vec3{
            std::floor(px / kBuildGridSize) * kBuildGridSize,
            groundY,
            std::floor(pz / kBuildGridSize) * kBuildGridSize,
        };
        ctrl.body.position.y = groundY + 2.5f;
        ctrl.body.velocity = glm::vec3{0.0f};
        transform.position = ctrl.body.eyePosition();
        chat_.addMessage(
            "Prefab Editor (Superflat): [B] Build (Hold: Wheel) | [4] Chisel | R Rot | F6: CAL | F7: SAVE | F8: Menu",
            glm::vec3{0.48f, 0.96f, 0.78f},
            elapsedSec_);
    } else {
        const i32 ix = static_cast<i32>(std::floor(px));
        const i32 iz = static_cast<i32>(std::floor(pz));
        const f32 groundY = world_->sampleHeightmapY(px, pz)
            .value_or(static_cast<f32>(world_->surfaceHeightAt(ix, iz)) + 1.0f);
        ctrl.body.position.y = std::max(groundY, world_->waterLevelY()) + 0.6f;
        ctrl.body.velocity = glm::vec3{0.0f};
        ctrl.body.onGround = false;
        transform.position = ctrl.body.eyePosition();

        syncTreesWithWorld();
        spawnInitialOverworldContent(ix, iz);
        initializeStarterVillage(ix, iz);
    }

    mapDirty_ = true;
    screen_ = AppScreen::Playing;
    setMouseCaptured(true);
}

void App::exitToMainMenu() {
    prefabEditorMode_ = false;
    activeGameMode_ = GameMode::Overworld;
    calculatedPrefab_.reset();
    clearWorldEntities(true);
    resetModalUiStates();
    loadingProgress_ = 0.0f;
    loadingStatus_ = {};
    screen_ = AppScreen::MainMenu;
    setMouseCaptured(false);
    mainMenuUi_.setOpen(true);
    SDL_SetWindowTitle(window_.get(), "Voxel Game (C++20 / SDL3 / OpenGL 4.6 / EnTT)");
}

void App::enterPrefabEditor() {
    beginWorldSession(GameMode::PrefabSuperflat, !config_.smokeTest);
}

void App::exitPrefabEditorToMenu() {
    exitToMainMenu();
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
    if (!world_->isHeightmapMode() || !buildMode_ || !buildPreview_.has_value()) {
        return;
    }
    const ResourceId matRes = buildMaterialToResource(activeBuildMaterial_);
    const i32 cost = buildPieceWoodCost(activeBuildType_);
    if (!materials_.has(matRes, cost)) {
        char buf[96]{};
        std::snprintf(buf, sizeof(buf), "Need %d %s (Have: %d)!", cost, resourceName(matRes), materials_.get(matRes));
        chat_.addMessage(buf, glm::vec3{1.0f, 0.62f, 0.42f}, elapsedSec_);
        placeCooldown_ = 0.28f;
        return;
    }
    if (!buildPreview_->valid) {
        return;
    }

    BuildPieceData piece = buildPreview_->piece;
    piece.material = activeBuildMaterial_;
    piece.woodCost = cost;
    piece.volume = makeBuildPieceVolume(piece.key.type);
    const BuildPieceMeshData cpuMesh = buildPieceVolumeMesh(piece.volume);
    BuildPieceGpuMesh gpuMesh = renderer_->uploadBuildPieceMesh(cpuMesh);

    const entt::entity e = registry_.create();
    registry_.emplace<BuildPieceEntity>(e, BuildPieceEntity{piece, std::move(gpuMesh)});
    buildPieces_.emplace(piece.key, std::move(piece));
    buildPieceEntities_.emplace(buildPreview_->piece.key, e);
    world_->notifyWaterBarrierChanged();
    static_cast<void>(materials_.consume(matRes, cost));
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
                fc.color = (it->second.material == BuildMaterial::Stone)
                    ? glm::vec3{0.50f, 0.52f, 0.55f}
                    : ((it->second.material == BuildMaterial::Dirt)
                           ? glm::vec3{0.44f, 0.30f, 0.19f}
                           : glm::vec3{0.60f, 0.41f, 0.24f});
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

    const ResourceId primaryRes = buildMaterialToResource(it->second.material);
    std::array<i32, PlayerMaterials::kResourceCount> refundByRes{};
    refundByRes[static_cast<std::size_t>(primaryRes)] += it->second.woodCost;
    i32 collapsedCount = 0;

    if (auto eIt = buildPieceEntities_.find(hit->key); eIt != buildPieceEntities_.end()) {
        registry_.destroy(eIt->second);
        buildPieceEntities_.erase(eIt);
    }
    buildPieces_.erase(it);
    world_->notifyWaterBarrierChanged();

    // Fortnite-style structural collapse BFS: any pieces no longer connected to terrain fall & refund their own material!
    const std::vector<BuildCellKey> unsupported = findUnsupportedPieces(
        buildPieces_,
        [this](f32 wx, f32 wz) noexcept {
            return world_->sampleHeightmapY(wx, wz);
        });
    for (const BuildCellKey& uKey : unsupported) {
        if (auto uIt = buildPieces_.find(uKey); uIt != buildPieces_.end()) {
            const ResourceId uRes = buildMaterialToResource(uIt->second.material);
            refundByRes[static_cast<std::size_t>(uRes)] += uIt->second.woodCost;
            buildPieces_.erase(uIt);
            ++collapsedCount;
        }
        if (auto eIt = buildPieceEntities_.find(uKey); eIt != buildPieceEntities_.end()) {
            registry_.destroy(eIt->second);
            buildPieceEntities_.erase(eIt);
        }
    }

    std::string refundSummary;
    for (std::size_t r = 1U; r < PlayerMaterials::kResourceCount; ++r) {
        const i32 amt = refundByRes[r];
        if (amt <= 0) {
            continue;
        }
        const auto resId = static_cast<ResourceId>(r);
        materials_.add(resId, amt);
        if (!refundSummary.empty()) {
            refundSummary += ", ";
        }
        refundSummary += "+" + std::to_string(amt) + " " + resourceName(resId);
    }
    breakCooldown_ = 0.22f;

    char buf[160]{};
    if (collapsedCount > 0) {
        std::snprintf(
            buf, sizeof(buf),
            "Shattered! %d piece(s) collapsed (%s)",
            collapsedCount, refundSummary.c_str());
    } else {
        std::snprintf(
            buf, sizeof(buf),
            "Demolished (%s, Total: %d)",
            refundSummary.c_str(), materials_.get(primaryRes));
    }
    chat_.addMessage(buf, glm::vec3{1.0f, 0.86f, 0.45f}, elapsedSec_);
}

void App::regenerateWorld(const TerrainConfig& newTerrain) {
    config_.world.seed = newTerrain.seed;
    config_.world.terrain = newTerrain;
    if (prefabEditorMode_ || activeGameMode_ == GameMode::PrefabSuperflat) {
        config_.world.terrain.preset = TerrainPreset::Superflat;
    }
    config_.world.layer = WorldLayerId{WorldLayerType::Overworld, 0, 0};
    activeLayer_ = config_.world.layer;

    clearWorldEntities(false);

    // Spin up fresh World with updated TerrainConfig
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
    // Re-seat Colony crates & mock houses onto the regenerated terrain surface
    if (colony_.initialized() && activeLayer_.type == WorldLayerType::Overworld) {
        auto sampleRegenY = [this](f32 wx, f32 wz) -> f32 {
            const i32 ix = static_cast<i32>(std::floor(wx));
            const i32 iz = static_cast<i32>(std::floor(wz));
            return std::max(
                static_cast<f32>(world_->surfaceHeightAt(ix, iz)) + 1.0f,
                world_->waterLevelY() + 0.5f);
        };
        for (StorageCrate& crate : colony_.crates()) {
            crate.worldPos.y = sampleRegenY(crate.worldPos.x, crate.worldPos.z);
        }
        for (NpcRecord& npc : colony_.npcs()) {
            npc.homePos.y = sampleRegenY(npc.homePos.x, npc.homePos.z);
            npc.lastSafePos.y = sampleRegenY(npc.lastSafePos.x, npc.lastSafePos.z) + 0.1f;
            placeMockHouse(npc.homePos);
        }
    }
}

void App::switchWorldLayer(WorldLayerId targetLayer, const glm::vec3& spawnPos) {
    const bool leavingOverworld = (activeLayer_.type == WorldLayerType::Overworld) &&
                                  (targetLayer.type != WorldLayerType::Overworld);
    resetModalUiStates();
    suspendColonistEntities();
    if (leavingOverworld && !buildPieces_.empty()) {
        savedOverworldBuilds_ = buildPieces_;
    }

    activeLayer_ = targetLayer;
    WorldConfig layerCfg = config_.world;
    layerCfg.layer = targetLayer;

    // Destroy layer-local chunks, trees, drops, and wandering mobs while preserving Colony state!
    world_.reset();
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
    targetedHit_.reset();
    terrainHit_.reset();
    targetedCrate_.reset();

    // Spin up fresh World for the target layer (Overworld or Mine)
    world_ = std::make_unique<World>(layerCfg);
    if (targetLayer.type == WorldLayerType::Overworld && !savedOverworldBuilds_.empty()) {
        restoreOverworldBuildEntities();
    }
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
    // Always prioritize opening targeted 9-slot Storage Crates before entering the Mine!
    if (targetedCrate_.has_value() && colony_.findCrate(targetedCrate_->crateId)) {
        openStorageUi(targetedCrate_->crateId);
        return;
    }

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
        if (timePreset_ == 1) {
            dayNight_.setHour(17.5f);
        } else if (timePreset_ == 2) {
            dayNight_.setHour(22.75f);
        } else {
            dayNight_.setHour(8.5f);
        }
    };
    cb.setTimeSpeed = [this](f32 speed) {
        dayNight_.timeScale = std::clamp(speed, 0.0f, 120.0f);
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
    cb.spawnSpring = [this]() {
        if (!world_ || !world_->isHeightmapMode()) return false;
        const auto& transform = registry_.get<Transform>(playerEntity_);
        const auto& ctrl = registry_.get<PlayerController>(playerEntity_);
        if (const auto buildHit = raycastBuildPiecesHit(
                transform.position, transform.forward(), std::max(ctrl.reachDistance, 14.0f), buildPieces_);
            buildHit.has_value()) {
            return world_->spawnWaterSpring(
                buildHit->hitPos.x, buildHit->hitPos.z, buildHit->hitPos.y);
        }
        const auto hit = raycastHeightmap(
            transform.position,
            transform.forward(),
            std::max(ctrl.reachDistance, 14.0f),
            [this](f32 wx, f32 wz) noexcept { return world_->sampleHeightmapY(wx, wz); });
        if (hit.has_value()) {
            return world_->spawnWaterSpring(hit->point.x, hit->point.z);
        }
        return world_->spawnWaterSpring(ctrl.body.position.x, ctrl.body.position.z);
    };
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
    std::optional<std::filesystem::path> importedPath;
    bool dialogFailed=false;
    {
        std::lock_guard lock(modelDialog.mutex);
        if (modelDialog.ready) {
            importedPath=std::move(modelDialog.path);
            dialogFailed=modelDialog.failed;
            modelDialog.ready=modelDialog.open=false;
        }
    }
    if (screen_==AppScreen::AssetBrowser) {
        if (dialogFailed) assetBrowser_.message("File dialog failed");
        if (importedPath) {
            if (auto model=importObj(*importedPath)) {
                assetBrowser_.imported(std::move(*model));
                renderer_->updateImportedAssets(assetBrowser_.catalog());
            } else assetBrowser_.message("Import failed. Check OBJ geometry and size.");
        }
    }
    SDL_Event event{};
    while (SDL_PollEvent(&event)) {
        if (screen_ == AppScreen::AssetBrowser && event.type != SDL_EVENT_QUIT &&
            event.type != SDL_EVENT_WINDOW_RESIZED) {
            const auto exitBrowser=[&]() {
                if (!assetBrowser_.requestExit()) return;
                renderer_->updateImportedAssets(assetCatalog_);
                screen_=AppScreen::MainMenu; mainMenuUi_.setOpen(true);
            };
            const auto saveBrowser=[&]() {
                const bool ok=assetBrowser_.catalog().save(assetCatalogPath_);
                assetBrowser_.saved(ok);
                if (ok) assetCatalog_=assetBrowser_.catalog();
            };
            const auto loadBrowser=[&]() {
                AssetCatalog loaded;
                const bool ok=loaded.load(assetCatalogPath_);
                assetBrowser_.loaded(ok,loaded);
                if (ok) renderer_->updateImportedAssets(assetBrowser_.catalog());
            };
            if (event.type == SDL_EVENT_KEY_DOWN && !event.key.repeat) {
                const auto sc=event.key.scancode;
                if (sc==SDL_SCANCODE_ESCAPE) exitBrowser();
                else if (sc==SDL_SCANCODE_F) {
                    const auto r=assetBrowserLayout(viewportWidth_,viewportHeight_).button(3);
                    static_cast<void>(assetBrowser_.click(r.x+1,r.y+1,viewportWidth_,viewportHeight_));
                } else if (sc==SDL_SCANCODE_S && (event.key.mod & SDL_KMOD_CTRL)) saveBrowser();
                else if (sc==SDL_SCANCODE_O && (event.key.mod & SDL_KMOD_CTRL)) loadBrowser();
                else if (sc==SDL_SCANCODE_SPACE) {
                    const auto r=assetBrowserLayout(viewportWidth_,viewportHeight_).button(4);
                    static_cast<void>(assetBrowser_.click(r.x+1,r.y+1,viewportWidth_,viewportHeight_));
                }
            } else if (event.type == SDL_EVENT_MOUSE_BUTTON_DOWN) {
                const auto layout=assetBrowserLayout(viewportWidth_,viewportHeight_);
                if (event.button.button==SDL_BUTTON_RIGHT && layout.preview.contains(event.button.x,event.button.y))
                    assetBrowser_.drag(true);
                else if (event.button.button==SDL_BUTTON_LEFT) {
                    switch (assetBrowser_.click(event.button.x,event.button.y,viewportWidth_,viewportHeight_)) {
                    case BrowserAction::Save: saveBrowser(); break;
                    case BrowserAction::Load: loadBrowser(); break;
                    case BrowserAction::Import: openModelDialog(window_.get()); break;
                    case BrowserAction::Exit: exitBrowser(); break;
                    case BrowserAction::Edit: {
                        const auto target=profileTarget(assetBrowser_.catalog().binding(assetBrowser_.selected()).profile);
                        if (target==AnimationTarget::Count) assetBrowser_.message("Select an animation profile first");
                        else {
                            animationEditor_.openTarget(animationDirectory_,target);
                            animationFromBrowser_=true; screen_=AppScreen::AnimationEditor;
                        }
                        break;
                    }
                    default: break;
                    }
                }
            } else if (event.type == SDL_EVENT_MOUSE_BUTTON_UP) assetBrowser_.drag(false);
            else if (event.type == SDL_EVENT_MOUSE_MOTION) assetBrowser_.motion(event.motion.xrel,event.motion.yrel);
            else if (event.type == SDL_EVENT_MOUSE_WHEEL) assetBrowser_.wheel(event.wheel.y);
            continue;
        }
        if (screen_ == AppScreen::SkinEditor && event.type != SDL_EVENT_QUIT &&
            event.type != SDL_EVENT_WINDOW_RESIZED) {
            const auto exitSkin=[&]() {
                if (!skinEditor_.requestExit()) return;
                screen_=AppScreen::MainMenu; mainMenuUi_.setOpen(true);
                renderer_->updatePlayerSkin(playerSkin_);
            };
            const auto saveSkin=[&]() {
                if (skinEditor_.save(skinPath_)) playerSkin_=skinEditor_.skin();
            };
            if (event.type == SDL_EVENT_KEY_DOWN && !event.key.repeat) {
                const auto sc=event.key.scancode;
                if (sc==SDL_SCANCODE_ESCAPE) exitSkin();
                else if (sc==SDL_SCANCODE_F) skinEditor_.toggleView();
                else if (sc==SDL_SCANCODE_S && (event.key.mod & SDL_KMOD_CTRL)) saveSkin();
                else if (sc==SDL_SCANCODE_O && (event.key.mod & SDL_KMOD_CTRL)) skinEditor_.load(skinPath_);
            } else if (event.type == SDL_EVENT_MOUSE_BUTTON_DOWN) {
                const auto l=skinLayout(viewportWidth_,viewportHeight_);
                const f32 x=event.button.x,y=event.button.y;
                if (event.button.button==SDL_BUTTON_LEFT && l.button(4).contains(x,y)) exitSkin();
                else if (event.button.button==SDL_BUTTON_LEFT && l.button(0).contains(x,y)) saveSkin();
                else if (event.button.button==SDL_BUTTON_LEFT && l.button(1).contains(x,y)) skinEditor_.load(skinPath_);
                else if (event.button.button==SDL_BUTTON_LEFT && l.button(2).contains(x,y)) skinEditor_.reset();
                else if (event.button.button==SDL_BUTTON_LEFT && l.button(3).contains(x,y)) skinEditor_.toggleView();
                else skinEditor_.down(x,y,event.button.button==SDL_BUTTON_RIGHT ? 3U : 1U,viewportWidth_,viewportHeight_);
            } else if (event.type == SDL_EVENT_MOUSE_BUTTON_UP) skinEditor_.up();
            else if (event.type == SDL_EVENT_MOUSE_MOTION) skinEditor_.move(event.motion.x,event.motion.y,
                event.motion.xrel,event.motion.yrel,viewportWidth_,viewportHeight_);
            else if (event.type == SDL_EVENT_MOUSE_WHEEL) skinEditor_.wheel(event.wheel.y);
            continue;
        }
        if (screen_ == AppScreen::AnimationEditor && event.type != SDL_EVENT_QUIT &&
            event.type != SDL_EVENT_WINDOW_RESIZED) {
            const auto exitAnimation=[&]() {
                if (!animationEditor_.requestExit()) return;
                animations_.reload(animationDirectory_);
                if (animationFromBrowser_) {
                    animationFromBrowser_=false; screen_=AppScreen::AssetBrowser;
                } else { screen_=AppScreen::MainMenu; mainMenuUi_.setOpen(true); }
            };
            if (event.type == SDL_EVENT_KEY_DOWN) {
                const auto sc = event.key.scancode;
                if (animationEditor_.editingNumber()) {
                    if (sc == SDL_SCANCODE_RETURN || sc == SDL_SCANCODE_KP_ENTER) {
                        animationEditor_.acceptNumber(animationNumber_); SDL_StopTextInput(window_.get());
                    } else if (sc == SDL_SCANCODE_BACKSPACE && !animationNumber_.empty()) animationNumber_.pop_back();
                    else if (sc == SDL_SCANCODE_ESCAPE) { animationEditor_.cancelInput(); SDL_StopTextInput(window_.get()); }
                } else if (!event.key.repeat) {
                    if (sc == SDL_SCANCODE_ESCAPE) {
                        exitAnimation();
                    } else if (sc == SDL_SCANCODE_S && (event.key.mod & SDL_KMOD_CTRL)) { animationEditor_.save(); animations_.reload(animationDirectory_); }
                    else if (sc == SDL_SCANCODE_W) animationEditor_.setMove(true);
                    else if (sc == SDL_SCANCODE_E) animationEditor_.setMove(false);
                    else if (sc == SDL_SCANCODE_F) animationEditor_.togglePerspective();
                    else if (sc == SDL_SCANCODE_SPACE) animationEditor_.togglePlay();
                    else if (sc == SDL_SCANCODE_I) animationEditor_.addKey();
                    else if (sc == SDL_SCANCODE_DELETE) animationEditor_.deleteKey();
                }
            } else if (event.type == SDL_EVENT_TEXT_INPUT && animationEditor_.editingNumber() && event.text.text) {
                if (animationNumber_.size() < 20) animationNumber_ += event.text.text;
            } else if (event.type == SDL_EVENT_MOUSE_BUTTON_DOWN) {
                const auto layout = animationEditorLayout(viewportWidth_, viewportHeight_);
                if (event.button.button == SDL_BUTTON_LEFT && layout.control(11).contains(event.button.x, event.button.y)) {
                    exitAnimation();
                } else {
                    const bool wasEditing = animationEditor_.editingNumber();
                    const u8 button = event.button.button == SDL_BUTTON_RIGHT ? 2U :
                        (event.button.button == SDL_BUTTON_MIDDLE ? 3U : 1U);
                    animationEditor_.pointerDown(event.button.x, event.button.y, button, viewportWidth_, viewportHeight_);
                    if (animationEditor_.editingNumber() && !wasEditing) { animationNumber_.clear(); SDL_StartTextInput(window_.get()); }
                    else if (wasEditing && !animationEditor_.editingNumber()) SDL_StopTextInput(window_.get());
                }
            } else if (event.type == SDL_EVENT_MOUSE_BUTTON_UP) animationEditor_.pointerUp();
            else if (event.type == SDL_EVENT_MOUSE_MOTION) animationEditor_.pointerMove(event.motion.x, event.motion.y,
                event.motion.xrel, event.motion.yrel, viewportWidth_, viewportHeight_);
            else if (event.type == SDL_EVENT_MOUSE_WHEEL) animationEditor_.wheel(event.wheel.y);
            continue;
        }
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
                if (screen_ == AppScreen::MainMenu || mainMenuUi_.isOpen()) {
                    if (event.button.button == SDL_BUTTON_LEFT) {
                        const MainMenuAction action = mainMenuUi_.onMouseDown(
                            event.button.x, event.button.y, viewportWidth_, viewportHeight_);
                        if (action == MainMenuAction::Play) {
                            beginWorldSession(GameMode::Overworld, !config_.smokeTest);
                        } else if (action == MainMenuAction::PrefabEditor) {
                            enterPrefabEditor();
                        } else if (action == MainMenuAction::AnimationEditor) {
                            animationFromBrowser_=false;
                            animationEditor_.open(animationDirectory_);
                            mainMenuUi_.setOpen(false);
                            screen_ = AppScreen::AnimationEditor;
                        } else if (action == MainMenuAction::SkinEditor) {
                            skinEditor_.open(playerSkin_);
                            mainMenuUi_.setOpen(false);
                            screen_=AppScreen::SkinEditor;
                        } else if (action == MainMenuAction::AssetBrowser) {
                            assetBrowser_.open(assetCatalog_);
                            mainMenuUi_.setOpen(false);
                            screen_=AppScreen::AssetBrowser;
                        } else if (action == MainMenuAction::Exit) {
                            running_ = false;
                        }
                    }
                    break;
                }
                if (screen_ == AppScreen::Loading || !world_) {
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
                        } else if (action == WorldGenUiAction::TerrainMeshChanged) {
                            world_->setTerrainMeshCellSize(worldGenUi_.draft().meshCellSize);
                        } else if (action == WorldGenUiAction::Close) {
                            toggleWorldGenUi();
                        }
                    }
                    break;
                }
                if (craftUi_.isOpen()) {
                    if (event.button.button == SDL_BUTTON_LEFT &&
                        craftUi_.onResourcesCloseDown(
                            event.button.x, event.button.y, viewportWidth_, viewportHeight_)) {
                        toggleCraftUi();
                    }
                    break;
                }
                if (buildWheelUi_.isOpen()) {
                    if (event.button.button == SDL_BUTTON_LEFT) {
                        buildWheelUi_.onMouseDown(
                            event.button.x, event.button.y, viewportWidth_, viewportHeight_);
                    }
                    break;
                }
                if (colonyUi_.isOpen()) {
                    if (event.button.button == SDL_BUTTON_LEFT) {
                        const ColonyUiAction action = colonyUi_.onMouseDown(
                            event.button.x, event.button.y, viewportWidth_, viewportHeight_, colony_);
                        if (action.kind == ColonyUiActionKind::Close) {
                            toggleColonyUi();
                        } else if (action.kind == ColonyUiActionKind::CycleRole) {
                            if (const NpcRecord* npc = colony_.findNpc(action.npcId)) {
                                colony_.setNpcRole(action.npcId, nextNpcRole(npc->role));
                            }
                        } else if (action.kind == ColonyUiActionKind::ToggleStoragePref) {
                            colony_.toggleNpcStoragePreference(action.npcId);
                        }
                    }
                    break;
                }
                if (storageUi_.isOpen()) {
                    if (event.button.button == SDL_BUTTON_LEFT) {
                        const StorageUiAction action = storageUi_.onMouseDown(
                            event.button.x, event.button.y, viewportWidth_, viewportHeight_);
                        if (action.kind == StorageUiActionKind::Close) {
                            closeStorageUi();
                        } else if (action.kind == StorageUiActionKind::TakeSlot) {
                            if (StorageCrate* crate = colony_.findCrate(storageUi_.activeCrateId())) {
                                const ItemSlot& sl = crate->slots[action.slotIndex];
                                if (sl.item != ResourceId::None && sl.count > 0) {
                                    const ResourceId res = sl.item;
                                    const i32 taken = crate->removeFromSlot(action.slotIndex, sl.count);
                                    materials_.add(res, taken);
                                }
                            }
                        } else if (action.kind == StorageUiActionKind::DepositResource) {
                            const i32 have = materials_.get(action.resource);
                            if (have > 0) {
                                if (StorageCrate* crate = colony_.findCrate(storageUi_.activeCrateId())) {
                                    const i32 stored = crate->addItem(action.resource, have);
                                    static_cast<void>(materials_.consume(action.resource, stored));
                                }
                            }
                        } else if (action.kind == StorageUiActionKind::DepositAll) {
                            if (StorageCrate* crate = colony_.findCrate(storageUi_.activeCrateId())) {
                                for (const ResourceId res : storageDepositResources()) {
                                    const i32 have = materials_.get(res);
                                    if (have > 0) {
                                        const i32 stored = crate->addItem(res, have);
                                        static_cast<void>(materials_.consume(res, stored));
                                    }
                                }
                            }
                        }
                    }
                    break;
                }
                if (springSettingsUi_.isOpen()) {
                    if (event.button.button == SDL_BUTTON_LEFT) {
                        const SpringSettingsAction action = springSettingsUi_.onMouseDown(
                            event.button.x, event.button.y, viewportWidth_, viewportHeight_);
                        if (action == SpringSettingsAction::Close) {
                            springSettingsUi_.close();
                            setMouseCaptured(true);
                        } else if (action == SpringSettingsAction::Changed) {
                            static_cast<void>(world_->setWaterSpringSettings(
                                springSettingsUi_.worldX(), springSettingsUi_.worldZ(),
                                springSettingsUi_.settings()));
                        }
                    }
                    break;
                }
                if (!mouseCaptured_) {
                    if (event.button.button == SDL_BUTTON_LEFT) {
                        setMouseCaptured(true);
                    }
                } else {
                    if (event.button.button == SDL_BUTTON_RIGHT && tryOpenWaterSpringSettings()) {
                        break;
                    }
                    const auto& ctrl = registry_.get<PlayerController>(playerEntity_);
                    const ToolType activeTool = toolForHotbarSlot(ctrl.hotbarIndex);
                    if (world_->isHeightmapMode() && buildMode_) {
                        if (event.button.button == SDL_BUTTON_LEFT) {
                            leftMouseHeld_ = true;
                            tryPlaceBuildPiece();
                        } else if (event.button.button == SDL_BUTTON_RIGHT) {
                            buildMode_ = false;
                        }
                    } else if (world_->isHeightmapMode() && activeTool == ToolType::Chisel) {
                        if (event.button.button == SDL_BUTTON_LEFT) {
                            leftMouseHeld_ = true;
                            tryDemolishBuildPiece(true);
                        } else if (event.button.button == SDL_BUTTON_RIGHT) {
                            rightMouseHeld_ = true;
                            tryChiselAddVoxel();
                        }
                    } else if (world_->isHeightmapMode() && activeTool == ToolType::CratePlacer) {
                        if (event.button.button == SDL_BUTTON_LEFT) {
                            tryPlaceStorageCrate();
                        }
                    } else if (event.button.button == SDL_BUTTON_LEFT) {
                        leftMouseHeld_ = true;
                        if (!world_->isHeightmapMode()) {
                            tryBreakBlock();
                        }
                    } else if (event.button.button == SDL_BUTTON_RIGHT) {
                        rightMouseHeld_ = true;
                        if (!world_->isHeightmapMode()) {
                            tryPlaceBlock();
                        }
                    }
                }
                break;

            case SDL_EVENT_MOUSE_BUTTON_UP:
                if (event.button.button == SDL_BUTTON_LEFT) {
                    leftMouseHeld_ = false;
                    if (worldGenUi_.isOpen()) {
                        const WorldGenUiAction action = worldGenUi_.onMouseUp();
                        if (action == WorldGenUiAction::Regenerate) {
                            regenerateWorld(worldGenUi_.draft());
                        } else if (action == WorldGenUiAction::TerrainMeshChanged) {
                            world_->setTerrainMeshCellSize(worldGenUi_.draft().meshCellSize);
                        }
                    }
                } else if (event.button.button == SDL_BUTTON_RIGHT) {
                    rightMouseHeld_ = false;
                    springSettingsUi_.onMouseUp();
                }
                break;

            case SDL_EVENT_MOUSE_WHEEL: {
                if (screen_ != AppScreen::Playing || chat_.isOpen()) {
                    break;
                }
                if (buildWheelUi_.isOpen()) {
                    buildWheelUi_.cycleMaterial((event.wheel.y > 0.0f) ? 1 : -1);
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
                if (screen_ == AppScreen::MainMenu || mainMenuUi_.isOpen()) {
                    mainMenuUi_.onMouseMove(
                        event.motion.x, event.motion.y, viewportWidth_, viewportHeight_);
                } else if (screen_ == AppScreen::Loading) {
                    // Wait cleanly until surrounding chunks finish loading
                } else if (worldGenUi_.isOpen()) {
                    worldGenUi_.onMouseMove(
                        event.motion.x, event.motion.y, viewportWidth_, viewportHeight_);
                } else if (springSettingsUi_.isOpen()) {
                    const SpringSettingsAction action = springSettingsUi_.onMouseMove(
                        event.motion.x, event.motion.y, viewportWidth_, viewportHeight_);
                    if (action == SpringSettingsAction::Changed) {
                        static_cast<void>(world_->setWaterSpringSettings(
                            springSettingsUi_.worldX(), springSettingsUi_.worldZ(),
                            springSettingsUi_.settings()));
                    }
                } else if (craftUi_.isOpen()) {
                    craftUi_.onResourcesMouseMove(
                        event.motion.x, event.motion.y, viewportWidth_, viewportHeight_);
                } else if (buildWheelUi_.isOpen()) {
                    buildWheelUi_.onMouseMove(
                        event.motion.x, event.motion.y, viewportWidth_, viewportHeight_);
                } else if (colonyUi_.isOpen()) {
                    colonyUi_.onMouseMove(
                        event.motion.x, event.motion.y, viewportWidth_, viewportHeight_,
                        colony_.npcs().size());
                } else if (storageUi_.isOpen()) {
                    storageUi_.onMouseMove(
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

            case SDL_EVENT_KEY_UP: {
                if (event.key.scancode == SDL_SCANCODE_B) {
                    if (buildWheelUi_.isOpen()) {
                        activeBuildType_ = buildWheelUi_.selectedType();
                        activeBuildMaterial_ = buildWheelUi_.selectedMaterial();
                        buildWheelUi_.close();
                        buildMode_ = true;
                        if (restoreMouseAfterBuildWheel_) {
                            setMouseCaptured(true);
                        }
                    } else if (bKeyHeld_) {
                        buildMode_ = !buildMode_;
                    }
                    bKeyHeld_ = false;
                    bKeyHoldSec_ = 0.0f;
                }
                break;
            }

            case SDL_EVENT_KEY_DOWN: {
                const SDL_Scancode sc = event.key.scancode;
                if (screen_ == AppScreen::MainMenu || mainMenuUi_.isOpen()) {
                    if (sc == SDL_SCANCODE_RETURN || sc == SDL_SCANCODE_KP_ENTER || sc == SDL_SCANCODE_SPACE) {
                        beginWorldSession(GameMode::Overworld, !config_.smokeTest);
                    } else if (sc == SDL_SCANCODE_ESCAPE) {
                        running_ = false;
                    }
                    break;
                }
                if (screen_ == AppScreen::Loading) {
                    if (sc == SDL_SCANCODE_ESCAPE) {
                        exitToMainMenu();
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
                if (springSettingsUi_.isOpen()) {
                    if (sc == SDL_SCANCODE_ESCAPE) {
                        springSettingsUi_.close();
                        setMouseCaptured(true);
                    }
                    break;
                }

                if (event.key.repeat) {
                    break;
                }
                if (sc == SDL_SCANCODE_ESCAPE) {
                    if (buildWheelUi_.isOpen()) {
                        closeBuildWheel(true);
                    } else if (storageUi_.isOpen()) {
                        closeStorageUi();
                    } else if (colonyUi_.isOpen()) {
                        toggleColonyUi();
                    } else if (craftUi_.isOpen()) {
                        toggleCraftUi();
                    } else if (worldGenUi_.isOpen()) {
                        toggleWorldGenUi();
                    } else if (buildMode_) {
                        buildMode_ = false;
                    } else if (mapOpen_) {
                        mapOpen_ = false;
                    } else if (mouseCaptured_) {
                        setMouseCaptured(false);
                    } else {
                        running_ = false;
                    }
                } else if (sc == SDL_SCANCODE_V) {
                    toggleColonyUi();
                } else if (sc == SDL_SCANCODE_C) {
                    toggleCraftUi();
                } else if (sc == SDL_SCANCODE_R) {
                    buildRotOffset_ = static_cast<u8>((buildRotOffset_ + 1U) & 3U);
                } else if (sc == SDL_SCANCODE_Q && buildMode_) {
                    activeBuildMaterial_ = nextBuildMaterial(activeBuildMaterial_);
                } else if (sc == SDL_SCANCODE_B) {
                    if (world_->isHeightmapMode() && !storageUi_.isOpen() && !colonyUi_.isOpen() &&
                        !craftUi_.isOpen() && !worldGenUi_.isOpen()) {
                        bKeyHeld_ = true;
                        bKeyHoldSec_ = 0.0f;
                    }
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
                    if (buildWheelUi_.isOpen()) {
                        closeBuildWheel(true);
                    }
                    mapOpen_ = !mapOpen_;
                    if (mapOpen_) {
                        mapDirty_ = true;
                    }
                } else if (sc == SDL_SCANCODE_T) {
                    const auto& ctrl = registry_.get<PlayerController>(playerEntity_);
                    const ToolType activeTool = toolForHotbarSlot(ctrl.hotbarIndex);
                    if (world_->isHeightmapMode() && activeTool == ToolType::Chisel) {
                        chiselSizeIndex_ = (chiselSizeIndex_ + 1) % 4;
                        char buf[64]{};
                        std::snprintf(buf, sizeof(buf), "Chisel Size: %dx", chiselSizeIndex_ + 1);
                        chat_.addMessage(buf, glm::vec3{0.62f, 0.96f, 1.0f}, elapsedSec_);
                    } else if (world_->isHeightmapMode() && activeTool == ToolType::Shovel) {
                        shovelFlattenMode_ = !shovelFlattenMode_;
                        chat_.addMessage(
                            shovelFlattenMode_ ? "Shovel Mode: FLATTEN" : "Shovel Mode: DIG / RAISE",
                            glm::vec3{0.88f, 0.84f, 0.65f}, elapsedSec_);
                    } else {
                        timePreset_ = (timePreset_ + 1) % 3;
                        if (timePreset_ == 1) {
                            dayNight_.setHour(17.5f);
                        } else if (timePreset_ == 2) {
                            dayNight_.setHour(22.75f);
                        } else {
                            dayNight_.setHour(8.5f);
                        }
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
                } else if (sc == SDL_SCANCODE_F4) {
                    auto& ctrl = registry_.get<PlayerController>(playerEntity_);
                    ctrl.thirdPerson = !ctrl.thirdPerson;
                    chat_.addMessage(ctrl.thirdPerson ? "Camera: Third person" : "Camera: First person",
                        glm::vec3{0.8f, 0.8f, 0.8f}, elapsedSec_);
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

    if (bKeyHeld_ && !buildWheelUi_.isOpen() && screen_ == AppScreen::Playing) {
        bKeyHoldSec_ += dt;
        if (bKeyHoldSec_ >= 0.18f) {
            restoreMouseAfterBuildWheel_ = mouseCaptured_;
            if (mouseCaptured_) {
                setMouseCaptured(false);
            }
            buildWheelUi_.open(activeBuildType_, activeBuildMaterial_);
        }
    }

    const bool allowInput = (screen_ == AppScreen::Playing) && !mainMenuUi_.isOpen() && !chat_.isOpen() &&
                            !worldGenUi_.isOpen() && !craftUi_.isOpen() && !colonyUi_.isOpen() &&
                            !storageUi_.isOpen() && !buildWheelUi_.isOpen();

    const f32 moveSpeed = std::hypot(ctrl.body.velocity.x, ctrl.body.velocity.z);
    const f32 targetWalk = ctrl.body.onGround ? std::clamp(moveSpeed / 4.0f, 0.0f, 1.0f) : 0.0f;
    const f32 blendStep = 1.0f - std::exp(-12.0f * dt);
    ctrl.walkBlend += (targetWalk - ctrl.walkBlend) * blendStep;
    ctrl.walkPhase = std::fmod(ctrl.walkPhase + dt * (3.0f + moveSpeed * 1.6f), 6.2831853f);
    const bool acting = allowInput && mouseCaptured_ && leftMouseHeld_ && !buildMode_;
    ctrl.actionBlend += ((acting ? 1.0f : 0.0f) - ctrl.actionBlend) * blendStep;
    if (acting || ctrl.actionBlend > 0.01f) {
        ctrl.actionPhase = std::fmod(ctrl.actionPhase + dt * 9.0f, 6.2831853f);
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
    dayNight_.advance(dt);
    syncTreesWithWorld();
    updateTrees(dt);
    updateDroppedItems(dt);
    updateWoodDebris(dt);
    updateMobs(dt);
    updateColony(dt);
    handleBlockEditing(dt);

    if (colony_.initialized() && activeLayer_.type == WorldLayerType::Overworld) {
        targetedCrate_ = raycastStorageCrates(
            transform.position,
            transform.forward(),
            6.5f,
            colony_.crates());
    } else {
        targetedCrate_.reset();
    }
}

void App::syncTreesWithWorld() {
    if (!world_ || activeLayer_.type != WorldLayerType::Overworld ||
        prefabEditorMode_ || activeGameMode_ == GameMode::PrefabSuperflat) {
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
                materials_.add(ResourceId::Wood, drop.amount);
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
        std::snprintf(buf, sizeof(buf), "+%zu Wood (Total: %d)", pickedUp.size(), materials_.get(ResourceId::Wood));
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

        if (buildMode_) {
            buildPreview_ = computeBuildPlacement(
                transform.position,
                transform.forward(),
                14.0f,
                activeBuildType_,
                buildRotOffset_,
                [this](f32 wx, f32 wz) noexcept {
                    return world_->sampleHeightmapY(wx, wz);
                },
                buildPieces_);
        } else {
            buildPreview_.reset();
        }

        const ToolType activeTool = toolForHotbarSlot(ctrl.hotbarIndex);
        if (mouseCaptured_ && !buildMode_) {
            if (activeTool == ToolType::Axe) {
                if (leftMouseHeld_ && breakCooldown_ <= 0.0f) {
                    static_cast<void>(tryChopTargetedTree());
                }
            } else if (activeTool == ToolType::Pickaxe || activeTool == ToolType::Shovel) {
                if (leftMouseHeld_ && breakCooldown_ <= 0.0f) {
                    if (!tryChopTargetedTree() && terrainHit_.has_value()) {
                        const TerraformMode mode =
                            (activeTool == ToolType::Shovel && shovelFlattenMode_)
                                ? TerraformMode::Flatten
                                : TerraformMode::Lower;
                        const f32 strength = (mode == TerraformMode::Flatten)
                            ? 0.35f
                            : ((activeTool == ToolType::Pickaxe) ? 0.32f : 0.28f);
                        if (world_->applyTerraformBrush(
                                terrainHit_->point.x,
                                terrainHit_->point.z,
                                terraformBrushRadius_,
                                mode,
                                strength,
                                ctrl.body.position.y,
                                registry_,
                                *renderer_,
                                activeTool == ToolType::Shovel ? kSoilDigDepth : kMaxDigDepth)) {
                            mapDirty_ = true;
                            breakCooldown_ = 0.06f;
                            if (mode == TerraformMode::Lower) {
                                digYieldAccum_ += 0.34f;
                                if (digYieldAccum_ >= 1.0f) {
                                    digYieldAccum_ -= 1.0f;
                                    const ResourceId gain = (activeTool == ToolType::Pickaxe)
                                        ? ResourceId::Stone
                                        : ResourceId::Dirt;
                                    materials_.add(gain, 1);
                                }
                            }
                        }
                    }
                }
                if (rightMouseHeld_ && placeCooldown_ <= 0.0f &&
                    activeTool == ToolType::Shovel && terrainHit_.has_value()) {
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
            }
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
    if (!world_ || screen_ != AppScreen::Playing) {
        SDL_SetWindowTitle(window_.get(), "Voxel Game (C++20 / SDL3 / OpenGL 4.6 / EnTT)");
        return;
    }
    const auto& ctrl = registry_.get<PlayerController>(playerEntity_);
    const auto& pos = ctrl.body.position;
    const char* modeStr = ctrl.flyMode ? "FLY" : (ctrl.body.inWater ? "SWIM" : "WALK");

    char clockBuf[32]{};
    dayNight_.formatClock(clockBuf, sizeof(clockBuf));
    char title[288]{};
    if (activeLayer_.type == WorldLayerType::Mine) {
        std::snprintf(
            title,
            sizeof(title),
            "Voxel Game | %.0f FPS | [MINE F%d | %s] | %s | Pos (%.1f, %.1f, %.1f) | Chunks %u/%u | Tris %u",
            static_cast<f64>(fps),
            activeLayer_.floor,
            modeStr,
            clockBuf,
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
            "Voxel Game | %.0f FPS | [%s Lv.%d-%d | %s/%s] | %s | Wood:%d | Pos (%.1f, %.1f, %.1f) | Chunks %u/%u | Tris %u",
            static_cast<f64>(fps),
            reg.name,
            reg.levelMin,
            reg.levelMax,
            modeStr,
            dayNight_.phaseName(),
            clockBuf,
            materials_.get(ResourceId::Wood),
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
    if (config_.smokeTest) {
        renderer_->renderAnimationEditor(animationEditor_, viewportWidth_, viewportHeight_, "");
        skinEditor_.open(playerSkin_);
        renderer_->renderSkinEditor(skinEditor_,viewportWidth_,viewportHeight_);
        assetBrowser_.open(assetCatalog_);
        renderer_->renderAssetBrowser(assetBrowser_,viewportWidth_,viewportHeight_);
        AssetCatalog smokeCatalog;
        ImportedModel sample;
        sample.name="Smoke mesh";
        sample.vertices={{{0,0,0},{0,0,1}},{{.5f,0,0},{0,0,1}},{{0,.5f,0},{0,0,1}}};
        if (!smokeCatalog.add(std::move(sample))) return 1;
        assetBrowser_.open(smokeCatalog);
        renderer_->updateImportedAssets(smokeCatalog);
        renderer_->renderAssetBrowser(assetBrowser_,viewportWidth_,viewportHeight_);
        renderer_->updateImportedAssets(assetCatalog_);
        static_cast<void>(assetBrowser_.requestExit());
        if (glGetError() != GL_NO_ERROR) {
            std::fprintf(stderr, "Animation editor smoke test failed: OpenGL error\n");
            return 1;
        }
    }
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
        if (!running_) {
            break;
        }

        if (screen_ == AppScreen::MainMenu) {
            renderer_->renderFrame(
                registry_,
                playerEntity_,
                viewportWidth_,
                viewportHeight_,
                false,
                std::nullopt,
                false,
                false,
                DaylightState{},
                nullptr,
                elapsedSec_,
                false,
                nullptr,
                std::nullopt,
                nullptr,
                std::nullopt,
                nullptr,
                &mainMenuUi_,
                std::nullopt,
                false,
                false,
                nullptr);
            SDL_GL_SwapWindow(window_.get());
            titleTimerSec += rawDt;
            if (titleTimerSec >= 0.25) {
                SDL_SetWindowTitle(window_.get(), "Voxel Game (C++20 / SDL3 / OpenGL 4.6 / EnTT)");
                titleTimerSec = 0.0;
                fpsFrames = 0;
            }
            continue;
        }

        if (screen_ == AppScreen::AnimationEditor) {
            animationEditor_.tick(dt);
            const std::optional<std::size_t> imported=animationFromBrowser_ &&
                assetBrowser_.catalog().model(assetBrowser_.selected()) ?
                std::optional<std::size_t>{assetBrowser_.selected()} : std::nullopt;
            renderer_->renderAnimationEditor(animationEditor_, viewportWidth_, viewportHeight_, animationNumber_,imported);
            SDL_GL_SwapWindow(window_.get());
            continue;
        }
        if (screen_ == AppScreen::SkinEditor) {
            if (skinEditor_.changed()) {
                renderer_->updatePlayerSkin(skinEditor_.skin());
                skinEditor_.clearChanged();
            }
            renderer_->renderSkinEditor(skinEditor_,viewportWidth_,viewportHeight_);
            SDL_GL_SwapWindow(window_.get());
            continue;
        }
        if (screen_ == AppScreen::AssetBrowser) {
            assetBrowser_.tick(dt);
            renderer_->renderAssetBrowser(assetBrowser_,viewportWidth_,viewportHeight_);
            SDL_GL_SwapWindow(window_.get());
            continue;
        }

        if (screen_ == AppScreen::Loading) {
            if (!world_) {
                exitToMainMenu();
                continue;
            }
            [[maybe_unused]] const WorldStats loadStats =
                world_->update(loadAnchorPos_, registry_, *renderer_, glm::vec3{0.0f});
            loadingStatus_ = world_->loadProgress(loadAnchorPos_);
            loadingProgress_ = std::max(loadingProgress_, loadingStatus_.progress);

            const LoadingOverlayState loadingOverlay{
                true,
                loadingProgress_,
                loadingStatus_.completedColumns,
                loadingStatus_.totalColumns,
                prefabEditorMode_ ? "LOADING PREFAB WORLD" : "LOADING WORLD",
                prefabEditorMode_ ? "Generating superflat terrain..." : "Generating surrounding terrain...",
            };
            renderer_->renderFrame(
                registry_,
                playerEntity_,
                viewportWidth_,
                viewportHeight_,
                false,
                std::nullopt,
                false,
                false,
                DaylightState{},
                nullptr,
                elapsedSec_,
                false,
                nullptr,
                std::nullopt,
                nullptr,
                std::nullopt,
                nullptr,
                nullptr,
                std::nullopt,
                false,
                false,
                &loadingOverlay);
            SDL_GL_SwapWindow(window_.get());

            if (loadingStatus_.ready) {
                finishWorldLoading();
            }
            continue;
        }

        update(dt);

        const auto& camTransform = registry_.get<Transform>(playerEntity_);
        const glm::vec3 camPos = camTransform.position;
        const glm::vec3 camFwd = camTransform.forward();
        [[maybe_unused]] const WorldStats worldStats = world_->update(camPos, registry_, *renderer_, camFwd);
        world_->stepSoilSlump(dt, registry_, *renderer_);
        world_->stepDynamicWater(dt, registry_, *renderer_, buildPieces_);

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

        const bool anyUiOpen = mainMenuUi_.isOpen() || mapOpen_ || chat_.isOpen() ||
                               worldGenUi_.isOpen() || craftUi_.isOpen() ||
                               colonyUi_.isOpen() || storageUi_.isOpen() || buildWheelUi_.isOpen() ||
                               springSettingsUi_.isOpen();

        std::optional<glm::ivec3> selectedBlock;
        if (targetedHit_.has_value() && !anyUiOpen) {
            selectedBlock = glm::ivec3{targetedHit_->x, targetedHit_->y, targetedHit_->z};
        }

        char clockBuf[32]{};
        dayNight_.formatClock(clockBuf, sizeof(clockBuf));
        DaylightState daylight{};
        daylight.skyColor = dayNight_.skyColor();
        daylight.sunDir = dayNight_.sunDirection();
        daylight.sunIntensity = dayNight_.sunIntensity();
        daylight.night = dayNight_.isNight();
        daylight.waterLevel = world_->waterLevelY();
        daylight.snowLevel = static_cast<f32>(world_->snowLevel());
        const f32 nearEdge = static_cast<f32>(world_->config().horizontalRadius * kChunkSize);
        if (activeLayer_.type == WorldLayerType::Mine) {
            daylight.showSky = false;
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
        if (world_->isHeightmapMode() && !anyUiOpen) {
            const auto& ctrl = registry_.get<PlayerController>(playerEntity_);
            const ToolType activeTool = toolForHotbarSlot(ctrl.hotbarIndex);
            if (buildMode_ && buildPreview_.has_value()) {
                const ResourceId matRes = buildMaterialToResource(activeBuildMaterial_);
                const bool canAffordPiece = materials_.has(matRes, buildPieceWoodCost(activeBuildType_));
                BuildPieceData ghostPiece = buildPreview_->piece;
                ghostPiece.material = activeBuildMaterial_;
                buildGhost = BuildGhostOverlay{
                    ghostPiece,
                    buildPreview_->valid && canAffordPiece,
                };
            } else if ((activeTool == ToolType::Pickaxe || activeTool == ToolType::Shovel) && terrainHit_.has_value()) {
                const glm::vec3 ringCol = (activeTool == ToolType::Shovel && shovelFlattenMode_)
                    ? glm::vec3{0.35f, 0.88f, 1.0f}
                    : ((activeTool == ToolType::Pickaxe)
                           ? glm::vec3{0.82f, 0.86f, 0.92f}
                           : glm::vec3{0.96f, 0.68f, 0.36f});
                brushRing = BrushRingOverlay{terrainHit_->point, terraformBrushRadius_, ringCol};
            }
        }

        const HotbarHudState hotbarHud{
            materials_,
            world_->isHeightmapMode(),
            buildMode_,
            shovelFlattenMode_,
            chiselSizeIndex_,
            activeBuildType_,
            activeBuildMaterial_,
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
            !config_.smokeTest && !anyUiOpen,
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
            prefabEditorMode_,
            true,
            nullptr,
            &colony_,
            &colonyUi_,
            &storageUi_,
            targetedCrate_.has_value() ? std::optional<u32>(targetedCrate_->crateId) : std::nullopt,
            clockBuf,
            &buildWheelUi_,
            &springSettingsUi_);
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
