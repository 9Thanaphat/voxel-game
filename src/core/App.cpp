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

[[nodiscard]] std::filesystem::path resolveDemFile() {
    const std::filesystem::path rel = std::filesystem::path("dem") / "earth_etopo2_3600x1800.r16";
    const std::filesystem::path localPath = std::filesystem::current_path() / "assets" / rel;
    if (std::filesystem::exists(localPath)) {
        return localPath;
    }
    if (const char* basePath = SDL_GetBasePath()) {
        const std::filesystem::path exePath = std::filesystem::path(basePath) / "assets" / rel;
        if (std::filesystem::exists(exePath)) {
            return exePath;
        }
    }
#ifdef VOXEL_ASSETS_DIR
    const std::filesystem::path srcPath = std::filesystem::path(VOXEL_ASSETS_DIR) / rel;
    if (std::filesystem::exists(srcPath)) {
        return srcPath;
    }
#endif
    return {};
}

[[nodiscard]] std::filesystem::path resolveEtopo15sDir() {
    const std::filesystem::path rel = std::filesystem::path("data") / "dem_etopo15s";
    const std::filesystem::path localPath = std::filesystem::current_path() / rel;
    if (std::filesystem::is_directory(localPath)) {
        return localPath;
    }
    if (const char* basePath = SDL_GetBasePath()) {
        const std::filesystem::path exePath = std::filesystem::path(basePath) / ".." / ".." / rel;
        if (std::filesystem::is_directory(exePath)) {
            return std::filesystem::weakly_canonical(exePath);
        }
    }
#ifdef VOXEL_ASSETS_DIR
    const std::filesystem::path rootPath = std::filesystem::path(VOXEL_ASSETS_DIR).parent_path() / rel;
    if (std::filesystem::is_directory(rootPath)) {
        return rootPath;
    }
#endif
    return {};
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
    glm::vec3 bestHitPoint{0.0f};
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
            bestHitPoint = hit->point;
            hitEntity = e;
        }
    }

    if (hitEntity == entt::null) {
        if (tryChopTargetedFelledLog()) {
            return true;
        }
        // Check if aiming at a leftover tree stump to clear it with the Axe (+1 Wood)
        f32 stumpBest = std::max(ctrl.reachDistance, 5.5f);
        entt::entity hitStump{entt::null};
        glm::vec3 stumpHitPt{0.0f};
        for (const auto [se, stump] : registry_.view<TreeStumpEntity>().each()) {
            if (const auto hit = raycastTreeTrunk(
                    rayOrigin, rayDir, stumpBest, stump.basePos, stump.radius * 1.15f, stump.height + 0.15f)) {
                stumpBest = hit->distance;
                stumpHitPt = hit->point;
                hitStump = se;
            }
        }
        if (hitStump != entt::null) {
            auto& stump = registry_.get<TreeStumpEntity>(hitStump);
            const ToolType tool = world_->isHeightmapMode() ? toolForHotbarSlot(ctrl.hotbarIndex) : ToolType::None;
            stump.hp -= (tool == ToolType::Axe) ? 1 : 1;
            stump.shakeTimer = 0.16f;
            breakCooldown_ = (tool == ToolType::Axe) ? 0.22f : 0.30f;

            std::vector<glm::vec3> chips;
            chips.reserve(5);
            for (i32 ci = 0; ci < 5; ++ci) {
                const f32 a = static_cast<f32>(ci) * 1.2566f;
                chips.push_back(stumpHitPt + glm::vec3{std::cos(a) * 0.10f, 0.06f, std::sin(a) * 0.10f});
            }
            spawnWoodDebrisChips(chips, stump.basePos + glm::vec3{0.0f, stump.height * 0.5f, 0.0f});

            if (stump.hp <= 0) {
                glm::vec2 dropDir{stump.basePos.x - rayOrigin.x, stump.basePos.z - rayOrigin.z};
                const f32 dLen = glm::length(dropDir);
                dropDir = (dLen > 1e-4f) ? (dropDir / dLen) : glm::vec2{1.0f, 0.0f};
                spawnWoodDrops(
                    stump.basePos + glm::vec3{0.0f, 0.25f, 0.0f},
                    dropDir,
                    1,
                    stump.species,
                    stump.treeSeed,
                    true);
                registry_.destroy(hitStump);
            }
            return true;
        }
        return false;
    }

    TreeEntity& tree = registry_.get<TreeEntity>(hitEntity);
    const ToolType activeTool = world_->isHeightmapMode() ? toolForHotbarSlot(ctrl.hotbarIndex) : ToolType::None;
    tree.hp -= toolTreeDamage(activeTool);
    tree.shakeTimer = 0.22f;
    breakCooldown_ = (activeTool == ToolType::Axe) ? 0.22f : 0.30f;

    // Record multi-angle directional axe chop notches (supports chopping 2 different sides!)
    glm::vec2 toPlayer{rayOrigin.x - tree.basePos.x, rayOrigin.z - tree.basePos.z};
    const f32 toLen = glm::length(toPlayer);
    const glm::vec2 hitDirXZ = (toLen > 1e-4f) ? (toPlayer / toLen) : glm::vec2{1.0f, 0.0f};
    const f32 hitHeightLocal = std::clamp(bestHitPoint.y - tree.basePos.y, 0.45f, 1.55f);
    const i32 dmg = toolTreeDamage(activeTool);

    // Match existing notch slot within ~50 deg cone, otherwise occupy second slot
    i32 chosenSlot = -1;
    for (i32 si = 0; si < 2; ++si) {
        if (tree.chopNotches[si].active && glm::dot(tree.chopNotches[si].dirXZ, hitDirXZ) > 0.65f) {
            chosenSlot = si;
            break;
        }
    }
    if (chosenSlot < 0) {
        if (!tree.chopNotches[0].active) {
            chosenSlot = 0;
        } else if (!tree.chopNotches[1].active) {
            chosenSlot = 1;
        } else {
            const f32 d0 = glm::dot(tree.chopNotches[0].dirXZ, hitDirXZ);
            const f32 d1 = glm::dot(tree.chopNotches[1].dirXZ, hitDirXZ);
            chosenSlot = (d0 >= d1) ? 0 : 1;
        }
    }
    auto& slot = tree.chopNotches[chosenSlot];
    if (!slot.active) {
        slot.active = true;
        slot.dirXZ = hitDirXZ;
        slot.heightLocal = hitHeightLocal;
        slot.hits = dmg;
    } else {
        slot.dirXZ = glm::normalize(slot.dirXZ * 0.72f + hitDirXZ * 0.28f);
        slot.heightLocal = slot.heightLocal * 0.65f + hitHeightLocal * 0.35f;
        slot.hits += dmg;
    }

    // Keep primary notch synced to the deepest notch for stump slicing angle
    const auto& primary = (tree.chopNotches[1].active && tree.chopNotches[1].hits > tree.chopNotches[0].hits)
        ? tree.chopNotches[1]
        : tree.chopNotches[0];
    tree.chopDirXZ = primary.dirXZ;
    tree.chopHeightLocal = primary.heightLocal;
    tree.hasChopNotch = true;

    // Rebuild real 3D solid CSG wedge-carved trunk mesh (watertight, zero hollow discard!)
    if (tree.hp > 0) {
        const f32 trunkR = std::max(0.22f, tree.skeleton.trunkColliderRadius);
        const f32 trunkH = std::max(2.4f, tree.skeleton.trunkColliderHeight);
        // Find actual base trunk segment matching branch.depth == 0
        glm::vec3 segStart{0.0f};
        glm::vec3 segEnd{0.0f, trunkH, 0.0f};
        f32 rBot = trunkR * 1.12f;
        f32 rTop = trunkR * 0.94f;
        for (const TreeBranchSegment& br : tree.skeleton.branches) {
            if (br.depth == 0U) {
                segStart = br.start;
                segEnd = br.end;
                rBot = br.radiusStart;
                rTop = br.radiusEnd;
                break;
            }
        }
        const f32 segH = std::max(1.2f, glm::length(segEnd - segStart));
        SliceMesh prism = makeTaperedPrismSliceMesh(rBot, rTop, segH, 4);
        translateSliceMesh(prism, segStart);

        std::vector<WedgeNotch> notches;
        for (const auto& ns : tree.chopNotches) {
            if (!ns.active || ns.hits <= 0) {
                continue;
            }
            const f32 prog = std::clamp(
                static_cast<f32>(ns.hits) / static_cast<f32>(std::max(1, tree.maxHp)),
                0.20f,
                0.92f);
            WedgeNotch wn{};
            wn.dirXZ = ns.dirXZ;
            wn.heightY = ns.heightLocal;
            wn.depth = rBot * (0.28f + 0.62f * prog);
            wn.halfAngleSlope = 0.34f;
            notches.push_back(wn);
        }
        const SliceMesh carved = carveWedgeNotches(prism, rBot, notches, 1U);
        tree.slicedTrunkMesh = renderer_->uploadSlicedMesh(carved);
        tree.hasSlicedTrunk = !tree.slicedTrunkMesh.empty();
    }

    // Spawn small pale wood chip burst right out of the notch
    {
        std::vector<glm::vec3> chips;
        chips.reserve(5);
        for (i32 ci = 0; ci < 5; ++ci) {
            const f32 a = static_cast<f32>(ci) * 1.2566f;
            chips.push_back(bestHitPoint + glm::vec3{
                tree.chopDirXZ.x * 0.18f + std::cos(a) * 0.08f,
                std::sin(a) * 0.08f,
                tree.chopDirXZ.y * 0.18f + std::sin(a) * 0.08f,
            });
        }
        spawnWoodDebrisChips(chips, tree.basePos + glm::vec3{0.0f, tree.chopHeightLocal, 0.0f});
    }

    if (tree.hp <= 0) {
        glm::vec2 dir{tree.basePos.x - rayOrigin.x, tree.basePos.z - rayOrigin.z};
        const f32 len = glm::length(dir);
        const glm::vec2 fallDir = (len > 1e-4f) ? (dir / len) : glm::vec2{1.0f, 0.0f};
        choppedTreeKeys_.insert(tree.key);

        // Real-Time Planar Mesh Slicing: short, sturdy, slightly flared stump seated into slopes
        f32 baseR = std::max(0.22f, tree.skeleton.trunkColliderRadius);
        f32 segH = std::max(2.0f, tree.skeleton.trunkColliderHeight);
        for (const TreeBranchSegment& br : tree.skeleton.branches) {
            if (br.depth == 0U && br.start.y <= 0.6f) {
                baseR = std::max(baseR, br.radiusStart);
                segH = std::max(1.2f, glm::length(br.end - br.start));
                break;
            }
        }
        const f32 rBot = baseR * 1.36f; // Natural root flare at ground line
        const f32 rTop = baseR * 0.98f;
        const f32 stumpH = std::clamp(tree.chopHeightLocal * 0.55f, 0.34f, 0.56f);
        // Extend stump 0.24m below terrain basePos so it never floats on hillsides!
        SliceMesh trunkPrism = makeTaperedPrismSliceMesh(rBot, rTop, segH + 0.24f, 6);
        translateSliceMesh(trunkPrism, glm::vec3{0.0f, -0.24f, 0.0f});
        const f32 tiltRad = 0.26f; // ~15 deg natural diagonal axe cut
        const glm::vec3 cutN = glm::normalize(glm::vec3{
            tree.chopDirXZ.x * std::sin(tiltRad),
            std::cos(tiltRad),
            tree.chopDirXZ.y * std::sin(tiltRad),
        });
        const SliceResult sr = sliceMeshByPlane(trunkPrism, SlicePlane{{0.0f, stumpH, 0.0f}, cutN}, 1U);

        TreeStumpEntity stump{};
        stump.basePos = tree.basePos;
        stump.radius = baseR;
        stump.height = stumpH;
        stump.species = tree.species;
        stump.treeSeed = static_cast<u32>(tree.treeSeed);
        stump.light = tree.light;
        if (sr.didSlice && !sr.below.empty()) {
            stump.slicedMesh = renderer_->uploadSlicedMesh(sr.below);
            stump.hasSlicedMesh = !stump.slicedMesh.empty();
        }
        registry_.emplace<TreeStumpEntity>(registry_.create(), std::move(stump));

        // Spawn physical 6-DOF ragdoll trunk starting right above the cut face!
        const f32 trunkLen = std::max(3.4f, tree.skeleton.trunkColliderHeight * 1.35f);
        const entt::entity logEnt = registry_.create();
        FelledLogEntity fle{};
        fle.log = makeFelledTrunkFromTree(
            tree.basePos + glm::vec3{0.0f, stumpH * 0.92f, 0.0f},
            trunkLen, tree.skeleton.trunkColliderRadius,
            fallDir, std::max(tree.woodYield, 4), tree.species, 1, true);
        fle.log.treeSeed = static_cast<u32>(tree.treeSeed);
        fle.light = tree.light;
        fle.hasCanopy = true;
        fle.canopySkeleton = std::move(tree.skeleton);
        fle.canopyYawRad = tree.yawRad;
        fle.canopyGrowth = tree.growth;
        registry_.emplace<FelledLogEntity>(logEnt, std::move(fle));
        registry_.destroy(hitEntity);
    }
    return true;
}

bool App::tryChopTargetedFelledLog() {
    if (activeLayer_.type != WorldLayerType::Overworld) {
        return false;
    }
    const auto& transform = registry_.get<Transform>(playerEntity_);
    const auto& ctrl = registry_.get<PlayerController>(playerEntity_);
    const glm::vec3 rayOrigin = transform.position;
    const glm::vec3 rayDir = transform.forward();

    f32 bestDist = std::max(ctrl.reachDistance, 5.5f);
    entt::entity hitEnt{entt::null};
    glm::vec3 hitPoint{0.0f};
    for (const auto [e, fle] : registry_.view<FelledLogEntity>().each()) {
        if (const auto hit = raycastFelledLog(rayOrigin, rayDir, bestDist, fle.log)) {
            bestDist = hit->distance;
            hitEnt = e;
            hitPoint = hit->point;
        }
    }
    if (hitEnt == entt::null) {
        return false;
    }

    auto& fle = registry_.get<FelledLogEntity>(hitEnt);
    const ToolType activeTool = world_->isHeightmapMode() ? toolForHotbarSlot(ctrl.hotbarIndex) : ToolType::None;
    fle.log.hp -= toolTreeDamage(activeTool);
    fle.log.shakeTimer = 0.18f;
    // Heavier off-center impulse matching dense timber weight
    const glm::vec3 kick = glm::normalize(glm::vec3{rayDir.x, 0.20f, rayDir.z}) * (1.6f * fle.log.mass * 0.14f);
    applyFelledLogImpulse(fle.log, hitPoint, kick);
    for (int i = 0; i < 4; ++i) {
        const entt::entity dEnt = registry_.create();
        WoodDebris deb{};
        deb.position = hitPoint + glm::vec3{0.0f, 0.15f, 0.0f};
        const f32 ang = static_cast<f32>(i) * 1.57f + static_cast<f32>(elapsedSec_);
        deb.velocity = glm::vec3{std::cos(ang) * 1.8f, 2.6f, std::sin(ang) * 1.8f};
        deb.color = glm::vec3{0.72f, 0.56f, 0.34f};
        deb.maxAgeSec = 0.9f;
        registry_.emplace<WoodDebris>(dEnt, deb);
    }

        if (fle.log.hp > 0 && !fle.hasCanopy) {
            if (!fle.hasCutNotch) {
                const glm::quat invQ = glm::conjugate(fle.log.orientation);
                const glm::vec3 localFrom = invQ * (-rayDir);
                const glm::vec2 dirXZ{localFrom.x, localFrom.z};
                fle.localNotchDirXZ = (glm::length(dirXZ) > 1e-4f) ? glm::normalize(dirXZ) : glm::vec2{1.0f, 0.0f};
                fle.localNotchY = 0.0f; // Center cut notch at exact midpoint of the log
                fle.hasCutNotch = true;
            }
            if (fle.slicedCpu.empty()) {
                SliceMesh base = makeTaperedPrismSliceMesh(fle.log.radius, fle.log.radius * 0.94f, fle.log.length, 4);
                translateSliceMesh(base, glm::vec3{0.0f, -fle.log.length * 0.5f, 0.0f});
                fle.slicedCpu = std::move(base);
            }
            const f32 prog = std::clamp(
                1.0f - static_cast<f32>(fle.log.hp) / static_cast<f32>(std::max(1, fle.log.maxHp)),
                0.20f,
                0.92f);
            const WedgeNotch wn{fle.localNotchDirXZ, fle.localNotchY, fle.log.radius * (0.28f + 0.65f * prog), 0.36f};
            const SliceMesh carved = carveWedgeNotches(fle.slicedCpu, fle.log.radius, {wn}, 1U);
            fle.slicedMesh = renderer_->uploadSlicedMesh(carved);
            fle.hasSlicedMesh = !fle.slicedMesh.empty();
        }
        if (fle.log.hp <= 0) {
        const FelledLog parent = fle.log;
        const LightSample light = fle.light;
        registry_.destroy(hitEnt);

        if (parent.splitsRemaining > 0) {
            const auto children = splitFelledLog(parent);
            // Slice a real tapered log prism with an angled ±19° axe plane for both bucked halves!
            const f32 pLen = std::max(1.0f, parent.length);
            SliceMesh baseLog = makeTaperedPrismSliceMesh(parent.radius, parent.radius * 0.94f, pLen, 4);
            translateSliceMesh(baseLog, glm::vec3{0.0f, -pLen * 0.5f, 0.0f});
            const glm::vec3 sliceN = glm::normalize(glm::vec3{0.32f, 0.95f, 0.0f});
            const SliceResult logSlice = sliceMeshByPlane(baseLog, SlicePlane{{0.0f, 0.0f, 0.0f}, sliceN}, 1U);

            for (std::size_t ci = 0; ci < children.size(); ++ci) {
                const entt::entity ce = registry_.create();
                FelledLogEntity cEnt{};
                cEnt.log = children[ci];
                cEnt.log.treeSeed = parent.treeSeed;
                cEnt.light = light;
                cEnt.hasCanopy = false; // Canopy falls away on first bucking split
                if (logSlice.didSlice) {
                    SliceMesh half = (ci == 0U) ? logSlice.below : logSlice.above;
                    const f32 shiftY = (ci == 0U) ? (pLen * 0.25f) : (-pLen * 0.25f);
                    translateSliceMesh(half, glm::vec3{0.0f, shiftY, 0.0f});
                    cEnt.slicedMesh = renderer_->uploadSlicedMesh(half);
                    cEnt.slicedCpu = std::move(half);
                    cEnt.hasSlicedMesh = !cEnt.slicedMesh.empty();
                }
                registry_.emplace<FelledLogEntity>(ce, std::move(cEnt));
            }
        } else {
            const glm::vec3 mid = 0.5f * (parent.posA + parent.posB);
            const glm::vec3 axis = parent.posB - parent.posA;
            const glm::vec2 dirXZ = (glm::length(glm::vec2{axis.x, axis.z}) > 1e-3f)
                ? glm::normalize(glm::vec2{axis.x, axis.z})
                : glm::vec2{1.0f, 0.0f};
            spawnWoodDrops(
                mid - glm::vec3{dirXZ.x * 0.8f, 0.3f, dirXZ.y * 0.8f},
                dirXZ,
                std::max(2, parent.woodYield * 2),
                parent.species,
                parent.treeSeed,
                true,
                true);
            chat_.addMessage("Split log into Wood Planks! ([F] Pickup)", glm::vec3{0.88f, 0.80f, 0.56f}, elapsedSec_);
        }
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
    const auto& controller = registry_.get<PlayerController>(playerEntity_);
    const auto& camTr = registry_.get<Transform>(playerEntity_);
    const ToolType tool = toolForHotbarSlot(controller.hotbarIndex);
    const BlockId oldBlock = world_->getBlock(targetedHit_->x, targetedHit_->y, targetedHit_->z);
    const glm::vec3 hitWorld = camTr.position + camTr.forward() * targetedHit_->distance;
    const glm::vec3 localHit = glm::clamp(
        hitWorld - glm::vec3{
            static_cast<f32>(targetedHit_->x),
            static_cast<f32>(targetedHit_->y),
            static_cast<f32>(targetedHit_->z),
        },
        glm::vec3{0.0f},
        glm::vec3{1.0f});
    const glm::vec3 hitNormal{
        static_cast<f32>(targetedHit_->nx),
        static_cast<f32>(targetedHit_->ny),
        static_cast<f32>(targetedHit_->nz),
    };
    if (world_->carveVoxelAt(targetedHit_->x, targetedHit_->y, targetedHit_->z, tool, localHit, hitNormal)) {
        const ResourceId dropRes = blockToResource(oldBlock);
        if (dropRes != ResourceId::None) {
            inventory_.addResource(dropRes, 1);
        }
        mapDirty_ = true;
    }
    breakCooldown_ = 0.18f;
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

void App::stepIsoMapPreview(f32 dt) {
    if (!isoMapOpen_ || world_ == nullptr) {
        return;
    }
    // Pan with WASD / Arrow keys while preview is open
    const bool* keys = SDL_GetKeyboardState(nullptr);
    if (keys != nullptr) {
        const f32 panSpeed = isoMapCellStep_ * 18.0f * dt;
        // Screen-aligned isometric pan vectors (+X right = (+1, -1), +Y down = (+1, +1))
        if (keys[SDL_SCANCODE_D] || keys[SDL_SCANCODE_RIGHT]) {
            isoMapCenterX_ += panSpeed;
            isoMapCenterZ_ -= panSpeed;
            isoMapScanRing_ = 0;
        }
        if (keys[SDL_SCANCODE_A] || keys[SDL_SCANCODE_LEFT]) {
            isoMapCenterX_ -= panSpeed;
            isoMapCenterZ_ += panSpeed;
            isoMapScanRing_ = 0;
        }
        if (keys[SDL_SCANCODE_S] || keys[SDL_SCANCODE_DOWN]) {
            isoMapCenterX_ += panSpeed;
            isoMapCenterZ_ += panSpeed;
            isoMapScanRing_ = 0;
        }
        if (keys[SDL_SCANCODE_W] || keys[SDL_SCANCODE_UP]) {
            isoMapCenterX_ -= panSpeed;
            isoMapCenterZ_ -= panSpeed;
            isoMapScanRing_ = 0;
        }
    }

    // Quantize grid coordinates to cellStep so panning & zooming stream continuously into cache!
    const f32 step = std::max(2.0f, isoMapCellStep_);
    const i32 baseGx = static_cast<i32>(std::floor(isoMapCenterX_ / step));
    const i32 baseGz = static_cast<i32>(std::floor(isoMapCenterZ_ / step));
    const i32 stepKey = static_cast<i32>(std::lround(step));
    auto packKey = [&](i32 wxIdx, i32 wzIdx) noexcept -> u64 {
        const u64 s = static_cast<u64>(static_cast<u32>(stepKey)) & 0xFFFFULL;
        const u64 x = static_cast<u64>(static_cast<u32>(wxIdx)) & 0xFFFFFFULL;
        const u64 z = static_cast<u64>(static_cast<u32>(wzIdx)) & 0xFFFFFFULL;
        return (s << 48U) | (x << 24U) | z;
    };

    // Sample up to 160 uncached tiles per frame expanding outward ring-by-ring ("โหลดได้เรื่อยๆ")
    constexpr i32 kBudgetPerFrame = 160;
    i32 generated = 0;
    const i32 rMax = isoMapGridRadius_;
    while (isoMapScanRing_ <= rMax && generated < kBudgetPerFrame) {
        const i32 r = isoMapScanRing_;
        for (i32 d = -r; d <= r && generated < kBudgetPerFrame; ++d) {
            const std::array<std::pair<i32, i32>, 4> ringPts{{
                {d, -r}, {d, r}, {-r, d}, {r, d},
            }};
            for (const auto& [ox, oz] : ringPts) {
                if (r == 0 && (ox != 0 || oz != 0)) {
                    continue;
                }
                const i32 wxIdx = baseGx + ox;
                const i32 wzIdx = baseGz + oz;
                const u64 k = packKey(wxIdx, wzIdx);
                if (!isoMapCache_.contains(k)) {
                    const f32 wx = static_cast<f32>(wxIdx) * step;
                    const f32 wz = static_cast<f32>(wzIdx) * step;
                    isoMapCache_.emplace(k, world_->sampleTerrainSurface(wx, wz));
                    ++generated;
                    if (generated >= kBudgetPerFrame) {
                        break;
                    }
                }
            }
        }
        if (generated < kBudgetPerFrame) {
            ++isoMapScanRing_;
        }
    }

    // Build painter-ordered (gx + gz) draw list from currently cached tiles inside the viewport
    isoMapDrawList_.clear();
    isoMapDrawList_.reserve(static_cast<std::size_t>((rMax * 2 + 1) * (rMax * 2 + 1)));
    i32 loadedCount = 0;
    for (i32 sum = -rMax * 2; sum <= rMax * 2; ++sum) {
        for (i32 gx = -rMax; gx <= rMax; ++gx) {
            const i32 gz = sum - gx;
            if (gz < -rMax || gz > rMax) {
                continue;
            }
            const auto it = isoMapCache_.find(packKey(baseGx + gx, baseGz + gz));
            if (it == isoMapCache_.end()) {
                continue;
            }
            ++loadedCount;
            // Subtle directional NW sun slope shading
            f32 shade = 1.0f;
            const auto itW = isoMapCache_.find(packKey(baseGx + gx - 1, baseGz + gz));
            const auto itN = isoMapCache_.find(packKey(baseGx + gx, baseGz + gz - 1));
            if (itW != isoMapCache_.end() && itN != isoMapCache_.end()) {
                const f32 dx = (it->second.baseHeight - itW->second.baseHeight) / step;
                const f32 dz = (it->second.baseHeight - itN->second.baseHeight) / step;
                shade = std::clamp(1.02f - (dx * 0.45f + dz * 0.45f), 0.62f, 1.24f);
            }
            isoMapDrawList_.push_back(IsoMapTile{
                gx,
                gz,
                it->second.baseHeight,
                shade,
                it->second.biome,
            });
        }
    }
    isoMapLoadedTiles_ = loadedCount;

    // Keep cache bounded if user pans across huge distances
    if (isoMapCache_.size() > 24000U) {
        isoMapCache_.clear();
        isoMapScanRing_ = 0;
    }
}

void App::refreshTopDownMap() {
    constexpr i32 kMapResolution = 192;
    const auto& pos = registry_.get<PlayerController>(playerEntity_).body.position;
    const i32 cx = static_cast<i32>(std::floor(pos.x + mapPanX_));
    const i32 cz = static_cast<i32>(std::floor(pos.z + mapPanZ_));

    const std::unordered_set<u64>* mineFog = nullptr;
    if (activeLayer_.type == WorldLayerType::Mine) {
        if (const auto it = exploredMineCellsByFloor_.find(activeLayer_.floor);
            it != exploredMineCellsByFloor_.end()) {
            mineFog = &it->second;
        }
    }
    world_->buildTopDownMapPixels(cx, cz, kMapResolution, mapBlocksPerPixel_, mapPixels_, mineFog);

    // Optional Debug Ore Heatmap Overlay ([O] to cycle modes on [M] top-down map)
    if (oreHeatmapMode_ > 0 && activeLayer_.type == WorldLayerType::Overworld) {
        static constexpr std::array<ResourceId, 6> kOreFilterOrder = {{
            ResourceId::Coal, ResourceId::CopperOre, ResourceId::TinOre,
            ResourceId::IronOre, ResourceId::SilverOre, ResourceId::GoldOre,
        }};
        const ResourceId onlyOre = (oreHeatmapMode_ >= 2 && oreHeatmapMode_ <= 7)
            ? kOreFilterOrder[static_cast<std::size_t>(oreHeatmapMode_ - 2)]
            : ResourceId::None;

        const auto oreColor = [](ResourceId id) noexcept -> glm::vec3 {
            switch (id) {
                case ResourceId::Coal:      return {0.62f, 0.44f, 0.88f}; // Purple-slate
                case ResourceId::CopperOre: return {1.00f, 0.55f, 0.18f}; // Orange
                case ResourceId::TinOre:    return {0.32f, 0.90f, 0.86f}; // Cyan
                case ResourceId::IronOre:   return {1.00f, 0.30f, 0.36f}; // Red
                case ResourceId::SilverOre: return {0.82f, 0.91f, 1.00f}; // Ice white-blue
                case ResourceId::GoldOre:   return {1.00f, 0.86f, 0.22f}; // Gold yellow
                default:                    return {0.0f, 0.0f, 0.0f};
            }
        };

        const i32 step = std::max(mapBlocksPerPixel_, 1);
        const i32 half = kMapResolution / 2;
        static constexpr std::array<f32, 5> kDepthOffsets = {{2.0f, 6.0f, 12.0f, 20.0f, 30.0f}};

        for (i32 py = 0; py < kMapResolution; ++py) {
            const i32 wz = cz - (py - half) * step;
            for (i32 px = 0; px < kMapResolution; ++px) {
                const i32 wx = cx + (px - half) * step;
                const SurfaceSample surf = world_->sampleTerrainSurface(static_cast<f32>(wx), static_cast<f32>(wz));
                const f32 sy = static_cast<f32>(surf.baseHeight);
                OreSample best{};
                for (f32 depth : kDepthOffsets) {
                    const OreSample s = world_->sampleOreVein(
                        static_cast<f32>(wx),
                        sy - depth,
                        static_cast<f32>(wz),
                        sy,
                        surf.biome);
                    if (s.ore == ResourceId::None) continue;
                    if (onlyOre != ResourceId::None && s.ore != onlyOre) continue;
                    if (s.richness > best.richness) {
                        best = s;
                    }
                }
                const std::size_t idx =
                    (static_cast<std::size_t>(px) +
                     static_cast<std::size_t>(py) * static_cast<std::size_t>(kMapResolution)) * 4U;
                f32 r = static_cast<f32>(mapPixels_[idx + 0U]) * 0.34f;
                f32 g = static_cast<f32>(mapPixels_[idx + 1U]) * 0.34f;
                f32 b = static_cast<f32>(mapPixels_[idx + 2U]) * 0.34f;
                if (best.ore != ResourceId::None && best.richness > 0.0f) {
                    const glm::vec3 oc = oreColor(best.ore) * 255.0f;
                    const f32 alpha = std::clamp(0.45f + best.richness * 0.55f, 0.45f, 1.0f);
                    r = r * (1.0f - alpha) + oc.r * alpha;
                    g = g * (1.0f - alpha) + oc.g * alpha;
                    b = b * (1.0f - alpha) + oc.b * alpha;
                }
                mapPixels_[idx + 0U] = static_cast<u8>(std::clamp(r, 0.0f, 255.0f));
                mapPixels_[idx + 1U] = static_cast<u8>(std::clamp(g, 0.0f, 255.0f));
                mapPixels_[idx + 2U] = static_cast<u8>(std::clamp(b, 0.0f, 255.0f));
            }
        }
    }

    auto drawMapMarker = [&](f32 wx, f32 wz, i32 halfSz, u8 r, u8 g, u8 b) {
        const i32 step = std::max(mapBlocksPerPixel_, 1);
        const i32 half = kMapResolution / 2;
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

    // Draw Cave Map markers (Exit Ladders & Placed Torches)
    if (activeLayer_.type == WorldLayerType::Mine) {
        if (const auto tIt = mineTorchesByFloor_.find(activeLayer_.floor);
            tIt != mineTorchesByFloor_.end()) {
            for (const glm::vec3& tp : tIt->second) {
                drawMapMarker(tp.x, tp.z, 1, 255, 176, 60);
            }
        }
        for (const glm::vec3& ex : mineExitPositions_) {
            drawMapMarker(ex.x, ex.z, 2, 108, 238, 255);
        }
    }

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
    returnCursorHeldItem();
    craftUi_.setOpen(false);
    colonyUi_.setOpen(false);
    storageUi_.close();
    springSettingsUi_.close();
    waterwheelUi_.close();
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

void App::returnCursorHeldItem() {
    if (!cursorHeldItem_.empty()) {
        (void)inventory_.addItem(cursorHeldItem_.item, cursorHeldItem_.count);
        cursorHeldItem_.clear();
            torchCount_ = inventory_.countOf(InventoryItemId::Torch);
            mineShaftCount_ = inventory_.countOf(InventoryItemId::MineShaft);
    }
}

void App::toggleCraftUi() {
    if (screen_ != AppScreen::Playing) {
        return;
    }
    if (craftUi_.isOpen()) {
        returnCursorHeldItem();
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
    // Deterministic cozy timber palette per house position (pillars/beams darker than walls)
    const u32 posHash =
        static_cast<u32>(static_cast<i32>(std::lround(groundPos.x)) * 73856093) ^
        static_cast<u32>(static_cast<i32>(std::lround(groundPos.z)) * 19349663);
    static constexpr std::array<TreeSpecies, 4> kWallSpecies{{
        TreeSpecies::Oak, TreeSpecies::Birch, TreeSpecies::Maple, TreeSpecies::Pine}};
    const TreeSpecies wallSpecies = kWallSpecies[posHash % kWallSpecies.size()];
    const TreeSpecies frameSpecies = (wallSpecies == TreeSpecies::Birch)
        ? TreeSpecies::Oak
        : TreeSpecies::Redwood;

    auto addPiece = [&](const glm::vec3& centerOffset, BuildPieceType type, u8 rotSteps,
                        BuildMaterial mat, TreeSpecies species, u32 seedOff) {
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
        data.material = mat;
        if (mat == BuildMaterial::Wood) {
            data.hasWoodSpecies = true;
            data.woodSpecies = species;
            data.woodTreeSeed = posHash ^ seedOff;
        }
        data.worldCenter = wc;
        data.yawRad = buildPieceYawRad(key);
        data.woodCost = buildPieceWoodCost(type);
        data.stability = 1.0f;
        data.grounded = (type == BuildPieceType::Pillar);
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
    // Proper Valheim / Sons-of-the-Forest timber cottage:
    //   - Stone foundation floor? Keep timber floor framed on 4 corner log Pillars + 4 top Beams
    //   - Front DoorWall, 2 side WindowWalls, solid back Wall
    //   - Real pitched sloped Roof cap!
    addPiece(glm::vec3{0.0f, 0.0f, 0.0f}, BuildPieceType::Floor, 0, BuildMaterial::Wood, wallSpecies, 11U);

    // 4 Corner Log Pillars (grounded structural frame)
    addPiece(glm::vec3{-half, 0.0f, -half}, BuildPieceType::Pillar, 0, BuildMaterial::Wood, frameSpecies, 21U);
    addPiece(glm::vec3{ half, 0.0f, -half}, BuildPieceType::Pillar, 0, BuildMaterial::Wood, frameSpecies, 22U);
    addPiece(glm::vec3{-half, 0.0f,  half}, BuildPieceType::Pillar, 0, BuildMaterial::Wood, frameSpecies, 23U);
    addPiece(glm::vec3{ half, 0.0f,  half}, BuildPieceType::Pillar, 0, BuildMaterial::Wood, frameSpecies, 24U);

    // 4 Top Horizontal Timber Beams tying all 4 corner pillars together
    addPiece(glm::vec3{0.0f, kBuildWallHeight, -half}, BuildPieceType::Beam, 0, BuildMaterial::Wood, frameSpecies, 31U);
    addPiece(glm::vec3{0.0f, kBuildWallHeight,  half}, BuildPieceType::Beam, 0, BuildMaterial::Wood, frameSpecies, 32U);
    addPiece(glm::vec3{-half, kBuildWallHeight, 0.0f}, BuildPieceType::Beam, 3, BuildMaterial::Wood, frameSpecies, 33U);
    addPiece(glm::vec3{ half, kBuildWallHeight, 0.0f}, BuildPieceType::Beam, 3, BuildMaterial::Wood, frameSpecies, 34U);

    // Walls: Front DoorWall (-Z), Back Wall (+Z), Left & Right WindowWalls (±X)
    addPiece(glm::vec3{0.0f, 0.0f, -half}, BuildPieceType::DoorWall,   0, BuildMaterial::Wood, wallSpecies, 41U);
    addPiece(glm::vec3{0.0f, 0.0f,  half}, BuildPieceType::Wall,       0, BuildMaterial::Wood, wallSpecies, 42U);
    addPiece(glm::vec3{-half, 0.0f, 0.0f}, BuildPieceType::WindowWall, 3, BuildMaterial::Wood, wallSpecies, 43U);
    addPiece(glm::vec3{ half, 0.0f, 0.0f}, BuildPieceType::WindowWall, 3, BuildMaterial::Wood, wallSpecies, 44U);

    // Pitched sloped Roof instead of a flat slab!
    addPiece(glm::vec3{0.0f, kBuildWallHeight, 0.0f}, BuildPieceType::Roof, 0, BuildMaterial::Wood, frameSpecies, 51U);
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

void App::tryPlaceWaterwheel() {
    return; // Waterwheel temporarily disabled (will be redesigned later).
    if (!world_ || !world_->isHeightmapMode() || activeLayer_.type != WorldLayerType::Overworld) {
        return;
    }
    if (!terrainHit_.has_value()) {
        return;
    }
    constexpr i32 kWheelWoodCost = 6;
    if (!inventory_.hasResource(ResourceId::Wood, kWheelWoodCost)) {
        chat_.addMessage("Need 6 Wood to place a Waterwheel.", glm::vec3{1.0f, 0.72f, 0.45f}, elapsedSec_);
        return;
    }
    inventory_.consumeResource(ResourceId::Wood, kWheelWoodCost);

    WaterwheelState wh{};
    wh.wheelId = nextWaterwheelId_++;
    wh.worldPos = terrainHit_->point;
    wh.yawRad = static_cast<f32>(buildRotOffset_ & 7U) * 0.78539816f;
    const ChunkCoord c = worldToChunkCoord(wh.worldPos.x, 0.0f, wh.worldPos.z);
    wh.offloaded = !world_->isColumnInActiveWaterWindow(ColumnCoord{c.x, c.z});
    wh.warmupTicksRemaining = 0;
    waterwheels_.push_back(wh);
    placeCooldown_ = 0.28f;

    char buf[128]{};
    std::snprintf(
        buf, sizeof(buf),
        "Placed Waterwheel #%u (-%d Wood). Aim + [E] to inspect | [R] rotate | [Shift+X] remove",
        wh.wheelId, kWheelWoodCost);
    chat_.addMessage(buf, glm::vec3{0.62f, 0.94f, 0.88f}, elapsedSec_);
}

bool App::tryInspectWaterwheel() {
    if (!world_ || !world_->isHeightmapMode() || waterwheels_.empty()) {
        return false;
    }
    const auto& transform = registry_.get<Transform>(playerEntity_);
    const auto& ctrl = registry_.get<PlayerController>(playerEntity_);
    const auto hit = raycastWaterwheels(
        transform.position,
        transform.forward(),
        std::max(ctrl.reachDistance, 8.5f),
        waterwheels_);
    if (!hit.has_value()) {
        return false;
    }
    waterwheelUi_.open(hit->wheelId);
    setMouseCaptured(false);
    return true;
}

bool App::tryRemoveWaterwheel() {
    if (!world_ || !world_->isHeightmapMode() || waterwheels_.empty()) {
        return false;
    }
    const auto& transform = registry_.get<Transform>(playerEntity_);
    const auto& ctrl = registry_.get<PlayerController>(playerEntity_);
    const auto hit = raycastWaterwheels(
        transform.position,
        transform.forward(),
        std::max(ctrl.reachDistance, 8.5f),
        waterwheels_);
    if (!hit.has_value()) {
        return false;
    }
    const u32 removedId = hit->wheelId;
    std::erase_if(waterwheels_, [removedId](const WaterwheelState& wh) {
        return wh.wheelId == removedId;
    });
    if (waterwheelUi_.isOpen() && waterwheelUi_.wheelId() == removedId) {
        waterwheelUi_.close();
        setMouseCaptured(true);
    }
    inventory_.addResource(ResourceId::Wood, 6);
    char buf[96]{};
    std::snprintf(buf, sizeof(buf), "Removed Waterwheel #%u (+6 Wood).", removedId);
    chat_.addMessage(buf, glm::vec3{0.82f, 0.92f, 0.62f}, elapsedSec_);
    return true;
}

void App::updateWaterwheels(f32 dt) {
    if (waterwheels_.empty()) {
        return;
    }
    constexpr f32 kFixedDt = 0.05f; // 20 Hz matching virtual-pipe water solver
    waterwheelAccum_ = std::min(waterwheelAccum_ + dt, 0.25f);
    const WaterwheelParams params{};
    const bool overworldHm = world_ && world_->isHeightmapMode() && activeLayer_.type == WorldLayerType::Overworld;
    while (waterwheelAccum_ >= kFixedDt) {
        waterwheelAccum_ -= kFixedDt;
        for (WaterwheelState& wh : waterwheels_) {
            WaterwheelFlowInput in{};
            if (overworldHm) {
                const ChunkCoord c = worldToChunkCoord(wh.worldPos.x, 0.0f, wh.worldPos.z);
                const ColumnCoord col{c.x, c.z};
                in.inActiveWindow = world_->isColumnInActiveWaterWindow(col);
                if (in.inActiveWindow) {
                    const WaterFlowSample center = world_->sampleWaterFlow(wh.worldPos.x, wh.worldPos.z);
                    const glm::vec2 dir = wh.channelDirXZ();
                    const WaterFlowSample up = world_->sampleWaterFlow(
                        wh.worldPos.x - dir.x * params.sampleOffset,
                        wh.worldPos.z - dir.y * params.sampleOffset);
                    const WaterFlowSample down = world_->sampleWaterFlow(
                        wh.worldPos.x + dir.x * params.sampleOffset,
                        wh.worldPos.z + dir.y * params.sampleOffset);
                    in.waterDepth = center.waterDepth;
                    in.dischargeXZ = center.dischargeXZ;
                    in.surfaceUp = up.loaded ? up.surfaceY : center.surfaceY;
                    in.surfaceDown = down.loaded ? down.surfaceY : center.surfaceY;
                }
            } else {
                in.inActiveWindow = false;
            }
            stepWaterwheel(wh, in, kFixedDt, params);
        }
    }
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
        mineShafts_.clear();
        mineExitPositions_.clear();
        mineTorchesByFloor_.clear();
        persistentMineEditsByFloor_.clear();
        exploredMineCellsByFloor_.clear();
        lastMineFogRevealXZ_ = glm::vec2{1e9f, 1e9f};
        mineShaftCount_ = 0;
        torchCount_ = 8;
        inventory_.clear();
        cursorHeldItem_.clear();
    }
    targetedMineShaft_.reset();
    for (const entt::entity e : registry_.view<TreeEntity>()) {
        registry_.destroy(e);
    }
    for (const entt::entity e : registry_.view<FelledLogEntity>()) {
        registry_.destroy(e);
    }
    for (const entt::entity e : registry_.view<TreeStumpEntity>()) {
        registry_.destroy(e);
    }
    for (const entt::entity e : registry_.view<DroppedItem>()) {
        registry_.destroy(e);
    }
    clearBuildPieces();
    waterwheels_.clear();
    waterwheelUi_.close();
    waterwheelAccum_ = 0.0f;
    for (const entt::entity e : registry_.view<BoulderEntity>()) {
        registry_.destroy(e);
    }
    for (const entt::entity e : registry_.view<BuildBlueprintEntity>()) {
        registry_.destroy(e);
    }
    spawnedTreeColumns_.clear();
    foragedColumns_.clear();
    boulderColumns_.clear();
    brokenBoulderKeys_.clear();
    choppedTreeKeys_.clear();
    pendingTreeRegrowth_.clear();
    targetedHit_.reset();
    targetedDrop_ = entt::null;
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

    syncForageWithWorld();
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
        inventory_.setInfiniteForPrefab();
    } else {
        worldCfg.terrain = config_.world.terrain;
        worldCfg.terrain.preset = TerrainPreset::Realistic;
        worldCfg.terrain.seed = config_.world.seed;
        worldCfg.terrain.minChunkY = config_.world.minChunkY;
        worldCfg.terrain.maxChunkY = config_.world.maxChunkY;
        inventory_.clear();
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
        spawnWildAnimals();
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
        if (world_->isHeightmapMode()) {
            const WaterFlowSample flow = world_->sampleWaterFlow(deb.position.x, deb.position.z);
            if (flow.loaded && flow.waterDepth >= 0.14f && deb.position.y <= flow.surfaceY + 0.05f) {
                const f32 buoyTarget = flow.surfaceY - 0.05f;
                const f32 sub = std::clamp(buoyTarget - deb.position.y, 0.0f, 0.8f);
                deb.velocity.y = std::clamp(deb.velocity.y + (20.0f + sub * 24.0f) * dt, -2.5f, 2.5f);
                const glm::vec2 targetVel = flow.velocityXZ * 0.85f;
                const f32 drag = 1.0f - std::exp(-5.0f * dt);
                deb.velocity.x += (targetVel.x - deb.velocity.x) * drag;
                deb.velocity.z += (targetVel.y - deb.velocity.z) * drag;
            }
        }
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
        if (world_->isHeightmapMode()) {
            const WaterFlowSample flow = world_->sampleWaterFlow(fc.position.x, fc.position.z);
            if (flow.loaded && flow.waterDepth >= 0.14f && fc.position.y <= flow.surfaceY + fc.halfHeight * 0.35f) {
                const f32 buoyTarget = flow.surfaceY - 0.05f;
                const f32 sub = std::clamp(buoyTarget - (fc.position.y - fc.halfHeight * 0.5f), 0.0f, 1.0f);
                fc.velocity.y = std::clamp(fc.velocity.y + (18.0f + sub * 20.0f) * dt, -2.5f, 2.2f);
                const glm::vec2 targetVel = flow.velocityXZ * 0.85f;
                const f32 drag = 1.0f - std::exp(-3.5f * dt);
                fc.velocity.x += (targetVel.x - fc.velocity.x) * drag;
                fc.velocity.z += (targetVel.y - fc.velocity.z) * drag;
            }
        }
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

void App::spawnCarriedLogOnGround(const CarriedLogSlot& slot, const glm::vec3& pos, const glm::vec3& throwDir) {
    const glm::vec2 dirXZ = (glm::length(glm::vec2{throwDir.x, throwDir.z}) > 1e-4f)
        ? glm::normalize(glm::vec2{throwDir.x, throwDir.z})
        : glm::vec2{1.0f, 0.0f};
    FelledLogEntity fle{};
    fle.log = makeFelledTrunkFromTree(
        pos, slot.length, slot.radius, dirXZ, 3, slot.species, 0, false);
    fle.log.treeSeed = slot.treeSeed;
    fle.log.hasCanopy = false;
    fle.hasCanopy = false;
    fle.log.centerPos = pos;
    fle.log.orientation = glm::angleAxis(1.5708f, glm::normalize(glm::vec3{-dirXZ.y, 0.0f, dirXZ.x}));
    fle.log.linearVel = glm::vec3{dirXZ.x * 2.4f, 1.4f, dirXZ.y * 2.4f};
    fle.log.angularVel = glm::vec3{0.0f, 0.5f, 0.0f};
    fle.log.syncEndpoints();
    fle.light = packLight(0, 0, 0, 15);
    SliceMesh base = makeTaperedPrismSliceMesh(slot.radius, slot.radius * 0.94f, slot.length, 4);
    translateSliceMesh(base, glm::vec3{0.0f, -slot.length * 0.5f, 0.0f});
    fle.slicedMesh = renderer_->uploadSlicedMesh(base);
    fle.slicedCpu = std::move(base);
    fle.hasSlicedMesh = !fle.slicedMesh.empty();
    registry_.emplace<FelledLogEntity>(registry_.create(), std::move(fle));
}

bool App::tryPickupTargetedLog() {
    if (activeLayer_.type != WorldLayerType::Overworld) {
        return false;
    }
    auto& ctrl = registry_.get<PlayerController>(playerEntity_);
    if (ctrl.carriedLogCount >= static_cast<i32>(ctrl.carriedLogs.size())) {
        return false;
    }
    const auto& transform = registry_.get<Transform>(playerEntity_);
    const glm::vec3 rayOrigin = transform.position;
    const glm::vec3 rayDir = transform.forward();

    f32 bestDist = 5.6f;
    entt::entity bestEnt{entt::null};
    for (const auto [e, fle] : registry_.view<FelledLogEntity>().each()) {
        if (fle.hasCanopy || fle.log.hasCanopy) {
            continue; // Only bucked logs (without canopy) can be carried on shoulder!
        }
        if (const auto hit = raycastFelledLog(rayOrigin, rayDir, bestDist, fle.log)) {
            bestDist = hit->distance;
            bestEnt = e;
        }
    }
    if (bestEnt == entt::null) {
        return false;
    }
    const auto& fle = registry_.get<FelledLogEntity>(bestEnt);
    CarriedLogSlot slot{};
    slot.species = fle.log.species;
    slot.treeSeed = fle.log.treeSeed;
    slot.radius = fle.log.radius;
    slot.length = std::clamp(fle.log.length, 1.4f, 2.5f);
    ctrl.carriedLogs[static_cast<std::size_t>(ctrl.carriedLogCount++)] = slot;
    registry_.destroy(bestEnt);

    char buf[96]{};
    std::snprintf(buf, sizeof(buf), "Carrying Log (%d/1) | [B] Build Pillar/Beam | [G] Drop", ctrl.carriedLogCount);
    chat_.addMessage(buf, glm::vec3{0.82f, 0.94f, 0.62f}, elapsedSec_);
    return true;
}

bool App::tryDropCarriedLog() {
    auto& ctrl = registry_.get<PlayerController>(playerEntity_);
    if (ctrl.carriedLogCount <= 0) {
        return false;
    }
    const auto& transform = registry_.get<Transform>(playerEntity_);
    const glm::vec3 rayOrigin = transform.position;
    const glm::vec3 rayDir = transform.forward();
    const CarriedLogSlot slot = ctrl.carriedLogs[static_cast<std::size_t>(--ctrl.carriedLogCount)];
    const f32 rad = 0.1875f; // Canonical 0.375m log diameter
    const f32 diam = rad * 2.0f;

    // 1. Raycast existing resting FelledLogs for crisp snap-stacking!
    f32 bestLogDist = 6.5f;
    entt::entity snapLogEnt = entt::null;
    glm::vec3 snapHitPt{0.0f};
    for (const auto [e, fle] : registry_.view<const FelledLogEntity>().each()) {
        if (fle.log.splitsRemaining > 0) continue; // Only snap onto bucked logs
        if (const auto hit = raycastFelledLog(rayOrigin, rayDir, bestLogDist, fle.log)) {
            bestLogDist = hit->distance;
            snapLogEnt = e;
            snapHitPt = hit->point;
        }
    }

    // 2. Raycast terrain fallback
    glm::vec3 groundPos = transform.position + transform.forwardXZ() * 1.85f;
    if (const auto h = world_->sampleHeightmapY(groundPos.x, groundPos.z); h.has_value()) {
        groundPos.y = *h + rad;
    }
    for (f32 t = 1.0f; t <= 6.5f; t += 0.25f) {
        const glm::vec3 p = rayOrigin + rayDir * t;
        if (const auto h = world_->sampleHeightmapY(p.x, p.z); h.has_value() && p.y <= *h) {
            groundPos = glm::vec3{p.x, *h + rad, p.z};
            break;
        }
    }

    glm::vec3 placePos = groundPos;
    // 2. Raycast terrain fallback (rotates in 45-deg steps via [R]!)
    const f32 yawBase = std::atan2(transform.forwardXZ().x, transform.forwardXZ().z) + 1.57079633f;
    const f32 yawStep = static_cast<f32>(buildRotOffset_ & 7U) * 0.78539816f; // pi/4 = 45 deg
    glm::quat placeOrient = glm::angleAxis(yawBase + yawStep, glm::vec3{0.0f, 1.0f, 0.0f}) *
                            glm::angleAxis(1.57079633f, glm::vec3{1.0f, 0.0f, 0.0f});
    bool snapped = false;

    if (snapLogEnt != entt::null) {
        const auto& base = registry_.get<const FelledLogEntity>(snapLogEnt).log;
        glm::vec3 axis = base.posB - base.posA;
        if (glm::length(axis) > 1e-4f) {
            axis = glm::normalize(axis);
        } else {
            axis = glm::vec3{1.0f, 0.0f, 0.0f};
        }
        glm::vec3 sideXZ = glm::cross(axis, glm::vec3{0.0f, 1.0f, 0.0f});
        sideXZ.y = 0.0f;
        if (glm::length(sideXZ) > 1e-4f) {
            sideXZ = glm::normalize(sideXZ);
        } else {
            sideXZ = glm::vec3{0.0f, 0.0f, 1.0f};
        }

        const f32 relY = snapHitPt.y - base.centerPos.y;
        const f32 relSide = glm::dot(snapHitPt - base.centerPos, sideXZ);
        if (relY > rad * 0.35f) {
            // Stack neatly ON TOP of the aimed log!
            placePos = base.centerPos + glm::vec3{0.0f, diam + 0.01f, 0.0f};
        } else {
            // Snap cleanly SIDE-BY-SIDE parallel to the aimed log!
            const f32 sign = (relSide >= 0.0f) ? 1.0f : -1.0f;
            placePos = base.centerPos + sideXZ * (sign * (diam + 0.015f));
            if (const auto h = world_->sampleHeightmapY(placePos.x, placePos.z); h.has_value()) {
                placePos.y = std::max(placePos.y, *h + rad);
            }
        }
        placeOrient = base.orientation;
        snapped = true;
    }

    // Spawn gently with ZERO bounce/spin so stacked log piles stay rock-solid!
    const entt::entity e = registry_.create();
    FelledLogEntity fle{};
    fle.log.centerPos = placePos;
    fle.log.orientation = placeOrient;
    fle.log.linearVel = glm::vec3{0.0f};
    fle.log.angularVel = glm::vec3{0.0f};
    fle.log.length = std::clamp(slot.length, 2.80f, 3.20f);
    fle.log.radius = rad;
    fle.log.crownRadius = rad;
    fle.log.mass = 18.0f;
    fle.log.hasCanopy = false;
    fle.log.maxHp = 6;
    fle.log.hp = 6;
    fle.log.splitsRemaining = 0;
    fle.log.woodYield = 2;
    fle.log.species = slot.species;
    fle.log.treeSeed = slot.treeSeed;
    fle.log.syncEndpoints();
    fle.light = packLight(0, 0, 0, 15);
    fle.hasCanopy = false;
    SliceMesh basePrism = makeTaperedPrismSliceMesh(rad, rad * 0.98f, fle.log.length, 4);
    translateSliceMesh(basePrism, glm::vec3{0.0f, -fle.log.length * 0.5f, 0.0f});
    fle.slicedMesh = renderer_->uploadSlicedMesh(basePrism);
    fle.slicedCpu = std::move(basePrism);
    fle.hasSlicedMesh = !fle.slicedMesh.empty();
    registry_.emplace<FelledLogEntity>(e, std::move(fle));

    chat_.addMessage(
        snapped ? "Stacked log cleanly!" : "Placed log on ground.",
        glm::vec3{0.82f, 0.94f, 0.62f},
        elapsedSec_);
    return true;
}

std::optional<entt::entity> App::raycastBlueprints(const glm::vec3& origin, const glm::vec3& rawDir, f32 maxDist) const noexcept {
    const f32 len = glm::length(rawDir);
    if (len < 1e-6f) {
        return std::nullopt;
    }
    const glm::vec3 dir = rawDir / len;
    f32 bestT = maxDist;
    std::optional<entt::entity> bestEnt;
    for (const auto [e, bp] : registry_.view<const BuildBlueprintEntity>().each()) {
        const f32 half = (bp.key.type == BuildPieceType::Pillar) ? 0.35f : (kBuildGridSize * 0.5f);
        const f32 hMax = (bp.key.type == BuildPieceType::Floor) ? (kBuildThickness + 0.35f) : kBuildWallHeight;
        glm::vec3 bMin = bp.worldCenter + glm::vec3{-half, 0.0f, -half};
        glm::vec3 bMax = bp.worldCenter + glm::vec3{ half, hMax,  half};
        if (isWallLikePiece(bp.key.type)) {
            const f32 ex = (bp.key.rot == 3U) ? 0.30f : half;
            const f32 ez = (bp.key.rot == 3U) ? half : 0.30f;
            bMin = bp.worldCenter + glm::vec3{-ex, 0.0f, -ez};
            bMax = bp.worldCenter + glm::vec3{ ex, hMax,  ez};
        }
        f32 tMin = 0.0f;
        f32 tMax = bestT;
        bool hit = true;
        for (int a = 0; a < 3; ++a) {
            if (std::abs(dir[a]) < 1e-6f) {
                if (origin[a] < bMin[a] || origin[a] > bMax[a]) { hit = false; break; }
            } else {
                const f32 inv = 1.0f / dir[a];
                f32 t0 = (bMin[a] - origin[a]) * inv;
                f32 t1 = (bMax[a] - origin[a]) * inv;
                if (t0 > t1) std::swap(t0, t1);
                tMin = std::max(tMin, t0);
                tMax = std::min(tMax, t1);
                if (tMin > tMax) { hit = false; break; }
            }
        }
        if (hit && tMin >= 0.0f && tMin < bestT) {
            bestT = tMin;
            bestEnt = e;
        }
    }
    return bestEnt;
}

bool App::tryDepositIntoTargetedBlueprint() {
    if (!world_->isHeightmapMode()) {
        return false;
    }
    const auto& transform = registry_.get<Transform>(playerEntity_);
    auto& ctrl = registry_.get<PlayerController>(playerEntity_);
    const auto hitEntOpt = raycastBlueprints(transform.position, transform.forward(), 7.5f);
    if (!hitEntOpt.has_value()) {
        return false;
    }
    auto& bp = registry_.get<BuildBlueprintEntity>(*hitEntOpt);
    if (bp.material == BuildMaterial::Wood) {
        if (ctrl.carriedLogCount <= 0) {
            chat_.addMessage("Carry a log ([F] on a cut log) to build this blueprint!", glm::vec3{1.0f, 0.72f, 0.42f}, elapsedSec_);
            return true;
        }
        const CarriedLogSlot used = ctrl.carriedLogs[static_cast<std::size_t>(--ctrl.carriedLogCount)];
        bp.depositedLogs.push_back(used);
        bp.hasWoodSpecies = true;
        bp.woodSpecies = used.species;
        bp.woodTreeSeed = used.treeSeed;
    } else {
        const ResourceId res = buildMaterialToResource(bp.material);
        if (!inventory_.consumeResource(res, 1)) {
            char buf[64]{};
            std::snprintf(buf, sizeof(buf), "Need 1 %s to build!", resourceName(res));
            chat_.addMessage(buf, glm::vec3{1.0f, 0.62f, 0.42f}, elapsedSec_);
            return true;
        }
    }
    bp.filledCount += 1;

    if (bp.filledCount >= bp.requiredCount) {
        // Promote Blueprint -> real solid BuildPieceEntity!
        BuildPieceData piece{};
        piece.key = bp.key;
        piece.material = bp.material;
        piece.hasWoodSpecies = bp.hasWoodSpecies;
        piece.woodSpecies = bp.woodSpecies;
        piece.woodTreeSeed = bp.woodTreeSeed;
        piece.worldCenter = bp.worldCenter;
        piece.yawRad = bp.yawRad;
        piece.woodCost = bp.requiredCount;
        piece.stability = bp.stability;
        piece.volume = makeBuildPieceVolume(piece.key.type);
        const BuildPieceMeshData cpuMesh = buildPieceVolumeMesh(piece.volume);
        BuildPieceGpuMesh gpuMesh = renderer_->uploadBuildPieceMesh(cpuMesh);
        const entt::entity e = registry_.create();
        registry_.emplace<BuildPieceEntity>(e, BuildPieceEntity{piece, std::move(gpuMesh)});
        buildPieces_.emplace(piece.key, std::move(piece));
        buildPieceEntities_.emplace(bp.key, e);
        registry_.destroy(*hitEntOpt);
        world_->notifyWaterBarrierChanged();
        if (bp.material == BuildMaterial::Wood && bp.hasWoodSpecies) {
            char buf[80]{};
            std::snprintf(buf, sizeof(buf), "%s structure completed!", treeSpeciesName(bp.woodSpecies));
            chat_.addMessage(buf, glm::vec3{0.55f, 0.94f, 0.62f}, elapsedSec_);
        } else {
            chat_.addMessage("Structure completed!", glm::vec3{0.55f, 0.94f, 0.62f}, elapsedSec_);
        }
    } else {
        char buf[96]{};
        std::snprintf(buf, sizeof(buf), "Blueprint: %d/%d %s",
                      bp.filledCount, bp.requiredCount,
                      (bp.material == BuildMaterial::Wood)
                          ? (bp.hasWoodSpecies ? treeSpeciesName(bp.woodSpecies) : "Logs")
                          : buildMaterialName(bp.material));
        chat_.addMessage(buf, glm::vec3{0.78f, 0.90f, 1.0f}, elapsedSec_);
    }
    return true;
}

bool App::tryRemoveTargetedBlueprint() {
    const auto& transform = registry_.get<Transform>(playerEntity_);
    const auto hitEntOpt = raycastBlueprints(transform.position, transform.forward(), 10.0f);
    if (!hitEntOpt.has_value()) {
        return false;
    }
    const auto bp = registry_.get<BuildBlueprintEntity>(*hitEntOpt);
    if (bp.filledCount > 0) {
        if (bp.material == BuildMaterial::Wood) {
            for (i32 i = 0; i < bp.filledCount; ++i) {
                CarriedLogSlot slot{};
                if (static_cast<std::size_t>(i) < bp.depositedLogs.size()) {
                    slot = bp.depositedLogs[static_cast<std::size_t>(i)];
                } else {
                    slot.species = bp.hasWoodSpecies ? bp.woodSpecies : TreeSpecies::Oak;
                    slot.treeSeed = bp.woodTreeSeed;
                    slot.radius = 0.24f;
                    slot.length = 1.9f;
                }
                const f32 ang = static_cast<f32>(i) * 1.57f;
                spawnCarriedLogOnGround(
                    slot,
                    bp.worldCenter + glm::vec3{std::cos(ang) * 0.45f, 0.6f + static_cast<f32>(i) * 0.35f, std::sin(ang) * 0.45f},
                    glm::vec3{std::cos(ang), 0.0f, std::sin(ang)});
            }
        } else {
            inventory_.addResource(buildMaterialToResource(bp.material), bp.filledCount);
        }
    }
    registry_.destroy(*hitEntOpt);
    chat_.addMessage("Blueprint removed.", glm::vec3{0.82f, 0.84f, 0.88f}, elapsedSec_);
    return true;
}

void App::tryPlaceBuildPiece() {
    if (!world_->isHeightmapMode() || !buildMode_ || !buildPreview_.has_value()) {
        return;
    }
    if (!buildPreview_->valid) {
        if (buildPreview_->rejectReason != nullptr) {
            chat_.addMessage(
                std::string("Cannot place: ") + buildPreview_->rejectReason,
                glm::vec3{1.0f, 0.56f, 0.42f},
                elapsedSec_);
        }
        return;
    }

    auto& ctrl = registry_.get<PlayerController>(playerEntity_);
    BuildPieceData piece = buildPreview_->piece;
    const bool logFrame = isLogFramePiece(piece.key.type);

    if (logFrame && (ctrl.carriedLogCount > 0 || activeBuildMaterial_ == BuildMaterial::Wood)) {
        if (ctrl.carriedLogCount <= 0) {
            chat_.addMessage("Carry a log ([F] on a cut log) to place Pillar/Beam!", glm::vec3{1.0f, 0.72f, 0.42f}, elapsedSec_);
            return;
        }
        const CarriedLogSlot used = ctrl.carriedLogs[static_cast<std::size_t>(--ctrl.carriedLogCount)];
        piece.material = BuildMaterial::Wood;
        piece.hasWoodSpecies = true;
        piece.woodSpecies = used.species;
        piece.woodTreeSeed = used.treeSeed;
        piece.woodCost = 1;
    } else if (activeBuildMaterial_ == BuildMaterial::Wood) {
        const i32 cost = buildPieceWoodCost(piece.key.type);
        if (!inventory_.consumeResource(ResourceId::WoodPlank, cost)) {
            char buf[96]{};
            std::snprintf(buf, sizeof(buf), "Need %d Wood Plank(s) (Have %d) — chop a cut log again!",
                          cost, inventory_.getResource(ResourceId::WoodPlank));
            chat_.addMessage(buf, glm::vec3{1.0f, 0.64f, 0.42f}, elapsedSec_);
            return;
        }
        piece.material = BuildMaterial::Wood;
        piece.woodCost = cost;
        if (hasLastPlankSpecies_) {
            piece.hasWoodSpecies = true;
            piece.woodSpecies = lastPlankSpecies_;
            piece.woodTreeSeed = lastPlankSeed_;
        }
    } else {
        const ResourceId res = buildMaterialToResource(activeBuildMaterial_);
        const i32 cost = buildPieceWoodCost(piece.key.type);
        if (!inventory_.consumeResource(res, cost)) {
            char buf[80]{};
            std::snprintf(buf, sizeof(buf), "Need %d %s (Have %d)!",
                          cost, resourceName(res), inventory_.getResource(res));
            chat_.addMessage(buf, glm::vec3{1.0f, 0.64f, 0.42f}, elapsedSec_);
            return;
        }
        piece.material = activeBuildMaterial_;
        piece.woodCost = cost;
    }

    piece.volume = makeBuildPieceVolume(piece.key.type);
    const BuildPieceMeshData cpuMesh = buildPieceVolumeMesh(piece.volume);
    BuildPieceGpuMesh gpuMesh = renderer_->uploadBuildPieceMesh(cpuMesh);
    const BuildCellKey key = piece.key;
    const entt::entity e = registry_.create();
    registry_.emplace<BuildPieceEntity>(e, BuildPieceEntity{piece, std::move(gpuMesh)});
    buildPieces_.emplace(key, std::move(piece));
    buildPieceEntities_.emplace(key, e);
    world_->notifyWaterBarrierChanged();

    char buf[96]{};
    if (buildPieces_.at(key).material == BuildMaterial::Wood && buildPieces_.at(key).hasWoodSpecies) {
        std::snprintf(buf, sizeof(buf), "Placed %s %s!",
                      treeSpeciesName(buildPieces_.at(key).woodSpecies),
                      buildPieceName(key.type, BuildMaterial::Wood));
    } else {
        std::snprintf(buf, sizeof(buf), "Placed %s!",
                      buildPieceName(key.type, buildPieces_.at(key).material));
    }
    chat_.addMessage(buf, glm::vec3{0.55f, 0.94f, 0.62f}, elapsedSec_);
    placeCooldown_ = 0.22f;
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
        inventory_.addResource(resId, amt);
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
            refundSummary.c_str(), inventory_.getResource(primaryRes));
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
    if (activeLayer_.type == WorldLayerType::Mine && world_ && world_->isDualHeightmapMode()) {
        persistentMineEditsByFloor_[activeLayer_.floor] = world_->mineCellEdits();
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
    for (const entt::entity e : registry_.view<FelledLogEntity>()) {
        registry_.destroy(e);
    }
    for (const entt::entity e : registry_.view<TreeStumpEntity>()) {
        registry_.destroy(e);
    }
    for (const entt::entity e : registry_.view<DroppedItem>()) {
        registry_.destroy(e);
    }
    clearBuildPieces();
    waterwheels_.clear();
    waterwheelUi_.close();
    waterwheelAccum_ = 0.0f;
    for (const entt::entity e : registry_.view<BoulderEntity>()) {
        registry_.destroy(e);
    }
    for (const entt::entity e : registry_.view<BuildBlueprintEntity>()) {
        registry_.destroy(e);
    }
    spawnedTreeColumns_.clear();
    foragedColumns_.clear();
    boulderColumns_.clear();
    brokenBoulderKeys_.clear();
    choppedTreeKeys_.clear();
    pendingTreeRegrowth_.clear();
    targetedHit_.reset();
    targetedDrop_ = entt::null;
    terrainHit_.reset();
    targetedCrate_.reset();

    // Spin up fresh World for the target layer (Overworld or Mine)
    world_ = std::make_unique<World>(layerCfg);
    if (targetLayer.type == WorldLayerType::Mine) {
        if (const auto it = persistentMineEditsByFloor_.find(targetLayer.floor);
            it != persistentMineEditsByFloor_.end()) {
            world_->importMineCellEdits(it->second);
        }
        mineExitPositions_.clear();
        mineExitPositions_.reserve(mineShafts_.size());
        for (const glm::vec3& sp : mineShafts_) {
            world_->ensureMineShaftChamber(sp.x, sp.z, 6.5f);
            mineExitPositions_.push_back(glm::vec3{sp.x, kMineBaseFloorY, sp.z});
        }
        persistentMineEditsByFloor_[targetLayer.floor] = world_->mineCellEdits();
        lastMineFogRevealXZ_ = glm::vec2{1e9f, 1e9f};
        revealMineFogAround(spawnPos.x, spawnPos.z, 14.0f);
    }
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
        const MineBiome biome = mineBiomeForFloor(targetLayer.floor);
        char buf[160]{};
        std::snprintf(
            buf,
            sizeof(buf),
            "Entered Underground Layer %d (%s). LMB: Dig | [8]: Torch | [M]: Cave Map | [E] at Ladder to exit.",
            targetLayer.floor,
            mineBiomeName(biome));
        chat_.addMessage(buf, glm::vec3{1.0f, 0.85f, 0.40f}, elapsedSec_);
    } else {
        chat_.addMessage(
            "Returned to Overworld.",
            glm::vec3{0.55f, 0.95f, 0.65f},
            elapsedSec_);
    }
}

void App::tryPlaceMineShaft() {
    if (!world_ || !world_->isHeightmapMode() || activeLayer_.type != WorldLayerType::Overworld) {
        return;
    }
    if (!terrainHit_.has_value()) {
        return;
    }
    if (mineShaftCount_ <= 0) {
        chat_.addMessage(
            "No Mine Shaft! Open [C] to craft one (8 Stone).",
            glm::vec3{1.0f, 0.72f, 0.45f}, elapsedSec_);
        return;
    }
    --mineShaftCount_;
    mineShafts_.push_back(terrainHit_->point);
    placeCooldown_ = 0.28f;
    chat_.addMessage(
        "Placed Mine Shaft! Aim + [E] to enter Mine | [Shift+X] pick up",
        glm::vec3{0.62f, 0.94f, 0.88f}, elapsedSec_);
}

bool App::tryRemoveMineShaft() {
    if (!world_ || !world_->isHeightmapMode() || !targetedMineShaft_.has_value()) {
        return false;
    }
    const std::size_t idx = *targetedMineShaft_;
    if (idx >= mineShafts_.size()) {
        targetedMineShaft_.reset();
        return false;
    }
    mineShafts_.erase(mineShafts_.begin() + static_cast<std::ptrdiff_t>(idx));
    targetedMineShaft_.reset();
    ++mineShaftCount_;
    chat_.addMessage("Picked up Mine Shaft (+1).", glm::vec3{0.82f, 0.92f, 0.62f}, elapsedSec_);
    return true;
}

void App::updateTargetedMineShaft() {
    targetedMineShaft_.reset();
    if (!world_) {
        return;
    }
    const auto& cam = registry_.get<Transform>(playerEntity_);
    const glm::vec3 rayOrigin = cam.position;
    const glm::vec3 rayDir = glm::normalize(cam.forward());

    if (world_->isHeightmapMode() && activeLayer_.type == WorldLayerType::Overworld && !mineShafts_.empty()) {
        f32 bestDist = 6.5f;
        for (std::size_t i = 0; i < mineShafts_.size(); ++i) {
            const glm::vec3 center = mineShafts_[i] + glm::vec3{0.0f, 0.55f, 0.0f};
            const glm::vec3 oc = center - rayOrigin;
            const f32 proj = glm::dot(oc, rayDir);
            if (proj > 0.0f && proj < bestDist) {
                const f32 perpSq = glm::dot(oc, oc) - proj * proj;
                if (perpSq <= 1.25f * 1.25f) {
                    bestDist = proj;
                    targetedMineShaft_ = i;
                }
            }
        }
    } else if (world_->isDualHeightmapMode() && activeLayer_.type == WorldLayerType::Mine && !mineExitPositions_.empty()) {
        f32 bestDist = 7.0f;
        for (std::size_t i = 0; i < mineExitPositions_.size(); ++i) {
            if (const auto fy = world_->sampleMineFloorY(mineExitPositions_[i].x, mineExitPositions_[i].z); fy.has_value()) {
                mineExitPositions_[i].y = *fy;
            }
            const glm::vec3 center = mineExitPositions_[i] + glm::vec3{0.0f, 1.55f, 0.0f};
            const glm::vec3 oc = center - rayOrigin;
            const f32 proj = glm::dot(oc, rayDir);
            if (proj > 0.0f && proj < bestDist) {
                const f32 perpSq = glm::dot(oc, oc) - proj * proj;
                if (perpSq <= 1.35f * 1.35f) {
                    bestDist = proj;
                    targetedMineShaft_ = i;
                }
            }
        }
    }
}

void App::tryPlaceTorch() {
    if (!world_ || !world_->isDualHeightmapMode()) {
        return;
    }
    if (torchCount_ <= 0) {
        chat_.addMessage("No Torches! Open [C] to craft Torch x4 (1 Wood).",
                         glm::vec3{1.0f, 0.72f, 0.45f}, elapsedSec_);
        return;
    }
    const auto& cam = registry_.get<Transform>(playerEntity_);
    const glm::vec3 fwd = glm::normalize(cam.forward());
    glm::vec3 placePos = cam.position + fwd * 2.4f;
    for (f32 d = 1.2f; d <= 4.2f; d += 0.35f) {
        const glm::vec3 p = cam.position + fwd * d;
        const auto fy = world_->sampleMineFloorY(p.x, p.z);
        const auto cy = world_->sampleMineCeilingY(p.x, p.z);
        if (!fy.has_value() || !cy.has_value()) break;
        if ((*cy - *fy) <= kMineClearanceThreshold + 0.25f) {
            break;
        }
        placePos = glm::vec3{p.x, *fy, p.z};
    }
    if (const auto fy = world_->sampleMineFloorY(placePos.x, placePos.z); fy.has_value()) {
        placePos.y = *fy;
    } else {
        placePos.y = kMineBaseFloorY;
    }
    --torchCount_;
    mineTorchesByFloor_[activeLayer_.floor].push_back(placePos);
    revealMineFogAround(placePos.x, placePos.z, 11.0f);
    mapDirty_ = true;
    placeCooldown_ = 0.22f;
}

void App::revealMineFogAround(f32 wx, f32 wz, f32 radius) {
    if (activeLayer_.type != WorldLayerType::Mine || radius <= 0.5f) {
        return;
    }
    auto& explored = exploredMineCellsByFloor_[activeLayer_.floor];
    const i32 minQx = static_cast<i32>(std::floor((wx - radius) * 0.5f));
    const i32 maxQx = static_cast<i32>(std::ceil((wx + radius) * 0.5f));
    const i32 minQz = static_cast<i32>(std::floor((wz - radius) * 0.5f));
    const i32 maxQz = static_cast<i32>(std::ceil((wz + radius) * 0.5f));
    const f32 rSq = radius * radius;
    for (i32 qz = minQz; qz <= maxQz; ++qz) {
        const f32 dz = (static_cast<f32>(qz) * 2.0f + 1.0f) - wz;
        for (i32 qx = minQx; qx <= maxQx; ++qx) {
            const f32 dx = (static_cast<f32>(qx) * 2.0f + 1.0f) - wx;
            if (dx * dx + dz * dz <= rSq) {
                const u64 key = (static_cast<u64>(static_cast<u32>(qx)) << 32) |
                                static_cast<u64>(static_cast<u32>(qz));
                explored.insert(key);
            }
        }
    }
}

bool App::tryRemoveTorch() {
    if (!world_ || !world_->isDualHeightmapMode()) {
        return false;
    }
    auto tIt = mineTorchesByFloor_.find(activeLayer_.floor);
    if (tIt == mineTorchesByFloor_.end() || tIt->second.empty()) {
        return false;
    }
    auto& floorTorches = tIt->second;
    const auto& cam = registry_.get<Transform>(playerEntity_);
    const glm::vec3 rayOrigin = cam.position;
    const glm::vec3 rayDir = glm::normalize(cam.forward());
    f32 bestDist = 5.5f;
    std::optional<std::size_t> bestIdx;
    for (std::size_t i = 0; i < floorTorches.size(); ++i) {
        const glm::vec3 center = floorTorches[i] + glm::vec3{0.0f, 0.55f, 0.0f};
        const glm::vec3 oc = center - rayOrigin;
        const f32 proj = glm::dot(oc, rayDir);
        if (proj > 0.0f && proj < bestDist) {
            const f32 perpSq = glm::dot(oc, oc) - proj * proj;
            if (perpSq <= 0.75f * 0.75f) {
                bestDist = proj;
                bestIdx = i;
            }
        }
    }
    if (!bestIdx.has_value()) {
        return false;
    }
    floorTorches.erase(floorTorches.begin() + static_cast<std::ptrdiff_t>(*bestIdx));
    ++torchCount_;
    mapDirty_ = true;
    chat_.addMessage("Picked up Torch (+1).", glm::vec3{0.96f, 0.84f, 0.55f}, elapsedSec_);
    return true;
}

void App::tryMineCavernWall() {
    if (!world_ || !world_->isDualHeightmapMode()) {
        return;
    }
    const auto& cam = registry_.get<Transform>(playerEntity_);
    const glm::vec3 fwd = glm::normalize(cam.forward());
    glm::vec3 hitPos = cam.position + fwd * 2.8f;
    for (f32 d = 1.0f; d <= 4.4f; d += 0.35f) {
        const glm::vec3 p = cam.position + fwd * d;
        const auto fy = world_->sampleMineFloorY(p.x, p.z);
        const auto cy = world_->sampleMineCeilingY(p.x, p.z);
        if (fy.has_value() && cy.has_value() && (*cy - *fy) <= kMineClearanceThreshold + 0.15f) {
            hitPos = p;
            break;
        }
    }
    const World::MineCarveResult res =
        world_->carveMineDualHeightmap(hitPos.x, hitPos.z, 1.85f, 1U, registry_, *renderer_);
    breakCooldown_ = 0.24f;
    if (!res.hitWall) {
        return;
    }
    if (!res.brokeThrough) {
        return;
    }
    mapDirty_ = true;
    const f32 dropY = world_->sampleMineFloorY(hitPos.x, hitPos.z).value_or(kMineBaseFloorY) + 0.55f;
    BlockId dropBlock = BlockId::Stone;
    if (res.brokenOreType == 1U) {
        dropBlock = BlockId::OreCopper;
    } else if (res.brokenOreType == 2U) {
        dropBlock = BlockId::OreIron;
    } else if (res.brokenOreType == 3U) {
        inventory_.addResource(ResourceId::GoldOre, 1);
        chat_.addMessage("+1 Gold Ore (Crystal Vein)!", glm::vec3{0.42f, 0.96f, 1.00f}, elapsedSec_);
    }

    const entt::entity e = registry_.create();
    DroppedItem drop{};
    drop.block = dropBlock;
    drop.amount = 1;
    drop.position = glm::vec3{hitPos.x, dropY, hitPos.z};
    drop.velocity = glm::vec3{-fwd.x * 1.4f, 2.4f, -fwd.z * 1.4f};
    drop.yawRad = static_cast<f32>(elapsedSec_);
    drop.angularVel = glm::vec3{2.2f, 2.6f, 1.8f};
    drop.halfHeight = 0.16f;
    drop.light = packLight(0, 0, 0, 15);
    registry_.emplace<DroppedItem>(e, drop);
}

void App::tryInteractTargetedBlock() {
    // Always prioritize inspecting placed Waterwheels and opening Storage Crates before Mine entry!
    if (tryInspectWaterwheel()) {
        return;
    }
    if (targetedCrate_.has_value() && colony_.findCrate(targetedCrate_->crateId)) {
        openStorageUi(targetedCrate_->crateId);
        return;
    }
    const auto& ctrl = registry_.get<PlayerController>(playerEntity_);
    if (world_->isHeightmapMode()) {
        if (targetedMineShaft_.has_value() && *targetedMineShaft_ < mineShafts_.size()) {
            const glm::vec3 shaftPos = mineShafts_[*targetedMineShaft_];
            overworldReturnPos_ = shaftPos + glm::vec3{0.0f, 0.6f, 2.2f};
            // Drop into the continuous Core Keeper underground at the exact matching (x, z)
            switchWorldLayer(
                WorldLayerId{WorldLayerType::Mine, 1, 1},
                glm::vec3{shaftPos.x, kMineBaseFloorY + 1.0f, shaftPos.z + 2.2f});
        }
        return;
    }
    if (world_->isDualHeightmapMode()) {
        if (targetedMineShaft_.has_value() && *targetedMineShaft_ < mineShafts_.size()) {
            const glm::vec3 owShaft = mineShafts_[*targetedMineShaft_];
            switchWorldLayer(
                WorldLayerId{WorldLayerType::Overworld, 0, 0},
                owShaft + glm::vec3{0.0f, 0.6f, 2.2f});
            return;
        }
        // Fallback: pressing [E] while standing right next to any underground shaft exit ladder
        for (std::size_t i = 0; i < mineExitPositions_.size() && i < mineShafts_.size(); ++i) {
            const f32 d = std::hypot(
                ctrl.body.position.x - mineExitPositions_[i].x,
                ctrl.body.position.z - mineExitPositions_[i].z);
            if (d <= 3.5f) {
                switchWorldLayer(
                    WorldLayerId{WorldLayerType::Overworld, 0, 0},
                    mineShafts_[i] + glm::vec3{0.0f, 0.6f, 2.2f});
                return;
            }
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
    cb.setWeather = [this](std::string_view modeStr) -> bool {
        if (modeStr == "clear" || modeStr == "sun" || modeStr == "dry") {
            weather_.setMode(WeatherMode::Clear);
            return true;
        }
        if (modeStr == "light" || modeStr == "rain" || modeStr == "drizzle") {
            weather_.setMode(WeatherMode::LightRain);
            return true;
        }
        if (modeStr == "storm" || modeStr == "heavy") {
            weather_.setMode(WeatherMode::HeavyStorm);
            return true;
        }
        if (modeStr == "auto" || modeStr == "cycle") {
            weather_.setMode(WeatherMode::Auto);
            return true;
        }
        return false;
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

void App::spawnWildAnimals() {
    if (!world_ || activeLayer_.type != WorldLayerType::Overworld) {
        return;
    }
    // Clear any previous animal entities before spawning a fresh herd near player spawn.
    const auto oldView = registry_.view<AnimalEntity>();
    registry_.destroy(oldView.begin(), oldView.end());

    const auto& playerPos = registry_.get<PlayerController>(playerEntity_).body.position;
    const f32 waterY = world_->waterLevelY();
    const auto sampleY = [&](f32 x, f32 z) -> f32 {
        return world_->sampleHeightmapY(x, z).value_or(
            static_cast<f32>(world_->surfaceHeightAt(static_cast<i32>(std::floor(x)), static_cast<i32>(std::floor(z)))));
    };
    auto pseudoRand = [](u32 s) noexcept -> f32 {
        s ^= s >> 16U;
        s *= 0x7FEB352DU;
        s ^= s >> 15U;
        s *= 0x846CA68BU;
        s ^= s >> 16U;
        return static_cast<f32>(s & 0xFFFFFFU) / static_cast<f32>(0x1000000U);
    };

    const auto spawnGroup = [&](AnimalSpecies species, i32 count, f32 minR, f32 maxR, f32 scale, u32 salt) {
        i32 spawned = 0;
        for (i32 attempt = 0; attempt < count * 8 && spawned < count; ++attempt) {
            const u32 seed = salt + static_cast<u32>(attempt) * 131U;
            const f32 angle = pseudoRand(seed) * 6.2831853f;
            const f32 dist = minR + pseudoRand(seed + 17U) * (maxR - minR);
            const f32 wx = playerPos.x + std::cos(angle) * dist;
            const f32 wz = playerPos.z + std::sin(angle) * dist;
            const f32 wy = sampleY(wx, wz);
            if (wy <= waterY + 0.5f) {
                continue;
            }
            const auto e = registry_.create();
            auto& a = registry_.emplace<AnimalEntity>(e);
            a.species = species;
            a.position = glm::vec3{wx, wy, wz};
            a.yawRad = pseudoRand(seed + 37U) * 6.2831853f;
            a.scale = scale;
            a.animState = (spawned % 3 == 0) ? 3 : 0; // Some start grazing, others idle
            a.animTime = pseudoRand(seed + 53U) * 2.0f;
            a.stateTimer = 1.5f + pseudoRand(seed + 71U) * 3.5f;
            a.wanderTarget = glm::vec2{wx, wz};
            ++spawned;
        }
    };

    // 6 Deer (height ~2.0m at scale 0.92) + 8 Rabbits (height ~0.55m at scale 0.52)
    spawnGroup(AnimalSpecies::Deer, 6, 10.0f, 34.0f, 0.92f, 1001U);
    spawnGroup(AnimalSpecies::Rabbit, 8, 7.0f, 26.0f, 0.52f, 2003U);
}

void App::updateAnimals(f32 dt) {
    if (!world_ || activeLayer_.type != WorldLayerType::Overworld || dt <= 0.0f) {
        return;
    }
    const glm::vec3 playerPos = registry_.get<PlayerController>(playerEntity_).body.position;
    const f32 waterY = world_->waterLevelY();
    const auto sampleY = [&](f32 x, f32 z) -> f32 {
        return world_->sampleHeightmapY(x, z).value_or(
            static_cast<f32>(world_->surfaceHeightAt(static_cast<i32>(std::floor(x)), static_cast<i32>(std::floor(z)))));
    };
    u32 idxSeed = 0U;

    const auto hash01 = [](u32 s) noexcept -> f32 {
        s ^= s >> 16U;
        s *= 0x7FEB352DU;
        s ^= s >> 15U;
        s *= 0x846CA68BU;
        s ^= s >> 16U;
        return static_cast<f32>(s & 0xFFFFFFU) / static_cast<f32>(0x1000000U);
    };

    const auto wrapAngle = [](f32 a) noexcept -> f32 {
        while (a > 3.14159265f) a -= 6.2831853f;
        while (a < -3.14159265f) a += 6.2831853f;
        return a;
    };

    auto view = registry_.view<AnimalEntity>();
    for (const auto [entity, a] : view.each()) {
        ++idxSeed;
        const bool isRabbit = (a.species == AnimalSpecies::Rabbit);
        const f32 fleeDist = isRabbit ? 5.5f : 7.0f;
        const f32 walkSpeed = isRabbit ? 1.85f : 2.15f;
        const f32 runSpeed = isRabbit ? 5.0f : 5.4f;

        const glm::vec2 toPlayer{playerPos.x - a.position.x, playerPos.z - a.position.z};
        const f32 pDistSq = glm::dot(toPlayer, toPlayer);

        a.stateTimer -= dt;
        a.animTime += dt;

        if (pDistSq < fleeDist * fleeDist && pDistSq > 1e-4f) {
            // Flee away from player!
            const glm::vec2 away = -glm::normalize(toPlayer);
            a.animState = 2; // run
            a.speed = runSpeed;
            a.wanderTarget = glm::vec2{a.position.x, a.position.z} + away * 12.0f;
            a.stateTimer = 1.8f;
        } else if (a.stateTimer <= 0.0f) {
            const u32 s = static_cast<u32>(a.animTime * 97.0f) + idxSeed * 257U;
            const f32 roll = hash01(s);
            if (roll < 0.30f) {
                a.animState = 0; // idle
                a.speed = 0.0f;
                a.stateTimer = 2.0f + hash01(s + 11U) * 3.0f;
            } else if (roll < 0.56f) {
                a.animState = 3; // eat / graze
                a.speed = 0.0f;
                a.stateTimer = 2.5f + hash01(s + 23U) * 2.5f;
            } else {
                a.animState = 1; // walk
                a.speed = walkSpeed;
                const f32 ang = hash01(s + 41U) * 6.2831853f;
                const f32 rad = 5.0f + hash01(s + 59U) * 14.0f;
                a.wanderTarget = glm::vec2{a.position.x + std::cos(ang) * rad, a.position.z + std::sin(ang) * rad};
                a.stateTimer = 3.0f + hash01(s + 73U) * 4.0f;
            }
        }

        if (a.animState == 1 || a.animState == 2) {
            const glm::vec2 delta = a.wanderTarget - glm::vec2{a.position.x, a.position.z};
            const f32 dist = std::hypot(delta.x, delta.y);
            if (dist < 0.8f) {
                a.animState = 0;
                a.speed = 0.0f;
                a.stateTimer = 1.2f;
            } else {
                const glm::vec2 dir = delta / dist;
                const f32 nextX = a.position.x + dir.x * a.speed * dt;
                const f32 nextZ = a.position.z + dir.y * a.speed * dt;
                const f32 nextY = sampleY(nextX, nextZ);
                if (nextY > waterY + 0.25f) {
                    a.position.x = nextX;
                    a.position.z = nextZ;
                    a.position.y = nextY;
                    // Blockbench models face -Z (north) by default
                    const f32 targetYaw = std::atan2(-dir.x, -dir.y);
                    const f32 diff = wrapAngle(targetYaw - a.yawRad);
                    a.yawRad += diff * std::min(1.0f, dt * 6.0f);
                } else {
                    // Turn back from water
                    a.animState = 0;
                    a.speed = 0.0f;
                    a.stateTimer = 0.6f;
                }
            }
        } else {
            a.position.y = sampleY(a.position.x, a.position.z);
        }
    }
}

void App::updateClayAndKilns(f32 dt) {
    if (dt <= 0.0f) {
        return;
    }
    claySculptCooldown_ = std::max(0.0f, claySculptCooldown_ - dt);

    // Step all permanent Kilns continuously
    for (const auto [e, ke] : registry_.view<KilnEntity>().each()) {
        (void)e;
        stepKiln(ke.kiln, dt);
    }

    // Continuous smooth sculpting when holding LMB (add) or RMB (carve) on a Clay Plate
    if (screen_ == AppScreen::Playing && mouseCaptured_ && claySculptCooldown_ <= 0.0f) {
        if (leftMouseHeld_) {
            if (trySculptTargetedClay(0.06f, false)) {
                claySculptCooldown_ = 0.06f;
            }
        } else if (rightMouseHeld_) {
            if (trySculptTargetedClay(0.06f, true)) {
                claySculptCooldown_ = 0.06f;
            }
        }
    }

    // Rebuild any dirty clay Surface Nets GPU meshes on the main thread
    if (renderer_) {
        for (const auto [e, plate] : registry_.view<ClayPlateEntity>().each()) {
            (void)e;
            if (!plate.meshDirty) {
                continue;
            }
            plate.meshDirty = false;
            if (plate.work.has_value()) {
                plate.workMesh = renderer_->uploadClayMesh(buildClaySurfaceMesh(*plate.work));
                plate.layerGhostMesh = renderer_->uploadClayMesh(buildClayLayerGhostMesh(*plate.work));
            } else {
                plate.workMesh = ClayMeshGpu{};
                plate.layerGhostMesh = ClayMeshGpu{};
            }
        }
    }
}

void App::tryPlaceFormingPlate() {
    if (!world_ || screen_ != AppScreen::Playing) {
        return;
    }
    const bool hasItem = inventory_.hasItem(InventoryItemId::FormingPlate, 1);
    if (!hasItem && !inventory_.consumeResource(ResourceId::Stone, 3)) {
        chat_.addMessage("Need Forming Plate or Stone x3 to place!", glm::vec3{0.96f, 0.72f, 0.56f}, elapsedSec_);
        return;
    }
    if (hasItem) {
        (void)inventory_.consumeItem(InventoryItemId::FormingPlate, 1);
    }
    const auto& tr = registry_.get<Transform>(playerEntity_);
    const glm::vec3 fwdXZ = tr.forwardXZ();
    const glm::vec3 posXZ = tr.position + fwdXZ * 2.2f;
    const f32 wy = world_->sampleHeightmapY(posXZ.x, posXZ.z).value_or(tr.position.y - 1.6f);

    const auto e = registry_.create();
    auto& plate = registry_.emplace<ClayPlateEntity>(e);
    plate.basePos = glm::vec3{posXZ.x, wy, posXZ.z};
    plate.yawRad = std::atan2(fwdXZ.x, fwdXZ.z);
    chat_.addMessage("Placed Forming Plate! Aim & press [E] to pick pottery shape.", glm::vec3{0.92f, 0.92f, 0.95f}, elapsedSec_);
}

void App::tryPlaceKiln() {
    if (!world_ || screen_ != AppScreen::Playing) {
        return;
    }
    const bool hasItem = inventory_.hasItem(InventoryItemId::Kiln, 1);
    if (!hasItem) {
        if (!inventory_.hasResource(ResourceId::Stone, 12) || !inventory_.hasResource(ResourceId::Clay, 4)) {
            chat_.addMessage("Need Kiln or (Stone x12 + Clay x4) to place!", glm::vec3{0.96f, 0.72f, 0.56f}, elapsedSec_);
            return;
        }
        (void)inventory_.consumeResource(ResourceId::Stone, 12);
        (void)inventory_.consumeResource(ResourceId::Clay, 4);
    } else {
        (void)inventory_.consumeItem(InventoryItemId::Kiln, 1);
    }
    const auto& tr = registry_.get<Transform>(playerEntity_);
    const glm::vec3 fwdXZ = tr.forwardXZ();
    const glm::vec3 posXZ = tr.position + fwdXZ * 2.8f;
    const f32 wy = world_->sampleHeightmapY(posXZ.x, posXZ.z).value_or(tr.position.y - 1.6f);

    const auto e = registry_.create();
    auto& ke = registry_.emplace<KilnEntity>(e);
    ke.kiln.kilnId = nextKilnId_++;
    ke.kiln.worldPos = glm::vec3{posXZ.x, wy, posXZ.z};
    ke.kiln.yawRad = std::atan2(fwdXZ.x, fwdXZ.z);
    chat_.addMessage("Placed Kiln! Aim & press [E] to load raw clay / fuel / collect.", glm::vec3{0.96f, 0.76f, 0.56f}, elapsedSec_);
}

bool App::tryInteractClayPlate() {
    const auto& tr = registry_.get<Transform>(playerEntity_);
    for (const auto [e, plate] : registry_.view<ClayPlateEntity>().each()) {
        (void)e;
        if (!raycastClayPlate(tr.position, tr.forward(), 4.8f, plate.basePos).has_value()) {
            continue;
        }
        if (!plate.work.has_value()) {
            const auto& ids = allClayRecipeIds();
            const ClayRecipeId rid = ids[static_cast<std::size_t>(clayRecipeCursor_) % ids.size()];
            clayRecipeCursor_ = (clayRecipeCursor_ + 1) % static_cast<i32>(ids.size());
            const ClayRecipe& rec = clayRecipe(rid);
            plate.work = makeClayWorkpiece(rid);
            plate.meshDirty = true;
            char buf[128]{};
            std::snprintf(
                buf, sizeof(buf),
                "Sculpting: %s (~%d Clay) | LMB Add, RMB Carve, [T] Brush, [X] Cancel",
                rec.name, rec.estimatedClayItems);
            chat_.addMessage(buf, glm::vec3{0.94f, 0.86f, 0.74f}, elapsedSec_);
            return true;
        }
        const ClayRecipe& rec = clayRecipe(plate.work->recipe);
        char buf[128]{};
        std::snprintf(
            buf, sizeof(buf),
            "%s: Layer %d/%d | Match %.0f%% | Extra %d | Clay spent: %d",
            rec.name, plate.work->currentLayer + 1, rec.layers,
            plate.work->matchPercent, plate.work->excessCount, plate.work->clayItemsSpent);
        chat_.addMessage(buf, glm::vec3{0.94f, 0.86f, 0.74f}, elapsedSec_);
        return true;
    }
    return false;
}

bool App::trySculptTargetedClay(f32 /*dt*/, bool carve) {
    const auto& tr = registry_.get<Transform>(playerEntity_);
    const i32 brushSize = std::clamp(clayBrushSizeIndex_ + 1, 1, 3); // 1x1, 2x2, 3x3

    for (const auto [e, plate] : registry_.view<ClayPlateEntity>().each()) {
        (void)e;
        if (!plate.work.has_value()) {
            continue;
        }
        const auto hitOpt = raycastClayWorkpiece(
            tr.position,
            tr.forward(),
            4.8f,
            plate.basePos + glm::vec3{0.0f, 0.055f, 0.0f},
            *plate.work);
        if (!hitOpt.has_value()) {
            continue;
        }
        ClayWorkpiece& w = *plate.work;
        const i32 prevLayer = w.currentLayer;
        const glm::ivec3 cell = hitOpt->cell;

        if (!carve && w.clayVoxelBudget <= 0) {
            if (!inventory_.consumeResource(ResourceId::Clay, 1)) {
                chat_.addMessage("Out of Clay! Dig near rivers/water with Shovel.", glm::vec3{0.96f, 0.62f, 0.52f}, elapsedSec_);
                return true;
            }
            w.clayVoxelBudget += kClayVoxelsPerItem;
            w.clayItemsSpent += 1;
        }

        const i32 targetY = carve ? cell.y : w.currentLayer;
        const i32 delta = applyClayVoxelBrush(w, cell.x, targetY, cell.z, brushSize, carve);
        if (delta == 0) {
            return true;
        }
        w.clayVoxelBudget = std::max(0, w.clayVoxelBudget - delta);
        plate.meshDirty = true;

        if (isClayWorkpieceComplete(w)) {
            const ClayRecipe& rec = clayRecipe(w.recipe);
            inventory_.addResource(rec.rawOutput, rec.outputCount);
            char buf[128]{};
            std::snprintf(
                buf, sizeof(buf),
                "Complete! Crafted %s x%d -> Fire in Kiln [K]!",
                resourceName(rec.rawOutput), rec.outputCount);
            chat_.addMessage(buf, glm::vec3{0.62f, 0.96f, 0.72f}, elapsedSec_);
            plate.work.reset();
            plate.meshDirty = true;
        } else if (w.currentLayer > prevLayer) {
            const ClayRecipe& rec = clayRecipe(w.recipe);
            char buf[96]{};
            std::snprintf(buf, sizeof(buf), "Layer %d/%d complete!", prevLayer + 1, rec.layers);
            chat_.addMessage(buf, glm::vec3{0.62f, 0.96f, 0.80f}, elapsedSec_);
        }
        return true;
    }
    return false;
}

bool App::tryCancelClayWorkpiece() {
    const auto& tr = registry_.get<Transform>(playerEntity_);
    for (const auto [e, plate] : registry_.view<ClayPlateEntity>().each()) {
        (void)e;
        if (!plate.work.has_value()) {
            continue;
        }
        if (!raycastClayPlate(tr.position, tr.forward(), 4.8f, plate.basePos).has_value()) {
            continue;
        }
        const i32 refund = std::max(0, plate.work->clayItemsSpent - 1);
        if (refund > 0) {
            inventory_.addResource(ResourceId::Clay, refund);
        }
        plate.work.reset();
        plate.meshDirty = true;
        chat_.addMessage("Clay sculpting cancelled.", glm::vec3{0.85f, 0.85f, 0.88f}, elapsedSec_);
        return true;
    }
    return false;
}

bool App::tryInteractKiln() {
    const auto& tr = registry_.get<Transform>(playerEntity_);
    std::vector<KilnStation> snapshot;
    std::vector<entt::entity> entities;
    for (const auto [e, ke] : registry_.view<KilnEntity>().each()) {
        snapshot.push_back(ke.kiln);
        entities.push_back(e);
    }
    const auto hitOpt = raycastKilns(tr.position, tr.forward(), 4.8f, snapshot);
    if (!hitOpt.has_value()) {
        return false;
    }
    for (entt::entity e : entities) {
        auto& k = registry_.get<KilnEntity>(e).kiln;
        if (k.kilnId != hitOpt->kilnId) {
            continue;
        }
        // 1. Collect fired output first
        if (!k.output.empty()) {
            const ResourceId outId = k.output.item;
            const i32 cnt = k.output.count;
            inventory_.addResource(outId, cnt);
            k.output = ItemSlot{};
            char buf[96]{};
            std::snprintf(buf, sizeof(buf), "Collected %s x%d from Kiln!", resourceName(outId), cnt);
            chat_.addMessage(buf, glm::vec3{0.62f, 0.96f, 0.72f}, elapsedSec_);
            return true;
        }
        // 2. Deposit any raw clay item
        static constexpr std::array<ResourceId, 6> kRawList = {{
            ResourceId::RawPot, ResourceId::RawBowl, ResourceId::RawJar,
            ResourceId::RawCrucible, ResourceId::RawIngotMold, ResourceId::RawBrick,
        }};
        for (ResourceId rid : kRawList) {
            if (inventory_.hasResource(rid, 1) && (k.input.empty() || k.input.item == rid)) {
                (void)inventory_.consumeResource(rid, 1);
                k.input.item = rid;
                k.input.count += 1;
                char buf[96]{};
                std::snprintf(buf, sizeof(buf), "Loaded %s into Kiln (%d total).", resourceName(rid), k.input.count);
                chat_.addMessage(buf, glm::vec3{0.94f, 0.84f, 0.70f}, elapsedSec_);
                return true;
            }
        }
        // 3. Deposit fuel (Coal / Wood / WoodPlank / Stick)
        static constexpr std::array<ResourceId, 4> kFuelList = {{
            ResourceId::Coal, ResourceId::Wood, ResourceId::WoodPlank, ResourceId::Stick,
        }};
        for (ResourceId fid : kFuelList) {
            if (inventory_.hasResource(fid, 1) && (k.fuel.empty() || k.fuel.item == fid)) {
                (void)inventory_.consumeResource(fid, 1);
                k.fuel.item = fid;
                k.fuel.count += 1;
                char buf[96]{};
                std::snprintf(buf, sizeof(buf), "Added %s fuel to Kiln (%d).", resourceName(fid), k.fuel.count);
                chat_.addMessage(buf, glm::vec3{0.98f, 0.74f, 0.44f}, elapsedSec_);
                return true;
            }
        }
        // Otherwise print status
        char buf[128]{};
        std::snprintf(
            buf, sizeof(buf),
            "Kiln: Input %s x%d | Fuel %s x%d (%.0fs) | Progress %.0f%%",
            resourceName(k.input.item), k.input.count,
            resourceName(k.fuel.item), k.fuel.count,
            k.fuelRemainingSec, k.cookFraction() * 100.0f);
        chat_.addMessage(buf, glm::vec3{0.92f, 0.92f, 0.95f}, elapsedSec_);
        return true;
    }
    return false;
}

SoilChemistry App::sampleSoilAt(i32 gx, i32 gy, i32 gz, const char** outLabel) const noexcept {
    const u64 key =
        (static_cast<u64>(gx & 0x1FFFFF)) |
        (static_cast<u64>(gy & 0x1FFFFF) << 21U) |
        (static_cast<u64>(gz & 0x1FFFFF) << 42U);
    if (const auto it = soilOverrides_.find(key); it != soilOverrides_.end()) {
        if (outLabel) *outLabel = it->second.isSaline() ? "Modified (Saline)" : "Modified";
        return it->second;
    }
    if (!world_) {
        if (outLabel) *outLabel = "Balanced";
        return SoilChemistry{};
    }
    const f32 cx = static_cast<f32>(gx) + 0.5f;
    const f32 cz = static_cast<f32>(gz) + 0.5f;
    const SurfaceSample surf = world_->sampleTerrainSurface(cx, cz);
    const i32 waterY = world_->waterLevel();

    // Check coastal sea-level proximity vs elevated freshwater riverbank
    bool nearWater3D = false;
    for (i32 dy = -1; dy <= 1 && !nearWater3D; ++dy) {
        for (i32 dz = -4; dz <= 4 && !nearWater3D; ++dz) {
            for (i32 dx = -4; dx <= 4 && !nearWater3D; ++dx) {
                if (dx * dx + dz * dz > 16) continue;
                if (baseBlock(world_->getBlock(gx + dx, gy + dy, gz + dz)) == BlockId::Water) {
                    nearWater3D = true;
                }
            }
        }
    }

    if (surf.biome == BiomeId::Beach || (gy <= waterY + 3 && nearWater3D)) {
        if (outLabel) *outLabel = "Coastal Saline";
        return SoilChemistry{72, 95, 195, 200, 150}; // Alkaline, high K, high salt!
    }
    if (nearWater3D && gy > waterY + 3) {
        if (outLabel) *outLabel = "Alluvial Riverbank";
        return SoilChemistry{215, 180, 145, 134, 0};   // Fertile floodplain (~pH 6.6)!
    }
    if (surf.biome == BiomeId::Swamp) {
        if (outLabel) *outLabel = "Swamp Acidic";
        return SoilChemistry{205, 125, 120, 62, 15};   // Rich N, acidic (~pH 5.2)
    }
    if (surf.biome == BiomeId::Forest || surf.biome == BiomeId::RedwoodForest || surf.biome == BiomeId::Taiga) {
        if (outLabel) *outLabel = "Forest Loam";
        return SoilChemistry{180, 115, 125, 78, 0};    // Slightly acidic (~pH 5.5)
    }
    if (surf.biome == BiomeId::Desert || surf.biome == BiomeId::Savanna) {
        if (outLabel) *outLabel = "Arid Alkaline";
        return SoilChemistry{65, 80, 175, 194, 25};    // Low N, alkaline (~pH 7.8)
    }
    if (outLabel) *outLabel = "Balanced";
    return SoilChemistry{145, 130, 135, 128, 0};       // Ideal (~pH 6.5)
}

void App::updateFarmland(f32 dt) {
    if (!world_ || dt <= 0.0f) {
        return;
    }
    auto isNearWater3D = [&](i32 cx, i32 cy, i32 cz) noexcept -> bool {
        for (i32 dy = -1; dy <= 1; ++dy) {
            for (i32 dz = -4; dz <= 4; ++dz) {
                for (i32 dx = -4; dx <= 4; ++dx) {
                    if (dx * dx + dz * dz > 16) continue;
                    if (baseBlock(world_->getBlock(cx + dx, cy + dy, cz + dz)) == BlockId::Water) {
                        return true;
                    }
                }
            }
        }
        return false;
    };
    for (const auto [e, plot] : registry_.view<FarmlandPlotEntity>().each()) {
        (void)e;
        if (!plot.planted || plot.growthStage >= 3) {
            continue;
        }
        const i32 cy = static_cast<i32>(std::floor(plot.worldPos.y));
        plot.wet = isNearWater3D(plot.gx, cy, plot.gz);
        const f32 waterRate = plot.wet ? 1.85f : 0.75f;
        const f32 rate = waterRate * plot.soil.growthMultiplier();
        plot.growthSec += dt * rate;
        if (plot.growthSec >= 22.0f) {
            plot.growthSec = 0.0f;
            plot.growthStage = std::min(3, plot.growthStage + 1);
        }
    }
}

bool App::tryTillPlotAt(const glm::vec3& pt) {
    if (!world_) return false;
    const i32 gx = static_cast<i32>(std::floor(pt.x));
    const i32 gz = static_cast<i32>(std::floor(pt.z));
    for (const auto [e, existing] : registry_.view<const FarmlandPlotEntity>().each()) {
        (void)e;
        if (existing.gx == gx && existing.gz == gz) {
            return false;
        }
    }
    const f32 cx = static_cast<f32>(gx) + 0.5f;
    const f32 cz = static_cast<f32>(gz) + 0.5f;
    const f32 groundY = world_->sampleHeightmapY(cx, cz).value_or(pt.y);
    const f32 waterY = world_->waterLevelY();
    if (groundY <= waterY + 0.15f) {
        return false;
    }
    bool nearWater = false;
    const i32 cy = static_cast<i32>(std::floor(groundY));
    for (i32 dy = -1; dy <= 1 && !nearWater; ++dy) {
        for (i32 dz = -4; dz <= 4 && !nearWater; ++dz) {
            for (i32 dx = -4; dx <= 4 && !nearWater; ++dx) {
                if (dx * dx + dz * dz > 16) continue;
                if (baseBlock(world_->getBlock(gx + dx, cy + dy, gz + dz)) == BlockId::Water) {
                    nearWater = true;
                }
            }
        }
    }
    const auto e = registry_.create();
    auto& plot = registry_.emplace<FarmlandPlotEntity>(e);
    plot.gx = gx;
    plot.gz = gz;
    plot.worldPos = glm::vec3{cx, groundY, cz};
    plot.wet = nearWater;
    const char* soilLabel = "Balanced";
    plot.soil = sampleSoilAt(gx, cy, gz, &soilLabel);
    char soilBuf[128]{};
    std::snprintf(
        soilBuf, sizeof(soilBuf),
        "Tilled [%s]! N:%d%% P:%d%% K:%d%% | pH %.1f | Salt:%d%%",
        soilLabel,
        static_cast<i32>(plot.soil.n * 100 / 255),
        static_cast<i32>(plot.soil.p * 100 / 255),
        static_cast<i32>(plot.soil.k * 100 / 255),
        static_cast<double>(plot.soil.phValue()),
        static_cast<i32>(plot.soil.salinity * 100 / 255));
    chat_.addMessage(soilBuf, glm::vec3{0.68f, 0.88f, 0.56f}, elapsedSec_);
    return true;
}

bool App::tryInteractFarmland(const glm::vec3& pt) {
    const i32 gx = static_cast<i32>(std::floor(pt.x));
    const i32 gz = static_cast<i32>(std::floor(pt.z));
    for (const auto [e, plot] : registry_.view<FarmlandPlotEntity>().each()) {
        (void)e;
        if (plot.gx != gx || plot.gz != gz) continue;
        if (!plot.planted) {
            plot.planted = true;
            plot.growthStage = 0;
            plot.growthSec = 0.0f;
            chat_.addMessage("Planted seeds! Keep near water (4m) to grow faster.", glm::vec3{0.62f, 0.94f, 0.52f}, elapsedSec_);
            return true;
        }
        if (plot.growthStage >= 3) {
            const i32 yield = plot.soil.harvestYield();
            inventory_.addResource(ResourceId::Food, yield);
            // Crops deplete N heavily, P moderately, K lightly
            plot.soil.n = static_cast<u8>(std::max(0, static_cast<i32>(plot.soil.n) - 34));
            plot.soil.p = static_cast<u8>(std::max(0, static_cast<i32>(plot.soil.p) - 20));
            plot.soil.k = static_cast<u8>(std::max(0, static_cast<i32>(plot.soil.k) - 12));
            if (plot.wet && plot.soil.salinity > 0U) {
                plot.soil.salinity = static_cast<u8>(std::max(0, static_cast<i32>(plot.soil.salinity) - 15));
            }
            const i32 py = static_cast<i32>(std::floor(plot.worldPos.y));
            const u64 skey =
                (static_cast<u64>(plot.gx & 0x1FFFFF)) |
                (static_cast<u64>(py & 0x1FFFFF) << 21U) |
                (static_cast<u64>(plot.gz & 0x1FFFFF) << 42U);
            soilOverrides_[skey] = plot.soil;
            plot.planted = false;
            plot.growthStage = 0;
            plot.growthSec = 0.0f;
            char hBuf[112]{};
            std::snprintf(
                hBuf, sizeof(hBuf),
                "Harvested +%d Food! Soil N:%d%% P:%d%% K:%d%% | pH %.1f",
                yield,
                static_cast<i32>(plot.soil.n * 100 / 255),
                static_cast<i32>(plot.soil.p * 100 / 255),
                static_cast<i32>(plot.soil.k * 100 / 255),
                static_cast<double>(plot.soil.phValue()));
            chat_.addMessage(hBuf, glm::vec3{0.96f, 0.86f, 0.34f}, elapsedSec_);
            return true;
        }
        return false;
    }
    return false;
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
        if ((screen_ == AppScreen::PlanetPreview || (screen_ == AppScreen::Playing && planetOrbitMode_)) &&
            event.type != SDL_EVENT_QUIT &&
            event.type != SDL_EVENT_WINDOW_RESIZED) {
            const auto exitPreview = [&]() {
                planetPanDragging_ = false;
                planetTiltDragging_ = false;
                if (planetGroundedMode_) {
                    exitPlanetGroundedMode();
                }
                if (screen_ == AppScreen::PlanetPreview) {
                    planetOrbitMode_ = false;
                    screen_ = AppScreen::MainMenu;
                    mainMenuUi_.setOpen(true);
                } else {
                    togglePlanetOrbit();
                }
            };
            if (planetGroundedMode_) {
                if (event.type == SDL_EVENT_KEY_DOWN) {
                    const SDL_Scancode sc = event.key.scancode;
                    if (sc == SDL_SCANCODE_ESCAPE || sc == SDL_SCANCODE_RETURN || sc == SDL_SCANCODE_KP_ENTER) {
                        exitPlanetGroundedMode();
                    } else if (sc == SDL_SCANCODE_F10) {
                        exitPreview();
                    } else if (sc == SDL_SCANCODE_X) {
                        planetWireframe_ = !planetWireframe_;
                    } else if (sc == SDL_SCANCODE_SPACE) {
                        planetGroundJumpQueued_ = true;
                    }
                } else if (event.type == SDL_EVENT_MOUSE_MOTION && mouseCaptured_) {
                    planetGroundYawRad_ += event.motion.xrel * 0.0026f;
                    planetGroundPitchRad_ = std::clamp(
                        planetGroundPitchRad_ - event.motion.yrel * 0.0024f,
                        -1.42f, 1.42f);
                }
                continue;
            }
            if (event.type == SDL_EVENT_KEY_DOWN) {
                const SDL_Scancode sc = event.key.scancode;
                if (sc == SDL_SCANCODE_ESCAPE || sc == SDL_SCANCODE_F10) {
                    exitPreview();
                } else if ((sc == SDL_SCANCODE_RETURN || sc == SDL_SCANCODE_KP_ENTER) &&
                           planetAltitudeM_ < 2500.0) {
                    enterPlanetGroundedMode();
                } else if (sc == SDL_SCANCODE_X) {
                    planetWireframe_ = !planetWireframe_;
                } else if (sc == SDL_SCANCODE_R) {
                    planetLatRad_ = 0.24;
                    planetLonRad_ = 1.75;
                    planetTargetAltM_ = 12000000.0;
                    planetTiltRad_ = 0.0;
                    planetHeadingRad_ = 0.0;
                    planetMeshDirty_ = true;
                } else if (sc >= SDL_SCANCODE_1 && sc <= SDL_SCANCODE_5) {
                    const auto jumpTo = [&](f64 latDeg, f64 lonDeg, f64 altM, f64 tiltDeg, f64 hdgDeg) {
                        planetLatRad_ = latDeg * (kPi64 / 180.0);
                        planetLonRad_ = lonDeg * (kPi64 / 180.0);
                        planetAltitudeM_ = altM;
                        planetTargetAltM_ = altM;
                        planetTiltRad_ = tiltDeg * (kPi64 / 180.0);
                        planetHeadingRad_ = hdgDeg * (kPi64 / 180.0);
                        planetPatchBuilt_ = false;
                        planetMeshDirty_ = true;
                    };
                    if (sc == SDL_SCANCODE_1) jumpTo(18.5879, 98.4867, 1800.0, 62.0, 15.0);   // Doi Inthanon
                    if (sc == SDL_SCANCODE_2) jumpTo(35.3606, 138.7274, 18000.0, 66.0, 20.0); // Mt. Fuji (3,776m!)
                    if (sc == SDL_SCANCODE_3) jumpTo(27.9881, 86.9250, 16000.0, 64.0, 35.0);  // Mt. Everest (8,849m!)
                    if (sc == SDL_SCANCODE_4) jumpTo(45.9765, 7.6586, 14000.0, 62.0, 10.0);   // Matterhorn / Alps
                    if (sc == SDL_SCANCODE_5) jumpTo(13.52, 100.55, 65000.0, 48.0, 0.0);      // Bangkok / Gulf of Thailand
                }
            } else if (event.type == SDL_EVENT_MOUSE_BUTTON_DOWN) {
                const bool shiftHeld = (SDL_GetModState() & SDL_KMOD_SHIFT) != 0;
                if (event.button.button == SDL_BUTTON_RIGHT ||
                    event.button.button == SDL_BUTTON_MIDDLE ||
                    (event.button.button == SDL_BUTTON_LEFT && shiftHeld)) {
                    planetTiltDragging_ = true;
                } else if (event.button.button == SDL_BUTTON_LEFT) {
                    if (event.button.clicks >= 2) {
                        planetTargetAltM_ = std::max(25.0, planetTargetAltM_ * 0.35);
                    }
                    planetPanDragging_ = true;
                }
            } else if (event.type == SDL_EVENT_MOUSE_BUTTON_UP) {
                if (event.button.button == SDL_BUTTON_LEFT) {
                    planetPanDragging_ = false;
                    if ((SDL_GetMouseState(nullptr, nullptr) & SDL_BUTTON_MASK(SDL_BUTTON_RIGHT)) == 0 &&
                        (SDL_GetMouseState(nullptr, nullptr) & SDL_BUTTON_MASK(SDL_BUTTON_MIDDLE)) == 0) {
                        planetTiltDragging_ = false;
                    }
                } else if (event.button.button == SDL_BUTTON_RIGHT || event.button.button == SDL_BUTTON_MIDDLE) {
                    planetTiltDragging_ = false;
                }
            } else if (event.type == SDL_EVENT_MOUSE_MOTION) {
                const f64 dx = static_cast<f64>(event.motion.xrel);
                const f64 dy = static_cast<f64>(event.motion.yrel);
                if (planetTiltDragging_) {
                    planetHeadingRad_ += dx * 0.0055;
                    planetTiltRad_ = std::clamp(planetTiltRad_ + dy * 0.0045, 0.0, 1.32);
                } else if (planetPanDragging_) {
                    const f64 vh = static_cast<f64>(std::max(viewportHeight_, 1));
                    const f64 visH = 2.0 * planetAltitudeM_ * std::tan(glm::radians(27.5));
                    const f64 mPerPx = visH / vh;
                    const f64 ch = std::cos(planetHeadingRad_);
                    const f64 sh = std::sin(planetHeadingRad_);
                    const f64 moveEastM = (-dx * ch + dy * sh) * mPerPx;
                    const f64 moveNorthM = (dx * sh + dy * ch) * mPerPx;
                    const f64 R = planetConfig_.planet.radius;
                    planetLatRad_ = std::clamp(planetLatRad_ + moveNorthM / R, -1.48, 1.48);
                    const f64 cosLat = std::max(0.08, std::cos(planetLatRad_));
                    planetLonRad_ += moveEastM / (R * cosLat);
                    if (planetLonRad_ > kPi64) planetLonRad_ -= 2.0 * kPi64;
                    else if (planetLonRad_ < -kPi64) planetLonRad_ += 2.0 * kPi64;
                }
            } else if (event.type == SDL_EVENT_MOUSE_WHEEL) {
                const f64 factor = (event.wheel.y > 0.0f) ? 0.72 : 1.38;
                planetTargetAltM_ = std::clamp(planetTargetAltM_ * factor, 25.0, 40000000.0);
            }
            continue;
        }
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
                        } else if (action == MainMenuAction::PlanetPreview) {
                            enterPlanetPreviewFromMenu();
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
                    if (event.button.button == SDL_BUTTON_LEFT) {
                        const InventoryUiAction action = craftUi_.onInventoryMouseDown(
                            event.button.x, event.button.y, viewportWidth_, viewportHeight_, inventory_);
                        if (action.kind == InventoryUiActionKind::Close) {
                            toggleCraftUi();
                        } else if (action.kind == InventoryUiActionKind::ClickGridSlot) {
                            inventory_.clickSlot(action.index, cursorHeldItem_);
                        } else if (action.kind == InventoryUiActionKind::CraftOne ||
                                   action.kind == InventoryUiActionKind::CraftFive) {
                            const auto& recipes = defaultCraftRecipes();
                            if (action.index < recipes.size()) {
                                const CraftRecipe& rec = recipes[action.index];
                                const i32 repeat = (action.kind == InventoryUiActionKind::CraftFive) ? 5 : 1;
                                i32 craftedTimes = 0;
                                for (i32 k = 0; k < repeat; ++k) {
                                    if (!executeCraftRecipe(rec, inventory_)) {
                                        break;
                                    }
                                    ++craftedTimes;
                                }
                                if (craftedTimes > 0) {
            torchCount_ = inventory_.countOf(InventoryItemId::Torch);
            mineShaftCount_ = inventory_.countOf(InventoryItemId::MineShaft);
                                    char buf[112]{};
                                    std::snprintf(buf, sizeof(buf), "Crafted %s x%d (Total: %d)",
                                                  rec.name, rec.outputCount * craftedTimes,
                                                  inventory_.countOf(rec.outputItem));
                                    chat_.addMessage(buf, glm::vec3{0.62f, 0.94f, 0.88f}, elapsedSec_);
                                }
                            }
                        }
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
                                    inventory_.addResource(res, taken);
                                }
                            }
                        } else if (action.kind == StorageUiActionKind::DepositResource) {
                            const i32 have = inventory_.getResource(action.resource);
                            if (have > 0) {
                                if (StorageCrate* crate = colony_.findCrate(storageUi_.activeCrateId())) {
                                    const i32 stored = crate->addItem(action.resource, have);
                                    static_cast<void>(inventory_.consumeResource(action.resource, stored));
                                }
                            }
                        } else if (action.kind == StorageUiActionKind::DepositAll) {
                            if (StorageCrate* crate = colony_.findCrate(storageUi_.activeCrateId())) {
                                for (const ResourceId res : storageDepositResources()) {
                                    const i32 have = inventory_.getResource(res);
                                    if (have > 0) {
                                        const i32 stored = crate->addItem(res, have);
                                        static_cast<void>(inventory_.consumeResource(res, stored));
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
                if (waterwheelUi_.isOpen()) {
                    if (event.button.button == SDL_BUTTON_LEFT) {
                        bool closeClicked = false;
                        const auto chosenLoad = waterwheelUi_.onMouseDown(
                            event.button.x, event.button.y, viewportWidth_, viewportHeight_, closeClicked);
                        if (closeClicked) {
                            waterwheelUi_.close();
                            setMouseCaptured(true);
                        } else if (chosenLoad.has_value()) {
                            const u32 targetId = waterwheelUi_.wheelId();
                            for (WaterwheelState& wh : waterwheels_) {
                                if (wh.wheelId == targetId) {
                                    wh.loadTorque = *chosenLoad;
                                    break;
                                }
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
                    if (event.button.button == SDL_BUTTON_RIGHT && tryOpenWaterSpringSettings()) {
                        break;
                    }
                    const auto& ctrl = registry_.get<PlayerController>(playerEntity_);
                    const ToolType activeTool = toolForHotbarSlot(ctrl.hotbarIndex);
                    if (world_->isHeightmapMode() && !buildMode_ && ctrl.carriedLogCount > 0) {
                        if (event.button.button == SDL_BUTTON_LEFT) {
                            // LMB places a carried log into a targeted Blueprint (tools disabled while carrying!)
                            static_cast<void>(tryDepositIntoTargetedBlueprint());
                        } else if (event.button.button == SDL_BUTTON_RIGHT) {
                            // RMB gently drops/places the carried log onto the ground
                            static_cast<void>(tryDropCarriedLog());
                        }
                    } else if (world_->isHeightmapMode() && buildMode_) {
                        if (event.button.button == SDL_BUTTON_LEFT) {
                            leftMouseHeld_ = true;
                            tryPlaceBuildPiece();
                        } else if (event.button.button == SDL_BUTTON_RIGHT) {
                            // Demolish targeted Blueprint or built piece with RMB; exit Build Mode if aiming at empty space
                            const auto& tr = registry_.get<Transform>(playerEntity_);
                            if (tryRemoveTargetedBlueprint()) {
                                break;
                            } else if (raycastBuildPiecesHit(tr.position, tr.forward(), 14.0f, buildPieces_).has_value()) {
                                tryDemolishBuildPiece(false);
                            } else {
                                buildMode_ = false;
                            }
                        }
                    } else if (world_->isHeightmapMode() && activeTool == ToolType::Chisel) {
                        if (event.button.button == SDL_BUTTON_LEFT) {
                            leftMouseHeld_ = true;
                        } else if (event.button.button == SDL_BUTTON_RIGHT) {
                            rightMouseHeld_ = true;
                            tryChiselAddVoxel();
                        }
                    } else if (world_->isHeightmapMode() && activeTool == ToolType::CratePlacer) {
                        if (event.button.button == SDL_BUTTON_LEFT) {
                            tryPlaceStorageCrate();
                        }
                    } else if (world_->isHeightmapMode() && activeTool == ToolType::Waterwheel) {
                        if (event.button.button == SDL_BUTTON_LEFT) {
                            tryPlaceWaterwheel();
                        }
                    } else if (world_->isHeightmapMode() && activeTool == ToolType::MineShaft) {
                        if (event.button.button == SDL_BUTTON_LEFT) {
                            tryPlaceMineShaft();
                        }
                    } else if (world_->isDualHeightmapMode() && activeTool == ToolType::Torch) {
                        if (event.button.button == SDL_BUTTON_LEFT) {
                            tryPlaceTorch();
                        }
                    } else if (event.button.button == SDL_BUTTON_LEFT) {
                        leftMouseHeld_ = true;
                        if (!world_->isDualHeightmapMode() && !world_->isHeightmapMode()) {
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
                if (planetOrbitMode_) {
                    const f64 factor = (event.wheel.y > 0.0f) ? 0.78 : 1.28;
                    planetAltitudeM_ = std::clamp(planetAltitudeM_ * factor, 500.0, 40000000.0);
                    planetMeshDirty_ = true;
                    break;
                }
                if (mapOpen_ && activeLayer_.type == WorldLayerType::Overworld) {
                    mapBlocksPerPixel_ = std::clamp(
                        (event.wheel.y > 0.0f) ? (mapBlocksPerPixel_ - 1) : (mapBlocksPerPixel_ + 1),
                        1, 32);
                    mapDirty_ = true;
                    break;
                }
                if (isoMapOpen_) {
                    const f32 factor = (event.wheel.y > 0.0f) ? 0.80f : 1.25f;
                    isoMapCellStep_ = std::clamp(std::round(isoMapCellStep_ * factor), 2.0f, 64.0f);
                    isoMapScanRing_ = 0;
                    break;
                }
                if (buildWheelUi_.isOpen()) {
                    buildWheelUi_.cycleMaterial((event.wheel.y > 0.0f) ? 1 : -1);
                    break;
                }
                if (craftUi_.isOpen()) {
                    craftUi_.onInventoryMouseWheel(event.wheel.y, inventory_);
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
                } else if (waterwheelUi_.isOpen()) {
                    waterwheelUi_.onMouseMove(
                        event.motion.x, event.motion.y, viewportWidth_, viewportHeight_);
                } else if (craftUi_.isOpen()) {
                    craftUi_.onInventoryMouseMove(
                        event.motion.x, event.motion.y, viewportWidth_, viewportHeight_, inventory_);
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
                if (planetOrbitMode_) {
                    if (sc == SDL_SCANCODE_F10 || sc == SDL_SCANCODE_ESCAPE) {
                        togglePlanetOrbit();
                    } else if (sc == SDL_SCANCODE_X) {
                        planetWireframe_ = !planetWireframe_;
                    } else if (sc == SDL_SCANCODE_R) {
                        planetLatRad_ = 0.24;
                        planetLonRad_ = 1.75;
                        planetAltitudeM_ = 12000000.0;
                        planetMeshDirty_ = true;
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
                if (waterwheelUi_.isOpen()) {
                    if (sc == SDL_SCANCODE_ESCAPE || sc == SDL_SCANCODE_E) {
                        waterwheelUi_.close();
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
                    } else if (isoMapOpen_) {
                        isoMapOpen_ = false;
                        setMouseCaptured(true);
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
                    buildRotOffset_ = static_cast<u8>((buildRotOffset_ + 1U) & 7U);
                    static constexpr std::array<const char*, 8> kDirNames{
                        "0 deg", "45 deg", "90 deg", "135 deg",
                        "180 deg", "225 deg", "270 deg", "315 deg"};
                    if (buildMode_ || registry_.get<PlayerController>(playerEntity_).carriedLogCount > 0) {
                        char rBuf[64]{};
                        std::snprintf(rBuf, sizeof(rBuf), "Rotation: %s",
                                      kDirNames[static_cast<std::size_t>(buildRotOffset_ & 7U)]);
                        chat_.addMessage(rBuf, glm::vec3{0.82f, 0.90f, 1.0f}, elapsedSec_);
                    }
                } else if (sc == SDL_SCANCODE_Q && buildMode_) {
                    activeBuildMaterial_ = nextBuildMaterial(activeBuildMaterial_);
                } else if (sc == SDL_SCANCODE_B) {
                    if (world_->isHeightmapMode() && !storageUi_.isOpen() && !colonyUi_.isOpen() &&
                        !craftUi_.isOpen() && !worldGenUi_.isOpen()) {
                        bKeyHeld_ = true;
                        bKeyHoldSec_ = 0.0f;
                    }
                } else if (sc == SDL_SCANCODE_X) {
                    if (!tryCancelClayWorkpiece() && !tryRemoveTargetedBlueprint() && !tryRemoveWaterwheel() && !tryRemoveMineShaft() && !tryRemoveTorch()) {
                        tryDemolishBuildPiece(false);
                    }
                } else if (sc == SDL_SCANCODE_E) {
                    if (!tryInteractClayPlate() && !tryInteractKiln() && !tryDepositIntoTargetedBlueprint()) {
                        tryInteractTargetedBlock();
                    }
                } else if (sc == SDL_SCANCODE_P) {
                    tryPlaceFormingPlate();
                } else if (sc == SDL_SCANCODE_K) {
                    tryPlaceKiln();
                } else if (sc == SDL_SCANCODE_F) {
                    if (!tryPickupTargetedLog()) {
                        static_cast<void>(tryPickupTargetedDrop());
                    }
                } else if (sc == SDL_SCANCODE_G) {
                    if (!tryDropCarriedLog()) {
                        toggleWorldGenUi();
                    }
                } else if (sc == SDL_SCANCODE_RETURN || sc == SDL_SCANCODE_KP_ENTER) {
                    openChat("");
                } else if (sc == SDL_SCANCODE_SLASH) {
                    openChat("/");
                } else if (sc == SDL_SCANCODE_COMMA && mapOpen_) {
                    oreHeatmapMode_ = (oreHeatmapMode_ + 7) % 8;
                    mapDirty_ = true;
                    static constexpr const char* kModesPrev[8] = {
                        "Ore Heatmap: OFF",
                        "Ore Heatmap: ALL [Coal:Purple | Cu:Orange | Sn:Cyan | Fe:Red | Ag:White | Au:Yellow]",
                        "Ore Heatmap: Coal (Purple)",
                        "Ore Heatmap: Copper (Orange)",
                        "Ore Heatmap: Tin (Cyan)",
                        "Ore Heatmap: Iron (Red)",
                        "Ore Heatmap: Silver (White)",
                        "Ore Heatmap: Gold (Yellow)",
                    };
                    chat_.addMessage(kModesPrev[oreHeatmapMode_], glm::vec3{0.96f, 0.88f, 0.42f}, elapsedSec_);
                } else if (sc == SDL_SCANCODE_PERIOD && mapOpen_) {
                    oreHeatmapMode_ = (oreHeatmapMode_ + 1) % 8;
                    mapDirty_ = true;
                    static constexpr const char* kModesNext[8] = {
                        "Ore Heatmap: OFF",
                        "Ore Heatmap: ALL [Coal:Purple | Cu:Orange | Sn:Cyan | Fe:Red | Ag:White | Au:Yellow]",
                        "Ore Heatmap: Coal (Purple)",
                        "Ore Heatmap: Copper (Orange)",
                        "Ore Heatmap: Tin (Cyan)",
                        "Ore Heatmap: Iron (Red)",
                        "Ore Heatmap: Silver (White)",
                        "Ore Heatmap: Gold (Yellow)",
                    };
                    chat_.addMessage(kModesNext[oreHeatmapMode_], glm::vec3{0.96f, 0.88f, 0.42f}, elapsedSec_);
                } else if (mapOpen_ && (sc == SDL_SCANCODE_LEFT || sc == SDL_SCANCODE_RIGHT || sc == SDL_SCANCODE_UP || sc == SDL_SCANCODE_DOWN)) {
                    const f32 panStep = static_cast<f32>(std::max(mapBlocksPerPixel_, 1)) * 18.0f;
                    if (sc == SDL_SCANCODE_LEFT)  mapPanX_ -= panStep;
                    if (sc == SDL_SCANCODE_RIGHT) mapPanX_ += panStep;
                    if (sc == SDL_SCANCODE_UP)    mapPanZ_ += panStep;
                    if (sc == SDL_SCANCODE_DOWN)  mapPanZ_ -= panStep;
                    mapDirty_ = true;
                } else if (sc == SDL_SCANCODE_COMMA) {
                    if (world_->isHeightmapMode()) {
                        isoMapOpen_ = !isoMapOpen_;
                        if (isoMapOpen_) {
                            mapOpen_ = false;
                            if (buildWheelUi_.isOpen()) closeBuildWheel(true);
                            const auto& tr = registry_.get<Transform>(playerEntity_);
                            isoMapCenterX_ = tr.position.x;
                            isoMapCenterZ_ = tr.position.z;
                            isoMapScanRing_ = 0;
                            setMouseCaptured(false);
                        } else {
                            setMouseCaptured(true);
                        }
                    }
                } else if (sc == SDL_SCANCODE_M) {
                    if (buildWheelUi_.isOpen()) {
                        closeBuildWheel(true);
                    }
                    mapOpen_ = !mapOpen_;
                    if (mapOpen_) {
                        mapPanX_ = 0.0f;
                        mapPanZ_ = 0.0f;
                        mapDirty_ = true;
                        chat_.addMessage("Map: [<]/[>] Ore Heatmap | Arrows Pan | Wheel Zoom", glm::vec3{0.85f, 0.90f, 0.96f}, elapsedSec_);
                    }
                } else if (sc == SDL_SCANCODE_O) {
                    oreHeatmapMode_ = (oreHeatmapMode_ + 1) % 8;
                    if (oreHeatmapMode_ > 0 && !mapOpen_) {
                        mapOpen_ = true;
                    }
                    mapDirty_ = true;
                    static constexpr const char* kModes[8] = {
                        "Ore Heatmap: OFF",
                        "Ore Heatmap: ALL [Coal:Purple | Cu:Orange | Sn:Cyan | Fe:Red | Ag:White | Au:Yellow]",
                        "Ore Heatmap: Coal (Purple)",
                        "Ore Heatmap: Copper (Orange)",
                        "Ore Heatmap: Tin (Cyan)",
                        "Ore Heatmap: Iron (Red)",
                        "Ore Heatmap: Silver (White)",
                        "Ore Heatmap: Gold (Yellow)",
                    };
                    chat_.addMessage(kModes[oreHeatmapMode_], glm::vec3{0.96f, 0.88f, 0.42f}, elapsedSec_);
                } else if (sc == SDL_SCANCODE_T) {
                    const auto& trClay = registry_.get<Transform>(playerEntity_);
                    bool aimedClay = false;
                    for (const auto [e, plate] : registry_.view<const ClayPlateEntity>().each()) {
                        (void)e;
                        if (plate.work.has_value() &&
                            raycastClayPlate(trClay.position, trClay.forward(), 4.5f, plate.basePos).has_value()) {
                            clayBrushSizeIndex_ = (clayBrushSizeIndex_ + 1) % 3;
                            static constexpr const char* kBrushLabels[3] = {"1x1", "2x2", "3x3"};
                            char buf[64]{};
                            std::snprintf(buf, sizeof(buf), "Clay Brush: %s", kBrushLabels[clayBrushSizeIndex_]);
                            chat_.addMessage(buf, glm::vec3{0.92f, 0.78f, 0.64f}, elapsedSec_);
                            aimedClay = true;
                            break;
                        }
                    }
                    if (!aimedClay) {
                    const auto& ctrl = registry_.get<PlayerController>(playerEntity_);
                    const ToolType activeTool = toolForHotbarSlot(ctrl.hotbarIndex);
                    if (world_->isHeightmapMode() && activeTool == ToolType::Chisel) {
                        chiselSizeIndex_ = (chiselSizeIndex_ + 1) % 4;
                        char buf[64]{};
                        std::snprintf(buf, sizeof(buf), "Chisel Size: %dx", chiselSizeIndex_ + 1);
                        chat_.addMessage(buf, glm::vec3{0.62f, 0.96f, 1.0f}, elapsedSec_);
                    } else if (world_->isHeightmapMode() && activeTool == ToolType::Pickaxe) {
                        pickaxeRadiusIndex_ = (pickaxeRadiusIndex_ + 1) % 4;
                        static constexpr std::array<f32, 4> kPickaxeRadii{0.50f, 0.75f, 1.00f, 1.50f};
                        char buf[64]{};
                        std::snprintf(buf, sizeof(buf), "Pickaxe Carve Radius: %.2fm",
                                      static_cast<double>(kPickaxeRadii[static_cast<std::size_t>(pickaxeRadiusIndex_)]));
                        chat_.addMessage(buf, glm::vec3{0.78f, 0.88f, 1.0f}, elapsedSec_);
                    } else if (world_->isHeightmapMode() && activeTool == ToolType::Shovel) {
                        if (!shovelFlattenMode_ && !shovelTillMode_) {
                            shovelFlattenMode_ = true;
                            shovelTillMode_ = false;
                            chat_.addMessage("Shovel Mode: FLATTEN", glm::vec3{0.88f, 0.84f, 0.65f}, elapsedSec_);
                        } else if (shovelFlattenMode_) {
                            shovelFlattenMode_ = false;
                            shovelTillMode_ = true;
                            chat_.addMessage("Shovel Mode: TILL (Grid 1x1m) | LMB Till | RMB Plant/Harvest", glm::vec3{0.64f, 0.88f, 0.52f}, elapsedSec_);
                        } else {
                            shovelFlattenMode_ = false;
                            shovelTillMode_ = false;
                            chat_.addMessage("Shovel Mode: DIG / RAISE", glm::vec3{0.88f, 0.84f, 0.65f}, elapsedSec_);
                        }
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
                } else if (sc == SDL_SCANCODE_F9) {
                    moistureDebug_ = !moistureDebug_;
                    chat_.addMessage(
                        moistureDebug_ ? "Soil Moisture Debug: ON [F9]" : "Soil Moisture Debug: OFF [F9]",
                        glm::vec3{0.62f, 0.94f, 0.88f},
                        elapsedSec_);
                } else if (sc == SDL_SCANCODE_F10) {
                    togglePlanetOrbit();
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
                            !storageUi_.isOpen() && !buildWheelUi_.isOpen() &&
                            !springSettingsUi_.isOpen() && !waterwheelUi_.isOpen();

    const f32 moveSpeed = std::hypot(ctrl.body.velocity.x, ctrl.body.velocity.z);
    const f32 targetWalk = ctrl.body.onGround ? std::clamp(moveSpeed / 4.0f, 0.0f, 1.0f) : 0.0f;
    const f32 blendStep = 1.0f - std::exp(-12.0f * dt);
    ctrl.walkBlend += (targetWalk - ctrl.walkBlend) * blendStep;
    ctrl.walkPhase = std::fmod(ctrl.walkPhase + dt * (3.0f + moveSpeed * 1.6f), 6.2831853f);
    const bool acting = allowInput && mouseCaptured_ && leftMouseHeld_ && !buildMode_ && (ctrl.carriedLogCount == 0);
    ctrl.holdStyle = (buildMode_ || ctrl.carriedLogCount > 0)
        ? HoldStyle::OneHanded
        : toolHoldStyle(toolForHotbarSlot(ctrl.hotbarIndex));
    const SwingStepResult swingStep = stepSwingState(ctrl.swing, acting, ctrl.holdStyle, dt);
    if (swingStep.impactNow) {
        if (!ctrl.flyMode) {
            ctrl.vitals.stamina = std::max(0.0f, ctrl.vitals.stamina - 8.0f);
            ctrl.vitals.staminaRegenDelay = 0.55f;
            if (ctrl.vitals.stamina <= 1.0f) {
                ctrl.vitals.exhausted = true;
            }
        }
        swingImpactPending_ = true;
    }
    const bool swingActive = (ctrl.swing.phase != SwingPhase::Idle);
    ctrl.actionBlend += ((swingActive ? 1.0f : 0.0f) - ctrl.actionBlend) * blendStep;
    if (swingActive || ctrl.actionBlend > 0.01f) {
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
        const bool dualHmMode = world_->isDualHeightmapMode();
        const bool terrainReady = (heightmapMode || dualHmMode)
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
                if (ctrl.carriedLogCount > 0) {
                    const f32 carryMul = 0.90f;
                    moveInput.wishHorizontal *= carryMul;
                }
                moveInput.jumpPressed = keys[SDL_SCANCODE_SPACE] && ctrl.vitals.stamina >= 6.0f;
                moveInput.crouchPressed = keys[SDL_SCANCODE_LSHIFT];
                const bool wantsSprint = keys[SDL_SCANCODE_LCTRL] && (glm::dot(wish, wish) > 0.0001f);
                moveInput.sprint = wantsSprint && !ctrl.vitals.exhausted;
            }

            const f32 prevVelY = ctrl.body.velocity.y;
            const bool wasGrounded = ctrl.body.onGround;
            const bool isMovingHoriz = glm::dot(moveInput.wishHorizontal, moveInput.wishHorizontal) > 0.0001f;
            if (moveInput.sprint && isMovingHoriz) {
                ctrl.vitals.stamina = std::max(0.0f, ctrl.vitals.stamina - 18.0f * dt);
                ctrl.vitals.staminaRegenDelay = 0.55f;
                if (ctrl.vitals.stamina <= 1.0f) {
                    ctrl.vitals.exhausted = true;
                }
            }
            if (moveInput.jumpPressed && wasGrounded) {
                ctrl.vitals.stamina = std::max(0.0f, ctrl.vitals.stamina - 10.0f);
                ctrl.vitals.staminaRegenDelay = 0.55f;
                if (ctrl.vitals.stamina <= 1.0f) {
                    ctrl.vitals.exhausted = true;
                }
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
                    ctrl.physics,
                    [this, prevY = prevPos.y](f32 wx, f32 wz) noexcept -> WadingWaterInfo {
                        const WaterFlowSample wf = world_->sampleWaterFlowAt(wx, prevY, wz);
                        WadingWaterInfo info{};
                        if (wf.loaded) {
                            info.surfaceY = wf.surfaceY;
                            info.depth = wf.waterDepth;
                            info.flowVelXZ = wf.velocityXZ;
                        }
                        return info;
                    },
                    [this](f32 wx, f32 yFeet, f32 wz, f32 headroom) noexcept -> std::optional<CarveSupportInfo> {
                        const auto cs = world_->sampleCarveSupport(wx, yFeet, wz, headroom);
                        if (!cs.has_value()) {
                            return std::nullopt;
                        }
                        return CarveSupportInfo{cs->floorY, cs->ceilingY, cs->hasCeiling, cs->insideCarvedColumn};
                    });

                // Apply fall damage when landing hard from height
                if (!wasGrounded && ctrl.body.onGround && prevVelY < -11.5f) {
                    const f32 dmg = (std::abs(prevVelY) - 11.5f) * 5.5f;
                    ctrl.vitals.health = std::max(0.0f, ctrl.vitals.health - dmg);
                    ctrl.vitals.hurtFlash = 0.45f;
                    char fBuf[64]{};
                    std::snprintf(fBuf, sizeof(fBuf), "Fall damage: -%.0f HP", static_cast<double>(dmg));
                    chat_.addMessage(fBuf, glm::vec3{0.96f, 0.42f, 0.36f}, elapsedSec_);
                }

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

                // Prevent player from walking straight through standing Trees, Stumps, or Boulders
                {
                    auto pushOutXZ = [&](f32 ox, f32 oz, f32 minDist, f32 objMinY, f32 objMaxY) {
                        if (ctrl.body.position.y >= objMaxY - 0.10f ||
                            ctrl.body.position.y + ctrl.body.height <= objMinY + 0.10f) {
                            return;
                        }
                        const f32 dx = ctrl.body.position.x - ox;
                        const f32 dz = ctrl.body.position.z - oz;
                        const f32 d2 = dx * dx + dz * dz;
                        if (d2 >= minDist * minDist || d2 < 1e-6f) {
                            return;
                        }
                        const f32 d = std::sqrt(d2);
                        const f32 nx = dx / d;
                        const f32 nz = dz / d;
                        ctrl.body.position.x = ox + nx * minDist;
                        ctrl.body.position.z = oz + nz * minDist;
                        const f32 vn = ctrl.body.velocity.x * nx + ctrl.body.velocity.z * nz;
                        if (vn < 0.0f) {
                            ctrl.body.velocity.x -= nx * vn;
                            ctrl.body.velocity.z -= nz * vn;
                        }
                    };
                    const f32 pRad = ctrl.body.halfWidth;
                    for (const auto [te, tr] : registry_.view<const TreeEntity>().each()) {
                        (void)te;
                        if (tr.falling) continue;
                        const f32 r = std::max(0.22f, tr.skeleton.trunkColliderRadius * 0.85f) + pRad;
                        pushOutXZ(tr.basePos.x, tr.basePos.z, r, tr.basePos.y, tr.basePos.y + tr.skeleton.trunkColliderHeight);
                    }
                    for (const auto [se, stump] : registry_.view<const TreeStumpEntity>().each()) {
                        (void)se;
                        const f32 r = std::max(0.18f, stump.radius * 0.85f) + pRad;
                        pushOutXZ(stump.basePos.x, stump.basePos.z, r, stump.basePos.y, stump.basePos.y + stump.height);
                    }
                    for (const auto [be, b] : registry_.view<const BoulderEntity>().each()) {
                        (void)be;
                        const f32 r = std::max(0.35f, b.radius * 0.86f) + pRad;
                        pushOutXZ(b.basePos.x, b.basePos.z, r, b.basePos.y - b.radius * 0.8f, b.basePos.y + b.radius * 0.9f);
                    }
                }
            } else if (dualHmMode) {
                const glm::vec3 prevPos = ctrl.body.position;
                stepPlayerPhysicsHeightmap(
                    ctrl.body,
                    moveInput,
                    dt,
                    [this](f32 wx, f32 wz) noexcept -> std::optional<f32> {
                        return world_->sampleMineFloorY(wx, wz);
                    },
                    -1000.0f,
                    ctrl.physics);
                const auto fNew = world_->sampleMineFloorY(ctrl.body.position.x, ctrl.body.position.z);
                const auto cNew = world_->sampleMineCeilingY(ctrl.body.position.x, ctrl.body.position.z);
                if (fNew.has_value() && cNew.has_value()) {
                    if ((*cNew - *fNew) < 1.95f) {
                        ctrl.body.position.x = prevPos.x;
                        ctrl.body.position.z = prevPos.z;
                        ctrl.body.velocity.x = 0.0f;
                        ctrl.body.velocity.z = 0.0f;
                    } else if (ctrl.body.position.y + ctrl.body.height > *cNew - 0.08f) {
                        ctrl.body.position.y = *cNew - ctrl.body.height - 0.08f;
                        ctrl.body.velocity.y = std::min(ctrl.body.velocity.y, 0.0f);
                    }
                }
            } else {
                if (world_->config().useSurfaceNets &&
                    world_->config().layer.type == WorldLayerType::Overworld) {
                    // Full 3D SDF collision against the exact Surface Nets corner-averaged density field
                    // + true BlockId::Water check (prevents false SWIM in dry basins below sea level!).
                    stepPlayerPhysicsSurfaceNets(
                        ctrl.body,
                        moveInput,
                        dt,
                        [this](f32 wx, f32 wy, f32 wz) noexcept {
                            return world_->sampleSolidity(wx, wy, wz);
                        },
                        ctrl.physics,
                        world_->waterLevelY(),
                        [this](f32 wx, f32 wy, f32 wz) noexcept {
                            return world_->isWaterAt(wx, wy, wz);
                        });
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
            }
        } else {
            ctrl.body.velocity = glm::vec3{0.0f};
        }
    }

    transform.position = ctrl.body.eyePosition();

    // Survival vitals: Stamina regen, gradual Hunger drain, natural HP regen / starvation, & respawn
    {
        auto& v = ctrl.vitals;
        if (v.hurtFlash > 0.0f) {
            v.hurtFlash = std::max(0.0f, v.hurtFlash - dt);
        }
        if (v.staminaRegenDelay > 0.0f) {
            v.staminaRegenDelay = std::max(0.0f, v.staminaRegenDelay - dt);
        } else if (!ctrl.flyMode) {
            const f32 regenRate = (v.hunger > 25.0f) ? 24.0f : 10.0f;
            v.stamina = std::min(v.maxStamina, v.stamina + regenRate * dt);
            if (v.exhausted && v.stamina >= 18.0f) {
                v.exhausted = false;
            }
        }
        if (!ctrl.flyMode && screen_ == AppScreen::Playing) {
            const bool moving = (glm::length(glm::vec2{ctrl.body.velocity.x, ctrl.body.velocity.z}) > 0.5f);
            const f32 hungerDrain = moving ? (keys[SDL_SCANCODE_LCTRL] ? 0.48f : 0.28f) : 0.14f;
            v.hunger = std::max(0.0f, v.hunger - hungerDrain * dt);
            if (v.hunger >= 75.0f && v.health > 0.0f && v.health < v.maxHealth) {
                v.health = std::min(v.maxHealth, v.health + 1.5f * dt);
            } else if (v.hunger <= 0.01f && v.health > 0.0f) {
                v.health = std::max(0.0f, v.health - 2.5f * dt);
                v.hurtFlash = std::max(v.hurtFlash, 0.22f);
            }
            if (v.health <= 0.0f) {
                v.health = v.maxHealth;
                v.hunger = v.maxHunger * 0.80f;
                v.stamina = v.maxStamina;
                v.exhausted = false;
                v.hurtFlash = 0.0f;
                ctrl.body.position = loadAnchorPos_;
                ctrl.body.velocity = glm::vec3{0.0f};
                if (const auto safeY = world_->sampleHeightmapY(loadAnchorPos_.x, loadAnchorPos_.z); safeY.has_value()) {
                    ctrl.body.position.y = *safeY + 0.5f;
                }
                chat_.addMessage("You collapsed! Respawned at camp.", glm::vec3{1.0f, 0.52f, 0.42f}, elapsedSec_);
            }
        }
    }

    dayNight_.advance(dt);
    weather_.advance(dt);
    updateWaterwheels(dt);
    syncTreesWithWorld();
    syncForageWithWorld();
    syncBouldersWithWorld();
    updateTrees(dt);
    updateBoulders(dt);
    updateFelledLogs(dt);
    updateDroppedItems(dt);
    updateWoodDebris(dt);
    updateTargetedMineShaft();
    if (activeLayer_.type == WorldLayerType::Mine) {
        const glm::vec2 curXZ{ctrl.body.position.x, ctrl.body.position.z};
        const glm::vec2 d = curXZ - lastMineFogRevealXZ_;
        if (d.x * d.x + d.y * d.y >= 1.5f * 1.5f) {
            lastMineFogRevealXZ_ = curXZ;
            revealMineFogAround(curXZ.x, curXZ.y, 14.0f);
            mapDirty_ = true;
        }
    }
    updateMobs(dt);
    updateAnimals(dt);
    updateClayAndKilns(dt);
    updateFarmland(dt);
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

    // Tree regrowth from stumps disabled: chopped trees stay cleared as stumps until broken with Axe.
    pendingTreeRegrowth_.clear();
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
    registry_.emplace<TreeEntity>(e, std::move(tree));
}

void App::spawnWoodDrops(
    const glm::vec3& basePos,
    const glm::vec2& fallDir,
    i32 count,
    TreeSpecies species,
    u32 treeSeed,
    bool hasSpeciesColor,
    bool asPlank) {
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
        drop.resource = asPlank ? ResourceId::WoodPlank : ResourceId::None;
        drop.amount = 1;
        drop.hasSpeciesColor = hasSpeciesColor;
        drop.species = species;
        drop.treeSeed = treeSeed;
        drop.position = spawnPos;
        drop.velocity = glm::vec3{fallDir.x * 1.35f, 2.8f + static_cast<f32>(i) * 0.35f, fallDir.y * 1.35f};
        drop.bobPhase = static_cast<f32>(i) * 1.7f;
        drop.yawRad = static_cast<f32>(i) * 1.15f + std::atan2(fallDir.x, fallDir.y);
        drop.pitchRad = 0.35f;
        drop.rollRad = (i % 2 == 0) ? 0.25f : -0.25f;
        drop.angularVel = glm::vec3{2.4f, 1.8f * ((i % 2 == 0) ? 1.0f : -1.0f), 2.1f};
        drop.halfHeight = 0.16f;
        drop.onGround = false;
        drop.highlighted = false;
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
            f32 moistureBoost = 1.0f;
            if (world_ && world_->isHeightmapMode()) {
                const WaterFlowSample wf = world_->sampleWaterFlow(tree.basePos.x, tree.basePos.z);
                if (wf.loaded) {
                    moistureBoost = 0.75f + 0.85f * wf.moisture;
                }
            }
            tree.growth = std::min(1.0f, tree.growth + tree.growthRate * moistureBoost * dt);
            refreshTreeGrowth(tree);
        }
    }
    for (const entt::entity e : finished) {
        registry_.destroy(e);
    }

    for (const auto [se, stump] : registry_.view<TreeStumpEntity>().each()) {
        (void)se;
        if (stump.shakeTimer > 0.0f) {
            stump.shakeTimer = std::max(0.0f, stump.shakeTimer - dt);
        }
    }
    for (PendingTreeRegrowth& pending : pendingTreeRegrowth_) {
        if (pending.timerSec > 0.0f) {
            pending.timerSec = std::max(0.0f, pending.timerSec - dt);
        }
    }
}

void App::updateFelledLogs(f32 dt) {
    if (!world_ || !world_->isHeightmapMode()) {
        return;
    }
    const auto& cam = registry_.get<Transform>(playerEntity_);
    const auto& ctrl = registry_.get<PlayerController>(playerEntity_);
    const glm::vec3 rayOrigin = cam.position;
    const glm::vec3 rayDir = cam.forward();
    f32 bestDist = std::max(ctrl.reachDistance, 5.5f);
    entt::entity bestEnt{entt::null};

    auto view = registry_.view<FelledLogEntity>();
    std::vector<entt::entity> logEntities;
    for (const auto [e, fle] : view.each()) {
        fle.log.highlighted = false;
        stepFelledLogPhysics(
            fle.log,
            dt,
            [this](f32 wx, f32 wz) noexcept { return world_->sampleHeightmapY(wx, wz); },
            [this](f32 wx, f32 wz) noexcept {
                const WaterFlowSample wf = world_->sampleWaterFlow(wx, wz);
                return LogWaterSample{wf.loaded, wf.waterDepth, wf.surfaceY, wf.velocityXZ};
            });
        logEntities.push_back(e);
        if (const auto hit = raycastFelledLog(rayOrigin, rayDir, bestDist, fle.log)) {
            bestDist = hit->distance;
            bestEnt = e;
        }
    }
    // Pairwise rigid-body collision so felled trees & bucked logs never pass through each other!
    for (std::size_t i = 0; i < logEntities.size(); ++i) {
        auto& a = registry_.get<FelledLogEntity>(logEntities[i]).log;
        for (std::size_t j = i + 1U; j < logEntities.size(); ++j) {
            auto& b = registry_.get<FelledLogEntity>(logEntities[j]).log;
            const f32 maxRange = (a.length + b.length) * 0.55f + a.radius + b.radius;
            const glm::vec3 diff = a.centerPos - b.centerPos;
            if (glm::dot(diff, diff) <= maxRange * maxRange) {
                resolveFelledLogPairCollision(a, b);
            }
        }
    }
    if (bestEnt != entt::null && registry_.valid(bestEnt)) {
        registry_.get<FelledLogEntity>(bestEnt).log.highlighted = true;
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

void App::syncForageWithWorld() {
    if (!world_ || !world_->isHeightmapMode() || prefabEditorMode_) {
        return;
    }
    const auto& ctrl = registry_.get<PlayerController>(playerEntity_);
    const i32 pcx = floorDivChunk(static_cast<i32>(std::floor(ctrl.body.position.x)));
    const i32 pcz = floorDivChunk(static_cast<i32>(std::floor(ctrl.body.position.z)));
    const f32 seaY = world_->waterLevelY();

    constexpr i32 kForageChunkRadius = 3; // 7x7 chunk area (~112m x 112m) around player
    for (i32 dz = -kForageChunkRadius; dz <= kForageChunkRadius; ++dz) {
        for (i32 dx = -kForageChunkRadius; dx <= kForageChunkRadius; ++dx) {
            const i32 cx = pcx + dx;
            const i32 cz = pcz + dz;
            const u64 colKey = makeTerrainGridKey(cx, cz);
            if (foragedColumns_.contains(colKey)) {
                continue;
            }
            const f32 baseX = static_cast<f32>(cx * kChunkSize);
            const f32 baseZ = static_cast<f32>(cz * kChunkSize);
            if (!world_->isHeightmapLoaded(baseX + 8.0f, baseZ + 8.0f)) {
                continue;
            }
            foragedColumns_.insert(colKey);

            // Deterministic per-chunk RNG based on world seed + chunk coordinate
            u32 rng = static_cast<u32>(config_.world.seed) * 747796405U ^
                      static_cast<u32>(cx) * 2654435761U ^
                      static_cast<u32>(cz) * 2246822519U;
            auto nextFloat = [&rng]() noexcept -> f32 {
                rng = rng * 1664525U + 1013904223U;
                return static_cast<f32>((rng >> 8U) & 0xFFFFU) / 65535.0f;
            };

            const i32 targetCount = 2 + static_cast<i32>(nextFloat() * 3.99f); // 2..5 items per chunk
            for (i32 i = 0; i < targetCount; ++i) {
                const f32 fx = baseX + 1.0f + nextFloat() * static_cast<f32>(kChunkSize - 2);
                const f32 fz = baseZ + 1.0f + nextFloat() * static_cast<f32>(kChunkSize - 2);
                const auto hmY = world_->sampleHeightmapY(fx, fz);
                if (!hmY.has_value() || *hmY < seaY + 0.25f) {
                    continue;
                }
                const f32 roll = nextFloat();
                DroppedItem drop{};
                drop.amount = 1;
                drop.yawRad = nextFloat() * 6.2831853f;
                drop.onGround = true;
                if (roll < 0.42f) {
                    drop.resource = ResourceId::Stick;
                    drop.block = BlockId::Wood;
                    drop.scale = glm::vec3{0.08f, 0.07f, 0.68f};
                    drop.halfHeight = 0.035f;
                } else if (roll < 0.78f) {
                    drop.resource = ResourceId::Stone;
                    drop.block = BlockId::Stone;
                    drop.scale = glm::vec3{0.28f, 0.18f, 0.26f};
                    drop.halfHeight = 0.09f;
                } else {
                    drop.resource = ResourceId::Flint;
                    drop.block = BlockId::DeepStone;
                    drop.scale = glm::vec3{0.20f, 0.14f, 0.30f};
                    drop.halfHeight = 0.07f;
                }
                drop.position = glm::vec3{fx, *hmY + drop.halfHeight, fz};
                registry_.emplace<DroppedItem>(registry_.create(), drop);
            }
        }
    }
}

void App::syncBouldersWithWorld() {
    if (!world_ || !world_->isHeightmapMode() || prefabEditorMode_ || activeLayer_.type != WorldLayerType::Overworld) {
        return;
    }
    const auto& ctrl = registry_.get<PlayerController>(playerEntity_);
    const i32 pcx = floorDivChunk(static_cast<i32>(std::floor(ctrl.body.position.x)));
    const i32 pcz = floorDivChunk(static_cast<i32>(std::floor(ctrl.body.position.z)));
    const f32 seaY = world_->waterLevelY();

    constexpr i32 kBoulderChunkRadius = 3; // 7x7 chunk area (~112m x 112m) around player
    for (i32 dz = -kBoulderChunkRadius; dz <= kBoulderChunkRadius; ++dz) {
        for (i32 dx = -kBoulderChunkRadius; dx <= kBoulderChunkRadius; ++dx) {
            const i32 cx = pcx + dx;
            const i32 cz = pcz + dz;
            const u64 colKey = makeTerrainGridKey(cx, cz);
            if (boulderColumns_.contains(colKey)) {
                continue;
            }
            const f32 baseX = static_cast<f32>(cx * kChunkSize);
            const f32 baseZ = static_cast<f32>(cz * kChunkSize);
            if (!world_->isHeightmapLoaded(baseX + 8.0f, baseZ + 8.0f)) {
                continue;
            }
            boulderColumns_.insert(colKey);

            u32 rng = static_cast<u32>(config_.world.seed) * 2246822519U ^
                      static_cast<u32>(cx) * 3266489917U ^
                      static_cast<u32>(cz) * 668265263U;
            auto nextFloat = [&rng]() noexcept -> f32 {
                rng = rng * 1664525U + 1013904223U;
                return static_cast<f32>((rng >> 8U) & 0xFFFFU) / 65535.0f;
            };

            // ~65% of chunks get 1 boulder, ~20% get 2 boulders
            const f32 spawnRoll = nextFloat();
            const i32 targetCount = (spawnRoll < 0.25f) ? 0 : ((spawnRoll < 0.80f) ? 1 : 2);
            for (i32 i = 0; i < targetCount; ++i) {
                const u64 bKey = (colKey << 3U) | static_cast<u64>(i & 7);
                if (brokenBoulderKeys_.contains(bKey)) {
                    continue;
                }
                const f32 fx = baseX + 2.5f + nextFloat() * static_cast<f32>(kChunkSize - 5);
                const f32 fz = baseZ + 2.5f + nextFloat() * static_cast<f32>(kChunkSize - 5);
                const auto hmY = world_->sampleHeightmapY(fx, fz);
                if (!hmY.has_value() || *hmY < seaY + 0.55f) {
                    continue;
                }
                // Skip overly steep vertical cliffs
                const auto hE = world_->sampleHeightmapY(fx + 1.0f, fz);
                const auto hN = world_->sampleHeightmapY(fx, fz + 1.0f);
                if (hE && hN && (std::abs(*hE - *hmY) > 1.25f || std::abs(*hN - *hmY) > 1.25f)) {
                    continue;
                }
                // Avoid overlapping standing trees
                bool nearTree = false;
                for (const auto [te, tr] : registry_.view<const TreeEntity>().each()) {
                    (void)te;
                    const f32 tdx = tr.basePos.x - fx;
                    const f32 tdz = tr.basePos.z - fz;
                    if (tdx * tdx + tdz * tdz < 2.8f * 2.8f) {
                        nearTree = true;
                        break;
                    }
                }
                if (nearTree) {
                    continue;
                }

                const f32 radius = 0.85f + nextFloat() * 0.80f; // 0.85m .. 1.65m large boulders
                const u32 bSeed = rng ^ (static_cast<u32>(i + 1) * 0x85EBCA6BU);
                const f32 tone = 0.90f + nextFloat() * 0.22f;

                // Surface Outcrop Signposting: check if a geological ore vein runs underneath!
                const SurfaceSample surf = world_->sampleTerrainSurface(fx, fz);
                const OreSample outcropOre = world_->sampleOreVein(fx, *hmY - 2.2f, fz, *hmY, surf.biome);
                ResourceId dropRes = ResourceId::Stone;
                glm::vec3 outerCol{0.42f, 0.44f, 0.47f};
                glm::vec3 innerCol{0.68f, 0.70f, 0.73f};
                if (surf.biome == BiomeId::Desert || surf.biome == BiomeId::Savanna) {
                    outerCol = {0.62f, 0.48f, 0.36f};
                    innerCol = {0.78f, 0.62f, 0.46f};
                } else if (surf.biome == BiomeId::RedwoodForest || surf.biome == BiomeId::Swamp) {
                    outerCol = {0.34f, 0.39f, 0.34f};
                    innerCol = {0.58f, 0.62f, 0.56f};
                }
                if (outcropOre.ore != ResourceId::None) {
                    dropRes = outcropOre.ore;
                    switch (dropRes) {
                        case ResourceId::Coal:
                            outerCol = {0.22f, 0.23f, 0.25f};
                            innerCol = {0.10f, 0.11f, 0.13f};
                            break;
                        case ResourceId::CopperOre:
                            outerCol = {0.38f, 0.44f, 0.39f};
                            innerCol = {0.88f, 0.48f, 0.22f};
                            break;
                        case ResourceId::TinOre:
                            outerCol = {0.48f, 0.50f, 0.53f};
                            innerCol = {0.68f, 0.72f, 0.76f};
                            break;
                        case ResourceId::IronOre:
                            outerCol = {0.44f, 0.36f, 0.34f};
                            innerCol = {0.72f, 0.76f, 0.82f};
                            break;
                        case ResourceId::SilverOre:
                            outerCol = {0.58f, 0.64f, 0.72f};
                            innerCol = {0.88f, 0.94f, 1.00f};
                            break;
                        case ResourceId::GoldOre:
                            outerCol = {0.72f, 0.66f, 0.54f};
                            innerCol = {0.98f, 0.80f, 0.24f};
                            break;
                        default:
                            break;
                    }
                }

                BoulderEntity boulder{};
                boulder.key = bKey;
                boulder.basePos = glm::vec3{fx, *hmY + radius * 0.38f, fz};
                boulder.radius = radius;
                boulder.seed = bSeed;
                boulder.maxHp = (radius > 1.25f) ? 4 : 3;
                boulder.hp = boulder.maxHp;
                boulder.dropResource = dropRes;
                boulder.outerColor = outerCol * tone;
                boulder.innerColor = innerCol * tone;
                boulder.cpuMesh = makeBoulderSliceMesh(radius, bSeed, 0U);
                boulder.gpuMesh = renderer_->uploadSlicedMesh(boulder.cpuMesh);
                if (!boulder.gpuMesh.empty()) {
                    registry_.emplace<BoulderEntity>(registry_.create(), std::move(boulder));
                }
            }
        }
    }
}

void App::updateBoulders(f32 dt) {
    for (const auto [e, b] : registry_.view<BoulderEntity>().each()) {
        (void)e;
        if (b.shakeTimer > 0.0f) {
            b.shakeTimer = std::max(0.0f, b.shakeTimer - dt);
        }
    }
}

bool App::tryMineTargetedBoulder() {
    if (activeLayer_.type != WorldLayerType::Overworld) {
        return false;
    }
    const auto& camTransform = registry_.get<Transform>(playerEntity_);
    const glm::vec3 rayOrigin = camTransform.position;
    const glm::vec3 rayDir = glm::normalize(camTransform.forward());

    f32 bestDist = 5.8f;
    entt::entity hitEnt{entt::null};
    glm::vec3 hitPoint{0.0f};
    for (const auto [e, b] : registry_.view<BoulderEntity>().each()) {
        const glm::vec3 oc = rayOrigin - b.basePos;
        const f32 halfB = glm::dot(oc, rayDir);
        const f32 rHit = b.radius * 1.08f;
        const f32 c = glm::dot(oc, oc) - rHit * rHit;
        const f32 disc = halfB * halfB - c;
        if (disc < 0.0f) {
            continue;
        }
        const f32 t = -halfB - std::sqrt(disc);
        if (t > 0.0f && t < bestDist) {
            bestDist = t;
            hitEnt = e;
            hitPoint = rayOrigin + rayDir * t;
        }
    }
    if (hitEnt == entt::null) {
        return false;
    }

    auto& boulder = registry_.get<BoulderEntity>(hitEnt);
    boulder.shakeTimer = 0.16f;

    // Pre-fracture on first hit so every pickaxe swing pops off real Voronoi stone shards one-by-one!
    if (!boulder.fractured) {
        const i32 shardCount = (boulder.radius > 1.25f) ? 8 : 6;
        const std::vector<VoronoiShard> shards =
            voronoiFractureMesh(boulder.cpuMesh, shardCount, boulder.seed, 1U);
        boulder.remainingShards.reserve(shards.size());
        for (const VoronoiShard& sh : shards) {
            if (sh.mesh.empty()) {
                continue;
            }
            SlicedMeshGpu gpu = renderer_->uploadSlicedMesh(sh.mesh);
            if (!gpu.empty()) {
                boulder.remainingShards.push_back(BoulderShardSlot{
                    sh.centroid, sh.boundingRadius, sh.mesh, std::move(gpu)});
            }
        }
        boulder.fractured = true;
    }

    // Spawn crisp stone chips on every pickaxe impact
    std::vector<glm::vec3> chips;
    chips.reserve(8U);
    for (i32 i = 0; i < 8; ++i) {
        const f32 a = static_cast<f32>(i) * 0.785398f;
        chips.push_back(hitPoint + glm::vec3{std::cos(a) * 0.14f, std::sin(a) * 0.12f, std::sin(a * 1.7f) * 0.14f});
    }
    spawnWoodDebrisChips(chips, hitPoint);

    // Pop 1 shard (or 2 on larger boulders) closest to the pickaxe hit point right away!
    const i32 popCount = (boulder.remainingShards.size() > 5U) ? 2 : 1;
    u32 rng = boulder.seed ^ static_cast<u32>(boulder.remainingShards.size() * 2654435761U);
    auto nextF = [&rng]() noexcept -> f32 {
        rng = rng * 1664525U + 1013904223U;
        return static_cast<f32>((rng >> 8U) & 0xFFFFU) / 65535.0f;
    };
    for (i32 pi = 0; pi < popCount && !boulder.remainingShards.empty(); ++pi) {
        std::size_t bestIdx = 0U;
        f32 bestD2 = 1e9f;
        for (std::size_t si = 0; si < boulder.remainingShards.size(); ++si) {
            const glm::vec3 wp = boulder.basePos + boulder.remainingShards[si].centroid;
            const glm::vec3 d = wp - hitPoint;
            const f32 d2 = glm::dot(d, d);
            if (d2 < bestD2) {
                bestD2 = d2;
                bestIdx = si;
            }
        }
        BoulderShardSlot slot = std::move(boulder.remainingShards[bestIdx]);
        boulder.remainingShards.erase(boulder.remainingShards.begin() + static_cast<std::ptrdiff_t>(bestIdx));

        const glm::vec3 worldCenter = boulder.basePos + slot.centroid;
        glm::vec3 outDir = slot.centroid;
        if (glm::length(outDir) < 1e-4f) {
            outDir = glm::vec3{nextF() - 0.5f, 0.5f, nextF() - 0.5f};
        }
        outDir = glm::normalize(outDir);

        DroppedItem drop{};
        drop.resource = boulder.dropResource;
        drop.block = BlockId::Stone;
        drop.amount = 1;
        drop.position = worldCenter;
        drop.velocity = outDir * (1.8f + nextF() * 1.4f) + glm::vec3{0.0f, 2.0f + nextF() * 1.2f, 0.0f};
        drop.angularVel = glm::vec3{(nextF() - 0.5f) * 5.0f, (nextF() - 0.5f) * 5.0f, (nextF() - 0.5f) * 5.0f};
        drop.scale = glm::vec3{slot.boundingRadius * 1.35f};
        drop.halfHeight = std::max(0.10f, slot.boundingRadius * 0.62f);
        drop.onGround = false;
        drop.light = boulder.light;

        const entt::entity shardEnt = registry_.create();
        registry_.emplace<DroppedItem>(shardEnt, drop);
        registry_.emplace<DroppedShardMesh>(
            shardEnt,
            DroppedShardMesh{std::move(slot.gpuMesh), boulder.outerColor, boulder.innerColor});
    }

    if (boulder.remainingShards.empty()) {
        brokenBoulderKeys_.insert(boulder.key);
        chat_.addMessage("Boulder cleared! Press [F] to pick up stone shards.", glm::vec3{0.82f, 0.86f, 0.92f}, elapsedSec_);
        registry_.destroy(hitEnt);
    }
    return true;
}

void App::updateDroppedItems(f32 dt) {
    const auto& camTransform = registry_.get<Transform>(playerEntity_);
    const glm::vec3 rayOrigin = camTransform.position;
    const glm::vec3 rayDir = glm::normalize(camTransform.forward());
    constexpr f32 kPickupReach = 5.2f;
    f32 bestHitDist = kPickupReach;
    entt::entity bestDrop = entt::null;

    auto view = registry_.view<DroppedItem>();
    for (const auto [e, drop] : view.each()) {
        drop.ageSec += dt;
        drop.highlighted = false;

        drop.velocity.y = std::max(drop.velocity.y - 16.0f * dt, -18.0f);
        bool inWater = false;
        if (world_->isHeightmapMode()) {
            const WaterFlowSample flow = world_->sampleWaterFlow(drop.position.x, drop.position.z);
            if (flow.loaded && flow.waterDepth >= 0.14f && drop.position.y <= flow.surfaceY + 0.08f) {
                inWater = true;
                const f32 buoyTarget = flow.surfaceY - 0.05f;
                const f32 sub = std::clamp(buoyTarget - drop.position.y, 0.0f, 0.8f);
                drop.velocity.y = std::clamp(drop.velocity.y + (18.0f + sub * 24.0f) * dt, -2.5f, 2.5f);
                const glm::vec2 targetVel = flow.velocityXZ * 0.85f;
                const f32 drag = 1.0f - std::exp(-5.0f * dt);
                drop.velocity.x += (targetVel.x - drop.velocity.x) * drag;
                drop.velocity.z += (targetVel.y - drop.velocity.z) * drag;
            }
        }
        drop.position += drop.velocity * dt;
        drop.yawRad += drop.angularVel.y * dt;
        drop.pitchRad += drop.angularVel.x * dt;
        drop.rollRad += drop.angularVel.z * dt;
        drop.onGround = false;

        // Heightmap / Mine Dual Heightmap / Build floor / Crisp block floor resting collision
        if (drop.velocity.y <= 0.0f) {
            if (world_->isHeightmapMode() || world_->isDualHeightmapMode()) {
                std::optional<f32> floorY = world_->isDualHeightmapMode()
                    ? world_->sampleMineFloorY(drop.position.x, drop.position.z)
                    : world_->sampleHeightmapY(drop.position.x, drop.position.z);
                if (!buildPieces_.empty()) {
                    if (const auto buildY = sampleBuildSupportY(
                            drop.position.x, drop.position.y + 0.16f, drop.position.z, buildPieces_);
                        buildY.has_value()) {
                        floorY = floorY.has_value() ? std::max(*floorY, *buildY) : buildY;
                    }
                }
                if (floorY.has_value() && (drop.position.y - drop.halfHeight) <= *floorY) {
                    drop.position.y = *floorY + drop.halfHeight;
                    drop.onGround = true;
                    if (drop.velocity.y < -1.1f) {
                        drop.velocity.y = -drop.velocity.y * 0.26f;
                        drop.angularVel *= 0.55f;
                    } else {
                        drop.velocity.y = 0.0f;
                        drop.angularVel *= 0.25f;
                    }
                    const f32 fric = inWater ? 0.92f : 0.72f;
                    drop.velocity.x *= fric;
                    drop.velocity.z *= fric;
                }
            } else {
                const auto smoothFloor = sampleSmoothSurfaceY(
                    drop.position.x,
                    drop.position.y - drop.halfHeight,
                    drop.position.z,
                    [this](i32 wx, i32 wy, i32 wz) noexcept {
                        return world_->getBlock(wx, wy, wz);
                    },
                    2);
                if (smoothFloor.has_value() && (drop.position.y - drop.halfHeight) <= *smoothFloor) {
                    drop.position.y = *smoothFloor + drop.halfHeight;
                    drop.onGround = true;
                    drop.velocity.y = (drop.velocity.y < -1.1f) ? (-drop.velocity.y * 0.26f) : 0.0f;
                    drop.velocity.x *= 0.72f;
                    drop.velocity.z *= 0.72f;
                    drop.angularVel *= 0.35f;
                } else {
                    const i32 bx = static_cast<i32>(std::floor(drop.position.x));
                    const i32 by = static_cast<i32>(std::floor(drop.position.y - drop.halfHeight));
                    const i32 bz = static_cast<i32>(std::floor(drop.position.z));
                    const BlockId floorBlock = world_->getBlock(bx, by, bz);
                    if (isCollidable(floorBlock) && !isSmoothTerrain(floorBlock)) {
                        const f32 topY = static_cast<f32>(by) + blockTopHeight(floorBlock);
                        if ((drop.position.y - drop.halfHeight) <= topY) {
                            drop.position.y = topY + drop.halfHeight;
                            drop.onGround = true;
                            drop.velocity.y = (drop.velocity.y < -1.1f) ? (-drop.velocity.y * 0.26f) : 0.0f;
                            drop.velocity.x *= 0.72f;
                            drop.velocity.z *= 0.72f;
                            drop.angularVel *= 0.35f;
                        }
                    }
                }
            }
        }

        // Settle logs flat onto the ground instead of hovering or spinning forever
        if (drop.onGround) {
            const f32 settle = 1.0f - std::exp(-10.0f * dt);
            drop.pitchRad *= (1.0f - settle);
            drop.rollRad *= (1.0f - settle);
        }

        // Ray-sphere test from crosshair to highlight physical item for [F] pickup
        const glm::vec3 oc = drop.position - rayOrigin;
        const f32 proj = glm::dot(oc, rayDir);
        if (proj > 0.0f && proj < bestHitDist) {
            const f32 perpSq = glm::dot(oc, oc) - proj * proj;
            constexpr f32 kHitRadius = 0.44f;
            if (perpSq <= kHitRadius * kHitRadius) {
                bestHitDist = proj;
                bestDrop = e;
            }
        }
    }

    targetedDrop_ = bestDrop;
    if (targetedDrop_ != entt::null && registry_.valid(targetedDrop_)) {
        registry_.get<DroppedItem>(targetedDrop_).highlighted = true;
    }
}

bool App::tryPickupTargetedDrop() {
    if (targetedDrop_ == entt::null || !registry_.valid(targetedDrop_)) {
        return false;
    }
    const auto& drop = registry_.get<DroppedItem>(targetedDrop_);
    const i32 amt = drop.amount;
    const ResourceId res = (drop.resource != ResourceId::None)
        ? drop.resource
        : ((drop.block == BlockId::Wood) ? ResourceId::Wood : blockToResource(drop.block));
    const ResourceId targetRes = (res == ResourceId::None) ? ResourceId::Wood : res;
    if (targetRes == ResourceId::WoodPlank && drop.hasSpeciesColor) {
        hasLastPlankSpecies_ = true;
        lastPlankSpecies_ = drop.species;
        lastPlankSeed_ = drop.treeSeed;
    }
    inventory_.addResource(targetRes, amt);
    registry_.destroy(targetedDrop_);
    targetedDrop_ = entt::null;

    char buf[96]{};
    std::snprintf(buf, sizeof(buf), "+%d %s (Total: %d)",
                  amt, resourceName(targetRes), inventory_.getResource(targetRes));
    chat_.addMessage(buf, glm::vec3{0.82f, 0.95f, 0.55f}, elapsedSec_);
    return true;
}

void App::handleBlockEditing(f32 dt) {
    const auto& transform = registry_.get<Transform>(playerEntity_);
    const auto& ctrl = registry_.get<PlayerController>(playerEntity_);

    const bool impactNow = std::exchange(swingImpactPending_, false);

    if (world_->isDualHeightmapMode()) {
        targetedHit_.reset();
        terrainHit_.reset();
        buildPreview_.reset();
        breakCooldown_ = std::max(0.0f, breakCooldown_ - dt);
        placeCooldown_ = std::max(0.0f, placeCooldown_ - dt);
        const bool canMine = mouseCaptured_ && !mainMenuUi_.isOpen() && !chat_.isOpen() &&
                             !worldGenUi_.isOpen() && !craftUi_.isOpen() && !colonyUi_.isOpen() &&
                             !storageUi_.isOpen() && !buildWheelUi_.isOpen();
        const ToolType activeTool = toolForHotbarSlot(ctrl.hotbarIndex);
        if (canMine && impactNow && activeTool != ToolType::Torch) {
            tryMineCavernWall();
        }
        return;
    }

    if (world_->isHeightmapMode()) {
        targetedHit_.reset();
        if (const auto ch = world_->raycastCarveOrHeightmap(
                transform.position,
                transform.forward(),
                std::max(ctrl.reachDistance, 14.0f))) {
            terrainHit_ = TerrainRaycastHit{ch->point, ch->normal, ch->distance};
        } else {
            terrainHit_.reset();
        }

        breakCooldown_ = std::max(0.0f, breakCooldown_ - dt);
        placeCooldown_ = std::max(0.0f, placeCooldown_ - dt);

        // Highlight whichever Blueprint the player is aiming at (for [E] deposit / [X] remove)
        for (const auto [be, bp] : registry_.view<BuildBlueprintEntity>().each()) {
            (void)be;
            bp.highlighted = false;
        }
        if (const auto bpHit = raycastBlueprints(transform.position, transform.forward(), 7.5f); bpHit.has_value()) {
            registry_.get<BuildBlueprintEntity>(*bpHit).highlighted = true;
        }

        if (buildMode_) {
            // Merge placed pieces + any legacy pending blueprints
            std::unordered_map<BuildCellKey, BuildPieceData, BuildCellKeyHash> combined = buildPieces_;
            for (const auto [be, bp] : registry_.view<const BuildBlueprintEntity>().each()) {
                (void)be;
                BuildPieceData stub{};
                stub.key = bp.key;
                stub.material = bp.material;
                stub.worldCenter = bp.worldCenter;
                stub.yawRad = bp.yawRad;
                stub.woodCost = bp.requiredCount;
                combined.emplace(bp.key, stub);
            }
            // Carrying a log in Build Mode automatically places vertical Pillars
            // and snaps horizontal Beams when aiming at a Pillar corner (with dashed white arrow)!
            const BuildPieceType previewType = (ctrl.carriedLogCount > 0)
                ? BuildPieceType::Pillar
                : activeBuildType_;
            buildPreview_ = computeBuildPlacement(
                transform.position,
                transform.forward(),
                14.0f,
                previewType,
                buildRotOffset_,
                [this](f32 wx, f32 wz) noexcept {
                    return world_->sampleHeightmapY(wx, wz);
                },
                combined);
        } else {
            buildPreview_.reset();
        }

        const ToolType activeTool = toolForHotbarSlot(ctrl.hotbarIndex);
        if (mouseCaptured_ && !buildMode_) {
            if (activeTool == ToolType::Axe) {
                if (impactNow) {
                    static_cast<void>(tryChopTargetedTree());
                }
            } else if (activeTool == ToolType::Chisel) {
                if (impactNow) {
                    tryDemolishBuildPiece(true);
                }
            } else if (activeTool == ToolType::Pickaxe) {
                if (impactNow) {
                    if (!tryMineTargetedBoulder() && !tryChopTargetedTree() && terrainHit_.has_value()) {
                        static constexpr std::array<f32, 4> kPickaxeRadii{0.50f, 0.75f, 1.00f, 1.50f};
                        const f32 radius = kPickaxeRadii[static_cast<std::size_t>(std::clamp(pickaxeRadiusIndex_, 0, 3))];
                        const glm::vec3 carveCenter = terrainHit_->point - terrainHit_->normal * (radius * 0.35f);

                        // Prevent carving directly underneath placed build pieces or storage crates (1m guard)
                        bool blockedByStructure = false;
                        for (const auto& [bKey, bPiece] : buildPieces_) {
                            (void)bKey;
                            const glm::vec3 bp = bPiece.worldCenter;
                            const f32 dx = carveCenter.x - bp.x;
                            const f32 dz = carveCenter.z - bp.z;
                            const f32 dy = bp.y - carveCenter.y;
                            if (dx * dx + dz * dz < (radius + 2.2f) * (radius + 2.2f) && dy >= -0.5f && dy <= 1.2f) {
                                blockedByStructure = true;
                                break;
                            }
                        }
                        if (!blockedByStructure) {
                            // Option A: Overworld uses pure seamless 2.5D Heightmap digging (no 3D carve seams!).
                            const f32 digRadius = std::max(1.25f, radius * 1.45f);
                            const bool dug = world_->applyTerraformBrush(
                                terrainHit_->point.x,
                                terrainHit_->point.z,
                                digRadius,
                                TerraformMode::Lower,
                                0.72f,
                                ctrl.body.position.y,
                                registry_,
                                *renderer_,
                                kMaxDigDepth);
                            if (dug) {
                                mapDirty_ = true;
                                const SurfaceSample surf = world_->sampleTerrainSurface(terrainHit_->point.x, terrainHit_->point.z);
                                const OreSample ore = world_->sampleOreVein(
                                    terrainHit_->point.x,
                                    terrainHit_->point.y - 1.5f,
                                    terrainHit_->point.z,
                                    static_cast<f32>(surf.baseHeight),
                                    surf.biome);
                                const ResourceId reward = (ore.ore != ResourceId::None) ? ore.ore : ResourceId::Stone;
                                inventory_.addResource(reward, 1);
                                if (reward != ResourceId::Stone) {
                                    char oreBuf[64]{};
                                    std::snprintf(oreBuf, sizeof(oreBuf), "Mined %s vein! (+1)", resourceName(reward));
                                    chat_.addMessage(oreBuf, glm::vec3{0.96f, 0.84f, 0.44f}, elapsedSec_);
                                }
                                std::vector<glm::vec3> chipPos;
                                chipPos.reserve(6);
                                for (i32 ci = 0; ci < 6; ++ci) {
                                    const f32 a = static_cast<f32>(ci) * 1.0472f;
                                    chipPos.push_back(terrainHit_->point + glm::vec3{
                                        std::cos(a) * radius * 0.35f,
                                        0.15f + static_cast<f32>(ci % 2) * 0.18f,
                                        std::sin(a) * radius * 0.35f,
                                    });
                                }
                                spawnWoodDebrisChips(chipPos, terrainHit_->point);
                            }
                        }
                    }
                }
            } else if (activeTool == ToolType::Shovel) {
                if (impactNow) {
                    if (!tryChopTargetedTree() && terrainHit_.has_value()) {
                        if (shovelTillMode_) {
                            if (tryTillPlotAt(terrainHit_->point)) {
                                breakCooldown_ = 0.14f;
                            }
                        } else {
                        const TerraformMode mode = shovelFlattenMode_
                            ? TerraformMode::Flatten
                            : TerraformMode::Lower;
                        const f32 strength = (mode == TerraformMode::Flatten) ? 0.58f : 0.55f;
                        if (world_->applyTerraformBrush(
                                terrainHit_->point.x,
                                terrainHit_->point.z,
                                terraformBrushRadius_,
                                mode,
                                strength,
                                ctrl.body.position.y,
                                registry_,
                                *renderer_,
                                kSoilDigDepth)) {
                            mapDirty_ = true;
                            if (mode == TerraformMode::Lower) {
                                if (terrainHit_->point.y <= world_->waterLevelY() + 3.2f) {
                                    inventory_.addResource(ResourceId::Clay, 1);
                                    if (!noticedClayOnce_) {
                                        noticedClayOnce_ = true;
                                        chat_.addMessage(
                                            "Found Clay! Press [P] for Forming Plate, [K] for Kiln",
                                            glm::vec3{0.92f, 0.78f, 0.62f},
                                            elapsedSec_);
                                    }
                                } else {
                                    inventory_.addResource(ResourceId::Dirt, 1);
                                }
                            }
                        }
                    }
                }
                }
                if (rightMouseHeld_ && placeCooldown_ <= 0.0f && terrainHit_.has_value()) {
                    if (shovelTillMode_) {
                        if (tryInteractFarmland(terrainHit_->point)) {
                            placeCooldown_ = 0.22f;
                        }
                    } else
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
    if (world_->config().useSurfaceNets &&
        world_->config().layer.type == WorldLayerType::Overworld) {
        targetedHit_ = raycastSolidityField(
            transform.position,
            transform.forward(),
            ctrl.reachDistance,
            [this](f32 wx, f32 wy, f32 wz) noexcept {
                return world_->sampleSolidity(wx, wy, wz);
            },
            [this](i32 wx, i32 wy, i32 wz) noexcept {
                return world_->getBlock(wx, wy, wz);
            },
            [this](i32 wx, i32 wy, i32 wz) noexcept {
                return world_->hasPartialVoronoi(wx, wy, wz);
            });
    } else {
        targetedHit_ = raycastVoxels(
            transform.position,
            transform.forward(),
            ctrl.reachDistance,
            [this](i32 wx, i32 wy, i32 wz) noexcept {
                return world_->getBlock(wx, wy, wz);
            });
    }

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
        const MineBiome biome = mineBiomeForFloor(activeLayer_.floor);
        std::snprintf(
            title,
            sizeof(title),
            "Voxel Game | %.0f FPS | [MINE LAYER %d • %s | %s] | %s | Pos (%.1f, %.1f, %.1f) | Chunks %u/%u | Tris %u",
            static_cast<f64>(fps),
            activeLayer_.floor,
            mineBiomeName(biome),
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
            "Voxel Game | %.0f FPS | [%s Lv.%d-%d | %s/%s%s%s] | %s | Wood:%d | Pos (%.1f, %.1f, %.1f) | Chunks %u/%u | Tris %u",
            static_cast<f64>(fps),
            reg.name,
            reg.levelMin,
            reg.levelMax,
            modeStr,
            dayNight_.phaseName(),
            weather_.isRaining() ? "/" : "",
            weather_.isRaining() ? weather_.modeName() : "",
            clockBuf,
            inventory_.getResource(ResourceId::Wood),
            static_cast<f64>(pos.x),
            static_cast<f64>(pos.y),
            static_cast<f64>(pos.z),
            renderStats.chunksDrawn,
            renderStats.chunksTotal,
            renderStats.trianglesDrawn);
    }
    SDL_SetWindowTitle(window_.get(), title);
}

i32 App::runAnimPreview() {
    std::error_code ec;
    std::filesystem::create_directories(config_.previewAnimDir, ec);
    config_.world.horizontalRadius = 4;
    beginWorldSession(GameMode::Overworld, false);
    screen_ = AppScreen::Playing;
    mainMenuUi_.setOpen(false);
    setMouseCaptured(false);

    auto& ctrl = registry_.get<PlayerController>(playerEntity_);
    auto& cam = registry_.get<Transform>(playerEntity_);
    cam.yawDeg = 0.0f;
    cam.pitchDeg = -8.0f;

    // Pump world loading briefly so grass terrain & sky render cleanly behind the arms
    for (int i = 0; i < 12; ++i) {
        (void)world_->update(cam.position, registry_, *renderer_, cam.forward());
    }
    if (const auto fy = world_->sampleHeightmapY(ctrl.body.position.x, ctrl.body.position.z); fy.has_value()) {
        ctrl.body.position.y = *fy + 0.05f;
        cam.position = ctrl.body.eyePosition();
    }

    // Spawn a resting felled tree with attached foliage canopy right in front of the player
    {
        const glm::vec3 treeBase = ctrl.body.position + glm::vec3{0.0f, 0.0f, -5.5f};
        FelledLogEntity fle{};
        fle.log = makeFelledTrunkFromTree(
            treeBase, 4.6f, 0.28f, glm::vec2{1.0f, 0.2f}, 4, TreeSpecies::Oak, 1, true);
        fle.hasCanopy = true;
        fle.canopySkeleton = buildDynamicTreeSkeleton(TreeSpecies::Oak, 1337U, 1.0f, 1.0f);
        fle.canopyYawRad = 0.4f;
        fle.canopyGrowth = 1.0f;
        for (int s = 0; s < 140; ++s) {
            stepFelledLogPhysics(fle.log, 0.016f,
                [this](f32 wx, f32 wz) noexcept { return world_->sampleHeightmapY(wx, wz); });
        }
        registry_.emplace<FelledLogEntity>(registry_.create(), std::move(fle));
    }

    auto captureShot = [&](const char* filename, u32 hotbarSlot, SwingPhase phase, f32 progress, bool thirdPerson) {
        ctrl.hotbarIndex = hotbarSlot;
        ctrl.thirdPerson = thirdPerson;
        ctrl.holdStyle = toolHoldStyle(toolForHotbarSlot(hotbarSlot));
        ctrl.swing = SwingState{};
        ctrl.swing.phase = phase;
        ctrl.swing.phaseProgress = progress;
        ctrl.actionBlend = (phase != SwingPhase::Idle) ? 1.0f : 0.0f;
        ctrl.actionPhase = 0.0f;

        DaylightState dl{};
        dl.skyColor = glm::vec3{0.56f, 0.78f, 0.96f};
        dl.sunDir = glm::normalize(glm::vec3{0.45f, 0.82f, 0.35f});
        dl.sunIntensity = 1.0f;
        dl.waterLevel = world_->waterLevelY();
        dl.snowLevel = static_cast<f32>(world_->snowLevel());
        dl.fogStart = 120.0f;
        dl.fogEnd = 240.0f;
        const HotbarHudState hud{
            inventory_.toMaterialsSnapshot(), true, false, false, chiselSizeIndex_, mineShaftCount_, torchCount_,
            activeBuildType_, activeBuildMaterial_, &inventory_, cursorHeldItem_,
        };
        (void)renderer_->renderFrame(
            registry_, playerEntity_, viewportWidth_, viewportHeight_,
            false, std::nullopt, true, false, dl, nullptr, 1.2, false,
            nullptr, std::nullopt, nullptr, std::nullopt, &hud);
        glFinish();

        const i32 w = viewportWidth_;
        const i32 h = viewportHeight_;
        std::vector<u8> raw(static_cast<std::size_t>(w * h * 4));
        std::vector<u8> flipped(raw.size());
        glPixelStorei(GL_PACK_ALIGNMENT, 1);
        glReadPixels(0, 0, w, h, GL_RGBA, GL_UNSIGNED_BYTE, raw.data());
        for (i32 y = 0; y < h; ++y) {
            const std::size_t srcRow = static_cast<std::size_t>(h - 1 - y) * static_cast<std::size_t>(w * 4);
            const std::size_t dstRow = static_cast<std::size_t>(y) * static_cast<std::size_t>(w * 4);
            std::copy_n(raw.data() + srcRow, static_cast<std::size_t>(w * 4), flipped.data() + dstRow);
        }
        UniqueSdlSurface surf(SDL_CreateSurfaceFrom(w, h, SDL_PIXELFORMAT_RGBA32, flipped.data(), w * 4));
        if (surf) {
            const std::filesystem::path outPath = config_.previewAnimDir / filename;
            if (!SDL_SavePNG(surf.get(), outPath.string().c_str())) {
                std::filesystem::path bmpPath = outPath;
                bmpPath.replace_extension(".bmp");
                if (!SDL_SaveBMP(surf.get(), bmpPath.string().c_str())) {
                    std::fprintf(stderr, "Failed to save %s: %s\n", outPath.string().c_str(), SDL_GetError());
                }
            }
        } else {
            std::fprintf(stderr, "SDL_CreateSurfaceFrom failed: %s\n", SDL_GetError());
        }
        SDL_GL_SwapWindow(window_.get());
    };

    captureShot("01_2h_axe_idle.png",        0U, SwingPhase::Idle,   0.0f, false);
    captureShot("02_2h_axe_windup.png",      0U, SwingPhase::WindUp, 0.95f, false);
    captureShot("03_2h_axe_strike.png",      0U, SwingPhase::Strike, 0.85f, false);
    captureShot("04_2h_pickaxe_idle.png",    1U, SwingPhase::Idle,   0.0f, false);
    captureShot("05_chisel_hammer_idle.png", 3U, SwingPhase::Idle,   0.0f, false);
    captureShot("06_chisel_hammer_strike.png", 3U, SwingPhase::Strike, 0.85f, false);
    captureShot("07_1h_torch_idle.png",      7U, SwingPhase::Idle,   0.0f, false);
    captureShot("08_3p_2h_windup.png",       0U, SwingPhase::WindUp, 0.90f, true);
    std::printf("Saved 8 animation preview PNGs to %s\n", config_.previewAnimDir.string().c_str());
    return (glGetError() == GL_NO_ERROR) ? 0 : 1;
}

i32 App::runCarvePreview() {
    std::error_code ec;
    std::filesystem::create_directories(config_.previewCarveDir, ec);
    config_.world.horizontalRadius = 4;
    beginWorldSession(GameMode::Overworld, false);
    screen_ = AppScreen::Playing;
    mainMenuUi_.setOpen(false);
    setMouseCaptured(false);

    auto& ctrl = registry_.get<PlayerController>(playerEntity_);
    auto& cam = registry_.get<Transform>(playerEntity_);

    // Pump world loading so heightmap chunks around spawn are loaded & meshed
    for (int i = 0; i < 24; ++i) {
        (void)world_->update(cam.position, registry_, *renderer_, cam.forward());
    }

    // Use a guaranteed dry inland spot well above water level by scanning around spawn
    f32 hillX = ctrl.body.position.x;
    f32 hillZ = ctrl.body.position.z;
    f32 bestH = -1e9f;
    for (f32 dz = -18.0f; dz <= 18.0f; dz += 6.0f) {
        for (f32 dx = -18.0f; dx <= 18.0f; dx += 6.0f) {
            const f32 tx = ctrl.body.position.x + dx;
            const f32 tz = ctrl.body.position.z + dz;
            if (const auto h = world_->sampleHeightmapY(tx, tz); h.has_value() && *h > bestH) {
                bestH = *h;
                hillX = tx;
                hillZ = tz;
            }
        }
    }
    const f32 baseSurf = std::max(bestH, world_->waterLevelY() + 3.0f);

    // Build a clean steep mound centered at (hillX, hillZ) for a dramatic horizontal tunnel
    static_cast<void>(world_->applyTerraformBrush(
        hillX, hillZ, 10.0f, TerraformMode::Raise, 7.5f, baseSurf + 7.5f, registry_, *renderer_));
    static_cast<void>(world_->applyTerraformBrush(
        hillX, hillZ, 7.0f, TerraformMode::Raise, 5.5f, baseSurf + 9.0f, registry_, *renderer_));
    for (int i = 0; i < 6; ++i) {
        (void)world_->update(cam.position, registry_, *renderer_, cam.forward());
    }

    // 1. Carve a wide horizontal tunnel straight through the mound along X (hillX - 10 .. hillX + 10)
    const f32 tunnelZ = hillZ;
    const f32 tunnelY = baseSurf + 2.2f;
    u32 tunnelRemoved = 0;
    for (i32 step = -10; step <= 10; ++step) {
        const glm::vec3 p{hillX + static_cast<f32>(step), tunnelY, tunnelZ};
        tunnelRemoved += world_->applyCarveBrush(p, 1.50f, registry_, *renderer_).removedVoxels;
    }

    // 2. Carve a crisp vertical shaft right in front of the hill
    const f32 shaftX = hillX - 11.5f;
    const f32 shaftZ = hillZ + 6.5f;
    const f32 shaftTop = world_->sampleHeightmapY(shaftX, shaftZ).value_or(baseSurf);
    u32 shaftRemoved = 0;
    for (i32 step = 0; step <= 6; ++step) {
        const glm::vec3 p{shaftX, shaftTop - static_cast<f32>(step) * 0.85f, shaftZ};
        shaftRemoved += world_->applyCarveBrush(p, 1.25f, registry_, *renderer_).removedVoxels;
    }

    // Spawn a freshwater spring right at the tunnel entrance and step dynamic water so we visually verify tunnel flooding!
    const glm::vec3 springPos{hillX - 10.0f, tunnelY - 0.6f, tunnelZ};
    static_cast<void>(world_->spawnWaterSpring(springPos.x, springPos.z, tunnelY + 0.15f));
    const std::unordered_map<BuildCellKey, BuildPieceData, BuildCellKeyHash> emptyBuilds{};
    for (int wStep = 0; wStep < 80; ++wStep) {
        world_->stepDynamicWater(0.05f, registry_, *renderer_, emptyBuilds, nullptr, &springPos);
    }

    // Finish remeshing any adjacent dirty carved chunks
    for (int i = 0; i < 8; ++i) {
        (void)world_->update(cam.position, registry_, *renderer_, cam.forward());
    }

    std::printf("Carve preview: hill=(%.1f, %.1f, %.1f) tunnelRemoved=%u, shaftRemoved=%u\n",
        static_cast<double>(hillX), static_cast<double>(baseSurf), static_cast<double>(hillZ),
        tunnelRemoved, shaftRemoved);

    auto captureView = [&](const char* filename, const glm::vec3& eye, const glm::vec3& lookTarget) {
        cam.position = eye;
        const glm::vec3 d = glm::normalize(lookTarget - eye);
        cam.pitchDeg = glm::degrees(std::asin(std::clamp(d.y, -0.99f, 0.99f)));
        // Engine forward: (cos(yaw)*cos(pitch), sin(pitch), sin(yaw)*cos(pitch))
        cam.yawDeg = glm::degrees(std::atan2(d.z, d.x));
        ctrl.thirdPerson = false;
        ctrl.hotbarIndex = 1U; // Pickaxe
        ctrl.holdStyle = toolHoldStyle(ToolType::Pickaxe);
        ctrl.swing = SwingState{};

        DaylightState dl{};
        dl.skyColor = glm::vec3{0.56f, 0.78f, 0.96f};
        dl.sunDir = glm::normalize(glm::vec3{0.45f, 0.82f, 0.35f});
        dl.sunIntensity = 1.0f;
        dl.waterLevel = world_->waterLevelY();
        dl.snowLevel = static_cast<f32>(world_->snowLevel());
        dl.fogStart = 140.0f;
        dl.fogEnd = 280.0f;
        const HotbarHudState hud{
            inventory_.toMaterialsSnapshot(), true, false, false, chiselSizeIndex_, mineShaftCount_, torchCount_,
            activeBuildType_, activeBuildMaterial_, &inventory_, cursorHeldItem_,
        };
        (void)renderer_->renderFrame(
            registry_, playerEntity_, viewportWidth_, viewportHeight_,
            false, std::nullopt, false, false, dl, nullptr, 1.2, false,
            nullptr, std::nullopt, nullptr, std::nullopt, &hud);
        glFinish();

        const i32 w = viewportWidth_;
        const i32 h = viewportHeight_;
        std::vector<u8> raw(static_cast<std::size_t>(w * h * 4));
        std::vector<u8> flipped(raw.size());
        glPixelStorei(GL_PACK_ALIGNMENT, 1);
        glReadPixels(0, 0, w, h, GL_RGBA, GL_UNSIGNED_BYTE, raw.data());
        for (i32 y = 0; y < h; ++y) {
            const std::size_t srcRow = static_cast<std::size_t>(h - 1 - y) * static_cast<std::size_t>(w * 4);
            const std::size_t dstRow = static_cast<std::size_t>(y) * static_cast<std::size_t>(w * 4);
            std::copy_n(raw.data() + srcRow, static_cast<std::size_t>(w * 4), flipped.data() + dstRow);
        }
        UniqueSdlSurface surf(SDL_CreateSurfaceFrom(w, h, SDL_PIXELFORMAT_RGBA32, flipped.data(), w * 4));
        if (surf) {
            const std::filesystem::path outPath = config_.previewCarveDir / filename;
            if (!SDL_SavePNG(surf.get(), outPath.string().c_str())) {
                std::filesystem::path bmpPath = outPath;
                bmpPath.replace_extension(".bmp");
                if (!SDL_SaveBMP(surf.get(), bmpPath.string().c_str())) {
                    std::fprintf(stderr, "Failed to save %s: %s\n", outPath.string().c_str(), SDL_GetError());
                }
            }
        }
        SDL_GL_SwapWindow(window_.get());
    };

    captureView("01_tunnel_entrance.png",
        {hillX - 14.5f, tunnelY + 0.6f, tunnelZ},
        {hillX + 4.0f, tunnelY, tunnelZ});
    captureView("02_tunnel_inside.png",
        {hillX - 2.0f, tunnelY - 0.1f, tunnelZ},
        {hillX + 14.0f, tunnelY + 0.1f, tunnelZ});
    captureView("03_vertical_shaft.png",
        {shaftX + 2.2f, shaftTop + 3.2f, shaftZ + 2.2f},
        {shaftX, shaftTop - 2.8f, shaftZ});
    captureView("04_hillside_chunk_seam.png",
        {hillX - 9.0f, baseSurf + 11.5f, tunnelZ + 18.0f},
        {hillX, baseSurf + 2.5f, tunnelZ});

    std::printf("Saved 4 carve preview images to %s\n", config_.previewCarveDir.string().c_str());
    return (glGetError() == GL_NO_ERROR) ? 0 : 1;
}

i32 App::runTreesPreview() {
    std::error_code ec;
    std::filesystem::create_directories(config_.previewTreesDir, ec);
    config_.world.horizontalRadius = 4;
    beginWorldSession(GameMode::PrefabSuperflat, false);
    screen_ = AppScreen::Playing;
    mainMenuUi_.setOpen(false);
    setMouseCaptured(false);

    // Clear auto-generated trees and place all 10 species side-by-side in 2 clean rows!
    for (const entt::entity e : registry_.view<TreeEntity>()) {
        registry_.destroy(e);
    }

    auto& ctrl = registry_.get<PlayerController>(playerEntity_);
    auto& cam = registry_.get<Transform>(playerEntity_);
    for (int i = 0; i < 16; ++i) {
        (void)world_->update(cam.position, registry_, *renderer_, cam.forward());
    }
    const f32 baseX = ctrl.body.position.x;
    const f32 baseZ = ctrl.body.position.z;
    const f32 groundY = world_->sampleHeightmapY(baseX, baseZ).value_or(15.0f);

    const std::array<std::pair<TreeSpecies, u32>, 10> lineup{{
        {TreeSpecies::Oak,      101U},
        {TreeSpecies::Pine,     202U},
        {TreeSpecies::Birch,    3U},    // Golden Birch
        {TreeSpecies::Maple,    1U},    // Crimson Maple
        {TreeSpecies::Sakura,   5U},    // Soft Pink Sakura
        {TreeSpecies::Acacia,   606U},
        {TreeSpecies::Willow,   707U},
        {TreeSpecies::Redwood,  808U},
        {TreeSpecies::Cypress,  909U},
        {TreeSpecies::Deadwood, 1010U},
    }};
    for (std::size_t i = 0; i < lineup.size(); ++i) {
        const i32 row = static_cast<i32>(i / 5U);
        const i32 col = static_cast<i32>(i % 5U);
        const f32 tx = baseX + static_cast<f32>(col - 2) * 8.5f;
        const f32 tz = baseZ - 14.0f - static_cast<f32>(row) * 10.5f;
        const f32 ty = world_->sampleHeightmapY(tx, tz).value_or(groundY);
        TreeEntity te{};
        te.species = lineup[i].first;
        te.treeSeed = lineup[i].second;
        te.basePos = glm::vec3{tx, ty, tz};
        te.scale = 1.0f;
        te.growth = 1.0f;
        te.yawRad = static_cast<f32>(i) * 0.7f;
        te.skeleton = buildDynamicTreeSkeleton(te.species, static_cast<u32>(te.treeSeed), 1.0f, 1.0f);
        te.light = packLight(0, 0, 0, 15);
        registry_.emplace<TreeEntity>(registry_.create(), std::move(te));
    }

    auto captureView = [&](const char* filename, const glm::vec3& eye, const glm::vec3& lookTarget) {
        cam.position = eye;
        const glm::vec3 d = glm::normalize(lookTarget - eye);
        cam.pitchDeg = glm::degrees(std::asin(std::clamp(d.y, -0.99f, 0.99f)));
        cam.yawDeg = glm::degrees(std::atan2(d.z, d.x));
        ctrl.thirdPerson = false;

        DaylightState dl{};
        dl.skyColor = glm::vec3{0.56f, 0.78f, 0.96f};
        dl.sunDir = glm::normalize(glm::vec3{0.45f, 0.82f, 0.35f});
        dl.sunIntensity = 1.0f;
        dl.waterLevel = world_->waterLevelY();
        dl.snowLevel = static_cast<f32>(world_->snowLevel());
        dl.fogStart = 180.0f;
        dl.fogEnd = 360.0f;
        (void)renderer_->renderFrame(
            registry_, playerEntity_, viewportWidth_, viewportHeight_,
            false, std::nullopt, false, false, dl, nullptr, 1.2, false,
            nullptr, std::nullopt, nullptr, std::nullopt, nullptr);
        glFinish();

        const i32 w = viewportWidth_;
        const i32 h = viewportHeight_;
        std::vector<u8> raw(static_cast<std::size_t>(w * h * 4));
        std::vector<u8> flipped(raw.size());
        glPixelStorei(GL_PACK_ALIGNMENT, 1);
        glReadPixels(0, 0, w, h, GL_RGBA, GL_UNSIGNED_BYTE, raw.data());
        for (i32 y = 0; y < h; ++y) {
            const std::size_t srcRow = static_cast<std::size_t>(h - 1 - y) * static_cast<std::size_t>(w * 4);
            const std::size_t dstRow = static_cast<std::size_t>(y) * static_cast<std::size_t>(w * 4);
            std::copy_n(raw.data() + srcRow, static_cast<std::size_t>(w * 4), flipped.data() + dstRow);
        }
        UniqueSdlSurface surf(SDL_CreateSurfaceFrom(w, h, SDL_PIXELFORMAT_RGBA32, flipped.data(), w * 4));
        if (surf) {
            const std::filesystem::path outPath = config_.previewTreesDir / filename;
            if (!SDL_SavePNG(surf.get(), outPath.string().c_str())) {
                std::filesystem::path bmpPath = outPath;
                bmpPath.replace_extension(".bmp");
                static_cast<void>(SDL_SaveBMP(surf.get(), bmpPath.string().c_str()));
            }
        }
        SDL_GL_SwapWindow(window_.get());
    };

    captureView("01_front_row.png",
        {baseX, groundY + 6.5f, baseZ + 11.0f},
        {baseX, groundY + 4.5f, baseZ - 14.0f});
    captureView("02_overview_all_10.png",
        {baseX + 24.0f, groundY + 14.5f, baseZ + 10.0f},
        {baseX, groundY + 3.5f, baseZ - 18.0f});
    captureView("03_back_row_closeup.png",
        {baseX, groundY + 5.5f, baseZ - 4.0f},
        {baseX, groundY + 4.0f, baseZ - 24.5f});

    // 4. Close-up verification of real shader-carved V-notch on the ORIGINAL Oak trunk!
    {
        auto treeView = registry_.view<TreeEntity>();
        for (const auto [e, tr] : treeView.each()) {
            if (tr.species != TreeSpecies::Oak) continue;
            // 4. Close-up verification of REAL 3D CSG solid multi-angle carved Oak trunk!
            tr.hasChopNotch = true;
            tr.maxHp = 6;
            tr.hp = 2;
            tr.chopDirXZ = glm::vec2{0.25f, 0.968f};
            tr.chopHeightLocal = 0.80f;
            tr.chopNotches[0] = TreeEntity::ChopNotchSlot{true, glm::vec2{0.25f, 0.968f}, 0.80f, 3};
            tr.chopNotches[1] = TreeEntity::ChopNotchSlot{true, glm::vec2{-0.968f, 0.25f}, 0.52f, 2};
            {
                glm::vec3 segStart{0.0f};
                glm::vec3 segEnd{0.0f, 3.0f, 0.0f};
                f32 rBot = 0.40f;
                f32 rTop = 0.34f;
                for (const TreeBranchSegment& br : tr.skeleton.branches) {
                    if (br.depth == 0U) {
                        segStart = br.start;
                        segEnd = br.end;
                        rBot = br.radiusStart;
                        rTop = br.radiusEnd;
                        break;
                    }
                }
                const f32 segH = std::max(1.2f, glm::length(segEnd - segStart));
                SliceMesh prism = makeTaperedPrismSliceMesh(rBot, rTop, segH, 4);
                translateSliceMesh(prism, segStart);
                std::vector<WedgeNotch> notches{
                    WedgeNotch{tr.chopNotches[0].dirXZ, tr.chopNotches[0].heightLocal, rBot * 0.72f, 0.34f},
                    WedgeNotch{tr.chopNotches[1].dirXZ, tr.chopNotches[1].heightLocal, rBot * 0.56f, 0.32f},
                };
                const SliceMesh carved = carveWedgeNotches(prism, rBot, notches, 1U);
                tr.slicedTrunkMesh = renderer_->uploadSlicedMesh(carved);
                tr.hasSlicedTrunk = !tr.slicedTrunkMesh.empty();
            }
            captureView("04_chop_notch_closeup.png",
                tr.basePos + glm::vec3{-1.15f, 1.38f, 2.05f},
                tr.basePos + glm::vec3{0.0f, 1.10f, 0.0f});

            // 5. Close-up verification of angled Mesh-Sliced Stump + Matching Sliced Log!
            const f32 stumpH = 0.85f;
            const f32 r = std::max(0.28f, tr.skeleton.trunkColliderRadius);
            const SliceMesh prism = makeTaperedPrismSliceMesh(r * 1.14f, r * 0.94f, 2.8f, 4);
            const glm::vec3 cutN = glm::normalize(glm::vec3{0.42f, 0.907f, 0.0f}); // ~25° diagonal cut visible in profile
            const SliceResult sr = sliceMeshByPlane(prism, SlicePlane{{0.0f, stumpH, 0.0f}, cutN}, 1U);
            const glm::vec3 sp = tr.basePos + glm::vec3{2.4f, 0.0f, 2.0f};
            TreeStumpEntity stump{};
            stump.basePos = sp;
            stump.radius = r;
            stump.height = stumpH;
            stump.species = TreeSpecies::Oak;
            stump.treeSeed = 101U;
            stump.slicedMesh = renderer_->uploadSlicedMesh(sr.below);
            stump.hasSlicedMesh = !stump.slicedMesh.empty();
            registry_.emplace<TreeStumpEntity>(registry_.create(), std::move(stump));

            FelledLogEntity slicedLog{};
            slicedLog.log = makeFelledTrunkFromTree(sp + glm::vec3{1.9f, r * 0.88f, 0.25f}, 2.0f, r, {0.35f, 0.94f}, 2, TreeSpecies::Oak, 0, false);
            slicedLog.log.orientation = glm::angleAxis(0.35f, glm::vec3{0.0f, 1.0f, 0.0f}) *
                                        glm::angleAxis(1.5708f, glm::vec3{1.0f, 0.0f, 0.0f});
            slicedLog.log.centerPos = sp + glm::vec3{1.9f, r * 0.88f, 0.25f};
            slicedLog.log.syncEndpoints();
            SliceMesh upper = sr.above;
            translateSliceMesh(upper, glm::vec3{0.0f, -1.75f, 0.0f});
            slicedLog.slicedMesh = renderer_->uploadSlicedMesh(upper);
            slicedLog.hasSlicedMesh = !slicedLog.slicedMesh.empty();
            registry_.emplace<FelledLogEntity>(registry_.create(), std::move(slicedLog));

            captureView("05_sliced_stump_and_log.png",
                sp + glm::vec3{1.0f, 1.45f, 3.1f},
                sp + glm::vec3{0.95f, 0.55f, 0.05f});

            // 6. Close-up verification of a large Boulder + its 3D Voronoi-fractured stone shards!
            const glm::vec3 bp = tr.basePos + glm::vec3{-2.6f, 0.0f, 2.2f};
            const f32 bRad = 1.05f;
            const u32 bSeed = 4242U;
            BoulderEntity previewBoulder{};
            previewBoulder.key = 999999U;
            previewBoulder.basePos = bp + glm::vec3{-1.15f, bRad * 0.42f, 0.0f};
            previewBoulder.radius = bRad;
            previewBoulder.seed = bSeed;
            previewBoulder.cpuMesh = makeBoulderSliceMesh(bRad, bSeed, 0U);
            previewBoulder.gpuMesh = renderer_->uploadSlicedMesh(previewBoulder.cpuMesh);
            const auto shards = voronoiFractureMesh(previewBoulder.cpuMesh, 7, bSeed, 1U);
            registry_.emplace<BoulderEntity>(registry_.create(), std::move(previewBoulder));

            for (const VoronoiShard& shard : shards) {
                SlicedMeshGpu sg = renderer_->uploadSlicedMesh(shard.mesh);
                if (sg.empty()) continue;
                DroppedItem d{};
                d.resource = ResourceId::Stone;
                d.block = BlockId::Stone;
                d.amount = 1;
                d.halfHeight = std::max(0.10f, shard.boundingRadius * 0.6f);
                d.position = bp + glm::vec3{1.35f, d.halfHeight, 0.0f} + shard.centroid * 1.45f;
                d.position.y = std::max(d.position.y, bp.y + d.halfHeight * 0.7f);
                d.onGround = true;
                const entt::entity se = registry_.create();
                registry_.emplace<DroppedItem>(se, d);
                registry_.emplace<DroppedShardMesh>(
                    se,
                    DroppedShardMesh{std::move(sg), {0.42f, 0.44f, 0.47f}, {0.72f, 0.74f, 0.77f}});
            }

            captureView("06_boulder_voronoi_fracture.png",
                bp + glm::vec3{0.1f, 1.55f, 3.8f},
                bp + glm::vec3{0.1f, 0.45f, 0.0f});
            break;
        }
    }

    std::printf("Saved 3 tree preview images to %s\n", config_.previewTreesDir.string().c_str());
    return (glGetError() == GL_NO_ERROR) ? 0 : 1;
}

int App::run() {
    if (!config_.previewAnimDir.empty()) {
        return runAnimPreview();
    }
    if (!config_.previewCarveDir.empty()) {
        return runCarvePreview();
    }
    if (!config_.previewTreesDir.empty()) {
        return runTreesPreview();
    }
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
        if (screen_ == AppScreen::PlanetPreview) {
            updatePlanetOrbit(dt);
            renderPlanetOrbitFrame();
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
        world_->stepDynamicWater(dt, registry_, *renderer_, buildPieces_, &weather_, &camPos);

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

        const bool anyUiOpen = mainMenuUi_.isOpen() || mapOpen_ || isoMapOpen_ || chat_.isOpen() ||
                               worldGenUi_.isOpen() || craftUi_.isOpen() ||
                               colonyUi_.isOpen() || storageUi_.isOpen() || buildWheelUi_.isOpen() ||
                               springSettingsUi_.isOpen() || waterwheelUi_.isOpen();

        const bool useSmoothSurface =
            world_->config().useSurfaceNets &&
            world_->config().layer.type == WorldLayerType::Overworld;
        std::optional<glm::ivec3> selectedBlock;
        if (targetedHit_.has_value() && !anyUiOpen && !useSmoothSurface) {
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
        daylight.moistureDebug = moistureDebug_ && world_->isHeightmapMode() && activeLayer_.type == WorldLayerType::Overworld;
        daylight.rainIntensity = (activeLayer_.type == WorldLayerType::Overworld) ? weather_.intensity : 0.0f;
        daylight.isMineLayer = (activeLayer_.type == WorldLayerType::Mine);
        daylight.mineFloor = activeLayer_.floor;
        daylight.mineBiomeLabel = mineBiomeName(mineBiomeForFloor(activeLayer_.floor));
        daylight.mineShafts = (activeLayer_.type == WorldLayerType::Mine) ? &mineExitPositions_ : &mineShafts_;
        if (activeLayer_.type == WorldLayerType::Mine) {
            const auto tIt = mineTorchesByFloor_.find(activeLayer_.floor);
            daylight.mineTorches = (tIt != mineTorchesByFloor_.end()) ? &tIt->second : nullptr;
        } else {
            daylight.mineTorches = nullptr;
        }
        daylight.targetedMineShaft = targetedMineShaft_;
        if (daylight.moistureDebug) {
            const glm::vec3 probe = terrainHit_.has_value()
                ? terrainHit_->point
                : registry_.get<PlayerController>(playerEntity_).body.position;
            const WaterFlowSample wf = world_->sampleWaterFlow(probe.x, probe.z);
            daylight.probedMoisture = wf.loaded ? wf.moisture : -1.0f;
        }
        const f32 nearEdge = static_cast<f32>(world_->config().horizontalRadius * kChunkSize);
        if (activeLayer_.type == WorldLayerType::Mine) {
            daylight.showSky = false;
            daylight.skyColor = glm::vec3{0.05f, 0.06f, 0.08f};
            daylight.sunIntensity = 0.34f;
            daylight.fogStart = nearEdge * 0.14f;
            daylight.fogEnd = nearEdge * 0.42f;
        } else {
            if (weather_.isRaining()) {
                const f32 rainDim = std::clamp(weather_.intensity, 0.0f, 1.0f);
                const glm::vec3 stormTint{0.28f, 0.34f, 0.42f};
                daylight.skyColor = glm::mix(daylight.skyColor, stormTint, rainDim * 0.62f);
                daylight.sunIntensity *= (1.0f - rainDim * 0.50f);
            }
            daylight.fogStart = nearEdge * 0.58f;
            daylight.fogEnd = nearEdge * 0.96f;
        }

        std::optional<BrushRingOverlay> brushRing;
        std::optional<BuildGhostOverlay> buildGhost;
        std::optional<WaterwheelState> waterwheelGhost;
        if (useSmoothSurface && targetedHit_.has_value() && !anyUiOpen && !buildMode_) {
            const glm::vec3 hitPos = camTransform.position + camTransform.forward() * targetedHit_->distance;
            constexpr f32 kEps = 0.16f;
            glm::vec3 hitN{
                world_->sampleSolidity(hitPos.x - kEps, hitPos.y, hitPos.z) - world_->sampleSolidity(hitPos.x + kEps, hitPos.y, hitPos.z),
                world_->sampleSolidity(hitPos.x, hitPos.y - kEps, hitPos.z) - world_->sampleSolidity(hitPos.x, hitPos.y + kEps, hitPos.z),
                world_->sampleSolidity(hitPos.x, hitPos.y, hitPos.z - kEps) - world_->sampleSolidity(hitPos.x, hitPos.y, hitPos.z + kEps),
            };
            const f32 nLen = glm::length(hitN);
            hitN = (nLen > 1e-4f) ? (hitN / nLen) : glm::vec3{0.0f, 1.0f, 0.0f};
            brushRing = BrushRingOverlay{
                hitPos + hitN * 0.04f,
                0.42f,
                glm::vec3{1.0f, 1.0f, 1.0f},
                hitN,
            };
        }
        if (world_->isHeightmapMode() && !anyUiOpen) {
            const auto& ctrl = registry_.get<PlayerController>(playerEntity_);
            const ToolType activeTool = toolForHotbarSlot(ctrl.hotbarIndex);
            if (buildMode_ && buildPreview_.has_value()) {
                const BuildPieceType previewType = buildPreview_->piece.key.type;
                const bool logFrame = isLogFramePiece(previewType);
                bool canAffordPiece = false;
                if (logFrame && (ctrl.carriedLogCount > 0 || activeBuildMaterial_ == BuildMaterial::Wood)) {
                    canAffordPiece = (ctrl.carriedLogCount > 0);
                } else if (activeBuildMaterial_ == BuildMaterial::Wood) {
                    canAffordPiece = inventory_.hasResource(ResourceId::WoodPlank, buildPieceWoodCost(previewType));
                } else {
                    canAffordPiece = inventory_.hasResource(buildMaterialToResource(activeBuildMaterial_), buildPieceWoodCost(previewType));
                }
                BuildPieceData ghostPiece = buildPreview_->piece;
                ghostPiece.material = (logFrame && ctrl.carriedLogCount > 0) ? BuildMaterial::Wood : activeBuildMaterial_;
                buildGhost = BuildGhostOverlay{
                    ghostPiece,
                    buildPreview_->valid && canAffordPiece,
                    buildPreview_->hasArrowGuide,
                    buildPreview_->arrowStart,
                    buildPreview_->arrowEnd,
                };
            } else if (activeTool == ToolType::Waterwheel && activeLayer_.type == WorldLayerType::Overworld &&
                       terrainHit_.has_value()) {
                WaterwheelState ghost{};
                ghost.worldPos = terrainHit_->point;
                ghost.yawRad = static_cast<f32>(buildRotOffset_ & 7U) * 0.78539816f;
                waterwheelGhost = ghost;
            } else if ((activeTool == ToolType::Pickaxe || activeTool == ToolType::Shovel) && terrainHit_.has_value()) {
                static constexpr std::array<f32, 4> kPickaxeRadii{0.50f, 0.75f, 1.00f, 1.50f};
                const f32 ringRadius = (activeTool == ToolType::Pickaxe)
                    ? kPickaxeRadii[static_cast<std::size_t>(std::clamp(pickaxeRadiusIndex_, 0, 3))]
                    : terraformBrushRadius_;
                const glm::vec3 ringCol = (activeTool == ToolType::Shovel && shovelFlattenMode_)
                    ? glm::vec3{0.35f, 0.88f, 1.0f}
                    : ((activeTool == ToolType::Pickaxe)
                           ? glm::vec3{0.82f, 0.86f, 0.92f}
                           : glm::vec3{0.96f, 0.68f, 0.36f});
                brushRing = BrushRingOverlay{terrainHit_->point, ringRadius, ringCol};
            }
        }

        if (craftUi_.isOpen() && cursorHeldItem_.empty()) {
        }
        const HotbarHudState hotbarHud{
            inventory_.toMaterialsSnapshot(),
            world_->isHeightmapMode() || world_->isDualHeightmapMode(),
            buildMode_,
            shovelFlattenMode_,
            chiselSizeIndex_,
            mineShaftCount_,
            torchCount_,
            activeBuildType_,
            activeBuildMaterial_,
            &inventory_,
            cursorHeldItem_,
        };

        std::optional<PrefabBoundsOverlay> prefabBounds;
        if (prefabEditorMode_ && calculatedPrefab_.has_value()) {
            prefabBounds = PrefabBoundsOverlay{
                prefabAnchorWorld_ + calculatedPrefab_->boundsMin,
                prefabAnchorWorld_ + calculatedPrefab_->boundsMax,
            };
        }

        const bool showMapNow = mapOpen_ || (config_.smokeTest && smokeRenderedFrames == 5);
        RenderStats renderStats{};
        if (planetOrbitMode_) {
            updatePlanetOrbit(dt);
            renderPlanetOrbitFrame();
        } else {
        renderStats = renderer_->renderFrame(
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
            &springSettingsUi_,
            &waterwheels_,
            &waterwheelUi_,
            waterwheelGhost);
        if (isoMapOpen_) {
            stepIsoMapPreview(dt);
            const auto& tr = registry_.get<Transform>(playerEntity_);
            const i32 side = isoMapGridRadius_ * 2 + 1;
            const IsoMapView isoView{
                isoMapCenterX_,
                isoMapCenterZ_,
                tr.position.x,
                tr.position.z,
                isoMapCellStep_,
                static_cast<f32>(world_->waterLevel()),
                isoMapGridRadius_,
                isoMapLoadedTiles_,
                side * side,
                &isoMapDrawList_,
            };
            renderer_->renderIsoMapPreview(isoView, viewportWidth_, viewportHeight_);
        }
        }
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

void App::ensurePlanetDemLoaded() {
    planetConfig_.seed = config_.world.seed;
    planetConfig_.minDepth = 2;             // Smooth round globe silhouette everywhere (6*16 = 96 base patches)
    planetConfig_.maxDepth = 17;
    planetConfig_.maxLeaves = 520U;         // Fast & smooth quadtree budget
    planetConfig_.patchRes = 8;             // 2.25x fewer verts; GPU per-pixel DEM stays razor-sharp 460m/px!
    planetConfig_.splitFactor = 1.05;
    planetConfig_.clampOceanToSeaLevel = true; // Watertight single-surface mesh (zero water z-fighting!)
    planetConfig_.computeVertexNormals = false; // GPU planet.frag computes 24x sharper per-pixel normals!
    if (!planetDem_.hasDemData()) {
        const std::filesystem::path demPath = resolveDemFile();
        if (!demPath.empty() &&
            planetDem_.loadRaw16(demPath, 3600, 1800, -11000.0, 8850.0, false)) {
            std::printf("Loaded 16-bit Real-Earth DEM: %s (3600x1800)\n", demPath.string().c_str());
            if (renderer_) {
                renderer_->uploadPlanetDemTexture(planetDem_);
            }
        } else {
            std::printf("Real-Earth DEM not found; using 3D spherical procedural fallback\n");
        }
    }
    if (!planetHiDemStore_) {
        const std::filesystem::path tileDir = resolveEtopo15sDir();
        if (!tileDir.empty()) {
            planetHiDemStore_ = std::make_shared<Etopo15sTileStore>(4U);
            planetHiDemStore_->setDirectory(tileDir);
            planetDem_.setTileStore(planetHiDemStore_);
            std::printf(
                "Attached ETOPO 2022 15s tile store: %s (%zu tiles ready)\n",
                tileDir.string().c_str(),
                planetHiDemStore_->availableTileCount());
        }
    } else {
        planetHiDemStore_->refreshIndex();
    }
}

void App::rebuildPlanetSurfacePatch(f64 latRad, f64 lonRad) {
    PlanetSurfacePatchConfig spCfg{};
    spCfg.seed = config_.world.seed;
    spCfg.halfChunksXZ = 4;   // 8x8 columns = 128m x 128m real 1m Surface Nets voxel core
    spCfg.verticalChunks = 6; // 96m vertical span so steep peaks/ridges never clip flat!
    spCfg.skirtRadiusMeters = 1800.0;
    spCfg.skirtGridSteps = 32;
    spCfg.planetRadius = planetConfig_.planet.radius;
    planetSurfacePatch_ = buildPlanetSurfacePatch(
        latRad, lonRad, planetDem_, spCfg, planetActiveHiTile_.get());
    planetPatchMeshGpu_ = renderer_->uploadTerrainMesh(planetSurfacePatch_.voxelMesh);
    planetSkirtMeshGpu_ = renderer_->uploadTerrainMesh(planetSurfacePatch_.skirtMesh);
    planetPatchBuilt_ = true;
}

void App::enterPlanetGroundedMode() {
    rebuildPlanetSurfacePatch(planetLatRad_, planetLonRad_);
    planetGroundedMode_ = true;
    planetGroundJumpQueued_ = false;
    planetPlayerBody_ = PlayerBody{};
    const f32 surfY = planetSurfacePatch_.findSurfaceLocalY(0.5f, 0.5f);
    planetPlayerBody_.position = glm::vec3{0.5f, std::max(surfY + 0.05f, planetSurfacePatch_.seaLevelLocalY + 0.2f), 0.5f};
    planetPlayerBody_.onGround = true;
    planetGroundYawRad_ = static_cast<f32>(planetHeadingRad_);
    planetGroundPitchRad_ = -0.10f;
    planetPanDragging_ = false;
    planetTiltDragging_ = false;
    setMouseCaptured(true);
}

void App::exitPlanetGroundedMode() {
    if (!planetGroundedMode_) {
        return;
    }
    const glm::dvec3 wp = planetSurfacePatch_.frame.localToPlanetWorld(glm::dvec3(planetPlayerBody_.position));
    const glm::dvec2 ll = dirToLatLon(planetUp(wp));
    planetLatRad_ = ll.x;
    planetLonRad_ = ll.y;
    planetGroundedMode_ = false;
    planetAltitudeM_ = 140.0;
    planetTargetAltM_ = 140.0;
    planetTiltRad_ = 0.85;
    planetHeadingRad_ = static_cast<f64>(planetGroundYawRad_);
    planetMeshDirty_ = true;
    setMouseCaptured(false);
}

void App::enterPlanetPreviewFromMenu() {
    ensurePlanetDemLoaded();
    mainMenuUi_.setOpen(false);
    screen_ = AppScreen::PlanetPreview;
    planetOrbitMode_ = true;
    planetGroundedMode_ = false;
    planetPatchBuilt_ = false;
    planetPanDragging_ = false;
    planetTiltDragging_ = false;
    planetLatRad_ = 0.24;
    planetLonRad_ = 1.75;
    planetAltitudeM_ = 12000000.0;
    planetTargetAltM_ = 12000000.0;
    planetTiltRad_ = 0.0;
    planetHeadingRad_ = 0.0;
    planetMeshDirty_ = true;
}

void App::togglePlanetOrbit() {
    planetOrbitMode_ = !planetOrbitMode_;
    planetPanDragging_ = false;
    planetTiltDragging_ = false;
    if (planetOrbitMode_) {
        planetRestoreMouse_ = mouseCaptured_;
        if (mouseCaptured_) {
            setMouseCaptured(false);
        }
        ensurePlanetDemLoaded();
        planetTargetAltM_ = planetAltitudeM_;
        planetMeshDirty_ = true;
        chat_.addMessage(
            planetDem_.hasDemData()
                ? "Earth Preview [F10]: Real-Earth ETOPO2v2c DEM (R=6,371 km)"
                : "Earth Preview [F10]: R=6,371 km (procedural fallback)",
            glm::vec3{0.68f, 0.88f, 1.0f},
            elapsedSec_);
    } else if (planetRestoreMouse_) {
        setMouseCaptured(true);
    }
}

void App::updatePlanetOrbit(f32 dt) {
    const f64 dtf = static_cast<f64>(std::clamp(dt, 0.0f, 0.1f));
    const bool* keys = SDL_GetKeyboardState(nullptr);
    const f64 R = planetConfig_.planet.radius;

    if (planetGroundedMode_) {
        const f32 sy = std::sin(planetGroundYawRad_);
        const f32 cy = std::cos(planetGroundYawRad_);
        const glm::vec3 fwdXZ{sy, 0.0f, -cy};
        const glm::vec3 rightXZ{cy, 0.0f, sy};
        MoveInput input{};
        if (keys[SDL_SCANCODE_W] || keys[SDL_SCANCODE_UP]) input.wishHorizontal += fwdXZ;
        if (keys[SDL_SCANCODE_S] || keys[SDL_SCANCODE_DOWN]) input.wishHorizontal -= fwdXZ;
        if (keys[SDL_SCANCODE_D] || keys[SDL_SCANCODE_RIGHT]) input.wishHorizontal += rightXZ;
        if (keys[SDL_SCANCODE_A] || keys[SDL_SCANCODE_LEFT]) input.wishHorizontal -= rightXZ;
        input.sprint = keys[SDL_SCANCODE_LSHIFT] || keys[SDL_SCANCODE_RSHIFT];
        input.jumpPressed = planetGroundJumpQueued_;
        planetGroundJumpQueued_ = false;

        stepPlayerPhysicsSurfaceNets(
            planetPlayerBody_,
            input,
            std::clamp(dt, 0.0f, 0.05f),
            [this](f32 x, f32 y, f32 z) { return planetSurfacePatch_.sampleSolidityLocal(x, y, z); },
            PhysicsParams{},
            planetSurfacePatch_.seaLevelLocalY);

        // Keep player GPS synced in f64 planet coords
        const glm::dvec3 feetWorld = planetSurfacePatch_.frame.localToPlanetWorld(glm::dvec3(planetPlayerBody_.position));
        const glm::dvec2 ll = dirToLatLon(planetUp(feetWorld));
        planetLatRad_ = ll.x;
        planetLonRad_ = ll.y;
        planetGroundElevM_ = planetSurfacePatch_.frame.baseElevMeters + static_cast<f64>(planetPlayerBody_.position.y);
        planetAltitudeM_ = static_cast<f64>(planetPlayerBody_.eyeHeight);
        planetTargetAltM_ = planetAltitudeM_;

        // Seamlessly recenter the Surface Nets voxel bubble if walking close to its edge
        const f32 edgeThresh = planetSurfacePatch_.coreHalfExtentM - 22.0f;
        if (std::abs(planetPlayerBody_.position.x) > edgeThresh ||
            std::abs(planetPlayerBody_.position.z) > edgeThresh) {
            const f64 prevAbsY = planetSurfacePatch_.frame.baseElevMeters + static_cast<f64>(planetPlayerBody_.position.y);
            rebuildPlanetSurfacePatch(planetLatRad_, planetLonRad_);
            const f32 relY = static_cast<f32>(prevAbsY - planetSurfacePatch_.frame.baseElevMeters);
            const f32 surfY = planetSurfacePatch_.findSurfaceLocalY(0.5f, 0.5f);
            planetPlayerBody_.position = glm::vec3{0.5f, std::max(relY, surfY + 0.05f), 0.5f};
        }

        const glm::dvec3 eyeWorld = planetSurfacePatch_.frame.localToPlanetWorld(glm::dvec3(planetPlayerBody_.eyePosition()));
        planetFloatingOrigin_ = eyeWorld;
        if (planetMeshDirty_ || glm::length(eyeWorld - planetLastCamWorld_) > 400.0) {
            const TerrainMeshData mesh = planetBuilder_.buildMesh(
                eyeWorld, planetFloatingOrigin_, planetDem_, planetConfig_, &planetStats_, planetActiveHiTile_.get());
            planetMeshGpu_ = renderer_->uploadTerrainMesh(mesh);
            planetLastCamWorld_ = eyeWorld;
            planetLastAltM_ = planetAltitudeM_;
            planetMeshDirty_ = false;
        }
        return;
    }

    // Smooth exponential wheel zoom toward terrain
    const f64 zoomLerp = 1.0 - std::exp(-10.0 * dtf);
    planetAltitudeM_ += (planetTargetAltM_ - planetAltitudeM_) * zoomLerp;

    // Scale pan speed smoothly with altitude so zooming close to mountains feels natural
    const f64 panMeters = std::max(28.0, planetAltitudeM_ * 0.85) * dtf;
    f64 forwardM = 0.0;
    f64 rightM = 0.0;
    if (keys[SDL_SCANCODE_W] || keys[SDL_SCANCODE_UP]) forwardM += panMeters;
    if (keys[SDL_SCANCODE_S] || keys[SDL_SCANCODE_DOWN]) forwardM -= panMeters;
    if (keys[SDL_SCANCODE_D] || keys[SDL_SCANCODE_RIGHT]) rightM += panMeters;
    if (keys[SDL_SCANCODE_A] || keys[SDL_SCANCODE_LEFT]) rightM -= panMeters;
    if (forwardM != 0.0 || rightM != 0.0) {
        const f64 ch = std::cos(planetHeadingRad_);
        const f64 sh = std::sin(planetHeadingRad_);
        const f64 moveNorthM = forwardM * ch - rightM * sh;
        const f64 moveEastM = forwardM * sh + rightM * ch;
        planetLatRad_ = std::clamp(planetLatRad_ + moveNorthM / R, -1.48, 1.48);
        const f64 cosLat = std::max(0.08, std::cos(planetLatRad_));
        planetLonRad_ += moveEastM / (R * cosLat);
    }
    if (keys[SDL_SCANCODE_Q]) {
        planetTargetAltM_ = std::clamp(planetTargetAltM_ * (1.0 - 1.6 * dtf), 25.0, 40000000.0);
    }
    if (keys[SDL_SCANCODE_E]) {
        planetTargetAltM_ = std::clamp(planetTargetAltM_ * (1.0 + 1.6 * dtf), 25.0, 40000000.0);
    }
    if (keys[SDL_SCANCODE_Z]) {
        planetTiltRad_ = std::clamp(planetTiltRad_ - 1.0 * dtf, 0.0, 1.32);
    }
    if (keys[SDL_SCANCODE_C]) {
        planetTiltRad_ = std::clamp(planetTiltRad_ + 1.0 * dtf, 0.0, 1.32);
    }

    planetLatRad_ = std::clamp(planetLatRad_, -1.48, 1.48);
    if (planetLonRad_ > kPi64) {
        planetLonRad_ -= 2.0 * kPi64;
    } else if (planetLonRad_ < -kPi64) {
        planetLonRad_ += 2.0 * kPi64;
    }

    // Compute ground focus point and tilted/rotated Google Earth camera pose
    const glm::dvec3 targetDir = latLonToDir(planetLatRad_, planetLonRad_);
    // Only query/lock tile store when crossing a 15-degree tile boundary (zero mutex/disk I/O while zooming!)
    if (planetHiDemStore_) {
        const f64 latDeg = planetLatRad_ * (180.0 / kPi64);
        f64 lonDeg = planetLonRad_ * (180.0 / kPi64);
        while (lonDeg >= 180.0) lonDeg -= 360.0;
        while (lonDeg < -180.0) lonDeg += 360.0;

        bool insideCached = false;
        if (planetActiveHiTile_) {
            insideCached =
                latDeg <= static_cast<f64>(planetActiveHiTile_->latMaxDeg) &&
                latDeg >= static_cast<f64>(planetActiveHiTile_->latMaxDeg - 15) &&
                lonDeg >= static_cast<f64>(planetActiveHiTile_->lonMinDeg) &&
                lonDeg <= static_cast<f64>(planetActiveHiTile_->lonMinDeg + 15);
        }

        if (!insideCached) {
            if (planetHiDemStore_->availableTileCount() < 288U) {
                planetHiTileScanTimer_ += dtf;
                if (planetHiTileScanTimer_ > 5.0) {
                    planetHiDemStore_->refreshIndex();
                    planetHiTileScanTimer_ = 0.0;
                }
            }
            planetActiveHiTile_ = planetHiDemStore_->getTileForLatLon(planetLatRad_, planetLonRad_);
            if (planetActiveHiTile_) {
                if (planetActiveHiTile_->key != planetActiveHiTileKey_) {
                    renderer_->uploadPlanetHiDemTile(*planetActiveHiTile_);
                    planetActiveHiTileKey_ = planetActiveHiTile_->key;
                    planetPatchBuilt_ = false;
                    planetMeshDirty_ = true;
                }
            } else if (!planetActiveHiTileKey_.empty()) {
                renderer_->clearPlanetHiDemTile();
                planetActiveHiTileKey_.clear();
            }
        }
    }
    planetGroundElevM_ = planetDem_.sampleSphereFast(
        targetDir, planetConfig_.seed, planetActiveHiTile_.get()).elevationMeters;
    const f64 surfaceElev = std::max(0.0, planetGroundElevM_);
    const glm::dvec3 targetWorld = targetDir * (R + surfaceElev);

    // Stream/rebuild real 3D Surface Nets voxel terrain when zoomed below 2.6 km!
    if (planetAltitudeM_ < 2600.0) {
        const bool drifted = !planetPatchBuilt_ ||
            glm::length(targetWorld - planetSurfacePatch_.frame.anchorWorld) > 52.0;
        if (drifted) {
            rebuildPlanetSurfacePatch(planetLatRad_, planetLonRad_);
        }
    }

    const glm::dvec3 refNorth{0.0, 1.0, 0.0};
    glm::dvec3 east = glm::cross(refNorth, targetDir);
    const f64 eLen = glm::length(east);
    east = (eLen > 1e-6) ? (east / eLen) : glm::dvec3{0.0, 0.0, -1.0};
    const glm::dvec3 north = glm::normalize(glm::cross(targetDir, east));

    const glm::dvec3 horizFwd = north * std::cos(planetHeadingRad_) + east * std::sin(planetHeadingRad_);
    const glm::dvec3 camDir = glm::normalize(targetDir * std::cos(planetTiltRad_) - horizFwd * std::sin(planetTiltRad_));
    const glm::dvec3 camWorld = targetWorld + camDir * planetAltitudeM_;

    // Adaptive shading relief (GPU computes crisp per-pixel normals)
    planetConfig_.reliefNormalScale = std::clamp(3.0 + (planetAltitudeM_ / 400000.0) * 9.0, 3.0, 12.0);

    planetMeshRebuildCooldown_ = std::max(0.0, planetMeshRebuildCooldown_ - dtf);
    const f64 moveThresh = std::max(60.0, planetAltitudeM_ * 0.06);
    const bool altChanged = std::abs(planetAltitudeM_ - planetLastAltM_) > std::max(30.0, planetAltitudeM_ * 0.14);
    const bool needAdaptiveRebuild = (planetMeshRebuildCooldown_ <= 0.0) &&
        (altChanged || glm::length(camWorld - planetLastCamWorld_) > moveThresh);

    if (planetMeshDirty_ || needAdaptiveRebuild) {
        // Camera-centered f64 floating origin -> zero float32 jitter even 25 m above Everest!
        planetFloatingOrigin_ = camWorld;
        const TerrainMeshData mesh = planetBuilder_.buildMesh(
            camWorld,
            planetFloatingOrigin_,
            planetDem_,
            planetConfig_,
            &planetStats_,
            planetActiveHiTile_.get());
        planetMeshGpu_ = renderer_->uploadTerrainMesh(mesh);
        planetLastCamWorld_ = camWorld;
        planetLastAltM_ = planetAltitudeM_;
        planetMeshRebuildCooldown_ = 0.06; // Cap mesh rebuilds at ~16 Hz; camera renders at full 60-144 FPS!
        planetMeshDirty_ = false;
    }
}

void App::renderPlanetOrbitFrame() {
    const f64 R = planetConfig_.planet.radius;
    const f32 aspect = static_cast<f32>(std::max(viewportWidth_, 1)) /
                       static_cast<f32>(std::max(viewportHeight_, 1));
    glm::dvec3 camWorld{0.0};
    glm::vec3 targetRel{0.0f};
    glm::vec3 camUp{0.0f, 1.0f, 0.0f};
    f32 nearPlane = 1.0f;
    f32 farPlane = 1000000.0f;
    f64 displayAltM = planetAltitudeM_;
    f64 displayTiltDeg = glm::degrees(planetTiltRad_);
    f64 displayHdgRad = planetHeadingRad_;

    if (planetGroundedMode_) {
        camWorld = planetSurfacePatch_.frame.localToPlanetWorld(glm::dvec3(planetPlayerBody_.eyePosition()));
        const f32 sy = std::sin(planetGroundYawRad_);
        const f32 cy = std::cos(planetGroundYawRad_);
        const f32 cp = std::cos(planetGroundPitchRad_);
        const f32 sp = std::sin(planetGroundPitchRad_);
        const glm::vec3 localFwd{sy * cp, sp, -cy * cp};
        targetRel = planetSurfacePatch_.frame.localDirToPlanet(localFwd) * 10.0f;
        camUp = glm::vec3(planetSurfacePatch_.frame.up);
        nearPlane = 0.12f;
        farPlane = static_cast<f32>(R * 3.0);
        displayAltM = static_cast<f64>(planetPlayerBody_.eyeHeight);
        displayTiltDeg = 90.0 + glm::degrees(static_cast<f64>(planetGroundPitchRad_));
        displayHdgRad = static_cast<f64>(planetGroundYawRad_);
    } else {
        const glm::dvec3 targetDir = latLonToDir(planetLatRad_, planetLonRad_);
        const f64 surfaceElev = std::max(0.0, planetGroundElevM_);
        const glm::dvec3 targetWorld = targetDir * (R + surfaceElev);

        const glm::dvec3 refNorth{0.0, 1.0, 0.0};
        glm::dvec3 east = glm::cross(refNorth, targetDir);
        const f64 eLen = glm::length(east);
        east = (eLen > 1e-6) ? (east / eLen) : glm::dvec3{0.0, 0.0, -1.0};
        const glm::dvec3 north = glm::normalize(glm::cross(targetDir, east));

        const glm::dvec3 horizFwd = north * std::cos(planetHeadingRad_) + east * std::sin(planetHeadingRad_);
        const glm::dvec3 camDir = glm::normalize(targetDir * std::cos(planetTiltRad_) - horizFwd * std::sin(planetTiltRad_));
        camWorld = targetWorld + camDir * planetAltitudeM_;
        camUp = glm::normalize(glm::vec3(
            targetDir * std::sin(planetTiltRad_) + horizFwd * std::cos(planetTiltRad_)));
        targetRel = toRenderRelative(targetWorld, planetFloatingOrigin_);
        nearPlane = static_cast<f32>(std::clamp(planetAltitudeM_ * 0.02, 0.5, 250000.0));
        farPlane = static_cast<f32>(planetAltitudeM_ + R * 3.0);
    }

    const glm::vec3 camRel = toRenderRelative(camWorld, planetFloatingOrigin_);
    const glm::vec3 planetCenterRel = glm::vec3(-planetFloatingOrigin_);
    const f32 fovDeg = planetGroundedMode_ ? 70.0f : 55.0f;
    const glm::mat4 proj = glm::perspective(glm::radians(fovDeg), aspect, nearPlane, farPlane);
    const glm::mat4 view = glm::lookAt(camRel, targetRel, camUp);
    const glm::mat4 viewProj = proj * view;

    const glm::vec3 sunDir = glm::normalize(glm::vec3(latLonToDir(
        std::clamp(planetLatRad_ + 0.14, -1.0, 1.0),
        planetLonRad_ - 0.58)));
    f64 hdgDeg = std::fmod(glm::degrees(displayHdgRad), 360.0);
    if (hdgDeg < 0.0) hdgDeg += 360.0;

    // Smooth cross-fade from 3600x1800 GPU DEM sphere into real 3D Surface Nets voxel terrain (< 2.2 km)
    f32 patchAlpha = 0.0f;
    if (planetPatchBuilt_) {
        if (planetGroundedMode_) {
            patchAlpha = 1.0f;
        } else {
            const f32 t = std::clamp(static_cast<f32>((2200.0 - displayAltM) / (2200.0 - 950.0)), 0.0f, 1.0f);
            patchAlpha = t * t * (3.0f - 2.0f * t);
        }
    }

    const PlanetOrbitHud hud{
        displayAltM / 1000.0,
        planetGroundElevM_,
        glm::degrees(planetLatRad_),
        glm::degrees(planetLonRad_),
        displayTiltDeg,
        hdgDeg,
        planetStats_.leafCount,
        planetStats_.maxDepthReached,
        planetStats_.triangles,
        planetWireframe_,
        planetDem_.hasDemData(),
        patchAlpha > 0.05f,
        displayAltM < 2500.0 && !planetGroundedMode_,
        planetGroundedMode_,
        planetActiveHiTileKey_.empty() ? nullptr : planetActiveHiTileKey_.c_str(),
        planetHiDemStore_ ? planetHiDemStore_->availableTileCount() : 0U,
    };

    PlanetSurfaceOverlay surfaceOverlay{};
    const PlanetSurfaceOverlay* overlayPtr = nullptr;
    if (patchAlpha > 0.01f && planetPatchBuilt_) {
        surfaceOverlay.voxelMesh = &planetPatchMeshGpu_;
        surfaceOverlay.skirtMesh = &planetSkirtMeshGpu_;
        surfaceOverlay.patchOffsetRel = glm::vec3(planetSurfacePatch_.frame.anchorWorld - planetFloatingOrigin_);
        surfaceOverlay.patchAlpha = patchAlpha;
        surfaceOverlay.coreHalfExtentM = planetSurfacePatch_.coreHalfExtentM;
        surfaceOverlay.skirtRadiusM = planetSurfacePatch_.skirtRadiusM;
        surfaceOverlay.timeSec = static_cast<f32>(elapsedSec_);
        overlayPtr = &surfaceOverlay;
    }

    renderer_->renderPlanetOrbit(
        planetMeshGpu_,
        viewProj,
        planetCenterRel,
        camRel,
        sunDir,
        hud,
        viewportWidth_,
        viewportHeight_,
        overlayPtr);
}

} // namespace voxel
