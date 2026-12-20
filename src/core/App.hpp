#pragma once

#include "core/ChatSystem.hpp"
#include "core/SdlContext.hpp"
#include "core/Types.hpp"
#include "core/WorldGenUi.hpp"
#include "gfx/Renderer.hpp"
#include "world/VoxelRaycast.hpp"
#include "world/World.hpp"

#include <entt/entt.hpp>

#include <memory>
#include <optional>
#include <vector>

namespace voxel {

struct AppConfig {
    i32 windowWidth = 1280;
    i32 windowHeight = 720;
    WorldConfig world{};
    bool smokeTest = false;
};

class App {
public:
    explicit App(const AppConfig& config);
    ~App() = default;

    App(const App&) = delete;
    App& operator=(const App&) = delete;
    App(App&&) = delete;
    App& operator=(App&&) = delete;

    [[nodiscard]] int run();

private:
    void processEvents();
    void update(f32 dt);
    void updateMobs(f32 dt);
    void spawnCubeMob(const glm::vec3& feetPos);
    void handleBlockEditing(f32 dt);
    void tryBreakBlock();
    void tryPlaceBlock();
    void refreshTopDownMap();
    void openChat(std::string_view initialText);
    void closeChat();
    void toggleWorldGenUi();
    void regenerateWorld(const TerrainConfig& newTerrain);
    [[nodiscard]] CommandCallbacks makeCommandCallbacks();
    void updateWindowTitle(f32 fps, const WorldStats& worldStats, const RenderStats& renderStats);
    void setMouseCaptured(bool captured) noexcept;

    AppConfig config_{};
    i32 viewportWidth_ = 1280;
    i32 viewportHeight_ = 720;
    bool running_ = true;
    bool mouseCaptured_ = false;
    bool wireframe_ = false;
    bool showMobPaths_ = true;
    bool showHorizonLod_ = true;
    bool mapOpen_ = false;
    bool mapDirty_ = true;
    i32 mapBlocksPerPixel_ = 1;
    f32 mapRefreshTimer_ = 0.0f;
    std::vector<u8> mapPixels_;
    i32 timePreset_ = 0; // 0: Day, 1: Sunset, 2: Night
    ChatSystem chat_;
    WorldGenUi worldGenUi_;
    bool restoreMouseAfterChat_ = false;
    bool restoreMouseAfterGenUi_ = false;
    bool suppressSlashTextEvent_ = false;
    f64 elapsedSec_ = 0.0;
    u32 nextMobSeed_ = 1001U;

    bool leftMouseHeld_ = false;
    bool rightMouseHeld_ = false;
    f32 breakCooldown_ = 0.0f;
    f32 placeCooldown_ = 0.0f;
    std::optional<RaycastHit> targetedHit_;

    // -------------------------------------------------------------------------
    // CRITICAL RAII DECLARATION ORDER:
    // Destroyed in reverse order:
    //   1. world_    (stops & joins ChunkWorkerPool std::jthreads first)
    //   2. registry_ (frees ChunkGpuMesh GL handles while GL context is alive)
    //   3. renderer_ (frees GL shader programs & VAOs while GL context is alive)
    //   4. glContext_
    //   5. window_
    //   6. sdl_
    // -------------------------------------------------------------------------
    SdlSession sdl_;
    UniqueWindow window_;
    UniqueGlContext glContext_;

    std::unique_ptr<Renderer> renderer_;
    entt::registry registry_;
    entt::entity playerEntity_{entt::null};
    std::unique_ptr<World> world_;
};

} // namespace voxel
