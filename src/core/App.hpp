#pragma once

#include "core/SdlContext.hpp"
#include "core/Types.hpp"
#include "gfx/Renderer.hpp"
#include "world/World.hpp"

#include <entt/entt.hpp>

#include <memory>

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
    void updateWindowTitle(f32 fps, const WorldStats& worldStats, const RenderStats& renderStats);
    void setMouseCaptured(bool captured) noexcept;

    AppConfig config_{};
    i32 viewportWidth_ = 1280;
    i32 viewportHeight_ = 720;
    bool running_ = true;
    bool mouseCaptured_ = false;
    bool wireframe_ = false;

    // -------------------------------------------------------------------------
    // CRITICAL RAII DECLARATION ORDER:
    // Destroyed in reverse order:
    //   1. world_    (stops & joins ChunkWorkerPool std::jthreads first)
    //   2. registry_ (frees ChunkGpuMesh GL handles while GL context is alive)
    //   3. renderer_ (frees GL shader program while GL context is alive)
    //   4. glContext_
    //   5. window_
    //   6. sdl_
    // -------------------------------------------------------------------------
    SdlSession sdl_;
    UniqueWindow window_;
    UniqueGlContext glContext_;

    std::unique_ptr<Renderer> renderer_;
    entt::registry registry_;
    entt::entity cameraEntity_{entt::null};
    std::unique_ptr<World> world_;
};

} // namespace voxel
