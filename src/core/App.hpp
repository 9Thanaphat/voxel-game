#pragma once

#include "core/SdlContext.hpp"
#include "core/Types.hpp"
#include "gfx/Renderer.hpp"
#include "world/Chunk.hpp"

#include <entt/entt.hpp>

#include <memory>
#include <unordered_map>

namespace voxel {

struct AppConfig {
    i32 windowWidth = 1280;
    i32 windowHeight = 720;
    i32 worldRadiusChunks = 2; // (2*2 + 1)^2 = 25 chunks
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
    void initWorld();
    void processEvents();
    void update(f32 dt);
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
    //   1. registry_ (frees ChunkGpuMesh GL handles while GL context is alive)
    //   2. renderer_ (frees GL shader program while GL context is alive)
    //   3. chunks_   (pure CPU memory)
    //   4. glContext_
    //   5. window_
    //   6. sdl_
    // -------------------------------------------------------------------------
    SdlSession sdl_;
    UniqueWindow window_;
    UniqueGlContext glContext_;

    std::unordered_map<ChunkCoord, Chunk, ChunkCoordHash> chunks_;
    std::unique_ptr<Renderer> renderer_;
    entt::registry registry_;
    entt::entity cameraEntity_{entt::null};
};

} // namespace voxel
