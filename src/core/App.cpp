#include "core/App.hpp"
#include "ecs/Components.hpp"
#include "gfx/DebugCallback.hpp"
#include "world/ChunkMesher.hpp"

#include <glad/gl.h>
#include <glm/glm.hpp>

#include <algorithm>
#include <cstdio>
#include <filesystem>
#include <stdexcept>
#include <string>

namespace voxel {

namespace {

[[nodiscard]] std::filesystem::path resolveShaderDir() {
    const std::filesystem::path localDir = std::filesystem::current_path() / "assets" / "shaders";
    if (std::filesystem::exists(localDir / "voxel.vert")) {
        return localDir;
    }

    if (const char* basePath = SDL_GetBasePath()) {
        const std::filesystem::path exeDir = std::filesystem::path(basePath) / "assets" / "shaders";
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

    SDL_GL_SetSwapInterval(1);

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

    cameraEntity_ = registry_.create();
    registry_.emplace<Transform>(cameraEntity_, glm::vec3{8.0f, 22.0f, 34.0f}, -90.0f, -24.0f);
    registry_.emplace<Camera>(cameraEntity_);
    registry_.emplace<FlyController>(cameraEntity_);

    initWorld();
}

void App::initWorld() {
    const i32 radius = config_.worldRadiusChunks;

    for (i32 cz = -radius; cz <= radius; ++cz) {
        for (i32 cx = -radius; cx <= radius; ++cx) {
            const ChunkCoord coord{cx, 0, cz};
            Chunk chunk(coord);
            chunk.generateStarterTerrain();
            chunks_.emplace(coord, std::move(chunk));
        }
    }

    std::size_t totalVertices = 0;
    std::size_t totalIndices = 0;

    for (const auto& [coord, chunk] : chunks_) {
        const BlockSampler neighborSampler = [this, coord](i32 lx, i32 ly, i32 lz) -> BlockId {
            i32 ncx = coord.x;
            i32 ncy = coord.y;
            i32 ncz = coord.z;

            auto wrapAxis = [](i32 local, i32& chunkAxis) noexcept -> i32 {
                if (local < 0) {
                    --chunkAxis;
                    return local + kChunkSize;
                }
                if (local >= kChunkSize) {
                    ++chunkAxis;
                    return local - kChunkSize;
                }
                return local;
            };

            const i32 sx = wrapAxis(lx, ncx);
            const i32 sy = wrapAxis(ly, ncy);
            const i32 sz = wrapAxis(lz, ncz);

            const auto it = chunks_.find(ChunkCoord{ncx, ncy, ncz});
            if (it == chunks_.end()) {
                return BlockId::Air;
            }
            return it->second.get(sx, sy, sz);
        };

        const ChunkMeshData cpuMesh = buildChunkMesh(chunk, neighborSampler);
        totalVertices += cpuMesh.vertices.size();
        totalIndices += cpuMesh.indices.size();

        const entt::entity e = registry_.create();
        registry_.emplace<ChunkTag>(e, coord);
        registry_.emplace<ChunkGpuMesh>(e, renderer_->uploadChunkMesh(cpuMesh));
    }

    std::printf(
        "Generated %zu chunks (%zu packed vertices = %.1f KiB, %zu triangles)\n",
        chunks_.size(),
        totalVertices,
        static_cast<f64>(totalVertices * sizeof(PackedVoxelVertex)) / 1024.0,
        totalIndices / 3);
}

void App::setMouseCaptured(bool captured) noexcept {
    mouseCaptured_ = captured;
    SDL_SetWindowRelativeMouseMode(window_.get(), captured);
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

            case SDL_EVENT_MOUSE_BUTTON_DOWN:
                if (event.button.button == SDL_BUTTON_LEFT && !mouseCaptured_) {
                    setMouseCaptured(true);
                }
                break;

            case SDL_EVENT_MOUSE_MOTION:
                if (mouseCaptured_) {
                    auto& transform = registry_.get<Transform>(cameraEntity_);
                    const auto& controller = registry_.get<FlyController>(cameraEntity_);
                    transform.yawDeg += event.motion.xrel * controller.mouseSensitivity;
                    transform.pitchDeg = std::clamp(
                        transform.pitchDeg - event.motion.yrel * controller.mouseSensitivity,
                        -89.0f,
                        89.0f);
                }
                break;

            case SDL_EVENT_KEY_DOWN:
                if (event.key.repeat) {
                    break;
                }
                if (event.key.scancode == SDL_SCANCODE_ESCAPE) {
                    if (mouseCaptured_) {
                        setMouseCaptured(false);
                    } else {
                        running_ = false;
                    }
                } else if (event.key.scancode == SDL_SCANCODE_F1) {
                    wireframe_ = !wireframe_;
                }
                break;

            default:
                break;
        }
    }
}

void App::update(f32 dt) {
    const bool* keys = SDL_GetKeyboardState(nullptr);
    auto& transform = registry_.get<Transform>(cameraEntity_);
    const auto& controller = registry_.get<FlyController>(cameraEntity_);

    f32 speed = controller.moveSpeed;
    if (keys[SDL_SCANCODE_LCTRL]) {
        speed *= controller.fastMultiplier;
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

    const f32 lenSq = glm::dot(move, move);
    if (lenSq > 0.0001f) {
        transform.position += glm::normalize(move) * (speed * dt);
    }
}

int App::run() {
    u64 prevTicksNs = SDL_GetTicksNS();
    i32 frameCount = 0;

    while (running_) {
        const u64 nowNs = SDL_GetTicksNS();
        const f32 dt = std::min(
            static_cast<f32>(static_cast<f64>(nowNs - prevTicksNs) * 1e-9),
            0.1f);
        prevTicksNs = nowNs;

        processEvents();
        update(dt);
        renderer_->renderFrame(registry_, cameraEntity_, viewportWidth_, viewportHeight_, wireframe_);
        SDL_GL_SwapWindow(window_.get());

        ++frameCount;
        if (config_.smokeTest && frameCount >= 3) {
            const GLenum err = glGetError();
            if (err != GL_NO_ERROR) {
                std::fprintf(stderr, "Smoke test failed: OpenGL error 0x%X\n", err);
                return 1;
            }
            std::printf("Smoke test passed (%d frames rendered, GL_NO_ERROR)\n", frameCount);
            running_ = false;
        }
    }

    return 0;
}

} // namespace voxel
