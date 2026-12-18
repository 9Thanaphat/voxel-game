#pragma once

#include <SDL3/SDL.h>

#include <stdexcept>
#include <string>
#include <utility>

namespace voxel {

/// Move-only RAII guard for SDL_Init / SDL_Quit.
class SdlSession {
public:
    explicit SdlSession(SDL_InitFlags flags) {
        if (!SDL_Init(flags)) {
            throw std::runtime_error(std::string("SDL_Init failed: ") + SDL_GetError());
        }
        active_ = true;
    }

    ~SdlSession() noexcept {
        if (active_) {
            SDL_Quit();
        }
    }

    SdlSession(const SdlSession&) = delete;
    SdlSession& operator=(const SdlSession&) = delete;

    SdlSession(SdlSession&& other) noexcept
        : active_(std::exchange(other.active_, false)) {}

    SdlSession& operator=(SdlSession&& other) noexcept {
        if (this != &other) {
            if (active_) {
                SDL_Quit();
            }
            active_ = std::exchange(other.active_, false);
        }
        return *this;
    }

private:
    bool active_ = false;
};

/// Move-only RAII wrapper for SDL_Window*.
class UniqueWindow {
public:
    UniqueWindow() = default;

    UniqueWindow(const char* title, int width, int height, SDL_WindowFlags flags)
        : handle_(SDL_CreateWindow(title, width, height, flags)) {
        if (!handle_) {
            throw std::runtime_error(std::string("SDL_CreateWindow failed: ") + SDL_GetError());
        }
    }

    ~UniqueWindow() noexcept { reset(); }

    UniqueWindow(const UniqueWindow&) = delete;
    UniqueWindow& operator=(const UniqueWindow&) = delete;

    UniqueWindow(UniqueWindow&& other) noexcept
        : handle_(std::exchange(other.handle_, nullptr)) {}

    UniqueWindow& operator=(UniqueWindow&& other) noexcept {
        if (this != &other) {
            reset();
            handle_ = std::exchange(other.handle_, nullptr);
        }
        return *this;
    }

    void reset() noexcept {
        if (handle_) {
            SDL_DestroyWindow(handle_);
            handle_ = nullptr;
        }
    }

    [[nodiscard]] SDL_Window* get() const noexcept { return handle_; }
    [[nodiscard]] explicit operator bool() const noexcept { return handle_ != nullptr; }

private:
    SDL_Window* handle_ = nullptr;
};

/// Move-only RAII wrapper for SDL_GLContext.
class UniqueGlContext {
public:
    UniqueGlContext() = default;

    explicit UniqueGlContext(SDL_Window* window)
        : handle_(SDL_GL_CreateContext(window)) {
        if (!handle_) {
            throw std::runtime_error(
                std::string("SDL_GL_CreateContext failed: ") + SDL_GetError());
        }
    }

    ~UniqueGlContext() noexcept { reset(); }

    UniqueGlContext(const UniqueGlContext&) = delete;
    UniqueGlContext& operator=(const UniqueGlContext&) = delete;

    UniqueGlContext(UniqueGlContext&& other) noexcept
        : handle_(std::exchange(other.handle_, nullptr)) {}

    UniqueGlContext& operator=(UniqueGlContext&& other) noexcept {
        if (this != &other) {
            reset();
            handle_ = std::exchange(other.handle_, nullptr);
        }
        return *this;
    }

    void reset() noexcept {
        if (handle_) {
            SDL_GL_DestroyContext(handle_);
            handle_ = nullptr;
        }
    }

    [[nodiscard]] SDL_GLContext get() const noexcept { return handle_; }
    [[nodiscard]] explicit operator bool() const noexcept { return handle_ != nullptr; }

private:
    SDL_GLContext handle_ = nullptr;
};

} // namespace voxel
