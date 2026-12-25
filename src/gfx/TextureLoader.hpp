#pragma once

#include "core/Types.hpp"
#include "gfx/GlHandle.hpp"

#include <SDL3/SDL_surface.h>

#include <filesystem>
#include <utility>
#include <vector>

namespace voxel {

/// Move-only RAII owner for an SDL_Surface created by SDL_LoadPNG/SDL_CreateSurface.
class UniqueSdlSurface {
public:
    UniqueSdlSurface() noexcept = default;
    explicit UniqueSdlSurface(SDL_Surface* surface) noexcept : surface_(surface) {}

    ~UniqueSdlSurface() noexcept { reset(); }

    UniqueSdlSurface(const UniqueSdlSurface&) = delete;
    UniqueSdlSurface& operator=(const UniqueSdlSurface&) = delete;

    UniqueSdlSurface(UniqueSdlSurface&& other) noexcept
        : surface_(std::exchange(other.surface_, nullptr)) {}

    UniqueSdlSurface& operator=(UniqueSdlSurface&& other) noexcept {
        if (this != &other) {
            reset();
            surface_ = std::exchange(other.surface_, nullptr);
        }
        return *this;
    }

    void reset(SDL_Surface* surface = nullptr) noexcept {
        if (surface_ != nullptr) {
            SDL_DestroySurface(surface_);
        }
        surface_ = surface;
    }

    [[nodiscard]] SDL_Surface* get() const noexcept { return surface_; }
    [[nodiscard]] SDL_Surface* operator->() const noexcept { return surface_; }
    [[nodiscard]] explicit operator bool() const noexcept { return surface_ != nullptr; }

private:
    SDL_Surface* surface_ = nullptr;
};

struct RgbaImage {
    i32 width = 0;
    i32 height = 0;
    std::vector<u8> pixels; // RGBA8, row-major, top row first.
};

/// Writes 64x64 pixel-art grayscale+alpha mock foliage PNGs if they do not exist.
void ensureMockFoliageTexturesExist(const std::filesystem::path& textureDir);

/// Loads any SDL-supported PNG/BMP into tightly packed RGBA8 pixels.
[[nodiscard]] RgbaImage loadRgbaImage(const std::filesystem::path& imagePath);

/// Uploads one RGBA8 image to an OpenGL 4.6 DSA GL_TEXTURE_2D.
[[nodiscard]] gl::Texture loadRgbaTexture2D(
    const std::filesystem::path& imagePath,
    bool pixelArtFilter);

/// Decodes in-memory PNG bytes via SDL3 and uploads as an OpenGL 4.6 DSA GL_TEXTURE_2D.
[[nodiscard]] gl::Texture loadRgbaTexture2DFromMemory(
    const std::vector<u8>& pngBytes,
    bool pixelArtFilter);

} // namespace voxel
