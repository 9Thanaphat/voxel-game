#include "gfx/TextureLoader.hpp"

#include <SDL3/SDL_iostream.h>
#include <SDL3/SDL_pixels.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <stdexcept>
#include <string>
#include <vector>

namespace voxel {

namespace {

constexpr i32 kFoliageTextureSize = 128;
constexpr f32 kPi = 3.14159265358979323846f;

[[nodiscard]] u64 splitMix64(u64 x) noexcept {
    x += 0x9E3779B97F4A7C15ULL;
    x = (x ^ (x >> 30U)) * 0xBF58476D1CE4E5B9ULL;
    x = (x ^ (x >> 27U)) * 0x94D049BB133111EBULL;
    return x ^ (x >> 31U);
}

[[nodiscard]] f32 rand01(u64& state) noexcept {
    state = splitMix64(state);
    return static_cast<f32>(state & 0xFFFFFFU) / static_cast<f32>(0x1000000U);
}

/// Bleeds RGB values of opaque pixels outward into neighboring transparent pixels (alpha == 0)
/// so bilinear/trilinear mipmap filtering never produces dark fringes around alpha-cutout leaves.
void dilateTransparentRgb(RgbaImage& img, i32 passes = 4) {
    if (img.width <= 0 || img.height <= 0) {
        return;
    }
    const i32 w = img.width;
    const i32 h = img.height;
    std::vector<u8> scratch = img.pixels;

    for (i32 pass = 0; pass < passes; ++pass) {
        scratch = img.pixels;
        for (i32 y = 0; y < h; ++y) {
            for (i32 x = 0; x < w; ++x) {
                const std::size_t idx =
                    (static_cast<std::size_t>(y) * static_cast<std::size_t>(w) +
                     static_cast<std::size_t>(x)) * 4U;
                if (img.pixels[idx + 3U] >= 32U) {
                    continue;
                }
                i32 sumR = 0;
                i32 sumG = 0;
                i32 sumB = 0;
                i32 count = 0;
                for (i32 dy = -1; dy <= 1; ++dy) {
                    const i32 ny = y + dy;
                    if (ny < 0 || ny >= h) continue;
                    for (i32 dx = -1; dx <= 1; ++dx) {
                        const i32 nx = x + dx;
                        if (nx < 0 || nx >= w || (dx == 0 && dy == 0)) continue;
                        const std::size_t nIdx =
                            (static_cast<std::size_t>(ny) * static_cast<std::size_t>(w) +
                             static_cast<std::size_t>(nx)) * 4U;
                        if (img.pixels[nIdx + 3U] >= 32U) {
                            sumR += static_cast<i32>(img.pixels[nIdx + 0U]);
                            sumG += static_cast<i32>(img.pixels[nIdx + 1U]);
                            sumB += static_cast<i32>(img.pixels[nIdx + 2U]);
                            ++count;
                        }
                    }
                }
                if (count > 0) {
                    scratch[idx + 0U] = static_cast<u8>(sumR / count);
                    scratch[idx + 1U] = static_cast<u8>(sumG / count);
                    scratch[idx + 2U] = static_cast<u8>(sumB / count);
                    // Keep alpha untouched; mark RGB valid for next ring via tiny non-zero alpha=1 if 0
                    if (scratch[idx + 3U] == 0U) {
                        scratch[idx + 3U] = 1U;
                    }
                }
            }
        }
        // Promote newly dilated RGB pixels slightly during passes, then restore alpha < 32 back to 0 at end
        for (std::size_t i = 0; i < scratch.size(); i += 4U) {
            if (img.pixels[i + 3U] < 32U && scratch[i + 3U] == 1U) {
                scratch[i + 3U] = 32U;
            }
        }
        img.pixels = scratch;
    }

    // Restore original alpha channel while keeping dilated RGB colors!
}

void applyAlphaSafeRgbDilation(RgbaImage& img, i32 passes = 4) {
    std::vector<u8> origAlpha(static_cast<std::size_t>(img.width * img.height));
    for (std::size_t i = 0; i < origAlpha.size(); ++i) {
        origAlpha[i] = img.pixels[i * 4U + 3U];
    }
    dilateTransparentRgb(img, passes);
    for (std::size_t i = 0; i < origAlpha.size(); ++i) {
        img.pixels[i * 4U + 3U] = origAlpha[i];
    }
}

[[nodiscard]] UniqueSdlSurface imageToSdlSurface(const RgbaImage& img) {
    UniqueSdlSurface surface{
        SDL_CreateSurface(img.width, img.height, SDL_PIXELFORMAT_RGBA32)};
    if (!surface) {
        throw std::runtime_error(std::string("SDL_CreateSurface failed: ") + SDL_GetError());
    }
    const SDL_PixelFormatDetails* fmt = SDL_GetPixelFormatDetails(surface->format);
    const SDL_Palette* pal = SDL_GetSurfacePalette(surface.get());

    for (i32 y = 0; y < img.height; ++y) {
        auto* row = static_cast<u8*>(surface->pixels) +
                    static_cast<std::size_t>(y) * static_cast<std::size_t>(surface->pitch);
        auto* dst = reinterpret_cast<u32*>(row);
        for (i32 x = 0; x < img.width; ++x) {
            const std::size_t idx =
                (static_cast<std::size_t>(y) * static_cast<std::size_t>(img.width) +
                 static_cast<std::size_t>(x)) * 4U;
            dst[x] = SDL_MapRGBA(
                fmt,
                pal,
                img.pixels[idx + 0U],
                img.pixels[idx + 1U],
                img.pixels[idx + 2U],
                img.pixels[idx + 3U]);
        }
    }
    return surface;
}

/// Draws a single pointed botanical broadleaf blade onto an RGBA canvas (y=0 is top, y=H-1 is bottom).
void stampBroadLeaf(
    RgbaImage& canvas,
    f32 baseX,
    f32 baseY,
    f32 angleRad,
    f32 length,
    f32 halfWidth,
    f32 curvature,
    f32 baseValue,
    f32 tipHighlight) noexcept {
    const f32 ca = std::cos(angleRad);
    const f32 sa = std::sin(angleRad);
    const f32 reach = length + halfWidth + 3.0f;

    const i32 minX = std::max(0, static_cast<i32>(std::floor(baseX - reach)));
    const i32 maxX = std::min(canvas.width - 1, static_cast<i32>(std::ceil(baseX + reach)));
    const i32 minY = std::max(0, static_cast<i32>(std::floor(baseY - reach)));
    const i32 maxY = std::min(canvas.height - 1, static_cast<i32>(std::ceil(baseY + reach)));

    for (i32 y = minY; y <= maxY; ++y) {
        for (i32 x = minX; x <= maxX; ++x) {
            const f32 dx = static_cast<f32>(x) + 0.5f - baseX;
            const f32 dy = static_cast<f32>(y) + 0.5f - baseY;

            const f32 along = dx * ca + dy * sa;
            if (along < -0.5f || along > length + 0.5f) {
                continue;
            }
            const f32 t = std::clamp(along / length, 0.0f, 1.0f);
            const f32 bendOffset = curvature * length * (t * (1.0f - t) * 4.0f);
            const f32 across = (-dx * sa + dy * ca) - bendOffset;

            // Pointed ovate leaf profile: rounded belly near t=0.40, crisp pointed tip at t=1.0
            const f32 profile =
                std::sin(kPi * std::pow(t, 0.68f)) * (1.0f - 0.22f * t * t);
            const f32 localW = std::max(0.35f, halfWidth * profile);
            const f32 normAcross = std::abs(across) / localW;
            if (normAcross > 1.0f) {
                continue;
            }

            // Soft painterly shading across leaf blade (sunlit upper half, subtle midrib, NO dark rim!)
            const f32 sunTilt = (1.0f - (static_cast<f32>(y) / static_cast<f32>(canvas.height))) * 0.14f;
            const f32 bladeCrown = (1.0f - normAcross * 0.22f);
            const f32 veinAccent = (normAcross < 0.13f && t < 0.82f) ? 0.05f : 0.0f;
            const f32 shade = std::clamp(
                (baseValue + t * tipHighlight + sunTilt + veinAccent) * bladeCrown,
                0.28f,
                1.0f);

            const auto g = static_cast<u8>(std::lround(shade * 255.0f));
            const f32 edgeAlpha = std::clamp((1.0f - normAcross) * localW * 1.6f, 0.0f, 1.0f);
            const auto a = static_cast<u8>(std::lround(edgeAlpha * 255.0f));
            if (a < 24U) {
                continue;
            }

            const std::size_t idx =
                (static_cast<std::size_t>(y) * static_cast<std::size_t>(canvas.width) +
                 static_cast<std::size_t>(x)) * 4U;
            // Painter's algorithm: newer front leaves paint cleanly over deeper back leaves
            if (a >= 200U || canvas.pixels[idx + 3U] < a) {
                canvas.pixels[idx + 0U] = g;
                canvas.pixels[idx + 1U] = g;
                canvas.pixels[idx + 2U] = g;
                canvas.pixels[idx + 3U] = std::max(canvas.pixels[idx + 3U], a);
            }
        }
    }
}

/// Painterly botanical broadleaf cluster (128x128, top=v0, bottom=v1):
/// Layered sub-sprigs of pointed leaves with natural sky gaps and deeper inner AO, zero sticker outline.
[[nodiscard]] UniqueSdlSurface createMockOakFoliage() {
    RgbaImage img{};
    img.width = kFoliageTextureSize;
    img.height = kFoliageTextureSize;
    img.pixels.assign(
        static_cast<std::size_t>(img.width * img.height) * 4U, 0U);

    struct SprigCenter {
        f32 cx;
        f32 cy;
        f32 radius;
        i32 leafCount;
        f32 baseShade;
        f32 tipBoost;
    };

    // Back-to-front layered botanical sprigs (asymmetric & airy with sky gaps at rim)
    constexpr std::array<SprigCenter, 7> kSprigs = {{
        {64.0f, 70.0f, 18.0f, 12, 0.48f, 0.12f}, // Deep shaded inner bough core
        {38.0f, 74.0f, 15.0f,  9, 0.54f, 0.15f}, // Lower-left shaded sub-sprig
        {90.0f, 76.0f, 15.0f,  9, 0.55f, 0.15f}, // Lower-right shaded sub-sprig
        {44.0f, 48.0f, 16.0f, 10, 0.68f, 0.18f}, // Mid-upper left sprig
        {84.0f, 50.0f, 16.0f, 10, 0.70f, 0.18f}, // Mid-upper right sprig
        {62.0f, 40.0f, 15.0f, 10, 0.78f, 0.18f}, // Upper sunlit crown sprig
        {66.0f, 58.0f, 13.0f,  8, 0.76f, 0.18f}, // Front sunlit highlight leaves
    }};

    u64 rng = 0x51A7BEEF1337ULL;
    for (std::size_t s = 0; s < kSprigs.size(); ++s) {
        const SprigCenter& sp = kSprigs[s];
        const f32 baseAng = rand01(rng) * 2.0f * kPi;
        for (i32 i = 0; i < sp.leafCount; ++i) {
            const f32 frac = static_cast<f32>(i) / static_cast<f32>(sp.leafCount);
            const f32 ang = baseAng + frac * 2.0f * kPi + (rand01(rng) - 0.5f) * 0.55f;
            const f32 stemDist = sp.radius * (0.12f + 0.42f * rand01(rng));
            const f32 bx = sp.cx + std::cos(ang) * stemDist;
            const f32 by = sp.cy + std::sin(ang) * stemDist * 0.88f;

            const f32 leafLen = 17.0f + rand01(rng) * 11.0f;
            const f32 leafHalfW = 5.6f + rand01(rng) * 3.4f;
            const f32 curve = (rand01(rng) - 0.5f) * 0.24f;
            const f32 shadeJitter = (rand01(rng) - 0.5f) * 0.08f;

            stampBroadLeaf(
                img,
                bx,
                by,
                ang,
                leafLen,
                leafHalfW,
                curve,
                sp.baseShade + shadeJitter,
                sp.tipBoost);
        }
    }

    applyAlphaSafeRgbDilation(img, 4);
    return imageToSdlSurface(img);
}

/// Draws a feathery tapered conifer needle stroke (for spruce/pine boughs).
void stampPineNeedleStroke(
    RgbaImage& canvas,
    f32 x0,
    f32 y0,
    f32 x1,
    f32 y1,
    f32 r0,
    f32 r1,
    f32 val0,
    f32 val1) noexcept {
    const f32 dx = x1 - x0;
    const f32 dy = y1 - y0;
    const f32 lenSq = dx * dx + dy * dy;
    const f32 maxR = std::max(r0, r1) + 1.5f;

    const i32 minX = std::max(0, static_cast<i32>(std::floor(std::min(x0, x1) - maxR)));
    const i32 maxX = std::min(canvas.width - 1, static_cast<i32>(std::ceil(std::max(x0, x1) + maxR)));
    const i32 minY = std::max(0, static_cast<i32>(std::floor(std::min(y0, y1) - maxR)));
    const i32 maxY = std::min(canvas.height - 1, static_cast<i32>(std::ceil(std::max(y0, y1) + maxR)));

    for (i32 y = minY; y <= maxY; ++y) {
        for (i32 x = minX; x <= maxX; ++x) {
            const f32 px = static_cast<f32>(x) + 0.5f;
            const f32 py = static_cast<f32>(y) + 0.5f;
            const f32 t = (lenSq > 1e-4f)
                ? std::clamp(((px - x0) * dx + (py - y0) * dy) / lenSq, 0.0f, 1.0f)
                : 0.0f;
            const f32 cx = x0 + dx * t;
            const f32 cy = y0 + dy * t;
            const f32 dist = std::hypot(px - cx, py - cy);
            const f32 rad = r0 + (r1 - r0) * t;
            if (dist > rad) {
                continue;
            }

            const f32 shade = std::clamp(val0 + (val1 - val0) * t, 0.25f, 1.0f);
            const auto g = static_cast<u8>(std::lround(shade * 255.0f));
            const f32 cov = std::clamp((rad - dist) * 1.8f, 0.0f, 1.0f);
            const auto a = static_cast<u8>(std::lround(cov * 255.0f));
            if (a < 24U) {
                continue;
            }

            const std::size_t idx =
                (static_cast<std::size_t>(y) * static_cast<std::size_t>(canvas.width) +
                 static_cast<std::size_t>(x)) * 4U;
            if (a >= 190U || canvas.pixels[idx + 3U] < a) {
                canvas.pixels[idx + 0U] = g;
                canvas.pixels[idx + 1U] = g;
                canvas.pixels[idx + 2U] = g;
                canvas.pixels[idx + 3U] = std::max(canvas.pixels[idx + 3U], a);
            }
        }
    }
}

/// Among Trees style drooping Spruce/Pine bough (128x128, top=v0, bottom=v1):
/// Layered arched bough fans with ragged downward-draping needle tassels.
[[nodiscard]] UniqueSdlSurface createMockPineFoliage() {
    RgbaImage img{};
    img.width = kFoliageTextureSize;
    img.height = kFoliageTextureSize;
    img.pixels.assign(
        static_cast<std::size_t>(img.width * img.height) * 4U, 0U);

    u64 rng = 0x71E59A2CE042ULL;

    // 3 overlapping bough tiers (back deep-shaded drape, middle bough skirt, upper sunlit crest)
    struct BoughTier {
        f32 archY;
        f32 archDip;
        f32 halfSpanX;
        i32 tasselCount;
        f32 minDrop;
        f32 maxDrop;
        f32 rootShade;
        f32 tipShade;
    };

    constexpr std::array<BoughTier, 3> kTiers = {{
        {46.0f, 16.0f, 52.0f, 19, 28.0f, 54.0f, 0.42f, 0.64f}, // Lower/back deep shadow skirt
        {34.0f, 14.0f, 48.0f, 17, 22.0f, 44.0f, 0.56f, 0.82f}, // Mid layered spruce bough
        {24.0f, 11.0f, 38.0f, 14, 15.0f, 32.0f, 0.72f, 0.96f}, // Upper sunlit needle crest
    }};

    for (const BoughTier& tier : kTiers) {
        for (i32 i = 0; i < tier.tasselCount; ++i) {
            const f32 u = (static_cast<f32>(i) / static_cast<f32>(tier.tasselCount - 1)) * 2.0f - 1.0f;
            const f32 jitterX = (rand01(rng) - 0.5f) * 4.5f;
            const f32 ax = 64.0f + u * tier.halfSpanX + jitterX;
            const f32 ay = tier.archY + (u * u) * tier.archDip + (rand01(rng) - 0.5f) * 3.0f;

            // Longer ragged tassels near center, tapering toward outer wingtips
            const f32 envelope = 1.0f - 0.42f * (u * u);
            const f32 dropLen = (tier.minDrop + rand01(rng) * (tier.maxDrop - tier.minDrop)) * envelope;

            // Each tassel fans 4 fine needle plumes downward & slightly outward
            for (i32 n = 0; n < 4; ++n) {
                const f32 fan = (static_cast<f32>(n) - 1.5f) * 0.22f + u * 0.42f + (rand01(rng) - 0.5f) * 0.14f;
                const f32 len = dropLen * (0.76f + 0.30f * rand01(rng));
                const f32 bx = ax + std::sin(fan) * len;
                const f32 by = ay + std::cos(fan) * len;
                const f32 shadeVar = (rand01(rng) - 0.5f) * 0.06f;

                stampPineNeedleStroke(
                    img,
                    ax,
                    ay,
                    bx,
                    by,
                    2.6f,
                    0.85f,
                    tier.rootShade + shadeVar,
                    tier.tipShade + shadeVar);
            }
        }
    }

    applyAlphaSafeRgbDilation(img, 4);
    return imageToSdlSurface(img);
}

void ensureMockFile(const std::filesystem::path& path, bool pine) {
    if (std::filesystem::exists(path)) {
        return;
    }
    UniqueSdlSurface surface = pine ? createMockPineFoliage() : createMockOakFoliage();
    const std::string pathStr = path.string();
    if (!SDL_SavePNG(surface.get(), pathStr.c_str())) {
        throw std::runtime_error(
            std::string("SDL_SavePNG failed for ") + pathStr + ": " + SDL_GetError());
    }
    std::printf("Created mock foliage texture: %s\n", pathStr.c_str());
}

[[nodiscard]] i32 mipLevelCount(i32 width, i32 height) noexcept {
    const i32 maxDim = std::max(width, height);
    i32 levels = 1;
    while ((1 << levels) < maxDim) {
        ++levels;
    }
    return levels;
}

} // namespace

void ensureMockFoliageTexturesExist(const std::filesystem::path& textureDir) {
    std::filesystem::create_directories(textureDir);
    ensureMockFile(textureDir / "foliage_oak.png", false);
    ensureMockFile(textureDir / "foliage_pine.png", true);
}

RgbaImage loadRgbaImage(const std::filesystem::path& imagePath) {
    const std::string pathStr = imagePath.string();
    UniqueSdlSurface loaded{SDL_LoadPNG(pathStr.c_str())};
    if (!loaded) {
        throw std::runtime_error(
            std::string("SDL_LoadPNG failed for ") + pathStr + ": " + SDL_GetError());
    }

    UniqueSdlSurface rgba;
    if (loaded->format == SDL_PIXELFORMAT_RGBA32) {
        rgba = std::move(loaded);
    } else {
        rgba.reset(SDL_ConvertSurface(loaded.get(), SDL_PIXELFORMAT_RGBA32));
        if (!rgba) {
            throw std::runtime_error(
                std::string("SDL_ConvertSurface failed for ") + pathStr + ": " + SDL_GetError());
        }
    }

    if (rgba->w <= 0 || rgba->h <= 0) {
        throw std::runtime_error("Loaded foliage image has invalid dimensions: " + pathStr);
    }

    const SDL_PixelFormatDetails* format = SDL_GetPixelFormatDetails(rgba->format);
    const SDL_Palette* palette = SDL_GetSurfacePalette(rgba.get());
    const i32 width = rgba->w;
    const i32 height = rgba->h;

    RgbaImage image{};
    image.width = width;
    image.height = height;
    image.pixels.resize(static_cast<std::size_t>(width) * static_cast<std::size_t>(height) * 4U);

    const auto* row = static_cast<const u8*>(rgba->pixels);
    for (i32 y = 0; y < height; ++y) {
        const u8* pixels = row + static_cast<std::size_t>(y) * static_cast<std::size_t>(rgba->pitch);
        for (i32 x = 0; x < width; ++x) {
            u8 r = 0;
            u8 g = 0;
            u8 b = 0;
            u8 a = 0;
            const u32 packed = *reinterpret_cast<const u32*>(
                pixels + static_cast<std::size_t>(x) * sizeof(u32));
            SDL_GetRGBA(packed, format, palette, &r, &g, &b, &a);
            const std::size_t dst =
                (static_cast<std::size_t>(y) * static_cast<std::size_t>(width) +
                 static_cast<std::size_t>(x)) * 4U;
            image.pixels[dst + 0U] = r;
            image.pixels[dst + 1U] = g;
            image.pixels[dst + 2U] = b;
            image.pixels[dst + 3U] = a;
        }
    }

    // Automatically bleed opaque RGB into transparent borders so custom user PNGs
    // also render cleanly under linear filtering without dark cutout halos.
    applyAlphaSafeRgbDilation(image, 3);
    return image;
}

gl::Texture loadRgbaTexture2D(
    const std::filesystem::path& imagePath,
    bool pixelArtFilter) {
    const RgbaImage image = loadRgbaImage(imagePath);
    gl::Texture texture = gl::createTexture(GL_TEXTURE_2D);

    const i32 levels = mipLevelCount(image.width, image.height);
    glTextureStorage2D(
        texture.id(), levels, GL_RGBA8, static_cast<GLsizei>(image.width),
        static_cast<GLsizei>(image.height));
    glPixelStorei(GL_UNPACK_ALIGNMENT, 1);
    glTextureSubImage2D(
        texture.id(),
        0,
        0,
        0,
        static_cast<GLsizei>(image.width),
        static_cast<GLsizei>(image.height),
        GL_RGBA,
        GL_UNSIGNED_BYTE,
        image.pixels.data());
    glPixelStorei(GL_UNPACK_ALIGNMENT, 4);
    glGenerateTextureMipmap(texture.id());

    const GLenum minFilter = pixelArtFilter ? GL_NEAREST_MIPMAP_NEAREST : GL_LINEAR_MIPMAP_LINEAR;
    const GLenum magFilter = pixelArtFilter ? GL_NEAREST : GL_LINEAR;
    glTextureParameteri(texture.id(), GL_TEXTURE_MIN_FILTER, static_cast<GLint>(minFilter));
    glTextureParameteri(texture.id(), GL_TEXTURE_MAG_FILTER, static_cast<GLint>(magFilter));
    glTextureParameteri(texture.id(), GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
    glTextureParameteri(texture.id(), GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
    return texture;
}

gl::Texture loadRgbaTexture2DFromMemory(
    const std::vector<u8>& pngBytes,
    bool pixelArtFilter) {
    if (pngBytes.empty()) {
        return {};
    }
    SDL_IOStream* io = SDL_IOFromConstMem(pngBytes.data(), pngBytes.size());
    if (io == nullptr) {
        return {};
    }
    UniqueSdlSurface loaded(SDL_LoadPNG_IO(io, true));
    if (!loaded) {
        return {};
    }
    UniqueSdlSurface converted(SDL_ConvertSurface(loaded.get(), SDL_PIXELFORMAT_RGBA32));
    if (!converted) {
        return {};
    }
    const i32 w = converted->w;
    const i32 h = converted->h;
    if (w <= 0 || h <= 0) {
        return {};
    }
    std::vector<u8> pixels(static_cast<std::size_t>(w) * static_cast<std::size_t>(h) * 4U);
    const auto* srcBytes = static_cast<const u8*>(converted->pixels);
    const std::size_t rowBytes = static_cast<std::size_t>(w) * 4U;
    for (i32 y = 0; y < h; ++y) {
        std::copy_n(
            srcBytes + static_cast<std::size_t>(y) * static_cast<std::size_t>(converted->pitch),
            rowBytes,
            pixels.data() + static_cast<std::size_t>(y) * rowBytes);
    }

    gl::Texture tex = gl::createTexture(GL_TEXTURE_2D);
    glTextureStorage2D(tex.id(), 1, GL_RGBA8, w, h);
    glTextureSubImage2D(tex.id(), 0, 0, 0, w, h, GL_RGBA, GL_UNSIGNED_BYTE, pixels.data());
    const GLint filter = pixelArtFilter ? GL_NEAREST : GL_LINEAR;
    glTextureParameteri(tex.id(), GL_TEXTURE_MIN_FILTER, filter);
    glTextureParameteri(tex.id(), GL_TEXTURE_MAG_FILTER, filter);
    glTextureParameteri(tex.id(), GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
    glTextureParameteri(tex.id(), GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
    return tex;
}

} // namespace voxel
