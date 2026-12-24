#pragma once

#include "core/Types.hpp"

#include <array>
#include <filesystem>
#include <memory>
#include <string>
#include <string_view>
#include <unordered_map>
#include <vector>

struct hb_font_t;

namespace voxel {

constexpr i32 kFontGlyphSize = 8; // Logical UI size used by existing layouts.
constexpr f32 kUiFontLogicalSize = 14.0f; // Scales IBMPlexSansThai so Latin cap-height stays readable.
constexpr u8 kFontSolidGlyph = 127;
constexpr i32 kUiFontCellWidth = 48;
constexpr i32 kUiFontCellHeight = 56;
constexpr i32 kUiFontAtlasColumns = 32;
constexpr i32 kUiFontAtlasWidth = kUiFontCellWidth * kUiFontAtlasColumns;
constexpr i32 kUiFontAtlasHeight = kUiFontCellHeight * 18;
constexpr i32 kUiFontRasterHeight = 32;
constexpr i32 kUiFontSolidCell = kUiFontAtlasColumns * 18 - 1;

struct UiGlyph {
    i32 x = 0, y = 0, width = 0, height = 0;
    f32 xOffset = 0.0f, yOffset = 0.0f, advance = 0.0f;
};

struct UiGlyphPlacement {
    u32 index = 0;
    f32 x = 0.0f, y = 0.0f;
};

struct UiTextRun {
    std::vector<UiGlyphPlacement> glyphs;
    f32 advance = 0.0f;
};

struct HbFontDeleter {
    void operator()(hb_font_t* font) const noexcept;
};

struct UiFontAtlas {
    std::vector<UiGlyph> glyphs;
    std::vector<u8> pixels;
    f32 ascent = 0.0f;
    f32 unitToRaster = 0.0f;
    std::unique_ptr<hb_font_t, HbFontDeleter> font;
    mutable std::unordered_map<std::string, UiTextRun> runs;

    [[nodiscard]] const UiTextRun& shape(std::string_view text) const;
    [[nodiscard]] f32 textWidth(std::string_view text, f32 scale) const;
};

[[nodiscard]] u32 nextUiCodepoint(std::string_view text, std::size_t& offset) noexcept;
[[nodiscard]] UiFontAtlas loadUiFont(const std::filesystem::path& path);

} // namespace voxel
