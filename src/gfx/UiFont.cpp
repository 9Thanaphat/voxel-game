#include "gfx/UiFont.hpp"

#define STB_TRUETYPE_IMPLEMENTATION
#include <stb_truetype.h>
#include <hb.h>
#include <hb-ot.h>

#include <algorithm>
#include <fstream>
#include <iterator>
#include <stdexcept>

namespace voxel {

u32 nextUiCodepoint(std::string_view text, std::size_t& offset) noexcept {
    if (offset >= text.size()) return 0U;
    const u32 first = static_cast<unsigned char>(text[offset++]);
    if (first < 0x80U) return first;
    const i32 count = first >= 0xF0U ? 3 : (first >= 0xE0U ? 2 : (first >= 0xC2U ? 1 : 0));
    if (count == 0 || first > 0xF4U || offset + static_cast<std::size_t>(count) > text.size()) return '?';
    u32 cp = first & (0x7FU >> static_cast<u32>(count + 1));
    for (i32 i = 0; i < count; ++i) {
        const u32 next = static_cast<unsigned char>(text[offset]);
        if ((next & 0xC0U) != 0x80U) return '?';
        ++offset;
        cp = (cp << 6U) | (next & 0x3FU);
    }
    return cp;
}

void HbFontDeleter::operator()(hb_font_t* font) const noexcept {
    hb_font_destroy(font);
}

const UiTextRun& UiFontAtlas::shape(std::string_view text) const {
    const std::string key{text};
    if (const auto it = runs.find(key); it != runs.end()) return it->second;
    if (runs.size() >= 512U) runs.clear();
    UiTextRun run{};
    // Shape Thai and Latin runs separately so mixed labels use the proper OpenType script.
    std::size_t start = 0;
    while (start < text.size()) {
        std::size_t end = start;
        const u32 first = nextUiCodepoint(text, end);
        const bool thai = first >= 0x0E00U && first <= 0x0E7FU;
        while (end < text.size()) {
            std::size_t next = end;
            const u32 cp = nextUiCodepoint(text, next);
            if ((cp >= 0x0E00U && cp <= 0x0E7FU) != thai) break;
            end = next;
        }
        const auto length = static_cast<int>(end - start);
        std::unique_ptr<hb_buffer_t, decltype(&hb_buffer_destroy)> buffer(hb_buffer_create(), hb_buffer_destroy);
        hb_buffer_add_utf8(buffer.get(), text.data() + start, length, 0, length);
        hb_buffer_set_direction(buffer.get(), HB_DIRECTION_LTR);
        hb_buffer_set_script(buffer.get(), thai ? HB_SCRIPT_THAI : HB_SCRIPT_LATIN);
        hb_buffer_set_language(buffer.get(), hb_language_from_string(thai ? "th" : "en", -1));
        hb_shape(font.get(), buffer.get(), nullptr, 0);
        unsigned int count = 0;
        const hb_glyph_info_t* info = hb_buffer_get_glyph_infos(buffer.get(), &count);
        const hb_glyph_position_t* pos = hb_buffer_get_glyph_positions(buffer.get(), nullptr);
        for (unsigned int i = 0; i < count; ++i) {
            run.glyphs.push_back(UiGlyphPlacement{
                info[i].codepoint,
                run.advance + static_cast<f32>(pos[i].x_offset) * unitToRaster,
                -static_cast<f32>(pos[i].y_offset) * unitToRaster});
            run.advance += static_cast<f32>(pos[i].x_advance) * unitToRaster;
        }
        start = end;
    }
    return runs.emplace(key, std::move(run)).first->second;
}

f32 UiFontAtlas::textWidth(std::string_view text, f32 scale) const {
    return shape(text).advance * scale * (kUiFontLogicalSize / static_cast<f32>(kUiFontRasterHeight));
}

UiFontAtlas loadUiFont(const std::filesystem::path& path) {
    std::ifstream file(path, std::ios::binary);
    if (!file) throw std::runtime_error("Cannot open UI font: " + path.string());
    const std::vector<unsigned char> bytes{std::istreambuf_iterator<char>(file), {}};
    stbtt_fontinfo info{};
    if (bytes.empty() || stbtt_InitFont(&info, bytes.data(), 0) == 0) {
        throw std::runtime_error("Cannot read UI font: " + path.string());
    }
    const f32 rasterScale = stbtt_ScaleForPixelHeight(&info, static_cast<f32>(kUiFontRasterHeight));
    i32 ascent = 0, descent = 0, gap = 0;
    stbtt_GetFontVMetrics(&info, &ascent, &descent, &gap);
    UiFontAtlas atlas{};
    atlas.ascent = static_cast<f32>(ascent) * rasterScale;
    atlas.unitToRaster = rasterScale;
    if (info.numGlyphs >= kUiFontSolidCell) throw std::runtime_error("UI font exceeds atlas capacity");
    atlas.glyphs.resize(static_cast<std::size_t>(info.numGlyphs));
    std::unique_ptr<hb_blob_t, decltype(&hb_blob_destroy)> blob(
        hb_blob_create(reinterpret_cast<const char*>(bytes.data()), static_cast<unsigned int>(bytes.size()),
            HB_MEMORY_MODE_DUPLICATE, nullptr, nullptr), hb_blob_destroy);
    std::unique_ptr<hb_face_t, decltype(&hb_face_destroy)> face(hb_face_create(blob.get(), 0), hb_face_destroy);
    atlas.font.reset(hb_font_create(face.get()));
    hb_ot_font_set_funcs(atlas.font.get());
    const int upem = static_cast<int>(hb_face_get_upem(face.get()));
    hb_font_set_scale(atlas.font.get(), upem, upem);
    atlas.pixels.resize(static_cast<std::size_t>(kUiFontAtlasWidth * kUiFontAtlasHeight), 0U);
    for (std::size_t i = 0; i < atlas.glyphs.size(); ++i) {
        const i32 cp = static_cast<i32>(i);
        UiGlyph& glyph = atlas.glyphs[i];
        i32 advance = 0, bearing = 0, x0 = 0, y0 = 0, x1 = 0, y1 = 0;
        stbtt_GetGlyphHMetrics(&info, cp, &advance, &bearing);
        stbtt_GetGlyphBitmapBox(&info, cp, rasterScale, rasterScale, &x0, &y0, &x1, &y1);
        glyph.advance = static_cast<f32>(advance) * rasterScale;
        glyph.xOffset = static_cast<f32>(x0);
        glyph.yOffset = static_cast<f32>(y0);
        glyph.width = std::max(0, x1 - x0);
        glyph.height = std::max(0, y1 - y0);
        if (glyph.width > kUiFontCellWidth - 2 || glyph.height > kUiFontCellHeight - 2) {
            throw std::runtime_error("UI font glyph exceeds atlas cell");
        }
        glyph.x = static_cast<i32>(i % kUiFontAtlasColumns) * kUiFontCellWidth + 1;
        glyph.y = static_cast<i32>(i / kUiFontAtlasColumns) * kUiFontCellHeight + 1;
        if (glyph.width > 0 && glyph.height > 0) {
            stbtt_MakeGlyphBitmap(&info,
                atlas.pixels.data() + glyph.x + glyph.y * kUiFontAtlasWidth,
                glyph.width, glyph.height, kUiFontAtlasWidth, rasterScale, rasterScale, cp);
        }
    }
    const i32 solidX = (kUiFontSolidCell % kUiFontAtlasColumns) * kUiFontCellWidth;
    const i32 solidY = (kUiFontSolidCell / kUiFontAtlasColumns) * kUiFontCellHeight;
    for (i32 y = 0; y < kUiFontCellHeight; ++y) {
        std::fill_n(atlas.pixels.begin() + (solidY + y) * kUiFontAtlasWidth + solidX, kUiFontCellWidth, 255U);
    }
    return atlas;
}

} // namespace voxel
