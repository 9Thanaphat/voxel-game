#include "core/WorldGenUi.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>

namespace voxel {

namespace {

struct SliderDef {
    const char* label;
    f32 minVal;
    f32 maxVal;
    bool integer;
    const char* fmt;
};

constexpr std::array<SliderDef, WorldGenPanelLayout::kSliderCount> kSliderDefs = {{
    {"Mountain Height", 0.25f, 2.20f, false, "%.2fx"},
    {"Continent Scale", 0.50f, 5.00f, false, "%.2f"},  // stored * 0.001 in continentFreq
    {"Ridge Sharpness", 1.50f, 12.0f, false, "%.2f"},  // stored * 0.001 in ridgeFreq
    {"Domain Warp",     0.00f, 100.f, false, "%.0f"},
    {"Water Level",    -16.0f, 32.0f, true,  "%.0f"},
    {"Snow Line",       30.0f, 180.f, true,  "%.0f"},
    {"Rivers / Region", 0.00f, 8.00f, true,  "%.0f"},
    {"River Width",     0.50f, 2.20f, false, "%.2fx"},
    {"Low Poly Shading", 0.0f, 100.0f, true, "%.0f%%"},
}};

[[nodiscard]] u32 nextSeedRng(u32& state) noexcept {
    u32 x = (state == 0U) ? 2463534242U : state;
    x ^= x << 13U;
    x ^= x >> 17U;
    x ^= x << 5U;
    state = x;
    return x;
}

[[nodiscard]] f32 getSliderDisplayValue(const TerrainConfig& cfg, int index) noexcept {
    switch (index) {
        case 0: return cfg.mountainScale;
        case 1: return cfg.continentFreq * 1000.0f;
        case 2: return cfg.ridgeFreq * 1000.0f;
        case 3: return cfg.warpAmp;
        case 4: return static_cast<f32>(cfg.waterLevel);
        case 5: return static_cast<f32>(cfg.snowLevel);
        case 6: return static_cast<f32>(cfg.riverCount);
        case 7: return cfg.riverWidthScale;
        case 8: return cfg.lowPolyAmount * 100.0f;
        default: return 0.0f;
    }
}

void setSliderDisplayValue(TerrainConfig& cfg, int index, f32 val) noexcept {
    switch (index) {
        case 0: cfg.mountainScale = val; break;
        case 1: cfg.continentFreq = val * 0.001f; break;
        case 2: cfg.ridgeFreq = val * 0.001f; break;
        case 3: cfg.warpAmp = val; break;
        case 4: cfg.waterLevel = static_cast<i32>(std::lround(val)); break;
        case 5: cfg.snowLevel = static_cast<i32>(std::lround(val)); break;
        case 6: cfg.riverCount = static_cast<i32>(std::lround(val)); break;
        case 7: cfg.riverWidthScale = val; break;
        case 8: cfg.lowPolyAmount = val * 0.01f; break;
        default: break;
    }
}

} // namespace

f32 WorldGenUi::sliderRatio(int index) const noexcept {
    const SliderDef& def = kSliderDefs[static_cast<std::size_t>(index)];
    const f32 v = getSliderDisplayValue(draft_, index);
    return std::clamp((v - def.minVal) / std::max(def.maxVal - def.minVal, 1e-6f), 0.0f, 1.0f);
}

void WorldGenUi::applySliderRatio(int index, f32 ratio) noexcept {
    const SliderDef& def = kSliderDefs[static_cast<std::size_t>(index)];
    const f32 clamped = std::clamp(ratio, 0.0f, 1.0f);
    f32 v = def.minVal + clamped * (def.maxVal - def.minVal);
    if (def.integer) {
        v = std::round(v);
    }
    setSliderDisplayValue(draft_, index, v);
}

WorldGenPanelLayout WorldGenUi::computeLayout(i32 vw, i32 vh) const {
    WorldGenPanelLayout layout{};

    constexpr f32 kPanelW = 392.0f;
    constexpr f32 kPad = 14.0f;
    constexpr f32 kHeaderH = 34.0f;
    constexpr f32 kSeedRowH = 32.0f;
    constexpr f32 kSliderRowH = 40.0f;
    constexpr f32 kButtonRowH = 34.0f;
    constexpr f32 kTotalH =
        kPad * 2.0f + kHeaderH + kSeedRowH +
        static_cast<f32>(WorldGenPanelLayout::kSliderCount) * kSliderRowH +
        kButtonRowH + 10.0f;

    const f32 safeW = static_cast<f32>(std::max(vw, 440));
    const f32 safeH = static_cast<f32>(std::max(vh, 480));
    const f32 px = std::max(12.0f, safeW - kPanelW - 16.0f);
    const f32 py = std::min(16.0f, std::max(8.0f, safeH - kTotalH - 16.0f));

    layout.panelRect = UiRect{px, py, kPanelW, kTotalH};

    // Close button [X] at top-right of header
    layout.closeButtonRect = UiRect{px + kPanelW - kPad - 26.0f, py + kPad, 26.0f, 22.0f};

    // Seed row
    const f32 seedY = py + kPad + kHeaderH;
    layout.seedButtonRect = UiRect{px + kPanelW - kPad - 120.0f, seedY, 120.0f, 24.0f};

    // Sliders
    f32 curY = seedY + kSeedRowH + 4.0f;
    const f32 trackW = kPanelW - kPad * 2.0f;
    for (std::size_t i = 0; i < WorldGenPanelLayout::kSliderCount; ++i) {
        const SliderDef& def = kSliderDefs[i];
        SliderVisualInfo& info = layout.sliders[i];
        info.label = def.label;
        info.normalized = sliderRatio(static_cast<int>(i));

        char buf[32]{};
        const f32 dispVal = getSliderDisplayValue(draft_, static_cast<int>(i));
        std::snprintf(buf, sizeof(buf), def.fmt, static_cast<f64>(dispVal));
        info.valueText = buf;

        info.trackRect = UiRect{px + kPad, curY + 20.0f, trackW, 8.0f};
        info.hitRect = UiRect{px + kPad - 6.0f, curY + 12.0f, trackW + 12.0f, 24.0f};
        curY += kSliderRowH;
    }

    // Bottom action buttons: [Apply & Regen] [Reset]
    const f32 btnY = curY + 6.0f;
    const f32 applyW = 216.0f;
    const f32 resetW = kPanelW - kPad * 2.0f - applyW - 10.0f;
    layout.applyButtonRect = UiRect{px + kPad, btnY, applyW, 28.0f};
    layout.resetButtonRect = UiRect{px + kPad + applyW + 10.0f, btnY, resetW, 28.0f};

    return layout;
}

WorldGenUiAction WorldGenUi::onMouseDown(f32 mx, f32 my, i32 vw, i32 vh) {
    if (!open_) {
        return WorldGenUiAction::None;
    }

    const WorldGenPanelLayout layout = computeLayout(vw, vh);

    if (layout.closeButtonRect.contains(mx, my)) {
        return WorldGenUiAction::Close;
    }

    if (layout.seedButtonRect.contains(mx, my)) {
        draft_.seed = static_cast<i32>(nextSeedRng(seedRng_) & 0x7FFFFF);
        return WorldGenUiAction::Regenerate;
    }

    if (layout.applyButtonRect.contains(mx, my)) {
        return WorldGenUiAction::Regenerate;
    }

    if (layout.resetButtonRect.contains(mx, my)) {
        const TerrainPreset savedPreset = draft_.preset;
        const f32 savedFlatHeight = draft_.flatHeight;
        const i32 savedMinY = draft_.minChunkY;
        const i32 savedMaxY = draft_.maxChunkY;
        draft_ = TerrainConfig{};
        draft_.preset = savedPreset;
        draft_.flatHeight = savedFlatHeight;
        draft_.minChunkY = savedMinY;
        draft_.maxChunkY = savedMaxY;
        return WorldGenUiAction::Regenerate;
    }

    for (std::size_t i = 0; i < WorldGenPanelLayout::kSliderCount; ++i) {
        const SliderVisualInfo& s = layout.sliders[i];
        if (s.hitRect.contains(mx, my)) {
            activeSlider_ = static_cast<int>(i);
            const f32 ratio = (mx - s.trackRect.x) / std::max(s.trackRect.w, 1.0f);
            applySliderRatio(activeSlider_, ratio);
            sliderChanged_ = true;
            return activeSlider_ == 8 ? WorldGenUiAction::TerrainAppearanceChanged : WorldGenUiAction::None;
        }
    }

    return WorldGenUiAction::None;
}

void WorldGenUi::onMouseMove(f32 mx, f32 my, i32 vw, i32 vh) {
    if (!open_) {
        return;
    }

    const WorldGenPanelLayout layout = computeLayout(vw, vh);

    if (activeSlider_ >= 0) {
        const SliderVisualInfo& s = layout.sliders[static_cast<std::size_t>(activeSlider_)];
        const f32 ratio = (mx - s.trackRect.x) / std::max(s.trackRect.w, 1.0f);
        applySliderRatio(activeSlider_, ratio);
        sliderChanged_ = true;
        return;
    }

    hoveredButton_ = -1;
    if (layout.seedButtonRect.contains(mx, my)) {
        hoveredButton_ = 0;
    } else if (layout.applyButtonRect.contains(mx, my)) {
        hoveredButton_ = 1;
    } else if (layout.resetButtonRect.contains(mx, my)) {
        hoveredButton_ = 2;
    } else if (layout.closeButtonRect.contains(mx, my)) {
        hoveredButton_ = 3;
    }
}

WorldGenUiAction WorldGenUi::onMouseUp() {
    if (activeSlider_ >= 0) {
        const bool terrainAppearanceSlider = activeSlider_ == 8;
        activeSlider_ = -1;
        if (sliderChanged_) {
            sliderChanged_ = false;
            return terrainAppearanceSlider ? WorldGenUiAction::TerrainAppearanceChanged : WorldGenUiAction::Regenerate;
        }
    }
    return WorldGenUiAction::None;
}

} // namespace voxel
