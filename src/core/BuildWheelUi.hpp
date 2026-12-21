#pragma once

#include "core/Types.hpp"
#include "core/WorldGenUi.hpp"
#include "world/BuildSystem.hpp"

#include <array>

namespace voxel {

struct BuildWheelLayout {
    f32 centerX = 0.0f;
    f32 centerY = 0.0f;
    f32 radius = 128.0f;
    std::array<UiRect, 4> pieceRects{};    // 0:Floor (Top), 1:Wall (Right), 2:Ramp (Bottom), 3:Roof (Left)
    std::array<UiRect, 3> materialRects{}; // 0:Wood, 1:Stone, 2:Dirt
    UiRect panelBackdropRect{};
};

/// Pure-CPU radial Build Wheel shown while holding [B].
/// Pick piece shape via compass direction (Top/Right/Bottom/Left) and material (Wood/Stone/Dirt).
class BuildWheelUi {
public:
    void open(BuildPieceType currentType, BuildMaterial currentMat) noexcept {
        open_ = true;
        selectedType_ = currentType;
        selectedMaterial_ = currentMat;
    }

    void close() noexcept { open_ = false; }

    [[nodiscard]] bool isOpen() const noexcept { return open_; }
    [[nodiscard]] BuildPieceType selectedType() const noexcept { return selectedType_; }
    [[nodiscard]] BuildMaterial selectedMaterial() const noexcept { return selectedMaterial_; }

    void cycleMaterial(int delta) noexcept;

    [[nodiscard]] BuildWheelLayout computeLayout(i32 vw, i32 vh) const noexcept;
    void onMouseMove(f32 mx, f32 my, i32 vw, i32 vh) noexcept;
    void onMouseDown(f32 mx, f32 my, i32 vw, i32 vh) noexcept;

private:
    bool open_ = false;
    BuildPieceType selectedType_ = BuildPieceType::Floor;
    BuildMaterial selectedMaterial_ = BuildMaterial::Wood;
};

} // namespace voxel
