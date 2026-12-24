#pragma once

#include "core/Types.hpp"
#include "world/HeightmapChunk.hpp"
#include "world/HeightmapMesher.hpp"

#include <algorithm>
#include <array>
#include <memory>

namespace voxel {

/// Underground biome theme assigned by vertical depth floor (Layer 1, 2, 3, 4+).
enum class MineBiome : u8 {
    DirtCavern = 0,    // Layer 1 : Uniform brown earth & stone, Copper + rare Iron (wallHp = 2)
    ClayRuins = 1,     // Layer 2 : Clay & stone ruins, Iron + Copper (wallHp = 4)
    CrystalCavern = 2, // Layer 3 : Bioluminescent crystal stone, Gold/Crystal + Iron (wallHp = 6)
    DeepBasalt = 3,    // Layer 4+: Volcanic deep basalt, rich Gold/Crystal (wallHp = 8)
};

[[nodiscard]] constexpr MineBiome mineBiomeForFloor(i32 floorLevel) noexcept {
    if (floorLevel <= 1) return MineBiome::DirtCavern;
    if (floorLevel == 2) return MineBiome::ClayRuins;
    if (floorLevel == 3) return MineBiome::CrystalCavern;
    return MineBiome::DeepBasalt;
}

[[nodiscard]] constexpr const char* mineBiomeName(MineBiome biome) noexcept {
    switch (biome) {
        case MineBiome::DirtCavern:    return "Dirt Cavern";
        case MineBiome::ClayRuins:     return "Clay & Stone Ruins";
        case MineBiome::CrystalCavern: return "Crystal Cavern";
        case MineBiome::DeepBasalt:    return "Deep Basalt";
    }
    return "Underground";
}

[[nodiscard]] constexpr u8 mineBiomeBaseWallHp(MineBiome biome) noexcept {
    switch (biome) {
        case MineBiome::DirtCavern:    return 2U;
        case MineBiome::ClayRuins:     return 4U;
        case MineBiome::CrystalCavern: return 6U;
        case MineBiome::DeepBasalt:    return 8U;
    }
    return 2U;
}

/// Deterministic biome query for a given underground depth floor.
[[nodiscard]] constexpr MineBiome sampleMineBiomeAt(f32 /*wx*/, f32 /*wz*/, i32 /*seed*/, i32 floorLevel = 1) noexcept {
    return mineBiomeForFloor(floorLevel);
}

/// Single corner sample of a 2.5D Dual Heightmap (Floor + Ceiling) Core Keeper Mine.
/// Where `ceilingY <= floorY + kMineClearanceThreshold`, the cell forms a solid carvable wall.
struct DualHeightCell {
    f32 floorY = 10.0f;
    f32 ceilingY = 10.0f;
    u8 biome = 0;      // MineBiome (0..3)
    u8 oreType = 0;    // 0 = None, 1 = Copper, 2 = Iron, 3 = Gold/Crystal
    u8 wallHp = 0;     // 0 = Open cavern, >0 = Remaining Pickaxe hits to break
    u8 maxWallHp = 0;  // Original wall hardness for crack/damage shading

    [[nodiscard]] bool isSolid() const noexcept {
        return (ceilingY - floorY) <= 0.35f;
    }
    [[nodiscard]] f32 clearance() const noexcept {
        return std::max(0.0f, ceilingY - floorY);
    }
    [[nodiscard]] f32 damageFraction() const noexcept {
        if (maxWallHp == 0U || wallHp >= maxWallHp) {
            return 0.0f;
        }
        return std::clamp(
            1.0f - static_cast<f32>(wallHp) / static_cast<f32>(maxWallHp),
            0.0f,
            1.0f);
    }
};

constexpr f32 kMineBaseFloorY = 10.0f;
constexpr f32 kMineClearanceThreshold = 0.35f;

class MineDualHeightmapChunk {
public:
    explicit MineDualHeightmapChunk(ColumnCoord coord = {}) noexcept : coord_(coord) {}

    [[nodiscard]] ColumnCoord coord() const noexcept { return coord_; }

    [[nodiscard]] static constexpr i32 index(i32 lx, i32 lz) noexcept {
        return lx + lz * kTerrainSamplesPerSide;
    }

    [[nodiscard]] DualHeightCell& at(i32 lx, i32 lz) noexcept {
        return cells_[static_cast<std::size_t>(index(lx, lz))];
    }
    [[nodiscard]] const DualHeightCell& at(i32 lx, i32 lz) const noexcept {
        return cells_[static_cast<std::size_t>(index(lx, lz))];
    }

    [[nodiscard]] f32 minY() const noexcept { return minY_; }
    [[nodiscard]] f32 maxY() const noexcept { return maxY_; }

    void recomputeBounds() noexcept;

private:
    ColumnCoord coord_{};
    std::array<DualHeightCell, kTerrainSampleCount> cells_{};
    f32 minY_ = 8.0f;
    f32 maxY_ = 22.0f;
};

[[nodiscard]] std::unique_ptr<MineDualHeightmapChunk> generateMineDualHeightmapChunk(
    ColumnCoord coord,
    i32 seed,
    i32 floorLevel);

[[nodiscard]] TerrainMeshData buildMineDualHeightmapMesh(const MineDualHeightmapChunk& chunk);

} // namespace voxel
