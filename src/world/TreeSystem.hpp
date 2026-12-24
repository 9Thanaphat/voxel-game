#pragma once

#include "core/Types.hpp"
#include "world/TerrainGenerator.hpp"

#include <glm/vec3.hpp>

#include <optional>
#include <vector>

namespace voxel {

enum class TreeSpecies : u8 {
    Oak = 0,
    Pine = 1,
    Birch = 2,
    Maple = 3,
    Sakura = 4,
    Acacia = 5,
    Willow = 6,
    Redwood = 7,
    Cypress = 8,
    Deadwood = 9,
};

constexpr std::size_t kTreeSpeciesCount = 10U;

struct TreePalette {
    glm::vec3 barkColor{0.40f, 0.27f, 0.16f};
    glm::vec3 foliageTint{0.92f, 0.98f, 0.82f};
    f32 foliageLayer = 0.0f; // 0 = broadleaf (oak tex), 1 = needle (pine tex)
};

[[nodiscard]] const char* treeSpeciesName(TreeSpecies species) noexcept;
[[nodiscard]] TreePalette treePaletteFor(TreeSpecies species, u32 treeSeed) noexcept;

enum class TreeGrowthStage : u8 {
    Sapling = 0,
    Young = 1,
    Mature = 2,
    Elder = 3,
};

/// One tapered cylinder in local tree space (before yaw/scale/fall transform).
struct TreeBranchSegment {
    glm::vec3 start{0.0f};
    glm::vec3 end{0.0f};
    f32 radiusStart = 0.25f;
    f32 radiusEnd = 0.15f;
    u8 depth = 0; // 0 = trunk, 1 = primary branch, 2 = twig
    u8 phase = 0; // Stable wind phase seed for this branch
};

/// One crossed-X foliage cluster anchored to a branch tip.
struct TreeFoliageCluster {
    glm::vec3 center{0.0f};
    glm::vec3 crownCenter{0.0f}; // Used for spherical canopy normals in the shader.
    f32 radius = 1.0f;
    f32 rotationRad = 0.0f;
    f32 shade = 1.0f;
    u8 variant = 0;
    u8 phase = 0;
};

/// Fully deterministic CPU skeleton for one tree at one growth value.
struct TreeSkeleton {
    std::vector<TreeBranchSegment> branches;
    std::vector<TreeFoliageCluster> foliage;
    f32 trunkColliderRadius = 0.30f;
    f32 trunkColliderHeight = 3.5f;
    glm::vec3 localBoundsMin{-2.0f, 0.0f, -2.0f};
    glm::vec3 localBoundsMax{2.0f, 6.0f, 2.0f};
};

struct TreePlacement {
    u64 key = 0;
    u64 treeSeed = 0;
    TreeSpecies species = TreeSpecies::Oak;
    glm::vec3 basePos{0.0f};
    f32 scale = 1.0f;
    f32 yawRad = 0.0f;
    f32 initialGrowth = 1.0f;
    i32 maxHp = 4;
    i32 woodYield = 3;
};

struct TreeHit {
    f32 distance = 0.0f;
    glm::vec3 point{0.0f};
};

/// Generates a deterministic, stable 64-bit key from world integer (wx, wz).
[[nodiscard]] constexpr u64 makeTreeKey(i32 wx, i32 wz) noexcept {
    const u64 x = static_cast<u64>(static_cast<u32>(wx));
    const u64 z = static_cast<u64>(static_cast<u32>(wz));
    return (x << 32U) | z;
}

[[nodiscard]] constexpr f32 clampTreeGrowth(f32 growth) noexcept {
    return (growth < 0.15f) ? 0.15f : ((growth > 1.0f) ? 1.0f : growth);
}

[[nodiscard]] TreeGrowthStage treeGrowthStage(f32 growth) noexcept;

/// Builds the procedural branch + foliage skeleton for a tree at its current growth.
[[nodiscard]] TreeSkeleton buildDynamicTreeSkeleton(
    TreeSpecies species,
    u32 treeSeed,
    f32 growth,
    f32 overallScale);

[[nodiscard]] i32 treeMaxHpForGrowth(TreeSpecies species, f32 growth) noexcept;
[[nodiscard]] i32 treeWoodYieldForGrowth(
    TreeSpecies species,
    f32 growth,
    f32 overallScale) noexcept;

/// Pure CPU deterministic tree placement for a single Overworld column.
/// Never generates trees underwater, above snowline, or on steep rocky cliffs.
[[nodiscard]] std::vector<TreePlacement> generateColumnTrees(
    i32 worldSeed,
    const ColumnMeta& column,
    i32 waterLevel,
    i32 snowLevel);

/// Tests a ray against a vertical finite cylinder representing a tree trunk.
[[nodiscard]] std::optional<TreeHit> raycastTreeTrunk(
    const glm::vec3& rayOrigin,
    const glm::vec3& rayDir,
    f32 maxDistance,
    const glm::vec3& basePos,
    f32 trunkRadius,
    f32 trunkHeight) noexcept;

} // namespace voxel
