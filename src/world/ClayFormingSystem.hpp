#pragma once

#include "core/Types.hpp"
#include "world/StorageSystem.hpp"

#include <glm/vec3.hpp>

#include <array>
#include <optional>
#include <vector>

namespace voxel {

/// Vintage Story-style voxel clay forming grid (16x16 per layer, built bottom-up).
inline constexpr i32 kClayGrid = 16;
inline constexpr i32 kClayMaxLayers = 14;
inline constexpr f32 kClayVoxelSize = 0.042f; // 16 * 0.042 = 0.672m plate span
inline constexpr f32 kClayPlateSpan = static_cast<f32>(kClayGrid) * kClayVoxelSize;
inline constexpr i32 kClayVoxelsPerItem = 25; // 1 Clay item = 25 clay voxels (VS style)

enum class ClayRecipeId : u8 {
    CookingPot = 0,
    Bowl = 1,
    StorageJar = 2,
    Crucible = 3,
    IngotMold = 4,
    Bricks = 5,
};

inline constexpr std::size_t kClayRecipeCount = 6U;

struct ClayRecipe {
    ClayRecipeId id = ClayRecipeId::CookingPot;
    const char* name = "Cooking Pot";
    i32 layers = 0;
    std::vector<u8> mask; // [y * kClayGrid * kClayGrid + z * kClayGrid + x] (1 = required clay)
    i32 totalVoxels = 0;
    ResourceId rawOutput = ResourceId::RawPot;
    i32 outputCount = 1;
    i32 estimatedClayItems = 1;

    [[nodiscard]] bool needs(i32 x, i32 y, i32 z) const noexcept {
        if (x < 0 || x >= kClayGrid || z < 0 || z >= kClayGrid || y < 0 || y >= layers) {
            return false;
        }
        return mask[static_cast<std::size_t>(x + kClayGrid * (z + kClayGrid * y))] != 0U;
    }
};

[[nodiscard]] const ClayRecipe& clayRecipe(ClayRecipeId id);
[[nodiscard]] const std::array<ClayRecipeId, kClayRecipeCount>& allClayRecipeIds() noexcept;

struct ClayWorkpiece {
    ClayRecipeId recipe = ClayRecipeId::CookingPot;
    std::vector<u8> voxels; // 1 = placed clay voxel, 0 = empty
    i32 currentLayer = 0;   // Lowest incomplete layer (0..layers-1)
    i32 clayVoxelBudget = 0;
    i32 clayItemsSpent = 0;
    i32 filledTarget = 0;
    i32 excessCount = 0;
    f32 matchPercent = 0.0f;
    f32 excessPercent = 0.0f;

    [[nodiscard]] bool has(i32 x, i32 y, i32 z) const noexcept {
        const i32 layers = clayRecipe(recipe).layers;
        if (x < 0 || x >= kClayGrid || z < 0 || z >= kClayGrid || y < 0 || y >= layers) {
            return false;
        }
        const std::size_t idx = static_cast<std::size_t>(x + kClayGrid * (z + kClayGrid * y));
        return idx < voxels.size() && voxels[idx] != 0U;
    }
};

struct ClayVertex {
    glm::vec3 pos{0.0f}; // Local coords centered on plate X/Z, Y >= 0
    glm::vec3 normal{0.0f, 1.0f, 0.0f};
    f32 excess = 0.0f;   // 0 = correct clay, 1 = extra/wrong voxel (red)
};

struct ClayMeshData {
    std::vector<ClayVertex> vertices;
    std::vector<u32> indices;
    [[nodiscard]] bool empty() const noexcept { return indices.empty(); }
};

struct ClayVoxelHit {
    glm::ivec3 cell{0};       // Target cell to place/remove
    glm::ivec3 hitCell{0};    // Cell that was directly hit
    glm::ivec3 normal{0, 1, 0};
    f32 distance = 0.0f;
    bool hitSolid = false;    // True if hit an existing clay voxel, false if hit layer guide
};

[[nodiscard]] ClayWorkpiece makeClayWorkpiece(ClayRecipeId id);

/// Adds (carve=false) or removes (carve=true) a brush x brush footprint on the active layer.
/// Returns signed voxel count delta (positive = placed, negative = removed).
[[nodiscard]] i32 applyClayVoxelBrush(
    ClayWorkpiece& work,
    i32 cx,
    i32 cy,
    i32 cz,
    i32 brushSize,
    bool carve) noexcept;

/// Recomputes currentLayer, matchPercent, excessPercent, and counts.
void recomputeClayState(ClayWorkpiece& work) noexcept;

/// Returns true when all layers match the recipe target mask (VS style: exact match).
[[nodiscard]] bool isClayWorkpieceComplete(const ClayWorkpiece& work) noexcept;

/// Builds crisp flat-shaded voxel mesh for placed clay (red tint on excess voxels).
[[nodiscard]] ClayMeshData buildClaySurfaceMesh(const ClayWorkpiece& work);

/// Builds crisp ghost voxel guide mesh for ONLY the missing voxels on `work.currentLayer`.
[[nodiscard]] ClayMeshData buildClayLayerGhostMesh(const ClayWorkpiece& work);

/// Builds full recipe preview ghost mesh (used for recipe validation & tests).
[[nodiscard]] ClayMeshData buildClayGhostMesh(ClayRecipeId id);

/// Raycasts existing clay voxels + active layer plane (exact Vintage Story feel).
[[nodiscard]] std::optional<ClayVoxelHit> raycastClayWorkpiece(
    const glm::vec3& rayOrigin,
    const glm::vec3& rayDir,
    f32 maxDistance,
    const glm::vec3& plateBasePos,
    const ClayWorkpiece& work) noexcept;

/// Simple raycast against a Forming Plate bounding volume.
[[nodiscard]] std::optional<f32> raycastClayPlate(
    const glm::vec3& rayOrigin,
    const glm::vec3& rayDir,
    f32 maxDistance,
    const glm::vec3& plateBasePos) noexcept;

} // namespace voxel
