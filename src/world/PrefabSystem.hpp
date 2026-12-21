#pragma once

#include "core/Types.hpp"
#include "world/BuildSystem.hpp"

#include <glm/vec3.hpp>

#include <filesystem>
#include <optional>
#include <string>
#include <unordered_map>
#include <vector>

namespace voxel {

struct PrefabPieceRecord {
    BuildCellKey key{};
    BuildMaterial material = BuildMaterial::Wood;
    glm::vec3 localCenter{0.0f};
    f32 yawRad = 0.0f;
    i32 woodCost = 2;
    BuildVoxelVolume volume{};
};

struct PrefabData {
    std::string name = "custom_prefab";
    glm::vec3 boundsMin{0.0f};
    glm::vec3 boundsMax{0.0f};
    std::vector<PrefabPieceRecord> pieces;

    [[nodiscard]] bool empty() const noexcept { return pieces.empty(); }
    [[nodiscard]] glm::vec3 size() const noexcept { return boundsMax - boundsMin; }
};

/// Computes a tight collision AABB across all solid 0.125m voxels in `pieces`,
/// and shifts the entire prefab so its bottom-center rests cleanly at `(0, 0, 0)`.
/// Returns true when at least one solid voxel was found.
bool buildAndCenterPrefab(
    const std::unordered_map<BuildCellKey, BuildPieceData, BuildCellKeyHash>& pieces,
    const std::string& name,
    PrefabData& outPrefab,
    glm::vec3& outShiftApplied);

/// Serializes a PrefabData to a compact human-readable ASCII file (`VOXEL_PREFAB_V1`).
bool savePrefabToFile(const std::filesystem::path& path, const PrefabData& prefab);

/// Loads a PrefabData previously written by `savePrefabToFile`.
[[nodiscard]] std::optional<PrefabData> loadPrefabFromFile(const std::filesystem::path& path);

} // namespace voxel
