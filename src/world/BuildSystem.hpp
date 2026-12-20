#pragma once

#include "core/Types.hpp"

#include <glm/vec3.hpp>

#include <array>
#include <cstddef>
#include <functional>
#include <optional>
#include <unordered_map>
#include <vector>

namespace voxel {

constexpr f32 kBuildGridSize = 4.0f;
constexpr f32 kBuildWallHeight = 3.2f;
constexpr f32 kBuildThickness = 0.22f;

enum class BuildPieceType : u8 {
    Floor = 0,
    Wall = 1,
    Ramp = 2,
    Roof = 3,
};

struct BuildCellKey {
    i32 gx = 0;
    i32 gy = 0;
    i32 gz = 0;
    BuildPieceType type = BuildPieceType::Floor;
    u8 rot = 0; // 0:N (+Z/-Z normalized), 1:E, 2:S, 3:W

    [[nodiscard]] constexpr bool operator==(const BuildCellKey&) const noexcept = default;
};

struct BuildCellKeyHash {
    [[nodiscard]] std::size_t operator()(const BuildCellKey& k) const noexcept {
        u64 h = static_cast<u64>(static_cast<u32>(k.gx)) * 73856093ULL;
        h ^= static_cast<u64>(static_cast<u32>(k.gy)) * 19349663ULL;
        h ^= static_cast<u64>(static_cast<u32>(k.gz)) * 83492791ULL;
        h ^= static_cast<u64>(static_cast<u8>(k.type)) * 2654435761ULL;
        h ^= static_cast<u64>(k.rot) * 1597334677ULL;
        return static_cast<std::size_t>(h);
    }
};

struct BuildPieceData {
    BuildCellKey key{};
    glm::vec3 worldCenter{0.0f}; // Pivot at bottom-center of piece in world space
    f32 yawRad = 0.0f;
    i32 woodCost = 2;
    bool grounded = true;
};

struct BuildPlacementPreview {
    BuildPieceData piece{};
    bool valid = false;
    bool overlapping = false;
    bool hasSupport = false;
};

[[nodiscard]] constexpr const char* buildPieceName(BuildPieceType type) noexcept {
    switch (type) {
        case BuildPieceType::Floor: return "Wood Floor";
        case BuildPieceType::Wall:  return "Wood Wall";
        case BuildPieceType::Ramp:  return "Wood Ramp";
        case BuildPieceType::Roof:  return "Wood Roof";
    }
    return "Piece";
}

[[nodiscard]] constexpr const char* buildPieceShortName(BuildPieceType type) noexcept {
    switch (type) {
        case BuildPieceType::Floor: return "FLR";
        case BuildPieceType::Wall:  return "WAL";
        case BuildPieceType::Ramp:  return "RMP";
        case BuildPieceType::Roof:  return "ROF";
    }
    return "---";
}

[[nodiscard]] constexpr i32 buildPieceWoodCost(BuildPieceType type) noexcept {
    switch (type) {
        case BuildPieceType::Floor: return 2;
        case BuildPieceType::Wall:  return 2;
        case BuildPieceType::Ramp:  return 3;
        case BuildPieceType::Roof:  return 2;
    }
    return 2;
}

/// Converts a BuildCellKey into world bottom-center pivot and yaw rotation (radians).
[[nodiscard]] glm::vec3 buildPieceWorldCenter(const BuildCellKey& key) noexcept;
[[nodiscard]] f32 buildPieceYawRad(const BuildCellKey& key) noexcept;

/// True if this piece is directly anchored to the heightmap ground (within tolerance).
[[nodiscard]] bool isBuildPieceGroundedToTerrain(
    const BuildPieceData& piece,
    const std::function<std::optional<f32>(f32, f32)>& sampleTerrainY) noexcept;

/// True if piece A and piece B touch structurally on the 4x4x3.2m grid.
[[nodiscard]] bool areBuildPiecesConnected(
    const BuildCellKey& a,
    const BuildCellKey& b) noexcept;

/// Computes the Fortnite-style grid-snapped preview for aiming ray `(origin, dir)`.
[[nodiscard]] BuildPlacementPreview computeBuildPlacement(
    const glm::vec3& origin,
    const glm::vec3& dir,
    f32 reach,
    BuildPieceType type,
    u8 rotOffset,
    const std::function<std::optional<f32>(f32, f32)>& sampleTerrainY,
    const std::unordered_map<BuildCellKey, BuildPieceData, BuildCellKeyHash>& existing);

/// Finds all pieces that are NO longer connected to terrain after a piece is removed.
[[nodiscard]] std::vector<BuildCellKey> findUnsupportedPieces(
    const std::unordered_map<BuildCellKey, BuildPieceData, BuildCellKeyHash>& pieces,
    const std::function<std::optional<f32>(f32, f32)>& sampleTerrainY);

/// Highest walkable surface Y across all Floors, Ramps, and Roofs beneath (wx, wz).
[[nodiscard]] std::optional<f32> sampleBuildSupportY(
    f32 wx,
    f32 curFeetY,
    f32 wz,
    const std::unordered_map<BuildCellKey, BuildPieceData, BuildCellKeyHash>& pieces) noexcept;

/// Checks whether a player AABB at (px, py, pz) overlaps any solid placed Wall piece.
[[nodiscard]] bool collidesWithBuildWalls(
    f32 px,
    f32 py,
    f32 pz,
    f32 halfWidth,
    f32 height,
    const std::unordered_map<BuildCellKey, BuildPieceData, BuildCellKeyHash>& pieces) noexcept;

/// Raycasts against placed build pieces for demolishing/refunding wood.
[[nodiscard]] std::optional<BuildCellKey> raycastBuildPieces(
    const glm::vec3& origin,
    const glm::vec3& rawDir,
    f32 maxDist,
    const std::unordered_map<BuildCellKey, BuildPieceData, BuildCellKeyHash>& pieces) noexcept;

} // namespace voxel
