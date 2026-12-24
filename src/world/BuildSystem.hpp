#pragma once

#include "core/Types.hpp"
#include "world/StorageSystem.hpp"
#include "world/TreeSystem.hpp"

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
constexpr f32 kBuildThickness = 0.25f;
constexpr f32 kBuildVoxelSize = 0.125f; // Matches 1/8 micro-voxel terrain

struct BuildPieceVertex {
    glm::vec3 pos{0.0f};
    glm::vec3 normal{0.0f, 1.0f, 0.0f};
};

struct BuildPieceMeshData {
    std::vector<BuildPieceVertex> vertices;
    std::vector<u32> indices;

    [[nodiscard]] bool empty() const noexcept { return indices.empty(); }
};

/// Compact 0.125m micro-voxel volume inside a placed build template (Teardown-style).
/// Voxels are stored in piece-local space relative to bottom-center pivot `worldCenter`.
struct BuildVoxelVolume {
    i32 sizeX = 0;
    i32 sizeY = 0;
    i32 sizeZ = 0;
    glm::vec3 localMin{0.0f};
    i32 initialSolidCount = 0;
    i32 solidCount = 0;
    std::vector<u8> voxels; // 0 = air, 1 = wood plank, 2 = darker wood trim

    [[nodiscard]] constexpr std::size_t index(i32 x, i32 y, i32 z) const noexcept {
        return static_cast<std::size_t>(x + y * sizeX + z * sizeX * sizeY);
    }

    [[nodiscard]] bool inBounds(i32 x, i32 y, i32 z) const noexcept {
        return x >= 0 && x < sizeX && y >= 0 && y < sizeY && z >= 0 && z < sizeZ;
    }

    [[nodiscard]] u8 get(i32 x, i32 y, i32 z) const noexcept {
        if (!inBounds(x, y, z)) {
            return 0U;
        }
        return voxels[index(x, y, z)];
    }

    void set(i32 x, i32 y, i32 z, u8 val) noexcept {
        if (!inBounds(x, y, z)) {
            return;
        }
        u8& slot = voxels[index(x, y, z)];
        if (slot == 0U && val != 0U) {
            ++solidCount;
        } else if (slot != 0U && val == 0U) {
            --solidCount;
        }
        slot = val;
    }
};

struct DetachedBuildChunk {
    BuildVoxelVolume volume{};
    glm::vec3 worldCenter{0.0f};
    f32 yawRad = 0.0f;
    f32 halfHeight = 0.2f;
};

struct BuildCarveResult {
    i32 removedVoxels = 0;
    bool shattered = false;
    glm::vec3 worldHitPos{0.0f};
    std::vector<glm::vec3> debrisWorldPositions;
    std::vector<DetachedBuildChunk> detachedChunks; // Intact carved islands (e.g. cut-out circle!)
};

enum class BuildPieceType : u8 {
    Floor = 0,
    Wall = 1,
    Ramp = 2,
    Roof = 3,
    Pillar = 4,
    DoorWall = 5,
    WindowWall = 6,
    Beam = 7,
};

[[nodiscard]] constexpr bool isWallLikePiece(BuildPieceType type) noexcept {
    return type == BuildPieceType::Wall ||
           type == BuildPieceType::DoorWall ||
           type == BuildPieceType::WindowWall;
}

[[nodiscard]] constexpr bool isLogFramePiece(BuildPieceType type) noexcept {
    return type == BuildPieceType::Pillar ||
           type == BuildPieceType::Beam;
}

enum class BuildMaterial : u8 {
    Wood = 0,
    Stone = 1,
    Dirt = 2,
};

[[nodiscard]] constexpr const char* buildMaterialName(BuildMaterial mat) noexcept {
    switch (mat) {
        case BuildMaterial::Stone: return "Stone";
        case BuildMaterial::Dirt:  return "Dirt";
        case BuildMaterial::Wood:  return "Wood";
    }
    return "Wood";
}

[[nodiscard]] constexpr ResourceId buildMaterialToResource(BuildMaterial mat) noexcept {
    switch (mat) {
        case BuildMaterial::Stone: return ResourceId::Stone;
        case BuildMaterial::Dirt:  return ResourceId::Dirt;
        case BuildMaterial::Wood:  return ResourceId::Wood;
    }
    return ResourceId::Wood;
}

[[nodiscard]] constexpr BuildMaterial nextBuildMaterial(BuildMaterial mat) noexcept {
    return static_cast<BuildMaterial>((static_cast<u8>(mat) + 1U) % 3U);
}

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
    BuildMaterial material = BuildMaterial::Wood;
    bool hasWoodSpecies = false;
    TreeSpecies woodSpecies = TreeSpecies::Oak;
    u32 woodTreeSeed = 0U;
    glm::vec3 worldCenter{0.0f}; // Pivot at bottom-center of piece in world space
    f32 yawRad = 0.0f;
    i32 woodCost = 2;
    bool grounded = true;
    f32 stability = 1.0f;        // Valheim structural support [0..1] (1 = grounded Pillar)
    BuildVoxelVolume volume{};
};

struct BuildPlacementPreview {
    BuildPieceData piece{};
    bool valid = false;
    bool overlapping = false;
    bool hasSupport = false;
    bool hasArrowGuide = false;
    glm::vec3 arrowStart{0.0f};
    glm::vec3 arrowEnd{0.0f};
    const char* rejectReason = nullptr;
};

[[nodiscard]] constexpr const char* buildPieceName(BuildPieceType type) noexcept {
    switch (type) {
        case BuildPieceType::Floor:      return "Wood Floor";
        case BuildPieceType::Wall:       return "Wood Wall";
        case BuildPieceType::Ramp:       return "Wood Ramp";
        case BuildPieceType::Roof:       return "Wood Roof";
        case BuildPieceType::Pillar:     return "Wood Pillar";
        case BuildPieceType::DoorWall:   return "Wood Door";
        case BuildPieceType::WindowWall: return "Wood Window";
        case BuildPieceType::Beam:       return "Wood Beam";
    }
    return "Piece";
}

[[nodiscard]] constexpr const char* buildPieceName(BuildPieceType type, BuildMaterial mat) noexcept {
    if (mat == BuildMaterial::Stone) {
        switch (type) {
            case BuildPieceType::Floor:      return "Stone Floor";
            case BuildPieceType::Wall:       return "Stone Wall";
            case BuildPieceType::Ramp:       return "Stone Ramp";
            case BuildPieceType::Roof:       return "Stone Roof";
            case BuildPieceType::Pillar:     return "Stone Pillar";
            case BuildPieceType::DoorWall:   return "Stone Door";
            case BuildPieceType::WindowWall: return "Stone Window";
            case BuildPieceType::Beam:       return "Stone Beam";
        }
    } else if (mat == BuildMaterial::Dirt) {
        switch (type) {
            case BuildPieceType::Floor:      return "Dirt Floor";
            case BuildPieceType::Wall:       return "Dirt Wall";
            case BuildPieceType::Ramp:       return "Dirt Ramp";
            case BuildPieceType::Roof:       return "Dirt Roof";
            case BuildPieceType::Pillar:     return "Dirt Pillar";
            case BuildPieceType::DoorWall:   return "Dirt Door";
            case BuildPieceType::WindowWall: return "Dirt Window";
            case BuildPieceType::Beam:       return "Dirt Beam";
        }
    }
    return buildPieceName(type);
}

[[nodiscard]] constexpr const char* buildPieceShortName(BuildPieceType type) noexcept {
    switch (type) {
        case BuildPieceType::Floor:      return "FLR";
        case BuildPieceType::Wall:       return "WAL";
        case BuildPieceType::Ramp:       return "RMP";
        case BuildPieceType::Roof:       return "ROF";
        case BuildPieceType::Pillar:     return "PIL";
        case BuildPieceType::DoorWall:   return "DOR";
        case BuildPieceType::WindowWall: return "WIN";
        case BuildPieceType::Beam:       return "BEM";
    }
    return "---";
}

[[nodiscard]] constexpr i32 buildPieceWoodCost(BuildPieceType type) noexcept {
    switch (type) {
        case BuildPieceType::Floor:      return 2;
        case BuildPieceType::Wall:       return 2;
        case BuildPieceType::Ramp:       return 3;
        case BuildPieceType::Roof:       return 2;
        case BuildPieceType::Pillar:     return 1;
        case BuildPieceType::DoorWall:   return 2;
        case BuildPieceType::WindowWall: return 2;
        case BuildPieceType::Beam:       return 1;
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

/// Computes Valheim-style structural stability [0..1] for every piece seeded from grounded Pillars.
[[nodiscard]] std::unordered_map<BuildCellKey, f32, BuildCellKeyHash> computeBuildStability(
    const std::unordered_map<BuildCellKey, BuildPieceData, BuildCellKeyHash>& pieces,
    const std::function<std::optional<f32>(f32, f32)>& sampleTerrainY);

/// Finds all pieces that are NO longer connected to a grounded Pillar after a piece is removed.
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

/// Builds a framed 0.125m micro-voxel volume for a template piece.
[[nodiscard]] BuildVoxelVolume makeBuildPieceVolume(BuildPieceType type);

/// Builds a cylindrical 0.125m destructible voxel volume for a tree's lower trunk
/// so the Chisel carving engine can cut real notches straight into the wood!
[[nodiscard]] BuildVoxelVolume makeTreeTrunkVoxelVolume(f32 radius, f32 height);

/// Greedy-meshes a piece's 0.125m micro-voxel volume with hidden-face culling (pure CPU).
[[nodiscard]] BuildPieceMeshData buildPieceVolumeMesh(const BuildVoxelVolume& vol);

/// Smooth Surface Nets mesher for carved organic tree trunks & stumps
/// (uses the exact same BuildVoxelVolume as Chisel, rendered smooth with zero blocky stairs!).
[[nodiscard]] BuildPieceMeshData buildSmoothTrunkMesh(const BuildVoxelVolume& vol);

/// Carves a spherical hole into a placed piece's micro-voxel volume at worldHitPos.
[[nodiscard]] BuildCarveResult carveBuildPieceAtWorldPoint(
    BuildPieceData& piece,
    const glm::vec3& worldHitPos,
    f32 radius);

/// Adds solid 0.125m wood voxels onto a placed piece's volume near worldTargetPos.
/// Returns the number of newly filled voxels.
[[nodiscard]] i32 addBuildPieceVoxelsAtWorldPoint(
    BuildPieceData& piece,
    const glm::vec3& worldTargetPos,
    f32 radius);

/// Detailed raycast returning both key and world hit point (steps through carved voxels!).
struct BuildPieceHit {
    BuildCellKey key{};
    f32 distance = 0.0f;
    glm::vec3 hitPos{0.0f};
};

[[nodiscard]] std::optional<BuildPieceHit> raycastBuildPiecesHit(
    const glm::vec3& origin,
    const glm::vec3& rawDir,
    f32 maxDist,
    const std::unordered_map<BuildCellKey, BuildPieceData, BuildCellKeyHash>& pieces) noexcept;

/// Raycasts against placed build pieces for demolishing/refunding wood.
[[nodiscard]] std::optional<BuildCellKey> raycastBuildPieces(
    const glm::vec3& origin,
    const glm::vec3& rawDir,
    f32 maxDist,
    const std::unordered_map<BuildCellKey, BuildPieceData, BuildCellKeyHash>& pieces) noexcept;

} // namespace voxel
