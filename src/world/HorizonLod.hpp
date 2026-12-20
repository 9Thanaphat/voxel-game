#pragma once

#include "core/Types.hpp"
#include "world/TerrainGenerator.hpp"

#include <glm/vec3.hpp>

#include <cstddef>
#include <vector>

namespace voxel {

constexpr i32 kLodTileBlocks = 64;
constexpr i32 kLodStep = 4;
constexpr i32 kLodCells = kLodTileBlocks / kLodStep; // 16x16 quads per tile

struct LodCoord {
    i32 x = 0;
    i32 z = 0;

    [[nodiscard]] constexpr bool operator==(const LodCoord&) const noexcept = default;
};

struct LodCoordHash {
    [[nodiscard]] std::size_t operator()(const LodCoord& c) const noexcept {
        const u64 hx = static_cast<u64>(static_cast<u32>(c.x)) * 73856093ULL;
        const u64 hz = static_cast<u64>(static_cast<u32>(c.z)) * 83492791ULL;
        return static_cast<std::size_t>(hx ^ hz);
    }
};

struct LodVertex {
    glm::vec3 pos{};
    glm::vec3 normal{};
    glm::vec3 color{};
};

struct LodMeshData {
    std::vector<LodVertex> vertices;
    std::vector<u32> indices;

    [[nodiscard]] bool empty() const noexcept { return indices.empty(); }
};

/// Returns RGB color for a surface BlockId used in distant Horizon LOD tiles.
[[nodiscard]] glm::vec3 lodBlockColor(BlockId id) noexcept;

/// Builds a coarse 64x64 distant-horizon mesh (step = 4 blocks + perimeter skirts).
/// Pure CPU, thread-safe, zero OpenGL dependencies.
[[nodiscard]] LodMeshData buildLodTileMesh(
    const TerrainGenerator& generator,
    LodCoord coord);

} // namespace voxel
