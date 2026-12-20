#pragma once

#include "core/Types.hpp"
#include "gfx/Renderer.hpp"
#include "world/Chunk.hpp"
#include "world/ChunkWorkerPool.hpp"
#include "world/HorizonLod.hpp"
#include "world/TerrainGenerator.hpp"

#include <entt/entt.hpp>
#include <glm/vec3.hpp>

#include <memory>
#include <optional>
#include <unordered_map>
#include <vector>

namespace voxel {

struct WorldConfig {
    i32 seed = 1337;
    i32 horizontalRadius = 8;
    i32 verticalRadius = 6;
    i32 minChunkY = -8;
    i32 maxChunkY = 14;
    TerrainConfig terrain{};
    u32 maxGenDispatchPerFrame = 24;
    u32 maxMeshDispatchPerFrame = 24;
    u32 maxGpuUploadsPerFrame = 10;
    u32 maxUrgentRemeshPerFrame = 4;
    u32 maxPendingWorkerTasks = 144;
    bool enableHorizonLod = true;
    i32 lodRadiusTiles = 8; // 8 * 64 = 512 blocks horizon view distance
    u32 maxLodDispatchPerFrame = 8;
    u32 maxLodUploadsPerFrame = 4;
    u32 workerThreads = 0; // 0 = auto (hardware_concurrency - 2)
};

struct WorldStats {
    u32 loadedChunks = 0;
    u32 meshedChunks = 0;
    u32 pendingGen = 0;
    u32 pendingMesh = 0;
    u32 cachedColumns = 0;
    u32 loadedLodTiles = 0;
};

struct TopBlockSample {
    BlockId block = BlockId::Air;
    i32 y = 0;
};

/// Main-thread 3D chunk streaming manager coordinating ChunkWorkerPool,
/// 2D ColumnMeta caching, and bounded GPU mesh uploads into EnTT.
class World {
public:
    explicit World(const WorldConfig& config = {});
    ~World() = default;

    World(const World&) = delete;
    World& operator=(const World&) = delete;
    World(World&&) = delete;
    World& operator=(World&&) = delete;

    /// Advances 3D streaming, Horizon LOD tiles, worker tasks, and bounded GPU uploads.
    WorldStats update(
        const glm::vec3& cameraPos,
        entt::registry& registry,
        Renderer& renderer);

    /// Returns the block at world integer coordinates (Air if chunk not yet loaded).
    [[nodiscard]] BlockId getBlock(i32 wx, i32 wy, i32 wz) const noexcept;

    /// Returns the 4-channel light sample at world integer coordinates.
    [[nodiscard]] LightSample getLight(i32 wx, i32 wy, i32 wz) const noexcept;

    /// Returns true if the given 3D chunk has finished generating and is loaded.
    [[nodiscard]] bool isChunkLoaded(ChunkCoord coord) const noexcept;

    /// Returns the deterministic terrain surface Y at world (wx, wz) for safe spawning.
    [[nodiscard]] i32 surfaceHeightAt(i32 wx, i32 wz);

    /// Race-free Copy-on-Write block edit on the main thread; queues immediate remesh.
    bool setBlock(i32 wx, i32 wy, i32 wz, BlockId id);

    /// Samples the highest non-air block at (wx, wz) across currently loaded vertical chunks.
    [[nodiscard]] std::optional<TopBlockSample> sampleTopBlock(i32 wx, i32 wz) const noexcept;

    /// Generates an RGBA8 top-down terrain map (North = +Y / top, East = +X / right).
    void buildTopDownMapPixels(
        i32 centerX,
        i32 centerZ,
        i32 mapSize,
        i32 blocksPerPixel,
        std::vector<u8>& outRgba) const;

    [[nodiscard]] const WorldConfig& config() const noexcept { return config_; }
    [[nodiscard]] i32 waterLevel() const noexcept { return generator_->config().waterLevel; }
    [[nodiscard]] u32 workerCount() const noexcept { return workers_.workerCount(); }

private:
    struct ChunkSlot {
        std::shared_ptr<const Chunk> data;
        entt::entity entity{entt::null};
        u64 genVersion = 0;
        u64 meshVersion = 0;
        bool genInFlight = false;
        bool meshInFlight = false;
        bool meshDirty = false;
        bool urgentMesh = false;
        bool hasMesh = false;
    };

    struct LodSlot {
        entt::entity entity{entt::null};
        u64 version = 0;
        bool inFlight = false;
        bool ready = false;
    };

    [[nodiscard]] std::shared_ptr<const ColumnMeta> getOrCreateColumn(ColumnCoord col);
    [[nodiscard]] ChunkNeighborhood buildNeighborhood(ChunkCoord coord) const;
    void applyUploadedMesh(
        ChunkCoord coord,
        ChunkSlot& slot,
        const ChunkMeshData& mesh,
        entt::registry& registry,
        const Renderer& renderer);
    void rebuildStreamingOffsets();
    void rebuildLodOffsets();
    void drainGeneratedChunks();
    void propagateLightIntoNewChunk(ChunkCoord coord);
    void unloadOutOfRangeChunks(ChunkCoord center, entt::registry& registry);
    void dispatchGenerationTasks(ChunkCoord center);
    void remeshUrgentChunks(ChunkCoord center, entt::registry& registry, const Renderer& renderer);
    void dispatchMeshTasks(ChunkCoord center);
    void uploadReadyMeshes(entt::registry& registry, const Renderer& renderer);
    void updateHorizonLod(ChunkCoord center, entt::registry& registry, Renderer& renderer);
    void updateNearMask(ChunkCoord center, Renderer& renderer);
    void pruneUnusedColumns();

    static constexpr i32 kNearMaskSize = 64;

    WorldConfig config_{};
    std::shared_ptr<const TerrainGenerator> generator_;
    ChunkWorkerPool workers_;

    std::unordered_map<ColumnCoord, std::shared_ptr<const ColumnMeta>, ColumnCoordHash> columns_;
    std::unordered_map<ChunkCoord, ChunkSlot, ChunkCoordHash> slots_;
    std::vector<ChunkCoord> streamingOffsets_;
    u64 nextGenVersion_ = 1;

    std::unordered_map<LodCoord, LodSlot, LodCoordHash> lodSlots_;
    std::vector<LodCoord> lodOffsets_;
    u64 nextLodVersion_ = 1;

    std::vector<u8> nearMaskPixels_;
    i32 lastMaskOriginX_ = 0x7FFFFFFF;
    i32 lastMaskOriginZ_ = 0x7FFFFFFF;
    bool nearMaskDirty_ = true;
};

} // namespace voxel
