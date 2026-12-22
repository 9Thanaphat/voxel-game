#pragma once

#include "core/Types.hpp"
#include "gfx/Renderer.hpp"
#include "world/Chunk.hpp"
#include "world/ChunkWorkerPool.hpp"
#include "world/BuildSystem.hpp"
#include "world/HeightmapChunk.hpp"
#include "world/RiverSystem.hpp"
#include "world/TerrainGenerator.hpp"

#include <entt/entt.hpp>
#include <glm/vec3.hpp>

#include <memory>
#include <deque>
#include <optional>
#include <unordered_map>
#include <unordered_set>
#include <vector>

namespace voxel {

struct WorldConfig {
    WorldLayerId layer{};
    i32 seed = 1337;
    i32 horizontalRadius = 8;
    i32 verticalRadius = 6;
    i32 minChunkY = -2;
    i32 maxChunkY = 14;
    TerrainConfig terrain{};
    u32 maxGenDispatchPerFrame = 32;
    u32 maxGenDrainPerFrame = 16;
    u32 maxMeshDispatchPerFrame = 32;
    u32 maxGpuUploadsPerFrame = 14;
    u32 maxUrgentRemeshPerFrame = 4;
    u32 maxPendingWorkerTasks = 192;
    u32 workerThreads = 0; // 0 = auto (hardware_concurrency - 2)
};

struct WorldStats {
    u32 loadedChunks = 0;
    u32 meshedChunks = 0;
    u32 pendingGen = 0;
    u32 pendingMesh = 0;
    u32 cachedColumns = 0;
};

struct WorldLoadProgress {
    u32 completedColumns = 0;
    u32 totalColumns = 0;
    f32 progress = 0.0f; // Normalized [0..1]
    bool ready = false;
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

    /// Advances 3D streaming, worker tasks, and bounded GPU uploads.
    WorldStats update(
        const glm::vec3& cameraPos,
        entt::registry& registry,
        Renderer& renderer,
        const glm::vec3& cameraForward = glm::vec3{0.0f});

    /// Measures streaming readiness & normalized loading progress across columnOffsets_ around centerPos.
    [[nodiscard]] WorldLoadProgress loadProgress(const glm::vec3& centerPos) const noexcept;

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
    [[nodiscard]] bool isHeightmapMode() const noexcept {
        return config_.layer.type == WorldLayerType::Overworld;
    }
    [[nodiscard]] f32 waterLevelY() const noexcept {
        return static_cast<f32>(generator_->config().waterLevel) + 0.8f;
    }
    [[nodiscard]] i32 waterLevel() const noexcept { return generator_->config().waterLevel; }
    [[nodiscard]] i32 snowLevel() const noexcept { return generator_->config().snowLevel; }
    [[nodiscard]] u32 workerCount() const noexcept { return workers_.workerCount(); }
    [[nodiscard]] const std::unordered_map<ColumnCoord, std::shared_ptr<const ColumnMeta>, ColumnCoordHash>&
    columns() const noexcept {
        return columns_;
    }

    /// Returns true if the heightmap chunk covering world (wx, wz) is loaded.
    [[nodiscard]] bool isHeightmapLoaded(f32 wx, f32 wz) const noexcept;

    /// Exact triangle height on loaded Overworld heightmap (nullopt if unloaded or in Mine).
    [[nodiscard]] std::optional<f32> sampleHeightmapY(f32 wx, f32 wz) const noexcept;
    void setTerrainMeshCellSize(i32 meters) noexcept;
    [[nodiscard]] i32 terrainMeshCellSize() const noexcept {
        return config_.terrain.meshCellSize;
    }

    /// Applies a smooth Valheim-style circular terraform brush on Overworld heightmap.
    /// Returns true if any vertex height or dirt weight changed.
    bool applyTerraformBrush(
        f32 centerX,
        f32 centerZ,
        f32 radius,
        TerraformMode mode,
        f32 strength,
        f32 targetY,
        entt::registry& registry,
        const Renderer& renderer,
        f32 maxDigDepth = kMaxDigDepth);

    /// Gradually moves loose soil down steep slopes near recent excavations.
    void stepSoilSlump(f32 dt, entt::registry& registry, const Renderer& renderer);

    /// True if world (wx, wz) lies inside a deterministic spline river channel.
    [[nodiscard]] bool isInRiverChannel(f32 wx, f32 wz) const noexcept;

    /// Steps the active-chunk 2D shallow-water trench-flow simulation (~12 Hz).
    void stepDynamicWater(
        f32 dt,
        entt::registry& registry,
        const Renderer& renderer,
        const std::unordered_map<BuildCellKey, BuildPieceData, BuildCellKeyHash>& buildPieces);
    void notifyWaterBarrierChanged() noexcept;
    [[nodiscard]] bool spawnWaterSpring(f32 wx, f32 wz, std::optional<f32> sourceY = std::nullopt) noexcept;
    [[nodiscard]] std::optional<glm::ivec2> findWaterSpringNear(f32 wx, f32 wz, f32 radius) const noexcept;
    [[nodiscard]] bool setWaterSpringSettings(i32 wx, i32 wz, const WaterSpringSettings& settings) noexcept;
    [[nodiscard]] std::optional<WaterSpringSettings> waterSpringSettings(i32 wx, i32 wz) const noexcept;

private:
    void queueSoilSlump(i32 x, i32 z);
    void writeTerrainVertex(i32 x, i32 z, f32 delta, f32 dirt,
        std::unordered_set<ColumnCoord, ColumnCoordHash>& dirty);
    void refreshEditedTerrain(const std::unordered_set<ColumnCoord, ColumnCoordHash>& dirty,
        entt::registry& registry, const Renderer& renderer);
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

    struct HeightmapSlot {
        std::shared_ptr<HeightmapChunk> data;
        entt::entity entity{entt::null};
        bool meshDirty = false;
    };

    struct RegionCoordHash {
        [[nodiscard]] std::size_t operator()(const RegionCoord& r) const noexcept {
            const u64 hx = static_cast<u64>(static_cast<u32>(r.x)) * 73856093ULL;
            const u64 hz = static_cast<u64>(static_cast<u32>(r.z)) * 83492791ULL;
            return static_cast<std::size_t>(hx ^ hz);
        }
    };

    struct RiverRegionSlot {
        std::vector<RiverPath> paths;
        entt::entity entity{entt::null};
    };

    [[nodiscard]] std::shared_ptr<const ColumnMeta> getOrCreateColumn(ColumnCoord col);
    [[nodiscard]] ChunkNeighborhood buildNeighborhood(ChunkCoord coord) const;
    void applyUploadedMesh(
        ChunkCoord coord,
        ChunkSlot& slot,
        const ChunkMeshData& mesh,
        entt::registry& registry,
        const Renderer& renderer);
    void rebuildColumnOffsets();
    void drainCompletedColumns(ChunkCoord center);
    void drainGeneratedChunks();
    void propagateLightIntoNewChunk(ChunkCoord coord);
    void unloadOutOfRangeChunks(ChunkCoord center, entt::registry& registry);
    void dispatchGenerationTasks(ChunkCoord center, const glm::vec3& cameraForward);
    void remeshUrgentChunks(ChunkCoord center, entt::registry& registry, const Renderer& renderer);
    void dispatchMeshTasks(ChunkCoord center, const glm::vec3& cameraForward);
    void uploadReadyMeshes(entt::registry& registry, const Renderer& renderer);
    void pruneOutOfRangeColumns(ChunkCoord center);
    void updateHeightmapOverworld(
        ChunkCoord center,
        const glm::vec3& cameraForward,
        entt::registry& registry,
        const Renderer& renderer);
    void remeshHeightmapSlot(
        ColumnCoord colCoord,
        HeightmapSlot& slot,
        entt::registry& registry,
        const Renderer& renderer);
    void ensureRiverRegionLoaded(
        RegionCoord region,
        entt::registry& registry,
        const Renderer& renderer);
    [[nodiscard]] RiverInfluence sampleLoadedRiverInfluence(f32 wx, f32 wz) const noexcept;

    WorldConfig config_{};
    std::shared_ptr<const TerrainGenerator> generator_;
    ChunkWorkerPool workers_;
    std::shared_ptr<const Chunk> skyAirChunk_;
    std::shared_ptr<const Chunk> deepBedrockChunk_;

    std::unordered_map<ColumnCoord, std::shared_ptr<const ColumnMeta>, ColumnCoordHash> columns_;
    std::unordered_set<ColumnCoord, ColumnCoordHash> columnsInFlight_;
    std::unordered_map<ColumnCoord, HeightmapSlot, ColumnCoordHash> heightmapSlots_;
    std::unordered_map<RegionCoord, RiverRegionSlot, RegionCoordHash> riverRegions_;
    std::unordered_set<ColumnCoord, ColumnCoordHash> activeWaterCols_;
    f32 waterSimAccum_ = 0.0f;
    std::unordered_map<u64, f32> heightDeltas_;
    std::unordered_map<u64, f32> dirtWeights_;
    std::deque<ColumnCoord> slumpQueue_;
    std::unordered_set<ColumnCoord, ColumnCoordHash> slumpQueued_;
    f32 slumpAccum_ = 0.0f;
    std::unordered_map<ChunkCoord, ChunkSlot, ChunkCoordHash> slots_;
    std::vector<ColumnCoord> columnOffsets_;
    std::vector<std::pair<i64, ChunkCoord>> urgentScratch_;
    std::vector<std::pair<i64, ChunkCoord>> meshCandidateScratch_;
    std::vector<std::pair<f32, ColumnCoord>> colCandidateScratch_;
    u64 nextGenVersion_ = 1;
};

} // namespace voxel
