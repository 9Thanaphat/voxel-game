#pragma once

#include "core/Types.hpp"
#include "world/ChunkMesher.hpp"
#include "world/HorizonLod.hpp"
#include "world/TerrainGenerator.hpp"

#include <condition_variable>
#include <deque>
#include <memory>
#include <mutex>
#include <stop_token>
#include <thread>
#include <variant>
#include <vector>

namespace voxel {

struct GenerateTask {
    ChunkCoord coord{};
    u64 version = 0;
    std::shared_ptr<const ColumnMeta> column;
};

struct GenerateResult {
    ChunkCoord coord{};
    u64 version = 0;
    std::shared_ptr<const Chunk> chunk;
};

struct MeshTask {
    ChunkCoord coord{};
    u64 version = 0;
    ChunkNeighborhood neighborhood;
};

struct MeshResult {
    ChunkCoord coord{};
    u64 version = 0;
    ChunkMeshData mesh;
};

struct GenerateLodTask {
    LodCoord coord{};
    u64 version = 0;
};

struct GenerateLodResult {
    LodCoord coord{};
    u64 version = 0;
    LodMeshData mesh;
};

/// Background std::jthread pool for pure CPU chunk generation and meshing.
/// Strictly zero OpenGL or EnTT usage on worker threads.
class ChunkWorkerPool {
public:
    ChunkWorkerPool(
        std::shared_ptr<const TerrainGenerator> generator,
        u32 workerCount = 0);

    ~ChunkWorkerPool() noexcept;

    ChunkWorkerPool(const ChunkWorkerPool&) = delete;
    ChunkWorkerPool& operator=(const ChunkWorkerPool&) = delete;
    ChunkWorkerPool(ChunkWorkerPool&&) = delete;
    ChunkWorkerPool& operator=(ChunkWorkerPool&&) = delete;

    void enqueueGenerate(GenerateTask task);
    void enqueueMesh(MeshTask task);
    void enqueueLod(GenerateLodTask task);

    /// Drains all completed generation results (non-blocking).
    [[nodiscard]] std::vector<GenerateResult> drainGenerateResults();

    /// Drains up to maxCount completed mesh results (non-blocking).
    [[nodiscard]] std::vector<MeshResult> drainMeshResults(std::size_t maxCount);

    /// Drains up to maxCount completed Horizon LOD tile results (non-blocking).
    [[nodiscard]] std::vector<GenerateLodResult> drainLodResults(std::size_t maxCount);

    [[nodiscard]] u32 workerCount() const noexcept {
        return static_cast<u32>(workers_.size());
    }

    [[nodiscard]] std::size_t pendingTaskCount() const;

    /// Requests stop on all workers, wakes sleepers, and joins cleanly.
    void shutdown() noexcept;

private:
    using Task = std::variant<GenerateTask, MeshTask, GenerateLodTask>;

    void workerLoop(std::stop_token stopToken);

    std::shared_ptr<const TerrainGenerator> generator_;

    mutable std::mutex taskMutex_;
    std::condition_variable_any taskCv_;
    std::deque<Task> tasks_;

    std::mutex resultMutex_;
    std::deque<GenerateResult> genResults_;
    std::deque<MeshResult> meshResults_;
    std::deque<GenerateLodResult> lodResults_;

    std::vector<std::jthread> workers_;
};

} // namespace voxel
