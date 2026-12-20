#pragma once

#include "core/Types.hpp"
#include "world/ChunkMesher.hpp"
#include "world/TerrainGenerator.hpp"

#include <atomic>
#include <condition_variable>
#include <deque>
#include <memory>
#include <mutex>
#include <stop_token>
#include <thread>
#include <vector>

namespace voxel {

struct ColumnTask {
    ColumnCoord coord{};
};

struct ColumnResult {
    ColumnCoord coord{};
    std::shared_ptr<const ColumnMeta> column;
};

struct GenerateTask {
    ChunkCoord coord{};
    u64 version = 0;
    std::shared_ptr<const ColumnMeta> column; // Optional: worker computes it off-thread if null
};

struct GenerateResult {
    ChunkCoord coord{};
    u64 version = 0;
    std::shared_ptr<const ColumnMeta> column;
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

    void enqueueColumn(ColumnTask task);
    void enqueueGenerate(GenerateTask task);
    void enqueueMesh(MeshTask task);

    /// Updates active horizontal streaming bounds so workers skip stale out-of-range tasks.
    void setStreamingBounds(ChunkCoord center, i32 horizontalRadius, i32 verticalRadius) noexcept;

    /// Drains all completed column metadata results (non-blocking).
    [[nodiscard]] std::vector<ColumnResult> drainColumnResults();

    /// Drains all completed generation results (non-blocking).
    [[nodiscard]] std::vector<GenerateResult> drainGenerateResults();

    /// Drains up to maxCount completed generation results (non-blocking).
    [[nodiscard]] std::vector<GenerateResult> drainGenerateResults(std::size_t maxCount);

    /// Drains up to maxCount completed mesh results (non-blocking).
    [[nodiscard]] std::vector<MeshResult> drainMeshResults(std::size_t maxCount);

    [[nodiscard]] u32 workerCount() const noexcept {
        return static_cast<u32>(workers_.size());
    }

    [[nodiscard]] std::size_t pendingTaskCount() const;

    /// Requests stop on all workers, wakes sleepers, and joins cleanly.
    void shutdown() noexcept;

private:
    [[nodiscard]] bool isOutOfBoundsXZ(i32 cx, i32 cz) const noexcept;
    void workerLoop(std::stop_token stopToken);

    std::shared_ptr<const TerrainGenerator> generator_;

    std::atomic<bool> boundsSet_{false};
    std::atomic<i32> centerX_{0};
    std::atomic<i32> centerZ_{0};
    std::atomic<i32> unloadRx_{0};

    mutable std::mutex taskMutex_;
    std::condition_variable_any taskCv_;
    std::deque<MeshTask> meshTasks_;
    std::deque<ColumnTask> columnTasks_;
    std::deque<GenerateTask> genTasks_;

    std::mutex resultMutex_;
    std::deque<ColumnResult> columnResults_;
    std::deque<GenerateResult> genResults_;
    std::deque<MeshResult> meshResults_;

    std::vector<std::jthread> workers_;
};

} // namespace voxel
