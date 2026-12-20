#include "world/ChunkWorkerPool.hpp"

#include <algorithm>
#include <cstdlib>

namespace voxel {

ChunkWorkerPool::ChunkWorkerPool(
    std::shared_ptr<const TerrainGenerator> generator,
    u32 workerCount)
    : generator_(std::move(generator)) {
    if (workerCount == 0) {
        const u32 hw = std::thread::hardware_concurrency();
        workerCount = (hw > 2U) ? (hw - 2U) : 1U;
    }

    workers_.reserve(workerCount);
    for (u32 i = 0; i < workerCount; ++i) {
        workers_.emplace_back([this](std::stop_token stopToken) {
            workerLoop(std::move(stopToken));
        });
    }
}

ChunkWorkerPool::~ChunkWorkerPool() noexcept {
    shutdown();
}

void ChunkWorkerPool::shutdown() noexcept {
    for (std::jthread& worker : workers_) {
        worker.request_stop();
    }
    taskCv_.notify_all();
    workers_.clear();
}

void ChunkWorkerPool::enqueueColumn(ColumnTask task) {
    {
        std::lock_guard lock(taskMutex_);
        columnTasks_.emplace_back(task);
    }
    taskCv_.notify_one();
}

void ChunkWorkerPool::enqueueGenerate(GenerateTask task) {
    {
        std::lock_guard lock(taskMutex_);
        genTasks_.emplace_back(std::move(task));
    }
    taskCv_.notify_one();
}

void ChunkWorkerPool::enqueueMesh(MeshTask task) {
    {
        std::lock_guard lock(taskMutex_);
        meshTasks_.emplace_back(std::move(task));
    }
    taskCv_.notify_one();
}

void ChunkWorkerPool::setStreamingBounds(
    ChunkCoord center,
    i32 horizontalRadius,
    i32 /*verticalRadius*/) noexcept {
    centerX_.store(center.x, std::memory_order_relaxed);
    centerZ_.store(center.z, std::memory_order_relaxed);
    unloadRx_.store(horizontalRadius + 1, std::memory_order_relaxed);
    boundsSet_.store(true, std::memory_order_release);
}

bool ChunkWorkerPool::isOutOfBoundsXZ(i32 cx, i32 cz) const noexcept {
    if (!boundsSet_.load(std::memory_order_acquire)) {
        return false;
    }
    const i32 rx = unloadRx_.load(std::memory_order_relaxed);
    return std::abs(cx - centerX_.load(std::memory_order_relaxed)) > rx ||
           std::abs(cz - centerZ_.load(std::memory_order_relaxed)) > rx;
}

std::vector<ColumnResult> ChunkWorkerPool::drainColumnResults() {
    std::vector<ColumnResult> out;
    std::lock_guard lock(resultMutex_);
    out.reserve(columnResults_.size());
    while (!columnResults_.empty()) {
        out.push_back(std::move(columnResults_.front()));
        columnResults_.pop_front();
    }
    return out;
}

std::vector<GenerateResult> ChunkWorkerPool::drainGenerateResults() {
    std::vector<GenerateResult> out;
    std::lock_guard lock(resultMutex_);
    out.reserve(genResults_.size());
    while (!genResults_.empty()) {
        out.push_back(std::move(genResults_.front()));
        genResults_.pop_front();
    }
    return out;
}

std::vector<GenerateResult> ChunkWorkerPool::drainGenerateResults(std::size_t maxCount) {
    std::vector<GenerateResult> out;
    std::lock_guard lock(resultMutex_);
    const std::size_t count = std::min(maxCount, genResults_.size());
    out.reserve(count);
    for (std::size_t i = 0; i < count; ++i) {
        out.push_back(std::move(genResults_.front()));
        genResults_.pop_front();
    }
    return out;
}

std::vector<MeshResult> ChunkWorkerPool::drainMeshResults(std::size_t maxCount) {
    std::vector<MeshResult> out;
    std::lock_guard lock(resultMutex_);
    const std::size_t count = std::min(maxCount, meshResults_.size());
    out.reserve(count);
    for (std::size_t i = 0; i < count; ++i) {
        out.push_back(std::move(meshResults_.front()));
        meshResults_.pop_front();
    }
    return out;
}

std::size_t ChunkWorkerPool::pendingTaskCount() const {
    std::lock_guard lock(taskMutex_);
    return meshTasks_.size() + columnTasks_.size() + genTasks_.size();
}

void ChunkWorkerPool::workerLoop(std::stop_token stopToken) {
    while (!stopToken.stop_requested()) {
        int taskKind = 0; // 0 = mesh, 1 = column, 2 = generate
        MeshTask meshTask{};
        ColumnTask colTask{};
        GenerateTask genTask{};
        {
            std::unique_lock lock(taskMutex_);
            taskCv_.wait(lock, stopToken, [this] {
                return !meshTasks_.empty() || !columnTasks_.empty() || !genTasks_.empty();
            });
            if (stopToken.stop_requested()) {
                break;
            }
            // Priority: Mesh > ColumnMeta > ChunkGen
            if (!meshTasks_.empty()) {
                taskKind = 0;
                meshTask = std::move(meshTasks_.front());
                meshTasks_.pop_front();
            } else if (!columnTasks_.empty()) {
                taskKind = 1;
                colTask = columnTasks_.front();
                columnTasks_.pop_front();
            } else {
                taskKind = 2;
                genTask = std::move(genTasks_.front());
                genTasks_.pop_front();
            }
        }

        if (taskKind == 0) {
            ChunkMeshData mesh = buildChunkMesh(meshTask.neighborhood);
            std::lock_guard lock(resultMutex_);
            meshResults_.push_back(
                MeshResult{meshTask.coord, meshTask.version, std::move(mesh)});
        } else if (taskKind == 1) {
            if (isOutOfBoundsXZ(colTask.coord.x, colTask.coord.z)) {
                continue;
            }
            std::shared_ptr<const ColumnMeta> col = generator_->generateColumn(colTask.coord);
            std::lock_guard lock(resultMutex_);
            columnResults_.push_back(ColumnResult{colTask.coord, std::move(col)});
        } else {
            // Skip stale out-of-range generate work when player moved quickly away.
            if (isOutOfBoundsXZ(genTask.coord.x, genTask.coord.z)) {
                continue;
            }
            std::shared_ptr<const ColumnMeta> col = genTask.column;
            if (!col) {
                col = generator_->generateColumn(ColumnCoord{genTask.coord.x, genTask.coord.z});
            }
            std::shared_ptr<const Chunk> chunk =
                generator_->generateChunk(genTask.coord, *col);
            std::lock_guard lock(resultMutex_);
            genResults_.push_back(
                GenerateResult{genTask.coord, genTask.version, std::move(col), std::move(chunk)});
        }
    }
}

} // namespace voxel
