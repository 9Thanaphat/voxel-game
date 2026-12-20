#include "world/ChunkWorkerPool.hpp"

#include <algorithm>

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

void ChunkWorkerPool::enqueueGenerate(GenerateTask task) {
    {
        std::lock_guard lock(taskMutex_);
        tasks_.emplace_back(std::move(task));
    }
    taskCv_.notify_one();
}

void ChunkWorkerPool::enqueueMesh(MeshTask task) {
    {
        std::lock_guard lock(taskMutex_);
        tasks_.emplace_back(std::move(task));
    }
    taskCv_.notify_one();
}

void ChunkWorkerPool::enqueueLod(GenerateLodTask task) {
    {
        std::lock_guard lock(taskMutex_);
        tasks_.emplace_back(std::move(task));
    }
    taskCv_.notify_one();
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

std::vector<GenerateLodResult> ChunkWorkerPool::drainLodResults(std::size_t maxCount) {
    std::vector<GenerateLodResult> out;
    std::lock_guard lock(resultMutex_);
    const std::size_t count = std::min(maxCount, lodResults_.size());
    out.reserve(count);
    for (std::size_t i = 0; i < count; ++i) {
        out.push_back(std::move(lodResults_.front()));
        lodResults_.pop_front();
    }
    return out;
}

std::size_t ChunkWorkerPool::pendingTaskCount() const {
    std::lock_guard lock(taskMutex_);
    return tasks_.size();
}

void ChunkWorkerPool::workerLoop(std::stop_token stopToken) {
    while (!stopToken.stop_requested()) {
        Task task;
        {
            std::unique_lock lock(taskMutex_);
            taskCv_.wait(lock, stopToken, [this] { return !tasks_.empty(); });
            if (stopToken.stop_requested()) {
                break;
            }
            task = std::move(tasks_.front());
            tasks_.pop_front();
        }

        if (auto* genTask = std::get_if<GenerateTask>(&task)) {
            std::shared_ptr<const Chunk> chunk =
                generator_->generateChunk(genTask->coord, *genTask->column);
            std::lock_guard lock(resultMutex_);
            genResults_.push_back(
                GenerateResult{genTask->coord, genTask->version, std::move(chunk)});
        } else if (auto* meshTask = std::get_if<MeshTask>(&task)) {
            ChunkMeshData mesh = buildChunkMesh(meshTask->neighborhood);
            std::lock_guard lock(resultMutex_);
            meshResults_.push_back(
                MeshResult{meshTask->coord, meshTask->version, std::move(mesh)});
        } else if (auto* lodTask = std::get_if<GenerateLodTask>(&task)) {
            LodMeshData mesh = buildLodTileMesh(*generator_, lodTask->coord);
            std::lock_guard lock(resultMutex_);
            lodResults_.push_back(
                GenerateLodResult{lodTask->coord, lodTask->version, std::move(mesh)});
        }
    }
}

} // namespace voxel
