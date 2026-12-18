#include "core/Types.hpp"
#include "gfx/Frustum.hpp"
#include "world/Chunk.hpp"
#include "world/ChunkMesher.hpp"
#include "world/ChunkWorkerPool.hpp"
#include "world/TerrainGenerator.hpp"

#include <glm/gtc/matrix_transform.hpp>

#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <memory>
#include <thread>

namespace {

int gFailures = 0;

void check(bool cond, const char* expr, int line) {
    if (!cond) {
        std::fprintf(stderr, "[FAIL] line %d: %s\n", line, expr);
        ++gFailures;
    }
}

#define CHECK(expr) check((expr), #expr, __LINE__)

void testChunkUniformAndCompaction() {
    using namespace voxel;

    Chunk c(ChunkCoord{1, -2, 3}, BlockId::Air);
    CHECK(c.isUniform());
    CHECK(c.isUniformAir());
    CHECK(!c.isUniformSolid());
    CHECK(c.get(0, 0, 0) == BlockId::Air);
    CHECK(c.get(15, 15, 15) == BlockId::Air);

    // Setting same uniform block should keep uniform storage
    c.set(5, 5, 5, BlockId::Air);
    CHECK(c.isUniform());

    // Setting a different block promotes to dense storage
    c.set(5, 5, 5, BlockId::Stone);
    CHECK(!c.isUniform());
    CHECK(c.get(5, 5, 5) == BlockId::Stone);
    CHECK(c.get(5, 5, 6) == BlockId::Air);

    // Resetting back to Air and compacting collapses back to uniform Air
    c.set(5, 5, 5, BlockId::Air);
    c.compact();
    CHECK(c.isUniformAir());

    // Filling every block with Stone and compacting produces uniform Solid
    for (i32 y = 0; y < kChunkSize; ++y) {
        for (i32 z = 0; z < kChunkSize; ++z) {
            for (i32 x = 0; x < kChunkSize; ++x) {
                c.set(x, y, z, BlockId::Stone);
            }
        }
    }
    c.compact();
    CHECK(c.isUniformSolid());
    CHECK(c.uniformBlock() == BlockId::Stone);
    CHECK(c.get(7, 8, 9) == BlockId::Stone);
}

void testWorldCoordFloorDiv() {
    using namespace voxel;

    CHECK(worldToChunkCoord(0.0f, 0.0f, 0.0f) == (ChunkCoord{0, 0, 0}));
    CHECK(worldToChunkCoord(15.9f, 16.0f, -0.1f) == (ChunkCoord{0, 1, -1}));
    CHECK(worldToChunkCoord(-16.0f, -16.1f, -32.0f) == (ChunkCoord{-1, -2, -2}));
}

void testTerrainGeneratorDeterminismAndCaves() {
    using namespace voxel;

    TerrainConfig cfg{};
    cfg.seed = 4242;
    TerrainGenerator genA(cfg);
    TerrainGenerator genB(cfg);

    const ColumnCoord col{0, 0};
    const auto metaA = genA.generateColumn(col);
    const auto metaB = genB.generateColumn(col);
    CHECK(metaA->minSurfaceHeight == metaB->minSurfaceHeight);
    CHECK(metaA->maxSurfaceHeight == metaB->maxSurfaceHeight);

    const auto chunkA = genA.generateChunk(ChunkCoord{0, 0, 0}, *metaA);
    const auto chunkB = genB.generateChunk(ChunkCoord{0, 0, 0}, *metaB);
    for (i32 y = 0; y < kChunkSize; ++y) {
        for (i32 z = 0; z < kChunkSize; ++z) {
            for (i32 x = 0; x < kChunkSize; ++x) {
                CHECK(chunkA->get(x, y, z) == chunkB->get(x, y, z));
            }
        }
    }

    // High sky chunk should fast-path to uniform Air
    const auto skyChunk = genA.generateChunk(ChunkCoord{0, 3, 0}, *metaA);
    CHECK(skyChunk->isUniformAir());

    // Sample underground chunks across a 3x3 area to confirm both Stone and 3D carved caves (Air)
    std::size_t stoneCount = 0;
    std::size_t caveAirCount = 0;
    for (i32 cz = -1; cz <= 1; ++cz) {
        for (i32 cx = -1; cx <= 1; ++cx) {
            const auto meta = genA.generateColumn(ColumnCoord{cx, cz});
            const auto under = genA.generateChunk(ChunkCoord{cx, -2, cz}, *meta);
            for (i32 y = 0; y < kChunkSize; ++y) {
                for (i32 z = 0; z < kChunkSize; ++z) {
                    for (i32 x = 0; x < kChunkSize; ++x) {
                        const BlockId id = under->get(x, y, z);
                        if (id == BlockId::Stone) {
                            ++stoneCount;
                        } else if (id == BlockId::Air) {
                            ++caveAirCount;
                        }
                    }
                }
            }
        }
    }
    CHECK(stoneCount > 0);
    CHECK(caveAirCount > 0);
}

void testNeighborhoodMesherAndFastPaths() {
    using namespace voxel;

    // 1. Uniform Air -> empty mesh
    {
        ChunkNeighborhood nb;
        nb.setNeighbor(0, 0, 0, std::make_shared<const Chunk>(ChunkCoord{0, 0, 0}, BlockId::Air));
        const ChunkMeshData mesh = buildChunkMesh(nb);
        CHECK(mesh.empty());
    }

    // 2. Uniform Solid surrounded by 6 Uniform Solid neighbors -> fast-path empty mesh
    {
        auto solid = std::make_shared<const Chunk>(ChunkCoord{0, 0, 0}, BlockId::Stone);
        ChunkNeighborhood nb;
        nb.setNeighbor(0, 0, 0, solid);
        nb.setNeighbor(1, 0, 0, solid);
        nb.setNeighbor(-1, 0, 0, solid);
        nb.setNeighbor(0, 1, 0, solid);
        nb.setNeighbor(0, -1, 0, solid);
        nb.setNeighbor(0, 0, 1, solid);
        nb.setNeighbor(0, 0, -1, solid);
        const ChunkMeshData mesh = buildChunkMesh(nb);
        CHECK(mesh.empty());
    }

    // 3. Single solid chunk vs same chunk with +X solid neighbor -> cross-border culling removes 16*16 faces
    {
        auto solid = std::make_shared<const Chunk>(ChunkCoord{0, 0, 0}, BlockId::Stone);

        ChunkNeighborhood nbAlone;
        nbAlone.setNeighbor(0, 0, 0, solid);
        const ChunkMeshData aloneMesh = buildChunkMesh(nbAlone);

        ChunkNeighborhood nbWithPlusX;
        nbWithPlusX.setNeighbor(0, 0, 0, solid);
        nbWithPlusX.setNeighbor(1, 0, 0, solid);
        const ChunkMeshData culledMesh = buildChunkMesh(nbWithPlusX);

        // 6 faces * 16 * 16 quads = 1536 quads -> 6144 verts; removing 1 face removes 256 quads (1024 verts)
        CHECK(aloneMesh.vertices.size() == 6U * 16U * 16U * 4U);
        CHECK(culledMesh.vertices.size() == 5U * 16U * 16U * 4U);
    }
}

void testFrustumCulling() {
    using namespace voxel;

    const glm::mat4 view = glm::lookAt(
        glm::vec3{0.0f, 0.0f, 0.0f},
        glm::vec3{0.0f, 0.0f, -1.0f},
        glm::vec3{0.0f, 1.0f, 0.0f});
    const glm::mat4 proj = glm::perspective(glm::radians(70.0f), 16.0f / 9.0f, 0.1f, 200.0f);
    const Frustum frustum = Frustum::fromViewProj(proj * view);

    // Directly in front of camera
    CHECK(frustum.intersectsAabb(glm::vec3{-8.0f, -8.0f, -40.0f}, glm::vec3{8.0f, 8.0f, -24.0f}));
    // Strictly behind camera
    CHECK(!frustum.intersectsAabb(glm::vec3{-8.0f, -8.0f, 10.0f}, glm::vec3{8.0f, 8.0f, 26.0f}));
    // Far to the right outside FOV
    CHECK(!frustum.intersectsAabb(glm::vec3{100.0f, -8.0f, -30.0f}, glm::vec3{116.0f, 8.0f, -14.0f}));
    // Beyond far plane
    CHECK(!frustum.intersectsAabb(glm::vec3{-8.0f, -8.0f, -300.0f}, glm::vec3{8.0f, 8.0f, -250.0f}));
    // Straddling the left edge of the frustum
    CHECK(frustum.intersectsAabb(glm::vec3{-60.0f, -8.0f, -60.0f}, glm::vec3{-10.0f, 8.0f, -44.0f}));
}

void testWorkerPoolConcurrencyAndCancellation() {
    using namespace voxel;

    auto gen = std::make_shared<const TerrainGenerator>(TerrainConfig{});

    // 1. Concurrent generation + meshing of 64 chunks
    {
        ChunkWorkerPool pool(gen, 4);
        constexpr std::size_t kExpected = 64;
        for (i32 cz = 0; cz < 4; ++cz) {
            for (i32 cx = 0; cx < 4; ++cx) {
                auto meta = gen->generateColumn(ColumnCoord{cx, cz});
                for (i32 cy = -2; cy <= 1; ++cy) {
                    pool.enqueueGenerate(GenerateTask{ChunkCoord{cx, cy, cz}, meta});
                }
            }
        }

        std::size_t genDone = 0;
        std::size_t meshQueued = 0;
        std::size_t meshDone = 0;
        const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(10);

        while (meshDone < kExpected && std::chrono::steady_clock::now() < deadline) {
            auto genResults = pool.drainGenerateResults();
            for (auto& gr : genResults) {
                ++genDone;
                ChunkNeighborhood nb;
                nb.setNeighbor(0, 0, 0, gr.chunk);
                pool.enqueueMesh(MeshTask{gr.coord, 1U, std::move(nb)});
                ++meshQueued;
            }
            auto meshResults = pool.drainMeshResults(32);
            meshDone += meshResults.size();
            if (genResults.empty() && meshResults.empty()) {
                std::this_thread::sleep_for(std::chrono::milliseconds(2));
            }
        }

        CHECK(genDone == kExpected);
        CHECK(meshQueued == kExpected);
        CHECK(meshDone == kExpected);
    }

    // 2. Immediate shutdown with many queued tasks must exit quickly without deadlock
    {
        const auto t0 = std::chrono::steady_clock::now();
        {
            ChunkWorkerPool pool(gen, 4);
            auto meta = gen->generateColumn(ColumnCoord{0, 0});
            for (i32 i = 0; i < 200; ++i) {
                pool.enqueueGenerate(GenerateTask{ChunkCoord{i, -1, 0}, meta});
            }
        } // Destructor calls shutdown() and joins all jthreads
        const auto elapsedMs = std::chrono::duration_cast<std::chrono::milliseconds>(
                                   std::chrono::steady_clock::now() - t0)
                                   .count();
        CHECK(elapsedMs < 2000);
    }
}

} // namespace

int main() {
    testChunkUniformAndCompaction();
    testWorldCoordFloorDiv();
    testTerrainGeneratorDeterminismAndCaves();
    testNeighborhoodMesherAndFastPaths();
    testFrustumCulling();
    testWorkerPoolConcurrencyAndCancellation();

    if (gFailures > 0) {
        std::fprintf(stderr, "Tests FAILED: %d assertion(s) failed.\n", gFailures);
        return 1;
    }

    std::printf("All voxel_world_systems unit tests PASSED.\n");
    return 0;
}
