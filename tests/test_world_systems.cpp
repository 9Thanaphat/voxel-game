#include "core/ChatSystem.hpp"
#include "core/Types.hpp"
#include "core/WorldGenUi.hpp"
#include "gfx/Frustum.hpp"
#include "world/Chunk.hpp"
#include "world/ChunkMesher.hpp"
#include "world/ChunkWorkerPool.hpp"
#include "world/HorizonLod.hpp"
#include "world/MobSystem.hpp"
#include "world/Physics.hpp"
#include "world/TerrainGenerator.hpp"
#include "world/VoxelLight.hpp"
#include "world/VoxelRaycast.hpp"

#include <glm/gtc/matrix_transform.hpp>

#include <chrono>
#include <cmath>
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

    // High sky chunk above maxPossibleSolidY should fast-path to uniform Air
    const auto skyChunk = genA.generateChunk(ChunkCoord{0, cfg.maxChunkY, 0}, *metaA);
    CHECK(skyChunk->isUniformAir());

    // Sample underground chunks across a 3x3 area to confirm both Stone/DeepStone and 3D carved caves (Air)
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
                        if (id == BlockId::Stone || id == BlockId::DeepStone) {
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

        // Greedy meshing merges each 16x16 face into 1 quad (4 verts): 6 faces = 24, 5 faces = 20
        CHECK(aloneMesh.vertices.size() == 6U * 4U);
        CHECK(culledMesh.vertices.size() == 5U * 4U);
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
                    pool.enqueueGenerate(GenerateTask{ChunkCoord{cx, cy, cz}, 1U, meta});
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
                pool.enqueueGenerate(GenerateTask{ChunkCoord{i, -1, 0}, 1U, meta});
            }
        } // Destructor calls shutdown() and joins all jthreads
        const auto elapsedMs = std::chrono::duration_cast<std::chrono::milliseconds>(
                                   std::chrono::steady_clock::now() - t0)
                                   .count();
        CHECK(elapsedMs < 2000);
    }
}

void testChunkCloneIsolation() {
    using namespace voxel;

    Chunk original(ChunkCoord{2, -1, 4}, BlockId::Stone);
    original.set(3, 4, 5, BlockId::Grass);

    const auto copy = original.clone();
    CHECK(copy->coord() == original.coord());
    CHECK(copy->get(3, 4, 5) == BlockId::Grass);
    CHECK(copy->get(0, 0, 0) == BlockId::Stone);

    // Mutating the clone must not affect the original
    copy->set(3, 4, 5, BlockId::Air);
    CHECK(copy->get(3, 4, 5) == BlockId::Air);
    CHECK(original.get(3, 4, 5) == BlockId::Grass);
}

void testVoxelDdaRaycast() {
    using namespace voxel;

    // Single solid block at (3, 1, 0) and another at (-4, 2, -2)
    auto sampler = [](i32 x, i32 y, i32 z) noexcept -> BlockId {
        if (x == 3 && y == 1 && z == 0) {
            return BlockId::Stone;
        }
        if (x == -4 && y == 2 && z == -2) {
            return BlockId::Dirt;
        }
        return BlockId::Air;
    };

    // Hit along +X from (0.5, 1.5, 0.5) -> hits (3, 1, 0) on -X face, prev=(2, 1, 0)
    {
        const auto hit = raycastVoxels(
            glm::vec3{0.5f, 1.5f, 0.5f},
            glm::vec3{1.0f, 0.0f, 0.0f},
            6.0f,
            sampler);
        CHECK(hit.has_value());
        if (hit) {
            CHECK(hit->x == 3 && hit->y == 1 && hit->z == 0);
            CHECK(hit->prevX == 2 && hit->prevY == 1 && hit->prevZ == 0);
            CHECK(hit->nx == -1 && hit->ny == 0 && hit->nz == 0);
            CHECK(hit->block == BlockId::Stone);
        }
    }

    // Too short reach -> miss
    {
        const auto miss = raycastVoxels(
            glm::vec3{0.5f, 1.5f, 0.5f},
            glm::vec3{1.0f, 0.0f, 0.0f},
            2.0f,
            sampler);
        CHECK(!miss.has_value());
    }

    // Negative coordinate hit along -Z
    {
        const auto hit = raycastVoxels(
            glm::vec3{-3.5f, 2.5f, 1.5f},
            glm::vec3{0.0f, 0.0f, -1.0f},
            6.0f,
            sampler);
        CHECK(hit.has_value());
        if (hit) {
            CHECK(hit->x == -4 && hit->y == 2 && hit->z == -2);
            CHECK(hit->prevX == -4 && hit->prevY == 2 && hit->prevZ == -1);
            CHECK(hit->nx == 0 && hit->ny == 0 && hit->nz == 1);
            CHECK(hit->block == BlockId::Dirt);
        }
    }
}

void testPlayerPhysicsAndCollision() {
    using namespace voxel;

    // Flat 1-block-thick floor at y == 0, plus a wall at x == 3 (y == 1..3), and ceiling at y == 4
    auto world = [](i32 x, i32 y, i32 /*z*/) noexcept -> BlockId {
        if (y == 0) {
            return BlockId::Stone;
        }
        if (x == 3 && y >= 1 && y <= 3) {
            return BlockId::Stone;
        }
        if (x == 0 && y == 4) {
            return BlockId::Stone;
        }
        return BlockId::Air;
    };

    // 1. Gravity landing cleanly on top of y == 0 (feet at y == 1.0)
    {
        PlayerBody body{};
        body.position = glm::vec3{1.5f, 4.0f, 0.5f};
        for (int i = 0; i < 120; ++i) {
            stepPlayerPhysics(body, MoveInput{}, 1.0f / 60.0f, world);
        }
        CHECK(body.onGround);
        CHECK(std::abs(body.position.y - 1.0f) < 1e-3f);
        CHECK(std::abs(body.velocity.y) < 1e-4f);
    }

    // 2. High-speed fall sub-stepping must NOT tunnel through 1-block-thick floor at y == 0
    {
        PlayerBody body{};
        body.position = glm::vec3{1.5f, 2.5f, 0.5f};
        body.velocity = glm::vec3{0.0f, -45.0f, 0.0f};
        stepPlayerPhysics(body, MoveInput{}, 0.1f, world);
        CHECK(body.onGround);
        CHECK(body.position.y >= 1.0f - 1e-3f);
    }

    // 3. Walking into +X wall at x == 3 stops cleanly at 3.0 - halfWidth while sliding along +Z
    {
        PlayerBody body{};
        body.position = glm::vec3{2.2f, 1.0f, 0.5f};
        body.onGround = true;
        MoveInput input{};
        input.wishHorizontal = glm::normalize(glm::vec3{1.0f, 0.0f, 1.0f});
        for (int i = 0; i < 60; ++i) {
            stepPlayerPhysics(body, input, 1.0f / 60.0f, world);
        }
        CHECK(body.position.x <= 3.0f - body.halfWidth + 1e-3f);
        CHECK(body.position.z > 2.0f); // Slid freely along Z
    }

    // 4. Jump + ceiling stop at y == 4 (head max y = 4.0 -> feet y <= 4.0 - height)
    {
        PlayerBody body{};
        body.position = glm::vec3{0.5f, 1.0f, 0.5f};
        body.onGround = true;
        MoveInput jump{};
        jump.jumpPressed = true;
        stepPlayerPhysics(body, jump, 1.0f / 60.0f, world);
        CHECK(!body.onGround);
        CHECK(body.velocity.y > 0.0f);

        for (int i = 0; i < 30; ++i) {
            stepPlayerPhysics(body, MoveInput{}, 1.0f / 60.0f, world);
            CHECK(body.position.y + body.height <= 4.0f + 1e-3f);
        }
    }

    // 5. Block placement AABB self-overlap detection
    {
        PlayerBody body{};
        body.position = glm::vec3{0.5f, 1.0f, 0.5f};
        CHECK(aabbIntersectsBlock(body, 0, 1, 0));
        CHECK(aabbIntersectsBlock(body, 0, 2, 0));
        CHECK(!aabbIntersectsBlock(body, 0, 0, 0)); // Standing on top of (0,0,0)
        CHECK(!aabbIntersectsBlock(body, 2, 1, 0));
    }
}

void testWaterMeshing() {
    using namespace voxel;

    auto countLowered = [](const std::vector<PackedVoxelVertex>& verts) {
        std::size_t n = 0;
        for (const PackedVoxelVertex& v : verts) {
            if (((v.data0 >> 28U) & kVertexFlagLoweredLiquid) != 0U) {
                ++n;
            }
        }
        return n;
    };

    // 1. Single water block in open air: 6 faces in water mesh, 0 opaque.
    //    Top face (4 verts) + top corners of 4 sides (8 verts) = 12 lowered to 0.8.
    {
        auto c = std::make_shared<Chunk>(ChunkCoord{0, 0, 0}, BlockId::Air);
        c->set(5, 5, 5, BlockId::Water);
        ChunkNeighborhood nb;
        nb.setNeighbor(0, 0, 0, c);
        const ChunkMeshData mesh = buildChunkMesh(nb);
        CHECK(mesh.vertices.empty());
        CHECK(mesh.waterVertices.size() == 24U);
        CHECK(mesh.waterIndices.size() == 36U);
        CHECK(countLowered(mesh.waterVertices) == 12U);
    }

    // 2. Water with water directly above -> not lowered (only top block surface drops)
    {
        auto c = std::make_shared<Chunk>(ChunkCoord{0, 0, 0}, BlockId::Air);
        c->set(5, 5, 5, BlockId::Water);
        c->set(5, 6, 5, BlockId::Water);
        ChunkNeighborhood nb;
        nb.setNeighbor(0, 0, 0, c);
        const ChunkMeshData mesh = buildChunkMesh(nb);
        // Lower block: 5 faces (top culled by water), upper: 5 faces (bottom culled)
        CHECK(mesh.waterVertices.size() == 40U);
        // Only upper block lowers: top face 4 + 4 sides * 2 = 12
        CHECK(countLowered(mesh.waterVertices) == 12U);
    }

    // 3. Stone next to water: stone face toward water stays visible, water face toward stone culled
    {
        auto c = std::make_shared<Chunk>(ChunkCoord{0, 0, 0}, BlockId::Air);
        c->set(5, 5, 5, BlockId::Stone);
        c->set(6, 5, 5, BlockId::Water);
        ChunkNeighborhood nb;
        nb.setNeighbor(0, 0, 0, c);
        const ChunkMeshData mesh = buildChunkMesh(nb);
        CHECK(mesh.vertices.size() == 6U * 4U);
        CHECK(mesh.waterVertices.size() == 5U * 4U);
    }

    // 4. Uniform water chunk fully enclosed by uniform water -> fast-path empty
    {
        auto water = std::make_shared<const Chunk>(ChunkCoord{0, 0, 0}, BlockId::Water);
        ChunkNeighborhood nb;
        nb.setNeighbor(0, 0, 0, water);
        nb.setNeighbor(1, 0, 0, water);
        nb.setNeighbor(-1, 0, 0, water);
        nb.setNeighbor(0, 1, 0, water);
        nb.setNeighbor(0, -1, 0, water);
        nb.setNeighbor(0, 0, 1, water);
        nb.setNeighbor(0, 0, -1, water);
        CHECK(buildChunkMesh(nb).empty());
    }

    // 5. Uniform stone next to uniform water must NOT be skipped (visible through water)
    {
        auto stone = std::make_shared<const Chunk>(ChunkCoord{0, 0, 0}, BlockId::Stone);
        auto water = std::make_shared<const Chunk>(ChunkCoord{1, 0, 0}, BlockId::Water);
        ChunkNeighborhood nb;
        nb.setNeighbor(0, 0, 0, stone);
        nb.setNeighbor(1, 0, 0, water);
        nb.setNeighbor(-1, 0, 0, stone);
        nb.setNeighbor(0, 1, 0, stone);
        nb.setNeighbor(0, -1, 0, stone);
        nb.setNeighbor(0, 0, 1, stone);
        nb.setNeighbor(0, 0, -1, stone);
        const ChunkMeshData mesh = buildChunkMesh(nb);
        // Greedy meshing merges the entire 16x16 exposed face into 1 quad (4 verts)
        CHECK(mesh.vertices.size() == 4U);
    }
}

void testGreedyMeshing() {
    using namespace voxel;

    // 1. Flat 16x1x16 stone slab merges into 6 quads (1 per outer side) = 24 verts
    {
        auto c = std::make_shared<Chunk>(ChunkCoord{0, 0, 0}, BlockId::Air);
        for (i32 z = 0; z < kChunkSize; ++z) {
            for (i32 x = 0; x < kChunkSize; ++x) {
                c->set(x, 0, z, BlockId::Stone);
            }
        }
        ChunkNeighborhood nb;
        nb.setNeighbor(0, 0, 0, c);
        const ChunkMeshData mesh = buildChunkMesh(nb);
        CHECK(mesh.vertices.size() == 6U * 4U);
        CHECK(mesh.indices.size() == 6U * 6U);
    }

    // 2. 4x1x4 water pool merges top surface into 1 lowered quad, 4 side strips, 1 bottom = 6 quads (24 verts, 12 lowered)
    {
        auto c = std::make_shared<Chunk>(ChunkCoord{0, 0, 0}, BlockId::Air);
        for (i32 z = 4; z < 8; ++z) {
            for (i32 x = 4; x < 8; ++x) {
                c->set(x, 4, z, BlockId::Water);
            }
        }
        ChunkNeighborhood nb;
        nb.setNeighbor(0, 0, 0, c);
        const ChunkMeshData mesh = buildChunkMesh(nb);
        CHECK(mesh.vertices.empty());
        CHECK(mesh.waterVertices.size() == 6U * 4U);

        std::size_t lowered = 0;
        for (const PackedVoxelVertex& v : mesh.waterVertices) {
            if (((v.data0 >> 28U) & kVertexFlagLoweredLiquid) != 0U) {
                ++lowered;
            }
        }
        CHECK(lowered == 12U);
    }

    // 3. 4x1x4 checkerboard of Grass & Dirt must NOT merge across different block IDs
    {
        auto c = std::make_shared<Chunk>(ChunkCoord{0, 0, 0}, BlockId::Air);
        for (i32 z = 0; z < 4; ++z) {
            for (i32 x = 0; x < 4; ++x) {
                const BlockId id = ((x + z) % 2 == 0) ? BlockId::Grass : BlockId::Dirt;
                c->set(x, 0, z, id);
            }
        }
        ChunkNeighborhood nb;
        nb.setNeighbor(0, 0, 0, c);
        const ChunkMeshData mesh = buildChunkMesh(nb);
        // 16 top + 16 bottom + 16 outer side quads = 48 quads = 192 verts
        CHECK(mesh.vertices.size() == 48U * 4U);
    }

    // 4. AO-preserving merge: 16x1 floor next to 16x1 wall merges along X crease without losing AO darkening
    {
        auto c = std::make_shared<Chunk>(ChunkCoord{0, 0, 0}, BlockId::Air);
        for (i32 x = 0; x < kChunkSize; ++x) {
            c->set(x, 0, 5, BlockId::Stone); // Floor strip
            c->set(x, 1, 4, BlockId::Stone); // Wall strip directly adjacent at z=4, y=1
        }
        ChunkNeighborhood nb;
        nb.setNeighbor(0, 0, 0, c);
        const ChunkMeshData mesh = buildChunkMesh(nb);

        // Floor top face (+Y) has constant AO along X (2 on wall side, 3 on open side) -> merges into 1 quad!
        std::size_t topFaceVerts = 0;
        bool sawDarkenedAo = false;
        bool sawFullAo = false;
        for (const PackedVoxelVertex& v : mesh.vertices) {
            const u32 y = (v.data0 >> 5U) & 31U;
            const u32 face = (v.data0 >> 15U) & 7U;
            const u32 ao = (v.data0 >> 18U) & 3U;
            if (face == 2U && y == 1U) {
                ++topFaceVerts;
                if (ao < 3U) {
                    sawDarkenedAo = true;
                }
                if (ao == 3U) {
                    sawFullAo = true;
                }
            }
        }
        // Floor top face (+Y): x=0 and x=15 have open-end corner AO, while interior x=1..14
        // merges into 1 quad -> 3 quads total (12 verts) instead of 16 unmerged quads (64 verts)
        CHECK(topFaceVerts == 12U);
        CHECK(sawDarkenedAo);
        CHECK(sawFullAo);
    }
}

void testColoredVoxelLighting() {
    using namespace voxel;

    Chunk chunk(ChunkCoord{0, 0, 0}, BlockId::Air, 0);

    // Solid roof at y=12 blocking skylight below, with full skylight at y=13..15
    for (i32 z = 0; z < kChunkSize; ++z) {
        for (i32 x = 0; x < kChunkSize; ++x) {
            chunk.set(x, 12, z, BlockId::Stone);
            for (i32 y = 13; y < kChunkSize; ++y) {
                chunk.setLightChannel(x, y, z, 3, 15);
            }
        }
    }

    LightWorldAccess access{};
    access.isLoaded = [](i32 x, i32 y, i32 z) noexcept { return Chunk::inBounds(x, y, z); };
    access.getBlock = [&chunk](i32 x, i32 y, i32 z) noexcept { return chunk.get(x, y, z); };
    access.getLightChannel = [&chunk](i32 x, i32 y, i32 z, int ch) noexcept {
        return chunk.getLightChannel(x, y, z, ch);
    };
    access.setLightChannel = [&chunk](i32 x, i32 y, i32 z, int ch, u8 val) {
        chunk.setLightChannel(x, y, z, ch, val);
    };

    // 1. Place Red Lamp at (4, 5, 8) -> Red=15 at source, Red=13 at distance 2
    chunk.set(4, 5, 8, BlockId::LampRed);
    updateLightAtBlockEdit(access, 4, 5, 8, BlockId::Air, BlockId::LampRed);
    CHECK(chunk.getLightChannel(4, 5, 8, 0) == 15);
    CHECK(chunk.getLightChannel(6, 5, 8, 0) == 13);
    CHECK(chunk.getLightChannel(6, 5, 8, 2) == 2); // Blue=4 at source -> 2 at distance 2

    // 2. Place Blue Lamp at (10, 5, 8) -> midpoint (7, 5, 8) receives BOTH Red (12) and Blue (12)!
    chunk.set(10, 5, 8, BlockId::LampBlue);
    updateLightAtBlockEdit(access, 10, 5, 8, BlockId::Air, BlockId::LampBlue);
    CHECK(chunk.getLightChannel(7, 5, 8, 0) == 12); // From Red lamp (15 - 3)
    CHECK(chunk.getLightChannel(7, 5, 8, 2) == 12); // From Blue lamp (15 - 3)

    // 3. Remove Red Lamp -> Red drops to Blue lamp's contribution (4 - 3 = 1), Blue stays 12!
    chunk.set(4, 5, 8, BlockId::Air);
    updateLightAtBlockEdit(access, 4, 5, 8, BlockId::LampRed, BlockId::Air);
    CHECK(chunk.getLightChannel(7, 5, 8, 0) == 1);
    CHECK(chunk.getLightChannel(7, 5, 8, 2) == 12);

    // 4. Dig hole in roof at (8, 12, 8) -> skylight=15 beams straight down to y=0!
    CHECK(chunk.getLightChannel(8, 2, 8, 3) == 0);
    chunk.set(8, 12, 8, BlockId::Air);
    updateLightAtBlockEdit(access, 8, 12, 8, BlockId::Stone, BlockId::Air);
    CHECK(chunk.getLightChannel(8, 2, 8, 3) == 15);
    CHECK(chunk.getLightChannel(9, 2, 8, 3) == 14);

    // 5. Plug hole at (8, 12, 8) -> skylight below cleanly returns to 0!
    chunk.set(8, 12, 8, BlockId::Stone);
    updateLightAtBlockEdit(access, 8, 12, 8, BlockId::Air, BlockId::Stone);
    CHECK(chunk.getLightChannel(8, 2, 8, 3) == 0);
    CHECK(chunk.getLightChannel(9, 2, 8, 3) == 0);
}

void testCrossChunkLightOnNewChunkLoad() {
    using namespace voxel;

    // Chunk A (x=0) already loaded with a red lamp near its +X border and sky light.
    Chunk chunkA(ChunkCoord{0, 0, 0}, BlockId::Air, 0);
    chunkA.set(15, 5, 8, BlockId::LampRed);
    chunkA.setLightChannel(15, 5, 8, 0, 15);
    chunkA.setLightChannel(15, 5, 8, 1, 4);
    chunkA.setLightChannel(15, 5, 8, 2, 4);
    chunkA.setLightChannel(15, 10, 8, 3, 15);

    // Chunk B (x=1) just streamed in; initChunkLight alone cannot know about A's lamp.
    Chunk chunkB(ChunkCoord{1, 0, 0}, BlockId::Air, 0);

    auto lookup = [&](i32 wx, i32 wy, i32 wz) -> Chunk* {
        const ChunkCoord cc{floorDivChunk(wx), floorDivChunk(wy), floorDivChunk(wz)};
        if (cc == ChunkCoord{0, 0, 0}) {
            return &chunkA;
        }
        if (cc == ChunkCoord{1, 0, 0}) {
            return &chunkB;
        }
        return nullptr;
    };

    LightWorldAccess access{};
    access.isLoaded = [&](i32 x, i32 y, i32 z) noexcept { return lookup(x, y, z) != nullptr; };
    access.getBlock = [&](i32 x, i32 y, i32 z) noexcept -> BlockId {
        const Chunk* ch = lookup(x, y, z);
        return ch ? ch->get(x - floorDivChunk(x) * kChunkSize,
                            y - floorDivChunk(y) * kChunkSize,
                            z - floorDivChunk(z) * kChunkSize)
                  : BlockId::Air;
    };
    access.getLightChannel = [&](i32 x, i32 y, i32 z, int ch) noexcept -> u8 {
        const Chunk* c = lookup(x, y, z);
        if (!c) {
            return 0;
        }
        return c->getLightChannel(x - floorDivChunk(x) * kChunkSize,
                                  y - floorDivChunk(y) * kChunkSize,
                                  z - floorDivChunk(z) * kChunkSize,
                                  ch);
    };
    access.setLightChannel = [&](i32 x, i32 y, i32 z, int ch, u8 val) {
        if (Chunk* c = lookup(x, y, z)) {
            c->setLightChannel(x - floorDivChunk(x) * kChunkSize,
                               y - floorDivChunk(y) * kChunkSize,
                               z - floorDivChunk(z) * kChunkSize,
                               ch, val);
        }
    };

    propagateLightIntoLoadedChunk(access, chunkB);

    // Lamp at A's local x=15 spills red/green/blue into B's local x=0
    CHECK(chunkB.getLightChannel(0, 5, 8, 0) == 14);
    CHECK(chunkB.getLightChannel(1, 5, 8, 0) == 13);
    CHECK(chunkB.getLightChannel(0, 5, 8, 1) == 3);
    CHECK(chunkB.getLightChannel(0, 5, 8, 2) == 3);
    // Skylight spills horizontally across the border with 1-level attenuation
    CHECK(chunkB.getLightChannel(0, 10, 8, 3) == 14);
}

void testChatAndSlashCommands() {
    using namespace voxel;

    ChatSystem chat;
    i32 timePreset = 0;
    bool flyMode = false;
    glm::vec3 playerPos{0.0f};
    i32 spawnedMobs = 0;

    CommandCallbacks cb{};
    cb.setTimePreset = [&](i32 p) { timePreset = p; };
    cb.setFlyMode = [&](std::optional<bool> req) {
        flyMode = req.has_value() ? *req : !flyMode;
        return flyMode;
    };
    cb.teleportPlayer = [&](f32 x, f32 y, f32 z) { playerPos = glm::vec3{x, y, z}; };
    cb.spawnMobs = [&](i32 count) { spawnedMobs += count; };

    // Normal chat message
    chat.open("");
    chat.appendText("hello world");
    chat.submit(1.0, cb);
    CHECK(!chat.isOpen());
    CHECK(chat.messages().size() == 1U);
    CHECK(chat.messages().back().text == "<Player> hello world");

    // /time set night & /time set day
    chat.executeLine("/time set night", 2.0, cb);
    CHECK(timePreset == 2);
    chat.executeLine("/time set sunset", 2.5, cb);
    CHECK(timePreset == 1);
    chat.executeLine("/time set day", 3.0, cb);
    CHECK(timePreset == 0);

    // /fly toggle, /fly on, /fly off
    chat.executeLine("/fly", 4.0, cb);
    CHECK(flyMode);
    chat.executeLine("/fly off", 4.5, cb);
    CHECK(!flyMode);
    chat.executeLine("/fly on", 5.0, cb);
    CHECK(flyMode);

    // /tp
    chat.executeLine("/tp 12.5 40 -8", 6.0, cb);
    CHECK(std::abs(playerPos.x - 12.5f) < 1e-3f);
    CHECK(std::abs(playerPos.y - 40.0f) < 1e-3f);
    CHECK(std::abs(playerPos.z + 8.0f) < 1e-3f);

    // Invalid /tp values (NaN / trailing garbage) must not move the player
    const glm::vec3 lastPos = playerPos;
    chat.executeLine("/tp nan 10 20", 6.1, cb);
    chat.executeLine("/tp 1x 10 20", 6.15, cb);
    CHECK(glm::length(playerPos - lastPos) < 1e-6f);

    // /spawn accepts valid counts and rejects malformed ones
    chat.executeLine("/spawn 3", 6.2, cb);
    CHECK(spawnedMobs == 3);
    const std::size_t beforeBadSpawn = chat.messages().size();
    chat.executeLine("/spawn abc", 6.3, cb);
    CHECK(spawnedMobs == 3);
    CHECK(chat.messages().size() == beforeBadSpawn + 1U);

    // /help adds multiple lines; /clear empties chat
    const std::size_t beforeHelp = chat.messages().size();
    chat.executeLine("/help", 7.0, cb);
    CHECK(chat.messages().size() > beforeHelp + 3U);

    chat.executeLine("/clear", 8.0, cb);
    CHECK(chat.messages().empty());

    // History recall with Up/Down
    chat.open("/fly");
    chat.submit(9.0, cb);
    chat.open("");
    chat.historyPrev();
    CHECK(chat.input() == "/fly");
    chat.historyPrev();
    CHECK(chat.input() == "hello world");
    chat.historyNext();
    CHECK(chat.input() == "/fly");
}

void testMobWanderAiAndStepJump() {
    using namespace voxel;

    // Flat floor at y == 0, plus a 1-block step at x >= 3 (y == 1)
    auto world = [](i32 x, i32 y, i32 /*z*/) noexcept -> BlockId {
        if (y == 0) {
            return BlockId::Stone;
        }
        if (x >= 3 && y == 1) {
            return BlockId::Stone;
        }
        return BlockId::Air;
    };

    // 1. Wandering mob on flat floor moves away from starting position over 3 seconds
    {
        MobBody mob = makeCubeMobBody(glm::vec3{-5.0f, 1.0f, 0.5f});
        mob.body.onGround = true;
        WanderAi ai{};
        ai.rngState = 777U;
        ai.stateTimer = 0.0f;

        for (int i = 0; i < 180; ++i) {
            stepMobAiAndPhysics(mob, ai, 1.0f / 60.0f, world);
        }
        const f32 moved = glm::length(
            glm::vec2{mob.body.position.x + 5.0f, mob.body.position.z - 0.5f});
        CHECK(moved > 0.5f);
        CHECK(mob.body.position.y >= 1.0f - 1e-3f);
    }

    // 2. Mob walking directly toward 1-block step at x == 3 auto-jumps onto y == 2.0
    {
        MobBody mob = makeCubeMobBody(glm::vec3{1.5f, 1.0f, 0.5f});
        mob.body.onGround = true;
        WanderAi ai{};
        ai.walking = true;
        ai.moveDirX = 1.0f;
        ai.moveDirZ = 0.0f;
        ai.stateTimer = 5.0f;

        bool climbedStep = false;
        bool sawElevatedPath = false;
        for (int i = 0; i < 120; ++i) {
            stepMobAiAndPhysics(mob, ai, 1.0f / 60.0f, world);
            if (ai.plannedPath.size() >= 2U && ai.plannedPath.back().y > 2.0f) {
                sawElevatedPath = true;
            }
            if (mob.body.position.x > 3.1f && mob.body.position.y >= 1.99f) {
                climbedStep = true;
                break;
            }
        }
        CHECK(climbedStep);
        CHECK(sawElevatedPath);
    }
}

void testRealisticMountainsAndHorizonLod() {
    using namespace voxel;

    TerrainConfig cfg{};
    cfg.seed = 1337;
    auto gen = std::make_shared<const TerrainGenerator>(cfg);

    // 1. Sample macro world over ~1500x1500 blocks to verify big elevation range (valleys/oceans + tall peaks)
    f32 minH = 1e6f;
    f32 maxH = -1e6f;
    bool sawSteepCliff = false;
    bool sawSnowOrIcePeak = false;

    for (i32 wz = -768; wz <= 768; wz += 24) {
        for (i32 wx = -768; wx <= 768; wx += 24) {
            f32 h = 0.0f;
            f32 slope = 0.0f;
            const BlockId top = gen->sampleLodSurfaceBlock(
                static_cast<f32>(wx), static_cast<f32>(wz), h, slope);
            minH = std::min(minH, h);
            maxH = std::max(maxH, h);
            if (slope >= 2.6f && top == BlockId::Stone) {
                sawSteepCliff = true;
            }
            if (top == BlockId::Snow || top == BlockId::Ice) {
                sawSnowOrIcePeak = true;
            }
        }
    }
    CHECK(minH <= static_cast<f32>(cfg.waterLevel));
    CHECK(maxH >= 75.0f);
    CHECK(sawSteepCliff);
    CHECK(sawSnowOrIcePeak);

    // 2. Horizon LOD tile generation (pure CPU + worker pool async task)
    {
        const LodMeshData tile = buildLodTileMesh(*gen, LodCoord{0, 0});
        CHECK(!tile.empty());
        CHECK(tile.vertices.size() >= static_cast<std::size_t>(kLodCells * kLodCells * 4));
        for (const LodVertex& v : tile.vertices) {
            const f32 nLen = glm::length(v.normal);
            CHECK(std::abs(nLen - 1.0f) < 1e-3f);
        }

        ChunkWorkerPool pool(gen, 2);
        pool.enqueueLod(GenerateLodTask{LodCoord{1, -1}, 99U});
        std::vector<GenerateLodResult> results;
        const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
        while (results.empty() && std::chrono::steady_clock::now() < deadline) {
            results = pool.drainLodResults(4);
            if (results.empty()) {
                std::this_thread::sleep_for(std::chrono::milliseconds(2));
            }
        }
        CHECK(results.size() == 1U);
        if (!results.empty()) {
            CHECK(results[0].coord == (LodCoord{1, -1}));
            CHECK(results[0].version == 99U);
            CHECK(!results[0].mesh.empty());
        }
    }
}

void testWorldGenUiSlidersAndActions() {
    using namespace voxel;

    WorldGenUi ui;
    TerrainConfig initial{};
    initial.seed = 2026;
    initial.minChunkY = -8;
    initial.maxChunkY = 14;
    ui.setDraft(initial);
    ui.setOpen(true);

    const WorldGenPanelLayout layout = ui.computeLayout(1280, 720);
    CHECK(layout.sliders.size() == WorldGenPanelLayout::kSliderCount);
    CHECK(layout.panelRect.w > 300.0f && layout.panelRect.h > 300.0f);

    // 1. Dragging Slider 0 ("Mountain Height") to right edge sets max (2.20x) and requests Regen on mouse up
    const SliderVisualInfo& s0 = layout.sliders[0];
    const f32 s0MidY = s0.trackRect.y + s0.trackRect.h * 0.5f;
    CHECK(ui.onMouseDown(s0.trackRect.x, s0MidY, 1280, 720) == WorldGenUiAction::None);
    CHECK(ui.activeSlider() == 0);
    ui.onMouseMove(s0.trackRect.x + s0.trackRect.w, s0MidY, 1280, 720);
    CHECK(std::abs(ui.draft().mountainScale - 2.20f) < 1e-3f);
    CHECK(ui.onMouseUp() == WorldGenUiAction::Regenerate);
    CHECK(ui.activeSlider() == -1);

    // 2. Dragging Slider 4 ("Water Level") to left edge snaps integer min (-16)
    const SliderVisualInfo& s4 = layout.sliders[4];
    const f32 s4MidY = s4.trackRect.y + s4.trackRect.h * 0.5f;
    CHECK(ui.onMouseDown(s4.trackRect.x + s4.trackRect.w * 0.5f, s4MidY, 1280, 720) == WorldGenUiAction::None);
    ui.onMouseMove(s4.trackRect.x - 20.0f, s4MidY, 1280, 720);
    CHECK(ui.draft().waterLevel == -16);
    CHECK(ui.onMouseUp() == WorldGenUiAction::Regenerate);

    // 3. Clicking "New Seed" changes seed and requests Regenerate
    const i32 prevSeed = ui.draft().seed;
    const f32 seedCx = layout.seedButtonRect.x + layout.seedButtonRect.w * 0.5f;
    const f32 seedCy = layout.seedButtonRect.y + layout.seedButtonRect.h * 0.5f;
    CHECK(ui.onMouseDown(seedCx, seedCy, 1280, 720) == WorldGenUiAction::Regenerate);
    CHECK(ui.draft().seed != prevSeed);

    // 4. Clicking "Reset" restores defaults while preserving vertical chunk bounds
    const f32 resetCx = layout.resetButtonRect.x + layout.resetButtonRect.w * 0.5f;
    const f32 resetCy = layout.resetButtonRect.y + layout.resetButtonRect.h * 0.5f;
    CHECK(ui.onMouseDown(resetCx, resetCy, 1280, 720) == WorldGenUiAction::Regenerate);
    CHECK(std::abs(ui.draft().mountainScale - 1.0f) < 1e-4f);
    CHECK(ui.draft().waterLevel == 8);
    CHECK(ui.draft().minChunkY == -8);
    CHECK(ui.draft().maxChunkY == 14);

    // 5. Clicking "Apply & Regen" and "[X]" close button return expected actions
    const f32 applyCx = layout.applyButtonRect.x + layout.applyButtonRect.w * 0.5f;
    const f32 applyCy = layout.applyButtonRect.y + layout.applyButtonRect.h * 0.5f;
    CHECK(ui.onMouseDown(applyCx, applyCy, 1280, 720) == WorldGenUiAction::Regenerate);

    const f32 closeCx = layout.closeButtonRect.x + layout.closeButtonRect.w * 0.5f;
    const f32 closeCy = layout.closeButtonRect.y + layout.closeButtonRect.h * 0.5f;
    CHECK(ui.onMouseDown(closeCx, closeCy, 1280, 720) == WorldGenUiAction::Close);
}

} // namespace

int main() {
    testChunkUniformAndCompaction();
    testWorldCoordFloorDiv();
    testTerrainGeneratorDeterminismAndCaves();
    testNeighborhoodMesherAndFastPaths();
    testFrustumCulling();
    testWorkerPoolConcurrencyAndCancellation();
    testChunkCloneIsolation();
    testVoxelDdaRaycast();
    testPlayerPhysicsAndCollision();
    testWaterMeshing();
    testGreedyMeshing();
    testColoredVoxelLighting();
    testCrossChunkLightOnNewChunkLoad();
    testChatAndSlashCommands();
    testMobWanderAiAndStepJump();
    testRealisticMountainsAndHorizonLod();
    testWorldGenUiSlidersAndActions();

    if (gFailures > 0) {
        std::fprintf(stderr, "Tests FAILED: %d assertion(s) failed.\n", gFailures);
        return 1;
    }

    std::printf("All voxel_world_systems unit tests PASSED.\n");
    return 0;
}
