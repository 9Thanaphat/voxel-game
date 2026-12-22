#include "core/BuildWheelUi.hpp"
#include "core/AnimationEditor.hpp"
#include "core/SkinEditor.hpp"
#include "core/AssetBrowser.hpp"
#include "core/ChatSystem.hpp"
#include "core/ColonyUi.hpp"
#include "core/CraftUi.hpp"
#include "core/MainMenuUi.hpp"
#include "core/StorageUi.hpp"
#include "core/Types.hpp"
#include "core/WorldGenUi.hpp"
#include "gfx/Frustum.hpp"
#include "world/BuildSystem.hpp"
#include "world/AnimationSystem.hpp"
#include "world/ColonySystem.hpp"
#include "world/DayNightCycle.hpp"
#include "world/PrefabSystem.hpp"
#include "world/StorageSystem.hpp"
#include "world/ToolSystem.hpp"
#include "world/Chunk.hpp"
#include "world/ChunkMesher.hpp"
#include "world/ChunkWorkerPool.hpp"
#include "world/HeightmapChunk.hpp"
#include "world/HeightmapMesher.hpp"
#include "world/MobSystem.hpp"
#include "world/Physics.hpp"
#include "world/RegionMeta.hpp"
#include "world/RiverSystem.hpp"
#include "world/SmoothTerrain.hpp"
#include "world/TerrainGenerator.hpp"
#include "world/TreeSystem.hpp"
#include "world/VoxelLight.hpp"
#include "world/VoxelRaycast.hpp"
#include "world/WaterSolver.hpp"

#include <glm/gtc/matrix_transform.hpp>

#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <fstream>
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

void testTerraformDepthLimits() {
    using namespace voxel;
    CHECK(clampTerraformDelta(-6.0f) == -6.0f);
    CHECK(clampTerraformDelta(-100.0f) == -kMaxDigDepth);
    CHECK(clampTerraformDelta(20.0f) == kMaxRaiseHeight);
    CHECK(clampTerraformDelta(0.0f) == 0.0f);
    CHECK(limitExcavation(-5.0f, -3.9f, kSoilDigDepth) == -kSoilDigDepth);
    CHECK(limitExcavation(-9.0f, -8.0f, kSoilDigDepth) == -8.0f);
    CHECK(limitExcavation(-9.0f, -8.0f, kMaxDigDepth) == -8.0f);
    CHECK(soilTransferAmount(10.0f, 10.0f, 7.0f, 7.0f) == 0.0f);
    CHECK(soilTransferAmount(10.0f, 10.0f, 6.0f, 10.0f) > 0.0f);
    CHECK(soilTransferAmount(6.0f, 10.0f, 0.0f, 10.0f) == 0.0f);
}

void testSurfaceOnlyOverworldAndMineLayer() {
    using namespace voxel;

    // 1. Overworld: deterministic, adaptive surface shell, watertight mountain skirt, Bedrock crust
    TerrainConfig cfg{};
    cfg.seed = 4242;
    cfg.layerType = WorldLayerType::Overworld;
    cfg.crustDepth = 6;
    TerrainGenerator genA(cfg);
    TerrainGenerator genB(cfg);

    const ColumnCoord col{0, 0};
    const auto metaA = genA.generateColumn(col);
    const auto metaB = genB.generateColumn(col);
    CHECK(metaA->minSurfaceHeight == metaB->minSurfaceHeight);
    CHECK(metaA->maxSurfaceHeight == metaB->maxSurfaceHeight);
    CHECK(metaA->skirtMinY <= metaA->minSurfaceHeight);
    CHECK(metaA->shellMinChunkY <= metaA->shellMaxChunkY);

    const auto chunkA = genA.generateChunk(ChunkCoord{0, metaA->shellMaxChunkY, 0}, *metaA);
    const auto chunkB = genB.generateChunk(ChunkCoord{0, metaA->shellMaxChunkY, 0}, *metaB);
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

    // Below shellMinChunkY should fast-path to uniform Bedrock (zero deep underground caves)
    const auto deepChunk = genA.generateChunk(ChunkCoord{0, metaA->shellMinChunkY - 1, 0}, *metaA);
    CHECK(deepChunk->isUniform() && deepChunk->uniformBlock() == BlockId::Bedrock);
    CHECK(!isBreakable(BlockId::Bedrock));

    // Even a chunk under the configured sea height does not bake arbitrary
    // Water blocks into generated air; the visible ocean belongs to the surface mesh.
    TerrainConfig lowSeaCfg = cfg;
    lowSeaCfg.preset = TerrainPreset::Superflat;
    lowSeaCfg.flatHeight = 4.0f;
    lowSeaCfg.waterLevel = 8;
    lowSeaCfg.overhangScale = 0.0f;
    lowSeaCfg.riverCount = 0;
    TerrainGenerator lowSeaGen(lowSeaCfg);
    const auto lowSeaColumn = lowSeaGen.generateColumn(ColumnCoord{0, 0});
    const auto lowSeaChunk = lowSeaGen.generateChunk(ChunkCoord{0, 0, 0}, *lowSeaColumn);
    bool generatedVoxelWater = false;
    for (i32 y = 0; y < kChunkSize; ++y) {
        for (i32 z = 0; z < kChunkSize; ++z) {
            for (i32 x = 0; x < kChunkSize; ++x) {
                generatedVoxelWater = generatedVoxelWater ||
                    lowSeaChunk->get(x, y, z) == BlockId::Water;
            }
        }
    }
    CHECK(!generatedVoxelWater);

    // 2. Mine Layer: infinite horizontal width, Bedrock ceiling/floor, central MineShaft + lanterns,
    //    3D caverns, Copper/Iron ores, and strictly SkyLight == 0
    TerrainConfig mineCfg{};
    mineCfg.seed = 4242;
    mineCfg.layerType = WorldLayerType::Mine;
    mineCfg.mineFloor = 1;
    TerrainGenerator mineGen(mineCfg);

    const auto mineCol = mineGen.generateColumn(ColumnCoord{0, 0});
    CHECK(mineCol->shellMinChunkY == 0);
    CHECK(mineCol->shellMaxChunkY == 2);

    const auto hubChunk = mineGen.generateChunk(ChunkCoord{0, 1, 0}, *mineCol);
    CHECK(hubChunk->get(0, 4, 0) == BlockId::MineShaft); // world Y = 20 -> local y = 4
    CHECK(hubChunk->get(3, 6, 3) == BlockId::LampWarm);  // world Y = 22 -> local y = 6
    CHECK(lightChannel(hubChunk->getLight(1, 5, 0), 3) == 0U); // SkyLight == 0 in Mine
    CHECK(lightChannel(hubChunk->getLight(1, 5, 0), 0) > 0U);  // Warm RGB light from MineShaft/Lamp

    // Floor & ceiling chunks have Bedrock caps, plus caverns & ores across surrounding chunks
    const auto floorChunk = mineGen.generateChunk(ChunkCoord{0, 0, 0}, *mineCol);
    CHECK(floorChunk->get(8, 0, 8) == BlockId::Bedrock);
    const auto ceilChunk = mineGen.generateChunk(ChunkCoord{0, 2, 0}, *mineCol);
    CHECK(ceilChunk->get(8, 15, 8) == BlockId::Bedrock);

    std::size_t caveAirCount = 0;
    std::size_t oreCount = 0;
    for (i32 cz = 1; cz <= 3; ++cz) {
        for (i32 cx = 1; cx <= 3; ++cx) {
            const auto mc = mineGen.generateColumn(ColumnCoord{cx, cz});
            const auto ch = mineGen.generateChunk(ChunkCoord{cx, 1, cz}, *mc);
            for (i32 y = 0; y < kChunkSize; ++y) {
                for (i32 z = 0; z < kChunkSize; ++z) {
                    for (i32 x = 0; x < kChunkSize; ++x) {
                        const BlockId id = ch->get(x, y, z);
                        if (id == BlockId::Air) {
                            ++caveAirCount;
                        } else if (id == BlockId::OreCopper || id == BlockId::OreIron) {
                            ++oreCount;
                        }
                    }
                }
            }
        }
    }
    CHECK(caveAirCount > 0);
    CHECK(oreCount > 0);
}

void testTreePlacementAndRaycast() {
    using namespace voxel;

    // 1. Deterministic placement honoring water, snow, and slope constraints
    ColumnMeta col{};
    col.coord = ColumnCoord{2, -3};
    col.surfaceHeight.fill(24);
    col.slope.fill(0.2f);
    col.biome.fill(BiomeId::Forest);

    const auto treesA = generateColumnTrees(1337, col, 8, 105);
    const auto treesB = generateColumnTrees(1337, col, 8, 105);
    CHECK(treesA.size() == treesB.size());
    if (!treesA.empty()) {
        CHECK(treesA[0].key == treesB[0].key);
        CHECK(treesA[0].species == TreeSpecies::Oak);
        // Mixed-age forests include saplings, so yield follows initial growth.
        CHECK(treesA[0].initialGrowth >= 0.15f);
        CHECK(treesA[0].woodYield >= 1);
    }

    // Steep cliff -> zero trees
    ColumnMeta cliff = col;
    cliff.slope.fill(2.8f);
    CHECK(generateColumnTrees(1337, cliff, 8, 105).empty());

    // Underwater -> zero trees
    ColumnMeta ocean = col;
    ocean.surfaceHeight.fill(4);
    CHECK(generateColumnTrees(1337, ocean, 8, 105).empty());

    // 2. Ray-cylinder trunk hit test
    const glm::vec3 base{10.5f, 20.0f, 10.5f};
    const auto hit = raycastTreeTrunk(
        glm::vec3{10.5f, 21.5f, 6.5f},
        glm::vec3{0.0f, 0.0f, 1.0f},
        6.5f,
        base,
        0.38f,
        4.0f);
    CHECK(hit.has_value());
    if (hit.has_value()) {
        CHECK(std::abs(hit->distance - 3.62f) < 0.05f);
    }

    const auto miss = raycastTreeTrunk(
        glm::vec3{12.0f, 21.5f, 6.5f},
        glm::vec3{0.0f, 0.0f, 1.0f},
        6.5f,
        base,
        0.38f,
        4.0f);
    CHECK(!miss.has_value());

    const auto tooFar = raycastTreeTrunk(
        glm::vec3{10.5f, 21.5f, 0.0f},
        glm::vec3{0.0f, 0.0f, 1.0f},
        6.5f,
        base,
        0.38f,
        4.0f);
    CHECK(!tooFar.has_value());
}

void testDynamicTreeGrowthAndBranching() {
    using namespace voxel;

    constexpr u32 kSeed = 0xC0FFEEU;
    const TreeSkeleton sapling =
        buildDynamicTreeSkeleton(TreeSpecies::Oak, kSeed, 0.15f, 1.0f);
    const TreeSkeleton young =
        buildDynamicTreeSkeleton(TreeSpecies::Oak, kSeed, 0.50f, 1.0f);
    const TreeSkeleton mature =
        buildDynamicTreeSkeleton(TreeSpecies::Oak, kSeed, 1.00f, 1.0f);

    // Growth unlocks branches and foliage progressively instead of scaling one box.
    CHECK(!sapling.branches.empty());
    CHECK(sapling.foliage.empty());
    CHECK(young.branches.size() > sapling.branches.size());
    CHECK(!young.foliage.empty());
    CHECK(mature.branches.size() > young.branches.size());
    CHECK(mature.foliage.size() > young.foliage.size());
    CHECK(mature.localBoundsMax.y > sapling.localBoundsMax.y + 2.0f);
    CHECK(mature.trunkColliderHeight > sapling.trunkColliderHeight);
    CHECK(mature.trunkColliderRadius > sapling.trunkColliderRadius);

    // Same seed + growth always rebuilds the exact same deterministic skeleton.
    const TreeSkeleton repeat =
        buildDynamicTreeSkeleton(TreeSpecies::Oak, kSeed, 1.00f, 1.0f);
    CHECK(repeat.branches.size() == mature.branches.size());
    CHECK(repeat.foliage.size() == mature.foliage.size());
    if (!repeat.branches.empty() && !mature.branches.empty()) {
        CHECK(std::abs(repeat.branches.back().end.y - mature.branches.back().end.y) < 1e-6f);
    }

    // Stats scale continuously with growth.
    CHECK(treeMaxHpForGrowth(TreeSpecies::Oak, 0.15f) <
          treeMaxHpForGrowth(TreeSpecies::Oak, 1.0f));
    CHECK(treeWoodYieldForGrowth(TreeSpecies::Pine, 0.15f, 1.0f) <
          treeWoodYieldForGrowth(TreeSpecies::Pine, 1.0f, 1.0f));
    CHECK(treeGrowthStage(0.20f) == TreeGrowthStage::Sapling);
    CHECK(treeGrowthStage(1.00f) == TreeGrowthStage::Elder);

    // Pine uses its own deterministic, pointed whorl skeleton.
    const TreeSkeleton pine =
        buildDynamicTreeSkeleton(TreeSpecies::Pine, kSeed, 1.0f, 1.0f);
    CHECK(!pine.branches.empty());
    CHECK(!pine.foliage.empty());
    CHECK(pine.localBoundsMax.y > mature.localBoundsMax.y);

    // The gameplay collider comes from the live skeleton, not a species constant.
    const glm::vec3 base{10.5f, 20.0f, 10.5f};
    const auto hit = raycastTreeTrunk(
        glm::vec3{10.5f, 21.5f, 4.5f},
        glm::vec3{0.0f, 0.0f, 1.0f},
        8.0f,
        base,
        mature.trunkColliderRadius,
        mature.trunkColliderHeight);
    CHECK(hit.has_value());

    // Mixed-age placement keeps every generated tree inside the growth domain.
    ColumnMeta col{};
    col.coord = ColumnCoord{7, 9};
    col.surfaceHeight.fill(24);
    col.slope.fill(0.2f);
    col.biome.fill(BiomeId::Taiga);
    const auto trees = generateColumnTrees(4242, col, 8, 105);
    CHECK(!trees.empty());
    for (const TreePlacement& tree : trees) {
        CHECK(tree.initialGrowth >= 0.15f);
        CHECK(tree.initialGrowth <= 1.0f);
        CHECK(tree.treeSeed != 0U || tree.key != 0U);
        CHECK(tree.maxHp >= 1);
        CHECK(tree.woodYield >= 1);
    }
}

void testNoPartialBlockSlabs() {
    using namespace voxel;

    // Every regular block is full-height; water keeps its existing surface height.
    for (u8 raw = 1; raw <= 20; ++raw) {
        const auto id = static_cast<BlockId>(raw);
        const f32 topHeight = (id == BlockId::Water) ? kWaterSurfaceHeight : 1.0f;
        CHECK(std::abs(blockTopHeight(id) - topHeight) < 1e-5f);
    }
    CHECK(isLightEmitter(BlockId::LampWarm));

    // A full block stays a full-height collision and cannot be auto-stepped.
    PlayerBody body{};
    body.position = glm::vec3{0.5f, 1.0f, 0.5f};
    body.onGround = true;

    auto worldQuery = [](i32 x, i32 y, i32) -> BlockId {
        if (y == 0) {
            return BlockId::Stone;
        }
        if (y == 1 && x >= 1) {
            return BlockId::Grass;
        }
        return BlockId::Air;
    };

    MoveInput walkRight{};
    walkRight.wishHorizontal = glm::vec3{1.0f, 0.0f, 0.0f};
    for (int i = 0; i < 20; ++i) {
        stepPlayerPhysics(body, walkRight, 0.05f, worldQuery, PhysicsParams{});
    }
    CHECK(body.position.x < 1.0f);
    CHECK(std::abs(body.position.y - 1.0f) < 0.05f);
}

void testRpgRegionMeta() {
    using namespace voxel;

    const RegionInfo starter = sampleRegion(1337, 10, 10);
    CHECK(starter.coord == (RegionCoord{0, 0}));
    CHECK(starter.tier == 0);
    CHECK(starter.levelMin == 1);
    CHECK(starter.levelMax == 5);

    const RegionInfo ring1 = sampleRegion(1337, 600, 50);
    CHECK(ring1.tier == 1);
    CHECK(ring1.levelMin > starter.levelMax);

    const RegionInfo ring2 = sampleRegion(1337, -1100, 100);
    CHECK(ring2.tier >= 2);
    CHECK(ring2.levelMin > ring1.levelMax);
    CHECK(ring2.dungeonAnchorX >= ring2.coord.x * kRegionSizeBlocks);
    CHECK(ring2.dungeonAnchorX < (ring2.coord.x + 1) * kRegionSizeBlocks);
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
    i32 growCalls = 0;
    f32 lastGrowAmount = 0.0f;
    i32 reloadCalls = 0;
    i32 springCalls = 0;

    CommandCallbacks cb{};
    cb.setTimePreset = [&](i32 p) { timePreset = p; };
    cb.setFlyMode = [&](std::optional<bool> req) {
        flyMode = req.has_value() ? *req : !flyMode;
        return flyMode;
    };
    cb.teleportPlayer = [&](f32 x, f32 y, f32 z) { playerPos = glm::vec3{x, y, z}; };
    cb.spawnMobs = [&](i32 count) { spawnedMobs += count; };
    cb.growTrees = [&](f32 amount) {
        ++growCalls;
        lastGrowAmount = amount;
    };
    cb.reloadTextures = [&]() { ++reloadCalls; };
    cb.spawnSpring = [&]() { ++springCalls; return true; };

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

    // Tree growth commands
    chat.executeLine("/grow 0.5", 6.4, cb);
    CHECK(growCalls == 1);
    CHECK(std::abs(lastGrowAmount - 0.5f) < 1e-6f);
    chat.executeLine("/grow", 6.45, cb);
    CHECK(growCalls == 2);
    CHECK(std::abs(lastGrowAmount - 0.35f) < 1e-6f);
    chat.executeLine("/grow 2", 6.5, cb);
    CHECK(growCalls == 2); // out-of-range amount rejected
    chat.executeLine("/reload_textures", 6.6, cb);
    CHECK(reloadCalls == 1);
    chat.executeLine("/spring", 6.7, cb);
    CHECK(springCalls == 1);
    chat.executeLine("/spring extra", 6.8, cb);
    CHECK(springCalls == 1);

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

void testRealisticMountains() {
    using namespace voxel;

    TerrainConfig cfg{};
    cfg.seed = 1337;
    cfg.mountainScale = 1.0f; // Verify dramatic snow peaks remain reachable when mountainScale = 1.0
    auto gen = std::make_shared<const TerrainGenerator>(cfg);

    // Sample macro world over ~1500x1500 blocks to verify big elevation range (valleys/oceans + tall peaks)
    f32 minH = 1e6f;
    f32 maxH = -1e6f;
    bool sawSteepCliff = false;
    bool sawSnowOrIcePeak = false;

    for (i32 wz = -768; wz <= 768; wz += 24) {
        for (i32 wx = -768; wx <= 768; wx += 24) {
            f32 h = 0.0f;
            f32 slope = 0.0f;
            const BlockId top = gen->sampleSurfaceBlock(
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

    // 2b. Low-poly shading is a live debug control and does not regenerate terrain.
    const SliderVisualInfo& terrainMesh = layout.sliders[8];
    const f32 terrainMeshY = terrainMesh.trackRect.y + terrainMesh.trackRect.h * 0.5f;
    CHECK(terrainMesh.label == std::string("Low Poly Shading"));
    CHECK(ui.onMouseDown(terrainMesh.trackRect.x + terrainMesh.trackRect.w, terrainMeshY, 1280, 720)
          == WorldGenUiAction::TerrainAppearanceChanged);
    CHECK(std::abs(ui.draft().lowPolyAmount - 1.0f) < 1e-4f);
    CHECK(ui.onMouseUp() == WorldGenUiAction::TerrainAppearanceChanged);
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
    CHECK(std::abs(ui.draft().mountainScale - 0.70f) < 1e-4f);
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

void testSmoothTerrainMeshingAndWalking() {
    using namespace voxel;

    // 1. Multi-block slope across 2x2 columns spanning Y = 5, 6, 7 (with buried Dirt underneath):
    //    - All 4 +Y quads sharing corner (8, 8) must decode to the EXACT same world Y height
    //    - Zero buried Dirt +Y faces and zero internal side faces between connected columns
    auto chunk = std::make_shared<Chunk>(ChunkCoord{0, 0, 0}, BlockId::Air);
    for (i32 z = 6; z <= 9; ++z) {
        for (i32 x = 6; x <= 9; ++x) {
            const i32 topY = 4 + ((x - 6) + (z - 6)) / 2; // spans 4..7 across 1-block steps
            const u8 subStep = static_cast<u8>(((x + z) * 3) & 3);
            for (i32 y = 1; y < topY; ++y) {
                chunk->set(x, y, z, makeSmoothTerrain(BlockId::Dirt, 3U));
            }
            chunk->set(x, topY, z, makeSmoothTerrain(BlockId::Grass, subStep));
        }
    }

    ChunkNeighborhood nb;
    nb.setNeighbor(0, 0, 0, chunk);
    const ChunkMeshData mesh = buildChunkMesh(nb);
    CHECK(!mesh.vertices.empty());

    std::size_t sharedCornerMatches = 0;
    f32 firstSharedCornerY = 0.0f;
    bool hasFirstCorner = false;
    std::size_t buriedDirtTopVerts = 0;

    for (const PackedVoxelVertex& v : mesh.vertices) {
        const u32 lx = v.data0 & 31U;
        const u32 ly = (v.data0 >> 5U) & 31U;
        const u32 lz = (v.data0 >> 10U) & 31U;
        const u32 face = (v.data0 >> 15U) & 7U;
        const auto baseId = static_cast<BlockId>(((v.data0 >> 20U) & 255U) & kBaseBlockMask);
        const u32 flags = (v.data0 >> 28U) & 15U;

        f32 wy = static_cast<f32>(ly);
        if (flags == kVertexFlagSmoothOffset) {
            const auto rawFixed = static_cast<i16>(static_cast<u16>(v.data1 >> 16U));
            wy += decodeSmoothOffsetFixed(rawFixed);
        }

        if (face == 2U && baseId == BlockId::Dirt) {
            ++buriedDirtTopVerts;
        }
        if (face == 2U && lx == 8U && lz == 8U) {
            if (!hasFirstCorner) {
                firstSharedCornerY = wy;
                hasFirstCorner = true;
            } else {
                CHECK(std::abs(wy - firstSharedCornerY) < 1e-5f);
            }
            ++sharedCornerMatches;
        }
    }
    CHECK(buriedDirtTopVerts == 0U);
    CHECK(sharedCornerMatches == 4U);

    // 2. Continuous smooth slope walking: player walks uphill & downhill across multi-block
    //    smooth terrain without jumping, tracking the exact triangle height continuously.
    auto slopeWorld = [](i32 x, i32 y, i32 /*z*/) -> BlockId {
        if (y < 0) {
            return BlockId::Bedrock;
        }
        // Gentle continuous 0.5-block-per-meter ramp along +X (x in [0..16])
        const f32 h = 3.0f + std::clamp(static_cast<f32>(x), 0.0f, 16.0f) * 0.5f;
        const i32 sy = static_cast<i32>(std::floor(h));
        const f32 frac = h - std::floor(h);
        const auto step = static_cast<u8>(std::clamp(static_cast<i32>(std::floor(frac * 4.0f)), 0, 3));
        if (y < sy) {
            return makeSmoothTerrain(BlockId::Dirt, 3U);
        }
        if (y == sy) {
            return makeSmoothTerrain(BlockId::Grass, step);
        }
        return BlockId::Air;
    };

    const auto startSurf = sampleSmoothSurfaceY(1.5f, 4.0f, 0.5f, slopeWorld);
    CHECK(startSurf.has_value());

    PlayerBody body{};
    body.position = glm::vec3{1.5f, startSurf.value_or(4.0f), 0.5f};
    body.onGround = true;

    MoveInput walkUp{};
    walkUp.wishHorizontal = glm::vec3{1.0f, 0.0f, 0.0f};
    for (int i = 0; i < 90; ++i) {
        stepPlayerPhysics(body, walkUp, 1.0f / 60.0f, slopeWorld);
        CHECK(body.onGround);
    }
    CHECK(body.position.x > 6.0f);
    const auto midSurf = sampleSmoothSurfaceY(body.position.x, body.position.y, body.position.z, slopeWorld);
    CHECK(midSurf.has_value());
    if (midSurf.has_value()) {
        CHECK(std::abs(body.position.y - *midSurf) < 0.03f);
    }

    // Walk back downhill smoothly without micro-falling off the ground
    MoveInput walkDown{};
    walkDown.wishHorizontal = glm::vec3{-1.0f, 0.0f, 0.0f};
    for (int i = 0; i < 60; ++i) {
        stepPlayerPhysics(body, walkDown, 1.0f / 60.0f, slopeWorld);
        CHECK(body.onGround);
    }
    const auto downSurf = sampleSmoothSurfaceY(body.position.x, body.position.y, body.position.z, slopeWorld);
    CHECK(downSurf.has_value());
    if (downSurf.has_value()) {
        CHECK(std::abs(body.position.y - *downSurf) < 0.03f);
    }
}

void testValheimHeightmapSystem() {
    using namespace voxel;

    // 1. Adjacent 17x17 chunks share bit-identical seam heights
    TerrainConfig cfg{};
    cfg.seed = 9001;
    TerrainGenerator gen(cfg);
    const auto left = generateHeightmapChunk(gen, ColumnCoord{0, 0});
    const auto right = generateHeightmapChunk(gen, ColumnCoord{1, 0});
    for (i32 lz = 0; lz < kTerrainSamplesPerSide; ++lz) {
        CHECK(std::abs(left->at(kChunkSize, lz).height - right->at(0, lz).height) < 1e-5f);
    }

    // 2. The original smooth terrain renderer uses one continuous 17x17 surface
    //    and triangle normals instead of voxel steps and vertical cliff skirts.
    const TerrainMeshData mesh = buildHeightmapMesh(*left, static_cast<f32>(cfg.waterLevel) + 0.8f);
    CHECK(mesh.vertices.size() == static_cast<std::size_t>(kTerrainSampleCount));
    CHECK(mesh.indices.size() == static_cast<std::size_t>(kChunkSize * kChunkSize * 6));
    const TerrainMeshData coarseMesh = buildHeightmapMesh(
        *left, static_cast<f32>(cfg.waterLevel) + 0.8f, {}, 4);
    CHECK(coarseMesh.vertices.size() == 25U);
    CHECK(coarseMesh.indices.size() == 96U);
    HeightmapChunk meadow(ColumnCoord{0, 0});
    for (i32 z = 0; z <= kChunkSize; ++z) {
        for (i32 x = 0; x <= kChunkSize; ++x) {
            auto& v = meadow.at(x, z);
            v.height = 20.0f;
            v.biome = BiomeId::Plains;
        }
    }
    const auto grass = buildHeightmapMesh(meadow, 8.0f, {}, 1, true);
    const auto grassAgain = buildHeightmapMesh(meadow, 8.0f, {}, 1, true);
    CHECK(grass.vertices.size() > static_cast<std::size_t>(kTerrainSampleCount));
    CHECK(grass.vertices.size() == grassAgain.vertices.size());
    for (const TerrainVertex& v : coarseMesh.vertices) {
        CHECK(std::abs(v.position.y - left->sampleLocalTriangleHeight(v.position.x, v.position.z, 4)) < 1e-4f);
    }
    bool foundSlopedNormal = false;
    for (const TerrainVertex& v : mesh.vertices) {
        CHECK(std::abs(v.position.x - std::round(v.position.x)) < 1e-4f);
        CHECK(std::abs(v.position.z - std::round(v.position.z)) < 1e-4f);
        CHECK(std::abs(v.position.y - left->sampleLocalTriangleHeight(v.position.x, v.position.z)) < 1e-4f);
        CHECK(std::abs(glm::length(v.normal) - 1.0f) < 1e-3f);
        foundSlopedNormal = foundSlopedNormal || std::abs(v.normal.x) > 1e-3f || std::abs(v.normal.z) > 1e-3f;
    }
    CHECK(foundSlopedNormal);

    // 3. Soft brush falloff is 1.0 at center, smooth in middle, 0.0 outside radius
    CHECK(std::abs(softBrushFalloff(0.0f, 3.0f) - 1.0f) < 1e-5f);
    CHECK(softBrushFalloff(1.5f, 3.0f) > 0.3f && softBrushFalloff(1.5f, 3.0f) < 0.7f);
    CHECK(softBrushFalloff(3.0f, 3.0f) == 0.0f);

    // 4. Heightmap raycast hits a tilted plane cleanly
    auto rampFn = [](f32 x, f32 /*z*/) -> std::optional<f32> {
        return 5.0f + x * 0.4f;
    };
    const auto hit = raycastHeightmap(
        glm::vec3{0.0f, 12.0f, 0.0f},
        glm::vec3{0.2f, -1.0f, 0.0f},
        20.0f,
        rampFn);
    CHECK(hit.has_value());
    if (hit.has_value()) {
        const f32 expectedY = *rampFn(hit->point.x, hit->point.z);
        CHECK(std::abs(hit->point.y - expectedY) < 0.05f);
    }

    // 5. Continuous heightmap walking glides smoothly up and down slopes without micro-falling
    PlayerBody body{};
    body.position = glm::vec3{1.0f, *rampFn(1.0f, 0.0f), 0.0f};
    body.onGround = true;

    MoveInput walkUp{};
    walkUp.wishHorizontal = glm::vec3{1.0f, 0.0f, 0.0f};
    for (int i = 0; i < 60; ++i) {
        stepPlayerPhysicsHeightmap(body, walkUp, 1.0f / 60.0f, rampFn, 1.0f);
        CHECK(body.onGround);
    }
    CHECK(body.position.x > 4.0f);
    CHECK(std::abs(body.position.y - *rampFn(body.position.x, body.position.z)) < 0.01f);
}

void testSplineRiverAndDynamicWater() {
    using namespace voxel;

    // 1. Deterministic mountain-to-sea spline rivers (strict monotonic descent)
    TerrainConfig cfg{};
    cfg.seed = 1337;
    TerrainGenerator gen(cfg);
    const auto riversA = generateRegionRivers(cfg.seed, RegionCoord{0, 0}, gen);
    const auto riversB = generateRegionRivers(cfg.seed, RegionCoord{0, 0}, gen);
    CHECK(riversA.size() == riversB.size());

    if (!riversA.empty()) {
        const RiverPath& r = riversA.front();
        CHECK(r.points.size() >= 6U);
        for (std::size_t i = 1; i < r.points.size(); ++i) {
            CHECK(r.points[i].pos.y <= r.points[i - 1].pos.y + 1e-4f);
        }

        const RiverRibbonMeshData ribbon = buildRiverRibbonMesh(riversA);
        CHECK(!ribbon.empty());
        CHECK(ribbon.indices.size() % 3U == 0U);

        // Channel center reports inChannel == true and positive carveWeight
        const RiverPoint& mid = r.points[r.points.size() / 2U];
        const RiverInfluence inf = sampleRiverInfluence(mid.pos.x, mid.pos.z, riversA);
        CHECK(inf.inChannel);
        CHECK(inf.carveWeight > 0.5f);
        CHECK(inf.bedTargetY < inf.waterSurfaceY);
    }

    // 2. Dynamic trench water emits water mesh geometry at height + waterDepth above sea level
    HeightmapChunk hm(ColumnCoord{0, 0});
    for (i32 lz = 0; lz < kTerrainSamplesPerSide; ++lz) {
        for (i32 lx = 0; lx < kTerrainSamplesPerSide; ++lx) {
            hm.at(lx, lz).baseHeight = 20.0f;
            hm.at(lx, lz).height = 20.0f;
        }
    }
    hm.at(8, 8).height = 18.8f;
    hm.at(8, 8).waterDepth = 0.85f;
    hm.recomputeBounds();
    const TerrainMeshData waterMesh = buildHeightmapMesh(hm, 8.8f);
    CHECK(!waterMesh.waterIndices.empty());

    // 3. Cities: Skylines Virtual-Pipe Shallow-Water Solver:
    //    - Strict mass conservation (no runaway 12m spikes!)
    //    - Water pours rapidly downhill into a newly dug trench
    constexpr i32 kW = 16;
    constexpr i32 kH = 16;
    std::vector<TerrainVertexSample> grid(static_cast<std::size_t>(kW * kH));
    for (i32 z = 0; z < kH; ++z) {
        for (i32 x = 0; x < kW; ++x) {
            TerrainVertexSample& s = grid[static_cast<std::size_t>(x + z * kW)];
            s.height = (x >= 8) ? 16.0f : 20.0f; // Dug canyon on right half (x >= 8)
            s.baseHeight = s.height;
        }
    }
    // Pour 1.0m water on left upper plateau next to canyon lip
    grid[static_cast<std::size_t>(6 + 8 * kW)].waterDepth = 1.0f;
    grid[static_cast<std::size_t>(7 + 8 * kW)].waterDepth = 1.0f;
    const f32 initialMass = 2.0f;

    for (int step = 0; step < 30; ++step) {
        (void)stepPipeWaterGrid(grid, kW, kH, 0.05f, 0.0f);
    }

    f32 finalMass = 0.0f;
    f32 maxDepth = 0.0f;
    for (const TerrainVertexSample& s : grid) {
        CHECK(std::isfinite(s.waterDepth));
        finalMass += s.waterDepth;
        maxDepth = std::max(maxDepth, s.waterDepth);
    }
    // Mass must never grow, and water must have flowed down into the lower canyon (x >= 8)!
    CHECK(finalMass <= initialMass + 1e-3f);
    CHECK(maxDepth <= initialMass);
    CHECK(grid[static_cast<std::size_t>(8 + 8 * kW)].waterDepth > 0.02f);

    // Built wall crests block low water and permit overtopping once the upstream
    // surface rises above the wall top.
    {
        constexpr i32 bw = 4;
        constexpr i32 bh = 2;
        PipeBarrierGrid wall{};
        wall.xEdges.assign(static_cast<std::size_t>((bw - 1) * bh),
            -std::numeric_limits<f32>::infinity());
        wall.zEdges.assign(static_cast<std::size_t>(bw * (bh - 1)),
            -std::numeric_limits<f32>::infinity());
        for (i32 z = 0; z < bh; ++z) {
            wall.xEdges[static_cast<std::size_t>(1 + z * (bw - 1))] = 1.0f;
        }
        std::vector<TerrainVertexSample> damGrid(static_cast<std::size_t>(bw * bh));
        damGrid[0].waterDepth = 0.5f;
        for (int step = 0; step < 40; ++step) {
            (void)stepPipeWaterGrid(damGrid, bw, bh, 0.05f, 0.0f, {}, &wall);
        }
        CHECK(damGrid[static_cast<std::size_t>(2)].waterDepth < 1e-4f);

        damGrid.assign(static_cast<std::size_t>(bw * bh), TerrainVertexSample{});
        damGrid[0].waterDepth = 4.0f;
        for (int step = 0; step < 80; ++step) {
            (void)stepPipeWaterGrid(damGrid, bw, bh, 0.05f, 0.0f, {}, &wall);
        }
        CHECK(damGrid[static_cast<std::size_t>(2)].waterDepth > 0.02f);
    }

    // Sea level alone is not a water source. A genuine ocean source replenishes
    // its connected low area, while an isolated low trench remains dry.
    {
        constexpr i32 kWaterW = 5;
        constexpr i32 kWaterH = 3;
        std::vector<TerrainVertexSample> sourceGrid(
            static_cast<std::size_t>(kWaterW * kWaterH));
        for (i32 z = 0; z < kWaterH; ++z) {
            for (i32 x = 0; x < kWaterW; ++x) {
                TerrainVertexSample& sample = sourceGrid[
                    static_cast<std::size_t>(x + z * kWaterW)];
                sample.height = (x == 2) ? 12.0f : 4.0f;
                sample.baseHeight = (x == 2) ? 12.0f : 14.0f;
            }
        }
        sourceGrid[static_cast<std::size_t>(0 + 1 * kWaterW)].isOceanSource = true;
        for (int step = 0; step < 80; ++step) {
            static_cast<void>(stepPipeWaterGrid(sourceGrid, kWaterW, kWaterH, 0.05f, 8.8f));
        }
        CHECK(sourceGrid[static_cast<std::size_t>(1 + 1 * kWaterW)].waterDepth > 0.02f);
        CHECK(sourceGrid[static_cast<std::size_t>(3 + 1 * kWaterW)].waterDepth < 1e-4f);

        TerrainVertexSample dryCut{};
        dryCut.height = 4.0f;
        dryCut.baseHeight = 14.0f;
        std::vector<TerrainVertexSample> isolatedCut(4, dryCut);
        (void)stepPipeWaterGrid(isolatedCut, 2, 2, 0.05f, 8.8f);
        for (const TerrainVertexSample& sample : isolatedCut) {
            CHECK(sample.waterDepth == 0.0f);
        }
    }

    // 4. Spring Hysteresis: must NOT refill on tiny drop (< 0.08m), MUST refill on larger drop (> 0.08m)
    {
        std::vector<TerrainVertexSample> sGrid(9);
        for (auto& s : sGrid) {
            s.height = 10.0f;
            s.baseHeight = 10.0f;
            s.waterDepth = 0.70f;
        }
        sGrid[4].isSpring = true;
        sGrid[4].springTargetY = 10.72f; // desiredDepth = 0.72, diff = 0.02 (< 0.08 hysteresis)
        const bool movedSmall = stepPipeWaterGrid(sGrid, 3, 3, 0.05f, 0.0f);
        CHECK(!movedSmall);
        CHECK(std::abs(sGrid[4].waterDepth - 0.70f) < 1e-4f);

        sGrid[4].waterDepth = 0.40f; // diff = 0.32 (> 0.08 hysteresis) -> must refill!
        const bool movedBig = stepPipeWaterGrid(sGrid, 3, 3, 0.05f, 0.0f);
        CHECK(movedBig);
        CHECK(sGrid[4].waterDepth > 0.40f);

        TerrainVertexSample stopped{};
        stopped.height = 0.0f;
        stopped.isSpring = true;
        stopped.springEnabled = true;
        stopped.springStopWhenFull = true;
        stopped.springTargetY = 1.0f;
        stopped.waterDepth = 1.0f;
        std::vector<TerrainVertexSample> stoppedGrid(4, stopped);
        for (auto& sample : stoppedGrid) sample.isSpring = false;
        stoppedGrid[0] = stopped;
        (void)stepPipeWaterGrid(stoppedGrid, 2, 2, 0.05f, 0.0f);
        CHECK(stoppedGrid[0].springStopped);

        std::vector<TerrainVertexSample> disabledGrid(4);
        disabledGrid[0].isSpring = true;
        disabledGrid[0].springEnabled = false;
        disabledGrid[0].springTargetY = 1.0f;
        (void)stepPipeWaterGrid(disabledGrid, 2, 2, 0.05f, 0.0f);
        CHECK(disabledGrid[0].waterDepth == 0.0f);
    }
}

void testFortniteBuildSystem() {
    using namespace voxel;

    auto flatTerrain = [](f32, f32) noexcept -> std::optional<f32> { return 0.0f; };

    // 1. Canonical wall edge normalization: cell (0,0,0) North edge (rot 2) == cell (0,0,1) South edge (rot 0)
    const glm::vec3 wallCenterA = buildPieceWorldCenter(BuildCellKey{0, 0, 0, BuildPieceType::Wall, 2});
    const glm::vec3 wallCenterB = buildPieceWorldCenter(BuildCellKey{0, 0, 1, BuildPieceType::Wall, 0});
    CHECK(std::abs(wallCenterA.x - wallCenterB.x) < 1e-4f);
    CHECK(std::abs(wallCenterA.z - wallCenterB.z) < 1e-4f);

    // 2. Build a tiny tower: ground Floor -> Wall above/side -> upper Floor (elevated) -> Roof
    std::unordered_map<BuildCellKey, BuildPieceData, BuildCellKeyHash> pieces;
    auto insertPiece = [&](BuildCellKey key) {
        BuildPieceData d{};
        d.key = key;
        d.worldCenter = buildPieceWorldCenter(key);
        d.yawRad = buildPieceYawRad(key);
        d.woodCost = buildPieceWoodCost(key.type);
        d.grounded = isBuildPieceGroundedToTerrain(d, flatTerrain);
        pieces.emplace(key, d);
    };

    const BuildCellKey baseFloor{0, 0, 0, BuildPieceType::Floor, 0};
    const BuildCellKey wall1{0, 0, 0, BuildPieceType::Wall, 0};
    const BuildCellKey upperFloor{0, 1, 0, BuildPieceType::Floor, 0};
    const BuildCellKey farFloor{5, 2, 5, BuildPieceType::Floor, 0}; // Floating island

    insertPiece(baseFloor);
    insertPiece(wall1);
    insertPiece(upperFloor);
    insertPiece(farFloor);

    // Walking support on ground Floor and upper Floor
    const auto supLow = sampleBuildSupportY(2.0f, 0.25f, 2.0f, pieces);
    CHECK(supLow.has_value() && *supLow > 0.1f && *supLow < 0.5f);
    const auto supHigh = sampleBuildSupportY(2.0f, kBuildWallHeight + 0.3f, 2.0f, pieces);
    CHECK(supHigh.has_value() && *supHigh > kBuildWallHeight);

    // Wall collision blocks player passing through z == 0 edge
    CHECK(collidesWithBuildWalls(2.0f, 0.5f, 0.0f, 0.3f, 1.8f, pieces));
    CHECK(!collidesWithBuildWalls(2.0f, 0.5f, 2.0f, 0.3f, 1.8f, pieces));

    // Raycast hits the base wall
    const auto rayHit = raycastBuildPieces(
        glm::vec3{2.0f, 1.5f, -3.0f},
        glm::vec3{0.0f, 0.0f, 1.0f},
        10.0f,
        pieces);
    CHECK(rayHit.has_value() && *rayHit == wall1);

    // 3. Structural collapse BFS: floating piece must be detected as unsupported
    const auto unsupported = findUnsupportedPieces(pieces, flatTerrain);
    CHECK(unsupported.size() == 1U && unsupported[0] == farFloor);

    // Remove the ground wall & base floor -> upperFloor must now collapse too!
    pieces.erase(baseFloor);
    pieces.erase(wall1);
    const auto collapsed = findUnsupportedPieces(pieces, flatTerrain);
    CHECK(collapsed.size() == 2U);

    // 4. Rotated Ramp walking support rises along the piece's local +Z axis
    std::unordered_map<BuildCellKey, BuildPieceData, BuildCellKeyHash> ramps;
    BuildPieceData ramp{};
    ramp.key = BuildCellKey{0, 0, 0, BuildPieceType::Ramp, 1};
    ramp.worldCenter = buildPieceWorldCenter(ramp.key);
    ramp.yawRad = buildPieceYawRad(ramp.key);
    ramp.woodCost = buildPieceWoodCost(BuildPieceType::Ramp);
    ramps.emplace(ramp.key, ramp);
    const auto rLow = sampleBuildSupportY(ramp.worldCenter.x - 1.5f, 3.0f, ramp.worldCenter.z, ramps);
    const auto rHigh = sampleBuildSupportY(ramp.worldCenter.x + 1.5f, 3.0f, ramp.worldCenter.z, ramps);
    CHECK(rLow.has_value() && rHigh.has_value());
    CHECK(std::abs(*rHigh - *rLow) > 1.5f);

    // 5. CraftUi layout & click hit-test
    CraftUi ui;
    ui.setOpen(true);
    std::array<i32, 4> counts{{0, 0, 0, 0}};
    const CraftPanelLayout layout = ui.computeLayout(1280, 720, 6, counts);
    bool closeClicked = false;
    const auto crafted = ui.onMouseDown(
        layout.recipes[0].craftButtonRect.x + 5.0f,
        layout.recipes[0].craftButtonRect.y + 5.0f,
        1280, 720, 6, counts, closeClicked);
    CHECK(!closeClicked);
    CHECK(crafted.has_value() && *crafted == BuildPieceType::Floor);

    // 6. Floor placement must succeed on flattened terrain at arbitrary heights (e.g. 13.0, 13.2, 14.5m)
    for (f32 flatY : {0.0f, 13.0f, 13.2f, 14.5f, 18.7f}) {
        auto customTerrain = [flatY](f32, f32) noexcept -> std::optional<f32> { return flatY; };
        const std::unordered_map<BuildCellKey, BuildPieceData, BuildCellKeyHash> empty;
        const BuildPlacementPreview p = computeBuildPlacement(
            glm::vec3{2.0f, flatY + 1.6f, 2.0f},
            glm::normalize(glm::vec3{0.0f, -0.5f, 1.0f}),
            14.0f,
            BuildPieceType::Floor,
            0,
            customTerrain,
            empty);
        CHECK(p.hasSupport);
        CHECK(p.valid);
        CHECK(p.piece.worldCenter.y >= flatY - 0.35f);
    }

    // 7. Edge-aware piece snapping:
    //    - Aiming at left/right/top edge of a Wall extends seamlessly to gx-1, gx+1, gy+1
    {
        std::unordered_map<BuildCellKey, BuildPieceData, BuildCellKeyHash> wallMap;
        BuildPieceData w{};
        w.key = BuildCellKey{0, 0, 0, BuildPieceType::Wall, 0};
        w.worldCenter = buildPieceWorldCenter(w.key);
        w.yawRad = buildPieceYawRad(w.key);
        w.woodCost = 2;
        wallMap.emplace(w.key, w);

        // Aim at LEFT edge (x = 0.4) of wall spanning [0..4] on z = 0
        const auto leftSnap = computeBuildPlacement(
            glm::vec3{0.4f, 1.6f, -4.0f}, glm::vec3{0.0f, 0.0f, 1.0f},
            14.0f, BuildPieceType::Wall, 0, flatTerrain, wallMap);
        CHECK(leftSnap.valid && leftSnap.piece.key.gx == -1 && leftSnap.piece.key.gy == 0 && leftSnap.piece.key.rot == 0);

        // Aim at RIGHT edge (x = 3.6) of wall spanning [0..4] on z = 0
        const auto rightSnap = computeBuildPlacement(
            glm::vec3{3.6f, 1.6f, -4.0f}, glm::vec3{0.0f, 0.0f, 1.0f},
            14.0f, BuildPieceType::Wall, 0, flatTerrain, wallMap);
        CHECK(rightSnap.valid && rightSnap.piece.key.gx == 1 && rightSnap.piece.key.gy == 0 && rightSnap.piece.key.rot == 0);

        // Aim at TOP edge (x = 2.0, y = 3.0) of wall -> stacks at gy = 1
        const auto topSnap = computeBuildPlacement(
            glm::vec3{2.0f, 3.0f, -4.0f}, glm::vec3{0.0f, 0.0f, 1.0f},
            14.0f, BuildPieceType::Wall, 0, flatTerrain, wallMap);
        CHECK(topSnap.valid && topSnap.piece.key.gx == 0 && topSnap.piece.key.gy == 1 && topSnap.piece.key.rot == 0);
    }

    //    - Aiming at edge of a Floor chains Floors or snaps a Wall onto that exact edge
    {
        std::unordered_map<BuildCellKey, BuildPieceData, BuildCellKeyHash> floorMap;
        BuildPieceData f{};
        f.key = BuildCellKey{0, 0, 0, BuildPieceType::Floor, 0};
        f.worldCenter = buildPieceWorldCenter(f.key);
        f.yawRad = buildPieceYawRad(f.key);
        f.woodCost = 2;
        floorMap.emplace(f.key, f);

        const auto nextFloor = computeBuildPlacement(
            glm::vec3{0.3f, 2.0f, 2.0f}, glm::normalize(glm::vec3{0.0f, -1.0f, 0.0f}),
            14.0f, BuildPieceType::Floor, 0, flatTerrain, floorMap);
        CHECK(nextFloor.valid && nextFloor.piece.key.gx == -1 && nextFloor.piece.key.gy == 0);

        const auto edgeWall = computeBuildPlacement(
            glm::vec3{0.3f, 2.0f, 2.0f}, glm::normalize(glm::vec3{0.0f, -1.0f, 0.0f}),
            14.0f, BuildPieceType::Wall, 0, flatTerrain, floorMap);
        CHECK(edgeWall.valid && edgeWall.piece.key.type == BuildPieceType::Wall &&
              edgeWall.piece.key.gx == 0 && edgeWall.piece.key.rot == 3);
    }

    // 8. Teardown-style 0.125m micro-voxel volume, greedy meshing, carving, doorway walk-through, and ray pass-through
    {
        BuildPieceData wall{};
        wall.key = BuildCellKey{0, 0, 0, BuildPieceType::Wall, 0};
        wall.worldCenter = buildPieceWorldCenter(wall.key); // (2.0, 0.0, 0.0)
        wall.yawRad = buildPieceYawRad(wall.key);
        wall.woodCost = 2;
        wall.volume = makeBuildPieceVolume(BuildPieceType::Wall);
        CHECK(wall.volume.solidCount == 32 * 26 * 2);

        const BuildPieceMeshData fullMesh = buildPieceVolumeMesh(wall.volume);
        CHECK(!fullMesh.empty());
        // Greedy merging collapses the intact 32x26x2 wall into just 6 faces (24 verts / 36 indices)!
        CHECK(fullMesh.indices.size() == 36U);

        // Before carving: player is blocked and ray hits the center
        std::unordered_map<BuildCellKey, BuildPieceData, BuildCellKeyHash> vMap;
        vMap.emplace(wall.key, wall);
        CHECK(collidesWithBuildWalls(2.0f, 0.1f, 0.0f, 0.3f, 1.8f, vMap));
        CHECK(raycastBuildPiecesHit(glm::vec3{2.0f, 1.0f, -3.0f}, glm::vec3{0.0f, 0.0f, 1.0f}, 10.0f, vMap).has_value());

        // Carve a doorway at (2.0, 1.0, 0.0)
        const BuildCarveResult c1 = carveBuildPieceAtWorldPoint(vMap[wall.key], glm::vec3{2.0f, 1.0f, 0.0f}, 0.65f);
        CHECK(c1.removedVoxels > 0);
        CHECK(!c1.debrisWorldPositions.empty());
        const BuildCarveResult c2 = carveBuildPieceAtWorldPoint(vMap[wall.key], glm::vec3{2.0f, 0.35f, 0.0f}, 0.65f);
        CHECK(c2.removedVoxels > 0);
        const BuildCarveResult c3 = carveBuildPieceAtWorldPoint(vMap[wall.key], glm::vec3{2.0f, 1.65f, 0.0f}, 0.65f);
        CHECK(c3.removedVoxels > 0);

        // After carving doorway: ray passes straight through AND player walks right through!
        CHECK(!raycastBuildPiecesHit(glm::vec3{2.0f, 1.0f, -3.0f}, glm::vec3{0.0f, 0.0f, 1.0f}, 10.0f, vMap).has_value());
        CHECK(!collidesWithBuildWalls(2.0f, 0.1f, 0.0f, 0.25f, 1.8f, vMap));

        const BuildPieceMeshData carvedMesh = buildPieceVolumeMesh(vMap[wall.key].volume);
        CHECK(carvedMesh.indices.size() > fullMesh.indices.size());

        // Chisel RMB: add 0.125m voxels back into the carved opening
        const i32 solidBeforeAdd = vMap[wall.key].volume.solidCount;
        const i32 added = addBuildPieceVoxelsAtWorldPoint(
            vMap[wall.key], glm::vec3{2.0f, 1.0f, 0.0f}, 0.42f);
        CHECK(added > 0);
        CHECK(vMap[wall.key].volume.solidCount == solidBeforeAdd + added);
    }

    // 9. Intra-piece collapse: cutting completely across the bottom of a Wall drops the floating upper half!
    {
        BuildPieceData cutWall{};
        cutWall.key = BuildCellKey{0, 0, 0, BuildPieceType::Wall, 0};
        cutWall.worldCenter = buildPieceWorldCenter(cutWall.key);
        cutWall.yawRad = buildPieceYawRad(cutWall.key);
        cutWall.woodCost = 2;
        cutWall.volume = makeBuildPieceVolume(BuildPieceType::Wall);

        // Manually remove row y == 1 across the entire width, leaving bottom row (y == 0) + floating upper rows (y >= 2)
        for (i32 z = 0; z < cutWall.volume.sizeZ; ++z) {
            for (i32 x = 0; x < cutWall.volume.sizeX; ++x) {
                cutWall.volume.set(x, 1, z, 0U);
            }
        }
        // Trigger carve at (2.0, 0.3, 0.0) -> BFS must immediately detach the floating upper half as 1 intact chunk!
        const BuildCarveResult collapse = carveBuildPieceAtWorldPoint(
            cutWall, glm::vec3{2.0f, 0.25f, 0.0f}, 0.18f);
        CHECK(collapse.removedVoxels > 100);
        CHECK(collapse.shattered);
        CHECK(collapse.detachedChunks.size() == 1U);
        CHECK(collapse.detachedChunks[0].volume.solidCount > 100);
        CHECK(!buildPieceVolumeMesh(collapse.detachedChunks[0].volume).empty());
        for (i32 z = 0; z < cutWall.volume.sizeZ; ++z) {
            for (i32 y = 2; y < cutWall.volume.sizeY; ++y) {
                for (i32 x = 0; x < cutWall.volume.sizeX; ++x) {
                    CHECK(cutWall.volume.get(x, y, z) == 0U);
                }
            }
        }
    }
}

void testMainMenuUi() {
    using namespace voxel;

    MainMenuUi menu;
    CHECK(menu.isOpen());
    const MainMenuLayout layout = menu.computeLayout(1280, 720);

    CHECK(menu.onMouseDown(
              layout.playButtonRect.x + 10.0f,
              layout.playButtonRect.y + 10.0f,
              1280, 720) == MainMenuAction::Play);
    CHECK(menu.onMouseDown(
              layout.prefabButtonRect.x + 10.0f,
              layout.prefabButtonRect.y + 10.0f,
              1280, 720) == MainMenuAction::PrefabEditor);
    CHECK(menu.onMouseDown(
              layout.exitButtonRect.x + 10.0f,
              layout.exitButtonRect.y + 10.0f,
              1280, 720) == MainMenuAction::Exit);
    CHECK(menu.onMouseDown(10.0f, 10.0f, 1280, 720) == MainMenuAction::None);

    menu.onMouseMove(layout.prefabButtonRect.x + 10.0f, layout.prefabButtonRect.y + 10.0f, 1280, 720);
    CHECK(menu.hoveredButton() == 1);
    menu.onMouseMove(layout.exitButtonRect.x + 10.0f, layout.exitButtonRect.y + 10.0f, 1280, 720);
    CHECK(menu.hoveredButton() == 5);
    CHECK(menu.onMouseDown(layout.assetButtonRect.x+10,layout.assetButtonRect.y+10,1280,720)==MainMenuAction::AssetBrowser);
    CHECK(menu.onMouseDown(layout.animationButtonRect.x + 10, layout.animationButtonRect.y + 10, 1280, 720)
          == MainMenuAction::AnimationEditor);
    CHECK(menu.onMouseDown(layout.skinButtonRect.x+10,layout.skinButtonRect.y+10,1280,720)==MainMenuAction::SkinEditor);
    menu.setOpen(false);
    CHECK(!menu.isOpen());
    CHECK(menu.hoveredButton() == -1);
}

void testAssetBrowser() {
    using namespace voxel;
    AssetCatalog catalog;
    CHECK(catalog.profileFor(ToolType::Axe)==AssetProfile::Axe);
    CHECK(profileTarget(AssetProfile::None)==AnimationTarget::Count);
    AssetBrowser browser;
    browser.open(catalog);
    const auto layout=assetBrowserLayout(1280,720);
    const auto card=layout.card(2);
    static_cast<void>(browser.click(card.x+5,card.y+5,1280,720));
    CHECK(browser.selected()==2);
    const auto view=layout.button(3);
    static_cast<void>(browser.click(view.x+2,view.y+2,1280,720));
    CHECK(browser.fps());
    const auto profile=layout.button(8);
    static_cast<void>(browser.click(profile.x+2,profile.y+2,1280,720));
    CHECK(browser.catalog().binding(2).profile==AssetProfile::Chisel);
    CHECK(!browser.requestExit());
    CHECK(browser.requestExit());
    const std::filesystem::path path="voxel_asset_test/assets.catalog";
    CHECK(browser.catalog().save(path));
    CHECK(catalog.load(path));
    CHECK(catalog.profileFor(ToolType::Shovel)==AssetProfile::Chisel);
    browser.saved(true);
    CHECK(browser.requestExit());
    {
        std::ofstream bad(path,std::ios::trunc);
        bad << "VOXEL_ASSETS 1 999 0";
    }
    CHECK(!catalog.load(path));
    CHECK(catalog.profileFor(ToolType::Shovel)==AssetProfile::Chisel);
    std::error_code ec;
    std::filesystem::remove(path,ec);
    std::filesystem::remove(path.parent_path(),ec);
    AnimationEditor editor;
    editor.openTarget("voxel_asset_test",AnimationTarget::Chisel);
    CHECK(editor.target()==AnimationTarget::Chisel);
}

void testModelImport() {
    using namespace voxel;
    const std::filesystem::path dir="voxel_import_test";
    std::error_code ec;
    std::filesystem::create_directories(dir,ec);
    const auto obj=dir/"sample.obj";
    {
        std::ofstream out(obj);
        out << "v 0 0 0\nv 1 0 0\nv 1 1 0\nv 0 1 0\nf -4 -3 -2 -1\n";
    }
    auto model=importObj(obj);
    CHECK(model.has_value());
    if (model) {
        CHECK(model->vertices.size()==6);
        AssetCatalog catalog;
        CHECK(catalog.add(std::move(*model)));
        catalog.set(kAssetCount,{AssetType::Axe,AssetProfile::Pickaxe});
        CHECK(catalog.toggleReplacement(kAssetCount));
        ImportedModel extra=*catalog.model(kAssetCount);
        extra.name="Second";
        CHECK(catalog.add(std::move(extra)));
        CHECK(catalog.replacement(ToolType::Axe)==kAssetCount);
        CHECK(catalog.profileFor(ToolType::Axe)==AssetProfile::Pickaxe);
        const auto file=dir/"assets.catalog";
        CHECK(catalog.save(file));
        AssetCatalog loaded;
        CHECK(loaded.load(file));
        CHECK(loaded.replacement(ToolType::Axe)==kAssetCount);
        CHECK(loaded.model(kAssetCount) && loaded.model(kAssetCount)->vertices.size()==6);
        AssetBrowser browser;
        browser.open(loaded);
        const auto next=assetBrowserLayout(1280,720).button(12);
        static_cast<void>(browser.click(next.x+1,next.y+1,1280,720));
        CHECK(browser.page()==1);
        const auto prev=assetBrowserLayout(1280,720).button(11);
        static_cast<void>(browser.click(prev.x+1,prev.y+1,1280,720));
        const auto card=assetBrowserLayout(1280,720).card(5);
        static_cast<void>(browser.click(card.x+1,card.y+1,1280,720));
        CHECK(browser.usingInGame());
        std::filesystem::remove(file,ec);
    }
    {
        std::ofstream out(obj);
        out << "v 0 0 0\nf 1 2 3\n";
    }
    CHECK(!importObj(obj));
    std::filesystem::remove(obj,ec);
    std::filesystem::remove(dir,ec);
}

void testPlayerSkin() {
    using namespace voxel;
    PlayerSkin skin;
    constexpr SkinPixel red{240,20,10,255};
    skin.paint(2,1,4,3,7,red);
    CHECK(skin.composite(1,4,3,7)==red);
    CHECK(skin.atlas().size()==static_cast<std::size_t>(kSkinWidth*kSkinHeight));
    const std::filesystem::path path="voxel_skin_test/player.skin";
    CHECK(skin.save(path));
    PlayerSkin loaded;
    CHECK(loaded.load(path));
    CHECK(loaded.composite(1,4,3,7)==red);
    loaded.paint(2,1,4,3,7,{});
    CHECK(!(loaded.composite(1,4,3,7)==red));
    SkinEditor editor;
    editor.open(loaded);
    editor.toggleView();
    CHECK(editor.fps());
    std::error_code ec;
    std::filesystem::remove(path,ec);
    std::filesystem::remove(path.parent_path(),ec);
}

void testAnimationClips() {
    using namespace voxel;
    auto clip = makeAnimationClip(AnimationTarget::PlayerWalk);
    CHECK(clip.keys.size() >= 2);
    clip.keys = {{0, std::vector<JointPose>(animationRig(AnimationTarget::PlayerWalk).size())},
                 {24, std::vector<JointPose>(animationRig(AnimationTarget::PlayerWalk).size())}};
    clip.keys.front().joints[1].translation.x = 0;
    clip.keys.back().joints[1].translation.x = 2;
    const auto mid = sampleAnimation(clip, 12, false);
    CHECK(std::abs(mid[1].translation.x - 1) < 1e-4f);
    const auto matrices = evaluateRig(AnimationTarget::PlayerWalk, mid);
    CHECK(matrices.size() == animationRig(AnimationTarget::PlayerWalk).size());
    CHECK(!playerDetails().empty());
    for (const auto& detail : playerDetails()) CHECK(detail.node < matrices.size());
    const auto arms = firstPersonArms(clip.keys.front().joints);
    CHECK(arms.size() == matrices.size());
    const auto grip = toolGrip(arms);
    CHECK(std::isfinite(grip[3].x) && std::isfinite(grip[3].y) && std::isfinite(grip[3].z));
    const std::filesystem::path path = "voxel_animation_test/walk.anim";
    CHECK(saveAnimation(path, AnimationTarget::PlayerWalk, clip));
    const auto loaded = loadAnimation(path, AnimationTarget::PlayerWalk);
    CHECK(loaded.has_value());
    CHECK(!loadAnimation(path, AnimationTarget::PlayerIdle).has_value());
    if (loaded) CHECK(std::abs(sampleAnimation(*loaded, 12, false)[1].translation.x - 1) < 1e-4f);
    std::error_code ec;
    std::filesystem::remove(path, ec);
    std::filesystem::remove(path.parent_path(), ec);
}

void testAnimationEditor() {
    using namespace voxel;
    AnimationEditor editor;
    const std::filesystem::path dir="voxel_editor_test";
    editor.open(dir);
    editor.togglePerspective();
    CHECK(editor.firstPerson());
    CHECK(editor.jointCount() == 4);
    editor.togglePerspective();
    CHECK(!editor.firstPerson());
    const auto layout=animationEditorLayout(1280,720);
    const auto field=layout.field(0);
    editor.pointerDown(field.x+5,field.y+5,1,1280,720);
    CHECK(editor.editingNumber());
    editor.acceptNumber("1.5");
    CHECK(editor.dirty());
    CHECK(std::abs(editor.pose()[static_cast<std::size_t>(editor.joint())].translation.x-1.5f)<1e-4f);
    editor.save();
    CHECK(!editor.dirty());
    editor.addKey();
    editor.deleteKey();
    CHECK(!editor.requestExit());
    editor.load();
    editor.load();
    CHECK(!editor.dirty());
    editor.togglePlay();
    editor.tick(.1f);
    CHECK(editor.frame()>0);
    std::error_code ec;
    std::filesystem::remove(dir/"player_idle.anim",ec);
    std::filesystem::remove(dir,ec);
}

void testPrefabCalCenterSaveLoad() {
    using namespace voxel;

    std::unordered_map<BuildCellKey, BuildPieceData, BuildCellKeyHash> pieces;
    BuildPieceData floor{};
    floor.key = BuildCellKey{3, 2, -4, BuildPieceType::Floor, 0};
    floor.material = BuildMaterial::Stone;
    floor.worldCenter = buildPieceWorldCenter(floor.key);
    floor.yawRad = buildPieceYawRad(floor.key);
    floor.woodCost = 2;
    floor.volume = makeBuildPieceVolume(BuildPieceType::Floor);
    pieces.emplace(floor.key, floor);

    BuildPieceData wall{};
    wall.key = BuildCellKey{3, 2, -4, BuildPieceType::Wall, 0};
    wall.material = BuildMaterial::Dirt;
    wall.worldCenter = buildPieceWorldCenter(wall.key);
    wall.yawRad = buildPieceYawRad(wall.key);
    wall.woodCost = 2;
    wall.volume = makeBuildPieceVolume(BuildPieceType::Wall);
    pieces.emplace(wall.key, wall);

    PrefabData prefab{};
    glm::vec3 shift{0.0f};
    CHECK(buildAndCenterPrefab(pieces, "test_house", prefab, shift));
    CHECK(prefab.pieces.size() == 2U);
    // Centered horizontally around (0, 0) and bottom flush at y = 0
    CHECK(std::abs(prefab.boundsMin.y) < 1e-4f);
    CHECK(std::abs(prefab.boundsMin.x + prefab.boundsMax.x) < 1e-3f);
    CHECK(std::abs(prefab.boundsMin.z + prefab.boundsMax.z) < 1e-3f);
    CHECK(prefab.size().x >= 3.9f && prefab.size().y >= 3.2f);

    const std::filesystem::path tmpPath = "voxel_game_unit_test.prefab";
    CHECK(savePrefabToFile(tmpPath, prefab));
    const auto loaded = loadPrefabFromFile(tmpPath);
    CHECK(loaded.has_value());
    if (loaded) {
        CHECK(loaded->name == "test_house");
        CHECK(loaded->pieces.size() == 2U);
        CHECK(std::abs(loaded->size().x - prefab.size().x) < 1e-3f);
        CHECK(loaded->pieces[0].volume.solidCount == prefab.pieces[0].volume.solidCount);
        bool sawStoneFloor = false;
        bool sawDirtWall = false;
        for (const PrefabPieceRecord& rec : loaded->pieces) {
            if (rec.key.type == BuildPieceType::Floor && rec.material == BuildMaterial::Stone) {
                sawStoneFloor = true;
            }
            if (rec.key.type == BuildPieceType::Wall && rec.material == BuildMaterial::Dirt) {
                sawDirtWall = true;
            }
        }
        CHECK(sawStoneFloor);
        CHECK(sawDirtWall);
    }
    std::error_code ec;
    std::filesystem::remove(tmpPath, ec);
}

void testLoadingBarAndSuperflatTerrain() {
    using namespace voxel;

    const LoadingBarLayout emptyBar = computeLoadingBarLayout(1280, 720, -0.5f);
    const LoadingBarLayout halfBar = computeLoadingBarLayout(1280, 720, 0.5f);
    const LoadingBarLayout fullBar = computeLoadingBarLayout(1280, 720, 1.5f);
    CHECK(emptyBar.panelRect.w > emptyBar.trackRect.w);
    CHECK(emptyBar.fillRect.w == 0.0f);
    CHECK(halfBar.fillRect.w > 0.0f && halfBar.fillRect.w < fullBar.fillRect.w);
    CHECK(fullBar.fillRect.w > 380.0f && fullBar.fillRect.w <= fullBar.trackRect.w);

    TerrainConfig flatCfg{};
    flatCfg.preset = TerrainPreset::Superflat;
    flatCfg.flatHeight = 15.0f;
    flatCfg.waterLevel = 4;
    TerrainGenerator flatGen(flatCfg);

    const SurfaceSample sA = flatGen.sampleSurface(-256.5f, 412.25f);
    const SurfaceSample sB = flatGen.sampleSurface(819.75f, -120.5f);
    CHECK(sA.baseHeight == 15.0f);
    CHECK(sB.baseHeight == 15.0f);
    CHECK(sA.biome == BiomeId::Plains);
    CHECK(sB.overhangStrength == 0.0f);

    const auto colMeta = flatGen.generateColumn(ColumnCoord{3, -2});
    CHECK(colMeta->minSurfaceHeight == 15);
    CHECK(colMeta->maxSurfaceHeight == 15);
    CHECK(colMeta->slopeAt(8, 8) == 0.0f);

    const auto hm = generateHeightmapChunk(flatGen, ColumnCoord{-1, 2});
    CHECK(hm->minHeight() == 16.0f);
    CHECK(hm->maxHeight() == 16.0f);
    CHECK(hm->sampleLocalTriangleHeight(4.3f, 9.7f) == 16.0f);
}

void testDayNightStorageAndColonySystems() {
    using namespace voxel;

    // 1. Day/Night Cycle
    DayNightState clock{};
    clock.dayLengthSec = 100.0f;
    clock.setHour(23.0f);
    CHECK(clock.isNight());
    CHECK(clock.sunIntensity() < 0.25f);
    clock.advance(20.0f); // +4.8 hours -> Day 2, ~03:48
    CHECK(clock.dayNumber == 2U);
    clock.setHour(12.0f);
    CHECK(!clock.isNight());
    CHECK(clock.sunIntensity() > 0.9f);
    char clkBuf[32]{};
    clock.formatClock(clkBuf, sizeof(clkBuf));
    CHECK(std::string(clkBuf).find("DAY 2") == 0U);

    // 2. 9-Slot Storage Crate
    StorageCrate crate{};
    crate.maxStackPerSlot = 10;
    crate.worldPos = glm::vec3{5.0f, 16.0f, 5.0f};
    CHECK(crate.isEmpty());
    CHECK(crate.addItem(ResourceId::Wood, 25) == 25);
    CHECK(crate.totalCount() == 25);
    CHECK(crate.removeFromSlot(0U, 4) == 4);
    CHECK(crate.totalCount() == 21);
    CHECK(crate.addItem(ResourceId::Wood, 200) == 69); // 9 * 10 - 21 = 69 remaining capacity
    CHECK(crate.isFull());
    const auto hit = raycastStorageCrates(
        glm::vec3{5.0f, 16.4f, 0.0f},
        glm::vec3{0.0f, 0.0f, 1.0f},
        10.0f,
        {crate});
    CHECK(hit.has_value() && hit->crateId == crate.crateId);

    // 3. Colony Manager, Stats, Tree Reservation, Territory & Tier 2 Abstract Sim
    ColonyManager colony;
    colony.initializeVillage(glm::vec3{0.0f, 16.0f, 0.0f}, 28.0f, 1337);
    CHECK(colony.initialized());
    CHECK(colony.npcs().size() == 5U);
    CHECK(colony.crates().size() == 6U); // 1 stockpile + 5 home crates
    CHECK(colony.territory().contains(glm::vec3{10.0f, 16.0f, 10.0f}));
    CHECK(!colony.territory().contains(glm::vec3{40.0f, 16.0f, 0.0f}));

    // Verify 2 Lumberjacks never reserve the same tree
    std::vector<TreeCandidate> trees = {
        {101ULL, glm::vec3{5.0f, 16.0f, 5.0f}},
        {102ULL, glm::vec3{9.0f, 16.0f, 5.0f}},
    };
    ColonyTask t1{}, t2{};
    CHECK(colony.tryReserveTree(1U, glm::vec3{0.0f, 16.0f, 0.0f}, trees, t1));
    CHECK(colony.tryReserveTree(2U, glm::vec3{0.0f, 16.0f, 0.0f}, trees, t2));
    CHECK(t1.targetEntityKey != t2.targetEntityKey);

    // Tier 2 Abstract Simulation during day produces Wood without physics
    const i32 woodBefore = colony.totalResourceCount(ResourceId::Wood);
    for (int i = 0; i < 40; ++i) {
        colony.stepAbstractBackground(1.0f, false);
    }
    const NpcRecord* lj = colony.findNpc(1U);
    CHECK(lj != nullptr);
    const i32 woodAfter = colony.totalResourceCount(ResourceId::Wood) + (lj ? lj->inventory.totalCount() : 0);
    CHECK(woodAfter > woodBefore);

    // Night rests NPCs and recovers stamina
    colony.stepAbstractBackground(2.0f, true);
    CHECK(colony.findNpc(1U)->state == NpcAiState::Resting);

    // 4. ColonyUi & StorageUi pure-CPU layout / hit-testing
    ColonyUi cUi;
    cUi.setOpen(true);
    const ColonyPanelLayout cLayout = cUi.computeLayout(1280, 720, colony.npcs().size());
    CHECK(cUi.onMouseDown(
              cLayout.cycleRoleRect.x + 8.0f,
              cLayout.cycleRoleRect.y + 8.0f,
              1280, 720, colony).kind == ColonyUiActionKind::CycleRole);

    StorageUi sUi;
    sUi.open(colony.stockpileCrateId());
    const StoragePanelLayout sLayout = sUi.computeLayout(1280, 720);
    const StorageUiAction takeAct = sUi.onMouseDown(
        sLayout.slotRects[4].x + 10.0f,
        sLayout.slotRects[4].y + 10.0f,
        1280, 720);
    CHECK(takeAct.kind == StorageUiActionKind::TakeSlot && takeAct.slotIndex == 4U);

    const StorageUiAction depStone = sUi.onMouseDown(
        sLayout.depositResourceRects[1].x + 8.0f,
        sLayout.depositResourceRects[1].y + 8.0f,
        1280, 720);
    CHECK(depStone.kind == StorageUiActionKind::DepositResource && depStone.resource == ResourceId::Stone);

    const StorageUiAction depAll = sUi.onMouseDown(
        sLayout.depositAllRect.x + 12.0f,
        sLayout.depositAllRect.y + 8.0f,
        1280, 720);
    CHECK(depAll.kind == StorageUiActionKind::DepositAll);
    sUi.onMouseMove(sLayout.depositAllRect.x + 12.0f, sLayout.depositAllRect.y + 8.0f, 1280, 720);
    CHECK(sUi.hoveredDepositAll());
}

void testBuildWheelAndToolMaterials() {
    using namespace voxel;

    PlayerMaterials mats{};
    mats.add(ResourceId::Wood, 5);
    mats.add(ResourceId::Stone, 3);
    mats.add(ResourceId::Dirt, 4);
    CHECK(mats.has(ResourceId::Wood, 5));
    CHECK(!mats.consume(ResourceId::Stone, 4)); // Insufficient -> unchanged
    CHECK(mats.get(ResourceId::Stone) == 3);
    CHECK(mats.consume(ResourceId::Stone, 2));
    CHECK(mats.get(ResourceId::Stone) == 1);

    CHECK(blockToResource(BlockId::Stone) == ResourceId::Stone);
    CHECK(blockToResource(BlockId::DeepStone) == ResourceId::Stone);
    CHECK(blockToResource(BlockId::Dirt) == ResourceId::Dirt);
    CHECK(blockToResource(BlockId::Grass) == ResourceId::Dirt);
    CHECK(blockToResource(BlockId::OreIron) == ResourceId::IronOre);
    CHECK(toolTreeDamage(ToolType::Axe) > toolTreeDamage(ToolType::Pickaxe));
    CHECK(buildMaterialToResource(BuildMaterial::Dirt) == ResourceId::Dirt);

    BuildWheelUi wheel;
    wheel.open(BuildPieceType::Floor, BuildMaterial::Wood);
    const BuildWheelLayout wl = wheel.computeLayout(1280, 720);
    wheel.onMouseMove(wl.centerX + 100.0f, wl.centerY, 1280, 720);
    CHECK(wheel.selectedType() == BuildPieceType::Wall);
    wheel.onMouseMove(wl.centerX, wl.centerY + 90.0f, 1280, 720);
    CHECK(wheel.selectedType() == BuildPieceType::Ramp);
    wheel.onMouseMove(wl.centerX - 100.0f, wl.centerY, 1280, 720);
    CHECK(wheel.selectedType() == BuildPieceType::Roof);
    wheel.onMouseMove(wl.materialRects[1].x + 10.0f, wl.materialRects[1].y + 10.0f, 1280, 720);
    CHECK(wheel.selectedMaterial() == BuildMaterial::Stone);
    wheel.cycleMaterial(1);
    CHECK(wheel.selectedMaterial() == BuildMaterial::Dirt);

    CraftUi bagUi;
    bagUi.setOpen(true);
    const UiRect bagClose = CraftUi::computeResourcesCloseRect(1280, 720);
    bagUi.onResourcesMouseMove(bagClose.x + 4.0f, bagClose.y + 4.0f, 1280, 720);
    CHECK(bagUi.hoveredClose());
    CHECK(bagUi.onResourcesCloseDown(bagClose.x + 4.0f, bagClose.y + 4.0f, 1280, 720));
    bagUi.onResourcesMouseMove(10.0f, 10.0f, 1280, 720);
    CHECK(!bagUi.hoveredClose());
}

} // namespace

int main() {
    testChunkUniformAndCompaction();
    testWorldCoordFloorDiv();
    testTerraformDepthLimits();
    testSurfaceOnlyOverworldAndMineLayer();
    testTreePlacementAndRaycast();
    testDynamicTreeGrowthAndBranching();
    testNoPartialBlockSlabs();
    testRpgRegionMeta();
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
    testRealisticMountains();
    testWorldGenUiSlidersAndActions();
    testSmoothTerrainMeshingAndWalking();
    testValheimHeightmapSystem();
    testSplineRiverAndDynamicWater();
    testFortniteBuildSystem();
    testMainMenuUi();
    testAnimationClips();
    testAnimationEditor();
    testPlayerSkin();
    testAssetBrowser();
    testModelImport();
    testPrefabCalCenterSaveLoad();
    testLoadingBarAndSuperflatTerrain();
    testDayNightStorageAndColonySystems();
    testBuildWheelAndToolMaterials();

    if (gFailures > 0) {
        std::fprintf(stderr, "Tests FAILED: %d assertion(s) failed.\n", gFailures);
        return 1;
    }

    std::printf("All voxel_world_systems unit tests PASSED.\n");
    return 0;
}
