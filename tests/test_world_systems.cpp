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
#include "world/MeshSlicer.hpp"
#include "world/AnimationSystem.hpp"
#include "world/BbModelSystem.hpp"
#include "world/ClayFormingSystem.hpp"
#include "world/KilnSystem.hpp"
#include "world/VoxelWaterSim.hpp"
#include "world/PlanetFrame.hpp"
#include "world/EarthDemLoader.hpp"
#include "world/Etopo15sTileStore.hpp"
#include "world/CubeSpherePlanet.hpp"
#include "world/PlanetSurfacePatch.hpp"
#include "world/VoronoiFracture.hpp"
#include "world/ColonySystem.hpp"
#include "world/DayNightCycle.hpp"
#include "world/PrefabSystem.hpp"
#include "world/StorageSystem.hpp"
#include "world/ToolSystem.hpp"
#include "world/Chunk.hpp"
#include "world/ChunkMesher.hpp"
#include "world/ChunkSurfaceNets.hpp"
#include "world/ChunkWorkerPool.hpp"
#include "world/HeightmapChunk.hpp"
#include "world/HeightmapMesher.hpp"
#include "world/CarveVolume.hpp"
#include "world/CaveWaterSystem.hpp"
#include "world/VoxelSurfaceMesher.hpp"
#include "world/FelledLogSystem.hpp"
#include "world/InventorySystem.hpp"
#include "world/MineDualHeightmap.hpp"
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
#include "world/WaterwheelSystem.hpp"
#include "world/WeatherSystem.hpp"
#include "core/WaterwheelUi.hpp"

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
    CHECK(limitExcavation(-kSoilDigDepth - 1.0f, -kSoilDigDepth + 0.1f, kSoilDigDepth) == -kSoilDigDepth);
    CHECK(limitExcavation(-kMaxDigDepth - 1.0f, -kMaxDigDepth, kSoilDigDepth) == -kMaxDigDepth);
    CHECK(limitExcavation(-kMaxDigDepth - 1.0f, -kMaxDigDepth, kMaxDigDepth) == -kMaxDigDepth);
    CHECK(soilTransferAmount(10.0f, 10.0f, 7.0f, 7.0f) == 0.0f);
    CHECK(soilTransferAmount(10.0f, 10.0f, 6.0f, 10.0f) > 0.0f);
    CHECK(soilTransferAmount(10.0f - kSoilDigDepth, 10.0f, 0.0f, 10.0f) == 0.0f);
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
    // Full 3D Voxel Overworld now bakes ocean/lake water directly into chunks with waterMass=255.
    CHECK(generatedVoxelWater);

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
        CHECK(treesA[0].species == treesB[0].species);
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

void testChunkSurfaceNets() {
    using namespace voxel;

    // 1. Flat terrain surface: Stone below y=8, Air above -> one smooth sheet at y≈8.
    auto chunk = std::make_shared<Chunk>(ChunkCoord{0, 0, 0}, BlockId::Air);
    for (i32 y = 0; y < 8; ++y) {
        for (i32 z = 0; z < kChunkSize; ++z) {
            for (i32 x = 0; x < kChunkSize; ++x) {
                chunk->set(x, y, z, BlockId::Stone);
            }
        }
    }
    ChunkNeighborhood nb;
    nb.setNeighbor(0, 0, 0, chunk);
    const TerrainMeshData mesh = buildChunkSurfaceNets(nb);
    CHECK(!mesh.vertices.empty());
    CHECK(!mesh.indices.empty());
    // The flat top surface must reach exactly y=8; side/bottom faces (exposed by
    // the absent neighbor chunks) sit lower and are expected.
    f32 maxY = -1e9f;
    for (const TerrainVertex& v : mesh.vertices) {
        CHECK(std::isfinite(v.position.x));
        CHECK(std::isfinite(v.normal.y));
        CHECK(v.position.y <= 8.0f + 1e-3f);
        maxY = std::max(maxY, v.position.y);
    }
    CHECK(std::abs(maxY - 8.0f) < 1e-3f);

    // Top-surface vertices must face outward (+Y, toward air) — guards the quad winding.
    i32 topCount = 0;
    for (const TerrainVertex& v : mesh.vertices) {
        if (std::abs(v.position.y - 8.0f) < 1e-3f) {
            CHECK(v.normal.y > 0.5f);
            ++topCount;
        }
    }
    CHECK(topCount > 0);

    // 2. Determinism: identical input rebuilds the identical vertex/index counts.
    const TerrainMeshData again = buildChunkSurfaceNets(nb);
    CHECK(again.vertices.size() == mesh.vertices.size());
    CHECK(again.indices.size() == mesh.indices.size());

    // 3. Fully Air chunk -> empty mesh.
    auto air = std::make_shared<Chunk>(ChunkCoord{0, 0, 0}, BlockId::Air);
    ChunkNeighborhood airNb;
    airNb.setNeighbor(0, 0, 0, air);
    CHECK(buildChunkSurfaceNets(airNb).empty());
}

void testToolDiggingHardness() {
    using namespace voxel;

    // Shovel digs soil but cannot dig rock.
    CHECK(toolCarveAmount(ToolType::Shovel, BlockId::Dirt) > 0U);
    CHECK(toolCarveAmount(ToolType::Shovel, BlockId::Grass) > 0U);
    CHECK(toolCarveAmount(ToolType::Shovel, BlockId::Stone) == 0U);
    CHECK(toolCarveAmount(ToolType::Shovel, BlockId::DeepStone) == 0U);

    // Pickaxe digs rock strongly and soil weakly.
    CHECK(toolCarveAmount(ToolType::Pickaxe, BlockId::Stone) > toolCarveAmount(ToolType::Pickaxe, BlockId::Dirt));
    CHECK(toolCarveAmount(ToolType::Pickaxe, BlockId::Dirt) > 0U);
    CHECK(toolCarveAmount(ToolType::Pickaxe, BlockId::OreIron) > 0U);

    // Bedrock is unbreakable by any tool.
    CHECK(toolCarveAmount(ToolType::Pickaxe, BlockId::Bedrock) == 0U);
    CHECK(toolCarveAmount(ToolType::Shovel, BlockId::Bedrock) == 0U);

    // Chunk carve storage: set/get, clone isolation, compact clears all-zero.
    auto chunk = std::make_shared<Chunk>(ChunkCoord{0, 0, 0}, BlockId::Stone);
    chunk->setCarve(1, 2, 3, 120U);
    CHECK(chunk->getCarve(1, 2, 3) == 120U);
    CHECK(chunk->getCarve(4, 5, 6) == 0U);

    auto cloned = chunk->clone();
    CHECK(cloned->getCarve(1, 2, 3) == 120U);
    cloned->setCarve(1, 2, 3, 200U);
    CHECK(chunk->getCarve(1, 2, 3) == 120U); // original unchanged

    cloned->setCarve(1, 2, 3, 0U);
    cloned->compact();
    CHECK(!cloned->hasCarveStorage());
}

void testSurfaceNetsPhysics() {
    using namespace voxel;

    // Flat ground at y=8: player falls and settles on top.
    auto ground = [](f32 /*wx*/, f32 wy, f32 /*wz*/) noexcept -> f32 {
        return (wy < 8.0f) ? 1.0f : 0.0f;
    };
    PlayerBody body{};
    body.position = glm::vec3{0.5f, 12.0f, 0.5f};
    MoveInput idle{};
    for (int i = 0; i < 120; ++i) {
        stepPlayerPhysicsSurfaceNets(body, idle, 1.0f / 60.0f, ground);
    }
    CHECK(body.onGround);
    CHECK(std::abs(body.position.y - 8.0f) < 0.5f);

    // Vertical wall at x>=4: player walking +X is blocked before the wall.
    auto wall = [](f32 wx, f32 wy, f32 /*wz*/) noexcept -> f32 {
        if (wx >= 4.0f) {
            return 1.0f;
        }
        return (wy < 8.0f) ? 1.0f : 0.0f;
    };
    PlayerBody w{};
    w.position = glm::vec3{1.0f, 8.0f, 0.5f};
    w.onGround = true;
    MoveInput right{};
    right.wishHorizontal = glm::vec3{1.0f, 0.0f, 0.0f};
    for (int i = 0; i < 180; ++i) {
        stepPlayerPhysicsSurfaceNets(w, right, 1.0f / 60.0f, wall);
    }
    CHECK(w.position.x > 1.5f);
    CHECK(w.position.x < 3.9f);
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
    // Continental climate scale spreads snow peaks wider across the world
    if (!sawSnowOrIcePeak) {
        for (i32 wz = -2400; wz <= 2400 && !sawSnowOrIcePeak; wz += 64) {
            for (i32 wx = -2400; wx <= 2400; wx += 64) {
                f32 h = 0.0f;
                f32 slope = 0.0f;
                const BlockId top = gen->sampleSurfaceBlock(
                    static_cast<f32>(wx), static_cast<f32>(wz), h, slope);
                if (top == BlockId::Snow || top == BlockId::Ice) {
                    sawSnowOrIcePeak = true;
                    break;
                }
            }
        }
    }
    CHECK(sawSnowOrIcePeak);

    // Starter spawn must land in a warm, build-friendly biome above sea level
    i32 sx = 0, sz = 0;
    gen->findStarterSpawnXZ(sx, sz);
    const SurfaceSample sp = gen->sampleSurface(static_cast<f32>(sx), static_cast<f32>(sz));
    CHECK(sp.baseHeight >= static_cast<f32>(cfg.waterLevel + 3));
    CHECK(sp.biome == BiomeId::Plains || sp.biome == BiomeId::Forest ||
          sp.biome == BiomeId::BirchGrove || sp.biome == BiomeId::AutumnForest);

    // Silver ore must NEVER appear in lowland Desert/Plains
    CHECK(gen->sampleOreVein(10.0f, 12.0f, 10.0f, 15.0f, BiomeId::Desert).ore != ResourceId::SilverOre);
    CHECK(gen->sampleOreVein(10.0f, 12.0f, 10.0f, 15.0f, BiomeId::Plains).ore != ResourceId::SilverOre);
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
    CHECK(std::abs(ui.draft().mountainScale - 0.78f) < 1e-4f);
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

    const BuildCellKey basePillar{0, 0, 0, BuildPieceType::Pillar, 0};
    const BuildCellKey baseFloor{0, 0, 0, BuildPieceType::Floor, 0};
    const BuildCellKey wall1{0, 0, 0, BuildPieceType::Wall, 0};
    const BuildCellKey upperFloor{0, 1, 0, BuildPieceType::Floor, 0};
    const BuildCellKey farFloor{5, 2, 5, BuildPieceType::Floor, 0}; // Floating island

    insertPiece(basePillar);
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

    // Remove the ground pillar, wall & base floor -> upperFloor must collapse too!
    pieces.erase(basePillar);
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

    // 6. Strict Valheim rule: bare Floors on empty terrain are REJECTED; Pillars are ACCEPTED!
    for (f32 flatY : {0.0f, 13.0f, 13.2f, 14.5f, 18.7f}) {
        auto customTerrain = [flatY](f32, f32) noexcept -> std::optional<f32> { return flatY; };
        const std::unordered_map<BuildCellKey, BuildPieceData, BuildCellKeyHash> empty;
        const BuildPlacementPreview bareFloor = computeBuildPlacement(
            glm::vec3{2.0f, flatY + 1.6f, 2.0f},
            glm::normalize(glm::vec3{0.0f, -0.5f, 1.0f}),
            14.0f,
            BuildPieceType::Floor,
            0,
            customTerrain,
            empty);
        CHECK(!bareFloor.hasSupport);
        CHECK(!bareFloor.valid);

        const BuildPlacementPreview pillar = computeBuildPlacement(
            glm::vec3{2.0f, flatY + 1.6f, 2.0f},
            glm::normalize(glm::vec3{0.0f, -0.5f, 1.0f}),
            14.0f,
            BuildPieceType::Pillar,
            0,
            customTerrain,
            empty);
        CHECK(pillar.hasSupport);
        CHECK(pillar.valid);
        CHECK(pillar.piece.stability >= 0.99f);
    }

    // 7. Edge-aware piece snapping (with a supporting corner Pillar so strict Valheim passes!):
    {
        std::unordered_map<BuildCellKey, BuildPieceData, BuildCellKeyHash> wallMap;
        BuildPieceData p0{};
        p0.key = BuildCellKey{0, 0, 0, BuildPieceType::Pillar, 0};
        p0.worldCenter = buildPieceWorldCenter(p0.key);
        p0.yawRad = buildPieceYawRad(p0.key);
        p0.woodCost = 1;
        wallMap.emplace(p0.key, p0);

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

    //    - Aiming at edge of a Floor (anchored by a corner Pillar) chains Floors or snaps a Wall
    {
        std::unordered_map<BuildCellKey, BuildPieceData, BuildCellKeyHash> floorMap;
        BuildPieceData p0{};
        p0.key = BuildCellKey{0, 0, 0, BuildPieceType::Pillar, 0};
        p0.worldCenter = buildPieceWorldCenter(p0.key);
        p0.yawRad = buildPieceYawRad(p0.key);
        p0.woodCost = 1;
        floorMap.emplace(p0.key, p0);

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
    wheel.onMouseMove(wl.pieceRects[4].x + 10.0f, wl.pieceRects[4].y + 10.0f, 1280, 720);
    CHECK(wheel.selectedType() == BuildPieceType::Pillar);
    wheel.onMouseMove(wl.pieceRects[1].x + 10.0f, wl.pieceRects[1].y + 10.0f, 1280, 720);
    CHECK(wheel.selectedType() == BuildPieceType::Wall);
    wheel.onMouseMove(wl.pieceRects[2].x + 10.0f, wl.pieceRects[2].y + 10.0f, 1280, 720);
    CHECK(wheel.selectedType() == BuildPieceType::Ramp);
    wheel.onMouseMove(wl.pieceRects[3].x + 10.0f, wl.pieceRects[3].y + 10.0f, 1280, 720);
    CHECK(wheel.selectedType() == BuildPieceType::Roof);
    wheel.onMouseMove(wl.pieceRects[5].x + 10.0f, wl.pieceRects[5].y + 10.0f, 1280, 720);
    CHECK(wheel.selectedType() == BuildPieceType::DoorWall);
    wheel.onMouseMove(wl.pieceRects[6].x + 10.0f, wl.pieceRects[6].y + 10.0f, 1280, 720);
    CHECK(wheel.selectedType() == BuildPieceType::WindowWall);
    {
        // DoorWall has open walk-through center cutout; WindowWall has open eye-height cutout
        const BuildVoxelVolume doorVol = makeBuildPieceVolume(BuildPieceType::DoorWall);
        const BuildVoxelVolume winVol = makeBuildPieceVolume(BuildPieceType::WindowWall);
        CHECK(doorVol.get(16, 4, 0) == 0U);  // Open doorway center
        CHECK(doorVol.get(4, 4, 0) != 0U);   // Solid side wall
        CHECK(winVol.get(16, 12, 0) == 0U);  // Open window glass area
        CHECK(winVol.get(16, 4, 0) != 0U);   // Solid sill below window
    }
    wheel.onMouseMove(wl.materialRects[1].x + 10.0f, wl.materialRects[1].y + 10.0f, 1280, 720);
    CHECK(wheel.selectedMaterial() == BuildMaterial::Stone);
    wheel.cycleMaterial(1);
    CHECK(wheel.selectedMaterial() == BuildMaterial::Dirt);

    CraftUi bagUi;
    PlayerInventory bagInv;
    bagUi.setOpen(true);
    const InventoryCraftLayout bagLayout = bagUi.computeInventoryLayout(1280, 720, bagInv);
    const UiRect bagClose = bagLayout.closeButtonRect;
    bagUi.onInventoryMouseMove(bagClose.x + 4.0f, bagClose.y + 4.0f, 1280, 720, bagInv);
    CHECK(bagUi.hoveredClose());
    CHECK(bagUi.onInventoryMouseDown(bagClose.x + 4.0f, bagClose.y + 4.0f, 1280, 720, bagInv).kind ==
          InventoryUiActionKind::Close);
    bagUi.onInventoryMouseMove(10.0f, 10.0f, 1280, 720, bagInv);
    CHECK(!bagUi.hoveredClose());
}

void testWaterFlowExtractionAndShallowSafety() {
    using namespace voxel;
    constexpr i32 W = 7;
    constexpr i32 H = 3;
    std::vector<TerrainVertexSample> grid(static_cast<std::size_t>(W * H));
    for (i32 z = 0; z < H; ++z) {
        for (i32 x = 0; x < W; ++x) {
            auto& s = grid[static_cast<std::size_t>(x + z * W)];
            s.height = 10.0f - static_cast<f32>(x) * 0.25f;
            s.waterDepth = (x == 0) ? 0.50f : 0.02f; // Thin film downstream
            s.moisture = 0.25f;
        }
    }

    PipeWaterParams params{};
    for (int t = 0; t < 20; ++t) {
        static_cast<void>(stepPipeWaterGrid(grid, W, H, 0.05f, 0.0f, params));
    }

    bool sawPositiveX = false;
    for (const auto& s : grid) {
        CHECK(std::isfinite(s.flowDischarge.x) && std::isfinite(s.flowDischarge.y));
        CHECK(std::isfinite(s.flowVel.x) && std::isfinite(s.flowVel.y));
        const f32 speed = glm::length(s.flowVel);
        CHECK(speed <= params.maxFlowSpeed + 1e-4f);
        if (s.flowDischarge.x > 0.01f) {
            sawPositiveX = true;
        }
    }
    CHECK(sawPositiveX);
}

void testWaterwheelTorqueInertiaStallAndOffload() {
    using namespace voxel;
    WaterwheelParams params{};
    WaterwheelState wheel{};
    wheel.wheelId = 1U;
    wheel.yawRad = 1.57079633f; // Facing +X

    // Dry check: depth < hMin produces zero torque
    WaterwheelFlowInput dryIn{};
    dryIn.inActiveWindow = true;
    dryIn.waterDepth = 0.10f;
    dryIn.dischargeXZ = glm::vec2{2.0f, 0.0f};
    dryIn.surfaceUp = 5.0f;
    dryIn.surfaceDown = 5.0f;
    stepWaterwheel(wheel, dryIn, 0.05f, params);
    CHECK(wheel.submerged == WheelSubmergedState::Dry);
    CHECK(std::fabs(wheel.rawTorque) < 1e-5f);

    // Partial/Full flat flow
    WaterwheelFlowInput flatIn{};
    flatIn.inActiveWindow = true;
    flatIn.waterDepth = 0.90f;
    flatIn.dischargeXZ = glm::vec2{0.8f, 0.0f};
    flatIn.surfaceUp = 5.0f;
    flatIn.surfaceDown = 5.0f;
    for (int t = 0; t < 40; ++t) {
        stepWaterwheel(wheel, flatIn, 0.05f, params);
    }
    CHECK(wheel.submerged == WheelSubmergedState::Full);
    const f32 flatTorque = wheel.rawTorque;
    CHECK(flatTorque > 10.0f);
    CHECK(wheel.omega > 0.2f);

    // Head-drop boost must exceed flat torque
    WaterwheelFlowInput dropIn = flatIn;
    dropIn.surfaceUp = 6.2f;
    dropIn.surfaceDown = 5.0f;
    stepWaterwheel(wheel, dropIn, 0.05f, params);
    CHECK(wheel.rawTorque > flatTorque);

    // Overload stall deadband: load = 75 > hydraulic torque should stop cleanly at 0 (no reversal)
    wheel.loadTorque = 75.0f;
    WaterwheelFlowInput mildIn = flatIn;
    mildIn.dischargeXZ = glm::vec2{0.5f, 0.0f};
    for (int t = 0; t < 160; ++t) {
        stepWaterwheel(wheel, mildIn, 0.05f, params);
    }
    CHECK(wheel.omega == 0.0f);

    // Cold offload preserves cachedTorque & triggers warm-up on reload
    wheel.loadTorque = 0.0f;
    for (int t = 0; t < 40; ++t) {
        stepWaterwheel(wheel, flatIn, 0.05f, params);
    }
    const f32 savedTorque = wheel.cachedTorque;
    CHECK(savedTorque > 5.0f);

    WaterwheelFlowInput offIn{};
    offIn.inActiveWindow = false;
    offIn.springActive = true;
    stepWaterwheel(wheel, offIn, 0.05f, params);
    CHECK(wheel.offloaded);
    CHECK(std::fabs(wheel.cachedTorque - savedTorque) < 1e-4f);

    stepWaterwheel(wheel, flatIn, 0.05f, params);
    CHECK(!wheel.offloaded);
    CHECK(wheel.warmupTicksRemaining == params.warmupTicks - 1);
    for (int t = 0; t < params.warmupTicks; ++t) {
        stepWaterwheel(wheel, flatIn, 0.05f, params);
    }
    CHECK(wheel.warmupTicksRemaining == 0);
}

void testRainSoilMoistureAndRunoff() {
    using namespace voxel;
    CHECK(biomeRainFactor(BiomeId::Desert) < biomeRainFactor(BiomeId::Forest));

    constexpr i32 W = 5;
    constexpr i32 H = 5;
    auto makeGrid = [&]() {
        std::vector<TerrainVertexSample> g(static_cast<std::size_t>(W * H));
        for (auto& s : g) {
            s.height = 10.0f;
            s.waterDepth = 0.0f;
            s.moisture = 0.1f;
            s.biome = BiomeId::Forest;
        }
        return g;
    };

    PipeWaterParams params{};
    // Light rain infiltrates soil without flooding
    {
        auto g = makeGrid();
        RainStepInput rain{};
        rain.rainRateMps = 0.015f; // Below soilSeepageRate (0.025)
        for (int t = 0; t < 40; ++t) {
            static_cast<void>(stepPipeWaterGrid(g, W, H, 0.05f, 0.0f, params, nullptr, &rain));
        }
        CHECK(g[12].moisture > 0.105f);
        CHECK(g[12].waterDepth == 0.0f);
    }

    // Heavy storm saturates soil to 1.0 then generates runoff; shelter = 1.0 stays dry
    {
        auto g = makeGrid();
        for (auto& s : g) {
            s.moisture = 0.90f;
        }
        std::vector<f32> shelter(static_cast<std::size_t>(W * H), 0.0f);
        shelter[12] = 1.0f; // Center cell under roof
        RainStepInput rain{};
        rain.rainRateMps = 0.08f;
        rain.shelter = &shelter;
        rain.drainOpenBorders = true;
        for (int t = 0; t < 260; ++t) {
            static_cast<void>(stepPipeWaterGrid(g, W, H, 0.05f, 0.0f, params, nullptr, &rain));
        }
        CHECK(g[0].waterDepth <= params.maxDepth + 1e-4f);
        CHECK(g[0].moisture >= 0.99f);
        CHECK(g[12].moisture < g[0].moisture);
    }

    // Asymmetric drying: soil stays moist after shallow puddles evaporate
    {
        auto g = makeGrid();
        g[12].moisture = 0.85f;
        g[12].waterDepth = 0.08f;
        RainStepInput dry{};
        dry.rainRateMps = 0.0f;
        for (int t = 0; t < 260; ++t) {
            static_cast<void>(stepPipeWaterGrid(g, W, H, 0.05f, 0.0f, params, nullptr, &dry));
        }
        CHECK(g[12].waterDepth < 0.01f);
        CHECK(g[12].moisture > 0.70f);
    }

    // /weather command parsing
    ChatSystem chat;
    std::string lastMode;
    CommandCallbacks cb{};
    cb.setWeather = [&](std::string_view m) {
        if (m == "clear" || m == "light" || m == "storm" || m == "auto") {
            lastMode = std::string(m);
            return true;
        }
        return false;
    };
    chat.executeLine("/weather storm", 1.0, cb);
    CHECK(lastMode == "storm");
}

void testMineDualHeightmapSystem() {
    using namespace voxel;
    const auto c0 = generateMineDualHeightmapChunk(ColumnCoord{0, 0}, 1337, 1);
    const auto c1 = generateMineDualHeightmapChunk(ColumnCoord{1, 0}, 1337, 1);
    CHECK(c0 != nullptr && c1 != nullptr);

    // Seamless border continuity between adjacent chunks (x=16 matches x=0)
    for (i32 lz = 0; lz < kTerrainSamplesPerSide; ++lz) {
        CHECK(std::fabs(c0->at(kChunkSize, lz).floorY - c1->at(0, lz).floorY) < 1e-4f);
        CHECK(std::fabs(c0->at(kChunkSize, lz).ceilingY - c1->at(0, lz).ceilingY) < 1e-4f);
    }

    // Carve an open shaft landing pocket in c0 and verify dual floor+ceiling normals
    c0->at(8, 8).ceilingY = c0->at(8, 8).floorY + 5.0f;
    c0->at(8, 8).wallHp = 0U;
    const TerrainMeshData mesh = buildMineDualHeightmapMesh(*c0);
    CHECK(!mesh.vertices.empty());
    CHECK(!mesh.indices.empty());
    bool sawUp = false;
    bool sawDown = false;
    for (const auto& v : mesh.vertices) {
        if (v.normal.y > 0.5f) sawUp = true;
        if (v.normal.y < -0.5f) sawDown = true;
    }
    CHECK(sawUp && sawDown);

    // Natural hidden cave pockets & ore veins exist across Layer 1
    i32 naturalOpen = 0;
    i32 oreCells = 0;
    for (i32 cz = -2; cz <= 2; ++cz) {
        for (i32 cx = -2; cx <= 2; ++cx) {
            const auto ch = generateMineDualHeightmapChunk(ColumnCoord{cx, cz}, 1337, 1);
            for (i32 lz = 0; lz < kChunkSize; ++lz) {
                for (i32 lx = 0; lx < kChunkSize; ++lx) {
                    const DualHeightCell& cell = ch->at(lx, lz);
                    if (!cell.isSolid()) ++naturalOpen;
                    if (cell.oreType > 0U) ++oreCells;
                }
            }
        }
    }
    CHECK(naturalOpen > 50);
    CHECK(oreCells > 20);

    // Depth-based floor biomes & escalating wall hardness (uniform across each floor)
    CHECK(mineBiomeForFloor(1) == MineBiome::DirtCavern);
    CHECK(mineBiomeForFloor(2) == MineBiome::ClayRuins);
    CHECK(mineBiomeForFloor(3) == MineBiome::CrystalCavern);
    CHECK(mineBiomeForFloor(4) == MineBiome::DeepBasalt);
    CHECK(mineBiomeBaseWallHp(MineBiome::DirtCavern) < mineBiomeBaseWallHp(MineBiome::ClayRuins));
    CHECK(mineBiomeBaseWallHp(MineBiome::ClayRuins) < mineBiomeBaseWallHp(MineBiome::CrystalCavern));
    CHECK(mineBiomeBaseWallHp(MineBiome::CrystalCavern) < mineBiomeBaseWallHp(MineBiome::DeepBasalt));

    // Floor 1 is uniform DirtCavern everywhere with ~78% solid carvable walls + hidden cave pockets
    const auto farChunk = generateMineDualHeightmapChunk(ColumnCoord{10, 10}, 424242, 1);
    i32 solidWalls = 0;
    for (i32 lz = 0; lz < kTerrainSamplesPerSide; ++lz) {
        for (i32 lx = 0; lx < kTerrainSamplesPerSide; ++lx) {
            const DualHeightCell& cell = farChunk->at(lx, lz);
            CHECK(cell.biome == static_cast<u8>(MineBiome::DirtCavern));
            if (cell.isSolid() && cell.wallHp > 0U) {
                ++solidWalls;
            }
        }
    }
    CHECK(solidWalls > 120);

    // Torch hotbar slot & craft cost
    CHECK(toolForHotbarSlot(7U) == ToolType::Torch);
    CHECK(CraftUi::kTorchWoodCost == 1);
    CHECK(CraftUi::kTorchCraftYield == 4);
}

void testInventoryGridAndTerrariaCraft() {
    using namespace voxel;

    PlayerInventory inv;
    CHECK(inv.slots().size() == 32U);
    CHECK(inv.addItem(InventoryItemId::Wood, 10) == 10);
    CHECK(inv.addItem(InventoryItemId::Stone, 16) == 16);
    CHECK(inv.countOf(InventoryItemId::Wood) == 10);
    CHECK(inv.slot(0U).item == InventoryItemId::Wood);
    CHECK(inv.slot(1U).item == InventoryItemId::Stone);

    // Click-to-pick, move to empty slot, and swap
    InventorySlot cursor{};
    inv.clickSlot(0U, cursor);
    CHECK(inv.slot(0U).empty());
    CHECK(cursor.item == InventoryItemId::Wood && cursor.count == 10);
    inv.clickSlot(5U, cursor);
    CHECK(cursor.empty());
    CHECK(inv.slot(5U).item == InventoryItemId::Wood && inv.slot(5U).count == 10);

    // Terraria-style recipe catalog crafting (Torch x4 from 1 Wood, Mine Shaft from 8 Stone)
    const auto& recipes = defaultCraftRecipes();
    CHECK(recipes.size() >= 4U);
    CHECK(canCraftRecipe(recipes[0], inv)); // Torch x4 (1 Wood)
    CHECK(executeCraftRecipe(recipes[0], inv));
    CHECK(inv.countOf(InventoryItemId::Wood) == 9);
    CHECK(inv.countOf(InventoryItemId::Torch) == 4);

    CHECK(canCraftRecipe(recipes[1], inv)); // Mine Shaft (8 Stone)
    CHECK(executeCraftRecipe(recipes[1], inv));
    CHECK(inv.countOf(InventoryItemId::Stone) == 8);
    CHECK(inv.countOf(InventoryItemId::MineShaft) == 1);

    // CraftUi 8x4 Grid + Terraria Crafting List hit-testing
    CraftUi ui;
    ui.setOpen(true);
    const InventoryCraftLayout layout = ui.computeInventoryLayout(1280, 720, inv);
    CHECK(layout.gridSlotRects.size() == 32U);
    CHECK(!layout.visibleRows.empty());
    CHECK(layout.canCraftSelected);

    const InventoryUiAction slotAct = ui.onInventoryMouseDown(
        layout.gridSlotRects[5U].x + 8.0f, layout.gridSlotRects[5U].y + 8.0f, 1280, 720, inv);
    CHECK(slotAct.kind == InventoryUiActionKind::ClickGridSlot && slotAct.index == 5U);

    const InventoryUiAction craftAct = ui.onInventoryMouseDown(
        layout.craftOneRect.x + 8.0f, layout.craftOneRect.y + 8.0f, 1280, 720, inv);
    CHECK(craftAct.kind == InventoryUiActionKind::CraftOne);

    const InventoryUiAction filterAct = ui.onInventoryMouseDown(
        layout.filterCraftableRect.x + 8.0f, layout.filterCraftableRect.y + 8.0f, 1280, 720, inv);
    CHECK(filterAct.kind == InventoryUiActionKind::ToggleFilter && ui.craftableOnly());
}

void testHoldStyleAndUnturnedSwing() {
    using namespace voxel;

    CHECK(toolHoldStyle(ToolType::Axe) == HoldStyle::TwoHanded);
    CHECK(toolHoldStyle(ToolType::Pickaxe) == HoldStyle::TwoHanded);
    CHECK(toolHoldStyle(ToolType::Shovel) == HoldStyle::TwoHanded);
    CHECK(toolHoldStyle(ToolType::Chisel) == HoldStyle::DualChiselHammer);
    CHECK(toolHoldStyle(ToolType::Torch) == HoldStyle::OneHanded);
    CHECK(toolHoldStyle(ToolType::CratePlacer) == HoldStyle::OneHanded);
    CHECK(toolHoldStyle(ToolType::Waterwheel) == HoldStyle::OneHanded);
    CHECK(toolHoldStyle(ToolType::MineShaft) == HoldStyle::OneHanded);
    CHECK(toolHoldStyle(ToolType::None) == HoldStyle::Empty);

    // Full Unturned 4-phase swing cycle produces exactly 1 impact event
    SwingState swing{};
    CHECK(swing.phase == SwingPhase::Idle);
    int impacts = 0;
    bool sawWindUp = false;
    bool sawStrike = false;
    bool sawFollow = false;
    bool sawRecover = false;
    bool finished = false;
    for (int step = 0; step < 60 && !finished; ++step) {
        const bool holdTrigger = (step == 0);
        const SwingStepResult r = stepSwingState(swing, holdTrigger, HoldStyle::TwoHanded, 0.016f);
        if (r.impactNow) ++impacts;
        if (swing.phase == SwingPhase::WindUp) sawWindUp = true;
        if (swing.phase == SwingPhase::Strike) sawStrike = true;
        if (swing.phase == SwingPhase::FollowThrough) sawFollow = true;
        if (swing.phase == SwingPhase::Recover) sawRecover = true;
        if (r.finished) finished = true;
    }
    CHECK(sawWindUp && sawStrike && sawFollow && sawRecover && finished);
    CHECK(impacts == 1);
    CHECK(swing.phase == SwingPhase::Idle);

    // Two-handed first-person stance brings hands closer together than one-handed stance
    const auto pose1H = playerAnimationPose(nullptr, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, HoldStyle::OneHanded, &swing);
    const auto pose2H = playerAnimationPose(nullptr, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, HoldStyle::TwoHanded, &swing);
    const auto arms1H = firstPersonArms(pose1H, HoldStyle::OneHanded);
    const auto arms2H = firstPersonArms(pose2H, HoldStyle::TwoHanded);
    const glm::vec3 l1 = glm::vec3(arms1H[6][3]), r1 = glm::vec3(arms1H[8][3]);
    const glm::vec3 l2 = glm::vec3(arms2H[6][3]), r2 = glm::vec3(arms2H[8][3]);
    CHECK(glm::length(l2 - r2) < glm::length(l1 - r1));
}

void testPhysicalFelledTreeAndBucking() {
    using namespace voxel;

    FelledLog trunk = makeFelledTrunkFromTree(
        glm::vec3{0.0f, 10.0f, 0.0f}, 4.8f, 0.28f, glm::vec2{1.0f, 0.0f}, 4, TreeSpecies::Oak, 1, false);
    CHECK(trunk.posB.y > trunk.posA.y + 4.0f);
    CHECK(trunk.splitsRemaining == 1);

    // Free 6-DOF fall over flat ground at y = 10: trunk topples toward +X and comes to rest horizontal
    auto flatGround = [](f32, f32) -> std::optional<f32> { return 10.0f; };
    for (int i = 0; i < 360; ++i) {
        stepFelledLogPhysics(trunk, 0.016f, flatGround);
    }
    CHECK(std::fabs(glm::length(trunk.posB - trunk.posA) - trunk.length) < 0.02f); // rigid body keeps length
    CHECK(trunk.posA.y < 10.0f + trunk.radius + 0.5f && trunk.posB.y < 10.0f + trunk.radius + 0.5f);
    CHECK(trunk.posA.y > 10.0f - 0.2f && trunk.posB.y > 10.0f - 0.2f);
    CHECK(trunk.posB.x > trunk.posA.x + 2.0f); // Fell toward +X

    // Off-center impulse must produce BOTH linear motion and angular spin (free ragdoll!)
    FelledLog spun = trunk;
    spun.linearVel = glm::vec3{0.0f};
    spun.angularVel = glm::vec3{0.0f};
    applyFelledLogImpulse(spun, spun.posB, glm::vec3{0.0f, 0.0f, 6.0f});
    CHECK(glm::length(spun.linearVel) > 0.1f);
    CHECK(glm::length(spun.angularVel) > 0.1f);

    // Capsule raycast hits the resting horizontal log
    const glm::vec3 mid = 0.5f * (trunk.posA + trunk.posB);
    const auto hit = raycastFelledLog(mid + glm::vec3{0.0f, 2.0f, 0.0f}, glm::vec3{0.0f, -1.0f, 0.0f}, 5.0f, trunk);
    CHECK(hit.has_value());

    // Bucking splits the whole trunk into 2 medium logs with splitsRemaining == 0
    const auto halves = splitFelledLog(trunk);
    CHECK(halves[0].splitsRemaining == 0);
    CHECK(halves[1].splitsRemaining == 0);
    CHECK(halves[0].length < trunk.length * 0.6f);
    CHECK(halves[1].length < trunk.length * 0.6f);
    CHECK(halves[0].woodYield + halves[1].woodYield == trunk.woodYield);
}

void testVoxelCarveOverlay() {
    using namespace voxel;
    CarveVolume vol(ColumnCoord{0, 0});
    CHECK(vol.empty());
    CHECK(vol.carvedCount() == 0U);

    // Flat ground at y = 10.0m
    auto flatSurf = [](f32, f32) -> f32 { return 10.0f; };
    const CarveSphereStats st1 = vol.carveSphere({8.0f, 6.0f, 8.0f}, 1.0f, flatSurf);
    CHECK(!vol.empty());
    CHECK(st1.removedVoxels > 200U); // ~ (4/3)*pi*1^3 / 0.25^3 = ~268 voxels
    CHECK(st1.removedVoxels < 340U);
    CHECK(!st1.brokeThroughSurface);

    // Carving the exact same sphere again removes 0 new voxels
    const CarveSphereStats stDup = vol.carveSphere({8.0f, 6.0f, 8.0f}, 1.0f, flatSurf);
    CHECK(stDup.removedVoxels == 0U);

    // isSolid matches y < height && !carved
    CHECK(!vol.isSolid(32, CarveVolume::worldToVoxelY(6.0f), 32, 10.0f)); // carved inside sphere
    CHECK(vol.isSolid(32, CarveVolume::worldToVoxelY(8.5f), 32, 10.0f));  // solid ceiling above sphere
    CHECK(!vol.isSolid(32, CarveVolume::worldToVoxelY(11.0f), 32, 10.0f)); // air above terrain

    // Binary serialize/deserialize roundtrip
    std::vector<u8> bytes;
    vol.serialize(bytes);
    CarveVolume restored;
    CHECK(restored.deserialize(bytes.data(), bytes.size()));
    CHECK(restored.carvedCount() == vol.carvedCount());
    CHECK(restored.isCarved(32, CarveVolume::worldToVoxelY(6.0f), 32));
    CHECK(!restored.isCarved(32, CarveVolume::worldToVoxelY(8.5f), 32));

    // Mesher produces non-empty watertight-skirted mesh for carved chunk
    HeightmapChunk hm(ColumnCoord{0, 0});
    for (i32 lz = 0; lz < kTerrainSamplesPerSide; ++lz) {
        for (i32 lx = 0; lx < kTerrainSamplesPerSide; ++lx) {
            auto& s = hm.at(lx, lz);
            s.height = 10.0f;
            s.baseHeight = 10.0f;
        }
    }
    hm.recomputeBounds();
    CarveNeighbors noNeighbors{};
    const TerrainMeshData carvedMesh = buildCarvedVoxelMesh(hm, vol, noNeighbors, 0.0f, flatSurf);
    CHECK(!carvedMesh.vertices.empty());
    CHECK(!carvedMesh.indices.empty());

    // Physics ceiling guard blocks jumping above overhang inside a carved tunnel
    PlayerBody p{};
    p.position = glm::vec3{8.0f, 5.0f, 8.0f};
    p.velocity = glm::vec3{0.0f, 6.0f, 0.0f};
    p.onGround = false;
    MoveInput jump{};
    auto tunnelQuery = [](f32, f32, f32, f32) -> std::optional<CarveSupportInfo> {
        return CarveSupportInfo{5.0f, 7.25f, true, true};
    };
    for (int i = 0; i < 12; ++i) {
        stepPlayerPhysicsHeightmap(p, jump, 1.0f / 60.0f,
            [](f32, f32) -> std::optional<f32> { return 10.0f; },
            0.0f, {}, nullptr, tunnelQuery);
    }
    CHECK(p.position.y + p.height <= 7.25f + 0.01f);
}

void testCarveWaterCoupling() {
    using namespace voxel;
    auto flatSurf = [](f32, f32) -> f32 { return 10.0f; };

    // 1. CarveVolume open-sky pit vs subsurface tunnel separation
    CarveVolume vol(ColumnCoord{0, 0});
    // Vertical open pit at x=4, z=4 from y=10 down to y=4
    for (i32 vy = CarveVolume::worldToVoxelY(4.0f); vy <= CarveVolume::worldToVoxelY(9.9f); ++vy) {
        vol.setCarved(16, vy, 16);
    }
    const f32 pitFloor = vol.sampleOpenPitFloorY(16, 16, 10.0f);
    CHECK(std::fabs(pitFloor - 4.0f) < 0.30f);

    // Horizontal subsurface tunnel at x=8..10, z=8 under solid rock roof y=8..10
    for (i32 lx = 8; lx <= 10; ++lx) {
        for (i32 vy = CarveVolume::worldToVoxelY(4.0f); vy < CarveVolume::worldToVoxelY(6.5f); ++vy) {
            vol.setCarved(lx * 4 + 2, vy, 8 * 4 + 2);
        }
    }
    // Roof above tunnel must keep open-sky floor at 10.0m!
    CHECK(std::fabs(vol.sampleOpenPitFloorY(9 * 4 + 2, 8 * 4 + 2, 10.0f) - 10.0f) < 0.05f);
    std::vector<CarveVoidSpan> voids;
    vol.findSubsurfaceVoids(9 * 4 + 2, 8 * 4 + 2, 10.0f, voids);
    CHECK(voids.size() == 1U);
    CHECK(voids[0].floorY >= 3.75f && voids[0].floorY <= 4.25f);
    CHECK(voids[0].ceilY >= 6.25f && voids[0].ceilY <= 6.75f);

    // 2. CaveWaterSystem two-way mass-conserving portal exchange:
    //    Surface pool at (7, 8) -> Tunnel (8,8 -> 9,8 -> 10,8) -> Dry basin at (11, 8)
    CaveWaterSystem cave;
    cave.rebuildColumn(ColumnCoord{0, 0}, vol, flatSurf);
    CHECK(cave.hasColumn(ColumnCoord{0, 0}));

    // Fake surface pool at (7,8) with bed y=4.0 and depth=2.0 (head=6.0), dry basin at (11,8) with bed y=4.0 depth=0.0
    f32 srcDepth = 2.0f;
    f32 dstDepth = 0.0f;
    SurfaceWaterPortalIO io{};
    io.readSurface = [&](i32 wx, i32 wz) -> std::optional<std::pair<f32, f32>> {
        if (wx == 7 && wz == 8) return std::make_pair(4.0f, srcDepth);
        if (wx == 11 && wz == 8) return std::make_pair(4.0f, dstDepth);
        return std::nullopt;
    };
    io.addSurfaceWater = [&](i32 wx, i32 wz, f32 d) {
        if (wx == 7 && wz == 8) srcDepth = std::max(0.0f, srcDepth + d);
        if (wx == 11 && wz == 8) dstDepth = std::max(0.0f, dstDepth + d);
    };

    for (int i = 0; i < 120; ++i) {
        cave.step(0.05f, io);
    }
    // Water MUST have drained from srcDepth, flooded tunnel interior, AND emerged at dstDepth!
    CHECK(srcDepth < 1.90f);
    CHECK(dstDepth > 0.05f);
    const CaveWaterSample mid = cave.sampleAt(9.5f, 4.3f, 8.5f);
    CHECK(mid.hit && mid.depth > 0.05f);
    // Dry ground ABOVE the tunnel must NOT register as underwater
    const CaveWaterSample roof = cave.sampleAt(9.5f, 10.0f, 8.5f);
    CHECK(!roof.hit);
}

void testDiverseTreeSpecies() {
    using namespace voxel;
    const std::array<TreeSpecies, kTreeSpeciesCount> allSpecies{{
        TreeSpecies::Oak, TreeSpecies::Pine, TreeSpecies::Birch, TreeSpecies::Maple,
        TreeSpecies::Sakura, TreeSpecies::Acacia, TreeSpecies::Willow, TreeSpecies::Redwood,
        TreeSpecies::Cypress, TreeSpecies::Deadwood,
    }};
    for (const TreeSpecies sp : allSpecies) {
        const TreeSkeleton skel = buildDynamicTreeSkeleton(sp, 42U, 1.0f, 1.0f);
        CHECK(!skel.branches.empty());
        if (sp == TreeSpecies::Deadwood) {
            CHECK(skel.foliage.empty());
        } else {
            CHECK(!skel.foliage.empty());
        }
        CHECK(treeSpeciesName(sp)[0] != '\0');
        CHECK(treeMaxHpForGrowth(sp, 1.0f) >= 2);
        CHECK(treeWoodYieldForGrowth(sp, 1.0f, 1.0f) >= 1);
    }

    // Distinct palettes: Birch bark is bright pale; Sakura & Maple have distinct non-green tints
    const TreePalette birchPal = treePaletteFor(TreeSpecies::Birch, 1U);
    CHECK(birchPal.barkColor.r > 0.70f && birchPal.barkColor.g > 0.70f);
    const TreePalette sakuraPal = treePaletteFor(TreeSpecies::Sakura, 5U);
    CHECK(sakuraPal.foliageTint.r > sakuraPal.foliageTint.g);
    const TreePalette maplePal = treePaletteFor(TreeSpecies::Maple, 1U);
    CHECK(maplePal.foliageTint.r > maplePal.foliageTint.b);

    // Pipe Model invariant: root/trunk radius must be substantially thicker than outer twig radius
    const TreeSkeleton mapleSkel = buildDynamicTreeSkeleton(TreeSpecies::Maple, 77U, 1.0f, 1.0f);
    f32 maxR = 0.0f;
    f32 minR = 100.0f;
    for (const auto& b : mapleSkel.branches) {
        maxR = std::max(maxR, b.radiusStart);
        minR = std::min(minR, b.radiusEnd);
    }
    CHECK(maxR > minR * 1.8f);

    // Asymmetry: different seeds produce distinct branch geometry
    const TreeSkeleton mapleB = buildDynamicTreeSkeleton(TreeSpecies::Maple, 999U, 1.0f, 1.0f);
    CHECK(mapleSkel.branches.size() != mapleB.branches.size() ||
          glm::length(mapleSkel.branches.back().end - mapleB.branches.back().end) > 0.05f);

    // Growth check: young sapling is smaller than mature tree
    const TreeSkeleton sapling = buildDynamicTreeSkeleton(TreeSpecies::Sakura, 5U, 0.35f, 1.0f);
    const TreeSkeleton mature = buildDynamicTreeSkeleton(TreeSpecies::Sakura, 5U, 1.0f, 1.0f);
    CHECK(sapling.trunkColliderHeight < mature.trunkColliderHeight);
}

void testPlanarMeshSlicing() {
    using namespace voxel;
    const SliceMesh prism = makeTaperedPrismSliceMesh(0.45f, 0.35f, 3.0f, 4);
    CHECK(!prism.empty());

    // 1. Horizontal mid-slice produces two solid capped halves
    const SliceResult flatRes = sliceMeshByPlane(prism, SlicePlane{{0.0f, 1.2f, 0.0f}, {0.0f, 1.0f, 0.0f}}, 1U);
    CHECK(flatRes.didSlice);
    CHECK(!flatRes.above.empty());
    CHECK(!flatRes.below.empty());
    CHECK(flatRes.capVertexCount >= 4U);

    // 2. Angled ~25° diagonal slice respects signed-distance invariant on every vertex
    const glm::vec3 cutN = glm::normalize(glm::vec3{0.4226f, 0.9063f, 0.0f});
    const glm::vec3 cutO{0.0f, 1.0f, 0.0f};
    const SliceResult diagRes = sliceMeshByPlane(prism, SlicePlane{cutO, cutN}, 1U);
    CHECK(diagRes.didSlice);
    for (const auto& v : diagRes.above.vertices) {
        CHECK(glm::dot(cutN, v.pos - cutO) >= -1e-3f);
    }
    for (const auto& v : diagRes.below.vertices) {
        CHECK(glm::dot(cutN, v.pos - cutO) <= 1e-3f);
    }

    // 3. Non-intersecting plane does not slice
    const SliceResult missRes = sliceMeshByPlane(prism, SlicePlane{{0.0f, 10.0f, 0.0f}, {0.0f, 1.0f, 0.0f}}, 1U);
    CHECK(!missRes.didSlice);
    CHECK(missRes.above.empty());
    CHECK(missRes.below.indices.size() == prism.indices.size());
}

void testVoronoiFracture() {
    using namespace voxel;
    const SliceMesh boulder = makeBoulderSliceMesh(1.1f, 4242U, 0U);
    CHECK(!boulder.empty());
    CHECK(boulder.indices.size() >= 240U); // 80 flat-shaded icosphere triangles

    const std::vector<VoronoiShard> shards = voronoiFractureMesh(boulder, 7, 4242U, 1U);
    CHECK(shards.size() >= 4U);
    for (const VoronoiShard& shard : shards) {
        CHECK(!shard.mesh.empty());
        CHECK(shard.boundingRadius > 0.05f);
        CHECK(shard.boundingRadius < 1.8f);
        bool hasOuter = false;
        bool hasCap = false;
        glm::vec3 sum{0.0f};
        for (const auto& v : shard.mesh.vertices) {
            sum += v.pos;
            if (v.materialId == 0U) hasOuter = true;
            if (v.materialId == 1U) hasCap = true;
        }
        const glm::vec3 mean = sum / static_cast<f32>(shard.mesh.vertices.size());
        CHECK(glm::length(mean) < 0.05f); // Centered around local centroid
        CHECK(hasOuter || hasCap);
        CHECK(hasCap); // Every fracture piece must have sealed internal fracture cap faces
    }
}

void testCarveWedgeNotches() {
    using namespace voxel;
    const SliceMesh prism = makeTaperedPrismSliceMesh(0.45f, 0.36f, 3.0f, 4);
    const std::vector<WedgeNotch> notches{
        WedgeNotch{glm::vec2{0.0f, 1.0f}, 1.2f, 0.30f, 0.36f},
        WedgeNotch{glm::vec2{-1.0f, 0.0f}, 0.9f, 0.24f, 0.34f},
    };
    const SliceMesh carved = carveWedgeNotches(prism, 0.45f, notches, 1U);
    CHECK(!carved.empty());
    CHECK(carved.indices.size() > prism.indices.size());
    bool hasOuter = false;
    bool hasCap = false;
    for (const auto& v : carved.vertices) {
        if (v.materialId == 0U) hasOuter = true;
        if (v.materialId == 1U) hasCap = true;
    }
    CHECK(hasOuter);
    CHECK(hasCap);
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
    testChunkSurfaceNets();
    testToolDiggingHardness();
    testSurfaceNetsPhysics();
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
    testWaterFlowExtractionAndShallowSafety();
    testWaterwheelTorqueInertiaStallAndOffload();
    testRainSoilMoistureAndRunoff();
    testMineDualHeightmapSystem();
    testInventoryGridAndTerrariaCraft();
    testHoldStyleAndUnturnedSwing();
    testPhysicalFelledTreeAndBucking();
    testVoxelCarveOverlay();
    testCarveWaterCoupling();
    testDiverseTreeSpecies();
    testPlanarMeshSlicing();
    testVoronoiFracture();
    testCarveWedgeNotches();

    // Blockbench 5.0 animal models (deer.bbmodel & rabbit.bbmodel)
    {
        const std::array<std::pair<const char*, std::size_t>, 2> kFiles = {{
            {"assets/models/deer.bbmodel", 18U},
            {"assets/models/rabbit.bbmodel", 14U},
        }};
        for (const auto& [relPath, expectedBones] : kFiles) {
            std::filesystem::path p = relPath;
            if (!std::filesystem::exists(p)) {
                p = std::filesystem::path("..") / ".." / relPath;
            }
            const auto modelOpt = voxel::loadBbModel(p);
            CHECK(modelOpt.has_value());
            if (!modelOpt) continue;
            CHECK(modelOpt->bones.size() == expectedBones);
            CHECK(!modelOpt->indices.empty());
            CHECK(modelOpt->texturePngBytes.size() > 64U);
            CHECK(modelOpt->findAnimation("idle") >= 0);
            CHECK(modelOpt->findAnimation("walk") >= 0);
            CHECK(modelOpt->findAnimation("run") >= 0);
            CHECK(modelOpt->findAnimation("eat") >= 0);
            std::vector<glm::mat4> mats;
            voxel::evaluateBbPose(*modelOpt, modelOpt->findAnimation("walk"), 0.35f, mats);
            CHECK(mats.size() == expectedBones);
            for (const glm::mat4& m : mats) {
                for (int c = 0; c < 4; ++c) {
                    for (int r = 0; r < 4; ++r) {
                        CHECK(std::isfinite(m[c][r]));
                    }
                }
            }
        }
    }

    // Vintage Story-style Voxel Clay Forming & Permanent Kiln
    {
        for (voxel::ClayRecipeId rid : voxel::allClayRecipeIds()) {
            const voxel::ClayRecipe& rec = voxel::clayRecipe(rid);
            CHECK(rec.layers > 0);
            CHECK(rec.totalVoxels > 0);
            const voxel::ClayMeshData ghost = voxel::buildClayGhostMesh(rid);
            CHECK(!ghost.empty());
        }
        voxel::ClayWorkpiece w = voxel::makeClayWorkpiece(voxel::ClayRecipeId::Bowl);
        voxel::recomputeClayState(w);
        CHECK(w.currentLayer == 0);
        CHECK(!voxel::isClayWorkpieceComplete(w));
        CHECK(!voxel::buildClayLayerGhostMesh(w).empty());

        // Fill exact target mask -> completes cleanly
        const voxel::ClayRecipe& bowl = voxel::clayRecipe(voxel::ClayRecipeId::Bowl);
        w.voxels = bowl.mask;
        voxel::recomputeClayState(w);
        CHECK(w.matchPercent >= 99.9f);
        CHECK(w.excessCount == 0);
        CHECK(voxel::isClayWorkpieceComplete(w));

        // Add 1 extra voxel -> no longer complete until removed
        CHECK(voxel::applyClayVoxelBrush(w, 0, 0, 0, 1, false) == 1);
        CHECK(w.excessCount == 1);
        CHECK(!voxel::isClayWorkpieceComplete(w));
        CHECK(voxel::applyClayVoxelBrush(w, 0, 0, 0, 1, true) == -1);
        CHECK(voxel::isClayWorkpieceComplete(w));

        // Kiln conversion & cooking
        CHECK(voxel::firedVersionOf(voxel::ResourceId::RawPot) == voxel::ResourceId::FiredPot);
        CHECK(voxel::firedVersionOf(voxel::ResourceId::RawBowl) == voxel::ResourceId::FiredBowl);
        CHECK(voxel::firedVersionOf(voxel::ResourceId::RawJar) == voxel::ResourceId::FiredJar);
        CHECK(voxel::firedVersionOf(voxel::ResourceId::RawCrucible) == voxel::ResourceId::FiredCrucible);
        CHECK(voxel::firedVersionOf(voxel::ResourceId::RawIngotMold) == voxel::ResourceId::FiredIngotMold);
        CHECK(voxel::firedVersionOf(voxel::ResourceId::RawBrick) == voxel::ResourceId::FiredBrick);

        voxel::KilnStation kiln{};
        kiln.input = voxel::ItemSlot{voxel::ResourceId::RawPot, 1};
        kiln.fuel = voxel::ItemSlot{voxel::ResourceId::Wood, 1};
        voxel::stepKiln(kiln, 10.0f);
        CHECK(kiln.burning());
        CHECK(kiln.output.empty());
        voxel::stepKiln(kiln, 10.0f);
        CHECK(kiln.input.empty());
        CHECK(kiln.output.item == voxel::ResourceId::FiredPot);
        CHECK(kiln.output.count == 1);
    }

    // Full 3D Voxel Mass-Conserving Active-Cell Water & Lazy Chunk waterMass
    {
        voxel::Chunk emptyAir(voxel::ChunkCoord{0, 0, 0}, voxel::BlockId::Air);
        CHECK(!emptyAir.hasWaterMassStorage());
        CHECK(emptyAir.getWaterMass(1, 1, 1) == 0U);

        voxel::Chunk tank(voxel::ChunkCoord{0, 0, 0}, voxel::BlockId::Air);
        // Solid floor at y=0, water pool at (4,1,4) with mass 255
        for (voxel::i32 z = 0; z < voxel::kChunkSize; ++z) {
            for (voxel::i32 x = 0; x < voxel::kChunkSize; ++x) {
                tank.set(x, 0, z, voxel::BlockId::Stone);
            }
        }
        tank.setWaterMass(4, 1, 4, 255U);
        CHECK(tank.hasWaterMassStorage());

        voxel::VoxelWaterAccess access{};
        access.isLoaded = [](voxel::i32 x, voxel::i32 y, voxel::i32 z) noexcept {
            return voxel::Chunk::inBounds(x, y, z);
        };
        access.getBlock = [&tank](voxel::i32 x, voxel::i32 y, voxel::i32 z) noexcept {
            return tank.get(x, y, z);
        };
        access.getWaterMass = [&tank](voxel::i32 x, voxel::i32 y, voxel::i32 z) noexcept {
            return tank.getWaterMass(x, y, z);
        };
        access.setWaterMass = [&tank](voxel::i32 x, voxel::i32 y, voxel::i32 z, voxel::u8 m) {
            tank.setWaterMass(x, y, z, m);
        };

        voxel::VoxelWaterSim sim;
        voxel::VoxelWaterConfig cfg{};
        cfg.infiniteSea = false;
        cfg.maxUpdatesPerTick = 512;
        sim.notifyChanged(4, 1, 4);
        for (int i = 0; i < 40; ++i) {
            (void)sim.step(access, cfg);
        }
        voxel::i32 totalMass = 0;
        for (voxel::i32 y = 0; y < voxel::kChunkSize; ++y) {
            for (voxel::i32 z = 0; z < voxel::kChunkSize; ++z) {
                for (voxel::i32 x = 0; x < voxel::kChunkSize; ++x) {
                    totalMass += static_cast<voxel::i32>(tank.getWaterMass(x, y, z));
                }
            }
        }
        // Mass strictly conserved when infiniteSea == false!
        CHECK(totalMass == 255);
        // Water spread laterally to neighbors
        CHECK(tank.getWaterMass(4, 1, 4) < 255U);

        // Waterfall test: drop water from y=5 down to floor y=1
        tank.setWaterMass(10, 5, 10, 200U);
        sim.notifyChanged(10, 5, 10);
        for (int i = 0; i < 20; ++i) {
            (void)sim.step(access, cfg);
        }
        CHECK(tank.getWaterMass(10, 5, 10) == 0U);
    }

    // Phase 1 & 2: Real-Earth-Scale (R = 6,371 km) PlanetFrame, EarthDemLoader & CubeSpherePlanet
    {
        // 1. f64 Floating Origin precision @ 6,371,000 m (< 0.1 mm error, zero float32 jitter!)
        const glm::dvec3 earthSurface{voxel::kEarthRadiusMeters + 0.1234, 0.0, 0.0};
        const glm::dvec3 origin{voxel::kEarthRadiusMeters, 0.0, 0.0};
        const glm::vec3 rel = voxel::toRenderRelative(earthSurface, origin);
        CHECK(std::abs(rel.x - 0.1234f) < 1e-4f);
        CHECK(std::abs(voxel::planetAltitude(earthSurface, voxel::kEarthRadiusMeters) - 0.1234) < 1e-5);

        voxel::FloatingOrigin fo;
        fo.origin = origin;
        glm::dvec3 shift{0.0};
        CHECK(!fo.recenterIfNeeded(origin + glm::dvec3{100.0, 0.0, 0.0}, 512.0, &shift));
        CHECK(fo.recenterIfNeeded(origin + glm::dvec3{600.0, 0.0, 0.0}, 512.0, &shift));
        CHECK(std::abs(shift.x - 600.0) < 1e-6);

        // 2. Cube-sphere direction normalization & pole-safe alignToUp determinant == +1
        for (int f = 0; f < 6; ++f) {
            const glm::dvec3 d = voxel::cubeFaceUvToDir(f, 0.3, -0.7);
            CHECK(std::abs(glm::length(d) - 1.0) < 1e-12);
        }
        const glm::mat3 basisNorth = voxel::alignToUp(glm::vec3{0.0f, 1.0f, 0.0f}, glm::vec3{0.0f, 1.0f, 0.0f});
        const glm::mat3 basisSouth = voxel::alignToUp(glm::vec3{0.0f, -1.0f, 0.0f}, glm::vec3{0.0f, -1.0f, 0.0f});
        CHECK(std::abs(glm::determinant(basisNorth) - 1.0f) < 1e-4f);
        CHECK(std::abs(glm::determinant(basisSouth) - 1.0f) < 1e-4f);

        // 2b. Right-handed Y-up globe coordinates (East = +lon = -Z, no mirror!)
        const glm::dvec3 dirPrime = voxel::latLonToDir(0.0, 0.0);
        const glm::dvec3 dirEast90 = voxel::latLonToDir(0.0, voxel::kPi64 * 0.5);
        CHECK(dirPrime.x > 0.999 && std::abs(dirPrime.z) < 1e-9);
        CHECK(dirEast90.z < -0.999 && std::abs(dirEast90.x) < 1e-9);
        const glm::dvec2 rtLL = voxel::dirToLatLon(voxel::latLonToDir(0.24, 1.75)); // Thailand
        CHECK(std::abs(rtLL.x - 0.24) < 1e-9 && std::abs(rtLL.y - 1.75) < 1e-9);

        // 3. 16-bit Earth DEM loader (bilinear interpolation + antimeridian wrap-around)
        voxel::EarthDemSource dem;
        std::vector<voxel::u16> mockDem = {
            0U, 65535U, 0U, 65535U,
            32768U, 32768U, 32768U, 32768U,
        };
        dem.loadFromMemory16(4, 2, mockDem, -1000.0, 1000.0);
        CHECK(dem.hasDemData());
        const voxel::f64 poleN = dem.sampleDemMeters(voxel::kPi64 * 0.5, 0.0);
        const voxel::f64 wrapA = dem.sampleDemMeters(0.0, -voxel::kPi64);
        const voxel::f64 wrapB = dem.sampleDemMeters(0.0,  voxel::kPi64);
        CHECK(std::isfinite(poleN));
        CHECK(std::abs(wrapA - wrapB) < 1e-3);

        // 4. Cube-Sphere Quadtree LOD @ R = 6,371 km (bounded node count, zero NaNs)
        voxel::CubeSpherePlanet planet;
        voxel::CubeSphereConfig pCfg{};
        pCfg.maxLeaves = 64U;
        pCfg.patchRes = 4;
        voxel::CubeSphereStats pStats{};
        const glm::dvec3 camOrbit{0.0, voxel::kEarthRadiusMeters + 1200000.0, 0.0};
        const voxel::TerrainMeshData pMesh = planet.buildMesh(camOrbit, camOrbit, dem, pCfg, &pStats);
        CHECK(pStats.leafCount >= 6U && pStats.leafCount <= 64U);
        CHECK(!pMesh.indices.empty());
        for (const voxel::TerrainVertex& v : pMesh.vertices) {
            CHECK(std::isfinite(v.position.x) && std::isfinite(v.position.y) && std::isfinite(v.position.z));
        }

        // 5. Real-Earth ETOPO2v2c 16-bit DEM asset spot-checks (when present in repo)
        std::filesystem::path realDemPath = "assets/dem/earth_etopo2_3600x1800.r16";
        if (!std::filesystem::exists(realDemPath)) {
            realDemPath = "../../assets/dem/earth_etopo2_3600x1800.r16";
        }
        if (std::filesystem::exists(realDemPath)) {
            voxel::EarthDemSource realDem;
            CHECK(realDem.loadRaw16(realDemPath, 3600, 1800, -11000.0, 8850.0, false));
            const auto degToRad = [](voxel::f64 deg) { return deg * (voxel::kPi64 / 180.0); };
            const voxel::f64 everest = realDem.sampleDemMeters(degToRad(27.99), degToRad(86.93));
            const voxel::f64 bangkok = realDem.sampleDemMeters(degToRad(13.75), degToRad(100.50));
            const voxel::f64 gulf = realDem.sampleDemMeters(degToRad(10.00), degToRad(101.00));
            const voxel::f64 mariana = realDem.sampleDemMeters(degToRad(11.35), degToRad(142.20));
            CHECK(everest > 5000.0);
            CHECK(bangkok > -25.0 && bangkok < 60.0);
            CHECK(gulf < 0.0);
            CHECK(mariana < -7000.0);

            // 6. Phase 3: Seamless Surface Nets local patch from real-Earth DEM (Doi Inthanon, Thailand)
            voxel::PlanetSurfacePatchConfig spCfg{};
            spCfg.halfChunksXZ = 2; // compact 64x64m patch for fast unit test
            spCfg.verticalChunks = 4;
            spCfg.skirtGridSteps = 16;
            const voxel::PlanetSurfacePatch patch = voxel::buildPlanetSurfacePatch(
                degToRad(18.59), degToRad(98.49), realDem, spCfg);
            CHECK(patch.valid());
            CHECK(!patch.voxelMesh.indices.empty());
            CHECK(!patch.skirtMesh.indices.empty());
            // Round-trip tangent ENU frame -> planet f64 world -> local ENU (< 1 mm error @ 6,371 km)
            const glm::dvec3 testLocal{12.5, 3.25, -18.75};
            const glm::dvec3 back = patch.frame.planetWorldToLocal(patch.frame.localToPlanetWorld(testLocal));
            CHECK(glm::length(back - testLocal) < 1e-3);
            // Solid voxel exists right beneath surface Y
            const voxel::f32 surfY = patch.findSurfaceLocalY(0.5f, 0.5f);
            CHECK(patch.sampleSolidityLocal(0.5f, surfY - 0.5f, 0.5f) > 0.5f);
        }

        // 7. Phase 3: Radial gravity spherical player physics on R = 6,371 km Earth
        {
            voxel::SphericalBody sb{};
            sb.worldPos = glm::dvec3{0.0, -(voxel::kEarthRadiusMeters + 5.0), 0.0}; // South Pole!
            sb.onGround = false;
            const auto flatGround = [](const glm::dvec3&) -> voxel::f64 { return 0.0; };
            for (int i = 0; i < 60; ++i) {
                voxel::stepPlayerPhysicsSpherical(sb, glm::vec2{1.0f, 0.0f}, false, false, 0.02f, voxel::kEarthRadiusMeters, flatGround);
            }
            CHECK(sb.onGround);
            CHECK(std::abs(voxel::planetAltitude(sb.worldPos, voxel::kEarthRadiusMeters)) < 0.05);
        }

        // 8. ETOPO 2022 15s tile key mapping (upper-left corner convention verified from GeoTIFF)
        {
            voxel::i32 latMax = 0, lonMin = 0;
            CHECK(voxel::Etopo15sTileStore::tileKeyForLatLon(35.3606, 138.7274, &latMax, &lonMin) == "N45E135");
            CHECK(latMax == 45 && lonMin == 135);
            CHECK(voxel::Etopo15sTileStore::tileKeyForLatLon(18.5879, 98.4867) == "N30E090");
            CHECK(voxel::Etopo15sTileStore::tileKeyForLatLon(13.75, 100.50) == "N15E090");
            CHECK(voxel::Etopo15sTileStore::tileKeyForLatLon(27.9881, 86.9250) == "N30E075");
            CHECK(voxel::Etopo15sTileStore::tileKeyForLatLon(45.9765, 7.6586) == "N60E000");
            CHECK(voxel::Etopo15sTileStore::tileKeyForLatLon(-14.9, -70.0) == "N00W075");
            CHECK(voxel::Etopo15sTileStore::tileKeyForLatLon(-15.1, -70.0) == "S15W075");
        }

        // 9. Persistent per-block 3D Voronoi fracture digging
        {
            voxel::BlockVoronoiState vs{};
            CHECK(vs.intact() && !vs.fullyBroken());
            std::vector<glm::vec3> brokenCentroids;
            // Hit near the (+X, +Y, +Z) corner: broken shard centroids must favor that dug side!
            const voxel::u8 broke = voxel::fractureVoronoiAtHit(
                vs, 10, 20, 30,
                glm::vec3{0.92f, 0.90f, 0.91f},
                glm::vec3{1.0f, 0.0f, 0.0f},
                3U,
                &brokenCentroids);
            CHECK(broke == 3U);
            CHECK(vs.removedCount() == 3U && !vs.intact() && !vs.fullyBroken());
            glm::vec3 avgBroken{0.0f};
            for (const glm::vec3& c : brokenCentroids) {
                avgBroken += c;
            }
            avgBroken /= static_cast<voxel::f32>(brokenCentroids.size());
            CHECK(avgBroken.x > 0.55f && avgBroken.y > 0.55f && avgBroken.z > 0.55f);

            // State persists cleanly across Chunk::clone() and Chunk::compact()
            auto ch = std::make_shared<voxel::Chunk>(voxel::ChunkCoord{0, 0, 0}, voxel::BlockId::Stone);
            ch->setVoronoiState(4, 5, 6, vs);
            ch->setCarve(4, 5, 6, vs.carveAmount());
            ch->compact();
            auto cloned = ch->clone();
            CHECK(cloned->hasVoronoiStates());
            CHECK(cloned->getVoronoiState(4, 5, 6).removedMask == vs.removedMask);

            // Mesh extraction via ChunkSurfaceNets produces crisp, finite Voronoi fracture facets
            voxel::ChunkNeighborhood nb;
            nb.setNeighbor(0, 0, 0, cloned);
            const voxel::TerrainMeshData mesh = voxel::buildChunkSurfaceNets(nb);
            CHECK(!mesh.indices.empty());
            for (const voxel::TerrainVertex& v : mesh.vertices) {
                CHECK(std::isfinite(v.position.x) && std::isfinite(v.position.y) && std::isfinite(v.position.z));
                CHECK(std::isfinite(v.normal.x) && std::isfinite(v.normal.y) && std::isfinite(v.normal.z));
            }

            // Breaking all remaining shards finishes the block cleanly
            const voxel::u8 brokeRest = voxel::fractureVoronoiAtHit(
                vs, 10, 20, 30,
                glm::vec3{0.1f, 0.1f, 0.1f},
                glm::vec3{-1.0f, 0.0f, 0.0f},
                12U);
            CHECK(brokeRest == 9U);
            CHECK(vs.fullyBroken());
            CHECK(vs.carveAmount() == 255U);
        }

        // 10. Surface Nets physics & raycast alignment regression tests
        {
            // Flat ground with solid blocks y <= 7 -> corner-averaged surface sits at EXACTLY y = 8.0
            const auto cornerSolidityFlat = [](voxel::f32 /*x*/, voxel::f32 y, voxel::f32 /*z*/) -> voxel::f32 {
                // Equivalent to avg of 8 surrounding voxels: corner y<=7 is 1.0, y=8 is 0.5, y>=9 is 0.0
                if (y <= 7.0f) return 1.0f;
                if (y >= 9.0f) return 0.0f;
                return 1.0f - (y - 7.0f) * 0.5f;
            };

            // (a) Dry pit below waterLevelY (10.0) stays WALK when queryWater returns false!
            voxel::PlayerBody pb{};
            pb.position = glm::vec3{4.5f, 8.2f, 4.5f};
            pb.onGround = false;
            const auto dryWater = [](voxel::f32, voxel::f32, voxel::f32) { return false; };
            for (int i = 0; i < 20; ++i) {
                voxel::stepPlayerPhysicsSurfaceNets(pb, voxel::MoveInput{}, 0.02f, cornerSolidityFlat, voxel::PhysicsParams{}, 10.0f, dryWater);
            }
            CHECK(!pb.inWater);
            CHECK(pb.onGround);
            CHECK(std::abs(pb.position.y - 8.0f) < 0.02f);

            // (b) Stepping off a 2.5m ledge does NOT teleport down to y=8.0 in a single tick
            voxel::PlayerBody cliffBody{};
            cliffBody.position = glm::vec3{4.5f, 10.5f, 4.5f};
            cliffBody.onGround = true;
            cliffBody.velocity = glm::vec3{0.0f};
            voxel::stepPlayerPhysicsSurfaceNets(cliffBody, voxel::MoveInput{}, 0.016f, cornerSolidityFlat, voxel::PhysicsParams{}, -100.0f, dryWater);
            CHECK(cliffBody.position.y > 10.0f);
            CHECK(!cliffBody.onGround);

            // (c) Walking uphill on a smooth 45-degree slope keeps moving forward & grounded (no wall snag!)
            const auto slopeSolidity = [](voxel::f32 x, voxel::f32 y, voxel::f32 /*z*/) -> voxel::f32 {
                const voxel::f32 surfY = 8.0f + std::max(0.0f, x - 5.0f) * 0.65f;
                return std::clamp(0.5f + (surfY - y) * 0.5f, 0.0f, 1.0f);
            };
            voxel::PlayerBody slopeBody{};
            slopeBody.position = glm::vec3{4.5f, 8.0f, 4.5f};
            slopeBody.onGround = true;
            voxel::MoveInput walkEast{};
            walkEast.wishHorizontal = glm::vec3{1.0f, 0.0f, 0.0f};
            for (int i = 0; i < 40; ++i) {
                voxel::stepPlayerPhysicsSurfaceNets(slopeBody, walkEast, 0.016f, slopeSolidity, voxel::PhysicsParams{}, -100.0f, dryWater);
            }
            CHECK(slopeBody.position.x > 6.5f);
            CHECK(slopeBody.position.y > 8.8f);
            CHECK(slopeBody.onGround);

            // (d) Actual water query enables SWIM mode
            const auto wetWater = [](voxel::f32, voxel::f32, voxel::f32) { return true; };
            voxel::stepPlayerPhysicsSurfaceNets(pb, voxel::MoveInput{}, 0.016f, cornerSolidityFlat, voxel::PhysicsParams{}, -100.0f, wetWater);
            CHECK(pb.inWater);

            // (e) raycastSolidityField hits exact y=8.000 surface and selects block y=7 below it
            const auto blockFn = [](voxel::i32, voxel::i32 by, voxel::i32) -> voxel::BlockId {
                return (by <= 7) ? voxel::BlockId::Grass : voxel::BlockId::Air;
            };
            const auto noVoronoi = [](voxel::i32, voxel::i32, voxel::i32) { return false; };
            const auto hit = voxel::raycastSolidityField(
                glm::vec3{4.5f, 9.62f, 4.5f},
                glm::vec3{0.0f, -1.0f, 0.0f},
                6.0f,
                cornerSolidityFlat,
                blockFn,
                noVoronoi);
            CHECK(hit.has_value());
            CHECK(hit->y == 7 && hit->prevY == 8 && hit->ny == 1);
            CHECK(std::abs(hit->distance - 1.62f) < 0.02f);

            // (f) Continuous Voronoi corner solidity drops on the dug side and stays intact opposite
            voxel::BlockVoronoiState digState{};
            voxel::fractureVoronoiAtHit(
                digState, 10, 20, 30,
                glm::vec3{0.92f, 0.92f, 0.92f},
                glm::vec3{0.0f, 1.0f, 0.0f},
                3U);
            const voxel::f32 dugCorner = voxel::evaluateVoronoiCornerSolidity(10, 20, 30, glm::vec3{1.0f, 1.0f, 1.0f}, digState);
            const voxel::f32 intactCorner = voxel::evaluateVoronoiCornerSolidity(10, 20, 30, glm::vec3{0.0f, 0.0f, 0.0f}, digState);
            CHECK(dugCorner < intactCorner);
            CHECK(dugCorner < 0.45f);
            CHECK(intactCorner > 0.70f);

            // (g) Water mesh emits strictly where Water voxels exist (never in dry pits!)
            auto wetCh = std::make_shared<voxel::Chunk>(voxel::ChunkCoord{0, 0, 0}, voxel::BlockId::Air);
            wetCh->setWaterMass(4, 8, 4, 255U);
            voxel::ChunkNeighborhood wNb;
            wNb.setNeighbor(0, 0, 0, wetCh);
            const voxel::TerrainMeshData wetMesh = voxel::buildChunkSurfaceNets(wNb, 8.8f);
            CHECK(!wetMesh.waterIndices.empty());
            CHECK(wetMesh.waterIndices.size() == 6U); // Exactly the single water column!
        }
    }

    if (gFailures > 0) {
        std::fprintf(stderr, "Tests FAILED: %d assertion(s) failed.\n", gFailures);
        return 1;
    }

    std::printf("All voxel_world_systems unit tests PASSED.\n");
    return 0;
}
