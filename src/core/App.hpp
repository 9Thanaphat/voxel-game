#pragma once

#include "core/BuildWheelUi.hpp"
#include "core/ChatSystem.hpp"
#include "core/ColonyUi.hpp"
#include "core/CraftUi.hpp"
#include "core/MainMenuUi.hpp"
#include "core/AnimationEditor.hpp"
#include "core/SkinEditor.hpp"
#include "core/AssetBrowser.hpp"
#include "core/SdlContext.hpp"
#include "core/StorageUi.hpp"
#include "core/SpringSettingsUi.hpp"
#include "core/Types.hpp"
#include "core/WaterwheelUi.hpp"
#include "core/WorldGenUi.hpp"
#include "gfx/Renderer.hpp"
#include "world/BuildSystem.hpp"
#include "world/ColonySystem.hpp"
#include "world/CubeSpherePlanet.hpp"
#include "world/DayNightCycle.hpp"
#include "world/EarthDemLoader.hpp"
#include "world/Etopo15sTileStore.hpp"
#include "world/PlanetFrame.hpp"
#include "world/PlanetSurfacePatch.hpp"
#include "world/PrefabSystem.hpp"
#include "world/ToolSystem.hpp"
#include "world/VoxelRaycast.hpp"
#include "world/WaterwheelSystem.hpp"
#include "world/WeatherSystem.hpp"
#include "world/World.hpp"

#include <entt/entt.hpp>

#include <memory>
#include <optional>
#include <unordered_set>
#include <vector>

namespace voxel {

struct AppConfig {
    i32 windowWidth = 1280;
    i32 windowHeight = 720;
    WorldConfig world{};
    bool smokeTest = false;
    std::filesystem::path previewAnimDir{};
    std::filesystem::path previewCarveDir{};
    std::filesystem::path previewTreesDir{};
};

enum class AppScreen : u8 {
    MainMenu = 0,
    Loading = 1,
    Playing = 2,
    AnimationEditor = 3,
    SkinEditor = 4,
    AssetBrowser = 5,
    PlanetPreview = 6,
};

enum class GameMode : u8 {
    Overworld = 0,
    PrefabSuperflat = 1,
};

struct PendingTreeRegrowth {
    u64 key = 0;
    ColumnCoord column{};
    TreePlacement placement{};
    f32 timerSec = 0.0f;
};

class App {
public:
    explicit App(const AppConfig& config);
    ~App() = default;

    App(const App&) = delete;
    App& operator=(const App&) = delete;
    App(App&&) = delete;
    App& operator=(App&&) = delete;

    [[nodiscard]] int run();

private:
    void processEvents();
    void update(f32 dt);
    void updateMobs(f32 dt);
    void spawnCubeMob(const glm::vec3& feetPos);
    void spawnWildAnimals();
    void updateAnimals(f32 dt);
    void updateClayAndKilns(f32 dt);
    void updateFarmland(f32 dt);
    [[nodiscard]] bool tryTillPlotAt(const glm::vec3& pt);
    [[nodiscard]] bool tryInteractFarmland(const glm::vec3& pt);
    [[nodiscard]] SoilChemistry sampleSoilAt(i32 gx, i32 gy, i32 gz, const char** outLabel = nullptr) const noexcept;
    void tryPlaceFormingPlate();
    void tryPlaceKiln();
    [[nodiscard]] bool tryInteractClayPlate();
    [[nodiscard]] bool tryInteractKiln();
    [[nodiscard]] bool tryCancelClayWorkpiece();
    [[nodiscard]] bool trySculptTargetedClay(f32 dt, bool carve);
    void syncTreesWithWorld();
    void syncForageWithWorld();
    void syncBouldersWithWorld();
    void updateBoulders(f32 dt);
    [[nodiscard]] bool tryMineTargetedBoulder();
    void updateTrees(f32 dt);
    void updateFelledLogs(f32 dt);
    [[nodiscard]] bool tryChopTargetedFelledLog();
    void growTreesBy(f32 amount);
    void reloadFoliageTextures();
    void spawnTreeEntity(
        const TreePlacement& placement,
        const ColumnCoord& column,
        f32 growth);
    void updateDroppedItems(f32 dt);
    [[nodiscard]] bool tryPickupTargetedDrop();
    [[nodiscard]] bool tryPickupTargetedLog();
    [[nodiscard]] bool tryDropCarriedLog();
    [[nodiscard]] bool tryDepositIntoTargetedBlueprint();
    [[nodiscard]] bool tryRemoveTargetedBlueprint();
    [[nodiscard]] std::optional<entt::entity> raycastBlueprints(const glm::vec3& origin, const glm::vec3& dir, f32 maxDist) const noexcept;
    void spawnCarriedLogOnGround(const CarriedLogSlot& slot, const glm::vec3& pos, const glm::vec3& throwDir);
    void spawnWoodDrops(
        const glm::vec3& basePos,
        const glm::vec2& fallDir,
        i32 count,
        TreeSpecies species = TreeSpecies::Oak,
        u32 treeSeed = 0U,
        bool hasSpeciesColor = false,
        bool asPlank = false);
    [[nodiscard]] bool tryChopTargetedTree();
    void handleBlockEditing(f32 dt);
    void tryBreakBlock();
    void tryPlaceBlock();
    void refreshTopDownMap();
    void stepIsoMapPreview(f32 dt);
    void togglePlanetOrbit();
    void enterPlanetPreviewFromMenu();
    void ensurePlanetDemLoaded();
    void rebuildPlanetSurfacePatch(f64 latRad, f64 lonRad);
    void enterPlanetGroundedMode();
    void exitPlanetGroundedMode();
    void updatePlanetOrbit(f32 dt);
    void renderPlanetOrbitFrame();
    void openChat(std::string_view initialText);
    void closeChat();
    void toggleWorldGenUi();
    void toggleCraftUi();
    void toggleColonyUi();
    void openStorageUi(u32 crateId);
    void closeStorageUi();
    void closeBuildWheel(bool restoreMouse) noexcept;
    void resetModalUiStates();
    void restoreOverworldBuildEntities();
    void initializeStarterVillage(i32 spawnX, i32 spawnZ);
    void placeMockHouse(const glm::vec3& groundPos);
    void spawnColonistEntities();
    void suspendColonistEntities();
    void updateColony(f32 dt);
    void tryPlaceStorageCrate();
    [[nodiscard]] bool tryOpenWaterSpringSettings();
    void tryPlaceWaterwheel();
    [[nodiscard]] bool tryInspectWaterwheel();
    [[nodiscard]] bool tryRemoveWaterwheel();
    void updateWaterwheels(f32 dt);
    void tryPlaceMineShaft();
    [[nodiscard]] bool tryRemoveMineShaft();
    void updateTargetedMineShaft();
    void tryPlaceTorch();
    [[nodiscard]] bool tryRemoveTorch();
    void tryMineCavernWall();
    void revealMineFogAround(f32 wx, f32 wz, f32 radius);
    void returnCursorHeldItem();
    i32 runAnimPreview();
    i32 runCarvePreview();
    i32 runTreesPreview();
    void enterPrefabEditor();
    void exitPrefabEditorToMenu();
    void calculatePrefabBounds();
    void saveCurrentPrefab();
    void clearBuildPieces();
    void clearWorldEntities(bool destroyMobs);
    void resetPlayerToOverworldSpawn(bool flyMode);
    void spawnInitialOverworldContent(i32 spawnX, i32 spawnZ);
    void beginWorldSession(GameMode mode, bool showLoadingScreen);
    void finishWorldLoading();
    void exitToMainMenu();
    void tryPlaceBuildPiece();
    void tryChiselAddVoxel();
    void tryDemolishBuildPiece(bool carveOnly = true);
    void spawnWoodDebrisChips(const std::vector<glm::vec3>& positions, const glm::vec3& origin);
    void updateWoodDebris(f32 dt);
    void regenerateWorld(const TerrainConfig& newTerrain);
    void switchWorldLayer(WorldLayerId targetLayer, const glm::vec3& spawnPos);
    void tryInteractTargetedBlock();
    [[nodiscard]] CommandCallbacks makeCommandCallbacks();
    void updateWindowTitle(f32 fps, const RenderStats& renderStats);
    void setMouseCaptured(bool captured) noexcept;

    AppConfig config_{};
    i32 viewportWidth_ = 1280;
    i32 viewportHeight_ = 720;
    bool running_ = true;
    bool mouseCaptured_ = false;
    bool wireframe_ = false;
    bool showMobPaths_ = true;
    bool moistureDebug_ = false;
    bool mapOpen_ = false;
    bool isoMapOpen_ = false;
    f32 isoMapCenterX_ = 0.0f;
    f32 isoMapCenterZ_ = 0.0f;
    f32 isoMapCellStep_ = 8.0f;
    i32 isoMapGridRadius_ = 22;
    i32 isoMapScanRing_ = 0;
    i32 isoMapLoadedTiles_ = 0;
    std::unordered_map<u64, SurfaceSample> isoMapCache_;
    std::vector<IsoMapTile> isoMapDrawList_;
    bool mapDirty_ = true;
    i32 mapBlocksPerPixel_ = 1;
    f32 mapPanX_ = 0.0f;
    f32 mapPanZ_ = 0.0f;
    i32 oreHeatmapMode_ = 0; // 0=OFF, 1=ALL, 2=Coal, 3=Copper, 4=Tin, 5=Iron, 6=Silver, 7=Gold
    f32 mapRefreshTimer_ = 0.0f;
    std::vector<u8> mapPixels_;
    i32 timePreset_ = 0; // 0: Day, 1: Sunset, 2: Night
    ChatSystem chat_;
    WorldGenUi worldGenUi_;
    CraftUi craftUi_;
    ColonyUi colonyUi_;
    StorageUi storageUi_;
    SpringSettingsUi springSettingsUi_;
    WaterwheelUi waterwheelUi_;
    BuildWheelUi buildWheelUi_;
    MainMenuUi mainMenuUi_;
    AnimationEditor animationEditor_;
    SkinEditor skinEditor_;
    AssetBrowser assetBrowser_;
    AssetCatalog assetCatalog_;
    std::filesystem::path assetCatalogPath_;
    bool animationFromBrowser_ = false;
    PlayerSkin playerSkin_;
    std::filesystem::path skinPath_;
    AnimationLibrary animations_;
    std::filesystem::path animationDirectory_;
    std::string animationNumber_;
    DayNightState dayNight_;
    WeatherState weather_;
    std::vector<WaterwheelState> waterwheels_;
    u32 nextWaterwheelId_ = 1U;
    f32 waterwheelAccum_ = 0.0f;
    std::vector<glm::vec3> mineShafts_;
    std::vector<glm::vec3> mineExitPositions_;
    std::unordered_map<i32, std::vector<glm::vec3>> mineTorchesByFloor_;
    std::unordered_map<i32, std::unordered_map<u64, DualHeightCell>> persistentMineEditsByFloor_;
    std::unordered_map<i32, std::unordered_set<u64>> exploredMineCellsByFloor_;
    glm::vec2 lastMineFogRevealXZ_{1e9f, 1e9f};
    i32 mineShaftCount_ = 0;
    i32 torchCount_ = 8;
    std::optional<std::size_t> targetedMineShaft_;
    ColonyManager colony_;
    bool restoreMouseAfterChat_ = false;
    bool restoreMouseAfterGenUi_ = false;
    bool restoreMouseAfterCraft_ = false;
    bool restoreMouseAfterColonyUi_ = false;
    bool restoreMouseAfterStorageUi_ = false;
    bool restoreMouseAfterBuildWheel_ = false;
    bool buildMode_ = false;
    bool shovelFlattenMode_ = false;
    bool shovelTillMode_ = false;
    bool bKeyHeld_ = false;
    f32 bKeyHoldSec_ = 0.0f;
    bool playerInColonyTerritory_ = false;
    std::optional<StorageCrateHit> targetedCrate_;
    entt::entity targetedDrop_{entt::null};
    bool prefabEditorMode_ = false;
    AppScreen screen_ = AppScreen::MainMenu;
    GameMode activeGameMode_ = GameMode::Overworld;
    glm::vec3 loadAnchorPos_{8.5f, 20.0f, 8.5f};
    f32 loadingProgress_ = 0.0f;
    WorldLoadProgress loadingStatus_{};
    std::optional<PrefabData> calculatedPrefab_;
    glm::vec3 prefabAnchorWorld_{0.0f};
    u32 nextPrefabIndex_ = 1U;
    bool suppressSlashTextEvent_ = false;
    f64 elapsedSec_ = 0.0;
    u32 nextMobSeed_ = 1001U;
    WorldLayerId activeLayer_{};
    glm::vec3 overworldReturnPos_{8.5f, 24.0f, 8.5f};
    std::unordered_set<u64> choppedTreeKeys_;
    std::unordered_set<ColumnCoord, ColumnCoordHash> spawnedTreeColumns_;
    std::unordered_set<u64> foragedColumns_;
    std::unordered_set<u64> boulderColumns_;
    std::unordered_set<u64> brokenBoulderKeys_;
    std::vector<PendingTreeRegrowth> pendingTreeRegrowth_;
    PlayerInventory inventory_{};
    InventorySlot cursorHeldItem_{};
    i32 chiselSizeIndex_ = 2;
    i32 pickaxeRadiusIndex_ = 1; // 0:0.5m, 1:0.75m, 2:1.0m, 3:1.5m // 0: 1x (0.08m), 1: 2x (0.22m), 2: 3x (0.42m), 3: 4x (0.68m)
    BuildPieceType activeBuildType_ = BuildPieceType::Wall;
    BuildMaterial activeBuildMaterial_ = BuildMaterial::Wood;
    bool hasLastPlankSpecies_ = false;
    TreeSpecies lastPlankSpecies_ = TreeSpecies::Oak;
    u32 lastPlankSeed_ = 0U;
    u8 buildRotOffset_ = 0;
    std::unordered_map<BuildCellKey, BuildPieceData, BuildCellKeyHash> buildPieces_;
    std::unordered_map<BuildCellKey, BuildPieceData, BuildCellKeyHash> savedOverworldBuilds_;
    std::unordered_map<BuildCellKey, entt::entity, BuildCellKeyHash> buildPieceEntities_;
    std::optional<BuildPlacementPreview> buildPreview_;

    bool leftMouseHeld_ = false;
    bool rightMouseHeld_ = false;
    bool swingImpactPending_ = false;
    f32 breakCooldown_ = 0.0f;
    f32 placeCooldown_ = 0.0f;
    std::optional<RaycastHit> targetedHit_;
    std::optional<TerrainRaycastHit> terrainHit_;
    f32 terraformBrushRadius_ = 2.8f;
    i32 clayBrushSizeIndex_ = 1; // 0: S (0.045m), 1: M (0.068m), 2: L (0.095m)
    i32 clayRecipeCursor_ = 0;
    f32 claySculptCooldown_ = 0.0f;
    bool noticedClayOnce_ = false;
    u32 nextKilnId_ = 1U;
    std::unordered_map<u64, SoilChemistry> soilOverrides_; // Sparse NPK/pH/Salinity overrides for any edited soil block

    // Phase 2: Real-Earth scale (R = 6,371 km) Google Earth Preview [Menu: PREVIEW / In-game: F10]
    bool planetOrbitMode_ = false;
    bool planetWireframe_ = false;
    bool planetRestoreMouse_ = false;
    bool planetMeshDirty_ = true;
    bool planetPanDragging_ = false;
    bool planetTiltDragging_ = false;
    f64 planetLatRad_ = 0.24;            // ~13.75 N (Thailand)
    f64 planetLonRad_ = 1.75;            // ~100.3 E
    f64 planetAltitudeM_ = 12000000.0;   // Smooth current height above target ground (m)
    f64 planetTargetAltM_ = 12000000.0;  // Target height for smooth Google Earth wheel zoom
    f64 planetTiltRad_ = 0.0;            // 0 = straight down, up to ~1.32 rad (75 deg) 3D terrain view
    f64 planetHeadingRad_ = 0.0;         // 0 = North up
    f64 planetGroundElevM_ = 0.0;        // Actual DEM ground elevation at focus point
    f64 planetLastAltM_ = 0.0;
    glm::dvec3 planetLastCamWorld_{0.0};
    glm::dvec3 planetFloatingOrigin_{0.0};
    EarthDemSource planetDem_{};
    std::shared_ptr<Etopo15sTileStore> planetHiDemStore_{};
    std::shared_ptr<const Etopo15sTile> planetActiveHiTile_{};
    std::string planetActiveHiTileKey_{};
    f64 planetHiTileScanTimer_ = 0.0;
    f64 planetMeshRebuildCooldown_ = 0.0;
    CubeSpherePlanet planetBuilder_{};
    CubeSphereConfig planetConfig_{};
    CubeSphereStats planetStats_{};

    // Phase 3: Seamless < 2.2 km Surface Nets local patch & [ENTER] Ground-Walk mode
    PlanetSurfacePatch planetSurfacePatch_{};
    bool planetPatchBuilt_ = false;
    bool planetGroundedMode_ = false;
    bool planetGroundJumpQueued_ = false;
    PlayerBody planetPlayerBody_{};
    f32 planetGroundYawRad_ = 0.0f;
    f32 planetGroundPitchRad_ = -0.10f;

    // -------------------------------------------------------------------------
    // CRITICAL RAII DECLARATION ORDER:
    // Destroyed in reverse order:
    //   1. world_             (stops & joins ChunkWorkerPool std::jthreads first)
    //   2. planetPatchMeshGpu_/planetSkirtMeshGpu_/planetMeshGpu_ (GL handles alive)
    //   3. registry_          (frees ChunkGpuMesh GL handles while GL context is alive)
    //   4. renderer_          (frees GL shader programs & VAOs while GL context is alive)
    //   5. glContext_
    //   6. window_
    //   7. sdl_
    // -------------------------------------------------------------------------
    SdlSession sdl_;
    UniqueWindow window_;
    UniqueGlContext glContext_;

    std::unique_ptr<Renderer> renderer_;
    TerrainChunkGpuMesh planetMeshGpu_{};
    TerrainChunkGpuMesh planetPatchMeshGpu_{};
    TerrainChunkGpuMesh planetSkirtMeshGpu_{};
    entt::registry registry_;
    entt::entity playerEntity_{entt::null};
    std::unique_ptr<World> world_;
};

} // namespace voxel
