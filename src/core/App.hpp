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
#include "core/WorldGenUi.hpp"
#include "gfx/Renderer.hpp"
#include "world/BuildSystem.hpp"
#include "world/ColonySystem.hpp"
#include "world/DayNightCycle.hpp"
#include "world/PrefabSystem.hpp"
#include "world/ToolSystem.hpp"
#include "world/VoxelRaycast.hpp"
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
};

enum class AppScreen : u8 {
    MainMenu = 0,
    Loading = 1,
    Playing = 2,
    AnimationEditor = 3,
    SkinEditor = 4,
    AssetBrowser = 5,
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
    void syncTreesWithWorld();
    void updateTrees(f32 dt);
    void growTreesBy(f32 amount);
    void reloadFoliageTextures();
    void spawnTreeEntity(
        const TreePlacement& placement,
        const ColumnCoord& column,
        f32 growth);
    void updateDroppedItems(f32 dt);
    void spawnWoodDrops(const glm::vec3& basePos, const glm::vec2& fallDir, i32 count);
    [[nodiscard]] bool tryChopTargetedTree();
    void handleBlockEditing(f32 dt);
    void tryBreakBlock();
    void tryPlaceBlock();
    void refreshTopDownMap();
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
    bool mapOpen_ = false;
    bool mapDirty_ = true;
    i32 mapBlocksPerPixel_ = 1;
    f32 mapRefreshTimer_ = 0.0f;
    std::vector<u8> mapPixels_;
    i32 timePreset_ = 0; // 0: Day, 1: Sunset, 2: Night
    ChatSystem chat_;
    WorldGenUi worldGenUi_;
    CraftUi craftUi_;
    ColonyUi colonyUi_;
    StorageUi storageUi_;
    SpringSettingsUi springSettingsUi_;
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
    ColonyManager colony_;
    bool restoreMouseAfterChat_ = false;
    bool restoreMouseAfterGenUi_ = false;
    bool restoreMouseAfterCraft_ = false;
    bool restoreMouseAfterColonyUi_ = false;
    bool restoreMouseAfterStorageUi_ = false;
    bool restoreMouseAfterBuildWheel_ = false;
    bool buildMode_ = false;
    bool shovelFlattenMode_ = false;
    bool bKeyHeld_ = false;
    f32 bKeyHoldSec_ = 0.0f;
    f32 digYieldAccum_ = 0.0f;
    bool playerInColonyTerritory_ = false;
    std::optional<StorageCrateHit> targetedCrate_;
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
    std::vector<PendingTreeRegrowth> pendingTreeRegrowth_;
    PlayerMaterials materials_{};
    i32 chiselSizeIndex_ = 2; // 0: 1x (0.08m), 1: 2x (0.22m), 2: 3x (0.42m), 3: 4x (0.68m)
    BuildPieceType activeBuildType_ = BuildPieceType::Floor;
    BuildMaterial activeBuildMaterial_ = BuildMaterial::Wood;
    u8 buildRotOffset_ = 0;
    std::unordered_map<BuildCellKey, BuildPieceData, BuildCellKeyHash> buildPieces_;
    std::unordered_map<BuildCellKey, BuildPieceData, BuildCellKeyHash> savedOverworldBuilds_;
    std::unordered_map<BuildCellKey, entt::entity, BuildCellKeyHash> buildPieceEntities_;
    std::optional<BuildPlacementPreview> buildPreview_;

    bool leftMouseHeld_ = false;
    bool rightMouseHeld_ = false;
    f32 breakCooldown_ = 0.0f;
    f32 placeCooldown_ = 0.0f;
    std::optional<RaycastHit> targetedHit_;
    std::optional<TerrainRaycastHit> terrainHit_;
    f32 terraformBrushRadius_ = 2.8f;

    // -------------------------------------------------------------------------
    // CRITICAL RAII DECLARATION ORDER:
    // Destroyed in reverse order:
    //   1. world_    (stops & joins ChunkWorkerPool std::jthreads first)
    //   2. registry_ (frees ChunkGpuMesh GL handles while GL context is alive)
    //   3. renderer_ (frees GL shader programs & VAOs while GL context is alive)
    //   4. glContext_
    //   5. window_
    //   6. sdl_
    // -------------------------------------------------------------------------
    SdlSession sdl_;
    UniqueWindow window_;
    UniqueGlContext glContext_;

    std::unique_ptr<Renderer> renderer_;
    entt::registry registry_;
    entt::entity playerEntity_{entt::null};
    std::unique_ptr<World> world_;
};

} // namespace voxel
