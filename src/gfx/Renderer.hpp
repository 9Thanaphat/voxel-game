#pragma once

#include "core/BuildWheelUi.hpp"
#include "core/ChatSystem.hpp"
#include "core/ColonyUi.hpp"
#include "core/CraftUi.hpp"
#include "core/MainMenuUi.hpp"
#include "core/AnimationEditor.hpp"
#include "core/SkinEditor.hpp"
#include "core/AssetBrowser.hpp"
#include "core/StorageUi.hpp"
#include "core/SpringSettingsUi.hpp"
#include "core/WaterwheelUi.hpp"
#include "core/WorldGenUi.hpp"
#include "ecs/Components.hpp"
#include "gfx/GlHandle.hpp"
#include "gfx/TextureLoader.hpp"
#include "gfx/UiFont.hpp"
#include "world/AnimationSystem.hpp"
#include "world/BbModelSystem.hpp"
#include "world/ClayFormingSystem.hpp"
#include "world/ChunkMesher.hpp"
#include "world/ColonySystem.hpp"
#include "world/EarthDemLoader.hpp"
#include "world/Etopo15sTileStore.hpp"
#include "world/HeightmapMesher.hpp"
#include "world/RiverSystem.hpp"
#include "world/WaterwheelSystem.hpp"
#include "world/ToolSystem.hpp"
#include "world/PlayerSkin.hpp"

#include <entt/entt.hpp>
#include <glm/vec3.hpp>

#include <filesystem>
#include <optional>
#include <vector>

namespace voxel {

struct RenderStats {
    u32 chunksTotal = 0;
    u32 chunksDrawn = 0;
    u32 chunksCulled = 0;
    u32 trianglesDrawn = 0;
};

struct DaylightState {
    glm::vec3 skyColor{0.56f, 0.78f, 0.96f};
    glm::vec3 sunDir{0.55f, 0.80f, 0.35f};
    f32 sunIntensity = 1.0f;
    f32 fogStart = 280.0f;
    f32 fogEnd = 510.0f;
    f32 waterLevel = 9.0f;
    f32 snowLevel = 106.0f;
    bool night = false;
    bool showSky = true;
    bool moistureDebug = false;
    f32 probedMoisture = -1.0f;
    f32 rainIntensity = 0.0f;
    bool isMineLayer = false;
    i32 mineFloor = 1;
    const std::vector<glm::vec3>* mineShafts = nullptr;
    const std::vector<glm::vec3>* mineTorches = nullptr;
    std::optional<std::size_t> targetedMineShaft = std::nullopt;
    const char* mineBiomeLabel = nullptr;
};

struct BrushRingOverlay {
    glm::vec3 center{0.0f};
    f32 radius = 2.5f;
    glm::vec3 color{1.0f, 0.88f, 0.35f};
    glm::vec3 normal{0.0f, 1.0f, 0.0f};
};

struct BuildGhostOverlay {
    BuildPieceData piece{};
    bool valid = false;
    bool hasArrowGuide = false;
    glm::vec3 arrowStart{0.0f};
    glm::vec3 arrowEnd{0.0f};
};

struct IsoMapTile {
    i32 gx = 0;
    i32 gz = 0;
    f32 height = 0.0f;
    f32 shade = 1.0f;
    BiomeId biome = BiomeId::Plains;
};

struct IsoMapView {
    f32 centerX = 0.0f;
    f32 centerZ = 0.0f;
    f32 playerX = 0.0f;
    f32 playerZ = 0.0f;
    f32 cellStepMeters = 8.0f;
    f32 seaLevel = 8.0f;
    i32 gridRadius = 24;
    i32 loadedTiles = 0;
    i32 totalTiles = 0;
    const std::vector<IsoMapTile>* tiles = nullptr;
};

struct HotbarHudState {
    PlayerMaterials materials{};
    bool isHeightmap = false;
    bool buildMode = false;
    bool shovelFlattenMode = false;
    i32 chiselSizeIndex = 2; // 0..3 -> 1x, 2x, 3x, 4x
    i32 mineShaftCount = 0;
    i32 torchCount = 0;
    BuildPieceType buildType = BuildPieceType::Floor;
    BuildMaterial buildMaterial = BuildMaterial::Wood;
    const PlayerInventory* inventory = nullptr;
    InventorySlot cursorHeld{};
};

struct PrefabBoundsOverlay {
    glm::vec3 worldMin{0.0f};
    glm::vec3 worldMax{0.0f};
};

struct PlanetOrbitHud {
    f64 altitudeKm = 0.0;
    f64 groundElevM = 0.0;
    f64 latDeg = 0.0;
    f64 lonDeg = 0.0;
    f64 tiltDeg = 0.0;
    f64 headingDeg = 0.0;
    std::size_t leafCount = 0;
    i32 maxDepth = 0;
    u32 triangles = 0;
    bool wireframe = false;
    bool usingDem = false;
    bool surfaceNetsActive = false;
    bool canLand = false;
    bool grounded = false;
    const char* hiDemTileKey = nullptr;
    std::size_t hiDemTileCount = 0;
};

struct PlanetSurfaceOverlay {
    const TerrainChunkGpuMesh* voxelMesh = nullptr;
    const TerrainChunkGpuMesh* skirtMesh = nullptr;
    glm::vec3 patchOffsetRel{0.0f};
    f32 patchAlpha = 0.0f;
    f32 coreHalfExtentM = 64.0f;
    f32 skirtRadiusM = 1800.0f;
    f32 timeSec = 0.0f;
};

/// Main-thread OpenGL 4.6 DSA renderer with 3D view-frustum culling,
/// block selection outline, and HUD crosshair.
/// All methods MUST be called on the thread owning the OpenGL context.
class Renderer {
public:
    explicit Renderer(
        const std::filesystem::path& shaderDir,
        const std::filesystem::path& textureDir);

    void setAnimationLibrary(const AnimationLibrary* library) noexcept { animations_ = library; }
    void setAssetCatalog(const AssetCatalog* catalog) noexcept { assetCatalog_ = catalog; }
    void updateImportedAssets(const AssetCatalog& catalog);
    void renderAssetBrowser(const AssetBrowser& browser,i32 width,i32 height) const;
    void updatePlayerSkin(const PlayerSkin& skin);
    void renderSkinEditor(const SkinEditor& editor,i32 width,i32 height) const;
    void renderAnimationEditor(const AnimationEditor& editor, i32 width, i32 height, const std::string& number,
        std::optional<std::size_t> imported = std::nullopt) const;
    void renderIsoMapPreview(const IsoMapView& view, i32 width, i32 height) const;
    void uploadPlanetDemTexture(const EarthDemSource& dem);
    void uploadPlanetHiDemTile(const Etopo15sTile& tile);
    void clearPlanetHiDemTile() noexcept;
    void renderPlanetOrbit(
        const TerrainChunkGpuMesh& planetMesh,
        const glm::mat4& viewProj,
        const glm::vec3& planetCenterRel,
        const glm::vec3& cameraRelPos,
        const glm::vec3& sunDir,
        const PlanetOrbitHud& hud,
        i32 width,
        i32 height,
        const PlanetSurfaceOverlay* surfaceOverlay = nullptr) const;

    /// Re-reads assets/textures/foliage_*.png and re-uploads the texture array (F5).
    void reloadFoliageTextures();

    /// Uploads CPU-generated chunk mesh data into immutable GPU buffers (DSA).
    [[nodiscard]] ChunkGpuMesh uploadChunkMesh(const ChunkMeshData& meshData) const;

    /// Uploads CPU-generated Valheim-style heightmap terrain mesh into GPU buffers (DSA).
    [[nodiscard]] TerrainChunkGpuMesh uploadTerrainMesh(const TerrainMeshData& meshData) const;

    /// Uploads a flowing river/waterfall ribbon mesh into GPU buffers (DSA).
    [[nodiscard]] RiverGpuMesh uploadRiverMesh(const RiverRibbonMeshData& meshData) const;

    /// Uploads a carved 0.125m micro-voxel build piece mesh into GPU buffers (DSA).
    [[nodiscard]] BuildPieceGpuMesh uploadBuildPieceMesh(const BuildPieceMeshData& meshData) const;
    [[nodiscard]] SlicedMeshGpu uploadSlicedMesh(const SliceMesh& meshData) const;
    [[nodiscard]] ClayMeshGpu uploadClayMesh(const ClayMeshData& meshData) const;

    /// Uploads or updates the 2D RGBA8 top-down map texture on the main thread.
    void updateMapTexture(i32 width, i32 height, const u8* rgbaPixels);

    /// Renders all visible chunk entities, overlays, map, and chat/command UI.
    RenderStats renderFrame(
        const entt::registry& registry,
        entt::entity cameraEntity,
        i32 viewportWidth,
        i32 viewportHeight,
        bool wireframe,
        std::optional<glm::ivec3> selectedBlock = std::nullopt,
        bool drawCrosshair = true,
        bool drawMap = false,
        const DaylightState& daylight = {},
        const ChatSystem* chat = nullptr,
        f64 nowSec = 0.0,
        bool drawMobPaths = true,
        const WorldGenUi* worldGenUi = nullptr,
        std::optional<BrushRingOverlay> brushRing = std::nullopt,
        const CraftUi* craftUi = nullptr,
        std::optional<BuildGhostOverlay> buildGhost = std::nullopt,
        const HotbarHudState* hotbarHud = nullptr,
        const MainMenuUi* mainMenuUi = nullptr,
        std::optional<PrefabBoundsOverlay> prefabBounds = std::nullopt,
        bool prefabEditorMode = false,
        bool renderWorldScene = true,
        const LoadingOverlayState* loadingOverlay = nullptr,
        const ColonyManager* colony = nullptr,
        const ColonyUi* colonyUi = nullptr,
        const StorageUi* storageUi = nullptr,
        std::optional<u32> targetedCrateId = std::nullopt,
        const char* clockText = nullptr,
        const BuildWheelUi* buildWheelUi = nullptr,
        const SpringSettingsUi* springSettingsUi = nullptr,
        const std::vector<WaterwheelState>* waterwheels = nullptr,
        const WaterwheelUi* waterwheelUi = nullptr,
        std::optional<WaterwheelState> waterwheelGhost = std::nullopt) const;

private:
    void setSkinNode(i32 node) const;
    gl::Texture playerSkinTexture_;
    GLint locUsePlayerSkin_=-1, locSkinNode_=-1, locEntitySurfacePattern_=-1;
    const AnimationLibrary* animations_ = nullptr;
    const AssetCatalog* assetCatalog_ = nullptr;
    struct WaterDraw {
        const GpuSubMesh* mesh;
        glm::vec3 origin;
        f32 distSq;
    };

    struct BranchInstanceData {
        glm::vec4 startRadius{0.0f}; // xyz = world start, w = start radius
        glm::vec4 endRadius{0.0f};   // xyz = world end, w = end radius
        glm::vec4 colorPhase{1.0f};  // rgb = bark color, a = wind phase
        glm::vec4 light{0.0f};       // rgb = block light, a = sky light
        glm::vec4 chop{0.0f};        // notch 1: x,z = cut dir XZ, y = cut world Y, w = notch progress [0..1]
        glm::vec4 chop2{0.0f};       // notch 2: second angle chop for multi-side chopping!
    };

    struct FoliageInstanceData {
        glm::vec4 centerRadius{0.0f};   // xyz = world cluster center, w = radius
        glm::vec4 crownRotation{0.0f};  // xyz = world crown center, w = yaw rotation
        glm::vec4 colorShade{1.0f};     // rgb = optional painted tint, a = inner AO shade
        glm::vec4 light{0.0f};          // rgb = block light, a = sky light
        glm::vec4 misc{0.0f};           // x = wind phase, y = species layer, z = variant
    };

    struct InstancedTreeMesh {
        gl::VertexArray vao;
        gl::Buffer vbo;
        gl::Buffer ebo;
        gl::Buffer instanceVbo;
        u32 indexCount = 0;
        u32 instanceCapacity = 0;
    };

    static void uploadSubMesh(
        GpuSubMesh& out,
        const std::vector<PackedVoxelVertex>& vertices,
        const std::vector<u32>& indices);

    static void uploadTerrainSubMesh(
        GpuSubMesh& out,
        const std::vector<TerrainVertex>& vertices,
        const std::vector<u32>& indices);

    [[nodiscard]] gl::Texture buildFoliageArray() const;

    gl::Program voxelProgram_;
    GLint locViewProj_ = -1;
    GLint locChunkOrigin_ = -1;
    GLint locCameraPos_ = -1;
    GLint locSkyColor_ = -1;
    GLint locSunDir_ = -1;
    GLint locSunIntensity_ = -1;
    GLint locFogStart_ = -1;
    GLint locFogEnd_ = -1;
    GLint locAlpha_ = -1;
    GLint locVoxelLightSpace_ = -1;
    GLint locVoxelShadowsEnabled_ = -1;
    f32 waterAlpha_ = 0.6f;

    gl::Program overlayProgram_;
    GLint locOverlayMvp_ = -1;
    GLint locOverlayColor_ = -1;
    gl::VertexArray boxVao_;
    gl::Buffer boxVbo_;
    gl::VertexArray crosshairVao_;
    gl::Buffer crosshairVbo_;

    gl::Program mapProgram_;
    GLint locMapMvp_ = -1;
    gl::VertexArray mapQuadVao_;
    gl::Buffer mapQuadVbo_;
    gl::VertexArray arrowVao_;
    gl::Buffer arrowVbo_;
    gl::Texture mapTexture_;
    i32 mapTexWidth_ = 0;
    i32 mapTexHeight_ = 0;

    gl::Program textProgram_;
    GLint locTextViewport_ = -1;
    UiFontAtlas uiFont_;
    gl::Texture fontTexture_;
    gl::VertexArray textVao_;
    gl::Buffer textVbo_;

    gl::Program entityProgram_;
    GLint locEntityViewProj_ = -1;
    GLint locEntityModel_ = -1;
    GLint locEntityColor_ = -1;
    GLint locEntityCameraPos_ = -1;
    GLint locEntitySkyColor_ = -1;
    GLint locEntitySunDir_ = -1;
    GLint locEntitySunIntensity_ = -1;
    GLint locEntityFogStart_ = -1;
    GLint locEntityFogEnd_ = -1;
    GLint locEntityBlockLight_ = -1;
    GLint locEntitySkyLight_ = -1;
    GLint locEntityLightSpace_ = -1;
    GLint locEntityShadowsEnabled_ = -1;
    gl::VertexArray cubeVao_;
    gl::Buffer cubeVbo_;
    gl::VertexArray capsuleVao_;
    gl::Buffer capsuleVbo_;
    u32 capsuleVertCount_ = 0;
    gl::VertexArray pathVao_;
    gl::Buffer pathVbo_;

    mutable std::vector<WaterDraw> waterDraws_;
    mutable std::vector<WaterDraw> terrainWaterDraws_;

    gl::Program skyProgram_;
    gl::VertexArray skyVao_;
    gl::Program terrainProgram_;
    GLint locTerrainViewProj_ = -1;
    GLint locTerrainChunkOrigin_ = -1;
    GLint locTerrainCameraPos_ = -1;
    GLint locTerrainSkyColor_ = -1;
    GLint locTerrainSunDir_ = -1;
    GLint locTerrainSunIntensity_ = -1;
    GLint locTerrainFogStart_ = -1;
    GLint locTerrainFogEnd_ = -1;
    GLint locTerrainWaterLevel_ = -1;
    GLint locTerrainSnowLevel_ = -1;
    GLint locTerrainTimeSec_ = -1;
    GLint locTerrainIsWaterPass_ = -1;
    GLint locTerrainLightSpace_ = -1;
    GLint locTerrainShadowsEnabled_ = -1;
    GLint locTerrainLowPolyAmount_ = -1;
    GLint locTerrainMoistureDebug_ = -1;
    GLint locTerrainIsMinePass_ = -1;
    GLint locTerrainPointLightCount_ = -1;
    GLint locTerrainPointLights_ = -1;
    GLint locTerrainPointLightColors_ = -1;

    gl::Program shadowTerrainProgram_;
    GLint locShadowTerrainLightSpace_ = -1;
    GLint locShadowTerrainChunkOrigin_ = -1;

    gl::VertexArray brushRingVao_;
    gl::Buffer brushRingVbo_;
    u32 brushRingVertCount_ = 0;

    struct BuildUnitMesh {
        gl::VertexArray vao;
        gl::Buffer vbo;
        u32 vertexCount = 0;
    };
    std::array<BuildUnitMesh, 8> buildMeshes_;
    std::array<std::array<BuildUnitMesh, 5>, 4> toolMeshes_;
    std::vector<BuildUnitMesh> importedMeshes_;
    [[nodiscard]] const BuildUnitMesh* importedTool(ToolType tool) const noexcept;

    gl::Program riverProgram_;
    GLint locRiverViewProj_ = -1;
    GLint locRiverCameraPos_ = -1;
    GLint locRiverSkyColor_ = -1;
    GLint locRiverSunDir_ = -1;
    GLint locRiverSunIntensity_ = -1;
    GLint locRiverFogStart_ = -1;
    GLint locRiverFogEnd_ = -1;
    GLint locRiverTimeSec_ = -1;

    std::filesystem::path foliageTextureDir_;
    gl::Texture foliageArray_;
    gl::Program treeProgram_;
    GLint locTreeViewProj_ = -1;
    GLint locTreeTimeSec_ = -1;
    GLint locTreeCameraPos_ = -1;
    GLint locTreeSkyColor_ = -1;
    GLint locTreeSunDir_ = -1;
    GLint locTreeSunIntensity_ = -1;
    GLint locTreeFogStart_ = -1;
    GLint locTreeFogEnd_ = -1;
    GLint locTreeLightSpace_ = -1;
    GLint locTreeShadowsEnabled_ = -1;
    GLint locTreeIsFoliage_ = -1;
    mutable InstancedTreeMesh branchMesh_;
    mutable InstancedTreeMesh foliageMesh_;
    mutable std::vector<BranchInstanceData> branchInstances_;
    mutable std::vector<FoliageInstanceData> foliageInstances_;

    static constexpr i32 kShadowMapSize = 2048;
    gl::Program shadowProgram_;
    GLint locShadowLightSpace_ = -1;
    GLint locShadowChunkOrigin_ = -1;
    gl::Program shadowTreeProgram_;
    GLint locShadowTreeLightSpace_ = -1;
    GLint locShadowTreeTimeSec_ = -1;
    GLint locShadowTreeIsFoliage_ = -1;
    gl::Framebuffer shadowFbo_;
    gl::Texture shadowDepthTex_;

    struct BbModelGpu {
        BbModel cpu;
        gl::VertexArray vao;
        gl::Buffer vbo;
        gl::Buffer ebo;
        gl::Texture texture;
        u32 indexCount = 0;
        std::array<i32, 4> stateAnimIdx{{-1, -1, -1, -1}}; // idle, walk, run, eat
        [[nodiscard]] bool valid() const noexcept { return indexCount > 0U && texture.id() != 0U; }
    };
    gl::Program animalProgram_;
    GLint locAnimalViewProj_ = -1;
    GLint locAnimalModel_ = -1;
    GLint locAnimalBones_ = -1;
    GLint locAnimalTex_ = -1;
    GLint locAnimalCameraPos_ = -1;
    GLint locAnimalSkyColor_ = -1;
    GLint locAnimalSunDir_ = -1;
    GLint locAnimalSunIntensity_ = -1;
    GLint locAnimalFogStart_ = -1;
    GLint locAnimalFogEnd_ = -1;
    GLint locAnimalSkyLight_ = -1;
    GLint locAnimalBlockLight_ = -1;
    std::array<BbModelGpu, 2> animalModels_; // 0=Deer, 1=Rabbit
    mutable std::vector<glm::mat4> animalBoneScratch_;

    gl::Program clayProgram_;
    GLint locClayViewProj_ = -1;
    GLint locClayModel_ = -1;
    GLint locClayBaseColor_ = -1;
    GLint locClayAlpha_ = -1;
    GLint locClayCameraPos_ = -1;
    GLint locClaySkyColor_ = -1;
    GLint locClaySunDir_ = -1;
    GLint locClaySunIntensity_ = -1;
    GLint locClayFogStart_ = -1;
    GLint locClayFogEnd_ = -1;
    std::array<ClayMeshGpu, kClayRecipeCount> clayGhostMeshes_{};

    gl::Program planetProgram_;
    GLint locPlanetViewProj_ = -1;
    GLint locPlanetOffset_ = -1;
    GLint locPlanetCameraRelPos_ = -1;
    GLint locPlanetSunDir_ = -1;
    GLint locPlanetIsWaterPass_ = -1;
    GLint locPlanetWireframe_ = -1;
    GLint locPlanetHasDemTex_ = -1;
    GLint locPlanetAltitudeKm_ = -1;
    GLint locPlanetDemMinElev_ = -1;
    GLint locPlanetDemMaxElev_ = -1;
    GLint locPlanetDemTex_ = -1;
    GLint locPlanetHasHiDemTex_ = -1;
    GLint locPlanetHiDemBounds_ = -1;
    GLint locPlanetHiDemTex_ = -1;
    GLint locPlanetPatchActive_ = -1;
    GLint locPlanetPatchCenterRel_ = -1;
    GLint locPlanetCoreHideRadius_ = -1;
    gl::Texture planetDemTex_;
    gl::Texture planetHiDemTex_;
    glm::vec4 planetHiDemBounds_{0.0f};
    u64 planetHiDemUploadedGen_ = 0U;
    bool planetHiDemUploaded_ = false;
    f32 planetDemMinElev_ = -11000.0f;
    f32 planetDemMaxElev_ = 8850.0f;
    bool planetDemUploaded_ = false;

    gl::Program planetSurfaceProgram_;
    GLint locPSurfViewProj_ = -1;
    GLint locPSurfPatchOffset_ = -1;
    GLint locPSurfPlanetCenter_ = -1;
    GLint locPSurfCameraRelPos_ = -1;
    GLint locPSurfSunDir_ = -1;
    GLint locPSurfPatchAlpha_ = -1;
    GLint locPSurfSkirtRadius_ = -1;
    GLint locPSurfCoreHalfExtent_ = -1;
    GLint locPSurfTimeSec_ = -1;
    GLint locPSurfIsWaterPass_ = -1;
    GLint locPSurfWireframe_ = -1;

    glm::vec3 skyColor_{0.56f, 0.78f, 0.96f};
};

} // namespace voxel
