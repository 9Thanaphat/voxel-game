#pragma once

#include "core/Types.hpp"
#include "gfx/GlHandle.hpp"
#include "world/AnimationSystem.hpp"
#include "world/BuildSystem.hpp"
#include "world/ClayFormingSystem.hpp"
#include "world/KilnSystem.hpp"
#include "world/MeshSlicer.hpp"
#include "world/MobSystem.hpp"
#include "world/Physics.hpp"
#include "world/RiverSystem.hpp"
#include "world/TreeSystem.hpp"
#include "world/FelledLogSystem.hpp"

#include <glm/gtc/matrix_transform.hpp>
#include <glm/vec3.hpp>

#include <array>
#include <cmath>
#include <vector>

namespace voxel {

struct Transform {
    glm::vec3 position{0.0f, 0.0f, 0.0f}; // Eye/camera world position
    f32 yawDeg = -90.0f;
    f32 pitchDeg = -20.0f;

    [[nodiscard]] glm::vec3 forward() const noexcept {
        const f32 yaw = glm::radians(yawDeg);
        const f32 pitch = glm::radians(pitchDeg);
        return glm::normalize(glm::vec3{
            std::cos(yaw) * std::cos(pitch),
            std::sin(pitch),
            std::sin(yaw) * std::cos(pitch),
        });
    }

    [[nodiscard]] glm::vec3 forwardXZ() const noexcept {
        const f32 yaw = glm::radians(yawDeg);
        return glm::normalize(glm::vec3{std::cos(yaw), 0.0f, std::sin(yaw)});
    }

    [[nodiscard]] glm::vec3 right() const noexcept {
        return glm::normalize(glm::cross(forward(), glm::vec3{0.0f, 1.0f, 0.0f}));
    }

    [[nodiscard]] glm::vec3 rightXZ() const noexcept {
        return glm::normalize(glm::cross(forwardXZ(), glm::vec3{0.0f, 1.0f, 0.0f}));
    }
};

struct Camera {
    f32 fovDeg = 70.0f;
    f32 nearPlane = 0.1f;
    f32 farPlane = 1600.0f;

    [[nodiscard]] glm::mat4 viewMatrix(const Transform& t) const noexcept {
        return glm::lookAt(t.position, t.position + t.forward(), glm::vec3{0.0f, 1.0f, 0.0f});
    }

    [[nodiscard]] glm::mat4 projectionMatrix(f32 aspect) const noexcept {
        return glm::perspective(glm::radians(fovDeg), aspect, nearPlane, farPlane);
    }
};

inline constexpr std::array<BlockId, 10> kHotbarBlocks = {{
    BlockId::Air,
    BlockId::Air,
    BlockId::Air,
    BlockId::Air,
    BlockId::Air,
    BlockId::Air,
    BlockId::Air,
    BlockId::Air,
    BlockId::Air,
    BlockId::Air,
}};

struct PlayerVitals {
    f32 health = 100.0f;
    f32 maxHealth = 100.0f;
    f32 hunger = 100.0f;
    f32 maxHunger = 100.0f;
    f32 stamina = 100.0f;
    f32 maxStamina = 100.0f;
    f32 staminaRegenDelay = 0.0f;
    f32 hurtFlash = 0.0f;
    bool exhausted = false; // Auto-set when stamina hits ~0; clears at >= 18
};

struct CarriedLogSlot {
    TreeSpecies species = TreeSpecies::Oak;
    u32 treeSeed = 0U;
    f32 radius = 0.24f;
    f32 length = 1.9f;
};

struct PlayerController {
    PlayerBody body{};
    PhysicsParams physics{};
    PlayerVitals vitals{};
    std::array<CarriedLogSlot, 1> carriedLogs{};
    i32 carriedLogCount = 0;
    bool flyMode = false;
    bool thirdPerson = false;
    f32 walkPhase = 0.0f;
    f32 walkBlend = 0.0f;
    f32 actionPhase = 0.0f;
    f32 actionBlend = 0.0f;
    HoldStyle holdStyle = HoldStyle::Empty;
    SwingState swing{};
    f32 flySpeed = 24.0f;
    f32 flyFastMultiplier = 2.5f;
    f32 mouseSensitivity = 0.12f;
    f32 reachDistance = 6.5f;
    u32 hotbarIndex = 0;

    [[nodiscard]] BlockId selectedBlock() const noexcept {
        return kHotbarBlocks[hotbarIndex % kHotbarBlocks.size()];
    }
};

struct ChunkTag {
    ChunkCoord coord{};
};

struct SpringHeadVisual {
    glm::vec3 position{};
    bool active = false;
};

/// Tag for an Overworld Valheim-style heightmap chunk entity.
struct TerrainChunkTag {
    ColumnCoord coord{};
    f32 minHeight = 0.0f;
    f32 maxHeight = 0.0f;
    std::vector<SpringHeadVisual> springHeads;
};

/// Tag for a 3D voxel chunk rendered as a smooth Surface Nets terrain mesh.
struct TerrainChunk3DTag {
    ChunkCoord coord{};
};

/// Move-only GPU buffers for one draw (VAO + VBO + EBO).
struct GpuSubMesh {
    gl::VertexArray vao;
    gl::Buffer vbo;
    gl::Buffer ebo;
    u32 indexCount = 0;

    [[nodiscard]] bool empty() const noexcept { return indexCount == 0; }
};

/// Move-only GPU mesh owned by a chunk entity on the main OpenGL thread.
/// Opaque geometry is drawn first; water is drawn later in a blended pass.
struct ChunkGpuMesh {
    GpuSubMesh opaque;
    GpuSubMesh water;

    [[nodiscard]] bool empty() const noexcept { return opaque.empty() && water.empty(); }
};

/// Move-only GPU mesh owned by an Overworld heightmap chunk entity.
struct TerrainChunkGpuMesh {
    GpuSubMesh terrain;
    GpuSubMesh water;

    [[nodiscard]] bool empty() const noexcept { return terrain.empty() && water.empty(); }
};

/// Move-only GPU ribbon mesh for flowing mountain rivers & waterfalls in one 512x512 region.
struct RiverRegionTag {
    RegionCoord coord{};
    glm::vec3 boundsMin{0.0f};
    glm::vec3 boundsMax{0.0f};
};

struct RiverGpuMesh {
    gl::VertexArray vao;
    gl::Buffer vbo;
    gl::Buffer ebo;
    u32 indexCount = 0;

    [[nodiscard]] bool empty() const noexcept { return indexCount == 0; }
};

struct BuildPieceGpuMesh {
    gl::VertexArray vao;
    gl::Buffer vbo;
    gl::Buffer ebo;
    u32 indexCount = 0;

    [[nodiscard]] bool empty() const noexcept { return indexCount == 0; }
};

/// Move-only GPU mesh storing a sliced object split into outer shell (bark) and fresh-cut cap (heartwood).
struct SlicedMeshGpu {
    GpuSubMesh outer;
    GpuSubMesh cap;

    [[nodiscard]] bool empty() const noexcept { return outer.empty() && cap.empty(); }
};

struct TreeEntity {
    u64 key = 0;
    u64 treeSeed = 0;
    ColumnCoord column{};
    TreeSpecies species = TreeSpecies::Oak;
    glm::vec3 basePos{0.0f};
    f32 scale = 1.0f;
    f32 yawRad = 0.0f;

    // Continuous procedural growth state. The skeleton is rebuilt in stages and
    // cached on the main thread; workers never see this component.
    f32 growth = 1.0f;
    f32 growthRate = 0.012f;
    f32 skeletonGrowth = -1.0f;
    TreeSkeleton skeleton{};

    i32 hp = 3;
    i32 maxHp = 3;
    i32 woodYield = 3;
    f32 shakeTimer = 0.0f;
    bool falling = false;
    f32 fallProgress = 0.0f;
    glm::vec2 fallDir{1.0f, 0.0f};
    bool hasChopNotch = false;
    f32 chopHeightLocal = 1.05f;
    glm::vec2 chopDirXZ{1.0f, 0.0f}; // Outward normal toward the player's primary axe cut
    struct ChopNotchSlot {
        bool active = false;
        glm::vec2 dirXZ{1.0f, 0.0f};
        f32 heightLocal = 1.05f;
        i32 hits = 0;
    };
    ChopNotchSlot chopNotches[2]{};
    bool hasSlicedTrunk = false;
    SlicedMeshGpu slicedTrunkMesh{};
    bool hasVoxelTrunk = false;
    f32 voxelTrunkHeight = 0.0f;
    BuildPieceData voxelTrunk{};
    BuildPieceGpuMesh voxelTrunkMesh{};
    LightSample light = packLight(0, 0, 0, 15);
};

/// Leftover fresh-cut stump rendered after felling a tree (uses Chisel voxel volume!).
struct TreeStumpEntity {
    glm::vec3 basePos{0.0f};
    f32 radius = 0.28f;
    f32 height = 0.72f;
    i32 hp = 4;
    f32 shakeTimer = 0.0f;
    TreeSpecies species = TreeSpecies::Oak;
    u32 treeSeed = 0U;
    bool hasVoxelStump = false;
    BuildPieceData voxelStump{};
    BuildPieceGpuMesh voxelStumpMesh{};
    bool hasSlicedMesh = false;
    SlicedMeshGpu slicedMesh{};
    LightSample light = packLight(0, 0, 0, 15);
};

struct FelledLogEntity {
    FelledLog log{};
    LightSample light = packLight(0, 0, 0, 15);
    bool hasCanopy = false;
    TreeSkeleton canopySkeleton{};
    f32 canopyYawRad = 0.0f;
    f32 canopyGrowth = 1.0f;
    bool hasSlicedMesh = false;
    SliceMesh slicedCpu{};
    SlicedMeshGpu slicedMesh{};
    bool hasCutNotch = false;
    glm::vec2 localNotchDirXZ{1.0f, 0.0f};
    f32 localNotchY = 0.0f;
};

struct DroppedItem {
    BlockId block = BlockId::Wood;
    ResourceId resource = ResourceId::None; // If != None, overrides blockToResource()
    i32 amount = 1;
    glm::vec3 position{0.0f};
    glm::vec3 velocity{0.0f};
    glm::vec3 scale{0.32f, 0.32f, 0.56f};
    f32 bobPhase = 0.0f;
    f32 yawRad = 0.0f;
    f32 pitchRad = 0.0f;
    f32 rollRad = 0.0f;
    glm::vec3 angularVel{0.0f};
    f32 halfHeight = 0.16f;
    bool onGround = false;
    bool highlighted = false;
    f32 ageSec = 0.0f;
    bool hasSpeciesColor = false;
    TreeSpecies species = TreeSpecies::Oak;
    u32 treeSeed = 0U;
    LightSample light = packLight(0, 0, 0, 15);
};

/// Optional move-only GPU mesh attached to a `DroppedItem` created from Voronoi fracture.
/// Kept as a sibling component so `DroppedItem` remains copyable.
struct DroppedShardMesh {
    SlicedMeshGpu mesh{};
    glm::vec3 outerColor{0.44f, 0.46f, 0.49f};
    glm::vec3 innerColor{0.68f, 0.70f, 0.73f};
};

struct BoulderShardSlot {
    glm::vec3 centroid{0.0f};
    f32 boundingRadius = 0.25f;
    SliceMesh cpuMesh{};
    SlicedMeshGpu gpuMesh{};
};

/// Large world boulder generated across terrain; mining with Pickaxe fractures it
/// progressively shard-by-shard using 3D Voronoi fracture!
struct BoulderEntity {
    u64 key = 0U;
    glm::vec3 basePos{0.0f};
    f32 radius = 1.0f;
    u32 seed = 0U;
    i32 hp = 3;
    i32 maxHp = 3;
    ResourceId dropResource = ResourceId::Stone;
    f32 shakeTimer = 0.0f;
    glm::vec3 outerColor{0.44f, 0.46f, 0.49f};
    glm::vec3 innerColor{0.68f, 0.70f, 0.73f};
    SliceMesh cpuMesh{};
    SlicedMeshGpu gpuMesh{};
    bool fractured = false;
    std::vector<BoulderShardSlot> remainingShards;
    LightSample light = packLight(0, 0, 0, 15);
};

/// Translucent blueprint ghost placed in Build Mode (The Forest style);
/// Wood blueprints require carrying physical logs ([F]) and placing them with [E].
struct BuildBlueprintEntity {
    BuildCellKey key{};
    BuildMaterial material = BuildMaterial::Wood;
    bool hasWoodSpecies = false;
    TreeSpecies woodSpecies = TreeSpecies::Oak;
    u32 woodTreeSeed = 0U;
    std::vector<CarriedLogSlot> depositedLogs;
    glm::vec3 worldCenter{0.0f};
    f32 yawRad = 0.0f;
    i32 requiredCount = 2;
    i32 filledCount = 0;
    f32 stability = 1.0f;
    bool highlighted = false;
};

struct BuildPieceEntity {
    BuildPieceData data{};
    BuildPieceGpuMesh mesh{};
};

struct WoodDebris {
    glm::vec3 position{0.0f};
    glm::vec3 velocity{0.0f};
    glm::vec3 color{0.62f, 0.43f, 0.25f};
    f32 spin = 0.0f;
    f32 ageSec = 0.0f;
    f32 maxAgeSec = 1.6f;
};

/// Intact falling rigid-body voxel chunk detached by chiseling around it
/// (e.g., a circular cutout falling out of a wall as one solid piece!).
struct FallingBuildChunk {
    glm::vec3 position{0.0f};
    glm::vec3 velocity{0.0f};
    glm::vec3 angularVel{0.0f};
    glm::vec3 euler{0.0f};
    f32 yawRad = 0.0f;
    f32 halfHeight = 0.2f;
    glm::vec3 color{0.60f, 0.41f, 0.24f};
    f32 ageSec = 0.0f;
    f32 maxAgeSec = 7.5f;
    BuildPieceGpuMesh mesh{};
};

/// Tag linking a physical NPC capsule entity to its canonical NpcRecord in ColonyManager.
struct ColonistTag {
    u32 npcId = 0U;
};

struct ClayMeshGpu {
    gl::VertexArray vao;
    gl::Buffer vbo;
    gl::Buffer ebo;
    u32 indexCount = 0;
    [[nodiscard]] bool empty() const noexcept { return indexCount == 0U; }
};

struct ClayPlateEntity {
    glm::vec3 basePos{0.0f};
    f32 yawRad = 0.0f;
    std::optional<ClayWorkpiece> work;
    ClayMeshGpu workMesh{};
    ClayMeshGpu layerGhostMesh{};
    bool meshDirty = false;
    LightSample light = packLight(0, 0, 0, 15);
};

struct KilnEntity {
    KilnStation kiln{};
    LightSample light = packLight(0, 0, 0, 15);
};

/// Compact 5-byte soil chemistry state (N, P, K, pH, Salinity).
struct SoilChemistry {
    u8 n        = 140; // Nitrogen (0..255): drives vegetative growth speed
    u8 p        = 120; // Phosphorus (0..255): drives root/grain harvest yield
    u8 k        = 130; // Potassium (0..255): drought resilience & recovery
    u8 ph       = 128; // 0..255 mapped to pH 4.0..9.0 (128 ~= pH 6.5 neutral/ideal)
    u8 salinity = 0;   // 0..255 coastal salt level (>90 severely slows normal crops)

    [[nodiscard]] constexpr f32 phValue() const noexcept {
        return 4.0f + (static_cast<f32>(ph) / 255.0f) * 5.0f;
    }
    [[nodiscard]] constexpr bool phIdeal() const noexcept {
        const f32 v = phValue();
        return v >= 5.5f && v <= 7.5f;
    }
    [[nodiscard]] constexpr bool isSaline() const noexcept {
        return salinity >= 90U;
    }
    [[nodiscard]] constexpr f32 growthMultiplier() const noexcept {
        const f32 nFactor = 0.45f + (static_cast<f32>(n) / 255.0f) * 0.95f;
        const f32 phFactor = phIdeal() ? 1.0f : 0.50f;
        const f32 saltFactor = (salinity >= 140U) ? 0.35f : (salinity >= 90U ? 0.60f : 1.0f);
        return nFactor * phFactor * saltFactor;
    }
    [[nodiscard]] constexpr i32 harvestYield() const noexcept {
        if (p >= 190U) return 4;
        if (p >= 120U) return 3;
        if (p >= 60U)  return 2;
        return 1;
    }
};

/// 1m x 1m grid-snapped tilled farmland plot (dry/wet soil + NPK/pH + crop stage 0..3).
struct FarmlandPlotEntity {
    i32 gx = 0;
    i32 gz = 0;
    glm::vec3 worldPos{0.0f}; // Center (gx + 0.5, groundY, gz + 0.5)
    bool wet = false;
    bool planted = false;
    i32 growthStage = 0;      // 0 = bare/seed, 1 = sprout, 2 = growing, 3 = ripe wheat
    f32 growthSec = 0.0f;
    SoilChemistry soil{};
};

enum class AnimalSpecies : u8 {
    Deer = 0,
    Rabbit = 1,
};

struct AnimalEntity {
    AnimalSpecies species = AnimalSpecies::Deer;
    glm::vec3 position{0.0f};
    glm::vec3 velocity{0.0f};
    f32 yawRad = 0.0f;
    f32 scale = 1.0f;
    i32 animState = 0; // 0=idle, 1=walk, 2=run, 3=eat
    f32 animTime = 0.0f;
    f32 stateTimer = 0.0f;
    glm::vec2 wanderTarget{0.0f};
    f32 speed = 2.0f;
    LightSample light = packLight(0, 0, 0, 15);
};

} // namespace voxel
