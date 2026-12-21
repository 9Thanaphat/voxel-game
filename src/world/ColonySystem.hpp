#pragma once

#include "core/Types.hpp"
#include "world/StorageSystem.hpp"

#include <glm/vec2.hpp>
#include <glm/vec3.hpp>

#include <array>
#include <cstddef>
#include <string>
#include <unordered_map>
#include <vector>

namespace voxel {

enum class NpcRole : u8 {
    Idle = 0,
    Lumberjack = 1,
    Miner = 2,
    Farmer = 3,
    Builder = 4, // Stubbed role for Phase 2 resource-based house/prefab construction
};

[[nodiscard]] const char* npcRoleName(NpcRole role) noexcept;
[[nodiscard]] glm::vec3 npcRoleColor(NpcRole role) noexcept;
[[nodiscard]] NpcRole nextNpcRole(NpcRole role) noexcept;

enum class ColonyTaskType : u8 {
    None = 0,
    ChopTree = 1,
    HaulToStorage = 2,
    RestAtHome = 3,
    MineOre = 4,        // Phase 2 hook
    TendFarm = 5,       // Phase 2 hook
    BuildStructure = 6, // Phase 2 hook
};

enum class NpcAiState : u8 {
    Idle = 0,
    MovingToTask = 1,
    Working = 2,
    ReturningStorage = 3,
    Resting = 4,
};

[[nodiscard]] const char* npcAiStateName(NpcAiState state) noexcept;

struct NpcStats {
    i32 maxHp = 100;
    i32 hp = 100;
    f32 maxStamina = 100.0f;
    f32 stamina = 100.0f;
    f32 moveSpeed = 2.8f;
    f32 workSpeed = 1.0f;
    i32 carryCapacity = 16;
    u8 woodcuttingSkill = 1U;
    u8 miningSkill = 1U;
    u8 farmingSkill = 1U;
    u8 buildingSkill = 1U;
    u16 woodcuttingXp = 0U;
};

[[nodiscard]] NpcStats rollNpcStats(u32 seed, NpcRole role) noexcept;

struct NpcInventory {
    static constexpr std::size_t kMaxSlots = 6;
    std::array<ItemSlot, kMaxSlots> slots{};
    i32 maxStackPerSlot = 8;

    [[nodiscard]] i32 totalCount() const noexcept;
    [[nodiscard]] i32 countOf(ResourceId item) const noexcept;
    /// Adds up to `amount` without exceeding `maxStackPerSlot` or `carryCap`.
    [[nodiscard]] i32 addItem(ResourceId item, i32 amount, i32 carryCap) noexcept;
    /// Moves as many items as fit into `crate`. Returns total items moved.
    i32 transferAllTo(StorageCrate& crate) noexcept;
    [[nodiscard]] bool isEmpty() const noexcept;
    [[nodiscard]] bool isFull(i32 carryCap) const noexcept;
};

struct ColonyTask {
    u64 taskId = 0U;
    ColonyTaskType type = ColonyTaskType::None;
    NpcRole requiredRole = NpcRole::Idle;
    glm::vec3 targetPos{0.0f};
    u64 targetEntityKey = 0U; // TreeEntity::key for ChopTree reservation
    u32 targetCrateId = 0U;
    f32 workTimerSec = 0.0f;
    bool active = false;
};

struct ColonyTerritory {
    glm::vec2 centerXZ{0.0f};
    f32 radius = 28.0f;

    [[nodiscard]] bool contains(const glm::vec3& worldPos) const noexcept;
    [[nodiscard]] bool containsXZ(f32 wx, f32 wz) const noexcept;
};

struct NpcRecord {
    u32 npcId = 1U;
    std::string name;
    NpcRole role = NpcRole::Lumberjack;
    NpcStats stats{};
    NpcInventory inventory{};
    NpcAiState state = NpcAiState::Idle;
    ColonyTask currentTask{};

    glm::vec3 lastSafePos{0.0f};
    glm::vec3 homePos{0.0f};
    u32 homeCrateId = 0U;
    bool preferHomeStorage = false;
    bool storageFull = false;

    f32 workCooldownSec = 0.0f;
    f32 stuckTimerSec = 0.0f;
    f32 abstractAccumSec = 0.0f;
    std::string statusText = "Idle";
    std::vector<glm::vec3> plannedPath;
};

struct TreeCandidate {
    u64 key = 0U;
    glm::vec3 basePos{0.0f};
};

/// Pure-CPU owner of canonical colony state (NPCs, homes, crates, task reservations, territory).
/// Survives chunk unloads and drives Tier 2 abstract background simulation seamlessly.
class ColonyManager {
public:
    void clear();

    void initializeVillage(
        const glm::vec3& centerPos,
        f32 territoryRadius,
        i32 worldSeed);

    [[nodiscard]] bool initialized() const noexcept { return initialized_; }
    [[nodiscard]] const std::string& villageName() const noexcept { return villageName_; }
    [[nodiscard]] const ColonyTerritory& territory() const noexcept { return territory_; }
    [[nodiscard]] u32 stockpileCrateId() const noexcept { return stockpileCrateId_; }
    [[nodiscard]] const glm::vec3& villageCenter() const noexcept { return villageCenter_; }
    [[nodiscard]] const glm::vec3& mineMarkerPos() const noexcept { return mineMarkerPos_; }
    [[nodiscard]] const glm::vec3& farmMarkerPos() const noexcept { return farmMarkerPos_; }
    [[nodiscard]] const glm::vec3& buildMarkerPos() const noexcept { return buildMarkerPos_; }

    [[nodiscard]] std::vector<NpcRecord>& npcs() noexcept { return npcs_; }
    [[nodiscard]] const std::vector<NpcRecord>& npcs() const noexcept { return npcs_; }
    [[nodiscard]] NpcRecord* findNpc(u32 npcId) noexcept;
    [[nodiscard]] const NpcRecord* findNpc(u32 npcId) const noexcept;

    [[nodiscard]] std::vector<StorageCrate>& crates() noexcept { return crates_; }
    [[nodiscard]] const std::vector<StorageCrate>& crates() const noexcept { return crates_; }
    [[nodiscard]] StorageCrate* findCrate(u32 crateId) noexcept;
    [[nodiscard]] const StorageCrate* findCrate(u32 crateId) const noexcept;
    u32 addPlayerCrate(const glm::vec3& worldPos, const std::string& label = "Storage Crate");

    void setNpcRole(u32 npcId, NpcRole role);
    void toggleNpcStoragePreference(u32 npcId);

    /// Picks the best destination crate for an NPC (Stockpile first, fallback Home Crate, or Home first).
    [[nodiscard]] u32 chooseDepositCrateId(const NpcRecord& npc, ResourceId item) const noexcept;
    /// Transfers NPC inventory into Stockpile/Home crate; returns true if inventory emptied.
    bool depositNpcInventory(NpcRecord& npc);

    /// Reserves the nearest unclaimed tree for `npcId`. Returns true on successful claim.
    bool tryReserveTree(u32 npcId, const glm::vec3& npcPos, const std::vector<TreeCandidate>& trees, ColonyTask& outTask);
    void releaseTreeReservation(u32 npcId);
    [[nodiscard]] bool isTreeReservedByOther(u64 treeKey, u32 npcId) const noexcept;

    [[nodiscard]] i32 totalResourceCount(ResourceId item) const noexcept;
    [[nodiscard]] i32 activeTaskCount() const noexcept;

    /// Tier 2 lightweight abstract simulation when village chunks are unloaded or player is in Mine.
    void stepAbstractBackground(f32 dt, bool isNight);

private:
    bool initialized_ = false;
    std::string villageName_ = "Oakridge Village";
    glm::vec3 villageCenter_{0.0f};
    ColonyTerritory territory_{};
    u32 stockpileCrateId_ = 0U;
    glm::vec3 mineMarkerPos_{0.0f};
    glm::vec3 farmMarkerPos_{0.0f};
    glm::vec3 buildMarkerPos_{0.0f};

    u32 nextCrateId_ = 1U;
    u32 nextNpcId_ = 1U;
    u64 nextTaskId_ = 1U;

    std::vector<NpcRecord> npcs_;
    std::vector<StorageCrate> crates_;
    std::unordered_map<u64, u32> treeReservations_; // treeKey -> npcId
};

} // namespace voxel
