#include "world/ColonySystem.hpp"

#include <glm/geometric.hpp>

#include <algorithm>
#include <array>
#include <cmath>

namespace voxel {

namespace {

[[nodiscard]] u32 nextColonyRng(u32& state) noexcept {
    u32 x = (state == 0U) ? 135792468U : state;
    x ^= x << 13U;
    x ^= x >> 17U;
    x ^= x << 5U;
    state = x;
    return x;
}

[[nodiscard]] f32 randF(u32& state, f32 lo, f32 hi) noexcept {
    const f32 t = static_cast<f32>(nextColonyRng(state) & 0x00FFFFFFU) / static_cast<f32>(0x01000000U);
    return lo + t * (hi - lo);
}

[[nodiscard]] i32 randI(u32& state, i32 lo, i32 hiInclusive) noexcept {
    const u32 span = static_cast<u32>(std::max(1, hiInclusive - lo + 1));
    return lo + static_cast<i32>(nextColonyRng(state) % span);
}

constexpr std::array<const char*, 5> kNpcNames = {{
    "Alden",
    "Bram",
    "Clara",
    "Doran",
    "Elena",
}};

constexpr std::array<NpcRole, 5> kInitialRoles = {{
    NpcRole::Lumberjack,
    NpcRole::Lumberjack,
    NpcRole::Miner,
    NpcRole::Farmer,
    NpcRole::Builder,
}};

} // namespace

const char* npcRoleName(NpcRole role) noexcept {
    switch (role) {
        case NpcRole::Lumberjack: return "Lumberjack";
        case NpcRole::Miner:      return "Miner";
        case NpcRole::Farmer:     return "Farmer";
        case NpcRole::Builder:    return "Builder";
        case NpcRole::Idle:       return "Idle";
    }
    return "Idle";
}

glm::vec3 npcRoleColor(NpcRole role) noexcept {
    switch (role) {
        case NpcRole::Lumberjack: return {0.28f, 0.72f, 0.36f}; // Forest Green
        case NpcRole::Miner:      return {0.36f, 0.64f, 0.90f}; // Steel Blue
        case NpcRole::Farmer:     return {0.92f, 0.76f, 0.28f}; // Harvest Gold
        case NpcRole::Builder:    return {0.88f, 0.50f, 0.26f}; // Builder Amber
        case NpcRole::Idle:       return {0.66f, 0.66f, 0.70f}; // Neutral Gray
    }
    return {0.66f, 0.66f, 0.70f};
}

NpcRole nextNpcRole(NpcRole role) noexcept {
    const auto next = (static_cast<u8>(role) + 1U) % 5U;
    return static_cast<NpcRole>(next);
}

const char* npcAiStateName(NpcAiState state) noexcept {
    switch (state) {
        case NpcAiState::Idle:             return "Idle";
        case NpcAiState::MovingToTask:     return "Moving";
        case NpcAiState::Working:          return "Working";
        case NpcAiState::ReturningStorage: return "Returning";
        case NpcAiState::Resting:          return "Resting";
    }
    return "Idle";
}

NpcStats rollNpcStats(u32 seed, NpcRole role) noexcept {
    u32 rng = seed * 2654435761U + 1013904223U;
    NpcStats s{};
    s.maxHp = randI(rng, 85, 125);
    s.hp = s.maxHp;
    s.maxStamina = static_cast<f32>(randI(rng, 85, 120));
    s.stamina = s.maxStamina;
    s.moveSpeed = std::round(randF(rng, 2.4f, 3.6f) * 10.0f) * 0.1f;
    s.workSpeed = std::round(randF(rng, 0.8f, 1.45f) * 100.0f) * 0.01f;
    s.carryCapacity = randI(rng, 12, 24);
    s.woodcuttingSkill = static_cast<u8>(randI(rng, 1, 3));
    s.miningSkill = static_cast<u8>(randI(rng, 1, 3));
    s.farmingSkill = static_cast<u8>(randI(rng, 1, 3));
    s.buildingSkill = static_cast<u8>(randI(rng, 1, 3));

    // Give a small aptitude bump matching initial profession
    if (role == NpcRole::Lumberjack) {
        s.woodcuttingSkill = static_cast<u8>(std::min<i32>(5, s.woodcuttingSkill + 1));
    } else if (role == NpcRole::Miner) {
        s.miningSkill = static_cast<u8>(std::min<i32>(5, s.miningSkill + 1));
    } else if (role == NpcRole::Farmer) {
        s.farmingSkill = static_cast<u8>(std::min<i32>(5, s.farmingSkill + 1));
    } else if (role == NpcRole::Builder) {
        s.buildingSkill = static_cast<u8>(std::min<i32>(5, s.buildingSkill + 1));
    }
    return s;
}

i32 NpcInventory::totalCount() const noexcept {
    i32 total = 0;
    for (const ItemSlot& s : slots) {
        if (!s.empty()) {
            total += s.count;
        }
    }
    return total;
}

i32 NpcInventory::countOf(ResourceId item) const noexcept {
    if (item == ResourceId::None) {
        return 0;
    }
    i32 total = 0;
    for (const ItemSlot& s : slots) {
        if (s.item == item && s.count > 0) {
            total += s.count;
        }
    }
    return total;
}

i32 NpcInventory::addItem(ResourceId item, i32 amount, i32 carryCap) noexcept {
    if (item == ResourceId::None || amount <= 0) {
        return 0;
    }
    const i32 availableCarry = std::max(0, carryCap - totalCount());
    i32 remaining = std::min(amount, availableCarry);
    const i32 target = remaining;
    const i32 cap = std::max(1, maxStackPerSlot);

    for (ItemSlot& s : slots) {
        if (remaining <= 0) {
            break;
        }
        if (s.item == item && s.count < cap) {
            const i32 put = std::min(remaining, cap - s.count);
            s.count += put;
            remaining -= put;
        }
    }

    for (ItemSlot& s : slots) {
        if (remaining <= 0) {
            break;
        }
        if (s.empty()) {
            const i32 put = std::min(remaining, cap);
            s.item = item;
            s.count = put;
            remaining -= put;
        }
    }

    return target - remaining;
}

i32 NpcInventory::transferAllTo(StorageCrate& crate) noexcept {
    i32 movedTotal = 0;
    for (ItemSlot& s : slots) {
        if (s.empty()) {
            continue;
        }
        const i32 stored = crate.addItem(s.item, s.count);
        if (stored > 0) {
            s.count -= stored;
            movedTotal += stored;
            if (s.count <= 0) {
                s.item = ResourceId::None;
                s.count = 0;
            }
        }
    }
    return movedTotal;
}

bool NpcInventory::isEmpty() const noexcept {
    return totalCount() == 0;
}

bool NpcInventory::isFull(i32 carryCap) const noexcept {
    if (totalCount() >= carryCap) {
        return true;
    }
    const i32 cap = std::max(1, maxStackPerSlot);
    for (const ItemSlot& s : slots) {
        if (s.empty() || s.count < cap) {
            return false;
        }
    }
    return true;
}

bool ColonyTerritory::contains(const glm::vec3& worldPos) const noexcept {
    return containsXZ(worldPos.x, worldPos.z);
}

bool ColonyTerritory::containsXZ(f32 wx, f32 wz) const noexcept {
    const f32 dx = wx - centerXZ.x;
    const f32 dz = wz - centerXZ.y;
    return (dx * dx + dz * dz) <= (radius * radius);
}

void ColonyManager::clear() {
    initialized_ = false;
    villageCenter_ = glm::vec3{0.0f};
    territory_ = {};
    stockpileCrateId_ = 0U;
    nextCrateId_ = 1U;
    nextNpcId_ = 1U;
    nextTaskId_ = 1U;
    npcs_.clear();
    crates_.clear();
    treeReservations_.clear();
}

void ColonyManager::initializeVillage(
    const glm::vec3& centerPos,
    f32 territoryRadius,
    i32 worldSeed) {
    clear();

    initialized_ = true;
    villageCenter_ = centerPos;
    territory_ = ColonyTerritory{
        glm::vec2{centerPos.x, centerPos.z},
        std::max(12.0f, territoryRadius),
    };

    // Central shared 9-slot Village Stockpile Crate
    StorageCrate stockpile{};
    stockpile.crateId = nextCrateId_++;
    stockpile.kind = StorageCrateKind::VillageStockpile;
    stockpile.ownerNpcId = 0U;
    stockpile.label = "Village Stockpile";
    stockpile.worldPos = centerPos;
    stockpileCrateId_ = stockpile.crateId;
    crates_.push_back(std::move(stockpile));

    mineMarkerPos_ = centerPos + glm::vec3{-10.0f, 0.0f, -8.0f};
    farmMarkerPos_ = centerPos + glm::vec3{10.0f, 0.0f, -8.0f};
    buildMarkerPos_ = centerPos + glm::vec3{0.0f, 0.0f, 11.0f};

    // Place 5 mock homes around the village plaza with 1 personal 9-slot crate & NPC each
    constexpr std::array<glm::vec3, 5> kHomeOffsets = {{
        {-11.0f, 0.0f,  5.0f},
        { 11.0f, 0.0f,  5.0f},
        {-11.0f, 0.0f, -5.0f},
        { 11.0f, 0.0f, -5.0f},
        {  0.0f, 0.0f, 14.0f},
    }};

    for (std::size_t i = 0; i < kNpcNames.size(); ++i) {
        const u32 npcId = nextNpcId_++;
        const NpcRole role = kInitialRoles[i];
        const glm::vec3 homePos = centerPos + kHomeOffsets[i];

        StorageCrate homeCrate{};
        homeCrate.crateId = nextCrateId_++;
        homeCrate.kind = StorageCrateKind::NpcHomeCrate;
        homeCrate.ownerNpcId = npcId;
        homeCrate.label = std::string(kNpcNames[i]) + "'s Crate";
        homeCrate.worldPos = homePos + glm::vec3{1.4f, 0.0f, 0.0f};
        const u32 homeCrateId = homeCrate.crateId;
        crates_.push_back(std::move(homeCrate));

        NpcRecord npc{};
        npc.npcId = npcId;
        npc.name = kNpcNames[i];
        npc.role = role;
        npc.stats = rollNpcStats(static_cast<u32>(worldSeed) + npcId * 97U, role);
        npc.homePos = homePos;
        npc.lastSafePos = homePos + glm::vec3{0.0f, 0.0f, -2.0f};
        npc.homeCrateId = homeCrateId;
        npc.state = NpcAiState::Idle;
        npc.statusText = (role == NpcRole::Lumberjack) ? "Ready"
            : ((role == NpcRole::Builder) ? "Waiting (Phase 2)" : "Patrolling");
        npcs_.push_back(std::move(npc));
    }
}

NpcRecord* ColonyManager::findNpc(u32 npcId) noexcept {
    for (NpcRecord& npc : npcs_) {
        if (npc.npcId == npcId) {
            return &npc;
        }
    }
    return nullptr;
}

const NpcRecord* ColonyManager::findNpc(u32 npcId) const noexcept {
    for (const NpcRecord& npc : npcs_) {
        if (npc.npcId == npcId) {
            return &npc;
        }
    }
    return nullptr;
}

StorageCrate* ColonyManager::findCrate(u32 crateId) noexcept {
    for (StorageCrate& c : crates_) {
        if (c.crateId == crateId) {
            return &c;
        }
    }
    return nullptr;
}

const StorageCrate* ColonyManager::findCrate(u32 crateId) const noexcept {
    for (const StorageCrate& c : crates_) {
        if (c.crateId == crateId) {
            return &c;
        }
    }
    return nullptr;
}

u32 ColonyManager::addPlayerCrate(const glm::vec3& worldPos, const std::string& label) {
    StorageCrate crate{};
    crate.crateId = nextCrateId_++;
    crate.kind = StorageCrateKind::PlayerCrate;
    crate.ownerNpcId = 0U;
    crate.label = label;
    crate.worldPos = worldPos;
    const u32 id = crate.crateId;
    crates_.push_back(std::move(crate));
    return id;
}

void ColonyManager::setNpcRole(u32 npcId, NpcRole role) {
    NpcRecord* npc = findNpc(npcId);
    if (!npc || npc->role == role) {
        return;
    }
    releaseTreeReservation(npcId);
    npc->role = role;
    npc->currentTask = {};
    npc->state = NpcAiState::Idle;
    npc->plannedPath.clear();
    npc->statusText = (role == NpcRole::Builder) ? "Waiting (Phase 2)" : "Idle";
}

void ColonyManager::toggleNpcStoragePreference(u32 npcId) {
    if (NpcRecord* npc = findNpc(npcId)) {
        npc->preferHomeStorage = !npc->preferHomeStorage;
    }
}

u32 ColonyManager::chooseDepositCrateId(const NpcRecord& npc, ResourceId item) const noexcept {
    const u32 firstId = npc.preferHomeStorage ? npc.homeCrateId : stockpileCrateId_;
    const u32 secondId = npc.preferHomeStorage ? stockpileCrateId_ : npc.homeCrateId;

    if (const StorageCrate* first = findCrate(firstId); first && first->canAccept(item)) {
        return firstId;
    }
    if (const StorageCrate* second = findCrate(secondId); second && second->canAccept(item)) {
        return secondId;
    }
    return 0U;
}

bool ColonyManager::depositNpcInventory(NpcRecord& npc) {
    for (ItemSlot& s : npc.inventory.slots) {
        if (s.empty()) {
            continue;
        }
        // Try primary preferred crate, then fallback crate
        const u32 primaryId = npc.preferHomeStorage ? npc.homeCrateId : stockpileCrateId_;
        const u32 fallbackId = npc.preferHomeStorage ? stockpileCrateId_ : npc.homeCrateId;
        if (StorageCrate* primary = findCrate(primaryId)) {
            const i32 moved = primary->addItem(s.item, s.count);
            s.count -= moved;
        }
        if (s.count > 0) {
            if (StorageCrate* fallback = findCrate(fallbackId)) {
                const i32 moved = fallback->addItem(s.item, s.count);
                s.count -= moved;
            }
        }
        if (s.count <= 0) {
            s.item = ResourceId::None;
            s.count = 0;
        }
    }

    const bool empty = npc.inventory.isEmpty();
    npc.storageFull = !empty;
    if (npc.storageFull) {
        npc.statusText = "Storage Full";
    }
    return empty;
}

bool ColonyManager::tryReserveTree(
    u32 npcId,
    const glm::vec3& npcPos,
    const std::vector<TreeCandidate>& trees,
    ColonyTask& outTask) {
    releaseTreeReservation(npcId);

    f32 bestDistSq = 1.0e12f;
    std::optional<TreeCandidate> best;
    for (const TreeCandidate& tc : trees) {
        if (isTreeReservedByOther(tc.key, npcId)) {
            continue;
        }
        const f32 dx = tc.basePos.x - npcPos.x;
        const f32 dz = tc.basePos.z - npcPos.z;
        const f32 d2 = dx * dx + dz * dz;
        if (d2 < bestDistSq) {
            bestDistSq = d2;
            best = tc;
        }
    }

    if (!best.has_value()) {
        return false;
    }

    treeReservations_[best->key] = npcId;
    outTask = ColonyTask{};
    outTask.taskId = nextTaskId_++;
    outTask.type = ColonyTaskType::ChopTree;
    outTask.requiredRole = NpcRole::Lumberjack;
    outTask.targetPos = best->basePos;
    outTask.targetEntityKey = best->key;
    outTask.active = true;
    return true;
}

void ColonyManager::releaseTreeReservation(u32 npcId) {
    for (auto it = treeReservations_.begin(); it != treeReservations_.end();) {
        if (it->second == npcId) {
            it = treeReservations_.erase(it);
        } else {
            ++it;
        }
    }
}

bool ColonyManager::isTreeReservedByOther(u64 treeKey, u32 npcId) const noexcept {
    const auto it = treeReservations_.find(treeKey);
    return it != treeReservations_.end() && it->second != npcId;
}

i32 ColonyManager::totalResourceCount(ResourceId item) const noexcept {
    i32 total = 0;
    for (const StorageCrate& c : crates_) {
        total += c.countOf(item);
    }
    return total;
}

i32 ColonyManager::activeTaskCount() const noexcept {
    i32 count = 0;
    for (const NpcRecord& npc : npcs_) {
        if (npc.currentTask.active) {
            ++count;
        }
    }
    return count;
}

void ColonyManager::stepAbstractBackground(f32 dt, bool isNight) {
    if (!initialized_ || dt <= 0.0f) {
        return;
    }

    for (NpcRecord& npc : npcs_) {
        npc.abstractAccumSec += dt;
        if (npc.abstractAccumSec < 1.0f) {
            continue;
        }
        const f32 stepSec = npc.abstractAccumSec;
        npc.abstractAccumSec = 0.0f;

        if (isNight || npc.state == NpcAiState::Resting) {
            npc.state = NpcAiState::Resting;
            npc.statusText = isNight ? "Sleeping (Home)" : "Resting (Home)";
            npc.stats.stamina = std::min(npc.stats.maxStamina, npc.stats.stamina + 9.0f * stepSec);
            if (!isNight && npc.stats.stamina >= npc.stats.maxStamina * 0.85f) {
                npc.state = NpcAiState::Idle;
                npc.statusText = "Ready";
            }
            continue;
        }

        if (npc.role != NpcRole::Lumberjack) {
            npc.statusText = (npc.role == NpcRole::Builder)
                ? "Waiting (Phase 2)"
                : ((npc.role == NpcRole::Idle) ? "Idle" : "Patrolling (Away)");
            continue;
        }

        // Abstract woodcutting cycle scaled by stats.workSpeed & moveSpeed
        const f32 speedFactor = std::clamp(npc.stats.workSpeed * (npc.stats.moveSpeed / 2.8f), 0.5f, 3.0f);
        const f32 cycleSec = std::clamp(11.0f / speedFactor, 3.5f, 22.0f);
        npc.workCooldownSec += stepSec;
        npc.state = NpcAiState::Working;
        npc.statusText = "Chopping (Away)";

        if (npc.stats.stamina < npc.stats.maxStamina * 0.18f) {
            static_cast<void>(depositNpcInventory(npc));
            npc.state = NpcAiState::Resting;
            npc.statusText = "Resting (Home)";
            continue;
        }

        while (npc.workCooldownSec >= cycleSec) {
            npc.workCooldownSec -= cycleSec;
            const i32 yield = 2 + static_cast<i32>(npc.stats.woodcuttingSkill / 2U);
            static_cast<void>(npc.inventory.addItem(ResourceId::Wood, yield, npc.stats.carryCapacity));
            npc.stats.stamina = std::max(0.0f, npc.stats.stamina - 12.0f);
            ++npc.stats.woodcuttingXp;
            if (npc.stats.woodcuttingXp >= 10U && npc.stats.woodcuttingSkill < 10U) {
                npc.stats.woodcuttingXp = 0U;
                ++npc.stats.woodcuttingSkill;
            }
            if (npc.inventory.isFull(npc.stats.carryCapacity)) {
                if (!depositNpcInventory(npc)) {
                    npc.state = NpcAiState::Idle;
                    npc.statusText = "Storage Full";
                    break;
                }
            }
        }
    }
}

} // namespace voxel
