#include "world/InventorySystem.hpp"

#include <algorithm>

namespace voxel {

const char* inventoryItemName(InventoryItemId id) noexcept {
    switch (id) {
        case InventoryItemId::Wood:         return "Wood";
        case InventoryItemId::Stone:        return "Stone";
        case InventoryItemId::Dirt:         return "Dirt";
        case InventoryItemId::CopperOre:    return "Copper Ore";
        case InventoryItemId::IronOre:      return "Iron Ore";
        case InventoryItemId::GoldOre:      return "Gold Ore";
        case InventoryItemId::Food:         return "Food";
        case InventoryItemId::Torch:        return "Torch";
        case InventoryItemId::MineShaft:    return "Mine Shaft";
        case InventoryItemId::StorageCrate: return "Storage Crate";
        case InventoryItemId::Waterwheel:   return "Waterwheel";
        case InventoryItemId::Stick:        return "Stick";
        case InventoryItemId::Flint:        return "Flint";
        case InventoryItemId::Coal:         return "Coal";
        case InventoryItemId::TinOre:       return "Tin Ore";
        case InventoryItemId::SilverOre:    return "Silver Ore";
        case InventoryItemId::None:         return "Empty";
    }
    return "Empty";
}

const char* inventoryItemShortCode(InventoryItemId id) noexcept {
    switch (id) {
        case InventoryItemId::Wood:         return "WOD";
        case InventoryItemId::Stone:        return "STN";
        case InventoryItemId::Dirt:         return "DRT";
        case InventoryItemId::CopperOre:    return "COP";
        case InventoryItemId::IronOre:      return "IRN";
        case InventoryItemId::GoldOre:      return "GLD";
        case InventoryItemId::Food:         return "FOD";
        case InventoryItemId::Torch:        return "TRC";
        case InventoryItemId::MineShaft:    return "SHF";
        case InventoryItemId::StorageCrate: return "BOX";
        case InventoryItemId::Waterwheel:   return "WHL";
        case InventoryItemId::Stick:        return "STK";
        case InventoryItemId::Flint:        return "FLN";
        case InventoryItemId::Coal:         return "COL";
        case InventoryItemId::TinOre:       return "TIN";
        case InventoryItemId::SilverOre:    return "SLV";
        case InventoryItemId::None:         return "";
    }
    return "";
}

glm::vec3 inventoryItemSwatchColor(InventoryItemId id) noexcept {
    switch (id) {
        case InventoryItemId::Wood:         return {0.58f, 0.38f, 0.20f};
        case InventoryItemId::Stone:        return {0.52f, 0.55f, 0.60f};
        case InventoryItemId::Dirt:         return {0.44f, 0.30f, 0.18f};
        case InventoryItemId::CopperOre:    return {0.88f, 0.46f, 0.20f};
        case InventoryItemId::IronOre:      return {0.72f, 0.80f, 0.90f};
        case InventoryItemId::GoldOre:      return {0.36f, 0.92f, 0.96f};
        case InventoryItemId::Food:         return {0.52f, 0.78f, 0.34f};
        case InventoryItemId::Torch:        return {0.98f, 0.72f, 0.24f};
        case InventoryItemId::MineShaft:    return {0.62f, 0.68f, 0.78f};
        case InventoryItemId::StorageCrate: return {0.68f, 0.50f, 0.28f};
        case InventoryItemId::Waterwheel:   return {0.74f, 0.56f, 0.32f};
        case InventoryItemId::Stick:        return {0.48f, 0.31f, 0.16f};
        case InventoryItemId::Flint:        return {0.22f, 0.24f, 0.29f};
        case InventoryItemId::Coal:         return {0.14f, 0.15f, 0.17f};
        case InventoryItemId::TinOre:       return {0.62f, 0.64f, 0.68f};
        case InventoryItemId::SilverOre:    return {0.82f, 0.88f, 0.96f};
        case InventoryItemId::None:         return {0.20f, 0.20f, 0.22f};
    }
    return {0.20f, 0.20f, 0.22f};
}

InventoryItemId resourceToInventoryItem(ResourceId res) noexcept {
    switch (res) {
        case ResourceId::Wood:      return InventoryItemId::Wood;
        case ResourceId::Stone:     return InventoryItemId::Stone;
        case ResourceId::Dirt:      return InventoryItemId::Dirt;
        case ResourceId::CopperOre: return InventoryItemId::CopperOre;
        case ResourceId::IronOre:   return InventoryItemId::IronOre;
        case ResourceId::GoldOre:   return InventoryItemId::GoldOre;
        case ResourceId::Food:      return InventoryItemId::Food;
        case ResourceId::Stick:     return InventoryItemId::Stick;
        case ResourceId::Flint:     return InventoryItemId::Flint;
        case ResourceId::WoodPlank: return InventoryItemId::Wood;
        case ResourceId::Coal:      return InventoryItemId::Coal;
        case ResourceId::TinOre:    return InventoryItemId::TinOre;
        case ResourceId::SilverOre: return InventoryItemId::SilverOre;
        case ResourceId::None:      return InventoryItemId::None;
    }
    return InventoryItemId::None;
}

ResourceId inventoryItemToResource(InventoryItemId id) noexcept {
    switch (id) {
        case InventoryItemId::Wood:      return ResourceId::Wood;
        case InventoryItemId::Stone:     return ResourceId::Stone;
        case InventoryItemId::Dirt:      return ResourceId::Dirt;
        case InventoryItemId::CopperOre: return ResourceId::CopperOre;
        case InventoryItemId::IronOre:   return ResourceId::IronOre;
        case InventoryItemId::GoldOre:   return ResourceId::GoldOre;
        case InventoryItemId::Food:      return ResourceId::Food;
        case InventoryItemId::Stick:     return ResourceId::Stick;
        case InventoryItemId::Flint:     return ResourceId::Flint;
        case InventoryItemId::Coal:      return ResourceId::Coal;
        case InventoryItemId::TinOre:    return ResourceId::TinOre;
        case InventoryItemId::SilverOre: return ResourceId::SilverOre;
        default:                         return ResourceId::None;
    }
}

void PlayerInventory::clear() noexcept {
    for (InventorySlot& s : slots_) {
        s.clear();
    }
}

i32 PlayerInventory::countOf(InventoryItemId item) const noexcept {
    if (item == InventoryItemId::None) {
        return 0;
    }
    i32 total = 0;
    for (const InventorySlot& s : slots_) {
        if (s.item == item && s.count > 0) {
            total += s.count;
        }
    }
    return total;
}

i32 PlayerInventory::addItem(InventoryItemId item, i32 amount) noexcept {
    if (item == InventoryItemId::None || amount <= 0) {
        return 0;
    }
    i32 remaining = amount;
    // Pass 1: stack onto existing slots
    for (InventorySlot& s : slots_) {
        if (remaining <= 0) break;
        if (s.item == item && s.count < kMaxStack) {
            const i32 put = std::min(remaining, kMaxStack - s.count);
            s.count += put;
            remaining -= put;
        }
    }
    // Pass 2: occupy empty slots
    for (InventorySlot& s : slots_) {
        if (remaining <= 0) break;
        if (s.empty()) {
            const i32 put = std::min(remaining, kMaxStack);
            s.item = item;
            s.count = put;
            remaining -= put;
        }
    }
    return amount - remaining;
}

bool PlayerInventory::consumeItem(InventoryItemId item, i32 amount) noexcept {
    if (amount <= 0) {
        return true;
    }
    if (item == InventoryItemId::None || countOf(item) < amount) {
        return false;
    }
    i32 remaining = amount;
    for (std::size_t i = kSlotCount; i-- > 0U && remaining > 0;) {
        InventorySlot& s = slots_[i];
        if (s.item == item && s.count > 0) {
            const i32 take = std::min(remaining, s.count);
            s.count -= take;
            remaining -= take;
            if (s.count <= 0) {
                s.clear();
            }
        }
    }
    return true;
}

void PlayerInventory::setItemTotal(InventoryItemId item, i32 total) noexcept {
    if (item == InventoryItemId::None) {
        return;
    }
    const i32 clamped = std::max(0, total);
    const i32 current = countOf(item);
    if (clamped > current) {
        (void)addItem(item, clamped - current);
    } else if (clamped < current) {
        (void)consumeItem(item, current - clamped);
    }
}

void PlayerInventory::clickSlot(std::size_t slotIndex, InventorySlot& cursorHeld) noexcept {
    if (slotIndex >= kSlotCount) {
        return;
    }
    InventorySlot& target = slots_[slotIndex];
    if (cursorHeld.empty()) {
        if (!target.empty()) {
            cursorHeld = target;
            target.clear();
        }
        return;
    }
    if (target.empty()) {
        target = cursorHeld;
        cursorHeld.clear();
        return;
    }
    if (target.item == cursorHeld.item && target.count < kMaxStack) {
        const i32 put = std::min(cursorHeld.count, kMaxStack - target.count);
        target.count += put;
        cursorHeld.count -= put;
        if (cursorHeld.count <= 0) {
            cursorHeld.clear();
        }
        return;
    }
    std::swap(target, cursorHeld);
}

const std::vector<CraftRecipe>& defaultCraftRecipes() {
    static const std::vector<CraftRecipe> kRecipes = {
        CraftRecipe{
            "torch",
            "Torch",
            InventoryItemId::Torch,
            4,
            {{
                CraftIngredient{InventoryItemId::Wood, 1},
                CraftIngredient{},
                CraftIngredient{},
            }},
            1U,
            "Slot [8] - Light up dark caverns",
        },
        CraftRecipe{
            "mine_shaft",
            "Mine Shaft",
            InventoryItemId::MineShaft,
            1,
            {{
                CraftIngredient{InventoryItemId::Stone, 8},
                CraftIngredient{},
                CraftIngredient{},
            }},
            1U,
            "Slot [7] - Place on ground & press [E] to enter Mine",
        },
        CraftRecipe{
            "storage_crate",
            "Storage Crate",
            InventoryItemId::StorageCrate,
            1,
            {{
                CraftIngredient{InventoryItemId::Wood, 4},
                CraftIngredient{},
                CraftIngredient{},
            }},
            1U,
            "Slot [5] - 9-slot chest for items & colonists",
        },
        CraftRecipe{
            "waterwheel",
            "Waterwheel",
            InventoryItemId::Waterwheel,
            1,
            {{
                CraftIngredient{InventoryItemId::Wood, 6},
                CraftIngredient{},
                CraftIngredient{},
            }},
            1U,
            "Slot [6] - Place in flowing river/canal for torque",
        },
    };
    return kRecipes;
}

bool canCraftRecipe(const CraftRecipe& recipe, const PlayerInventory& inv) noexcept {
    if (recipe.outputItem == InventoryItemId::None || recipe.outputCount <= 0) {
        return false;
    }
    for (u8 i = 0; i < recipe.ingredientCount && i < recipe.ingredients.size(); ++i) {
        const CraftIngredient& ing = recipe.ingredients[i];
        if (!inv.hasItem(ing.item, ing.count)) {
            return false;
        }
    }
    return true;
}

bool executeCraftRecipe(const CraftRecipe& recipe, PlayerInventory& inv) noexcept {
    if (!canCraftRecipe(recipe, inv)) {
        return false;
    }
    for (u8 i = 0; i < recipe.ingredientCount && i < recipe.ingredients.size(); ++i) {
        const CraftIngredient& ing = recipe.ingredients[i];
        if (!inv.consumeItem(ing.item, ing.count)) {
            return false;
        }
    }
    (void)inv.addItem(recipe.outputItem, recipe.outputCount);
    return true;
}

} // namespace voxel
