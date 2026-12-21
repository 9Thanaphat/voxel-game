#pragma once

#include "core/Types.hpp"
#include "core/WorldGenUi.hpp"
#include "world/StorageSystem.hpp"

#include <array>

namespace voxel {

struct StoragePanelLayout {
    static constexpr std::size_t kDepositResourceCount = 6U;

    UiRect panelRect{};
    UiRect closeButtonRect{};
    std::array<UiRect, StorageCrate::kSlotCount> slotRects{};
    std::array<UiRect, kDepositResourceCount> depositResourceRects{};
    UiRect depositAllRect{};
};

enum class StorageUiActionKind : u8 {
    None = 0,
    Close = 1,
    TakeSlot = 2,
    DepositResource = 3,
    DepositAll = 4,
};

struct StorageUiAction {
    StorageUiActionKind kind = StorageUiActionKind::None;
    std::size_t slotIndex = 0U;
    ResourceId resource = ResourceId::None;
};

[[nodiscard]] constexpr std::array<ResourceId, StoragePanelLayout::kDepositResourceCount>
storageDepositResources() noexcept {
    return {{
        ResourceId::Wood,
        ResourceId::Stone,
        ResourceId::Dirt,
        ResourceId::CopperOre,
        ResourceId::IronOre,
        ResourceId::Food,
    }};
}

/// Pure-CPU 3x3 (9-slot) Storage Crate UI opened with [E] when targeting a crate.
class StorageUi {
public:
    void open(u32 crateId) noexcept {
        open_ = true;
        activeCrateId_ = crateId;
        hoveredSlot_ = -1;
        hoveredDepositIdx_ = -1;
        hoveredClose_ = false;
        hoveredDepositAll_ = false;
    }

    void close() noexcept {
        open_ = false;
        activeCrateId_ = 0U;
        hoveredSlot_ = -1;
        hoveredDepositIdx_ = -1;
        hoveredClose_ = false;
        hoveredDepositAll_ = false;
    }

    [[nodiscard]] bool isOpen() const noexcept { return open_; }
    [[nodiscard]] u32 activeCrateId() const noexcept { return activeCrateId_; }
    [[nodiscard]] int hoveredSlot() const noexcept { return hoveredSlot_; }
    [[nodiscard]] int hoveredDepositIdx() const noexcept { return hoveredDepositIdx_; }
    [[nodiscard]] bool hoveredClose() const noexcept { return hoveredClose_; }
    [[nodiscard]] bool hoveredDepositAll() const noexcept { return hoveredDepositAll_; }

    [[nodiscard]] StoragePanelLayout computeLayout(i32 vw, i32 vh) const noexcept;
    [[nodiscard]] StorageUiAction onMouseDown(f32 mx, f32 my, i32 vw, i32 vh) const noexcept;
    void onMouseMove(f32 mx, f32 my, i32 vw, i32 vh) noexcept;

private:
    bool open_ = false;
    u32 activeCrateId_ = 0U;
    int hoveredSlot_ = -1;
    int hoveredDepositIdx_ = -1;
    bool hoveredClose_ = false;
    bool hoveredDepositAll_ = false;
};

} // namespace voxel
