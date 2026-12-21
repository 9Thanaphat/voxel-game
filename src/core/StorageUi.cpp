#include "core/StorageUi.hpp"

#include <algorithm>
#include <cmath>

namespace voxel {

StoragePanelLayout StorageUi::computeLayout(i32 vw, i32 vh) const noexcept {
    StoragePanelLayout layout{};
    const f32 fw = static_cast<f32>(std::max(vw, 1));
    const f32 fh = static_cast<f32>(std::max(vh, 1));

    constexpr f32 kCell = 66.0f;
    constexpr f32 kGap = 8.0f;
    constexpr f32 kPad = 18.0f;
    constexpr f32 kGridW = kCell * 3.0f + kGap * 2.0f;
    constexpr f32 kPanelW = kGridW + kPad * 2.0f;
    constexpr f32 kPanelH = 412.0f;

    const f32 px = std::floor((fw - kPanelW) * 0.5f);
    const f32 py = std::floor((fh - kPanelH) * 0.5f);
    layout.panelRect = UiRect{px, py, kPanelW, kPanelH};
    layout.closeButtonRect = UiRect{px + kPanelW - 34.0f, py + 12.0f, 22.0f, 22.0f};

    const f32 startX = px + kPad;
    const f32 startY = py + 54.0f;
    for (std::size_t i = 0; i < StorageCrate::kSlotCount; ++i) {
        const auto col = static_cast<f32>(i % 3U);
        const auto row = static_cast<f32>(i / 3U);
        layout.slotRects[i] = UiRect{
            startX + col * (kCell + kGap),
            startY + row * (kCell + kGap),
            kCell,
            kCell,
        };
    }

    const f32 depStartY = startY + kGridW + 26.0f;
    constexpr f32 kDepH = 28.0f;
    constexpr f32 kDepRowGap = 6.0f;
    for (std::size_t i = 0; i < StoragePanelLayout::kDepositResourceCount; ++i) {
        const auto col = static_cast<f32>(i % 3U);
        const auto row = static_cast<f32>(i / 3U);
        layout.depositResourceRects[i] = UiRect{
            startX + col * (kCell + kGap),
            depStartY + row * (kDepH + kDepRowGap),
            kCell,
            kDepH,
        };
    }

    layout.depositAllRect = UiRect{
        startX,
        depStartY + (kDepH * 2.0f + kDepRowGap) + 8.0f,
        kGridW,
        28.0f,
    };
    return layout;
}

StorageUiAction StorageUi::onMouseDown(f32 mx, f32 my, i32 vw, i32 vh) const noexcept {
    if (!open_) {
        return StorageUiAction{};
    }
    const StoragePanelLayout layout = computeLayout(vw, vh);
    if (layout.closeButtonRect.contains(mx, my)) {
        return StorageUiAction{StorageUiActionKind::Close, 0U, ResourceId::None};
    }
    if (layout.depositAllRect.contains(mx, my)) {
        return StorageUiAction{StorageUiActionKind::DepositAll, 0U, ResourceId::None};
    }
    const auto resList = storageDepositResources();
    for (std::size_t i = 0; i < StoragePanelLayout::kDepositResourceCount; ++i) {
        if (layout.depositResourceRects[i].contains(mx, my)) {
            return StorageUiAction{StorageUiActionKind::DepositResource, 0U, resList[i]};
        }
    }
    for (std::size_t i = 0; i < StorageCrate::kSlotCount; ++i) {
        if (layout.slotRects[i].contains(mx, my)) {
            return StorageUiAction{StorageUiActionKind::TakeSlot, i, ResourceId::None};
        }
    }
    return StorageUiAction{};
}

void StorageUi::onMouseMove(f32 mx, f32 my, i32 vw, i32 vh) noexcept {
    hoveredSlot_ = -1;
    hoveredDepositIdx_ = -1;
    hoveredClose_ = false;
    hoveredDepositAll_ = false;
    if (!open_) {
        return;
    }
    const StoragePanelLayout layout = computeLayout(vw, vh);
    if (layout.closeButtonRect.contains(mx, my)) {
        hoveredClose_ = true;
        return;
    }
    if (layout.depositAllRect.contains(mx, my)) {
        hoveredDepositAll_ = true;
        return;
    }
    for (std::size_t i = 0; i < StoragePanelLayout::kDepositResourceCount; ++i) {
        if (layout.depositResourceRects[i].contains(mx, my)) {
            hoveredDepositIdx_ = static_cast<int>(i);
            return;
        }
    }
    for (std::size_t i = 0; i < StorageCrate::kSlotCount; ++i) {
        if (layout.slotRects[i].contains(mx, my)) {
            hoveredSlot_ = static_cast<int>(i);
            return;
        }
    }
}

} // namespace voxel
