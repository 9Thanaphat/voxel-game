#include "core/ColonyUi.hpp"

#include <algorithm>
#include <cmath>

namespace voxel {

ColonyPanelLayout ColonyUi::computeLayout(
    i32 vw,
    i32 vh,
    std::size_t npcCount) const {
    ColonyPanelLayout layout{};
    const f32 fw = static_cast<f32>(std::max(vw, 1));
    const f32 fh = static_cast<f32>(std::max(vh, 1));

    constexpr f32 kPanelW = 680.0f;
    constexpr f32 kPanelH = 408.0f;
    const f32 px = std::floor((fw - kPanelW) * 0.5f);
    const f32 py = std::floor((fh - kPanelH) * 0.5f);
    layout.panelRect = UiRect{px, py, kPanelW, kPanelH};
    layout.closeButtonRect = UiRect{px + kPanelW - 34.0f, py + 12.0f, 22.0f, 22.0f};

    const f32 listX = px + 16.0f;
    const f32 listY = py + 84.0f;
    constexpr f32 kRowW = 248.0f;
    constexpr f32 kRowH = 48.0f;
    constexpr f32 kRowGap = 8.0f;

    layout.npcRowRects.reserve(npcCount);
    for (std::size_t i = 0; i < npcCount; ++i) {
        layout.npcRowRects.push_back(UiRect{
            listX,
            listY + static_cast<f32>(i) * (kRowH + kRowGap),
            kRowW,
            kRowH,
        });
    }

    const f32 rightX = px + 284.0f;
    const f32 btnY = py + kPanelH - 46.0f;
    layout.cycleRoleRect = UiRect{rightX, btnY, 180.0f, 30.0f};
    layout.toggleDepositRect = UiRect{rightX + 192.0f, btnY, 188.0f, 30.0f};
    return layout;
}

ColonyUiAction ColonyUi::onMouseDown(
    f32 mx,
    f32 my,
    i32 vw,
    i32 vh,
    const ColonyManager& colony) noexcept {
    if (!open_) {
        return ColonyUiAction{};
    }
    const auto& npcs = colony.npcs();
    const ColonyPanelLayout layout = computeLayout(vw, vh, npcs.size());

    if (layout.closeButtonRect.contains(mx, my)) {
        return ColonyUiAction{ColonyUiActionKind::Close, 0U};
    }
    if (layout.cycleRoleRect.contains(mx, my)) {
        return ColonyUiAction{ColonyUiActionKind::CycleRole, selectedNpcId_};
    }
    if (layout.toggleDepositRect.contains(mx, my)) {
        return ColonyUiAction{ColonyUiActionKind::ToggleStoragePref, selectedNpcId_};
    }
    for (std::size_t i = 0; i < npcs.size(); ++i) {
        if (layout.npcRowRects[i].contains(mx, my)) {
            selectedNpcId_ = npcs[i].npcId;
            return ColonyUiAction{ColonyUiActionKind::SelectNpc, selectedNpcId_};
        }
    }
    return ColonyUiAction{};
}

void ColonyUi::onMouseMove(
    f32 mx,
    f32 my,
    i32 vw,
    i32 vh,
    std::size_t npcCount) noexcept {
    hoveredRow_ = -1;
    hoveredButton_ = -1;
    if (!open_) {
        return;
    }
    const ColonyPanelLayout layout = computeLayout(vw, vh, npcCount);
    if (layout.closeButtonRect.contains(mx, my)) {
        hoveredButton_ = 0;
        return;
    }
    if (layout.cycleRoleRect.contains(mx, my)) {
        hoveredButton_ = 1;
        return;
    }
    if (layout.toggleDepositRect.contains(mx, my)) {
        hoveredButton_ = 2;
        return;
    }
    for (std::size_t i = 0; i < npcCount; ++i) {
        if (layout.npcRowRects[i].contains(mx, my)) {
            hoveredRow_ = static_cast<int>(i);
            return;
        }
    }
}

} // namespace voxel
