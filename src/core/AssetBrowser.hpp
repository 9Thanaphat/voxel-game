#pragma once
#include "core/WorldGenUi.hpp"
#include "world/AssetCatalog.hpp"
#include <glm/vec3.hpp>
#include <string>

namespace voxel {
struct AssetBrowserLayout {
    UiRect grid, preview, settings;
    [[nodiscard]] UiRect card(i32 i) const noexcept;
    // Save, Load, Menu, FPS/TPS, Play, Type -, Type +, Profile -, Profile +, Edit, Import, Prev, Next, Use
    [[nodiscard]] UiRect button(i32 i) const noexcept;
};
[[nodiscard]] AssetBrowserLayout assetBrowserLayout(i32 w,i32 h) noexcept;
enum class BrowserAction : u8 { None, Save, Load, Exit, Edit, Import };
class AssetBrowser {
public:
    void open(const AssetCatalog& catalog);
    [[nodiscard]] BrowserAction click(f32 x,f32 y,i32 w,i32 h);
    void drag(bool active) noexcept { dragging_=active; }
    void motion(f32 dx,f32 dy);
    void wheel(f32 amount);
    void tick(f32 dt) noexcept { if (playing_) time_+=dt; }
    [[nodiscard]] bool requestExit();
    [[nodiscard]] const AssetCatalog& catalog() const noexcept { return catalog_; }
    [[nodiscard]] std::size_t selected() const noexcept { return selected_; }
    [[nodiscard]] bool fps() const noexcept { return fps_; }
    [[nodiscard]] bool playing() const noexcept { return playing_; }
    [[nodiscard]] f32 time() const noexcept { return time_; }
    [[nodiscard]] glm::vec3 eye() const;
    [[nodiscard]] const std::string& status() const noexcept { return status_; }
    void saved(bool success);
    void loaded(bool success,const AssetCatalog& catalog);
    void imported(ImportedModel model);
    [[nodiscard]] std::size_t page() const noexcept { return page_; }
    [[nodiscard]] bool usingInGame() const noexcept;
    void message(const std::string& text) { status_=text; }
private:
    AssetCatalog catalog_, original_;
    std::size_t selected_=0;
    std::size_t page_=0;
    f32 yaw_=.65f,pitch_=.25f,distance_=3.5f,time_=0;
    bool fps_=false,playing_=true,dragging_=false,confirm_=false;
    std::string status_;
};
} // namespace voxel
