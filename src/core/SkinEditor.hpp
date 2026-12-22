#pragma once
#include "core/WorldGenUi.hpp"
#include "world/PlayerSkin.hpp"
#include <glm/mat4x4.hpp>

namespace voxel {
struct SkinLayout {
    UiRect viewport, grid, timeline;
    [[nodiscard]] UiRect button(i32 i) const;
    [[nodiscard]] UiRect node(i32 i) const;
    [[nodiscard]] UiRect face(i32 i) const;
    [[nodiscard]] UiRect layer(i32 i) const;
    [[nodiscard]] UiRect swatch(i32 i) const;
};
[[nodiscard]] SkinLayout skinLayout(i32 width,i32 height);
[[nodiscard]] const std::array<SkinPixel,16>& skinPalette();
class SkinEditor {
public:
    void open(const PlayerSkin& skin);
    void down(f32 x,f32 y,u8 button,i32 w,i32 h);
    void move(f32 x,f32 y,f32 dx,f32 dy,i32 w,i32 h);
    void up() noexcept { drag_=-1; }
    void wheel(f32 amount);
    void toggleView() noexcept { fps_=!fps_; }
    void reset();
    bool save(const std::filesystem::path& path);
    void load(const std::filesystem::path& path);
    [[nodiscard]] bool requestExit();
    [[nodiscard]] bool changed() const noexcept { return changed_; }
    void clearChanged() noexcept { changed_=false; }
    [[nodiscard]] const PlayerSkin& skin() const noexcept { return skin_; }
    [[nodiscard]] i32 node() const noexcept { return node_; }
    [[nodiscard]] i32 face() const noexcept { return face_; }
    [[nodiscard]] i32 layer() const noexcept { return layer_; }
    [[nodiscard]] i32 color() const noexcept { return color_; }
    [[nodiscard]] bool fps() const noexcept { return fps_; }
    [[nodiscard]] std::string status() const { return status_; }
    [[nodiscard]] glm::vec3 eye() const;
    [[nodiscard]] glm::mat4 viewProjection(i32 w,i32 h) const;
    [[nodiscard]] std::vector<glm::mat4> rig() const;
private:
    void paintAt(f32 x,f32 y,const SkinLayout& l,bool erase);
    PlayerSkin skin_;
    i32 node_=1, face_=4, layer_=1, color_=5, drag_=-1;
    f32 yaw_=.65f,pitch_=.2f,distance_=3.5f;
    bool fps_=false,dirty_=false,changed_=false,confirm_=false;
    std::string status_;
};
} // namespace voxel
