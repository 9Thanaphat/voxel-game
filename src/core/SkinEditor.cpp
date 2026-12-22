#include "core/SkinEditor.hpp"
#include <glm/gtc/matrix_transform.hpp>
#include <algorithm>
#include <cmath>

namespace voxel {
SkinLayout skinLayout(i32 width,i32 height) {
    const f32 w=static_cast<f32>(std::max(width,640)), h=static_cast<f32>(std::max(height,480));
    const f32 side=std::min(330.0f,w*.38f), grid=std::min(side-24,h-350);
    return {{170,52,w-side-170,h-166},{w-side+12,92,grid,grid},{0,h-114,w,114}};
}
UiRect SkinLayout::button(i32 i) const { return {8+static_cast<f32>(i)*92,8,86,34}; }
UiRect SkinLayout::node(i32 i) const {
    const f32 step=std::min(25.0f,(viewport.h-10)/14);
    return {8,60+static_cast<f32>(i-1)*step,154,step-2};
}
UiRect SkinLayout::face(i32 i) const { return {grid.x+static_cast<f32>(i)*grid.w/6,54,grid.w/6-2,30}; }
UiRect SkinLayout::layer(i32 i) const { return {grid.x,grid.y+grid.h+10+static_cast<f32>(i)*29,grid.w,26}; }
UiRect SkinLayout::swatch(i32 i) const {
    const f32 step=(timeline.w-24)/16;
    return {12+static_cast<f32>(i)*step,timeline.y+36,step-5,42};
}
const std::array<SkinPixel,16>& skinPalette() {
    static const std::array<SkinPixel,16> p{{
        {31,23,17,255},{57,35,22,255},{91,53,28,255},{128,76,38,255},
        {158,105,67,255},{176,117,82,255},{211,154,111,255},{238,192,145,255},
        {68,83,43,255},{94,111,61,255},{126,135,79,255},{173,151,96,255},
        {87,68,47,255},{102,110,113,255},{159,164,158,255},{218,203,168,255}}};
    return p;
}
void SkinEditor::open(const PlayerSkin& skin) {
    skin_=skin; node_=1; face_=4; layer_=1; color_=5; drag_=-1;
    dirty_=false; changed_=true; confirm_=false; status_="Ready";
}
void SkinEditor::paintAt(f32 x,f32 y,const SkinLayout& l,bool erase) {
    if (!l.grid.contains(x,y)) return;
    const i32 px=std::clamp(static_cast<i32>((x-l.grid.x)/l.grid.w*kSkinTile),0,kSkinTile-1);
    const i32 py=kSkinTile-1-std::clamp(static_cast<i32>((y-l.grid.y)/l.grid.h*kSkinTile),0,kSkinTile-1);
    skin_.paint(layer_,node_,face_,px,py,erase ? SkinPixel{} : skinPalette()[static_cast<std::size_t>(color_)]);
    dirty_=changed_=true; confirm_=false;
}
void SkinEditor::down(f32 x,f32 y,u8 button,i32 w,i32 h) {
    const auto l=skinLayout(w,h);
    if (l.grid.contains(x,y) && (button==1 || button==3)) {
        drag_=button==1 ? 0 : 1; paintAt(x,y,l,button==3); return;
    }
    if (l.viewport.contains(x,y) && button==3) { drag_=2; return; }
    if (button!=1) return;
    for (i32 n=1;n<kSkinNodes;++n) if (l.node(n).contains(x,y)) { node_=n; return; }
    for (i32 i=0;i<6;++i) if (l.face(i).contains(x,y)) { face_=i; return; }
    for (i32 i=0;i<3;++i) if (l.layer(i).contains(x,y)) { layer_=i; return; }
    for (i32 i=0;i<16;++i) if (l.swatch(i).contains(x,y)) { color_=i; return; }
}
void SkinEditor::move(f32 x,f32 y,f32 dx,f32 dy,i32 w,i32 h) {
    if (drag_==0 || drag_==1) paintAt(x,y,skinLayout(w,h),drag_==1);
    if (drag_==2 && !fps_) { yaw_-=dx*.008f; pitch_=std::clamp(pitch_+dy*.008f,-1.4f,1.4f); }
}
void SkinEditor::wheel(f32 amount) { if (!fps_) distance_=std::clamp(distance_*std::exp(-amount*.15f),1.0f,12.0f); }
void SkinEditor::reset() { skin_.reset(); dirty_=changed_=true; confirm_=false; status_="Default restored"; }
bool SkinEditor::save(const std::filesystem::path& path) {
    if (!skin_.save(path)) { status_="Save failed"; return false; }
    dirty_=false; confirm_=false; status_="Saved"; return true;
}
void SkinEditor::load(const std::filesystem::path& path) {
    if (dirty_ && !confirm_) { confirm_=true; status_="Load again to discard"; return; }
    if (skin_.load(path)) { dirty_=false; changed_=true; status_="Loaded"; }
    else status_="No valid skin";
    confirm_=false;
}
bool SkinEditor::requestExit() {
    if (dirty_ && !confirm_) { confirm_=true; status_="Exit again to discard"; return false; }
    return true;
}
glm::vec3 SkinEditor::eye() const {
    if (fps_) return {};
    return glm::vec3{0,.9f,0}+distance_*glm::vec3{std::cos(pitch_)*std::sin(yaw_),std::sin(pitch_),std::cos(pitch_)*std::cos(yaw_)};
}
glm::mat4 SkinEditor::viewProjection(i32 w,i32 h) const {
    const auto l=skinLayout(w,h);
    const auto p=glm::perspective(glm::radians(fps_ ? 70.0f : 45.0f),l.viewport.w/l.viewport.h,.05f,100.0f);
    return fps_ ? p : p*glm::lookAt(eye(),glm::vec3{0,.9f,0},glm::vec3{0,1,0});
}
std::vector<glm::mat4> SkinEditor::rig() const {
    const std::vector<JointPose> pose(animationRig(AnimationTarget::PlayerIdle).size());
    return fps_ ? firstPersonArms(pose) : evaluateRig(AnimationTarget::PlayerIdle,pose);
}
} // namespace voxel
