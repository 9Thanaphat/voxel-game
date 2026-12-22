#include "core/AssetBrowser.hpp"
#include <algorithm>
#include <cmath>

namespace voxel {
AssetBrowserLayout assetBrowserLayout(i32 w,i32 h) noexcept {
    const f32 fw=static_cast<f32>(std::max(w,1)), fh=static_cast<f32>(std::max(h,1));
    const f32 margin=16, gap=12, top=52, bottom=std::max(40.0f,fh-42);
    const f32 left=std::max(1.0f,(fw-2*margin-gap)*.43f);
    const f32 rightX=margin+left+gap, rightW=std::max(1.0f,fw-margin-rightX);
    const f32 settingsH=std::min(118.0f,std::max(40.0f,(bottom-top)*.34f));
    return {{margin,top,left,std::max(1.0f,bottom-top)},
        {rightX,top,rightW,std::max(1.0f,bottom-top-settingsH-gap)},
        {rightX,bottom-settingsH,rightW,settingsH}};
}
UiRect AssetBrowserLayout::card(i32 i) const noexcept {
    const f32 cw=std::max(1.0f,(grid.w-18)/2), ch=std::max(1.0f,(grid.h-24)/3);
    return {grid.x+4+static_cast<f32>(i%2)*(cw+8),grid.y+4+static_cast<f32>(i/2)*(ch+8),cw,ch};
}
UiRect AssetBrowserLayout::button(i32 i) const noexcept {
    if (i<3) return {12+static_cast<f32>(i)*78,8,72,34};
    if (i==3 || i==4) return {252+static_cast<f32>(i-3)*96,8,90,34};
    const f32 bw=std::min(44.0f,settings.w*.12f);
    if (i==9) return {450,8,110,34};
    if (i==10) return {568,8,78,34};
    if (i==11) return {654,8,48,34};
    if (i==12) return {710,8,48,34};
    if (i==13) return {766,8,110,34};
    const bool profile=i>=7, plus=(i==6 || i==8);
    const f32 y=settings.y+(profile ? .58f : .12f)*settings.h;
    const f32 x=settings.x+settings.w*.96f-(plus ? bw : 2*bw+4);
    return {x,y,bw,std::max(1.0f,settings.h*.32f)};
}
void AssetBrowser::open(const AssetCatalog& c) {
    catalog_=original_=c; selected_=page_=0; yaw_=.65f; pitch_=.25f; distance_=3.5f; time_=0;
    fps_=false; playing_=true; dragging_=confirm_=false; status_="Ready";
}
BrowserAction AssetBrowser::click(f32 x,f32 y,i32 w,i32 h) {
    const auto l=assetBrowserLayout(w,h);
    for (std::size_t i=0;i<6 && page_*6+i<catalog_.size();++i) if (l.card(static_cast<i32>(i)).contains(x,y)) {
        confirm_=false; selected_=page_*6+i; time_=0; status_="Selected"; return BrowserAction::None;
    }
    for (i32 i=0;i<14;++i) if (l.button(i).contains(x,y)) {
        if (i==0) return BrowserAction::Save;
        if (i==1) return BrowserAction::Load;
        if (i==2) return BrowserAction::Exit;
        confirm_=false;
        if (i==3) { fps_=!fps_; return BrowserAction::None; }
        if (i==4) { playing_=!playing_; return BrowserAction::None; }
        if (i==9) return BrowserAction::Edit;
        if (i==10) return BrowserAction::Import;
        if (i==11 || i==12) {
            if (i==11 && page_>0) --page_;
            if (i==12 && (page_+1)*6<catalog_.size()) ++page_;
            selected_=page_*6; time_=0; return BrowserAction::None;
        }
        if (i==13) {
            status_=catalog_.toggleReplacement(selected_) ? "Game binding changed. Save to apply." :
                "Select an imported model and a tool type first";
            return BrowserAction::None;
        }
        auto b=catalog_.binding(selected_);
        if (i==5 || i==6) {
            const int n=static_cast<int>(AssetType::Count);
            b.type=static_cast<AssetType>((static_cast<int>(b.type)+(i==6 ? 1 : n-1))%n);
        } else {
            const int n=static_cast<int>(AssetProfile::Count);
            b.profile=static_cast<AssetProfile>((static_cast<int>(b.profile)+(i==8 ? 1 : n-1))%n);
        }
        catalog_.set(selected_,b); status_="Unsaved changes"; time_=0;
        return BrowserAction::None;
    }
    return BrowserAction::None;
}
void AssetBrowser::motion(f32 dx,f32 dy) {
    if (!dragging_) return;
    yaw_+=dx*.008f; pitch_=std::clamp(pitch_+dy*.008f,-1.4f,1.4f);
}
void AssetBrowser::wheel(f32 amount) { distance_=std::clamp(distance_*std::exp(-amount*.12f),1.2f,12.0f); }
glm::vec3 AssetBrowser::eye() const {
    return {distance_*std::cos(pitch_)*std::sin(yaw_),.9f+distance_*std::sin(pitch_),distance_*std::cos(pitch_)*std::cos(yaw_)};
}
bool AssetBrowser::requestExit() {
    if (catalog_!=original_ && !confirm_) { confirm_=true; status_="Unsaved changes. Press Esc again to discard."; return false; }
    return true;
}
void AssetBrowser::saved(bool success) {
    if (success) original_=catalog_;
    status_=success ? "Saved" : "Save failed";
}
void AssetBrowser::loaded(bool success,const AssetCatalog& c) {
    if (success) { catalog_=original_=c; selected_=page_=0; }
    status_=success ? "Loaded" : "Load failed";
}
void AssetBrowser::imported(ImportedModel model) {
    if (!catalog_.add(std::move(model))) { status_="Import limit reached"; return; }
    selected_=catalog_.size()-1; page_=selected_/6; time_=0;
    status_="Imported. Save to keep changes.";
}
bool AssetBrowser::usingInGame() const noexcept {
    if (!catalog_.model(selected_)) return false;
    const auto type=static_cast<std::size_t>(catalog_.binding(selected_).type);
    if (type>=4) return false;
    return catalog_.replacement(static_cast<ToolType>(type+1))==selected_;
}
} // namespace voxel
