#include "world/PlayerSkin.hpp"
#include <algorithm>
#include <fstream>

namespace voxel {
namespace {
std::size_t pixelIndex(i32 node,i32 face,i32 x,i32 y) {
    return static_cast<std::size_t>((node*kSkinTile+y)*kSkinWidth+face*kSkinTile+x);
}
bool valid(i32 node,i32 face,i32 x,i32 y) {
    return node>=0 && node<kSkinNodes && face>=0 && face<kSkinFaces &&
        x>=0 && x<kSkinTile && y>=0 && y<kSkinTile;
}
}
PlayerSkin::PlayerSkin() { reset(); }
void PlayerSkin::reset() {
    for (auto& layer:layers_) layer.assign(kPixels,{});
    const auto& rig=animationRig(AnimationTarget::PlayerIdle);
    for (i32 n=1;n<kSkinNodes;++n) {
        for (i32 f=0;f<kSkinFaces;++f) for (i32 y=0;y<kSkinTile;++y) for (i32 x=0;x<kSkinTile;++x) {
            const u32 hash=static_cast<u32>((x*37+y*73+n*19+f*11) ^ (x*y*13));
            const f32 variation=1.0f+(static_cast<f32>(hash%9U)-4.0f)*.012f;
            const auto byte=[&](f32 c){return static_cast<std::uint8_t>(std::clamp(c*variation*255.0f,0.0f,255.0f));};
            const auto index=pixelIndex(n,f,x,y);
            const glm::vec3 base=n==3 ? rig[3].color : rig[2].color;
            layers_[0][index]={byte(base.r),byte(base.g),byte(base.b),255};
            if (n!=2 && n!=3) {
                const glm::vec3 cloth=rig[static_cast<std::size_t>(n)].color;
                layers_[1][index]={byte(cloth.r),byte(cloth.g),byte(cloth.b),255};
            }
        }
    }
}
void PlayerSkin::paint(i32 layer,i32 node,i32 face,i32 x,i32 y,SkinPixel color) {
    if (layer<0 || layer>=kSkinLayers || !valid(node,face,x,y)) return;
    layers_[static_cast<std::size_t>(layer)][pixelIndex(node,face,x,y)]=color;
}
SkinPixel PlayerSkin::composite(i32 node,i32 face,i32 x,i32 y) const {
    if (!valid(node,face,x,y)) return {};
    const auto idx=pixelIndex(node,face,x,y);
    SkinPixel out{};
    for (const auto& layer:layers_) {
        const auto p=layer[idx];
        if (p.a==0) continue;
        const f32 a=static_cast<f32>(p.a)/255.0f;
        const auto mix=[&](std::uint8_t v,std::uint8_t w) {
            return static_cast<std::uint8_t>(static_cast<f32>(v)*(1-a)+static_cast<f32>(w)*a);
        };
        out={mix(out.r,p.r),mix(out.g,p.g),mix(out.b,p.b),255};
    }
    return out;
}
std::vector<SkinPixel> PlayerSkin::atlas() const {
    std::vector<SkinPixel> out(static_cast<std::size_t>(kSkinWidth*kSkinHeight));
    for (i32 n=0;n<kSkinNodes;++n) for (i32 f=0;f<kSkinFaces;++f)
        for (i32 y=0;y<kSkinTile;++y) for (i32 x=0;x<kSkinTile;++x)
            out[pixelIndex(n,f,x,y)]=composite(n,f,x,y);
    return out;
}
bool PlayerSkin::save(const std::filesystem::path& path) const {
    std::error_code ec;
    std::filesystem::create_directories(path.parent_path(),ec);
    if (ec) return false;
    const auto temp=path.string()+".tmp";
    std::ofstream out(temp,std::ios::binary|std::ios::trunc);
    out << "VOXEL_SKIN_V1\n";
    for (const auto& layer:layers_) out.write(reinterpret_cast<const char*>(layer.data()),static_cast<std::streamsize>(layer.size()*sizeof(SkinPixel)));
    out.close();
    if (!out) return false;
    std::filesystem::rename(temp,path,ec);
    if (!ec) return true;
    const auto backup=path.string()+".bak";
    ec.clear(); std::filesystem::rename(path,backup,ec);
    if (ec) return false;
    std::filesystem::rename(temp,path,ec);
    if (ec) { std::error_code ignored; std::filesystem::rename(backup,path,ignored); return false; }
    std::filesystem::remove(backup,ec);
    return true;
}
bool PlayerSkin::load(const std::filesystem::path& path) {
    std::ifstream in(path,std::ios::binary);
    std::string header;
    if (!std::getline(in,header) || header!="VOXEL_SKIN_V1") return false;
    auto next=layers_;
    for (auto& layer:next) {
        in.read(reinterpret_cast<char*>(layer.data()),static_cast<std::streamsize>(layer.size()*sizeof(SkinPixel)));
        if (!in) return false;
    }
    if (in.peek()!=std::char_traits<char>::eof()) return false;
    layers_=std::move(next);
    return true;
}
} // namespace voxel
