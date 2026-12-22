#pragma once
#include "world/AnimationSystem.hpp"
#include <cstdint>

namespace voxel {
inline constexpr i32 kSkinTile=16, kSkinFaces=6, kSkinLayers=3, kSkinNodes=15;
inline constexpr i32 kSkinWidth=kSkinTile*kSkinFaces, kSkinHeight=kSkinTile*kSkinNodes;
struct SkinPixel {
    std::uint8_t r=0,g=0,b=0,a=0;
    bool operator==(const SkinPixel&) const noexcept = default;
};
static_assert(sizeof(SkinPixel)==4);
class PlayerSkin {
public:
    PlayerSkin();
    void reset();
    void paint(i32 layer,i32 node,i32 face,i32 x,i32 y,SkinPixel color);
    [[nodiscard]] SkinPixel composite(i32 node,i32 face,i32 x,i32 y) const;
    [[nodiscard]] std::vector<SkinPixel> atlas() const;
    [[nodiscard]] bool save(const std::filesystem::path& path) const;
    [[nodiscard]] bool load(const std::filesystem::path& path);
private:
    static constexpr std::size_t kPixels=static_cast<std::size_t>(kSkinWidth*kSkinHeight);
    std::array<std::vector<SkinPixel>,kSkinLayers> layers_;
};
} // namespace voxel
