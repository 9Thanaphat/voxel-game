#include "world/AssetCatalog.hpp"
#include <fstream>
#include <iomanip>
#include <cmath>
#include <system_error>

namespace voxel {
const char* assetName(std::size_t index) noexcept {
    constexpr std::array names{"Axe","Pickaxe","Shovel","Chisel","Storage crate"};
    return index<names.size() ? names[index] : "Unknown";
}
const char* assetTypeName(AssetType type) noexcept {
    constexpr std::array names{"Axe","Pickaxe","Shovel","Chisel","Item","Material"};
    const auto i=static_cast<std::size_t>(type);
    return i<names.size() ? names[i] : "Unknown";
}
const char* assetProfileName(AssetProfile profile) noexcept {
    constexpr std::array names{"None","Axe","Pickaxe","Shovel","Chisel"};
    const auto i=static_cast<std::size_t>(profile);
    return i<names.size() ? names[i] : "Unknown";
}
AnimationTarget profileTarget(AssetProfile profile) noexcept {
    switch (profile) {
    case AssetProfile::Axe: return AnimationTarget::Axe;
    case AssetProfile::Pickaxe: return AnimationTarget::Pickaxe;
    case AssetProfile::Shovel: return AnimationTarget::Shovel;
    case AssetProfile::Chisel: return AnimationTarget::Chisel;
    default: return AnimationTarget::Count;
    }
}
AssetCatalog::AssetCatalog() noexcept : bindings_{{
    {AssetType::Axe,AssetProfile::Axe}, {AssetType::Pickaxe,AssetProfile::Pickaxe},
    {AssetType::Shovel,AssetProfile::Shovel}, {AssetType::Chisel,AssetProfile::Chisel},
    {AssetType::Item,AssetProfile::None}
}} {}
const AssetBinding& AssetCatalog::binding(std::size_t index) const noexcept {
    if (index>=kAssetCount && index<size()) return importedBindings_[index-kAssetCount];
    return bindings_[index<kAssetCount ? index : 0];
}
void AssetCatalog::set(std::size_t index, AssetBinding b) noexcept {
    if (index>=size() || b.type>=AssetType::Count || b.profile>=AssetProfile::Count) return;
    if (index<kAssetCount) bindings_[index]=b;
    else {
        importedBindings_[index-kAssetCount]=b;
        // A changed category no longer occupies its previous tool slot.
        for (std::size_t i=0;i<replacements_.size();++i)
            if (replacements_[i]==index && static_cast<std::size_t>(b.type)!=i) replacements_[i]=0;
    }
}
std::string AssetCatalog::name(std::size_t index) const {
    if (const auto* m=model(index)) return m->name;
    return assetName(index);
}
const ImportedModel* AssetCatalog::model(std::size_t index) const noexcept {
    return index>=kAssetCount && index<size() ? &models_[index-kAssetCount] : nullptr;
}
bool AssetCatalog::add(ImportedModel m) {
    if (models_.size()>=32 || m.name.empty() || m.name.size()>80 || m.vertices.empty() ||
        m.vertices.size()>kMaxModelVertices || m.vertices.size()%3!=0) return false;
    models_.push_back(std::move(m));
    importedBindings_.push_back({});
    return true;
}
bool AssetCatalog::toggleReplacement(std::size_t index) noexcept {
    if (!model(index)) return false;
    const auto type=static_cast<std::size_t>(binding(index).type);
    if (type>=replacements_.size()) return false;
    replacements_[type]=replacements_[type]==index ? 0 : index;
    return true;
}
std::optional<std::size_t> AssetCatalog::replacement(ToolType tool) const noexcept {
    if (tool<ToolType::Axe || tool>ToolType::Chisel) return std::nullopt;
    const auto index=replacements_[static_cast<std::size_t>(tool)-1U];
    return model(index) ? std::optional<std::size_t>{index} : std::nullopt;
}
AssetProfile AssetCatalog::profileFor(ToolType tool) const noexcept {
    if (tool<ToolType::Axe || tool>ToolType::Chisel) return AssetProfile::None;
    if (const auto index=replacement(tool)) return binding(*index).profile;
    return bindings_[static_cast<std::size_t>(tool)-1U].profile;
}
bool AssetCatalog::save(const std::filesystem::path& path) const {
    std::error_code ec;
    if (!path.parent_path().empty()) std::filesystem::create_directories(path.parent_path(),ec);
    if (ec) return false;
    const auto temp=path.string()+".tmp";
    std::ofstream out(temp,std::ios::trunc);
    if (!out) return false;
    out << "VOXEL_ASSETS 2\n";
    for (const auto& b:bindings_) out << static_cast<unsigned>(b.type) << ' ' << static_cast<unsigned>(b.profile) << '\n';
    out << models_.size() << '\n' << std::setprecision(9);
    for (std::size_t i=0;i<models_.size();++i) {
        const auto& m=models_[i]; const auto& b=importedBindings_[i];
        out << std::quoted(m.name) << ' ' << static_cast<unsigned>(b.type) << ' '
            << static_cast<unsigned>(b.profile) << ' ' << m.vertices.size() << '\n';
        for (const auto& v:m.vertices)
            out << v.position.x << ' ' << v.position.y << ' ' << v.position.z << ' '
                << v.normal.x << ' ' << v.normal.y << ' ' << v.normal.z << '\n';
    }
    for (const auto index:replacements_) out << index << ' ';
    out << '\n';
    out.close();
    if (!out) return false;
    std::filesystem::rename(temp,path,ec);
    if (!ec) return true;
    const auto backup=path.string()+".bak";
    ec.clear();
    std::filesystem::rename(path,backup,ec);
    if (ec) return false;
    std::filesystem::rename(temp,path,ec);
    if (ec) {
        std::error_code restoreError;
        std::filesystem::rename(backup,path,restoreError);
        return false;
    }
    std::filesystem::remove(backup,ec);
    return true;
}
bool AssetCatalog::load(const std::filesystem::path& path) {
    std::ifstream in(path);
    std::string magic;
    unsigned version=0;
    if (!(in>>magic>>version) || magic!="VOXEL_ASSETS" || (version!=1 && version!=2)) return false;
    AssetCatalog next;
    for (auto& b:next.bindings_) {
        unsigned t=0,p=0;
        if (!(in>>t>>p) || t>=static_cast<unsigned>(AssetType::Count) ||
            p>=static_cast<unsigned>(AssetProfile::Count)) return false;
        b={static_cast<AssetType>(t),static_cast<AssetProfile>(p)};
    }
    if (version==2) {
        std::size_t count=0;
        if (!(in>>count) || count>32) return false;
        for (std::size_t i=0;i<count;++i) {
            ImportedModel m; unsigned t=0,p=0; std::size_t vertices=0;
            if (!(in>>std::quoted(m.name)>>t>>p>>vertices) || m.name.empty() || m.name.size()>80 ||
                t>=static_cast<unsigned>(AssetType::Count) || p>=static_cast<unsigned>(AssetProfile::Count) ||
                vertices==0 || vertices>kMaxModelVertices || vertices%3!=0) return false;
            m.vertices.resize(vertices);
            for (auto& v:m.vertices) {
                if (!(in>>v.position.x>>v.position.y>>v.position.z>>v.normal.x>>v.normal.y>>v.normal.z) ||
                    !std::isfinite(v.position.x) || !std::isfinite(v.position.y) || !std::isfinite(v.position.z) ||
                    !std::isfinite(v.normal.x) || !std::isfinite(v.normal.y) || !std::isfinite(v.normal.z)) return false;
            }
            if (!next.add(std::move(m))) return false;
            next.set(kAssetCount+i,{static_cast<AssetType>(t),static_cast<AssetProfile>(p)});
        }
        for (std::size_t i=0;i<next.replacements_.size();++i) {
            std::size_t index=0;
            if (!(in>>index) || (index!=0 && (!next.model(index) ||
                static_cast<std::size_t>(next.binding(index).type)!=i))) return false;
            next.replacements_[i]=index;
        }
    }
    in>>std::ws;
    if (!in.eof()) return false;
    *this=std::move(next);
    return true;
}
} // namespace voxel
