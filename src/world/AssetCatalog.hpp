#pragma once
#include "world/AnimationSystem.hpp"
#include "world/ToolSystem.hpp"
#include "world/ModelImport.hpp"
#include <array>

namespace voxel {
enum class AssetType : u8 { Axe, Pickaxe, Shovel, Chisel, Item, Material, Count };
enum class AssetProfile : u8 { None, Axe, Pickaxe, Shovel, Chisel, Count };
inline constexpr std::size_t kAssetCount = 5;
struct AssetBinding {
    AssetType type = AssetType::Item;
    AssetProfile profile = AssetProfile::None;
    bool operator==(const AssetBinding&) const = default;
};
[[nodiscard]] const char* assetName(std::size_t index) noexcept;
[[nodiscard]] const char* assetTypeName(AssetType type) noexcept;
[[nodiscard]] const char* assetProfileName(AssetProfile profile) noexcept;
[[nodiscard]] AnimationTarget profileTarget(AssetProfile profile) noexcept;

class AssetCatalog {
public:
    AssetCatalog() noexcept;
    [[nodiscard]] const AssetBinding& binding(std::size_t index) const noexcept;
    void set(std::size_t index, AssetBinding binding) noexcept;
    [[nodiscard]] AssetProfile profileFor(ToolType tool) const noexcept;
    [[nodiscard]] std::size_t size() const noexcept { return kAssetCount+models_.size(); }
    [[nodiscard]] std::string name(std::size_t index) const;
    [[nodiscard]] const ImportedModel* model(std::size_t index) const noexcept;
    [[nodiscard]] bool add(ImportedModel model);
    [[nodiscard]] bool toggleReplacement(std::size_t index) noexcept;
    [[nodiscard]] std::optional<std::size_t> replacement(ToolType tool) const noexcept;
    [[nodiscard]] bool save(const std::filesystem::path& path) const;
    [[nodiscard]] bool load(const std::filesystem::path& path);
    bool operator==(const AssetCatalog&) const = default;
private:
    std::array<AssetBinding,kAssetCount> bindings_;
    std::vector<ImportedModel> models_;
    std::vector<AssetBinding> importedBindings_;
    std::array<std::size_t,4> replacements_{};
};
} // namespace voxel
