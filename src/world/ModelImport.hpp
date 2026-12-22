#pragma once
#include "core/Types.hpp"
#include <glm/vec3.hpp>
#include <filesystem>
#include <optional>
#include <string>
#include <vector>

namespace voxel {
struct ModelVertex {
    glm::vec3 position{}, normal{};
    bool operator==(const ModelVertex&) const = default;
};
struct ImportedModel {
    std::string name;
    std::vector<ModelVertex> vertices;
    bool operator==(const ImportedModel&) const = default;
};
inline constexpr std::size_t kMaxModelVertices = 300000;
[[nodiscard]] std::optional<ImportedModel> importObj(const std::filesystem::path& path);
} // namespace voxel
