#pragma once

#include "gfx/GlHandle.hpp"

#include <filesystem>

namespace voxel::gl {

/// Loads, compiles, and links a vertex + fragment GLSL shader pair into an RAII Program.
[[nodiscard]] Program loadShaderProgram(
    const std::filesystem::path& vertPath,
    const std::filesystem::path& fragPath);

} // namespace voxel::gl
