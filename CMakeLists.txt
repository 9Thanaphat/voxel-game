cmake_minimum_required(VERSION 3.25)

project(voxel_game
    VERSION 0.1.0
    DESCRIPTION "C++20 Voxel Engine (SDL3 + OpenGL 4.6 + EnTT + GLM)"
    LANGUAGES C CXX
)

# Export compile_commands.json for clangd / static analysis / AI tooling
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

# Enforce C++20 strictly with no compiler-specific extensions
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

option(VOXEL_ENABLE_ASAN "Enable AddressSanitizer/UBSan in Debug builds (when supported)" OFF)
option(VOXEL_WARNINGS_AS_ERRORS "Treat compiler warnings as errors" OFF)

# ---------------------------------------------------------------------------
# Dependencies via FetchContent (pinned tags, zero external package manager)
# ---------------------------------------------------------------------------
include(FetchContent)

# SDL3 (static library for clean single-exe deployment)
set(SDL_SHARED OFF CACHE BOOL "" FORCE)
set(SDL_STATIC ON CACHE BOOL "" FORCE)
set(SDL_TEST_LIBRARY OFF CACHE BOOL "" FORCE)
set(SDL_TESTS OFF CACHE BOOL "" FORCE)
set(SDL_EXAMPLES OFF CACHE BOOL "" FORCE)
FetchContent_Declare(
    SDL3
    GIT_REPOSITORY https://github.com/libsdl-org/SDL.git
    GIT_TAG        release-3.4.22
    GIT_SHALLOW    TRUE
)

# EnTT (header-only ECS)
FetchContent_Declare(
    EnTT
    GIT_REPOSITORY https://github.com/skypjack/entt.git
    GIT_TAG        v4.0.0
    GIT_SHALLOW    TRUE
)

# GLM (header-only math library)
set(GLM_BUILD_TESTS OFF CACHE BOOL "" FORCE)
set(GLM_BUILD_INSTALL OFF CACHE BOOL "" FORCE)
FetchContent_Declare(
    glm
    GIT_REPOSITORY https://github.com/g-truc/glm.git
    GIT_TAG        1.0.3
    GIT_SHALLOW    TRUE
)

FetchContent_MakeAvailable(SDL3 EnTT glm)

# Pre-generated GLAD2 (OpenGL 4.6 Core)
add_subdirectory(external/glad)

# ---------------------------------------------------------------------------
# Main executable target
# ---------------------------------------------------------------------------
add_executable(voxel_game
    src/main.cpp
    src/core/App.cpp
    src/gfx/Shader.cpp
    src/gfx/Renderer.cpp
    src/world/Chunk.cpp
    src/world/ChunkMesher.cpp
)

target_include_directories(voxel_game PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/src
)

target_link_libraries(voxel_game PRIVATE
    SDL3::SDL3-static
    glad
    EnTT::EnTT
    glm::glm
)

target_compile_definitions(voxel_game PRIVATE
    GLM_FORCE_RADIANS
    GLM_FORCE_DEPTH_ZERO_TO_ONE=0
    GLM_ENABLE_EXPERIMENTAL
    VOXEL_ASSETS_DIR="${CMAKE_CURRENT_SOURCE_DIR}/assets"
)

# ---------------------------------------------------------------------------
# Strict warnings (catch narrowing, shadowing, and ownership mistakes early)
# ---------------------------------------------------------------------------
if(MSVC)
    target_compile_options(voxel_game PRIVATE
        /W4
        /permissive-
        /Zc:__cplusplus
        $<$<BOOL:${VOXEL_WARNINGS_AS_ERRORS}>:/WX>
    )
else()
    target_compile_options(voxel_game PRIVATE
        -Wall
        -Wextra
        -Wpedantic
        -Wshadow
        -Wconversion
        -Wsign-conversion
        -Wnon-virtual-dtor
        -Woverloaded-virtual
        $<$<BOOL:${VOXEL_WARNINGS_AS_ERRORS}>:-Werror>
    )
    if(VOXEL_ENABLE_ASAN AND CMAKE_BUILD_TYPE STREQUAL "Debug")
        target_compile_options(voxel_game PRIVATE -fsanitize=address,undefined -fno-omit-frame-pointer)
        target_link_options(voxel_game PRIVATE -fsanitize=address,undefined)
    endif()
endif()

# Copy assets next to the executable so running directly from build dir works
add_custom_command(TARGET voxel_game POST_BUILD
    COMMAND ${CMAKE_COMMAND} -E copy_directory
        "${CMAKE_CURRENT_SOURCE_DIR}/assets"
        "$<TARGET_FILE_DIR:voxel_game>/assets"
    COMMENT "Copying shader/game assets to output directory"
)
