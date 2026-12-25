cmake_minimum_required(VERSION 3.25)

project(voxel_game
    VERSION 0.2.0
    DESCRIPTION "C++20 3D Voxel Engine (SDL3 + OpenGL 4.6 + EnTT + GLM + FastNoiseLite)"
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

# FastNoiseLite (header-only noise library, no upstream CMakeLists.txt)
FetchContent_Declare(
    FastNoiseLite
    GIT_REPOSITORY https://github.com/Auburn/FastNoiseLite.git
    GIT_TAG        v1.1.1
    GIT_SHALLOW    TRUE
)

# OpenType shaping for Thai combining marks in the UI.
set(HB_BUILD_SUBSET OFF CACHE BOOL "" FORCE)
set(HB_BUILD_UTILS OFF CACHE BOOL "" FORCE)
FetchContent_Declare(
    harfbuzz
    GIT_REPOSITORY https://github.com/harfbuzz/harfbuzz.git
    GIT_TAG        10.4.0
    GIT_SHALLOW    TRUE
)

FetchContent_MakeAvailable(SDL3 EnTT glm FastNoiseLite harfbuzz)
if(CMAKE_CXX_COMPILER_ID MATCHES "Clang")
    # HarfBuzz uses variable-length table views that Clang's bounds warning cannot model.
    target_compile_options(harfbuzz PRIVATE -Wno-array-bounds)
endif()

add_library(FastNoiseLite INTERFACE)
add_library(FastNoiseLite::FastNoiseLite ALIAS FastNoiseLite)
target_include_directories(FastNoiseLite SYSTEM INTERFACE
    "${fastnoiselite_SOURCE_DIR}/Cpp"
)

# Pre-generated GLAD2 (OpenGL 4.6 Core)
add_subdirectory(external/glad)

# ---------------------------------------------------------------------------
# Shared warning & sanitizer helper
# ---------------------------------------------------------------------------
function(voxel_apply_compiler_options target_name)
    if(MSVC)
        target_compile_options(${target_name} PRIVATE
            /W4
            /permissive-
            /Zc:__cplusplus
            $<$<BOOL:${VOXEL_WARNINGS_AS_ERRORS}>:/WX>
        )
    else()
        target_compile_options(${target_name} PRIVATE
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
            target_compile_options(${target_name} PRIVATE -fsanitize=address,undefined -fno-omit-frame-pointer)
            target_link_options(${target_name} PRIVATE -fsanitize=address,undefined)
        endif()
    endif()
endfunction()

# ---------------------------------------------------------------------------
# Pure CPU world library (zero OpenGL / SDL dependencies -> testable headless)
# ---------------------------------------------------------------------------
add_library(voxel_world STATIC
    src/core/BuildWheelUi.cpp
    src/core/ChatSystem.cpp
    src/core/ColonyUi.cpp
    src/core/CraftUi.cpp
    src/core/MainMenuUi.cpp
    src/core/StorageUi.cpp
    src/core/SpringSettingsUi.cpp
    src/core/WaterwheelUi.cpp
    src/core/WorldGenUi.cpp
    src/world/Chunk.cpp
    src/world/ChunkMesher.cpp
    src/world/ChunkSurfaceNets.cpp
    src/world/ColonySystem.cpp
    src/world/DayNightCycle.cpp
    src/world/TerrainGenerator.cpp
    src/world/ChunkWorkerPool.cpp
    src/world/Physics.cpp
    src/world/StorageSystem.cpp
    src/world/InventorySystem.cpp
    src/world/VoxelLight.cpp
    src/world/VoxelWaterSim.cpp
    src/world/VoronoiFracture.cpp
    src/world/MobSystem.cpp
    src/world/TreeSystem.cpp
    src/world/FelledLogSystem.cpp
    src/world/MeshSlicer.cpp
    src/world/HeightmapChunk.cpp
    src/world/HeightmapMesher.cpp
    src/world/CarveVolume.cpp
    src/world/CaveWaterSystem.cpp
    src/world/VoxelSurfaceMesher.cpp
    src/world/MineDualHeightmap.cpp
    src/world/RiverSystem.cpp
    src/world/BuildSystem.cpp
    src/world/WaterwheelSystem.cpp
    src/world/WeatherSystem.cpp
    src/world/PrefabSystem.cpp
    src/world/AnimationSystem.cpp
    src/world/BbModelSystem.cpp
    src/world/ClayFormingSystem.cpp
    src/world/KilnSystem.cpp
    src/world/PlanetFrame.cpp
    src/world/EarthDemLoader.cpp
    src/world/Etopo15sTileStore.cpp
    src/world/CubeSpherePlanet.cpp
    src/world/PlanetSurfacePatch.cpp
    src/world/PlayerSkin.cpp
    src/world/AssetCatalog.cpp
    src/world/ModelImport.cpp
    src/core/AssetBrowser.cpp
    src/core/SkinEditor.cpp
    src/core/AnimationEditor.cpp
)

target_include_directories(voxel_world PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/src
)

target_link_libraries(voxel_world PUBLIC
    glm::glm
    FastNoiseLite::FastNoiseLite
)

target_compile_definitions(voxel_world PUBLIC
    GLM_FORCE_RADIANS
    GLM_FORCE_DEPTH_ZERO_TO_ONE=0
    GLM_ENABLE_EXPERIMENTAL
)

voxel_apply_compiler_options(voxel_world)

# ---------------------------------------------------------------------------
# Main executable target
# ---------------------------------------------------------------------------
add_executable(voxel_game
    src/main.cpp
    src/core/App.cpp
    src/gfx/Shader.cpp
    src/gfx/Renderer.cpp
    src/gfx/TextureLoader.cpp
    src/gfx/UiFont.cpp
    src/world/World.cpp
)

target_link_libraries(voxel_game PRIVATE
    voxel_world
    SDL3::SDL3-static
    glad
    EnTT::EnTT
    harfbuzz
)
target_include_directories(voxel_game SYSTEM PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/external/stb)

target_compile_definitions(voxel_game PRIVATE
    VOXEL_ASSETS_DIR="${CMAKE_CURRENT_SOURCE_DIR}/assets"
)

voxel_apply_compiler_options(voxel_game)

# Copy assets next to the executable so running directly from build dir works
add_custom_command(TARGET voxel_game POST_BUILD
    COMMAND ${CMAKE_COMMAND} -E copy_directory
        "${CMAKE_CURRENT_SOURCE_DIR}/assets"
        "$<TARGET_FILE_DIR:voxel_game>/assets"
    COMMENT "Copying shader/game assets to output directory"
)

# ---------------------------------------------------------------------------
# Pure CPU Unit Tests (CTest)
# ---------------------------------------------------------------------------
enable_testing()

add_executable(voxel_tests
    tests/test_world_systems.cpp
)

target_link_libraries(voxel_tests PRIVATE
    voxel_world
)

voxel_apply_compiler_options(voxel_tests)

add_test(NAME voxel_world_systems COMMAND voxel_tests)
