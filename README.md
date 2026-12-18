# Voxel Game (C++20)

3D voxel engine foundation built with **C++20**, **SDL3**, **OpenGL 4.6 Core (DSA / GLAD2)**, **EnTT**, **GLM**, and **FastNoiseLite**.

## Features
- Strict **RAII** ownership for SDL3 (`SdlSession`, `UniqueWindow`, `UniqueGlContext`) and OpenGL 4.6 handles (`gl::Buffer`, `gl::VertexArray`, `gl::Program`).
- **3D Cubic Chunk Engine (`16×16×16`)** with **Uniform Chunk Compaction** (empty air / solid chunks allocate zero heap memory) and **2D Column Metadata** caching (`ColumnCoord{x, z}`).
- **Multithreaded `ChunkWorkerPool`** (`std::jthread` + `std::stop_token`) using immutable 27-chunk `ChunkNeighborhood` snapshots (lock-free meshing, zero OpenGL calls off the main thread).
- **Basic 3D Procedural Terrain (`FastNoiseLite`)**: 2D OpenSimplex2 FBm surface heightmap + 3D underground cave carving.
- **3D View-Frustum Culling** + bounded GPU uploads per frame (`<= 8` chunks/frame) + live window-title HUD stats.
- **4-byte packed voxel vertex** (`uint32_t`) with neighbor-aware face culling and 4-level vertex Ambient Occlusion (AO) with diagonal flip fix.

## Build, Test & Run (Windows / Clang + Ninja)

```powershell
# Configure (fetches SDL3, EnTT, GLM, FastNoiseLite via CMake FetchContent)
cmake --preset clang-debug

# Build
cmake --build --preset clang-debug

# Run pure CPU unit tests (Chunk, TerrainGenerator, Mesher, Frustum, WorkerPool)
ctest --test-dir build/debug --output-on-failure

# Run end-to-end GPU + multithreaded streaming smoke test
.\build\debug\voxel_game.exe --smoke-test

# Run interactive app (optional --seed <int> --radius <1..16>)
.\build\debug\voxel_game.exe --seed 1337 --radius 6
```

For optimized builds:
```powershell
cmake --preset clang-release
cmake --build --preset clang-release
.\build\release\voxel_game.exe
```

## Controls
- **Left Click**: Capture mouse / **Break block** (click or hold)
- **Right Click**: **Place selected block** (prevents placing inside player collider)
- **1–7 / Mouse Wheel**: Select block (`Grass`, `Dirt`, `Stone`, `Sand`, `Wood`, `Leaves`, `Snow`)
- **W / A / S / D**: Walk / Fly horizontally
- **Space**: Jump (Walk) / Swim up (Water) / Fly up (Fly)
- **Left Shift**: Swim down (Water) / Fly down (Fly)
- **Left Ctrl**: Sprint
- **F1**: Toggle wireframe mode
- **F2**: Toggle **Walk (Physics)** ↔ **Free Fly** mode
- **Esc**: Release mouse / Quit
