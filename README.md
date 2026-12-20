# Voxel Game (C++20)

3D voxel engine foundation built with **C++20**, **SDL3**, **OpenGL 4.6 Core (DSA / GLAD2)**, **EnTT**, **GLM**, and **FastNoiseLite**.

## Features
- Strict **RAII** ownership for SDL3 (`SdlSession`, `UniqueWindow`, `UniqueGlContext`) and OpenGL 4.6 handles (`gl::Buffer`, `gl::VertexArray`, `gl::Program`).
- **3D Cubic Chunk Engine (`16×16×16`)** with **Uniform Chunk Compaction** (empty air / solid chunks allocate zero heap memory) and **2D Column Metadata** caching (`ColumnCoord{x, z}`).
- **Multithreaded `ChunkWorkerPool`** (`std::jthread` + `std::stop_token`) using immutable 27-chunk `ChunkNeighborhood` snapshots (lock-free meshing, zero OpenGL calls off the main thread).
- **Realistic Multi-Noise World Generation (`FastNoiseLite`)**: Domain-warped Continentalness, Erosion, Ridged Peaks & Valleys, meandering rivers, slope-based cliff/snow/gravel/ice materials, 3D overhangs, and dual-noise Spaghetti + Cheese caves (`worldY ∈ [-128, +239]`).
- **Distant Horizon LOD (`F4`)**: Off-thread `64×64` coarse horizon tiles extending view distance to ~512 blocks, using a zero-Z-fighting near-column coverage mask and dynamic sky fog.
- **3D View-Frustum Culling** + bounded GPU uploads per frame (`<= 8` chunks/frame) + live window-title HUD stats.
- **8-byte packed voxel vertex** (`uvec2`, 4-byte geometry + 4-byte light) with neighbor-aware face culling, greedy meshing, 4-level vertex Ambient Occlusion (AO) with diagonal flip fix, and 4-channel colored voxel lighting.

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

# Run interactive app (optional --seed <int> --radius <1..32> --no-lod)
.\build\debug\voxel_game.exe --seed 1337 --radius 8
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
- **1–9, 0 / Mouse Wheel**: Select hotbar slot (`1-5`: Grass/Dirt/Stone/Sand/Wood, `6-0`: Warm/Blue/Green/Purple/Red Colored Lamps)
- **W / A / S / D**: Walk / Fly horizontally
- **Space**: Jump (Walk) / Swim up (Water) / Fly up (Fly)
- **Left Shift**: Swim down (Water) / Fly down (Fly)
- **Left Ctrl**: Sprint
- **Enter / `/`**: Open **Chat & Commands** (`/help`, `/time set day|sunset|night`, `/fly [on|off]`, `/tp x y z`, `/clear`; Up/Down for history)
- **T**: Cycle time of day (`DAY` → `SUNSET` → `NIGHT`) to test colored lights
- **F1**: Toggle wireframe mode
- **F2**: Toggle **Walk (Physics)** ↔ **Free Fly** mode
- **F3**: Toggle mob AI path visualization
- **F4**: Toggle **Distant Horizon LOD** (~512-block mountain vistas)
- **G**: Toggle **World Gen Sliders** (drag sliders to adjust mountain height, ridges, warp, water, snow, overhangs, caves, and seed live)
- **M**: Toggle **Top-Down Map** (scroll mouse wheel to zoom while open)
- **Esc**: Close panel/chat/map / Release mouse / Quit
