# Voxel Game (C++20)

Minecraft-style voxel engine foundation built with **C++20**, **SDL3**, **OpenGL 4.6 Core (DSA / GLAD2)**, **EnTT**, and **GLM**.

## Features Included in Starter
- Strict **RAII** ownership for SDL3 (`SdlSession`, `UniqueWindow`, `UniqueGlContext`) and OpenGL 4.6 handles (`gl::Buffer`, `gl::VertexArray`, `gl::Program`).
- **OpenGL 4.6 Direct State Access (DSA)** + synchronous Debug Callback in Debug builds.
- **4-byte packed voxel vertex** (`uint32_t`) with neighbor-aware face culling and 4-level vertex Ambient Occlusion (AO) with diagonal flip fix.
- **EnTT ECS** managing camera/player and chunk GPU renderables, with flat 4 KiB `Chunk` storage separated from ECS.
- Pure CPU `src/world/` layer ready for multithreaded `std::jthread` chunk generation & greedy meshing.

## Build & Run (Windows / Clang + Ninja)

```powershell
# Configure (first run downloads SDL3, EnTT, GLM via CMake FetchContent)
cmake --preset clang-debug

# Build
cmake --build --preset clang-debug

# Run
.\build\debug\voxel_game.exe

# Headless smoke test (renders 3 frames and verifies GL_NO_ERROR)
.\build\debug\voxel_game.exe --smoke-test
```

For optimized builds:
```powershell
cmake --preset clang-release
cmake --build --preset clang-release
.\build\release\voxel_game.exe
```

## Controls
- **Left Click**: Capture mouse to look around
- **W / A / S / D**: Move horizontally/forward
- **Space / Left Shift**: Fly up / down
- **Left Ctrl**: Sprint (2.5x speed)
- **F1**: Toggle wireframe mode (inspect voxel mesh & face culling)
- **Esc**: Release mouse / Quit
