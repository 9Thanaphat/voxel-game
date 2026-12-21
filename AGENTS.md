# AGENTS.md — Engineering Rules for `voxel-game`

This file defines mandatory invariants for all contributors and AI coding agents working on this C++20 voxel engine.

## 1. Memory Ownership & RAII (Strict)
- **No raw owning pointers**: Never use `new`, `delete`, `malloc`, or `free` in `src/`.
  - Prefer value types (`std::vector`, `std::array`, structs) first.
  - Use `std::unique_ptr` for single-owner heap objects.
  - Avoid `std::shared_ptr` unless shared lifetime across threads is genuinely required (e.g., immutable chunk snapshots passed to meshing workers).
- **RAII wrappers for all C/OS/GPU handles**:
  - SDL objects: use `SdlSession`, `UniqueWindow`, `UniqueGlContext` (`src/core/SdlContext.hpp`).
  - OpenGL objects: use `gl::Buffer`, `gl::VertexArray`, `gl::Texture`, `gl::Program`, `gl::ShaderObj` (`src/gfx/GlHandle.hpp`).
  - Every RAII resource class MUST be non-copyable (`= delete`) and `noexcept`-movable using `std::exchange`.
- **Destruction order matters**:
  - In `App`, all owners of GPU handles (`entt::registry`, `Renderer`) MUST be declared *after* `UniqueGlContext` so they are destroyed *before* the OpenGL context is torn down.

## 2. Threading & Race-Condition Prevention
- **OpenGL is strictly single-threaded (Main Thread Only)**:
  - Never call `gl*` or `SDL_GL_*` from background worker threads.
  - `src/world/` (terrain generation, noise, greedy meshing, lighting propagation) MUST remain pure CPU code with zero OpenGL/SDL headers.
- **Worker thread ownership handoff**:
  - Always use `std::jthread` + `std::stop_token` for worker pools (never `std::thread::detach()`).
  - Pass immutable input snapshots (e.g., `std::shared_ptr<const Chunk>` or copied 18x18x18 padded neighborhood) into workers.
  - Return `ChunkMeshData` by value / `std::unique_ptr` through a mutex/bounded queue to the main thread for GPU upload.
- **No shared mutable state without synchronization**:
  - `entt::registry` is main-thread-only. Never read or mutate `registry` from worker threads.

## 3. OpenGL 4.6 Best Practices
- Prefer **Direct State Access (DSA)** (`glCreateBuffers`, `glNamedBufferStorage`, `glCreateVertexArrays`, `glProgramUniform*`) over legacy global bind-state calls.
- Keep vertex formats compact (`PackedVoxelVertex` = 8 bytes `uint32_t[2]` for voxel geometry + packed 4-channel light).
- Verify `GL_NO_ERROR` and zero warnings from the OpenGL debug callback in Debug builds.

## 4. ECS (EnTT) Guidelines
- **Never create 1 entity per voxel block.** Voxels live in contiguous `Chunk` arrays (`16x16x16` = 4 KiB).
- Use EnTT for coarse simulation/render entities: Player, Camera, Chunks (`ChunkTag`, `TerrainChunkTag`), Mobs, Trees, BuildPieces, Items, Particles.

## 5. Build & Verification
- Always build with CMake presets before finishing a task:
  ```powershell
  cmake --preset clang-debug
  cmake --build --preset clang-debug
  ctest --test-dir build/debug --output-on-failure
  .\build\debug\voxel_game.exe --smoke-test
  ```
- Code must compile with zero warnings under `-Wall -Wextra -Wpedantic -Wshadow -Wconversion -Wsign-conversion`.

## 6. UI Theme (Fixed Standard)
- All in-game UI panels, menus, buttons, chat, loading bar, and banners MUST use the unified monochrome theme:
  - Translucent black background: `glm::vec4{0.02f, 0.02f, 0.03f, 0.78f}`
  - Thin subtle white border: `glm::vec4{1.0f, 1.0f, 1.0f, 0.24f}`
  - Button default / hover: `{0.09, 0.09, 0.11, 0.80}` / `{0.22, 0.22, 0.25, 0.92}`
  - Crisp white text: `{1.0, 1.0, 1.0, 0.96}` (secondary: `{0.76, 0.76, 0.78, 0.88}`).
