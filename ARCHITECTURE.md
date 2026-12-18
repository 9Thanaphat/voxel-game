# Architecture Overview

## Tech Stack
- **Language**: C++20 (`clang++` via LLVM-MinGW UCRT, CMake + Ninja)
- **Window / Input / Timing**: SDL3 (`release-3.4.22`, statically linked via FetchContent)
- **Graphics**: OpenGL 4.6 Core with Direct State Access (DSA) via pre-generated GLAD2 (`external/glad`)
- **ECS**: EnTT (`v4.0.0`, header-only via FetchContent)
- **Math**: GLM (`1.0.3`, header-only via FetchContent)

## Module Boundaries

```text
src/
├── main.cpp              # Thin CLI + exception boundary
├── core/
│   ├── Types.hpp         # Fixed-width aliases, BlockId, ChunkCoord + hash
│   ├── SdlContext.hpp    # Move-only RAII SDL3 handles
│   └── App.hpp/.cpp      # Owns lifecycle, event loop, fixed destruction order
├── ecs/
│   └── Components.hpp    # EnTT components (Transform, Camera, FlyController, ChunkGpuMesh)
├── gfx/
│   ├── GlHandle.hpp      # Move-only RAII OpenGL 4.6 handles
│   ├── DebugCallback.hpp # OpenGL 4.6 synchronous debug message callback
│   ├── Shader.hpp/.cpp   # GLSL compiler/linker -> gl::Program
│   └── Renderer.hpp/.cpp # Main-thread DSA uploader & draw loop
└── world/
    ├── Chunk.hpp/.cpp        # Pure CPU 16x16x16 flat voxel storage (4 KiB)
    └── ChunkMesher.hpp/.cpp  # Pure CPU face-culled + AO mesher -> 4-byte packed vertices
```

## Packed Voxel Vertex Format (`PackedVoxelVertex = uint32_t`, 4 bytes)

| Bits | Width | Field | Range |
|---|---:|---|---|
| `0..4` | 5 | Local X | `0..16` |
| `5..9` | 5 | Local Y | `0..16` |
| `10..14` | 5 | Local Z | `0..16` |
| `15..17` | 3 | Face Normal Index (`+X,-X,+Y,-Y,+Z,-Z`) | `0..5` |
| `18..19` | 2 | Vertex Ambient Occlusion | `0..3` |
| `20..27` | 8 | Block ID | `0..255` |
| `28..31` | 4 | Reserved (Sunlight / Flags) | `0..15` |

## Recommended Next Milestones
1. **Multithreaded Chunk Worker Pool**: `std::jthread` pool generating terrain (e.g., FastNoiseLite) and running `buildChunkMesh` off-thread, sending `ChunkMeshData` via thread-safe queue to main thread.
2. **Greedy Meshing**: Merge coplanar adjacent faces with matching `(blockId, ao)` inside `ChunkMesher.cpp` (zero renderer API changes needed if vertex format stays packed).
3. **Chunk Streaming & Frustum Culling**: Load/unload chunks around the camera `Transform`, skip drawing chunks outside the view frustum.
4. **Texture Array (`GL_TEXTURE_2D_ARRAY`)**: Replace procedural block colors in `voxel.vert` with crisp pixel-art block textures + mipmaps.
5. **Voxel Raycast (DDA) & Block Editing**: Break/place blocks and dirty-remesh affected chunk + edge neighbors.
6. **Multi-Draw Indirect (MDI) + Mega-Buffer**: Suballocate chunk meshes inside a single large SSBO/VBO to render thousands of chunks in 1 draw call.
