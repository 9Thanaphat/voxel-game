# Architecture Overview

## Tech Stack
- **Language**: C++20 (`clang++` via LLVM-MinGW UCRT, CMake + Ninja)
- **Window / Input / Timing**: SDL3 (`release-3.4.22`, statically linked via FetchContent)
- **Graphics**: OpenGL 4.6 Core with Direct State Access (DSA) via pre-generated GLAD2 (`external/glad`)
- **ECS**: EnTT (`v4.0.0`, header-only via FetchContent)
- **Math**: GLM (`1.0.3`, header-only via FetchContent)
- **Noise**: FastNoiseLite (`v1.1.1`, header-only via FetchContent)

## Module Boundaries

```text
src/
├── main.cpp                    # Thin CLI (--smoke-test, --seed, --radius) + exception boundary
├── core/
│   ├── Types.hpp               # Fixed-width aliases, BlockId, LightSample (16-bit), ChunkCoord/ColumnCoord
│   ├── SdlContext.hpp          # Move-only RAII SDL3 handles
│   ├── ChatSystem.hpp/.cpp     # Pure CPU chat feed, history, and slash-command parser
│   ├── WorldGenUi.hpp/.cpp     # Pure CPU interactive World Gen sliders layout & hit-testing
│   └── App.hpp/.cpp            # Lifecycle, input, fixed RAII destruction order, HUD/commands
├── ecs/
│   └── Components.hpp          # EnTT components (Transform, Camera, PlayerController, ChunkGpuMesh, kHotbarBlocks)
├── gfx/
│   ├── GlHandle.hpp            # Move-only RAII OpenGL 4.6 DSA handles
│   ├── DebugCallback.hpp       # OpenGL 4.6 synchronous debug message callback
│   ├── Frustum.hpp             # Pure GLM 6-plane 3D view-frustum culling
│   ├── BitmapFont.hpp          # Embedded 8x8 ASCII bitmap font atlas (GL_R8)
│   ├── Shader.hpp/.cpp         # GLSL compiler/linker -> gl::Program
│   └── Renderer.hpp/.cpp       # Opaque chunks, cube mobs, translucent water, overlays, map, batched HUD
└── world/                      # Pure CPU library (`voxel_world`, zero OpenGL/SDL headers)
    ├── Chunk.hpp/.cpp          # 16x16x16 block + light storage with Uniform Compaction & CoW clone()
    ├── TerrainGenerator.hpp/.cpp # Domain-warped Multi-Noise + Splines, 3D overhangs, caves, slope biomes
    ├── HorizonLod.hpp/.cpp     # Coarse 64x64 distant horizon LOD tile builder (pure CPU)
    ├── VoxelLight.hpp/.cpp     # 4-channel (R, G, B, Sky) BFS light propagation & removal
    ├── ChunkMesher.hpp/.cpp    # Lock-free AO-preserving Greedy Mesher (opaque + 80% translucent water)
    ├── ChunkWorkerPool.hpp/.cpp # Versioned std::jthread + stop_token worker pool
    ├── VoxelRaycast.hpp        # 3D Amanatides & Woo DDA raycast
    ├── Physics.hpp/.cpp        # Sub-stepped axis-separated AABB collision, gravity, jumping, swimming
    ├── MobSystem.hpp/.cpp      # Autonomous wandering cube AI, 1-block auto-jump, terrain-hugging path
    └── World.hpp/.cpp          # 3D streaming, hysteresis, backpressure, CoW edits, top-down map builder
```

## Packed Voxel Vertex Format (`PackedVoxelVertex = uvec2`, 8 bytes)

### `data0` (32 bits)
| Bits | Width | Field | Range |
|---|---:|---|---|
| `0..4` | 5 | Local X | `0..16` |
| `5..9` | 5 | Local Y | `0..16` |
| `10..14` | 5 | Local Z | `0..16` |
| `15..17` | 3 | Face Normal Index (`+X,-X,+Y,-Y,+Z,-Z`) | `0..5` |
| `18..19` | 2 | Vertex Ambient Occlusion | `0..3` |
| `20..27` | 8 | Block ID | `0..255` |
| `28..31` | 4 | Flags (bit 0 = lowered liquid surface `Y - 0.2`) | `0..15` |

### `data1` (32 bits)
| Bits | Width | Field | Range |
|---|---:|---|---|
| `0..3` | 4 | Red Block Light | `0..15` |
| `4..7` | 4 | Green Block Light | `0..15` |
| `8..11` | 4 | Blue Block Light | `0..15` |
| `12..15` | 4 | Skylight | `0..15` |
| `16..31` | 16 | Reserved (future texture/UV/biome flags) | — |

## Implemented Systems
- [x] **3D Cubic Chunk Streaming & Uniform Compaction** (`16×16×16` chunks, `worldY ∈ [-128, +239]`, `ColumnMeta` cache)
- [x] **Realistic Multi-Noise Terrain & Giant Mountains** (Domain Warping, Continentalness/Erosion/Ridged Splines, Rivers, 3D Overhangs, Dual-Noise Caves, Slope Materials)
- [x] **Distant Horizon LOD (`F4`)** (`64×64` coarse horizon tiles out to ~512 blocks + `GL_R8` near-column coverage mask)
- [x] **Versioned `std::jthread` Worker Pool** with queue backpressure & immutable 27-chunk snapshots
- [x] **AO-Preserving Greedy Meshing** (opaque + 80% translucent water pass)
- [x] **3D View-Frustum Culling** (Gribb-Hartmann + p-vertex AABB)
- [x] **4-Channel Colored Voxel Lighting** (`Sky + RGB` BFS propagation/removal + Day/Sunset/Night)
- [x] **3D DDA Raycast & CoW Block Editing** + **Sub-Stepped AABB Player Physics** (Walk/Swim/Fly)
- [x] **In-Game HUD**: 10-Slot Hotbar, Top-Down Map (`M`), Chat & Slash Commands (`Enter`/`/`), Live World Gen Sliders (`G`)
- [x] **Autonomous Wandering Cube Mobs** with terrain-following path visualization (`F3`)

## Next Milestones
1. **Texture Array (`GL_TEXTURE_2D_ARRAY`)**: Replace flat block colors with pixel-art textures tiled via `fract()` in `voxel.frag` (compatible with Greedy Meshing).
2. **World Save / Load (Region Files)**: Persist modified chunks to disk with RLE/LZ4 compression so edits survive chunk unloads.
3. **Terraria-Style Vertical Strata & Biomes**: Expand vertical world depth (Sky Islands → Surface Biomes → Underground → Cavern → Underworld) with ores and structures.
4. **Inventory, Dropped Items, Tools & Crafting**: Block-drop EnTT entities, mining speeds/tiers, and crafting recipes.
5. **Combat, Enemies & Audio**: Health/damage, enemy AI behaviors, and SDL3 sound effects/ambient music.
