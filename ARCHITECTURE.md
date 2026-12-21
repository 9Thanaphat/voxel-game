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
├── main.cpp                      # Thin CLI (--smoke-test, --seed, --radius) + exception boundary
├── core/
│   ├── Types.hpp                 # Fixed-width aliases, BlockId, LightSample (16-bit), ChunkCoord/ColumnCoord
│   ├── SdlContext.hpp            # Move-only RAII SDL3 handles
│   ├── BuildWheelUi.hpp/.cpp     # Pure CPU hold-[B] radial Build Wheel (shape + Wood/Stone/Dirt material)
│   ├── ChatSystem.hpp/.cpp       # Pure CPU chat feed, history, and slash-command parser
│   ├── ColonyUi.hpp/.cpp         # Pure CPU Colony Roster & NPC Inspector UI ([V])
│   ├── CraftUi.hpp/.cpp          # Pure CPU Resources Bag ([C]) & crafting panel layout/hit-testing
│   ├── MainMenuUi.hpp/.cpp       # Pure CPU Main Menu & Loading Bar layout/state
│   ├── StorageUi.hpp/.cpp        # Pure CPU 3x3 (9-slot) Storage Crate UI ([E], per-resource & deposit-all)
│   ├── WorldGenUi.hpp/.cpp       # Pure CPU interactive World Gen sliders layout & hit-testing
│   └── App.hpp/.cpp              # Lifecycle (MainMenu -> Loading -> Playing), input, RAII order, HUD/commands
├── ecs/
│   └── Components.hpp            # EnTT components (Transform, Camera, PlayerController, Chunks, Trees, Mobs, Builds)
├── gfx/
│   ├── GlHandle.hpp              # Move-only RAII OpenGL 4.6 DSA handles
│   ├── DebugCallback.hpp         # OpenGL 4.6 synchronous debug message callback
│   ├── Frustum.hpp               # Pure GLM 6-plane 3D view-frustum culling
│   ├── BitmapFont.hpp            # Embedded 8x8 ASCII bitmap font atlas (GL_R8)
│   ├── TextureLoader.hpp/.cpp    # Editable foliage PNG asset loader/generator (assets/textures)
│   ├── Shader.hpp/.cpp           # GLSL compiler/linker -> gl::Program
│   └── Renderer.hpp/.cpp         # Shadow map, terrain/voxel/tree/build/capsule/falling-chunk passes, overlays, 2D HUD
└── world/                        # Pure CPU library (`voxel_world`, zero OpenGL/SDL headers)
    ├── Chunk.hpp/.cpp            # 16x16x16 block + light storage with Uniform Compaction & CoW clone()
    ├── TerrainGenerator.hpp/.cpp # Realistic Multi-Noise + Splines, Superflat preset, Mine cavern generator
    ├── HeightmapChunk.hpp/.cpp   # Adaptive 17x17 Overworld heightmap samples & triangle raycast/brush falloff
    ├── HeightmapMesher.hpp/.cpp  # 0.125m/0.25m/0.50m adaptive micro-voxel terrain + water mesher
    ├── RiverSystem.hpp/.cpp      # Deterministic spline mountain-to-sea rivers & channel carving
    ├── WaterSolver.hpp           # Mei et al. (2007) Virtual-Pipe shallow-water trench solver
    ├── TreeSystem.hpp/.cpp       # Deterministic multi-species skeletal growth, trunks & foliage clusters
    ├── BuildSystem.hpp/.cpp      # Grid build pieces (Floor/Wall/Ramp/Roof, Wood/Stone/Dirt), 0.125m carving & detached islands
    ├── PrefabSystem.hpp/.cpp     # Prefab centering/collision bounds calculation & VOXEL_PREFAB_V2 save/load
    ├── ColonySystem.hpp/.cpp     # Bot Village NPC roles/stats/6-slot inventory, tree locks, territory & 2-tier simulation LOD
    ├── StorageSystem.hpp/.cpp    # 9-slot Storage Crates (Stockpile, NPC Home, Player) & raycast targeting
    ├── DayNightCycle.hpp/.cpp    # Continuous Day/Night clock, sky/sun/moon lighting & `/time speed`
    ├── ToolSystem.hpp            # Hotbar tools (Axe/Pickaxe/Shovel/Chisel/Crate) & PlayerMaterials bag
    ├── RegionMeta.hpp            # World region names & difficulty tier metadata
    ├── VoxelLight.hpp/.cpp       # 4-channel (R, G, B, Sky) BFS light propagation & removal
    ├── ChunkMesher.hpp/.cpp      # Lock-free AO-preserving Greedy Mesher (opaque + 80% translucent water)
    ├── ChunkWorkerPool.hpp/.cpp  # Prioritized std::jthread + stop_token worker pool
    ├── VoxelRaycast.hpp          # 3D Amanatides & Woo DDA raycast
    ├── Physics.hpp/.cpp          # Sub-stepped heightmap/voxel AABB physics (Walk/Swim/Fly)
    ├── MobSystem.hpp/.cpp        # Autonomous wandering cube AI & path visualization
    └── World.hpp/.cpp            # Column/chunk streaming, loading readiness tracker, terraform & water sim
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
| `16..31` | 16 | Reserved | — |

## Implemented Systems
- [x] **Standalone Main Menu & Chunk Pre-Load Screen**: Launches into clean monochrome Main Menu (no background world); `Play` streams surrounding chunks behind a live progress bar, while `Prefab` launches directly into a clean **Superflat** build world.
- [x] **Adaptive Micro-Voxel Overworld + 3D Mine Layer**: Smooth/stepped heightmap terrain (`0.125m` near / `0.25m` mid / `0.50m` far LOD) with spline rivers & dynamic shallow-water pipe flow, paired with instanced 3D blocky underground mines (`[E]`).
- [x] **Prioritized `std::jthread` Worker Pool**: Async column & chunk generation/meshing (`Mesh > ColumnMeta > ChunkGen`) with immutable snapshots and bounded GPU uploads.
- [x] **Directional Sun Shadow Map & 4-Channel Voxel Lighting**: Shadow mapping across terrain/chunks/trees/builds plus `Sky + RGB` BFS lighting and `Day / Sunset / Night` presets.
- [x] **Dynamic Trees, Radial Build Wheel & Falling Voxel Islands**: Growable/choppable skeletal trees (`F5` foliage PNG reload), Hotbar tools (`Axe`/`Pickaxe`/`Shovel`/`Chisel`/`Storage Crate`), `[B]` Build Mode & Hold-`[B]` Radial Wheel (`Floor`/`Wall`/`Ramp`/`Roof` in `Wood`/`Stone`/`Dirt` consuming `PlayerMaterials`), structural collapse, `0.125m` Chisel carving with disconnected island rigid-body chunks, and `.prefab` calibration/save (`[F6]`/`[F7]`/`[F8]`).
- [x] **Colony Bot Village, 9-Slot Storage Crates & Day/Night Cycle**: Procedural 3D Capsule NPCs with overhead nameplates, roles (`Lumberjack`/`Miner`/`Farmer`/`Builder` stub), stats, 6-slot inventories, mock houses, 9-slot `StorageCrate` UI (`[E]`), 2-tier simulation LOD (Active 3D + ~1 Hz abstract background sim while away/in Mine), Colony Roster (`[V]`), and continuous Day/Night clock.
- [x] **Unified Monochrome HUD**: 10-Slot Hotbar, Top-Down Map (`[M]` with Colony territory, Stockpile & live/abstract NPC markers), Resources Bag (`[C]`), Chat & Slash Commands (`Enter`/`/`), Live World Gen Sliders (`[G]`), and path view (`[F3]`).
