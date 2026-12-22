# Voxel Game (C++20)

3D voxel & micro-voxel terrain sandbox built with **C++20**, **SDL3**, **OpenGL 4.6 Core (DSA / GLAD2)**, **EnTT**, **GLM**, and **FastNoiseLite**.

## Features
- **Strict RAII & Single-Thread GL**: `SdlSession`, `UniqueWindow`, `UniqueGlContext`, `gl::Buffer`, `gl::VertexArray`, `gl::Program`, and `World` destroyed in strict dependency order; pure CPU `voxel_world` static library verified via headless CTest.
- **Standalone Main Menu & World Loading Screen**: Clean monochrome Main Menu (`PLAY` / `PREFAB` / `EXIT`) without background world generation; pressing **Play** streams surrounding terrain behind a loading progress bar before entering gameplay, and **Prefab** loads into a flat **Superflat** build world.
- **Adaptive Heightmap Overworld + Underground 3D Mines**: Multi-noise continents, mountains, spline rivers with Mei et al. (2007) virtual-pipe shallow-water simulation, directional sun shadows, and `[E]` entry into instanced 3D voxel mines (`16×16×16` greedy-meshed chunks with 4-channel `Sky + RGB` lighting).
- **Dynamic Trees, Terraforming & 0.125m Chisel Building**: Choppable growing trees, circular Raise/Lower/Flatten terraform brushes, Floor/Wall/Ramp/Roof construction with structural collapse, `0.125m` micro-voxel chisel carving that detaches floating voxel islands as tumbling rigid bodies, and a **Prefab Editor** (`F6` center/bounds, `F7` save).

## Build, Test & Run (Windows / Clang + Ninja)

```powershell
# Configure (fetches SDL3, EnTT, GLM, FastNoiseLite via CMake FetchContent)
cmake --preset clang-debug

# Build
cmake --build --preset clang-debug

# Run pure CPU unit tests
ctest --test-dir build/debug --output-on-failure

# Run end-to-end GPU + multithreaded streaming smoke test
.\build\debug\voxel_game.exe --smoke-test

# Run interactive app (optional --seed <int> --radius <1..32>)
.\build\debug\voxel_game.exe --seed 1337 --radius 8
```

For optimized builds:
```powershell
cmake --preset clang-release
cmake --build --preset clang-release
.\build\release\voxel_game.exe
```

## Controls
- **Main Menu**: `PLAY` (Overworld with loading bar), `PREFAB` (Superflat Prefab Editor), `EXIT`
- **1–5**: Tools (`1` Axe, `2` Pickaxe, `3` Shovel [`LMB` Dig/+Dirt, `RMB` Raise, `T` Flatten], `4` Chisel [`T` Size], `5` Storage Crate `BOX`)
- **B**: Tap to toggle **Build Mode**, Hold (`>= 0.18s`) to open **Radial Build Wheel** (`Floor`/`Wall`/`Ramp`/`Roof` + `Wood`/`Stone`/`Dirt`); in Build Mode: `LMB` place (consumes materials), `RMB` exit, `Q` cycle material, `R` rotate, `Shift+X` demolish & refund material
- **C**: Toggle **Resources Bag** (`Wood`, `Stone`, `Dirt`, `Copper Ore`, `Iron Ore`, `Food`)
- **E**: Open targeted Storage Crate (3×3 UI) / Enter or exit Underground Mine layer
- **V**: Toggle **Colony Roster & NPC Inspector** (Stats, 6-slot inventory, role cycle, Stockpile/Home deposit preference)
- **W / A / S / D / Space / Left Shift / Left Ctrl**: Move, Jump/Swim/Fly, Crouch/Down, Sprint
- **Enter / `/`**: Open Chat & Slash Commands (`/help`, `/time set day|sunset|night`, `/time speed <x>`, `/fly`, `/tp x y z`, `/spawn`, `/grow`, `/reload_textures`)
- **T**: Toggle Shovel Dig/Flatten mode (slot `3`), cycle Chisel brush size (slot `4`), or cycle time of day (`DAY` → `SUNSET` → `NIGHT`)
- **G**: Toggle World Gen Sliders (Overworld Play mode)
- **M**: Toggle Top-Down Map with Colony territory, Stockpile, and NPC role markers (`Mouse Wheel` to zoom)
- **F1 / F2 / F3 / F5**: Wireframe / Toggle Fly / Mob Paths / Reload foliage PNG textures
- **F6 / F7 / F8** (Prefab Mode): Calculate & center bounds / Save `.prefab` / Return to Main Menu
- **Esc**: Close UI panel / Release mouse / Cancel loading to Menu / Quit

## Importing models in Asset Browser

1. Open **Asset Browser** from the main menu and select **Import**.
2. Choose a Wavefront `.obj` file. The model appears in the grid. Use the arrow buttons to change pages.
3. Select the model to preview it in FPS or TPS. Right-drag the TPS viewport to orbit and use the wheel to zoom.
4. Set its Type and Profile with the +/- buttons. **Edit animation** opens the selected shared profile with the imported mesh.
5. To replace a held tool's visual model, choose the corresponding tool Type and press **Use in game**. Press it again to restore the built-in model. Press **Save** to apply changes.

The importer supports OBJ positions and polygon faces, including relative vertex indices. Faces are triangulated and use flat normals. Models are centered horizontally and scaled to a maximum dimension of 0.7 world units, with the bottom at the grip origin. MTL materials, textures, skeletal rigs and animation files are not imported. Imported geometry and bindings are saved in the user's VoxelGame `assets.catalog` file. The source OBJ can be moved after saving.
