#include "world/VoxelLight.hpp"
#include "world/TerrainGenerator.hpp"

#include <algorithm>
#include <array>
#include <deque>
#include <unordered_set>

namespace voxel {

namespace {

struct Int3 {
    i32 x;
    i32 y;
    i32 z;
};

struct RemovalNode {
    i32 x;
    i32 y;
    i32 z;
    u8 oldVal;
};

constexpr std::array<Int3, 6> kDirs = {{
    {1, 0, 0}, {-1, 0, 0}, {0, 1, 0}, {0, -1, 0}, {0, 0, 1}, {0, 0, -1},
}};

[[nodiscard]] constexpr u8 emissionChannel(BlockId id, int ch) noexcept {
    const LightChannels e = blockLightEmission(id);
    switch (ch) {
        case 0: return e.r;
        case 1: return e.g;
        case 2: return e.b;
        default: return 0;
    }
}

void propagateWorldChannel(
    LightWorldAccess& world,
    int ch,
    std::deque<Int3>& propQ) {
    while (!propQ.empty()) {
        const Int3 p = propQ.front();
        propQ.pop_front();

        const u8 val = world.getLightChannel(p.x, p.y, p.z, ch);
        if (val == 0) {
            continue;
        }

        for (const Int3& d : kDirs) {
            const i32 nx = p.x + d.x;
            const i32 ny = p.y + d.y;
            const i32 nz = p.z + d.z;
            if (!world.isLoaded(nx, ny, nz)) {
                continue;
            }

            const BlockId nbBlock = world.getBlock(nx, ny, nz);
            const u8 op = lightOpacity(nbBlock);
            if (op >= 15) {
                continue;
            }

            u8 nextVal = 0;
            if (ch == 3 && d.y == -1 && val == 15 && nbBlock == BlockId::Air) {
                nextVal = 15;
            } else if (val > op) {
                nextVal = static_cast<u8>(val - op);
            }

            if (nextVal > world.getLightChannel(nx, ny, nz, ch)) {
                world.setLightChannel(nx, ny, nz, ch, nextVal);
                propQ.push_back(Int3{nx, ny, nz});
            }
        }
    }
}

void propagateChannelInChunk(Chunk& chunk, int ch, std::deque<Int3>& queue) {
    while (!queue.empty()) {
        const Int3 p = queue.front();
        queue.pop_front();

        const u8 val = chunk.getLightChannel(p.x, p.y, p.z, ch);
        if (val == 0) {
            continue;
        }

        for (const Int3& d : kDirs) {
            const i32 nx = p.x + d.x;
            const i32 ny = p.y + d.y;
            const i32 nz = p.z + d.z;
            if (!Chunk::inBounds(nx, ny, nz)) {
                continue;
            }

            const BlockId nbBlock = chunk.get(nx, ny, nz);
            const u8 op = lightOpacity(nbBlock);
            if (op >= 15) {
                continue;
            }

            u8 nextVal = 0;
            if (ch == 3 && d.y == -1 && val == 15 && nbBlock == BlockId::Air) {
                nextVal = 15;
            } else if (val > op) {
                nextVal = static_cast<u8>(val - op);
            }

            if (nextVal > chunk.getLightChannel(nx, ny, nz, ch)) {
                chunk.setLightChannel(nx, ny, nz, ch, nextVal);
                queue.push_back(Int3{nx, ny, nz});
            }
        }
    }
}

void updateChannelAtEdit(
    LightWorldAccess& world,
    i32 wx,
    i32 wy,
    i32 wz,
    BlockId /*oldBlock*/,
    BlockId newBlock,
    int ch) {
    std::deque<RemovalNode> removeQ;
    std::deque<Int3> propQ;
    std::unordered_set<ChunkCoord, ChunkCoordHash> queuedForProp;

    auto enqueueProp = [&](i32 x, i32 y, i32 z) {
        if (queuedForProp.insert(ChunkCoord{x, y, z}).second) {
            propQ.push_back(Int3{x, y, z});
        }
    };

    const u8 oldVal = world.getLightChannel(wx, wy, wz, ch);
    const u8 newEmit = emissionChannel(newBlock, ch);

    // 1. Remove light that was previously sustained by (wx, wy, wz)
    if (oldVal > newEmit) {
        world.setLightChannel(wx, wy, wz, ch, newEmit);
        removeQ.push_back(RemovalNode{wx, wy, wz, oldVal});
        if (newEmit > 0) {
            enqueueProp(wx, wy, wz);
        }
    } else if (newEmit > oldVal) {
        world.setLightChannel(wx, wy, wz, ch, newEmit);
        enqueueProp(wx, wy, wz);
    }

    while (!removeQ.empty()) {
        const RemovalNode node = removeQ.front();
        removeQ.pop_front();

        for (const Int3& d : kDirs) {
            const i32 nx = node.x + d.x;
            const i32 ny = node.y + d.y;
            const i32 nz = node.z + d.z;
            if (!world.isLoaded(nx, ny, nz)) {
                continue;
            }

            const u8 nbVal = world.getLightChannel(nx, ny, nz, ch);
            if (nbVal == 0) {
                continue;
            }

            const BlockId nbBlock = world.getBlock(nx, ny, nz);
            const u8 nbEmit = emissionChannel(nbBlock, ch);
            const bool downwardSkyColumn =
                (ch == 3 && d.y == -1 && node.oldVal == 15 && nbVal == 15 &&
                 nbBlock == BlockId::Air);

            if ((nbVal < node.oldVal || downwardSkyColumn) && nbVal > nbEmit) {
                world.setLightChannel(nx, ny, nz, ch, nbEmit);
                removeQ.push_back(RemovalNode{nx, ny, nz, nbVal});
                if (nbEmit > 0) {
                    enqueueProp(nx, ny, nz);
                }
            } else if (nbVal >= node.oldVal || nbEmit > 0) {
                // Boundary node sustained by another light source (same or different color)
                enqueueProp(nx, ny, nz);
            }
        }
    }

    // 2. If the edited cell is now transparent, pull light in from all lit neighbors
    if (lightOpacity(newBlock) < 15) {
        for (const Int3& d : kDirs) {
            const i32 nx = wx + d.x;
            const i32 ny = wy + d.y;
            const i32 nz = wz + d.z;
            if (world.isLoaded(nx, ny, nz) && world.getLightChannel(nx, ny, nz, ch) > 0) {
                enqueueProp(nx, ny, nz);
            }
        }
    }

    // 3. Re-flood light across loaded chunks
    propagateWorldChannel(world, ch, propQ);
}

} // namespace

void initChunkLight(
    Chunk& chunk,
    const ColumnMeta& column,
    i32 waterLevel,
    bool hasSkyLight) {
    const i32 chunkMinY = chunk.coord().y * kChunkSize;

    // Fast path: uniform air chunk entirely above highest solid terrain & water -> full skylight
    if (hasSkyLight &&
        chunk.isUniformAir() &&
        chunkMinY > static_cast<i32>(column.maxPossibleSolidY) &&
        chunkMinY > waterLevel) {
        chunk = Chunk(chunk.coord(), BlockId::Air, packLight(0, 0, 0, 15));
        return;
    }

    // Fast path: uniform opaque non-emitter chunk -> completely dark (0 heap alloc)
    if (chunk.isUniform() && isOpaque(chunk.uniformBlock()) && !isLightEmitter(chunk.uniformBlock())) {
        return;
    }

    std::deque<Int3> skyQueue;
    std::array<std::deque<Int3>, 3> rgbQueues;

    for (i32 lz = 0; lz < kChunkSize; ++lz) {
        for (i32 lx = 0; lx < kChunkSize; ++lx) {
            const i32 surfaceY = static_cast<i32>(column.heightAt(lx, lz));
            const i32 overhangMargin = static_cast<i32>(std::ceil(column.overhangAt(lx, lz))) + 1;
            const i32 clearSkyY = surfaceY + overhangMargin;
            const i32 chunkTopY = chunkMinY + (kChunkSize - 1);

            // Track open sky downward if this chunk reaches above the column's overhang band.
            bool columnOpen = (chunkTopY >= clearSkyY - 1);

            for (i32 ly = kChunkSize - 1; ly >= 0; --ly) {
                const i32 wy = chunkMinY + ly;
                const BlockId block = chunk.get(lx, ly, lz);

                if (hasSkyLight) {
                    if (wy >= clearSkyY) {
                        columnOpen = true;
                    }

                    if (lightOpacity(block) >= 15) {
                        columnOpen = false;
                    } else if (columnOpen && (wy > surfaceY || block == BlockId::Water)) {
                        u8 sky = 15;
                        if (block == BlockId::Water) {
                            const i32 depth = std::max(0, waterLevel - wy);
                            const i32 atten = 1 + depth * 2;
                            sky = static_cast<u8>(std::max(0, 15 - atten));
                        }
                        if (sky > 0) {
                            chunk.setLightChannel(lx, ly, lz, 3, sky);
                            skyQueue.push_back(Int3{lx, ly, lz});
                        }
                    }
                }

                if (isLightEmitter(block)) {
                    const LightChannels emit = blockLightEmission(block);
                    if (emit.r > 0) {
                        chunk.setLightChannel(lx, ly, lz, 0, emit.r);
                        rgbQueues[0].push_back(Int3{lx, ly, lz});
                    }
                    if (emit.g > 0) {
                        chunk.setLightChannel(lx, ly, lz, 1, emit.g);
                        rgbQueues[1].push_back(Int3{lx, ly, lz});
                    }
                    if (emit.b > 0) {
                        chunk.setLightChannel(lx, ly, lz, 2, emit.b);
                        rgbQueues[2].push_back(Int3{lx, ly, lz});
                    }
                }
            }
        }
    }

    if (!skyQueue.empty()) {
        propagateChannelInChunk(chunk, 3, skyQueue);
    }
    for (int ch = 0; ch < 3; ++ch) {
        if (!rgbQueues[static_cast<std::size_t>(ch)].empty()) {
            propagateChannelInChunk(chunk, ch, rgbQueues[static_cast<std::size_t>(ch)]);
        }
    }
}

void propagateLightIntoLoadedChunk(LightWorldAccess& world, const Chunk& chunk) {
    const ChunkCoord cc = chunk.coord();
    const i32 baseX = cc.x * kChunkSize;
    const i32 baseY = cc.y * kChunkSize;
    const i32 baseZ = cc.z * kChunkSize;

    std::array<std::deque<Int3>, 4> propQs;
    std::array<std::unordered_set<ChunkCoord, ChunkCoordHash>, 4> queued;

    auto enqueueSample = [&](i32 x, i32 y, i32 z, LightSample sample) {
        if (sample == 0) {
            return;
        }
        for (int ch = 0; ch < 4; ++ch) {
            if (lightChannel(sample, ch) == 0) {
                continue;
            }
            if (queued[static_cast<std::size_t>(ch)].insert(ChunkCoord{x, y, z}).second) {
                propQs[static_cast<std::size_t>(ch)].push_back(Int3{x, y, z});
            }
        }
    };

    auto enqueueExternal = [&](i32 x, i32 y, i32 z) {
        if (world.getLightSample) {
            enqueueSample(x, y, z, world.getLightSample(x, y, z));
            return;
        }
        for (int ch = 0; ch < 4; ++ch) {
            if (world.getLightChannel(x, y, z, ch) != 0 &&
                queued[static_cast<std::size_t>(ch)].insert(ChunkCoord{x, y, z}).second) {
                propQs[static_cast<std::size_t>(ch)].push_back(Int3{x, y, z});
            }
        }
    };

    for (i32 ly = 0; ly < kChunkSize; ++ly) {
        for (i32 lz = 0; lz < kChunkSize; ++lz) {
            for (i32 lx = 0; lx < kChunkSize; ++lx) {
                const bool onBoundary =
                    lx == 0 || lx == kChunkSize - 1 ||
                    ly == 0 || ly == kChunkSize - 1 ||
                    lz == 0 || lz == kChunkSize - 1;
                if (!onBoundary) {
                    continue;
                }

                const i32 wx = baseX + lx;
                const i32 wy = baseY + ly;
                const i32 wz = baseZ + lz;

                // Seed light already inside the new chunk so it can spill into neighbors
                enqueueSample(wx, wy, wz, chunk.getLight(lx, ly, lz));

                // Seed light from adjacent cells of already-loaded neighbor chunks
                if (lx == 0) {
                    enqueueExternal(wx - 1, wy, wz);
                } else if (lx == kChunkSize - 1) {
                    enqueueExternal(wx + 1, wy, wz);
                }
                if (ly == 0) {
                    enqueueExternal(wx, wy - 1, wz);
                } else if (ly == kChunkSize - 1) {
                    enqueueExternal(wx, wy + 1, wz);
                }
                if (lz == 0) {
                    enqueueExternal(wx, wy, wz - 1);
                } else if (lz == kChunkSize - 1) {
                    enqueueExternal(wx, wy, wz + 1);
                }
            }
        }
    }

    for (int ch = 0; ch < 4; ++ch) {
        propagateWorldChannel(world, ch, propQs[static_cast<std::size_t>(ch)]);
    }
}

void updateLightAtBlockEdit(
    LightWorldAccess& world,
    i32 wx,
    i32 wy,
    i32 wz,
    BlockId oldBlock,
    BlockId newBlock) {
    for (int ch = 0; ch < 4; ++ch) {
        updateChannelAtEdit(world, wx, wy, wz, oldBlock, newBlock, ch);
    }
}

} // namespace voxel
