#pragma once

#include "core/Types.hpp"
#include "world/Chunk.hpp"

#include <functional>

namespace voxel {

struct ColumnMeta;

/// World abstraction used by the pure CPU BFS light engine (zero OpenGL/EnTT dependency).
struct LightWorldAccess {
    std::function<bool(i32, i32, i32)> isLoaded;
    std::function<BlockId(i32, i32, i32)> getBlock;
    std::function<u8(i32, i32, i32, int)> getLightChannel;
    std::function<void(i32, i32, i32, int, u8)> setLightChannel;
    /// Optional fast path returning all 4 channels at once (same fallback semantics as getLightChannel).
    std::function<LightSample(i32, i32, i32)> getLightSample;
};

/// Initializes skylight (when hasSkyLight is true) and any in-chunk block light emitters.
/// Safe to call on background worker threads.
void initChunkLight(
    Chunk& chunk,
    const ColumnMeta& column,
    i32 waterLevel,
    bool hasSkyLight = true);

/// Propagates and removes 4-channel (R, G, B, Sky) light across loaded chunks after a block edit.
void updateLightAtBlockEdit(
    LightWorldAccess& world,
    i32 wx,
    i32 wy,
    i32 wz,
    BlockId oldBlock,
    BlockId newBlock);

/// Re-floods light across loaded chunk borders when a chunk is newly loaded.
/// Seeds from the new chunk's boundary cells and from adjacent lit cells of loaded neighbors.
void propagateLightIntoLoadedChunk(LightWorldAccess& world, const Chunk& chunk);

} // namespace voxel
