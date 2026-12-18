#pragma once

#include "core/Types.hpp"

#include <array>
#include <cassert>
#include <memory>

namespace voxel {

/// Contiguous 16x16x16 voxel & 4-channel light storage with Uniform Optimization.
/// Uniform block/light chunks allocate zero heap memory.
/// Pure CPU type: safe to construct on workers and read concurrently as const.
class Chunk {
public:
    explicit Chunk(
        ChunkCoord coord = {},
        BlockId fillBlock = BlockId::Air,
        LightSample fillLight = 0) noexcept
        : coord_(coord), uniformBlock_(fillBlock), uniformLight_(fillLight) {}

    Chunk(const Chunk&) = delete;
    Chunk& operator=(const Chunk&) = delete;
    Chunk(Chunk&&) noexcept = default;
    Chunk& operator=(Chunk&&) noexcept = default;
    ~Chunk() = default;

    [[nodiscard]] ChunkCoord coord() const noexcept { return coord_; }

    [[nodiscard]] static constexpr bool inBounds(i32 x, i32 y, i32 z) noexcept {
        return x >= 0 && x < kChunkSize &&
               y >= 0 && y < kChunkSize &&
               z >= 0 && z < kChunkSize;
    }

    [[nodiscard]] static constexpr std::size_t index(i32 x, i32 y, i32 z) noexcept {
        return static_cast<std::size_t>(x + z * kChunkSize + y * kChunkArea);
    }

    [[nodiscard]] bool isUniform() const noexcept { return blocks_ == nullptr; }
    [[nodiscard]] bool isLightUniform() const noexcept { return lights_ == nullptr; }

    [[nodiscard]] BlockId uniformBlock() const noexcept { return uniformBlock_; }
    [[nodiscard]] LightSample uniformLight() const noexcept { return uniformLight_; }

    [[nodiscard]] bool isUniformAir() const noexcept {
        return isUniform() && uniformBlock_ == BlockId::Air;
    }

    [[nodiscard]] bool isUniformSolid() const noexcept {
        return isUniform() && isSolid(uniformBlock_);
    }

    [[nodiscard]] BlockId get(i32 x, i32 y, i32 z) const noexcept {
        if (!inBounds(x, y, z)) {
            return BlockId::Air;
        }
        if (!blocks_) {
            return uniformBlock_;
        }
        return (*blocks_)[index(x, y, z)];
    }

    void set(i32 x, i32 y, i32 z, BlockId id) {
        assert(inBounds(x, y, z));
        if (!blocks_) {
            if (id == uniformBlock_) {
                return;
            }
            blocks_ = std::make_unique<BlockArray>();
            blocks_->fill(uniformBlock_);
        }
        (*blocks_)[index(x, y, z)] = id;
    }

    [[nodiscard]] LightSample getLight(i32 x, i32 y, i32 z) const noexcept {
        if (!inBounds(x, y, z)) {
            return 0;
        }
        if (!lights_) {
            return uniformLight_;
        }
        return (*lights_)[index(x, y, z)];
    }

    void setLight(i32 x, i32 y, i32 z, LightSample sample) {
        assert(inBounds(x, y, z));
        if (!lights_) {
            if (sample == uniformLight_) {
                return;
            }
            lights_ = std::make_unique<LightArray>();
            lights_->fill(uniformLight_);
        }
        (*lights_)[index(x, y, z)] = sample;
    }

    [[nodiscard]] u8 getLightChannel(i32 x, i32 y, i32 z, int channel) const noexcept {
        return lightChannel(getLight(x, y, z), channel);
    }

    void setLightChannel(i32 x, i32 y, i32 z, int channel, u8 value) {
        const LightSample cur = getLight(x, y, z);
        const LightSample next = voxel::setLightChannel(cur, channel, value);
        if (next != cur) {
            setLight(x, y, z, next);
        }
    }

    /// Collapses dense block/light storage back to uniform if all 4096 voxels share one value.
    void compact() noexcept;

    /// Creates a deep copy for race-free Copy-on-Write edits on the main thread.
    [[nodiscard]] std::shared_ptr<Chunk> clone() const;

private:
    using BlockArray = std::array<BlockId, static_cast<std::size_t>(kChunkVolume)>;
    using LightArray = std::array<LightSample, static_cast<std::size_t>(kChunkVolume)>;

    ChunkCoord coord_{};
    BlockId uniformBlock_{BlockId::Air};
    LightSample uniformLight_{0};
    std::unique_ptr<BlockArray> blocks_;
    std::unique_ptr<LightArray> lights_;
};

} // namespace voxel
