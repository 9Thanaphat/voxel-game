#pragma once

#include "core/Types.hpp"
#include "world/VoronoiFracture.hpp"

#include <array>
#include <cassert>
#include <memory>
#include <unordered_map>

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

    /// Lazy water mass [0..255] per voxel for Mass-Conserving 3D Voxel Water.
    /// Zero heap memory is allocated for chunks without water.
    [[nodiscard]] bool hasWaterMassStorage() const noexcept { return waterMass_ != nullptr; }
    [[nodiscard]] u8 getWaterMass(i32 x, i32 y, i32 z) const noexcept {
        if (!inBounds(x, y, z)) {
            return 0U;
        }
        if (!waterMass_) {
            return (baseBlock(get(x, y, z)) == BlockId::Water) ? 255U : 0U;
        }
        return (*waterMass_)[index(x, y, z)];
    }
    void setWaterMass(i32 x, i32 y, i32 z, u8 mass) {
        assert(inBounds(x, y, z));
        if (mass == 0U) {
            if (waterMass_) {
                (*waterMass_)[index(x, y, z)] = 0U;
            }
            if (baseBlock(get(x, y, z)) == BlockId::Water) {
                set(x, y, z, BlockId::Air);
            }
            return;
        }
        if (!waterMass_) {
            waterMass_ = std::make_unique<WaterMassArray>();
            waterMass_->fill(0U);
            // Seed existing uniform/dense Water blocks as full 255 mass.
            for (i32 py = 0; py < kChunkSize; ++py) {
                for (i32 pz = 0; pz < kChunkSize; ++pz) {
                    for (i32 px = 0; px < kChunkSize; ++px) {
                        if (baseBlock(get(px, py, pz)) == BlockId::Water) {
                            (*waterMass_)[index(px, py, pz)] = 255U;
                        }
                    }
                }
            }
        }
        (*waterMass_)[index(x, y, z)] = mass;
        set(x, y, z, BlockId::Water);
    }

    /// Lazy per-voxel carve amount [0..255] for Astroneer-style gradual digging.
    /// 0 = intact block, 255 = fully carved away. Zero heap for untouched chunks.
    [[nodiscard]] bool hasCarveStorage() const noexcept { return carve_ != nullptr; }
    [[nodiscard]] u8 getCarve(i32 x, i32 y, i32 z) const noexcept {
        if (!inBounds(x, y, z) || !carve_) {
            return 0U;
        }
        return (*carve_)[index(x, y, z)];
    }
    void setCarve(i32 x, i32 y, i32 z, u8 amount) {
        assert(inBounds(x, y, z));
        if (!carve_) {
            if (amount == 0U) {
                return;
            }
            carve_ = std::make_unique<CarveArray>();
            carve_->fill(0U);
        }
        (*carve_)[index(x, y, z)] = amount;
    }

    /// Lazy sparse per-block persistent 3D Voronoi fracture state.
    /// Zero heap memory is allocated for untouched chunks!
    using VoronoiStateMap = std::unordered_map<u16, BlockVoronoiState>;
    [[nodiscard]] bool hasVoronoiStates() const noexcept { return voronoi_ != nullptr && !voronoi_->empty(); }
    [[nodiscard]] const VoronoiStateMap* voronoiStates() const noexcept { return voronoi_.get(); }
    [[nodiscard]] BlockVoronoiState getVoronoiState(i32 x, i32 y, i32 z) const noexcept {
        if (!inBounds(x, y, z) || !voronoi_) {
            return BlockVoronoiState{};
        }
        const auto it = voronoi_->find(static_cast<u16>(index(x, y, z)));
        return (it != voronoi_->end()) ? it->second : BlockVoronoiState{};
    }
    void setVoronoiState(i32 x, i32 y, i32 z, const BlockVoronoiState& state) {
        assert(inBounds(x, y, z));
        const u16 key = static_cast<u16>(index(x, y, z));
        if (state.intact()) {
            if (voronoi_) {
                voronoi_->erase(key);
                if (voronoi_->empty()) {
                    voronoi_.reset();
                }
            }
            return;
        }
        if (!voronoi_) {
            voronoi_ = std::make_unique<VoronoiStateMap>();
        }
        (*voronoi_)[key] = state;
    }
    void clearVoronoiState(i32 x, i32 y, i32 z) noexcept {
        if (!inBounds(x, y, z) || !voronoi_) {
            return;
        }
        voronoi_->erase(static_cast<u16>(index(x, y, z)));
        if (voronoi_->empty()) {
            voronoi_.reset();
        }
    }

    /// Collapses dense block/light storage back to uniform if all 4096 voxels share one value.
    void compact() noexcept;

    /// Creates a deep copy for race-free Copy-on-Write edits on the main thread.
    [[nodiscard]] std::shared_ptr<Chunk> clone() const;

private:
    using BlockArray = std::array<BlockId, static_cast<std::size_t>(kChunkVolume)>;
    using LightArray = std::array<LightSample, static_cast<std::size_t>(kChunkVolume)>;
    using WaterMassArray = std::array<u8, static_cast<std::size_t>(kChunkVolume)>;
    using CarveArray = std::array<u8, static_cast<std::size_t>(kChunkVolume)>;

    ChunkCoord coord_{};
    BlockId uniformBlock_{BlockId::Air};
    LightSample uniformLight_{0};
    std::unique_ptr<BlockArray> blocks_;
    std::unique_ptr<LightArray> lights_;
    std::unique_ptr<WaterMassArray> waterMass_;
    std::unique_ptr<CarveArray> carve_;
    std::unique_ptr<VoronoiStateMap> voronoi_;
};

} // namespace voxel
