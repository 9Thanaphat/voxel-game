#include "world/Chunk.hpp"

#include <algorithm>
#include <cmath>

namespace voxel {

void Chunk::generateStarterTerrain() noexcept {
    constexpr i32 kWaterLevel = 5;

    for (i32 lx = 0; lx < kChunkSize; ++lx) {
        for (i32 lz = 0; lz < kChunkSize; ++lz) {
            const i32 wx = coord_.x * kChunkSize + lx;
            const i32 wz = coord_.z * kChunkSize + lz;

            const f32 fx = static_cast<f32>(wx);
            const f32 fz = static_cast<f32>(wz);

            // Smooth multi-octave sine wave hills (replace with FastNoiseLite later)
            const f32 h1 = std::sin(fx * 0.08f) * std::cos(fz * 0.08f) * 4.5f;
            const f32 h2 = std::sin(fx * 0.19f + 1.3f) * std::sin(fz * 0.17f - 0.7f) * 2.0f;
            const i32 height = std::clamp(
                static_cast<i32>(std::floor(8.0f + h1 + h2)),
                1,
                kChunkSize - 1);

            for (i32 ly = 0; ly < kChunkSize; ++ly) {
                const i32 wy = coord_.y * kChunkSize + ly;
                BlockId id = BlockId::Air;

                if (wy > height) {
                    if (wy <= kWaterLevel) {
                        id = BlockId::Water;
                    }
                } else if (wy == height) {
                    if (wy <= kWaterLevel + 1) {
                        id = BlockId::Sand;
                    } else if (wy >= 13) {
                        id = BlockId::Snow;
                    } else {
                        id = BlockId::Grass;
                    }
                } else if (wy >= height - 2) {
                    id = BlockId::Dirt;
                } else {
                    id = BlockId::Stone;
                }

                set(lx, ly, lz, id);
            }
        }
    }
}

} // namespace voxel
