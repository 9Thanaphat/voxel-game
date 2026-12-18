#include "world/Chunk.hpp"

namespace voxel {

void Chunk::compact() noexcept {
    if (blocks_) {
        const BlockId first = (*blocks_)[0];
        bool allSame = true;
        for (const BlockId id : *blocks_) {
            if (id != first) {
                allSame = false;
                break;
            }
        }
        if (allSame) {
            uniformBlock_ = first;
            blocks_.reset();
        }
    }

    if (lights_) {
        const LightSample first = (*lights_)[0];
        bool allSame = true;
        for (const LightSample s : *lights_) {
            if (s != first) {
                allSame = false;
                break;
            }
        }
        if (allSame) {
            uniformLight_ = first;
            lights_.reset();
        }
    }
}

std::shared_ptr<Chunk> Chunk::clone() const {
    auto copy = std::make_shared<Chunk>(coord_, uniformBlock_, uniformLight_);
    if (blocks_) {
        copy->blocks_ = std::make_unique<BlockArray>(*blocks_);
    }
    if (lights_) {
        copy->lights_ = std::make_unique<LightArray>(*lights_);
    }
    return copy;
}

} // namespace voxel
