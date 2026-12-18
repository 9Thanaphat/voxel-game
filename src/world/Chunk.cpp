#include "world/Chunk.hpp"

namespace voxel {

void Chunk::compact() noexcept {
    if (!blocks_) {
        return;
    }

    const BlockId first = (*blocks_)[0];
    for (const BlockId id : *blocks_) {
        if (id != first) {
            return;
        }
    }

    uniformBlock_ = first;
    blocks_.reset();
}

} // namespace voxel
