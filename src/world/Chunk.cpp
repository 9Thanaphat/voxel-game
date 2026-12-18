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

std::shared_ptr<Chunk> Chunk::clone() const {
    auto copy = std::make_shared<Chunk>(coord_, uniformBlock_);
    if (blocks_) {
        copy->blocks_ = std::make_unique<BlockArray>(*blocks_);
    }
    return copy;
}

} // namespace voxel
