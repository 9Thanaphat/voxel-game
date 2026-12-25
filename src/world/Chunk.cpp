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
    if (waterMass_) {
        bool anyWater = false;
        for (const u8 m : *waterMass_) {
            if (m > 0U) {
                anyWater = true;
                break;
            }
        }
        if (!anyWater) {
            waterMass_.reset();
        }
    }
    if (carve_) {
        bool anyCarve = false;
        for (const u8 c : *carve_) {
            if (c > 0U) {
                anyCarve = true;
                break;
            }
        }
        if (!anyCarve) {
            carve_.reset();
        }
    }
    if (voronoi_ && voronoi_->empty()) {
        voronoi_.reset();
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
    if (waterMass_) {
        copy->waterMass_ = std::make_unique<WaterMassArray>(*waterMass_);
    }
    if (carve_) {
        copy->carve_ = std::make_unique<CarveArray>(*carve_);
    }
    if (voronoi_ && !voronoi_->empty()) {
        copy->voronoi_ = std::make_unique<VoronoiStateMap>(*voronoi_);
    }
    return copy;
}

} // namespace voxel
