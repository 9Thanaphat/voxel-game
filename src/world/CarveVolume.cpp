#include "world/CarveVolume.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>

namespace voxel {

namespace {

constexpr u32 kCarveMagic = 0x56524356U; // "VRCV"
constexpr u32 kCarveFormatVersion = 1U;

template <typename T>
void appendPod(std::vector<u8>& out, const T& value) {
    const auto* bytes = reinterpret_cast<const u8*>(&value);
    out.insert(out.end(), bytes, bytes + sizeof(T));
}

template <typename T>
bool readPod(const u8*& cursor, const u8* end, T& out) {
    if (static_cast<std::size_t>(end - cursor) < sizeof(T)) {
        return false;
    }
    std::memcpy(&out, cursor, sizeof(T));
    cursor += sizeof(T);
    return true;
}

} // namespace

i32 CarveVolume::worldToLocalX(f32 wx) const noexcept {
    const f32 originX = static_cast<f32>(coord_.x * kChunkSize);
    return static_cast<i32>(std::floor((wx - originX) * kCarveInvVoxel));
}

i32 CarveVolume::worldToLocalZ(f32 wz) const noexcept {
    const f32 originZ = static_cast<f32>(coord_.z * kChunkSize);
    return static_cast<i32>(std::floor((wz - originZ) * kCarveInvVoxel));
}

i32 CarveVolume::worldToVoxelY(f32 wy) noexcept {
    return static_cast<i32>(std::floor(wy * kCarveInvVoxel));
}

f32 CarveVolume::localCenterWorldX(i32 ix) const noexcept {
    const f32 originX = static_cast<f32>(coord_.x * kChunkSize);
    return originX + (static_cast<f32>(ix) + 0.5f) * kCarveVoxel;
}

f32 CarveVolume::localCenterWorldZ(i32 iz) const noexcept {
    const f32 originZ = static_cast<f32>(coord_.z * kChunkSize);
    return originZ + (static_cast<f32>(iz) + 0.5f) * kCarveVoxel;
}

f32 CarveVolume::voxelCenterWorldY(i32 vy) noexcept {
    return (static_cast<f32>(vy) + 0.5f) * kCarveVoxel;
}

bool CarveVolume::isCarved(i32 ix, i32 vy, i32 iz) const noexcept {
    if (ix < 0 || ix >= kCarveCellsPerSide || iz < 0 || iz >= kCarveCellsPerSide) {
        return false;
    }
    if (maxVy_ < minVy_ || vy < minVy_ || vy > maxVy_) {
        return false;
    }
    const std::size_t bitIdx = static_cast<std::size_t>(ix + iz * kCarveCellsPerSide);
    const std::size_t wordIdx = layerOffsetWords(vy) + (bitIdx >> 6U);
    const u64 mask = 1ULL << (bitIdx & 63U);
    return (words_[wordIdx] & mask) != 0ULL;
}

void CarveVolume::ensureLayerRange(i32 reqMinVy, i32 reqMaxVy) {
    if (reqMaxVy < reqMinVy) {
        return;
    }
    if (maxVy_ < minVy_) {
        minVy_ = reqMinVy;
        maxVy_ = reqMaxVy;
        const std::size_t layers = static_cast<std::size_t>(maxVy_ - minVy_ + 1);
        words_.assign(layers * kCarveWordsPerLayer, 0ULL);
        return;
    }
    const i32 newMin = std::min(minVy_, reqMinVy);
    const i32 newMax = std::max(maxVy_, reqMaxVy);
    if (newMin == minVy_ && newMax == maxVy_) {
        return;
    }
    const std::size_t newLayers = static_cast<std::size_t>(newMax - newMin + 1);
    std::vector<u64> grown(newLayers * kCarveWordsPerLayer, 0ULL);
    const std::size_t oldLayers = static_cast<std::size_t>(maxVy_ - minVy_ + 1);
    const std::size_t dstOffset = static_cast<std::size_t>(minVy_ - newMin) * kCarveWordsPerLayer;
    std::copy_n(words_.data(), oldLayers * kCarveWordsPerLayer, grown.data() + dstOffset);
    words_.swap(grown);
    minVy_ = newMin;
    maxVy_ = newMax;
}

f32 CarveVolume::sampleOpenPitFloorY(i32 ix, i32 iz, f32 surfY) const noexcept {
    if (empty() || ix < 0 || ix >= kCarveCellsPerSide || iz < 0 || iz >= kCarveCellsPerSide) {
        return surfY;
    }
    const i32 topVy = worldToVoxelY(surfY - 0.001f);
    if (topVy < minVy_) {
        return surfY;
    }
    // Only descend if the surface itself was broken open (within 0.5m of surfY)
    if (!isCarved(ix, topVy, iz) && !isCarved(ix, topVy - 1, iz)) {
        return surfY;
    }
    i32 vy = isCarved(ix, topVy, iz) ? topVy : (topVy - 1);
    const i32 stopVy = minVy_ - 1;
    while (vy >= stopVy && isCarved(ix, vy, iz)) {
        --vy;
    }
    return static_cast<f32>(vy + 1) * kCarveVoxel;
}

void CarveVolume::findSubsurfaceVoids(
    i32 ix,
    i32 iz,
    f32 surfY,
    std::vector<CarveVoidSpan>& outSpans) const {
    outSpans.clear();
    if (empty() || ix < 0 || ix >= kCarveCellsPerSide || iz < 0 || iz >= kCarveCellsPerSide) {
        return;
    }
    const i32 topVy = worldToVoxelY(surfY - 0.001f);
    if (maxVy_ < minVy_ || topVy < minVy_) {
        return;
    }

    // First skip any open-sky pit starting at the surface
    i32 vy = std::min(topVy, maxVy_);
    if (vy == topVy) {
        while (vy >= minVy_ && isCarved(ix, vy, iz)) {
            --vy;
        }
    }

    // Now every carved run strictly below at least one solid voxel is a subsurface tunnel/cave span
    while (vy >= minVy_) {
        if (!isCarved(ix, vy, iz)) {
            --vy;
            continue;
        }
        const i32 ceilVy = vy;
        while (vy >= minVy_ && isCarved(ix, vy, iz)) {
            --vy;
        }
        const i32 floorVy = vy + 1;
        outSpans.push_back(CarveVoidSpan{
            static_cast<f32>(floorVy) * kCarveVoxel,
            static_cast<f32>(ceilVy + 1) * kCarveVoxel,
        });
    }
    std::reverse(outSpans.begin(), outSpans.end());
}

bool CarveVolume::setCarved(i32 ix, i32 vy, i32 iz) {
    if (ix < 0 || ix >= kCarveCellsPerSide || iz < 0 || iz >= kCarveCellsPerSide) {
        return false;
    }
    ensureLayerRange(vy, vy);
    const std::size_t bitIdx = static_cast<std::size_t>(ix + iz * kCarveCellsPerSide);
    const std::size_t wordIdx = layerOffsetWords(vy) + (bitIdx >> 6U);
    const u64 mask = 1ULL << (bitIdx & 63U);
    if ((words_[wordIdx] & mask) != 0ULL) {
        return false;
    }
    words_[wordIdx] |= mask;
    ++carvedCount_;
    if (!bounds_.valid) {
        bounds_.valid = true;
        bounds_.minIx = bounds_.maxIx = ix;
        bounds_.minVy = bounds_.maxVy = vy;
        bounds_.minIz = bounds_.maxIz = iz;
    } else {
        bounds_.minIx = std::min(bounds_.minIx, ix);
        bounds_.maxIx = std::max(bounds_.maxIx, ix);
        bounds_.minVy = std::min(bounds_.minVy, vy);
        bounds_.maxVy = std::max(bounds_.maxVy, vy);
        bounds_.minIz = std::min(bounds_.minIz, iz);
        bounds_.maxIz = std::max(bounds_.maxIz, iz);
    }
    return true;
}

CarveSphereStats CarveVolume::carveSphere(
    const glm::vec3& centerWorld,
    f32 radius,
    const std::function<f32(f32, f32)>& sampleSurfaceY,
    f32 minAllowedY) {
    CarveSphereStats stats{};
    const f32 clampedR = std::clamp(radius, kCarveVoxel * 0.5f, kCarveMaxRadius);
    const f32 r2 = clampedR * clampedR;

    const i32 minIx = std::max(0, worldToLocalX(centerWorld.x - clampedR));
    const i32 maxIx = std::min(kCarveCellsPerSide - 1, worldToLocalX(centerWorld.x + clampedR));
    const i32 minIz = std::max(0, worldToLocalZ(centerWorld.z - clampedR));
    const i32 maxIz = std::min(kCarveCellsPerSide - 1, worldToLocalZ(centerWorld.z + clampedR));
    const i32 minVy = worldToVoxelY(std::max(minAllowedY, centerWorld.y - clampedR));
    const i32 maxVy = worldToVoxelY(centerWorld.y + clampedR);

    if (minIx > maxIx || minIz > maxIz || minVy > maxVy) {
        return stats;
    }

    f64 depthSum = 0.0;
    for (i32 iz = minIz; iz <= maxIz; ++iz) {
        const f32 wz = localCenterWorldZ(iz);
        const f32 dz = wz - centerWorld.z;
        const f32 dz2 = dz * dz;
        if (dz2 > r2) {
            continue;
        }
        for (i32 ix = minIx; ix <= maxIx; ++ix) {
            const f32 wx = localCenterWorldX(ix);
            const f32 dx = wx - centerWorld.x;
            const f32 horiz2 = dx * dx + dz2;
            if (horiz2 > r2) {
                continue;
            }
            const f32 surfY = sampleSurfaceY ? sampleSurfaceY(wx, wz) : centerWorld.y + clampedR + 1.0f;
            const i32 surfMaxVy = worldToVoxelY(surfY - 0.001f);
            const i32 colMaxVy = std::min(maxVy, surfMaxVy);
            if (minVy > colMaxVy) {
                continue;
            }
            for (i32 vy = minVy; vy <= colMaxVy; ++vy) {
                const f32 wy = voxelCenterWorldY(vy);
                if (wy >= surfY || wy < minAllowedY) {
                    continue;
                }
                const f32 dy = wy - centerWorld.y;
                if (horiz2 + dy * dy > r2) {
                    continue;
                }
                if (setCarved(ix, vy, iz)) {
                    ++stats.removedVoxels;
                    const f32 depth = std::max(0.0f, surfY - wy);
                    depthSum += static_cast<f64>(depth);
                    if (depth <= kCarveVoxel * 1.5f) {
                        stats.brokeThroughSurface = true;
                    }
                }
            }
        }
    }

    if (stats.removedVoxels > 0U) {
        stats.averageDepthBelowSurface = static_cast<f32>(depthSum / static_cast<f64>(stats.removedVoxels));
    }
    return stats;
}

void CarveVolume::serialize(std::vector<u8>& outBytes) const {
    appendPod(outBytes, kCarveMagic);
    appendPod(outBytes, kCarveFormatVersion);
    appendPod(outBytes, coord_.x);
    appendPod(outBytes, coord_.z);
    appendPod(outBytes, minVy_);
    appendPod(outBytes, maxVy_);
    appendPod(outBytes, carvedCount_);
    const u32 wordCount = static_cast<u32>(words_.size());
    appendPod(outBytes, wordCount);
    if (wordCount > 0U) {
        const auto* raw = reinterpret_cast<const u8*>(words_.data());
        outBytes.insert(outBytes.end(), raw, raw + static_cast<std::size_t>(wordCount) * sizeof(u64));
    }
}

bool CarveVolume::deserialize(const u8* data, std::size_t size) {
    if (!data || size == 0U) {
        return false;
    }
    const u8* cursor = data;
    const u8* end = data + size;
    u32 magic = 0;
    u32 version = 0;
    i32 cx = 0;
    i32 cz = 0;
    i32 minVy = 0;
    i32 maxVy = -1;
    u64 count = 0;
    u32 wordCount = 0;
    if (!readPod(cursor, end, magic) || magic != kCarveMagic ||
        !readPod(cursor, end, version) || version != kCarveFormatVersion ||
        !readPod(cursor, end, cx) || !readPod(cursor, end, cz) ||
        !readPod(cursor, end, minVy) || !readPod(cursor, end, maxVy) ||
        !readPod(cursor, end, count) || !readPod(cursor, end, wordCount)) {
        return false;
    }
    const std::size_t byteCount = static_cast<std::size_t>(wordCount) * sizeof(u64);
    if (static_cast<std::size_t>(end - cursor) < byteCount) {
        return false;
    }
    if (maxVy >= minVy) {
        const std::size_t expectedWords =
            static_cast<std::size_t>(maxVy - minVy + 1) * kCarveWordsPerLayer;
        if (wordCount != expectedWords) {
            return false;
        }
    } else if (wordCount != 0U) {
        return false;
    }

    coord_ = {cx, cz};
    minVy_ = minVy;
    maxVy_ = maxVy;
    carvedCount_ = count;
    words_.resize(wordCount);
    if (wordCount > 0U) {
        std::memcpy(words_.data(), cursor, byteCount);
    }

    bounds_ = CarveBounds{};
    if (maxVy_ >= minVy_ && carvedCount_ > 0U) {
        for (i32 vy = minVy_; vy <= maxVy_; ++vy) {
            const std::size_t base = layerOffsetWords(vy);
            for (std::size_t w = 0; w < kCarveWordsPerLayer; ++w) {
                u64 bits = words_[base + w];
                while (bits != 0ULL) {
                    const u32 b = static_cast<u32>(__builtin_ctzll(bits));
                    bits &= (bits - 1ULL);
                    const i32 cell = static_cast<i32>(w * 64U + b);
                    const i32 ix = cell & (kCarveCellsPerSide - 1);
                    const i32 iz = cell / kCarveCellsPerSide;
                    if (!bounds_.valid) {
                        bounds_.valid = true;
                        bounds_.minIx = bounds_.maxIx = ix;
                        bounds_.minVy = bounds_.maxVy = vy;
                        bounds_.minIz = bounds_.maxIz = iz;
                    } else {
                        bounds_.minIx = std::min(bounds_.minIx, ix);
                        bounds_.maxIx = std::max(bounds_.maxIx, ix);
                        bounds_.minVy = std::min(bounds_.minVy, vy);
                        bounds_.maxVy = std::max(bounds_.maxVy, vy);
                        bounds_.minIz = std::min(bounds_.minIz, iz);
                        bounds_.maxIz = std::max(bounds_.maxIz, iz);
                    }
                }
            }
        }
    }
    return true;
}

void CarveVolume::clear() noexcept {
    minVy_ = 0;
    maxVy_ = -1;
    carvedCount_ = 0U;
    bounds_ = CarveBounds{};
    words_.clear();
}

} // namespace voxel
