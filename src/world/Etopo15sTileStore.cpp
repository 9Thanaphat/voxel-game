#include "world/Etopo15sTileStore.hpp"
#include "world/PlanetFrame.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <fstream>

namespace voxel {

f64 Etopo15sTile::sampleMeters(f64 latDeg, f64 lonDeg) const noexcept {
    if (samples.size() != static_cast<std::size_t>(kWidth) * static_cast<std::size_t>(kHeight)) {
        return 0.0;
    }
    const f64 u = std::clamp((lonDeg - static_cast<f64>(lonMinDeg)) / 15.0, 0.0, 1.0);
    const f64 v = std::clamp((static_cast<f64>(latMaxDeg) - latDeg) / 15.0, 0.0, 1.0);
    const f64 fx = u * static_cast<f64>(kWidth - 1);
    const f64 fy = v * static_cast<f64>(kHeight - 1);

    const i32 x0 = std::clamp(static_cast<i32>(std::floor(fx)), 0, kWidth - 1);
    const i32 x1 = std::min(x0 + 1, kWidth - 1);
    const i32 y0 = std::clamp(static_cast<i32>(std::floor(fy)), 0, kHeight - 1);
    const i32 y1 = std::min(y0 + 1, kHeight - 1);
    const f64 tx = fx - std::floor(fx);
    const f64 ty = fy - std::floor(fy);

    const auto at = [&](i32 px, i32 py) noexcept -> f64 {
        const u16 val = samples[static_cast<std::size_t>(py) * static_cast<std::size_t>(kWidth) +
                                static_cast<std::size_t>(px)];
        return static_cast<f64>(val) / 65535.0;
    };

    const f64 a = at(x0, y0) + (at(x1, y0) - at(x0, y0)) * tx;
    const f64 b = at(x0, y1) + (at(x1, y1) - at(x0, y1)) * tx;
    const f64 norm = a + (b - a) * ty;
    return kMinElevMeters + (kMaxElevMeters - kMinElevMeters) * norm;
}

Etopo15sTileStore::Etopo15sTileStore(std::size_t maxCachedTiles)
    : maxCached_(std::max<std::size_t>(1U, maxCachedTiles)) {}

void Etopo15sTileStore::setDirectory(const std::filesystem::path& dir) {
    {
        std::lock_guard lock(mutex_);
        dir_ = dir;
        availableKeys_.clear();
        lruList_.clear();
        lruMap_.clear();
    }
    refreshIndex();
}

void Etopo15sTileStore::refreshIndex() {
    std::lock_guard lock(mutex_);
    availableKeys_.clear();
    if (dir_.empty() || !std::filesystem::is_directory(dir_)) {
        return;
    }
    std::error_code ec;
    for (const auto& entry : std::filesystem::directory_iterator(dir_, ec)) {
        if (ec) break;
        if (!entry.is_regular_file(ec)) continue;
        if (entry.path().extension() != ".r16") continue;
        if (entry.file_size(ec) != Etopo15sTile::kExpectedBytes) continue;
        availableKeys_.insert(entry.path().stem().string());
    }
}

std::size_t Etopo15sTileStore::availableTileCount() const noexcept {
    std::lock_guard lock(mutex_);
    return availableKeys_.size();
}

std::string Etopo15sTileStore::tileKeyForLatLon(f64 latDeg, f64 lonDeg, i32* outLatMax, i32* outLonMin) {
    // Wrap longitude into [-180, +180)
    while (lonDeg >= 180.0) lonDeg -= 360.0;
    while (lonDeg < -180.0) lonDeg += 360.0;
    latDeg = std::clamp(latDeg, -89.999, 89.999);

    // NOAA ETOPO 2022 15s tile names use the upper-left corner (latMax, lonMin) in 15-degree steps:
    // e.g. lat 35.36N, lon 138.73E -> latMax=45 (covers [30..45N]), lonMin=135 (covers [135..150E]) => N45E135
    const i32 lonMin = std::clamp(static_cast<i32>(std::floor(lonDeg / 15.0)) * 15, -180, 165);
    const i32 latMax = std::clamp(static_cast<i32>(std::ceil(latDeg / 15.0)) * 15, -75, 90);
    if (outLatMax != nullptr) *outLatMax = latMax;
    if (outLonMin != nullptr) *outLonMin = lonMin;

    char buf[16]{};
    std::snprintf(
        buf, sizeof(buf), "%c%02d%c%03d",
        latMax >= 0 ? 'N' : 'S', std::abs(latMax),
        lonMin >= 0 ? 'E' : 'W', std::abs(lonMin));
    return std::string{buf};
}

std::shared_ptr<const Etopo15sTile> Etopo15sTileStore::loadLocked(
    const std::string& key,
    i32 latMaxDeg,
    i32 lonMinDeg) const {
    auto it = lruMap_.find(key);
    if (it != lruMap_.end()) {
        lruList_.splice(lruList_.begin(), lruList_, it->second);
        return *it->second;
    }

    if (availableKeys_.find(key) == availableKeys_.end()) {
        // Check directly on disk so newly finished downloads work live without waiting for full rescan
        const std::filesystem::path fp = dir_ / (key + ".r16");
        std::error_code ec;
        if (!dir_.empty() && std::filesystem::is_regular_file(fp, ec) &&
            std::filesystem::file_size(fp, ec) == Etopo15sTile::kExpectedBytes) {
            availableKeys_.insert(key);
        } else {
            return nullptr;
        }
    }

    const std::filesystem::path fp = dir_ / (key + ".r16");
    std::ifstream ifs(fp, std::ios::binary);
    if (!ifs.is_open()) {
        return nullptr;
    }
    const std::size_t count = static_cast<std::size_t>(Etopo15sTile::kWidth) *
                              static_cast<std::size_t>(Etopo15sTile::kHeight);
    std::vector<u16> samples(count);
    ifs.read(reinterpret_cast<char*>(samples.data()), static_cast<std::streamsize>(count * 2U));
    if (static_cast<std::size_t>(ifs.gcount()) != count * 2U) {
        return nullptr;
    }

    auto tile = std::make_shared<Etopo15sTile>();
    tile->key = key;
    tile->latMaxDeg = latMaxDeg;
    tile->lonMinDeg = lonMinDeg;
    tile->generation = nextGen_++;
    tile->samples = std::move(samples);

    lruList_.push_front(tile);
    lruMap_[key] = lruList_.begin();
    while (lruList_.size() > maxCached_) {
        const auto& victim = lruList_.back();
        lruMap_.erase(victim->key);
        lruList_.pop_back();
    }
    return tile;
}

std::optional<f64> Etopo15sTileStore::sampleMeters(f64 latRad, f64 lonRad) const {
    const f64 latDeg = latRad * (180.0 / kPi64);
    const f64 lonDeg = lonRad * (180.0 / kPi64);
    i32 latMax = 0;
    i32 lonMin = 0;
    const std::string key = tileKeyForLatLon(latDeg, lonDeg, &latMax, &lonMin);

    std::lock_guard lock(mutex_);
    if (dir_.empty()) {
        return std::nullopt;
    }
    const auto tile = loadLocked(key, latMax, lonMin);
    if (!tile) {
        return std::nullopt;
    }
    return tile->sampleMeters(latDeg, lonDeg);
}

std::shared_ptr<const Etopo15sTile> Etopo15sTileStore::getTileForLatLon(f64 latRad, f64 lonRad) const {
    const f64 latDeg = latRad * (180.0 / kPi64);
    const f64 lonDeg = lonRad * (180.0 / kPi64);
    i32 latMax = 0;
    i32 lonMin = 0;
    const std::string key = tileKeyForLatLon(latDeg, lonDeg, &latMax, &lonMin);

    std::lock_guard lock(mutex_);
    if (dir_.empty()) {
        return nullptr;
    }
    return loadLocked(key, latMax, lonMin);
}

} // namespace voxel
