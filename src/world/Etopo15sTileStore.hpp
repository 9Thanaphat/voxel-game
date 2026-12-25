#pragma once

#include "core/Types.hpp"

#include <filesystem>
#include <list>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <vector>

namespace voxel {

/// One loaded NOAA ETOPO 2022 15-arc-second (~460 m/px) 15x15 degree tile.
/// Stored as 3600x3600 little-endian unsigned 16-bit heightmap mapped linearly from
/// [kMinElevMeters .. kMaxElevMeters]. Pure CPU (zero GL/SDL headers).
struct Etopo15sTile {
    static constexpr i32 kWidth = 3600;
    static constexpr i32 kHeight = 3600;
    static constexpr std::size_t kExpectedBytes = static_cast<std::size_t>(kWidth) * static_cast<std::size_t>(kHeight) * 2U;
    static constexpr f64 kMinElevMeters = -11000.0;
    static constexpr f64 kMaxElevMeters = 8850.0;

    std::string key;      // e.g., "N45E135" (upper-left corner latMax=45N, lonMin=135E)
    i32 latMaxDeg = 0;    // Covers [latMaxDeg - 15, latMaxDeg]
    i32 lonMinDeg = 0;    // Covers [lonMinDeg, lonMinDeg + 15]
    u64 generation = 0;   // Monotonic upload id for GPU texture caching
    std::vector<u16> samples; // Row 0 = north (latMaxDeg), Col 0 = west (lonMinDeg)

    [[nodiscard]] f64 sampleMeters(f64 latDeg, f64 lonDeg) const noexcept;
};

/// Thread-safe LRU tile cache streaming NOAA ETOPO 2022 15s (.r16) tiles from disk.
/// Keeps at most `maxCachedTiles` (default 4 => ~99 MiB RAM) resident in memory.
class Etopo15sTileStore {
public:
    explicit Etopo15sTileStore(std::size_t maxCachedTiles = 4U);

    /// Configures the tile directory (`data/dem_etopo15s/`) and scans existing .r16 tiles.
    void setDirectory(const std::filesystem::path& dir);

    /// Re-scans the directory so newly downloaded tiles appear live without restarting!
    void refreshIndex();

    [[nodiscard]] bool hasDirectory() const noexcept { return !dir_.empty(); }
    [[nodiscard]] std::size_t availableTileCount() const noexcept;
    [[nodiscard]] const std::filesystem::path& directory() const noexcept { return dir_; }

    /// Computes canonical 15x15 deg upper-left tile key (e.g. "N45E135") for (latDeg, lonDeg).
    [[nodiscard]] static std::string tileKeyForLatLon(f64 latDeg, f64 lonDeg, i32* outLatMax = nullptr, i32* outLonMin = nullptr);

    /// Samples elevation in meters from the matching 15s tile if present on disk.
    /// Returns std::nullopt when the tile is missing (caller falls back to global DEM).
    [[nodiscard]] std::optional<f64> sampleMeters(f64 latRad, f64 lonRad) const;

    /// Returns a snapshot pointer to the resident tile covering (latRad, lonRad) for GPU upload.
    /// Returns empty shared_ptr if no matching tile exists on disk.
    [[nodiscard]] std::shared_ptr<const Etopo15sTile> getTileForLatLon(f64 latRad, f64 lonRad) const;

private:
    [[nodiscard]] std::shared_ptr<const Etopo15sTile> loadLocked(const std::string& key, i32 latMaxDeg, i32 lonMinDeg) const;

    std::filesystem::path dir_;
    std::size_t maxCached_ = 4U;

    mutable std::mutex mutex_;
    mutable std::unordered_set<std::string> availableKeys_;
    mutable std::list<std::shared_ptr<const Etopo15sTile>> lruList_;
    mutable std::unordered_map<std::string, std::list<std::shared_ptr<const Etopo15sTile>>::iterator> lruMap_;
    mutable u64 nextGen_ = 1U;
};

} // namespace voxel
