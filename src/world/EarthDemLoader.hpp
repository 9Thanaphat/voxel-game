#pragma once

#include "core/Types.hpp"

#include <glm/vec3.hpp>

#include <filesystem>
#include <memory>
#include <vector>

namespace voxel {

class Etopo15sTileStore;
struct Etopo15sTile;

struct DemClimateSample {
    f64 elevationMeters = 0.0; // Relative to sea level (negative = ocean floor, positive = land)
    f32 temperature = 0.5f;    // [0..1] cold pole -> warm equator (adjusted by lapse rate)
    f32 moisture = 0.5f;       // [0..1]
};

/// Pure-CPU equirectangular 16-bit Earth DEM loader (.r16 / .raw) with seamless
/// procedural 3D spherical planet fallback when no external DEM file is loaded.
class EarthDemSource {
public:
    EarthDemSource() = default;

    /// Loads a raw 16-bit grayscale equirectangular heightmap (e.g., SRTM / GEBCO).
    /// Maps raw [0..65535] linearly to [minElevMeters..maxElevMeters].
    [[nodiscard]] bool loadRaw16(
        const std::filesystem::path& path,
        i32 width,
        i32 height,
        f64 minElevMeters = -11000.0,
        f64 maxElevMeters = 8850.0,
        bool bigEndian = false);

    /// Populates a synthetic in-memory 16-bit DEM for testing without disk files.
    void loadFromMemory16(
        i32 width,
        i32 height,
        std::vector<u16> samples,
        f64 minElevMeters = -11000.0,
        f64 maxElevMeters = 8850.0);

    [[nodiscard]] bool hasDemData() const noexcept { return !samples_.empty() && width_ > 1 && height_ > 1; }
    [[nodiscard]] i32 width() const noexcept { return width_; }
    [[nodiscard]] i32 height() const noexcept { return height_; }
    [[nodiscard]] const std::vector<u16>& rawSamples() const noexcept { return samples_; }
    [[nodiscard]] f64 minElevMeters() const noexcept { return minElev_; }
    [[nodiscard]] f64 maxElevMeters() const noexcept { return maxElev_; }

    /// Attaches an optional streaming ETOPO 2022 15s (~460m/px) tile store.
    /// When a tile exists on disk for a queried lat/lon, `sampleSphere()` uses it seamlessly.
    void setTileStore(std::shared_ptr<Etopo15sTileStore> store) noexcept { tileStore_ = std::move(store); }
    [[nodiscard]] const std::shared_ptr<Etopo15sTileStore>& tileStore() const noexcept { return tileStore_; }

    /// Samples elevation in meters at geographic (lat, lon) radians using bilinear wrapping.
    [[nodiscard]] f64 sampleDemMeters(f64 latRad, f64 lonRad) const noexcept;

    /// Samples elevation + climate for any unit sphere direction vector.
    /// Priority: ETOPO 2022 15s tile -> loaded global 16-bit DEM -> 3D procedural noise.
    [[nodiscard]] DemClimateSample sampleSphere(const glm::dvec3& unitDir, i32 seed = 1337) const noexcept;

    /// Fast lock-free, zero-allocation sampler for hot mesh-building loops.
    /// Uses `activeTile` (if non-null and covering lat/lon), otherwise the in-memory global DEM.
    /// Never locks a mutex, allocates strings, or touches the filesystem!
    [[nodiscard]] DemClimateSample sampleSphereFast(
        const glm::dvec3& unitDir,
        i32 seed,
        const Etopo15sTile* activeTile) const noexcept;

private:
    i32 width_ = 0;
    i32 height_ = 0;
    f64 minElev_ = -11000.0;
    f64 maxElev_ = 8850.0;
    std::vector<u16> samples_;
    std::shared_ptr<Etopo15sTileStore> tileStore_;
};

} // namespace voxel
