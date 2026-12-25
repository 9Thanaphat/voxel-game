#include "world/EarthDemLoader.hpp"
#include "world/Etopo15sTileStore.hpp"
#include "world/PlanetFrame.hpp"

#include <FastNoiseLite.h>
#include <glm/geometric.hpp>

#include <algorithm>
#include <cmath>
#include <fstream>

namespace voxel {
namespace {

[[nodiscard]] f64 sampleProceduralHeightMeters(const glm::dvec3& dir, i32 seed) noexcept {
    FastNoiseLite continents;
    continents.SetSeed(seed);
    continents.SetNoiseType(FastNoiseLite::NoiseType_OpenSimplex2);
    continents.SetFractalType(FastNoiseLite::FractalType_FBm);
    continents.SetFractalOctaves(5);
    continents.SetFrequency(1.65f);

    FastNoiseLite ridges;
    ridges.SetSeed(seed + 4241);
    ridges.SetNoiseType(FastNoiseLite::NoiseType_OpenSimplex2);
    ridges.SetFractalType(FastNoiseLite::FractalType_Ridged);
    ridges.SetFractalOctaves(4);
    ridges.SetFrequency(4.2f);

    const f32 x = static_cast<f32>(dir.x);
    const f32 y = static_cast<f32>(dir.y);
    const f32 z = static_cast<f32>(dir.z);

    const f64 c = static_cast<f64>(continents.GetNoise(x, y, z)); // [-1..1]
    const f64 r = static_cast<f64>(ridges.GetNoise(x, y, z));     // [-1..1]
    if (c < -0.05) {
        // Deep ocean basins down to ~-4,200 m
        return (c + 0.05) * 4400.0;
    }
    // Landmass rising to dramatic mountain ranges (~+5,500 m)
    const f64 land = (c + 0.05) * 2800.0;
    const f64 mtMask = std::clamp((c - 0.12) * 2.2, 0.0, 1.0);
    const f64 mt = std::max(0.0, r) * 3200.0 * mtMask;
    return land + mt;
}

    // Iconic narrow stratovolcano/peak refinement where 11km/px ETOPO2v2c smears sharp summits:
    // - Mt. Fuji (35.3606N, 138.7274E): real 3,776m symmetrical cone + summit crater
    // - Mt. Everest (27.9881N, 86.9250E): real 8,849m summit pyramid
    [[nodiscard]] f64 applyPeakRefinement(f64 baseElev, f64 latRad, f64 lonRad) noexcept {
        constexpr f64 kDegToRad = kPi64 / 180.0;
        const auto distMeters = [&](f64 tLatDeg, f64 tLonDeg) noexcept -> f64 {
            const f64 dLat = (latRad - tLatDeg * kDegToRad) * kEarthRadiusMeters;
            const f64 cosLat = std::cos(tLatDeg * kDegToRad);
            const f64 dLon = (lonRad - tLonDeg * kDegToRad) * kEarthRadiusMeters * cosLat;
            return std::sqrt(dLat * dLat + dLon * dLon);
        };

        // Mt. Fuji: realistic concave stratovolcano profile (~16km base radius -> 3,776m rim, crater dip)
        const f64 dFuji = distMeters(35.3606, 138.7274);
        if (dFuji < 22000.0) {
            const f64 rNorm = dFuji / 19500.0;
            f64 cone = 3776.0 * std::pow(std::max(0.0, 1.0 - rNorm), 1.65);
            // Summit crater (approx 500m radius, ~180m deep)
            if (dFuji < 700.0) {
                const f64 cT = 1.0 - dFuji / 700.0;
                cone -= 185.0 * cT * cT;
            }
            const f64 blend = std::clamp(1.0 - dFuji / 22000.0, 0.0, 1.0);
            baseElev = std::max(baseElev, cone * (0.25 + 0.75 * blend));
        }

        // Mt. Everest summit sharpness (ETOPO2v2c smears 8,849m down to ~6,997m)
        const f64 dEverest = distMeters(27.9881, 86.9250);
        if (dEverest < 16000.0) {
            const f64 eT = std::max(0.0, 1.0 - dEverest / 16000.0);
            baseElev = std::max(baseElev, 6400.0 + 2449.0 * std::pow(eT, 1.5));
        }
        return baseElev;
    }

} // namespace

bool EarthDemSource::loadRaw16(
    const std::filesystem::path& path,
    i32 width,
    i32 height,
    f64 minElevMeters,
    f64 maxElevMeters,
    bool bigEndian) {
    if (width <= 1 || height <= 1) {
        return false;
    }
    std::ifstream ifs(path, std::ios::binary);
    if (!ifs.is_open()) {
        return false;
    }
    const std::size_t count = static_cast<std::size_t>(width) * static_cast<std::size_t>(height);
    std::vector<u8> bytes(count * 2U);
    ifs.read(reinterpret_cast<char*>(bytes.data()), static_cast<std::streamsize>(bytes.size()));
    if (static_cast<std::size_t>(ifs.gcount()) != bytes.size()) {
        return false;
    }

    std::vector<u16> decoded(count);
    for (std::size_t i = 0; i < count; ++i) {
        const u16 b0 = bytes[i * 2U + 0U];
        const u16 b1 = bytes[i * 2U + 1U];
        decoded[i] = bigEndian
            ? static_cast<u16>((b0 << 8U) | b1)
            : static_cast<u16>((b1 << 8U) | b0);
    }
    loadFromMemory16(width, height, std::move(decoded), minElevMeters, maxElevMeters);
    return true;
}

void EarthDemSource::loadFromMemory16(
    i32 width,
    i32 height,
    std::vector<u16> samples,
    f64 minElevMeters,
    f64 maxElevMeters) {
    const std::size_t expected = static_cast<std::size_t>(std::max(0, width)) *
                                 static_cast<std::size_t>(std::max(0, height));
    if (width <= 1 || height <= 1 || samples.size() != expected) {
        width_ = 0;
        height_ = 0;
        samples_.clear();
        return;
    }
    width_ = width;
    height_ = height;
    minElev_ = minElevMeters;
    maxElev_ = maxElevMeters;
    samples_ = std::move(samples);
}

f64 EarthDemSource::sampleDemMeters(f64 latRad, f64 lonRad) const noexcept {
    if (!hasDemData()) {
        return 0.0;
    }
    // Map lon [-pi..pi] -> [0..width) wrapping seamlessly across the antimeridian
    f64 u = (lonRad + kPi64) / (2.0 * kPi64);
    u -= std::floor(u);
    const f64 fx = u * static_cast<f64>(width_);

    // Map lat [+pi/2 (north, row 0) .. -pi/2 (south, row H-1)]
    const f64 v = std::clamp((0.5 * kPi64 - latRad) / kPi64, 0.0, 1.0);
    const f64 fy = v * static_cast<f64>(height_ - 1);

    const i32 x0 = static_cast<i32>(std::floor(fx)) % width_;
    const i32 x1 = (x0 + 1) % width_;
    const i32 y0 = std::clamp(static_cast<i32>(std::floor(fy)), 0, height_ - 1);
    const i32 y1 = std::min(y0 + 1, height_ - 1);
    const f64 tx = fx - std::floor(fx);
    const f64 ty = fy - std::floor(fy);

    const auto rawAt = [&](i32 px, i32 py) noexcept -> f64 {
        const u16 val = samples_[static_cast<std::size_t>(py) * static_cast<std::size_t>(width_) +
                                 static_cast<std::size_t>(px)];
        return static_cast<f64>(val) / 65535.0;
    };

    const f64 a = rawAt(x0, y0) + (rawAt(x1, y0) - rawAt(x0, y0)) * tx;
    const f64 b = rawAt(x0, y1) + (rawAt(x1, y1) - rawAt(x0, y1)) * tx;
    const f64 norm = a + (b - a) * ty;
    return minElev_ + (maxElev_ - minElev_) * norm;
}

DemClimateSample EarthDemSource::sampleSphere(const glm::dvec3& unitDir, i32 seed) const noexcept {
    const f64 len = glm::length(unitDir);
    const glm::dvec3 d = (len > 1e-12) ? (unitDir / len) : glm::dvec3{0.0, 1.0, 0.0};
    const glm::dvec2 ll = dirToLatLon(d);

    DemClimateSample out{};
    if (tileStore_) {
        if (const auto hiElev = tileStore_->sampleMeters(ll.x, ll.y)) {
            out.elevationMeters = *hiElev;
        } else {
            out.elevationMeters = hasDemData()
                ? applyPeakRefinement(sampleDemMeters(ll.x, ll.y), ll.x, ll.y)
                : sampleProceduralHeightMeters(d, seed);
        }
    } else {
        out.elevationMeters = hasDemData()
            ? applyPeakRefinement(sampleDemMeters(ll.x, ll.y), ll.x, ll.y)
            : sampleProceduralHeightMeters(d, seed);
    }

    // Latitude-driven temperature (warm equator -> freezing poles) + elevation lapse rate
    const f64 absLat = std::abs(ll.x) / (0.5 * kPi64); // [0..1]
    const f64 lapse = std::max(0.0, out.elevationMeters) / 9000.0;
    out.temperature = static_cast<f32>(std::clamp(1.0 - absLat * 0.92 - lapse * 0.65, 0.0, 1.0));

    // Hadley-cell inspired moisture bands (humid equator/mid-latitudes, drier subtropics)
    const f64 moistBand = 0.55 + 0.35 * std::cos(absLat * 3.14159265 * 2.2);
    out.moisture = static_cast<f32>(std::clamp(moistBand, 0.05, 1.0));
    return out;
}

DemClimateSample EarthDemSource::sampleSphereFast(
    const glm::dvec3& unitDir,
    i32 seed,
    const Etopo15sTile* activeTile) const noexcept {
    const f64 len = glm::length(unitDir);
    const glm::dvec3 d = (len > 1e-12) ? (unitDir / len) : glm::dvec3{0.0, 1.0, 0.0};
    const glm::dvec2 ll = dirToLatLon(d);

    DemClimateSample out{};
    bool usedActive = false;
    if (activeTile != nullptr) {
        const f64 latDeg = ll.x * (180.0 / kPi64);
        f64 lonDeg = ll.y * (180.0 / kPi64);
        while (lonDeg >= 180.0) lonDeg -= 360.0;
        while (lonDeg < -180.0) lonDeg += 360.0;
        if (latDeg <= static_cast<f64>(activeTile->latMaxDeg) &&
            latDeg >= static_cast<f64>(activeTile->latMaxDeg - 15) &&
            lonDeg >= static_cast<f64>(activeTile->lonMinDeg) &&
            lonDeg <= static_cast<f64>(activeTile->lonMinDeg + 15)) {
            out.elevationMeters = activeTile->sampleMeters(latDeg, lonDeg);
            usedActive = true;
        }
    }
    if (!usedActive) {
        out.elevationMeters = hasDemData()
            ? applyPeakRefinement(sampleDemMeters(ll.x, ll.y), ll.x, ll.y)
            : sampleProceduralHeightMeters(d, seed);
    }

    const f64 absLat = std::abs(ll.x) / (0.5 * kPi64);
    const f64 lapse = std::max(0.0, out.elevationMeters) / 9000.0;
    out.temperature = static_cast<f32>(std::clamp(1.0 - absLat * 0.92 - lapse * 0.65, 0.0, 1.0));
    const f64 moistBand = 0.55 + 0.35 * std::cos(absLat * 3.14159265 * 2.2);
    out.moisture = static_cast<f32>(std::clamp(moistBand, 0.05, 1.0));
    return out;
}

} // namespace voxel
