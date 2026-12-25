#pragma once

#include "core/Types.hpp"

#include <glm/mat3x3.hpp>
#include <glm/vec2.hpp>
#include <glm/vec3.hpp>

namespace voxel {

inline constexpr f64 kEarthRadiusMeters = 6371000.0;
inline constexpr f64 kEarthAtmosphereMeters = 100000.0; // Kármán line (100 km)
inline constexpr f64 kPi64 = 3.14159265358979323846;

struct PlanetConfig {
    f64 radius = kEarthRadiusMeters;
    f64 seaRadius = kEarthRadiusMeters;
    f64 atmosphereHeight = kEarthAtmosphereMeters;
    f64 coreRadius = 6365000.0; // Diggable crust depth ~6 km by default
    f64 originRecenterThreshold = 512.0;
};

/// Exact double-precision unit normal pointing radially away from planet center (0, 0, 0).
[[nodiscard]] glm::dvec3 planetUp(const glm::dvec3& worldPos) noexcept;

/// Altitude above mean planet radius in meters (double precision).
[[nodiscard]] f64 planetAltitude(const glm::dvec3& worldPos, f64 planetRadius) noexcept;

/// Converts world-space f64 position into camera-relative f32 position (zero jitter at 6,371 km!).
[[nodiscard]] inline glm::vec3 toRenderRelative(
    const glm::dvec3& worldPos,
    const glm::dvec3& floatingOrigin) noexcept {
    return glm::vec3(worldPos - floatingOrigin);
}

/// Converts cube-sphere face index (0:+X, 1:-X, 2:+Y, 3:-Y, 4:+Z, 5:-Z) and UV in [-1, 1]^2
/// to a normalized unit sphere direction vector (double precision, seamless on all 12 edges).
[[nodiscard]] glm::dvec3 cubeFaceUvToDir(int face, f64 u, f64 v) noexcept;

/// Converts a unit sphere direction vector to geographic (latitude, longitude) in radians:
///   x = latitude  in [-pi/2, +pi/2] (south -> north)
///   y = longitude in [-pi,   +pi]
[[nodiscard]] glm::dvec2 dirToLatLon(const glm::dvec3& unitDir) noexcept;

/// Converts geographic (latitude, longitude) in radians to a unit sphere direction vector.
[[nodiscard]] glm::dvec3 latLonToDir(f64 latRad, f64 lonRad) noexcept;

/// Pole-safe parallel transport aligning `curForward` onto the tangent plane of `targetUp`.
/// Returns an orthonormal basis matrix {right, up, forward} with determinant +1.
[[nodiscard]] glm::mat3 alignToUp(const glm::vec3& curForward, const glm::vec3& targetUp) noexcept;

/// Double-precision Floating Origin helper keeping local physics/render coords close to (0, 0, 0).
struct FloatingOrigin {
    glm::dvec3 origin{0.0, kEarthRadiusMeters, 0.0};

    /// Shifts origin to `worldPos` if distance exceeds `thresholdMeters`.
    /// Returns true if a recenter occurred (and writes the shift delta into `outDelta`).
    bool recenterIfNeeded(
        const glm::dvec3& worldPos,
        f64 thresholdMeters,
        glm::dvec3* outDelta = nullptr) noexcept;
};

} // namespace voxel
