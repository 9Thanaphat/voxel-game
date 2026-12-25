#include "world/PlanetFrame.hpp"

#include <glm/geometric.hpp>

#include <algorithm>
#include <cmath>

namespace voxel {

glm::dvec3 planetUp(const glm::dvec3& worldPos) noexcept {
    const f64 len = glm::length(worldPos);
    return (len > 1e-9) ? (worldPos / len) : glm::dvec3{0.0, 1.0, 0.0};
}

f64 planetAltitude(const glm::dvec3& worldPos, f64 planetRadius) noexcept {
    return glm::length(worldPos) - planetRadius;
}

glm::dvec3 cubeFaceUvToDir(int face, f64 u, f64 v) noexcept {
    glm::dvec3 p{0.0};
    switch (face) {
        case 0: p = { 1.0,    v,   -u}; break; // +X
        case 1: p = {-1.0,    v,    u}; break; // -X
        case 2: p = {   u,  1.0,   -v}; break; // +Y (North pole)
        case 3: p = {   u, -1.0,    v}; break; // -Y (South pole)
        case 4: p = {   u,    v,  1.0}; break; // +Z
        case 5: p = {  -u,    v, -1.0}; break; // -Z
        default: p = {0.0, 1.0, 0.0}; break;
    }
    const f64 len = glm::length(p);
    return (len > 1e-12) ? (p / len) : glm::dvec3{0.0, 1.0, 0.0};
}

glm::dvec2 dirToLatLon(const glm::dvec3& unitDir) noexcept {
    const f64 len = glm::length(unitDir);
    const glm::dvec3 d = (len > 1e-12) ? (unitDir / len) : glm::dvec3{0.0, 1.0, 0.0};
    const f64 lat = std::asin(std::clamp(d.y, -1.0, 1.0));
    // Right-handed Y-up globe: +Y = North, +X = (0,0), -Z = (0,+90E), +Z = (0,-90W)
    const f64 lon = std::atan2(-d.z, d.x);
    return glm::dvec2{lat, lon};
}

glm::dvec3 latLonToDir(f64 latRad, f64 lonRad) noexcept {
    const f64 cosLat = std::cos(latRad);
    return glm::dvec3{
        cosLat * std::cos(lonRad),
        std::sin(latRad),
        -cosLat * std::sin(lonRad),
    };
}

glm::mat3 alignToUp(const glm::vec3& curForward, const glm::vec3& targetUp) noexcept {
    const f32 uLen = glm::length(targetUp);
    const glm::vec3 up = (uLen > 1e-5f) ? (targetUp / uLen) : glm::vec3{0.0f, 1.0f, 0.0f};

    // Project current forward onto tangent plane orthogonal to `up`
    glm::vec3 fwd = curForward - up * glm::dot(curForward, up);
    f32 fLen = glm::length(fwd);
    if (fLen < 1e-4f) {
        // Pole-safe fallback axis orthogonal to `up`
        const glm::vec3 fallback = (std::abs(up.x) < 0.8f)
            ? glm::vec3{1.0f, 0.0f, 0.0f}
            : glm::vec3{0.0f, 0.0f, 1.0f};
        fwd = fallback - up * glm::dot(fallback, up);
        fLen = glm::length(fwd);
    }
    fwd /= std::max(fLen, 1e-6f);
    // Right-handed basis: right = normalize(cross(fwd, up)) -> det(right, up, -fwd) = +1
    const glm::vec3 right = glm::normalize(glm::cross(fwd, up));
    const glm::vec3 orthoFwd = glm::normalize(glm::cross(right, up));
    return glm::mat3{right, up, orthoFwd};
}

bool FloatingOrigin::recenterIfNeeded(
    const glm::dvec3& worldPos,
    f64 thresholdMeters,
    glm::dvec3* outDelta) noexcept {
    const glm::dvec3 delta = worldPos - origin;
    if (glm::length(delta) <= thresholdMeters) {
        return false;
    }
    origin = worldPos;
    if (outDelta != nullptr) {
        *outDelta = delta;
    }
    return true;
}

} // namespace voxel
