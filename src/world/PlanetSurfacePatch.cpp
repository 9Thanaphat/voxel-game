#include "world/PlanetSurfacePatch.hpp"
#include "world/ChunkMesher.hpp"
#include "world/ChunkSurfaceNets.hpp"

#include <FastNoiseLite.h>
#include <glm/geometric.hpp>
#include <glm/trigonometric.hpp>

#include <algorithm>
#include <cmath>
#include <cstddef>

namespace voxel {
namespace {

struct MicroTerrainNoise {
    FastNoiseLite macroHills;
    FastNoiseLite ridges;
    FastNoiseLite caves;

    explicit MicroTerrainNoise(i32 seed) {
        macroHills.SetSeed(seed + 911);
        macroHills.SetNoiseType(FastNoiseLite::NoiseType_OpenSimplex2);
        macroHills.SetFractalType(FastNoiseLite::FractalType_FBm);
        macroHills.SetFractalOctaves(4);
        macroHills.SetFrequency(0.0022f); // ~450m hills

        ridges.SetSeed(seed + 3733);
        ridges.SetNoiseType(FastNoiseLite::NoiseType_OpenSimplex2);
        ridges.SetFractalType(FastNoiseLite::FractalType_Ridged);
        ridges.SetFractalOctaves(3);
        ridges.SetFrequency(0.0068f); // ~145m rocky crags & gullies

        caves.SetSeed(seed + 7919);
        caves.SetNoiseType(FastNoiseLite::NoiseType_OpenSimplex2);
        caves.SetFractalType(FastNoiseLite::FractalType_FBm);
        caves.SetFractalOctaves(2);
        caves.SetFrequency(0.042f); // Small real 3D overhangs & cliff pockets
    }

    // Sub-DEM micro-relief in meters, keyed strictly to geographic coordinates so every
    // mountain ridge/valley on Earth is deterministic and blends smoothly with ETOPO2v2c.
    [[nodiscard]] f64 evalMicroHeight(f64 demElevMeters, f64 latRad, f64 lonRad, f64 R) const noexcept {
        // Gentle local planar mapping keyed by real-Earth lat/lon (periodic near antimeridian)
        const f64 cosLat = std::max(0.15, std::cos(latRad));
        const f32 nx = static_cast<f32>(lonRad * R * cosLat);
        const f32 nz = static_cast<f32>(latRad * R);

        // Keep oceans calm, plains gently rolling, high mountains craggy & dramatic!
        // Bias non-negative (+14m lift on land ridges) so valleys never dip below CubeSpherePlanet!
        const f64 landFactor = std::clamp((demElevMeters + 6.0) / 36.0, 0.0, 1.0);
        const f64 reliefFactor = 0.25 + 0.75 * std::clamp(demElevMeters / 1800.0, 0.0, 1.0);
        const f64 h = (static_cast<f64>(macroHills.GetNoise(nx, nz)) * 0.5 + 0.5) * 16.0 * reliefFactor;
        const f64 r = std::max(0.0, static_cast<f64>(ridges.GetNoise(nx, nz))) * 14.0 * reliefFactor;
        return (h + r) * landFactor;
    }
};

[[nodiscard]] f64 sampleWorldElev(
    const PlanetSurfaceFrame& frame,
    const EarthDemSource& dem,
    const MicroTerrainNoise& noise,
    i32 seed,
    f64 lx,
    f64 lz,
    const Etopo15sTile* activeTile,
    DemClimateSample* outClimate = nullptr) noexcept {
    // Tangent ENU -> unit direction on the real-Earth sphere
    const glm::dvec3 p = frame.localToPlanetWorld(glm::dvec3{lx, 0.0, lz});
    const glm::dvec3 dir = planetUp(p);
    const glm::dvec2 ll = dirToLatLon(dir);
    // Lock-free zero-allocation fast sample!
    const DemClimateSample sample = dem.sampleSphereFast(dir, seed, activeTile);
    if (outClimate != nullptr) {
        *outClimate = sample;
    }
    // Taper micro-relief cleanly to 0 past 700m so outer skirt meets CubeSpherePlanet seamlessly
    const f64 dist = std::sqrt(lx * lx + lz * lz);
    const f64 taper = 1.0 - std::clamp((dist - 420.0) / 900.0, 0.0, 1.0);
    return sample.elevationMeters + noise.evalMicroHeight(sample.elevationMeters, ll.x, ll.y, frame.planetRadius) * taper;
}

[[nodiscard]] std::size_t chunkGridIdx(
    i32 cx, i32 cy, i32 cz,
    i32 halfChunksXZ) noexcept {
    const i32 dimXZ = halfChunksXZ * 2;
    return static_cast<std::size_t>(
        (cx + halfChunksXZ) +
        (cz + halfChunksXZ) * dimXZ +
        cy * dimXZ * dimXZ);
}

} // namespace

PlanetSurfaceFrame PlanetSurfaceFrame::fromLatLon(
    f64 latRad,
    f64 lonRad,
    f64 baseElevMeters,
    f64 planetRadius) noexcept {
    PlanetSurfaceFrame f{};
    f.latRad = latRad;
    f.lonRad = lonRad;
    f.baseElevMeters = baseElevMeters;
    f.planetRadius = std::max(100.0, planetRadius);
    f.up = latLonToDir(latRad, lonRad);
    f.anchorWorld = f.up * (f.planetRadius + baseElevMeters);

    const glm::dvec3 refNorth{0.0, 1.0, 0.0};
    glm::dvec3 east = glm::cross(refNorth, f.up);
    const f64 eLen = glm::length(east);
    f.east = (eLen > 1e-6) ? (east / eLen) : glm::dvec3{0.0, 0.0, -1.0};
    // Right-handed Y-up: cross(east, up) = +south so det(east, up, south) == +1
    f.south = glm::normalize(glm::cross(f.east, f.up));
    return f;
}

glm::dvec3 PlanetSurfaceFrame::localToPlanetWorld(const glm::dvec3& localEnu) const noexcept {
    // Exact spherical curvature drop beneath the tangent plane at horizontal distance d
    const f64 horizSq = localEnu.x * localEnu.x + localEnu.z * localEnu.z;
    const f64 curveDrop = horizSq / (2.0 * planetRadius);
    return anchorWorld +
           east * localEnu.x +
           up * (localEnu.y - curveDrop) +
           south * localEnu.z;
}

glm::vec3 PlanetSurfaceFrame::localDirToPlanet(const glm::vec3& localDir) const noexcept {
    const glm::vec3 e = glm::vec3(east);
    const glm::vec3 u = glm::vec3(up);
    const glm::vec3 s = glm::vec3(south);
    const glm::vec3 res = e * localDir.x + u * localDir.y + s * localDir.z;
    const f32 len = glm::length(res);
    return (len > 1e-6f) ? (res / len) : u;
}

glm::dvec3 PlanetSurfaceFrame::planetWorldToLocal(const glm::dvec3& worldPos) const noexcept {
    const glm::dvec3 d = worldPos - anchorWorld;
    const f64 lx = glm::dot(d, east);
    const f64 lz = glm::dot(d, south);
    const f64 curveDrop = (lx * lx + lz * lz) / (2.0 * planetRadius);
    const f64 ly = glm::dot(d, up) + curveDrop;
    return glm::dvec3{lx, ly, lz};
}

BlockId PlanetSurfacePatch::sampleBlockLocal(i32 vx, i32 vy, i32 vz) const noexcept {
    const i32 minXZ = -halfChunksXZ * kChunkSize;
    const i32 maxXZ = halfChunksXZ * kChunkSize;
    if (vx < minXZ || vx >= maxXZ || vz < minXZ || vz >= maxXZ) {
        return BlockId::Air;
    }
    const i32 relY = vy - chunkOriginY;
    if (relY < 0 || relY >= verticalChunks * kChunkSize) {
        return (relY < 0) ? BlockId::Stone : BlockId::Air;
    }
    const i32 cx = (vx >= 0) ? (vx / kChunkSize) : ((vx - kChunkSize + 1) / kChunkSize);
    const i32 cz = (vz >= 0) ? (vz / kChunkSize) : ((vz - kChunkSize + 1) / kChunkSize);
    const i32 cy = relY / kChunkSize;
    const i32 lx = vx - cx * kChunkSize;
    const i32 lz = vz - cz * kChunkSize;
    const i32 ly = relY - cy * kChunkSize;
    const std::size_t idx = chunkGridIdx(cx, cy, cz, halfChunksXZ);
    if (idx >= chunks.size() || !chunks[idx]) {
        return BlockId::Air;
    }
    return baseBlock(chunks[idx]->get(lx, ly, lz));
}

f32 PlanetSurfacePatch::sampleSolidityLocal(f32 lx, f32 ly, f32 lz) const noexcept {
    // Exact 8-voxel corner-averaged dual matching buildChunkSurfaceNets (zero 0.5m offset).
    const f32 fx = std::floor(lx);
    const f32 fy = std::floor(ly);
    const f32 fz = std::floor(lz);
    const i32 cx = static_cast<i32>(fx);
    const i32 cy = static_cast<i32>(fy);
    const i32 cz = static_cast<i32>(fz);
    const f32 tx = lx - fx;
    const f32 ty = ly - fy;
    const f32 tz = lz - fz;

    f32 vox[3][3][3]{};
    for (i32 dz = 0; dz < 3; ++dz) {
        for (i32 dy = 0; dy < 3; ++dy) {
            for (i32 dx = 0; dx < 3; ++dx) {
                const BlockId b = sampleBlockLocal(cx + dx - 1, cy + dy - 1, cz + dz - 1);
                vox[dx][dy][dz] = coversBottomFace(b) ? 1.0f : 0.0f;
            }
        }
    }
    auto cAt = [&](i32 ox, i32 oy, i32 oz) noexcept -> f32 {
        return (vox[ox    ][oy    ][oz    ] + vox[ox + 1][oy    ][oz    ] +
                vox[ox    ][oy + 1][oz    ] + vox[ox + 1][oy + 1][oz    ] +
                vox[ox    ][oy    ][oz + 1] + vox[ox + 1][oy    ][oz + 1] +
                vox[ox    ][oy + 1][oz + 1] + vox[ox + 1][oy + 1][oz + 1]) * 0.125f;
    };
    const f32 s00 = cAt(0, 0, 0) + (cAt(1, 0, 0) - cAt(0, 0, 0)) * tx;
    const f32 s10 = cAt(0, 1, 0) + (cAt(1, 1, 0) - cAt(0, 1, 0)) * tx;
    const f32 s01 = cAt(0, 0, 1) + (cAt(1, 0, 1) - cAt(0, 0, 1)) * tx;
    const f32 s11 = cAt(0, 1, 1) + (cAt(1, 1, 1) - cAt(0, 1, 1)) * tx;
    const f32 s0 = s00 + (s10 - s00) * ty;
    const f32 s1 = s01 + (s11 - s01) * ty;
    return s0 + (s1 - s0) * tz;
}

f32 PlanetSurfacePatch::findSurfaceLocalY(f32 lx, f32 lz) const noexcept {
    const i32 bx = static_cast<i32>(std::floor(lx));
    const i32 bz = static_cast<i32>(std::floor(lz));
    const i32 topY = chunkOriginY + verticalChunks * kChunkSize - 1;
    for (i32 vy = topY; vy >= chunkOriginY; --vy) {
        if (coversBottomFace(sampleBlockLocal(bx, vy, bz))) {
            return static_cast<f32>(vy + 1);
        }
    }
    return 0.0f;
}

PlanetSurfacePatch buildPlanetSurfacePatch(
    f64 latRad,
    f64 lonRad,
    const EarthDemSource& dem,
    const PlanetSurfacePatchConfig& cfg,
    const Etopo15sTile* activeHiDemTile) {
    PlanetSurfacePatch patch{};
    const i32 halfC = std::clamp(cfg.halfChunksXZ, 2, 6);
    const i32 vertC = std::clamp(cfg.verticalChunks, 3, 6);
    const i32 dimXZ = halfC * 2;
    const f64 halfExtent = static_cast<f64>(halfC * kChunkSize);
    patch.halfChunksXZ = halfC;
    patch.verticalChunks = vertC;
    patch.coreHalfExtentM = static_cast<f32>(halfExtent);
    patch.skirtRadiusM = static_cast<f32>(std::max(halfExtent + 64.0, cfg.skirtRadiusMeters));

    const MicroTerrainNoise noise(cfg.seed);
    const glm::dvec3 centerDir = latLonToDir(latRad, lonRad);
    const DemClimateSample centerDem = dem.sampleSphereFast(centerDir, cfg.seed, activeHiDemTile);
    const f64 centerElev = centerDem.elevationMeters +
        noise.evalMicroHeight(centerDem.elevationMeters, latRad, lonRad, cfg.planetRadius);
    const f64 baseElev = std::floor(std::max(-50.0, centerElev));
    patch.frame = PlanetSurfaceFrame::fromLatLon(latRad, lonRad, baseElev, cfg.planetRadius);
    patch.seaLevelLocalY = static_cast<f32>(-baseElev);
    patch.chunkOriginY = -(vertC / 2) * kChunkSize;

    // 1. Allocate & populate real 16x16x16 voxel Chunks from real-Earth DEM + sub-km 3D detail/caves
    patch.chunks.resize(static_cast<std::size_t>(dimXZ * dimXZ * vertC));
    const i32 totalMinY = patch.chunkOriginY;
    const i32 totalMaxY = totalMinY + vertC * kChunkSize;

    const i32 sideVoxels = dimXZ * kChunkSize;
    std::vector<f64> colElev(static_cast<std::size_t>(sideVoxels * sideVoxels), 0.0);
    std::vector<DemClimateSample> colClimate(static_cast<std::size_t>(sideVoxels * sideVoxels));

    for (i32 vz = 0; vz < sideVoxels; ++vz) {
        const f64 lz = static_cast<f64>(vz) - halfExtent + 0.5;
        for (i32 vx = 0; vx < sideVoxels; ++vx) {
            const f64 lx = static_cast<f64>(vx) - halfExtent + 0.5;
            DemClimateSample cl{};
            const f64 elev = sampleWorldElev(patch.frame, dem, noise, cfg.seed, lx, lz, activeHiDemTile, &cl);
            const std::size_t cIdx = static_cast<std::size_t>(vx + vz * sideVoxels);
            colElev[cIdx] = elev;
            colClimate[cIdx] = cl;
        }
    }

    const f64 absLatDeg = std::abs(glm::degrees(latRad));
    const f64 snowLine = 5100.0 - 4450.0 * std::clamp((absLatDeg - 32.0) / 42.0, 0.0, 1.0);

    for (i32 cy = 0; cy < vertC; ++cy) {
        const i32 worldChunkY = (totalMinY / kChunkSize) + cy;
        for (i32 cz = -halfC; cz < halfC; ++cz) {
            for (i32 cx = -halfC; cx < halfC; ++cx) {
                auto chunk = std::make_shared<Chunk>(ChunkCoord{cx, worldChunkY, cz});
                for (i32 lz = 0; lz < kChunkSize; ++lz) {
                    const i32 vz = (cz + halfC) * kChunkSize + lz;
                    for (i32 lx = 0; lx < kChunkSize; ++lx) {
                        const i32 vx = (cx + halfC) * kChunkSize + lx;
                        const std::size_t cIdx = static_cast<std::size_t>(vx + vz * sideVoxels);
                        const f64 absElev = colElev[cIdx];
                        const f64 relSurf = absElev - baseElev;
                        const i32 surfY = static_cast<i32>(std::floor(relSurf));
                        const DemClimateSample& cl = colClimate[cIdx];

                        // Determine surface block material consistent with real Earth climate & elevation
                        BlockId topBlock = BlockId::Grass;
                        if (absElev < 4.0) {
                            topBlock = BlockId::Sand;
                        } else if (absElev > snowLine - 150.0 || absLatDeg > 69.0) {
                            topBlock = BlockId::Snow;
                        } else if (absElev > 2800.0) {
                            topBlock = BlockId::Stone;
                        } else if (cl.moisture < 0.28f && absLatDeg > 14.0 && absLatDeg < 38.0) {
                            topBlock = BlockId::Sand;
                        }

                        for (i32 ly = 0; ly < kChunkSize; ++ly) {
                            const i32 vy = totalMinY + cy * kChunkSize + ly;
                            if (vy <= surfY) {
                                // Carve small deterministic 3D cliff caves / overhangs below surface crust
                                bool carved = false;
                                if (vy < surfY - 2 && vy > totalMinY + 2 && absElev > 80.0) {
                                    const f32 cVal = noise.caves.GetNoise(
                                        static_cast<f32>(vx),
                                        static_cast<f32>(vy),
                                        static_cast<f32>(vz));
                                    if (cVal > 0.64f) {
                                        carved = true;
                                    }
                                }
                                if (carved) {
                                    continue;
                                }
                                BlockId mat = BlockId::Stone;
                                if (vy == surfY) {
                                    mat = topBlock;
                                } else if (vy >= surfY - 3) {
                                    mat = (topBlock == BlockId::Sand) ? BlockId::Sand : BlockId::Dirt;
                                }
                                chunk->set(lx, ly, lz, mat);
                            } else if (static_cast<f64>(vy) < -baseElev && vy < totalMaxY) {
                                chunk->set(lx, ly, lz, BlockId::Water);
                            }
                        }
                    }
                }
                patch.chunks[chunkGridIdx(cx, cy, cz, halfC)] = std::move(chunk);
            }
        }
    }

    // 2. Run the REAL existing buildChunkSurfaceNets() with full 26-neighbor halos
    patch.voxelMesh.vertices.reserve(24000U);
    patch.voxelMesh.indices.reserve(72000U);
    const f32 seaY = (baseElev < 30.0) ? patch.seaLevelLocalY : -1e9f;

    for (i32 cy = 0; cy < vertC; ++cy) {
        const i32 worldChunkY = (totalMinY / kChunkSize) + cy;
        for (i32 cz = -halfC; cz < halfC; ++cz) {
            for (i32 cx = -halfC; cx < halfC; ++cx) {
                ChunkNeighborhood nb;
                for (i32 dy = -1; dy <= 1; ++dy) {
                    const i32 ncy = cy + dy;
                    if (ncy < 0 || ncy >= vertC) continue;
                    for (i32 dz = -1; dz <= 1; ++dz) {
                        const i32 ncz = cz + dz;
                        if (ncz < -halfC || ncz >= halfC) continue;
                        for (i32 dx = -1; dx <= 1; ++dx) {
                            const i32 ncx = cx + dx;
                            if (ncx < -halfC || ncx >= halfC) continue;
                            nb.setNeighbor(dx, dy, dz, patch.chunks[chunkGridIdx(ncx, ncy, ncz, halfC)]);
                        }
                    }
                }

                // Provide real climate metadata for this column
                ColumnMeta colMeta{};
                for (i32 lz = 0; lz < kChunkSize; ++lz) {
                    const i32 vz = (cz + halfC) * kChunkSize + lz;
                    for (i32 lx = 0; lx < kChunkSize; ++lx) {
                        const i32 vx = (cx + halfC) * kChunkSize + lx;
                        const std::size_t idx = ColumnMeta::index(lx, lz);
                        const DemClimateSample& cl = colClimate[static_cast<std::size_t>(vx + vz * sideVoxels)];
                        colMeta.temperature[idx] = cl.temperature * 2.0f - 1.0f;
                        colMeta.moisture[idx] = cl.moisture;
                    }
                }

                const TerrainMeshData cm = buildChunkSurfaceNets(nb, seaY, &colMeta);
                if (cm.indices.empty() && cm.waterIndices.empty()) {
                    continue;
                }

                const f64 chunkOffX = static_cast<f64>(cx * kChunkSize);
                const f64 chunkOffY = static_cast<f64>(worldChunkY * kChunkSize);
                const f64 chunkOffZ = static_cast<f64>(cz * kChunkSize);

                auto appendTransformed = [&](const std::vector<TerrainVertex>& srcV,
                                             const std::vector<u32>& srcI,
                                             std::vector<TerrainVertex>& dstV,
                                             std::vector<u32>& dstI,
                                             bool isWater) {
                    if (srcI.empty()) return;
                    const u32 baseV = static_cast<u32>(dstV.size());
                    dstV.reserve(dstV.size() + srcV.size());
                    dstI.reserve(dstI.size() + srcI.size());
                    for (const TerrainVertex& v : srcV) {
                        const f64 lx = chunkOffX + static_cast<f64>(v.position.x);
                        const f64 ly = chunkOffY + static_cast<f64>(v.position.y);
                        const f64 lz = chunkOffZ + static_cast<f64>(v.position.z);
                        const glm::dvec3 wp = patch.frame.localToPlanetWorld(glm::dvec3{lx, ly, lz});
                        const glm::vec3 anchorRel = glm::vec3(wp - patch.frame.anchorWorld);
                        const glm::vec3 pNorm = patch.frame.localDirToPlanet(v.normal);
                        const f32 horizDist = static_cast<f32>(std::sqrt(lx * lx + lz * lz));
                        const f32 absElev = isWater ? 0.0f : static_cast<f32>(baseElev + ly);
                        dstV.push_back(TerrainVertex{
                            anchorRel,
                            pNorm,
                            v.paintDirt,
                            absElev,
                            glm::vec2{horizDist, 0.0f}, // x = radial dist from patch anchor for seamless blend
                            v.climate,
                        });
                    }
                    for (u32 idx : srcI) {
                        dstI.push_back(baseV + idx);
                    }
                };

                appendTransformed(cm.vertices, cm.indices, patch.voxelMesh.vertices, patch.voxelMesh.indices, false);
                appendTransformed(cm.waterVertices, cm.waterIndices, patch.voxelMesh.waterVertices, patch.voxelMesh.waterIndices, true);
            }
        }
    }

    // 3. Build seamless curved outer terrain skirt (3.6km x 3.6km) bridging the 128m voxel core
    //    smoothly onto the R = 6,371 km Earth sphere with zero floating square edges!
    const i32 steps = std::clamp(cfg.skirtGridSteps, 16, 64);
    const f64 sr = static_cast<f64>(patch.skirtRadiusM);
    const i32 stride = steps + 1;
    patch.skirtMesh.vertices.reserve(static_cast<std::size_t>(stride * stride));
    patch.skirtMesh.indices.reserve(static_cast<std::size_t>(steps * steps * 6));

    // Non-linear radial spacing concentrates vertices closely around the voxel core border
    const auto gridCoordToMeters = [&](i32 idx) noexcept -> f64 {
        const f64 t = (static_cast<f64>(idx) / static_cast<f64>(steps)) * 2.0 - 1.0; // [-1..1]
        const f64 sign = (t < 0.0) ? -1.0 : 1.0;
        return sign * std::pow(std::abs(t), 1.85) * sr;
    };

    for (i32 j = 0; j <= steps; ++j) {
        const f64 lz = gridCoordToMeters(j);
        for (i32 i = 0; i <= steps; ++i) {
            const f64 lx = gridCoordToMeters(i);
            const f64 dist = std::sqrt(lx * lx + lz * lz);
            DemClimateSample cl{};
            const f64 elev = sampleWorldElev(patch.frame, dem, noise, cfg.seed, lx, lz, activeHiDemTile, &cl);
            // Fade outer rim softly toward raw DEM + slight tuck under Earth sphere at edge
            const f64 coreMask = std::clamp((std::max(std::abs(lx), std::abs(lz)) - halfExtent) / 36.0, 0.0, 1.0);
            const f64 rimLift = (dist < 1100.0) ? 1.5 * (1.0 - dist / 1100.0) : 0.0;
            const f64 edgeDrop = -0.35 * (1.0 - coreMask) + rimLift * coreMask;
            const f64 relY = std::max(0.0, elev) - baseElev + edgeDrop;

            const glm::dvec3 wp = patch.frame.localToPlanetWorld(glm::dvec3{lx, relY, lz});
            const glm::vec3 anchorRel = glm::vec3(wp - patch.frame.anchorWorld);

            // Finite-difference local slope normal
            const f64 eps = std::max(2.0, dist * 0.02);
            const f64 eE = std::max(0.0, sampleWorldElev(patch.frame, dem, noise, cfg.seed, lx + eps, lz, activeHiDemTile));
            const f64 eS = std::max(0.0, sampleWorldElev(patch.frame, dem, noise, cfg.seed, lx, lz + eps, activeHiDemTile));
            const glm::vec3 localN = glm::normalize(glm::vec3{
                static_cast<f32>((elev - eE) / eps),
                1.0f,
                static_cast<f32>((elev - eS) / eps),
            });
            patch.skirtMesh.vertices.push_back(TerrainVertex{
                anchorRel,
                patch.frame.localDirToPlanet(localN),
                (elev < 4.0) ? 0.5f : 0.0f,
                static_cast<f32>(elev),
                glm::vec2{static_cast<f32>(dist), 1.0f}, // y = 1.0 marks outer skirt for radial horizon fade
                glm::vec2{cl.temperature * 2.0f - 1.0f, cl.moisture},
            });
        }
    }

    const f64 holeHalf = halfExtent - 6.0;
    for (i32 j = 0; j < steps; ++j) {
        const f64 zMid = 0.5 * (gridCoordToMeters(j) + gridCoordToMeters(j + 1));
        for (i32 i = 0; i < steps; ++i) {
            const f64 xMid = 0.5 * (gridCoordToMeters(i) + gridCoordToMeters(i + 1));
            // Skip triangles strictly inside the real 3D voxel Surface Nets core
            if (std::abs(xMid) < holeHalf && std::abs(zMid) < holeHalf) {
                continue;
            }
            const u32 a = static_cast<u32>(i + j * stride);
            const u32 b = static_cast<u32>((i + 1) + j * stride);
            const u32 c = static_cast<u32>((i + 1) + (j + 1) * stride);
            const u32 d = static_cast<u32>(i + (j + 1) * stride);
            patch.skirtMesh.indices.push_back(a);
            patch.skirtMesh.indices.push_back(c);
            patch.skirtMesh.indices.push_back(b);
            patch.skirtMesh.indices.push_back(a);
            patch.skirtMesh.indices.push_back(d);
            patch.skirtMesh.indices.push_back(c);
        }
    }

    return patch;
}

} // namespace voxel
