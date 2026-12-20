#include "world/TerrainGenerator.hpp"
#include "world/VoxelLight.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <utility>

namespace voxel {

namespace {

constexpr f32 kMaxOverhangBlocks = 7.0f;

template <std::size_t N>
[[nodiscard]] f32 evalSpline(
    const std::array<std::pair<f32, f32>, N>& pts,
    f32 x) noexcept {
    if (x <= pts[0].first) {
        return pts[0].second;
    }
    for (std::size_t i = 1; i < N; ++i) {
        if (x <= pts[i].first) {
            const f32 x0 = pts[i - 1].first;
            const f32 y0 = pts[i - 1].second;
            const f32 x1 = pts[i].first;
            const f32 y1 = pts[i].second;
            const f32 t = (x - x0) / std::max(x1 - x0, 1e-6f);
            // Smoothstep for C1-continuous terrain transitions
            const f32 s = t * t * (3.0f - 2.0f * t);
            return y0 + (y1 - y0) * s;
        }
    }
    return pts[N - 1].second;
}

// Continentalness -> base elevation before mountains (ocean -> coast -> plains -> highlands)
constexpr std::array<std::pair<f32, f32>, 7> kContinentalSpline = {{
    {-1.00f, -24.0f},
    {-0.48f, -18.0f},
    {-0.22f,  -4.0f},
    {-0.10f,   9.5f},
    { 0.12f,  17.0f},
    { 0.45f,  34.0f},
    { 1.00f,  52.0f},
}};

// Erosion -> mountain height multiplier (low erosion = steep tall mountains; high = flat valleys)
constexpr std::array<std::pair<f32, f32>, 6> kErosionAmpSpline = {{
    {-1.00f, 145.0f},
    {-0.35f, 118.0f},
    {-0.05f,  62.0f},
    { 0.25f,  22.0f},
    { 0.60f,   9.0f},
    { 1.00f,   5.0f},
}};

// Ridged Peaks/Valleys [-1..1] -> normalized mountain ridge factor [0..1]
constexpr std::array<std::pair<f32, f32>, 5> kPeakRidgeSpline = {{
    {-1.00f, 0.00f},
    {-0.20f, 0.08f},
    { 0.25f, 0.34f},
    { 0.65f, 0.76f},
    { 1.00f, 1.00f},
}};

} // namespace

TerrainGenerator::TerrainGenerator(const TerrainConfig& config)
    : config_(config) {
    warpNoise_.SetSeed(config_.seed + 17);
    warpNoise_.SetDomainWarpType(FastNoiseLite::DomainWarpType_OpenSimplex2);
    warpNoise_.SetDomainWarpAmp(config_.warpAmp);
    warpNoise_.SetFrequency(0.0038f);
    warpNoise_.SetFractalType(FastNoiseLite::FractalType_DomainWarpProgressive);
    warpNoise_.SetFractalOctaves(2);

    continentalNoise_.SetSeed(config_.seed);
    continentalNoise_.SetNoiseType(FastNoiseLite::NoiseType_OpenSimplex2);
    continentalNoise_.SetFractalType(FastNoiseLite::FractalType_FBm);
    continentalNoise_.SetFractalOctaves(4);
    continentalNoise_.SetFractalLacunarity(2.0f);
    continentalNoise_.SetFractalGain(0.5f);
    continentalNoise_.SetFrequency(config_.continentFreq);

    erosionNoise_.SetSeed(config_.seed + 701);
    erosionNoise_.SetNoiseType(FastNoiseLite::NoiseType_OpenSimplex2);
    erosionNoise_.SetFractalType(FastNoiseLite::FractalType_FBm);
    erosionNoise_.SetFractalOctaves(4);
    erosionNoise_.SetFrequency(0.0030f);

    peaksValleysNoise_.SetSeed(config_.seed + 1597);
    peaksValleysNoise_.SetNoiseType(FastNoiseLite::NoiseType_OpenSimplex2);
    peaksValleysNoise_.SetFractalType(FastNoiseLite::FractalType_Ridged);
    peaksValleysNoise_.SetFractalOctaves(5);
    peaksValleysNoise_.SetFractalLacunarity(2.05f);
    peaksValleysNoise_.SetFractalGain(0.5f);
    peaksValleysNoise_.SetFrequency(config_.ridgeFreq);

    riverNoise_.SetSeed(config_.seed + 2617);
    riverNoise_.SetNoiseType(FastNoiseLite::NoiseType_OpenSimplex2);
    riverNoise_.SetFractalType(FastNoiseLite::FractalType_FBm);
    riverNoise_.SetFractalOctaves(3);
    riverNoise_.SetFrequency(0.0022f);

    temperatureNoise_.SetSeed(config_.seed + 3313);
    temperatureNoise_.SetNoiseType(FastNoiseLite::NoiseType_OpenSimplex2);
    temperatureNoise_.SetFractalType(FastNoiseLite::FractalType_FBm);
    temperatureNoise_.SetFractalOctaves(2);
    temperatureNoise_.SetFrequency(0.0015f);

    detailNoise_.SetSeed(config_.seed + 4099);
    detailNoise_.SetNoiseType(FastNoiseLite::NoiseType_OpenSimplex2);
    detailNoise_.SetFrequency(0.026f);

    overhangNoise_.SetSeed(config_.seed + 5113);
    overhangNoise_.SetNoiseType(FastNoiseLite::NoiseType_OpenSimplex2);
    overhangNoise_.SetFractalType(FastNoiseLite::FractalType_FBm);
    overhangNoise_.SetFractalOctaves(3);
    overhangNoise_.SetFrequency(0.022f);

    caveCheeseNoise_.SetSeed(config_.seed + 6229);
    caveCheeseNoise_.SetNoiseType(FastNoiseLite::NoiseType_OpenSimplex2);
    caveCheeseNoise_.SetFractalType(FastNoiseLite::FractalType_FBm);
    caveCheeseNoise_.SetFractalOctaves(2);
    caveCheeseNoise_.SetFrequency(0.017f);

    caveSpaghettiA_.SetSeed(config_.seed + 7331);
    caveSpaghettiA_.SetNoiseType(FastNoiseLite::NoiseType_OpenSimplex2);
    caveSpaghettiA_.SetFractalType(FastNoiseLite::FractalType_FBm);
    caveSpaghettiA_.SetFractalOctaves(2);
    caveSpaghettiA_.SetFrequency(0.024f);

    caveSpaghettiB_.SetSeed(config_.seed + 8447);
    caveSpaghettiB_.SetNoiseType(FastNoiseLite::NoiseType_OpenSimplex2);
    caveSpaghettiB_.SetFractalType(FastNoiseLite::FractalType_FBm);
    caveSpaghettiB_.SetFractalOctaves(2);
    caveSpaghettiB_.SetFrequency(0.024f);
}

SurfaceSample TerrainGenerator::sampleSurface(f32 wx, f32 wz) const noexcept {
    f32 warpedX = wx;
    f32 warpedZ = wz;
    if (config_.warpAmp > 0.01f) {
        warpNoise_.DomainWarp(warpedX, warpedZ);
    }

    const f32 cont = continentalNoise_.GetNoise(warpedX, warpedZ);
    const f32 eros = erosionNoise_.GetNoise(warpedX, warpedZ);
    const f32 pvRaw = peaksValleysNoise_.GetNoise(warpedX, warpedZ);
    const f32 riverRaw = riverNoise_.GetNoise(warpedX, warpedZ);
    const f32 temp = temperatureNoise_.GetNoise(wx, wz);
    const f32 detail = detailNoise_.GetNoise(wx, wz);

    const f32 baseContHeight = evalSpline(kContinentalSpline, cont);
    const f32 mountainAmp = evalSpline(kErosionAmpSpline, eros) * config_.mountainScale;
    const f32 ridgeFactor = evalSpline(kPeakRidgeSpline, pvRaw);

    // Suppress mountain amplification smoothly out in deep oceans/coastlines
    const f32 landWeight = std::clamp((cont + 0.16f) / 0.28f, 0.0f, 1.0f);
    f32 height = baseContHeight + ridgeFactor * mountainAmp * landWeight + detail * 2.5f;

    // Carve meandering river valleys across inland areas
    if (cont > -0.14f) {
        const f32 riverDist = std::abs(riverRaw);
        constexpr f32 kRiverHalfWidth = 0.072f;
        if (riverDist < kRiverHalfWidth) {
            const f32 t = 1.0f - (riverDist / kRiverHalfWidth);
            const f32 riverCarve = t * t;
            const f32 riverBed = static_cast<f32>(config_.waterLevel - 4);
            // Deeper carve on lower elevations; still cuts dramatic gorges through foothills
            const f32 carveBlend = std::clamp(riverCarve * 0.92f, 0.0f, 0.92f);
            height = height * (1.0f - carveBlend) + riverBed * carveBlend;
        }
    }

    const i32 minAllowedY = config_.minChunkY * kChunkSize + 12;
    const i32 maxAllowedY = (config_.maxChunkY + 1) * kChunkSize - 12;
    height = std::clamp(height, static_cast<f32>(minAllowedY), static_cast<f32>(maxAllowedY));

    // Only steep/rugged mountain regions get subtle cliff overhangs
    const f32 rugFactor = std::clamp((-eros + 0.1f) * 1.1f, 0.0f, 1.0f) * landWeight;
    const f32 overhangStrength = rugFactor * kMaxOverhangBlocks * config_.overhangScale;

    BiomeId biome = BiomeId::Plains;
    if (height < static_cast<f32>(config_.waterLevel - 1)) {
        biome = BiomeId::Ocean;
    } else if (height <= static_cast<f32>(config_.waterLevel + 2)) {
        biome = BiomeId::Beach;
    } else if (height >= static_cast<f32>(config_.snowLevel) - temp * 18.0f) {
        biome = BiomeId::Alpine;
    } else if (temp > 0.30f) {
        biome = BiomeId::Desert;
    } else if (temp < -0.25f) {
        biome = BiomeId::Taiga;
    } else if (eros < 0.15f) {
        biome = BiomeId::Forest;
    }

    return SurfaceSample{height, eros, overhangStrength, temp, biome};
}

BlockId TerrainGenerator::pickSurfaceBlock(
    i32 wy,
    f32 slopeVal,
    BiomeId biomeId,
    f32 temperature) const noexcept {
    // Exposed rocky cliff walls whenever terrain rises steeply
    if (slopeVal >= 2.6f) {
        if (wy >= config_.snowLevel + 42 && slopeVal < 4.2f) {
            return BlockId::Ice;
        }
        return BlockId::Stone;
    }

    if (wy <= config_.waterLevel + 1) {
        return (slopeVal >= 1.6f) ? BlockId::Gravel : BlockId::Sand;
    }

    const i32 localSnowLine = config_.snowLevel - static_cast<i32>(temperature * 16.0f);
    if (wy >= localSnowLine) {
        if (wy >= localSnowLine + 38 && slopeVal >= 1.8f) {
            return BlockId::Ice;
        }
        return BlockId::Snow;
    }

    if (biomeId == BiomeId::Desert) {
        return (slopeVal >= 1.9f) ? BlockId::Stone : BlockId::Sand;
    }
    if (biomeId == BiomeId::Beach) {
        return BlockId::Sand;
    }
    if (slopeVal >= 1.8f) {
        return BlockId::Gravel;
    }
    return BlockId::Grass;
}

BlockId TerrainGenerator::sampleLodSurfaceBlock(
    f32 wx,
    f32 wz,
    f32& outHeight,
    f32& outSlope) const noexcept {
    const SurfaceSample center = sampleSurface(wx, wz);
    const f32 hx0 = sampleSurface(wx - 2.0f, wz).baseHeight;
    const f32 hx1 = sampleSurface(wx + 2.0f, wz).baseHeight;
    const f32 hz0 = sampleSurface(wx, wz - 2.0f).baseHeight;
    const f32 hz1 = sampleSurface(wx, wz + 2.0f).baseHeight;

    const f32 dx = std::abs(hx1 - hx0) * 0.25f;
    const f32 dz = std::abs(hz1 - hz0) * 0.25f;
    outSlope = std::max(dx, dz);
    outHeight = center.baseHeight;

    const i32 surfaceY = static_cast<i32>(std::floor(center.baseHeight));
    if (surfaceY < config_.waterLevel) {
        outHeight = static_cast<f32>(config_.waterLevel) - (1.0f - kWaterSurfaceHeight);
        return BlockId::Water;
    }
    return pickSurfaceBlock(surfaceY, outSlope, center.biome, center.temperature);
}

std::shared_ptr<const ColumnMeta> TerrainGenerator::generateColumn(ColumnCoord coord) const {
    auto meta = std::make_shared<ColumnMeta>();
    meta->coord = coord;

    // Sample an 18x18 grid so finite-difference slopes match seamlessly at chunk borders
    constexpr i32 kPadSize = kChunkSize + 2;
    std::array<SurfaceSample, static_cast<std::size_t>(kPadSize * kPadSize)> padded{};

    for (i32 pz = 0; pz < kPadSize; ++pz) {
        const f32 wz = static_cast<f32>(coord.z * kChunkSize + (pz - 1));
        for (i32 px = 0; px < kPadSize; ++px) {
            const f32 wx = static_cast<f32>(coord.x * kChunkSize + (px - 1));
            padded[static_cast<std::size_t>(px + pz * kPadSize)] = sampleSurface(wx, wz);
        }
    }

    i16 minH = std::numeric_limits<i16>::max();
    i16 maxH = std::numeric_limits<i16>::min();
    i16 maxSolid = std::numeric_limits<i16>::min();

    for (i32 lz = 0; lz < kChunkSize; ++lz) {
        for (i32 lx = 0; lx < kChunkSize; ++lx) {
            const std::size_t pIdx = static_cast<std::size_t>((lx + 1) + (lz + 1) * kPadSize);
            const SurfaceSample& s = padded[pIdx];

            const f32 hL = padded[pIdx - 1U].baseHeight;
            const f32 hR = padded[pIdx + 1U].baseHeight;
            const f32 hD = padded[pIdx - static_cast<std::size_t>(kPadSize)].baseHeight;
            const f32 hU = padded[pIdx + static_cast<std::size_t>(kPadSize)].baseHeight;

            const f32 slopeX = std::abs(hR - hL) * 0.5f;
            const f32 slopeZ = std::abs(hU - hD) * 0.5f;
            const f32 slopeVal = std::max(slopeX, slopeZ);

            const auto h = static_cast<i16>(std::floor(s.baseHeight));
            const auto maxOverhang = static_cast<i16>(std::ceil(s.overhangStrength));

            const std::size_t idx = ColumnMeta::index(lx, lz);
            meta->surfaceHeight[idx] = h;
            meta->slope[idx] = slopeVal;
            meta->overhangStrength[idx] = s.overhangStrength;
            meta->biome[idx] = s.biome;

            minH = std::min(minH, h);
            maxH = std::max(maxH, h);
            maxSolid = std::max(maxSolid, static_cast<i16>(h + maxOverhang));
        }
    }

    meta->minSurfaceHeight = minH;
    meta->maxSurfaceHeight = maxH;
    meta->maxPossibleSolidY = maxSolid;
    return meta;
}

std::shared_ptr<const Chunk> TerrainGenerator::generateChunk(
    ChunkCoord coord,
    const ColumnMeta& column) const {
    const i32 chunkMinY = coord.y * kChunkSize;
    const i32 worldMinY = config_.minChunkY * kChunkSize;

    // Fast path: entirely above highest terrain (incl. overhang margin) and water -> uniform Air
    if (chunkMinY > static_cast<i32>(column.maxPossibleSolidY) &&
        chunkMinY > config_.waterLevel) {
        return std::make_shared<const Chunk>(coord, BlockId::Air, packLight(0, 0, 0, 15));
    }

    auto chunk = std::make_shared<Chunk>(coord, BlockId::Air);

    for (i32 lx = 0; lx < kChunkSize; ++lx) {
        for (i32 lz = 0; lz < kChunkSize; ++lz) {
            const std::size_t colIdx = ColumnMeta::index(lx, lz);
            const i32 surfaceY = static_cast<i32>(column.surfaceHeight[colIdx]);
            const f32 slopeVal = column.slope[colIdx];
            const f32 overhangAmp = column.overhangStrength[colIdx];
            const BiomeId biomeId = column.biome[colIdx];

            const f32 wx = static_cast<f32>(coord.x * kChunkSize + lx);
            const f32 wz = static_cast<f32>(coord.z * kChunkSize + lz);
            const f32 temp = temperatureNoise_.GetNoise(wx, wz);

            const i32 overhangReach = static_cast<i32>(std::ceil(overhangAmp)) + 1;

            for (i32 ly = 0; ly < kChunkSize; ++ly) {
                const i32 wy = chunkMinY + ly;
                BlockId id = BlockId::Air;

                // Evaluate 3D overhang density only near the terrain surface band
                f32 density = static_cast<f32>(surfaceY - wy);
                if (overhangAmp > 0.25f &&
                    wy >= surfaceY - overhangReach &&
                    wy <= surfaceY + overhangReach &&
                    wy > config_.waterLevel + 2) {
                    const f32 oh = overhangNoise_.GetNoise(wx, static_cast<f32>(wy) * 1.1f, wz);
                    density += oh * overhangAmp;
                }

                const bool isGround = (density >= 0.0f);

                if (!isGround) {
                    if (wy <= config_.waterLevel) {
                        id = BlockId::Water;
                    }
                } else {
                    const bool nearFloor = (wy <= worldMinY + 3);
                    const bool inCaveZone = (!nearFloor) && (wy < surfaceY - 4);

                    bool carvedByCave = false;
                    if (inCaveZone && config_.caveDensity > 0.0005f) {
                        const f32 fy = static_cast<f32>(wy) * 1.25f;
                        // Spaghetti tunnels (connected 3D tubes where A^2 + B^2 is small)
                        const f32 spA = caveSpaghettiA_.GetNoise(wx, fy, wz);
                        const f32 spB = caveSpaghettiB_.GetNoise(wx, fy, wz);
                        if (spA * spA + spB * spB < config_.caveDensity) {
                            carvedByCave = true;
                        } else if (wy < 4) {
                            // Larger cheese caverns deeper underground
                            const f32 cheese = caveCheeseNoise_.GetNoise(wx, fy, wz);
                            const f32 cheeseRatio = config_.caveDensity / 0.013f;
                            const f32 cheeseThreshold = std::clamp(0.62f - 0.16f * cheeseRatio, 0.25f, 0.85f);
                            if (cheese > cheeseThreshold) {
                                carvedByCave = true;
                            }
                        }
                    }

                    if (!carvedByCave) {
                        const i32 depth = surfaceY - wy;
                        if (wy > surfaceY || (depth == 0)) {
                            // Overhang rock or surface top layer
                            if (wy > surfaceY && slopeVal >= 2.0f) {
                                id = BlockId::Stone;
                            } else {
                                id = pickSurfaceBlock(wy, slopeVal, biomeId, temp);
                            }
                        } else if (depth <= 3 && slopeVal < 2.6f) {
                            if (wy <= config_.waterLevel + 1 || biomeId == BiomeId::Desert ||
                                biomeId == BiomeId::Beach) {
                                id = BlockId::Sand;
                            } else if (wy >= config_.snowLevel + 18) {
                                id = BlockId::Stone;
                            } else {
                                id = BlockId::Dirt;
                            }
                        } else {
                            id = (wy < -24) ? BlockId::DeepStone : BlockId::Stone;
                        }
                    }
                }

                chunk->set(lx, ly, lz, id);
            }
        }
    }

    initChunkLight(*chunk, column, config_.waterLevel);
    chunk->compact();
    return chunk;
}

} // namespace voxel
