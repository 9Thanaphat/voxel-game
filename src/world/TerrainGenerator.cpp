#include "world/TerrainGenerator.hpp"
#include "world/VoxelLight.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <utility>

namespace voxel {

namespace {

constexpr f32 kMaxOverhangBlocks = 7.0f;

[[nodiscard]] constexpr f32 lerpF(f32 a, f32 b, f32 t) noexcept {
    return a + (b - a) * t;
}

template <i32 G>
[[nodiscard]] f32 sampleTrilinear(
    const std::array<f32, static_cast<std::size_t>(G * G * G)>& grid,
    i32 lx,
    i32 ly,
    i32 lz) noexcept {
    constexpr i32 kStep = 4;
    const i32 gx = lx >> 2;
    const i32 gy = ly >> 2;
    const i32 gz = lz >> 2;
    const f32 tx = static_cast<f32>(lx & (kStep - 1)) * 0.25f;
    const f32 ty = static_cast<f32>(ly & (kStep - 1)) * 0.25f;
    const f32 tz = static_cast<f32>(lz & (kStep - 1)) * 0.25f;

    auto at = [&](i32 x, i32 y, i32 z) noexcept -> f32 {
        return grid[static_cast<std::size_t>(x + (z + y * G) * G)];
    };

    const f32 c00 = lerpF(at(gx, gy, gz), at(gx + 1, gy, gz), tx);
    const f32 c10 = lerpF(at(gx, gy, gz + 1), at(gx + 1, gy, gz + 1), tx);
    const f32 c01 = lerpF(at(gx, gy + 1, gz), at(gx + 1, gy + 1, gz), tx);
    const f32 c11 = lerpF(at(gx, gy + 1, gz + 1), at(gx + 1, gy + 1, gz + 1), tx);
    return lerpF(lerpF(c00, c10, tz), lerpF(c01, c11, tz), ty);
}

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

// Continentalness -> base elevation with broad flat colony plains (12m..18m shelf)
constexpr std::array<std::pair<f32, f32>, 7> kContinentalSpline = {{
    {-1.00f, -20.0f},
    {-0.52f, -14.0f},
    {-0.26f,  -2.0f},
    {-0.12f,  11.5f},
    { 0.32f,  14.5f},
    { 0.62f,  23.0f},
    { 1.00f,  38.0f},
}};

// Erosion -> mountain height multiplier (vast gentle plains across most of the map;
// dramatic peaks reserved for rare low-erosion mountain backdrops).
constexpr std::array<std::pair<f32, f32>, 6> kErosionAmpSpline = {{
    {-1.00f, 165.0f},
    {-0.55f, 108.0f},
    {-0.22f,  14.0f},
    { 0.10f,   5.0f},
    { 0.50f,   2.5f},
    { 1.00f,   1.5f},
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

    const i32 floorSeed = config_.seed + config_.mineFloor * 10007;
    oreCopperNoise_.SetSeed(floorSeed + 9551);
    oreCopperNoise_.SetNoiseType(FastNoiseLite::NoiseType_OpenSimplex2);
    oreCopperNoise_.SetFrequency(0.11f);

    oreIronNoise_.SetSeed(floorSeed + 10663);
    oreIronNoise_.SetNoiseType(FastNoiseLite::NoiseType_OpenSimplex2);
    oreIronNoise_.SetFrequency(0.12f);
}

SurfaceSample TerrainGenerator::sampleSurface(f32 wx, f32 wz) const noexcept {
    if (config_.preset == TerrainPreset::Superflat) {
        (void)wx;
        (void)wz;
        return SurfaceSample{config_.flatHeight, 0.5f, 0.0f, 0.0f, BiomeId::Plains};
    }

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
    // Gentle RimWorld-style colony basin flattening in high-erosion inland plains
    const f32 basinFlat = std::clamp((eros - 0.25f) / 0.45f, 0.0f, 1.0f) * landWeight;
    const f32 detailAmp = lerpF(2.5f, 0.65f, basinFlat);
    f32 height = baseContHeight + ridgeFactor * mountainAmp * landWeight + detail * detailAmp;
    if (basinFlat > 0.01f) {
        const f32 basinTarget = std::max(baseContHeight * 0.85f + 4.0f, static_cast<f32>(config_.waterLevel + 4));
        height = lerpF(height, basinTarget, basinFlat * 0.55f);
    }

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

BlockId TerrainGenerator::sampleSurfaceBlock(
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

    if (config_.layerType == WorldLayerType::Mine) {
        // Infinite horizontal mine layer: compact 3-chunk vertical band (Y = 0..47)
        meta->surfaceHeight.fill(20);
        meta->localMinHeight.fill(0);
        meta->slope.fill(0.0f);
        meta->overhangStrength.fill(0.0f);
        meta->temperature.fill(0.0f);
        meta->biome.fill(BiomeId::Alpine);
        meta->minSurfaceHeight = 0;
        meta->maxSurfaceHeight = 47;
        meta->maxPossibleSolidY = 47;
        meta->skirtMinY = 0;
        meta->shellMinChunkY = 0;
        meta->shellMaxChunkY = 2;
        return meta;
    }

    if (config_.preset == TerrainPreset::Superflat) {
        const auto flatH = static_cast<i16>(std::floor(config_.flatHeight));
        const f32 fracH = config_.flatHeight - std::floor(config_.flatHeight);
        const auto subStep = static_cast<u8>(
            std::clamp(static_cast<i32>(std::floor(fracH * 4.0f)), 0, 3));
        meta->surfaceHeight.fill(flatH);
        meta->localMinHeight.fill(flatH);
        meta->slope.fill(0.0f);
        meta->overhangStrength.fill(0.0f);
        meta->temperature.fill(0.0f);
        meta->biome.fill(BiomeId::Plains);
        meta->halfStep.fill(subStep);
        meta->minSurfaceHeight = flatH;
        meta->maxSurfaceHeight = flatH;
        meta->maxPossibleSolidY = flatH;
        meta->skirtMinY = flatH;

        const i32 crust = std::max(config_.crustDepth, 2);
        const i32 minNeededY = std::min<i32>(static_cast<i32>(flatH), config_.waterLevel) - crust;
        const i32 maxNeededY = std::max<i32>(static_cast<i32>(flatH), config_.waterLevel);
        meta->shellMinChunkY = static_cast<i16>(
            std::clamp(floorDivChunk(minNeededY), config_.minChunkY, config_.maxChunkY));
        meta->shellMaxChunkY = static_cast<i16>(
            std::clamp(floorDivChunk(maxNeededY), config_.minChunkY, config_.maxChunkY));
        return meta;
    }

    // Sample low-frequency macro noises on a world-aligned coarse grid (step = 4 blocks).
    // Grid covers local [-4 .. +20] so padded 18x18 [-1 .. +16] finite-difference slopes
    // remain 100% seamless across chunk borders with ~6.6x fewer multi-octave evaluations.
    constexpr i32 kMacroStep = 4;
    constexpr i32 kMacroGrid = 7; // offsets: -4, 0, 4, 8, 12, 16, 20
    struct MacroSample {
        f32 cont = 0.0f;
        f32 eros = 0.0f;
        f32 pv = 0.0f;
        f32 river = 0.0f;
        f32 temp = 0.0f;
    };
    std::array<MacroSample, static_cast<std::size_t>(kMacroGrid * kMacroGrid)> macro{};

    for (i32 gz = 0; gz < kMacroGrid; ++gz) {
        const f32 wz = static_cast<f32>(coord.z * kChunkSize + (gz - 1) * kMacroStep);
        for (i32 gx = 0; gx < kMacroGrid; ++gx) {
            const f32 wx = static_cast<f32>(coord.x * kChunkSize + (gx - 1) * kMacroStep);
            f32 warpedX = wx;
            f32 warpedZ = wz;
            if (config_.warpAmp > 0.01f) {
                warpNoise_.DomainWarp(warpedX, warpedZ);
            }
            MacroSample& m = macro[static_cast<std::size_t>(gx + gz * kMacroGrid)];
            m.cont = continentalNoise_.GetNoise(warpedX, warpedZ);
            m.eros = erosionNoise_.GetNoise(warpedX, warpedZ);
            m.pv = peaksValleysNoise_.GetNoise(warpedX, warpedZ);
            m.river = riverNoise_.GetNoise(warpedX, warpedZ);
            m.temp = temperatureNoise_.GetNoise(wx, wz);
        }
    }

    auto sampleBilinearMacro = [&](i32 localX, i32 localZ) noexcept -> MacroSample {
        const i32 sx = localX + kMacroStep; // shift [-4..20] -> [0..24]
        const i32 sz = localZ + kMacroStep;
        const i32 gx = sx >> 2;
        const i32 gz = sz >> 2;
        const f32 tx = static_cast<f32>(sx & (kMacroStep - 1)) * 0.25f;
        const f32 tz = static_cast<f32>(sz & (kMacroStep - 1)) * 0.25f;

        const MacroSample& a = macro[static_cast<std::size_t>(gx + gz * kMacroGrid)];
        const MacroSample& b = macro[static_cast<std::size_t>((gx + 1) + gz * kMacroGrid)];
        const MacroSample& c = macro[static_cast<std::size_t>(gx + (gz + 1) * kMacroGrid)];
        const MacroSample& d = macro[static_cast<std::size_t>((gx + 1) + (gz + 1) * kMacroGrid)];

        MacroSample out{};
        out.cont = lerpF(lerpF(a.cont, b.cont, tx), lerpF(c.cont, d.cont, tx), tz);
        out.eros = lerpF(lerpF(a.eros, b.eros, tx), lerpF(c.eros, d.eros, tx), tz);
        out.pv = lerpF(lerpF(a.pv, b.pv, tx), lerpF(c.pv, d.pv, tx), tz);
        out.river = lerpF(lerpF(a.river, b.river, tx), lerpF(c.river, d.river, tx), tz);
        out.temp = lerpF(lerpF(a.temp, b.temp, tx), lerpF(c.temp, d.temp, tx), tz);
        return out;
    };

    const i32 minAllowedY = config_.minChunkY * kChunkSize + 12;
    const i32 maxAllowedY = (config_.maxChunkY + 1) * kChunkSize - 12;
    const f32 minAllowedYF = static_cast<f32>(minAllowedY);
    const f32 maxAllowedYF = static_cast<f32>(maxAllowedY);
    const f32 riverBed = static_cast<f32>(config_.waterLevel - 4);
    const f32 waterLevelMinus1 = static_cast<f32>(config_.waterLevel - 1);
    const f32 waterLevelPlus2 = static_cast<f32>(config_.waterLevel + 2);
    const f32 snowLevelF = static_cast<f32>(config_.snowLevel);

    // Build an 18x18 padded grid so finite-difference slopes match seamlessly at chunk borders
    constexpr i32 kPadSize = kChunkSize + 2;
    std::array<SurfaceSample, static_cast<std::size_t>(kPadSize * kPadSize)> padded{};

    for (i32 pz = 0; pz < kPadSize; ++pz) {
        const i32 lz = pz - 1;
        const f32 wz = static_cast<f32>(coord.z * kChunkSize + lz);
        for (i32 px = 0; px < kPadSize; ++px) {
            const i32 lx = px - 1;
            const f32 wx = static_cast<f32>(coord.x * kChunkSize + lx);
            const MacroSample m = sampleBilinearMacro(lx, lz);
            const f32 detail = detailNoise_.GetNoise(wx, wz);

            const f32 baseContHeight = evalSpline(kContinentalSpline, m.cont);
            const f32 mountainAmp = evalSpline(kErosionAmpSpline, m.eros) * config_.mountainScale;
            const f32 ridgeFactor = evalSpline(kPeakRidgeSpline, m.pv);
            const f32 landWeight = std::clamp((m.cont + 0.16f) / 0.28f, 0.0f, 1.0f);
            const f32 basinFlat = std::clamp((m.eros - 0.25f) / 0.45f, 0.0f, 1.0f) * landWeight;
            const f32 detailAmp = lerpF(2.5f, 0.65f, basinFlat);
            f32 height = baseContHeight + ridgeFactor * mountainAmp * landWeight + detail * detailAmp;
            if (basinFlat > 0.01f) {
                const f32 basinTarget = std::max(
                    baseContHeight * 0.85f + 4.0f,
                    static_cast<f32>(config_.waterLevel + 4));
                height = lerpF(height, basinTarget, basinFlat * 0.55f);
            }

            if (m.cont > -0.14f) {
                const f32 riverDist = std::abs(m.river);
                constexpr f32 kRiverHalfWidth = 0.072f;
                if (riverDist < kRiverHalfWidth) {
                    const f32 t = 1.0f - (riverDist / kRiverHalfWidth);
                    const f32 carveBlend = std::clamp(t * t * 0.92f, 0.0f, 0.92f);
                    height = height * (1.0f - carveBlend) + riverBed * carveBlend;
                }
            }
            height = std::clamp(height, minAllowedYF, maxAllowedYF);

            const f32 rugFactor = std::clamp((-m.eros + 0.1f) * 1.1f, 0.0f, 1.0f) * landWeight;
            const f32 overhangStrength = rugFactor * kMaxOverhangBlocks * config_.overhangScale;

            BiomeId biome = BiomeId::Plains;
            if (height < waterLevelMinus1) {
                biome = BiomeId::Ocean;
            } else if (height <= waterLevelPlus2) {
                biome = BiomeId::Beach;
            } else if (height >= snowLevelF - m.temp * 18.0f) {
                biome = BiomeId::Alpine;
            } else if (m.temp > 0.30f) {
                biome = BiomeId::Desert;
            } else if (m.temp < -0.25f) {
                biome = BiomeId::Taiga;
            } else if (m.eros < 0.15f) {
                biome = BiomeId::Forest;
            }

            padded[static_cast<std::size_t>(px + pz * kPadSize)] =
                SurfaceSample{height, m.eros, overhangStrength, m.temp, biome};
        }
    }

    i16 minH = std::numeric_limits<i16>::max();
    i16 maxH = std::numeric_limits<i16>::min();
    i16 maxSolid = std::numeric_limits<i16>::min();
    i16 skirtMin = std::numeric_limits<i16>::max();

    for (const SurfaceSample& s : padded) {
        const auto ph = static_cast<i16>(std::floor(s.baseHeight));
        skirtMin = std::min(skirtMin, ph);
    }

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
            const f32 fracH = s.baseHeight - std::floor(s.baseHeight);
            const f32 minNbrF = std::min({s.baseHeight, hL, hR, hD, hU});
            const auto localMinH = static_cast<i16>(std::floor(minNbrF));
            const auto maxOverhang = static_cast<i16>(std::ceil(s.overhangStrength));

            const std::size_t idx = ColumnMeta::index(lx, lz);
            meta->surfaceHeight[idx] = h;
            meta->localMinHeight[idx] = localMinH;
            meta->slope[idx] = slopeVal;
            meta->overhangStrength[idx] = s.overhangStrength;
            meta->temperature[idx] = s.temperature;
            meta->biome[idx] = s.biome;
            // Quantize fractional noise height into 4 smooth sub-steps (0=25%, 1=50%, 2=75%, 3=100%)
            // across all terrain slopes so hillsides connect without stair-step transitions.
            const auto subStep = static_cast<u8>(
                std::clamp(static_cast<i32>(std::floor(fracH * 4.0f)), 0, 3));
            meta->halfStep[idx] = subStep;

            minH = std::min(minH, h);
            maxH = std::max(maxH, h);
            maxSolid = std::max(maxSolid, static_cast<i16>(h + maxOverhang));
        }
    }

    meta->minSurfaceHeight = minH;
    meta->maxSurfaceHeight = maxH;
    meta->maxPossibleSolidY = maxSolid;
    meta->skirtMinY = skirtMin;

    const i32 crust = std::max(config_.crustDepth, 2);
    const i32 minNeededY = std::min<i32>(static_cast<i32>(skirtMin), config_.waterLevel) - crust;
    const i32 maxNeededY = std::max<i32>(static_cast<i32>(maxSolid), config_.waterLevel);
    meta->shellMinChunkY = static_cast<i16>(
        std::clamp(floorDivChunk(minNeededY), config_.minChunkY, config_.maxChunkY));
    meta->shellMaxChunkY = static_cast<i16>(
        std::clamp(floorDivChunk(maxNeededY), config_.minChunkY, config_.maxChunkY));
    return meta;
}

std::shared_ptr<const Chunk> TerrainGenerator::generateChunk(
    ChunkCoord coord,
    const ColumnMeta& column) const {
    const i32 chunkMinY = coord.y * kChunkSize;
    const i32 chunkMaxY = chunkMinY + (kChunkSize - 1);

    constexpr i32 kGridStep = 4;
    constexpr i32 kGrid = (kChunkSize / kGridStep) + 1; // 5x5x5 = 125 samples instead of 4096
    constexpr std::size_t kGridVol = static_cast<std::size_t>(kGrid * kGrid * kGrid);

    // =========================================================================
    // INSTANCED MINE LAYER (Infinite horizontal width, Y in [0..47], SkyLight=0)
    // =========================================================================
    if (config_.layerType == WorldLayerType::Mine) {
        if (coord.y < 0 || coord.y > 2) {
            return std::make_shared<const Chunk>(coord, BlockId::Bedrock, 0U);
        }

        std::array<f32, kGridVol> spAGrid{};
        std::array<f32, kGridVol> spBGrid{};
        std::array<f32, kGridVol> cheeseGrid{};
        const f32 floorOffset = static_cast<f32>(config_.mineFloor * 137);

        for (i32 gy = 0; gy < kGrid; ++gy) {
            const f32 wy = static_cast<f32>(chunkMinY + gy * kGridStep) + floorOffset;
            const f32 fyCave = wy * 1.35f;
            for (i32 gz = 0; gz < kGrid; ++gz) {
                const f32 wz = static_cast<f32>(coord.z * kChunkSize + gz * kGridStep);
                for (i32 gx = 0; gx < kGrid; ++gx) {
                    const f32 wx = static_cast<f32>(coord.x * kChunkSize + gx * kGridStep);
                    const std::size_t gIdx =
                        static_cast<std::size_t>(gx + (gz + gy * kGrid) * kGrid);
                    spAGrid[gIdx] = caveSpaghettiA_.GetNoise(wx, fyCave, wz);
                    spBGrid[gIdx] = caveSpaghettiB_.GetNoise(wx, fyCave, wz);
                    cheeseGrid[gIdx] = caveCheeseNoise_.GetNoise(wx, fyCave, wz);
                }
            }
        }

        const f32 mineCaveDensity = std::max(config_.caveDensity, 0.022f);
        const f32 cheeseThreshold = std::clamp(0.46f - 0.03f * static_cast<f32>(config_.mineFloor), 0.30f, 0.60f);
        const f32 copperThresh = std::clamp(0.68f - 0.02f * static_cast<f32>(config_.mineFloor), 0.56f, 0.72f);
        const f32 ironThresh = std::clamp(0.75f - 0.03f * static_cast<f32>(config_.mineFloor), 0.58f, 0.76f);

        auto chunk = std::make_shared<Chunk>(coord, BlockId::Stone);

        for (i32 lx = 0; lx < kChunkSize; ++lx) {
            const i32 wx = coord.x * kChunkSize + lx;
            for (i32 lz = 0; lz < kChunkSize; ++lz) {
                const i32 wz = coord.z * kChunkSize + lz;
                for (i32 ly = 0; ly < kChunkSize; ++ly) {
                    const i32 wy = chunkMinY + ly;
                    BlockId id = (wy < 18) ? BlockId::DeepStone : BlockId::Stone;

                    // Unbreakable bedrock floor and ceiling
                    if (wy <= 1 || wy >= 46) {
                        chunk->set(lx, ly, lz, BlockId::Bedrock);
                        continue;
                    }

                    // Safe central mine outpost chamber around (0, 20, 0) with MineShaft + lanterns
                    const bool inHubXZ = (wx >= -4 && wx <= 4 && wz >= -4 && wz <= 4);
                    if (inHubXZ && wy >= 19 && wy <= 25) {
                        if (wy == 19) {
                            id = BlockId::Stone;
                        } else if (wx == 0 && wz == 0 && wy == 20) {
                            id = BlockId::MineShaft;
                        } else if (wy == 22 && (std::abs(wx) == 3 && std::abs(wz) == 3)) {
                            id = BlockId::LampWarm;
                        } else if (wy == 20 && (std::abs(wx) == 3 && std::abs(wz) == 3)) {
                            id = BlockId::Wood;
                        } else if (wy == 21 && (std::abs(wx) == 3 && std::abs(wz) == 3)) {
                            id = BlockId::Wood;
                        } else {
                            id = BlockId::Air;
                        }
                        chunk->set(lx, ly, lz, id);
                        continue;
                    }

                    // Carve branching mine tunnels & caverns (leave thick rock near bedrock)
                    if (wy >= 4 && wy <= 43) {
                        const f32 spA = sampleTrilinear<kGrid>(spAGrid, lx, ly, lz);
                        const f32 spB = sampleTrilinear<kGrid>(spBGrid, lx, ly, lz);
                        const f32 cheese = sampleTrilinear<kGrid>(cheeseGrid, lx, ly, lz);
                        if (spA * spA + spB * spB < mineCaveDensity || cheese > cheeseThreshold) {
                            id = BlockId::Air;
                        }
                    }

                    // Embed copper & iron ore veins inside solid mine rock
                    if (id == BlockId::Stone || id == BlockId::DeepStone) {
                        const f32 fx = static_cast<f32>(wx);
                        const f32 fy = static_cast<f32>(wy);
                        const f32 fz = static_cast<f32>(wz);
                        if (oreIronNoise_.GetNoise(fx, fy, fz) > ironThresh) {
                            id = BlockId::OreIron;
                        } else if (oreCopperNoise_.GetNoise(fx, fy, fz) > copperThresh) {
                            id = BlockId::OreCopper;
                        }
                    }

                    chunk->set(lx, ly, lz, id);
                }
            }
        }

        // Underground mine has zero skylight; only lamps / MineShaft emit colored light.
        initChunkLight(*chunk, column, config_.waterLevel, false);
        chunk->compact();
        return chunk;
    }

    // =========================================================================
    // SURFACE-ONLY OVERWORLD (Adaptive Shell + Watertight Mountain Skirt)
    // =========================================================================
    // Fast path: entirely above highest terrain (incl. overhang margin) and water -> uniform Air
    if (chunkMinY > static_cast<i32>(column.maxPossibleSolidY) &&
        chunkMinY > config_.waterLevel) {
        return std::make_shared<const Chunk>(coord, BlockId::Air, packLight(0, 0, 0, 15));
    }

    // Fast path: entirely below the watertight mountain skirt + crust depth -> uniform Bedrock
    if (coord.y < static_cast<i32>(column.shellMinChunkY)) {
        return std::make_shared<const Chunk>(coord, BlockId::Bedrock, 0U);
    }

    bool sampleOverhang = false;
    if (chunkMaxY > config_.waterLevel + 2) {
        for (i32 lz = 0; lz < kChunkSize && !sampleOverhang; ++lz) {
            for (i32 lx = 0; lx < kChunkSize; ++lx) {
                const std::size_t colIdx = ColumnMeta::index(lx, lz);
                const f32 amp = column.overhangStrength[colIdx];
                if (amp > 0.25f) {
                    const i32 sy = static_cast<i32>(column.surfaceHeight[colIdx]);
                    const i32 reach = static_cast<i32>(std::ceil(amp)) + 1;
                    if (chunkMaxY >= sy - reach && chunkMinY <= sy + reach) {
                        sampleOverhang = true;
                        break;
                    }
                }
            }
        }
    }

    std::array<f32, kGridVol> overhangGrid{};

    if (sampleOverhang) {
        for (i32 gy = 0; gy < kGrid; ++gy) {
            const f32 wy = static_cast<f32>(chunkMinY + gy * kGridStep);
            const f32 fyOh = wy * 1.1f;
            for (i32 gz = 0; gz < kGrid; ++gz) {
                const f32 wz = static_cast<f32>(coord.z * kChunkSize + gz * kGridStep);
                for (i32 gx = 0; gx < kGrid; ++gx) {
                    const f32 wx = static_cast<f32>(coord.x * kChunkSize + gx * kGridStep);
                    const std::size_t gIdx =
                        static_cast<std::size_t>(gx + (gz + gy * kGrid) * kGrid);
                    overhangGrid[gIdx] = overhangNoise_.GetNoise(wx, fyOh, wz);
                }
            }
        }
    }

    const i32 crustDepth = std::max(config_.crustDepth, 2);
    auto chunk = std::make_shared<Chunk>(coord, BlockId::Air);

    for (i32 lx = 0; lx < kChunkSize; ++lx) {
        for (i32 lz = 0; lz < kChunkSize; ++lz) {
            const std::size_t colIdx = ColumnMeta::index(lx, lz);
            const i32 surfaceY = static_cast<i32>(column.surfaceHeight[colIdx]);
            const i32 localMinH = static_cast<i32>(column.localMinHeight[colIdx]);
            const f32 slopeVal = column.slope[colIdx];
            const f32 overhangAmp = column.overhangStrength[colIdx];
            const f32 temp = column.temperature[colIdx];
            const BiomeId biomeId = column.biome[colIdx];

            const i32 overhangReach = static_cast<i32>(std::ceil(overhangAmp)) + 1;
            // Bedrock starts crustDepth blocks below both this surface AND its 4 immediate neighbors,
            // so steep exposed cliff faces remain Stone/Snow while digging down hits Bedrock safely.
            const i32 bedrockTopY = localMinH - crustDepth;

            for (i32 ly = 0; ly < kChunkSize; ++ly) {
                const i32 wy = chunkMinY + ly;
                BlockId id = BlockId::Air;

                // Evaluate 3D overhang density only near the terrain surface band
                f32 density = static_cast<f32>(surfaceY - wy);
                if (sampleOverhang && overhangAmp > 0.25f &&
                    wy >= surfaceY - overhangReach &&
                    wy <= surfaceY + overhangReach &&
                    wy > config_.waterLevel + 2) {
                    const f32 oh = sampleTrilinear<kGrid>(overhangGrid, lx, ly, lz);
                    density += oh * overhangAmp;
                }

                const bool isGround = (density >= 0.0f);

                if (!isGround) {
                    // Overworld ocean and river surfaces are rendered by the
                    // heightmap water mesh. Never bake water into an air voxel
                    // from its altitude; underground water must arrive through
                    // a connected, explicit water source.
                } else if (wy <= bedrockTopY) {
                    id = BlockId::Bedrock;
                } else {
                    const i32 depth = surfaceY - wy;
                    if (wy > surfaceY || (depth == 0)) {
                        // Overhang rock or surface top layer
                        if (wy > surfaceY && slopeVal >= 2.0f) {
                            id = BlockId::Stone;
                        } else {
                            id = pickSurfaceBlock(wy, slopeVal, biomeId, temp);
                            const u8 subStep = (depth == 0) ? column.halfStep[colIdx] : 3U;
                            id = makeSmoothTerrain(id, subStep);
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
                        id = makeSmoothTerrain(id, 3U);
                    } else {
                        id = makeSmoothTerrain(BlockId::Stone, 3U);
                    }
                }

                chunk->set(lx, ly, lz, id);
            }
        }
    }

    initChunkLight(*chunk, column, config_.waterLevel, true);
    chunk->compact();
    return chunk;
}

} // namespace voxel
