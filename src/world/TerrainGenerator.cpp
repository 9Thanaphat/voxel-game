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

[[nodiscard]] constexpr f32 smoothstepF(f32 edge0, f32 edge1, f32 x) noexcept {
    if (edge1 <= edge0) {
        return (x >= edge1) ? 1.0f : 0.0f;
    }
    const f32 t = std::clamp((x - edge0) / (edge1 - edge0), 0.0f, 1.0f);
    return t * t * (3.0f - 2.0f * t);
}

[[nodiscard]] BiomeId classifyWhittakerBiome(
    f32 height,
    f32 waterLevelF,
    f32 snowLevelF,
    f32 tempEff,
    f32 moistEff) noexcept {
    if (height < waterLevelF - 0.8f) {
        return BiomeId::Ocean;
    }
    if (height <= waterLevelF + 2.0f) {
        return BiomeId::Beach;
    }
    const f32 treelineY = snowLevelF - 14.0f - tempEff * 18.0f;
    if (height >= treelineY) {
        return BiomeId::Alpine;
    }
    // Lowland saturated wetlands
    if (height <= waterLevelF + 5.2f && tempEff >= -0.10f && moistEff >= 0.66f) {
        return BiomeId::Swamp;
    }
    // Cold biomes
    if (tempEff < -0.32f && moistEff < 0.48f) {
        return BiomeId::SnowyTundra;
    }
    if (tempEff < -0.22f) {
        return BiomeId::Taiga;
    }
    // Warm / Arid biomes
    if (tempEff > 0.30f && moistEff < 0.24f) {
        return BiomeId::Desert;
    }
    if (tempEff > 0.34f && moistEff < 0.56f) {
        return BiomeId::Savanna;
    }
    // Temperate moisture spectrum
    if (moistEff >= 0.72f && tempEff >= -0.18f && tempEff <= 0.28f) {
        return BiomeId::RedwoodForest;
    }
    if (moistEff < 0.46f) {
        return BiomeId::Plains;
    }
    if (tempEff <= 0.10f && moistEff >= 0.63f) {
        return BiomeId::AutumnForest;
    }
    if (tempEff <= 0.14f) {
        return BiomeId::BirchGrove;
    }
    return BiomeId::Forest;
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

const char* biomeName(BiomeId id) noexcept {
    switch (id) {
        case BiomeId::Ocean:         return "Ocean";
        case BiomeId::Beach:         return "Beach";
        case BiomeId::Plains:        return "Plains";
        case BiomeId::Forest:        return "Forest";
        case BiomeId::Desert:        return "Desert";
        case BiomeId::Taiga:         return "Taiga";
        case BiomeId::Alpine:        return "Alpine";
        case BiomeId::Swamp:         return "Swamp";
        case BiomeId::SnowyTundra:   return "Snowy Tundra";
        case BiomeId::BirchGrove:    return "Birch Grove";
        case BiomeId::AutumnForest:  return "Autumn Forest";
        case BiomeId::RedwoodForest: return "Redwood Forest";
        case BiomeId::Savanna:       return "Savanna";
    }
    return "Plains";
}

TerrainGenerator::TerrainGenerator(const TerrainConfig& config)
    : config_(config) {
    const f32 safeBiomeScale = std::max(0.4f, config_.biomeScale);
    const f32 climateScaleInv = 1.0f / safeBiomeScale;

    warpNoise_.SetSeed(config_.seed + 17);
    warpNoise_.SetDomainWarpType(FastNoiseLite::DomainWarpType_OpenSimplex2);
    warpNoise_.SetDomainWarpAmp(config_.warpAmp);
    warpNoise_.SetFrequency(0.0028f);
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
    erosionNoise_.SetFrequency(0.0022f);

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
    riverNoise_.SetFrequency(0.0018f);

    // Continental-scale climate fields (1,500m - 3,000m per climate zone)
    temperatureNoise_.SetSeed(config_.seed + 3313);
    temperatureNoise_.SetNoiseType(FastNoiseLite::NoiseType_OpenSimplex2);
    temperatureNoise_.SetFractalType(FastNoiseLite::FractalType_FBm);
    temperatureNoise_.SetFractalOctaves(3);
    temperatureNoise_.SetFrequency(0.00034f * climateScaleInv);

    moistureNoise_.SetSeed(config_.seed + 3797);
    moistureNoise_.SetNoiseType(FastNoiseLite::NoiseType_OpenSimplex2);
    moistureNoise_.SetFractalType(FastNoiseLite::FractalType_FBm);
    moistureNoise_.SetFractalOctaves(3);
    moistureNoise_.SetFrequency(0.00038f * climateScaleInv);

    foothillNoise_.SetSeed(config_.seed + 3911);
    foothillNoise_.SetNoiseType(FastNoiseLite::NoiseType_OpenSimplex2);
    foothillNoise_.SetFractalType(FastNoiseLite::FractalType_FBm);
    foothillNoise_.SetFractalOctaves(3);
    foothillNoise_.SetFrequency(0.0075f);

    duneNoise_.SetSeed(config_.seed + 4021);
    duneNoise_.SetNoiseType(FastNoiseLite::NoiseType_OpenSimplex2);
    duneNoise_.SetFractalType(FastNoiseLite::FractalType_Ridged);
    duneNoise_.SetFractalOctaves(2);
    duneNoise_.SetFrequency(0.022f);

    detailNoise_.SetSeed(config_.seed + 4099);
    detailNoise_.SetNoiseType(FastNoiseLite::NoiseType_OpenSimplex2);
    detailNoise_.SetFrequency(0.024f);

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

    // Geological ore field: regional province + 2 intersecting 3D dipping vein ribbon planes
    oreProvinceNoise_.SetSeed(config_.seed + 9137);
    oreProvinceNoise_.SetNoiseType(FastNoiseLite::NoiseType_OpenSimplex2);
    oreProvinceNoise_.SetFractalType(FastNoiseLite::FractalType_FBm);
    oreProvinceNoise_.SetFractalOctaves(2);
    oreProvinceNoise_.SetFrequency(0.0022f);

    oreVeinANoise_.SetSeed(config_.seed + 9283);
    oreVeinANoise_.SetNoiseType(FastNoiseLite::NoiseType_OpenSimplex2);
    oreVeinANoise_.SetFrequency(0.055f);

    oreVeinBNoise_.SetSeed(config_.seed + 9419);
    oreVeinBNoise_.SetNoiseType(FastNoiseLite::NoiseType_OpenSimplex2);
    oreVeinBNoise_.SetFrequency(0.048f);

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
        return SurfaceSample{config_.flatHeight, 0.5f, 0.0f, 0.0f, 0.5f, BiomeId::Plains};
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
    const f32 tempRaw = temperatureNoise_.GetNoise(warpedX, warpedZ);
    const f32 moistRaw = moistureNoise_.GetNoise(warpedX, warpedZ) * 0.5f + 0.5f;
    const f32 foothill = foothillNoise_.GetNoise(warpedX, warpedZ);
    const f32 detail = detailNoise_.GetNoise(wx, wz);

    const f32 baseContHeight = evalSpline(kContinentalSpline, cont);
    const f32 mountainAmp = evalSpline(kErosionAmpSpline, eros) * config_.mountainScale;
    const f32 ridgeFactor = evalSpline(kPeakRidgeSpline, pvRaw);

    // Suppress mountain amplification smoothly out in deep oceans/coastlines
    const f32 landWeight = std::clamp((cont + 0.16f) / 0.28f, 0.0f, 1.0f);
    // Rolling foothills bridge between flat plains and rugged alpine peaks
    const f32 foothillMask = smoothstepF(-0.35f, 0.05f, -eros) * (1.0f - smoothstepF(0.28f, 0.72f, -eros)) * landWeight;
    const f32 foothillLift = (foothill * 0.5f + 0.5f) * 14.0f * foothillMask;
    // Gentle colony basin flattening in high-erosion inland plains
    const f32 basinFlat = std::clamp((eros - 0.25f) / 0.45f, 0.0f, 1.0f) * landWeight;
    const f32 detailAmp = lerpF(2.2f, 0.55f, basinFlat);
    f32 height = baseContHeight + foothillLift + ridgeFactor * mountainAmp * landWeight + detail * detailAmp;
    if (basinFlat > 0.01f) {
        const f32 basinTarget = std::max(baseContHeight * 0.85f + 4.0f, static_cast<f32>(config_.waterLevel + 4));
        height = lerpF(height, basinTarget, basinFlat * 0.55f);
    }

    // 2-tier river valley: inner carved channel + outer floodplain terrace + riparian moisture boost
    // Extend carve well past the coastline (-0.28) so rivers cut cleanly through beaches into the ocean!
    f32 riverMoistBoost = 0.0f;
    if (cont > -0.28f) {
        const f32 riverDist = std::abs(riverRaw);
        constexpr f32 kRiverInner = 0.055f;
        constexpr f32 kRiverOuter = 0.145f;
        if (riverDist < kRiverOuter) {
            const f32 outerT = 1.0f - (riverDist / kRiverOuter);
            riverMoistBoost = outerT * outerT * 0.34f;
            const f32 terraceY = static_cast<f32>(config_.waterLevel) + 2.2f;
            if (height > terraceY) {
                height = lerpF(height, terraceY, outerT * outerT * 0.42f);
            }
        }
        if (riverDist < kRiverInner) {
            const f32 t = 1.0f - (riverDist / kRiverInner);
            const f32 riverCarve = t * t;
            const f32 riverBed = static_cast<f32>(config_.waterLevel - 4);
            const f32 carveBlend = std::clamp(riverCarve * 0.92f, 0.0f, 0.92f);
            height = height * (1.0f - carveBlend) + riverBed * carveBlend;
        }
    }

    const i32 minAllowedY = config_.minChunkY * kChunkSize + 12;
    const i32 maxAllowedY = (config_.maxChunkY + 1) * kChunkSize - 12;
    height = std::clamp(height, static_cast<f32>(minAllowedY), static_cast<f32>(maxAllowedY));

    // Physical climate coupling: Elevation Lapse Rate + Coastal & Riparian Moisture
    const f32 waterLevelF = static_cast<f32>(config_.waterLevel);
    const f32 lapse = std::max(0.0f, height - waterLevelF - 14.0f) / 115.0f;
    const f32 tempEff = std::clamp(tempRaw + config_.temperatureBias - lapse, -1.0f, 1.0f);

    const f32 coastBoost = (1.0f - smoothstepF(-0.08f, 0.34f, cont)) * 0.22f * landWeight;
    const f32 peakDry = smoothstepF(48.0f, 95.0f, height - waterLevelF) * 0.18f;
    const f32 moistEff = std::clamp(moistRaw + config_.moistureBias + coastBoost + riverMoistBoost - peakDry, 0.0f, 1.0f);

    const BiomeId biome = classifyWhittakerBiome(height, waterLevelF, static_cast<f32>(config_.snowLevel), tempEff, moistEff);

    // Smooth biome micro-topography (zero hard steps at biome borders)
    const f32 desertWeight = smoothstepF(0.24f, 0.40f, tempEff) * (1.0f - smoothstepF(0.18f, 0.30f, moistEff)) * landWeight;
    if (desertWeight > 0.01f) {
        const f32 dune = duneNoise_.GetNoise(wx * 0.85f + wz * 0.35f, wz * 0.65f);
        height += (dune * 0.5f + 0.5f) * 3.8f * desertWeight;
    }
    const f32 swampWeight = smoothstepF(0.60f, 0.72f, moistEff) * (1.0f - smoothstepF(3.5f, 7.5f, height - waterLevelF)) * landWeight;
    if (swampWeight > 0.01f) {
        const f32 hummock = detail * 1.4f;
        height = lerpF(height, waterLevelF + 0.9f + hummock, swampWeight * 0.48f);
    }
    height = std::clamp(height, static_cast<f32>(minAllowedY), static_cast<f32>(maxAllowedY));

    // Only steep/rugged mountain regions get subtle cliff overhangs
    const f32 rugFactor = std::clamp((-eros + 0.1f) * 1.1f, 0.0f, 1.0f) * landWeight;
    const f32 overhangStrength = rugFactor * kMaxOverhangBlocks * config_.overhangScale;

    return SurfaceSample{height, eros, overhangStrength, tempEff, moistEff, biome};
}

OreSample TerrainGenerator::sampleOreVein(
    f32 wx,
    f32 wy,
    f32 wz,
    f32 surfaceY,
    BiomeId biome) const noexcept {
    if (config_.preset == TerrainPreset::Superflat || config_.oreRichness <= 0.01f) {
        return OreSample{};
    }
    const f32 depth = surfaceY - wy;
    if (depth < -1.0f) {
        return OreSample{};
    }
    const f32 waterLevelF = static_cast<f32>(config_.waterLevel);
    const f32 rich = std::clamp(config_.oreRichness, 0.25f, 2.5f);

    // 1. Alluvial Tin deposits along beaches, riverbanks & coastal Redwood edges (shallow!)
    if (depth >= -0.5f && depth <= 9.0f && wy >= waterLevelF - 1.5f && wy <= waterLevelF + 5.5f &&
        (biome == BiomeId::Beach || biome == BiomeId::RedwoodForest || biome == BiomeId::Plains)) {
        const f32 placer = oreVeinANoise_.GetNoise(wx * 0.85f, wy * 1.2f, wz * 0.85f);
        if (placer > 0.68f - 0.06f * (rich - 1.0f)) {
            return OreSample{ResourceId::TinOre, std::clamp((placer - 0.62f) * 2.8f, 0.15f, 1.0f)};
        }
    }

    // 2. Bog Iron shallow nodules inside Swamps
    if (biome == BiomeId::Swamp && depth >= 0.0f && depth <= 9.0f) {
        const f32 bog = oreVeinBNoise_.GetNoise(wx * 0.9f, wy * 1.1f, wz * 0.9f);
        if (bog > 0.64f - 0.06f * (rich - 1.0f)) {
            return OreSample{ResourceId::IronOre, std::clamp((bog - 0.58f) * 2.6f, 0.2f, 1.0f)};
        }
    }

    // 3. Regional Ore Province + 3D Dipping Ribbon Vein (continuous strata you can follow into mountains!)
    const f32 prov = oreProvinceNoise_.GetNoise(wx, wz); // [-1..1] ~450m geological zones
    const f32 dipY = wy + 0.36f * wx - 0.25f * wz;
    const f32 vA = std::abs(oreVeinANoise_.GetNoise(wx, dipY, wz));
    const f32 vB = std::abs(oreVeinBNoise_.GetNoise(wx, wy * 1.35f, wz));
    const f32 width = 0.125f * std::sqrt(rich);
    if (vA > width || vB > width * 1.18f) {
        return OreSample{};
    }
    const f32 coreIntensity = std::clamp(1.0f - (vA + vB) / (width * 2.2f), 0.1f, 1.0f);

    // Biome + altitude + depth stratification
    if ((biome == BiomeId::Alpine || biome == BiomeId::SnowyTundra) && wy >= waterLevelF + 42.0f && depth >= 1.5f) {
        return OreSample{ResourceId::SilverOre, coreIntensity};
    }
    if ((biome == BiomeId::Desert || biome == BiomeId::Savanna) && depth >= 2.0f && prov > -0.15f) {
        return OreSample{ResourceId::GoldOre, coreIntensity};
    }
    if (depth >= 12.0f && prov > 0.35f) {
        return OreSample{ResourceId::GoldOre, coreIntensity};
    }
    if (depth >= 6.5f && (prov > 0.02f || biome == BiomeId::Taiga || biome == BiomeId::Alpine)) {
        return OreSample{ResourceId::IronOre, coreIntensity};
    }
    if (depth >= 1.0f && (biome == BiomeId::Forest || biome == BiomeId::BirchGrove ||
                          biome == BiomeId::AutumnForest || biome == BiomeId::RedwoodForest ||
                          biome == BiomeId::Swamp)) {
        return OreSample{(prov < -0.10f) ? ResourceId::Coal : ResourceId::CopperOre, coreIntensity};
    }
    if (depth >= 1.5f) {
        return OreSample{(prov < 0.0f) ? ResourceId::Coal : ResourceId::CopperOre, coreIntensity};
    }
    return OreSample{};
}

void TerrainGenerator::findStarterSpawnXZ(i32& outX, i32& outZ) const noexcept {
    outX = 8;
    outZ = -8;
    if (config_.preset == TerrainPreset::Superflat) {
        return;
    }
    // Spiral outward up to ~2048m to guarantee a warm, flat, build-friendly starting valley
    constexpr i32 kStep = 64;
    constexpr i32 kMaxRadius = 32;
    for (i32 r = 0; r <= kMaxRadius; ++r) {
        for (i32 oz = -r; oz <= r; ++oz) {
            for (i32 ox = -r; ox <= r; ++ox) {
                if (r > 0 && std::abs(ox) != r && std::abs(oz) != r) {
                    continue;
                }
                const i32 wx = ox * kStep + 8;
                const i32 wz = oz * kStep - 8;
                const SurfaceSample s = sampleSurface(static_cast<f32>(wx), static_cast<f32>(wz));
                const bool friendlyBiome =
                    (s.biome == BiomeId::Plains ||
                     s.biome == BiomeId::Forest ||
                     s.biome == BiomeId::BirchGrove ||
                     s.biome == BiomeId::AutumnForest);
                if (!friendlyBiome || s.baseHeight < static_cast<f32>(config_.waterLevel + 3) ||
                    s.baseHeight > static_cast<f32>(config_.waterLevel + 24)) {
                    continue;
                }
                // Check local slope is reasonably flat for base building
                const f32 hE = sampleSurface(static_cast<f32>(wx + 12), static_cast<f32>(wz)).baseHeight;
                const f32 hN = sampleSurface(static_cast<f32>(wx), static_cast<f32>(wz + 12)).baseHeight;
                if (std::abs(hE - s.baseHeight) < 4.5f && std::abs(hN - s.baseHeight) < 4.5f) {
                    outX = wx;
                    outZ = wz;
                    return;
                }
            }
        }
    }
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
        meta->moisture.fill(0.5f);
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
        meta->moisture.fill(0.4f);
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

    // Build an 18x18 padded grid directly from the unified sampleSurface() evaluator
    // so Heightmap, ColumnMeta, Trees, Voxel chunks, and Maps match 100% identically.
    constexpr i32 kPadSize = kChunkSize + 2;
    std::array<SurfaceSample, static_cast<std::size_t>(kPadSize * kPadSize)> padded{};

    for (i32 pz = 0; pz < kPadSize; ++pz) {
        const i32 lz = pz - 1;
        const f32 wz = static_cast<f32>(coord.z * kChunkSize + lz);
        for (i32 px = 0; px < kPadSize; ++px) {
            const i32 lx = px - 1;
            const f32 wx = static_cast<f32>(coord.x * kChunkSize + lx);
            padded[static_cast<std::size_t>(px + pz * kPadSize)] = sampleSurface(wx, wz);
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
            meta->moisture[idx] = s.moisture;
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
        const i32 wx = coord.x * kChunkSize + lx;
        for (i32 lz = 0; lz < kChunkSize; ++lz) {
            const i32 wz = coord.z * kChunkSize + lz;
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

                // Evaluate 3D overhang density only on steep rocky cliffs (never carve holes or floating shelves into grassy hills!)
                f32 density = static_cast<f32>(surfaceY - wy);
                if (sampleOverhang && slopeVal >= 2.2f && overhangAmp > 0.35f &&
                    wy >= surfaceY - overhangReach &&
                    wy <= surfaceY + overhangReach &&
                    wy > config_.waterLevel + 4) {
                    const f32 oh = sampleTrilinear<kGrid>(overhangGrid, lx, ly, lz);
                    density += oh * overhangAmp;
                }

                const bool isGround = (density >= 0.0f);

                if (!isGround) {
                    if (wy <= config_.waterLevel) {
                        chunk->setWaterMass(lx, ly, lz, 255U);
                        continue;
                    }
                } else if (wy <= bedrockTopY) {
                    id = BlockId::Bedrock;
                } else {
                    const i32 depth = surfaceY - wy;
                    if (wy > surfaceY || (depth == 0)) {
                        // Overhang rock or surface top layer
                        if (wy > surfaceY && slopeVal >= 2.0f) {
                            id = BlockId::Stone;
                        } else if (wy <= config_.waterLevel + 3 && slopeVal < 1.8f &&
                                   (biomeId == BiomeId::Swamp || biomeId == BiomeId::Beach ||
                                    biomeId == BiomeId::Plains || biomeId == BiomeId::RedwoodForest) &&
                                   ((static_cast<i32>(wx) * 19 + static_cast<i32>(wz) * 37) & 31) < 10) {
                            // Visible shoreline clay patches along rivers/lakes/beaches
                            id = makeSmoothTerrain(BlockId::Clay, (depth == 0) ? column.halfStep[colIdx] : 3U);
                        } else {
                            id = pickSurfaceBlock(wy, slopeVal, biomeId, temp);
                            const u8 subStep = (depth == 0) ? column.halfStep[colIdx] : 3U;
                            id = makeSmoothTerrain(id, subStep);
                        }
                    } else if (depth <= 4 && slopeVal < 2.6f) {
                        if (wy <= config_.waterLevel + 1 || biomeId == BiomeId::Desert ||
                            biomeId == BiomeId::Beach) {
                            id = BlockId::Sand;
                        } else if (wy >= config_.snowLevel + 18) {
                            id = BlockId::Stone;
                        } else if (wy <= config_.waterLevel + 3 &&
                                   ((static_cast<i32>(wx) * 13 + static_cast<i32>(wz) * 29) & 15) < 5) {
                            id = BlockId::Clay;
                        } else {
                            id = BlockId::Dirt;
                        }
                        id = makeSmoothTerrain(id, 3U);
                    } else {
                        // Deep rock with real 3D geological dipping ore veins (Coal, Copper, Tin, Iron, Silver, Gold)
                        const OreSample ore = sampleOreVein(
                            static_cast<f32>(wx),
                            static_cast<f32>(wy),
                            static_cast<f32>(wz),
                            static_cast<f32>(surfaceY),
                            biomeId);
                        BlockId rockId = BlockId::Stone;
                        if (ore.ore == ResourceId::Coal)           rockId = BlockId::OreCoal;
                        else if (ore.ore == ResourceId::CopperOre) rockId = BlockId::OreCopper;
                        else if (ore.ore == ResourceId::TinOre)    rockId = BlockId::OreTin;
                        else if (ore.ore == ResourceId::IronOre)   rockId = BlockId::OreIron;
                        else if (ore.ore == ResourceId::SilverOre) rockId = BlockId::OreSilver;
                        else if (ore.ore == ResourceId::GoldOre)   rockId = BlockId::OreGold;
                        id = makeSmoothTerrain(rockId, 3U);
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
