#version 460 core

in vec3 v_RelPos;
in vec3 v_RadialDir;
in vec3 v_Normal;
in float v_PaintDirt;
in float v_ElevOrDepth;
in vec2 v_Climate;

uniform vec3 u_CameraRelPos;
uniform vec3 u_SunDir;
uniform int u_IsWaterPass;
uniform int u_Wireframe;
uniform int u_HasDemTex;
uniform float u_AltitudeKm;
uniform float u_DemMinElev;
uniform float u_DemMaxElev;
uniform sampler2D u_DemTex;
uniform int u_HasHiDemTex;
uniform vec4 u_HiDemBounds; // (lonMinRad, latMinRad, lonMaxRad, latMaxRad)
uniform sampler2D u_HiDemTex;
uniform int u_PatchActive;
uniform vec3 u_PatchCenterRel;
uniform float u_CoreHideRadius;

out vec4 FragColor;

const float PI = 3.14159265359;

float hash31(vec3 p) {
    p = fract(p * 0.1031);
    p += dot(p, p.yzx + 33.33);
    return fract((p.x + p.y) * p.z);
}

float earthNoise3(vec3 p) {
    vec3 i = floor(p);
    vec3 f = fract(p);
    f = f * f * (3.0 - 2.0 * f);
    float n000 = hash31(i + vec3(0, 0, 0));
    float n100 = hash31(i + vec3(1, 0, 0));
    float n010 = hash31(i + vec3(0, 1, 0));
    float n110 = hash31(i + vec3(1, 1, 0));
    float n001 = hash31(i + vec3(0, 0, 1));
    float n101 = hash31(i + vec3(1, 0, 1));
    float n011 = hash31(i + vec3(0, 1, 1));
    float n111 = hash31(i + vec3(1, 1, 1));
    float nx00 = mix(n000, n100, f.x);
    float nx10 = mix(n010, n110, f.x);
    float nx01 = mix(n001, n101, f.x);
    float nx11 = mix(n011, n111, f.x);
    return mix(mix(nx00, nx10, f.y), mix(nx01, nx11, f.y), f.z);
}

float fbm3(vec3 p) {
    float v = 0.0;
    float a = 0.5;
    for (int i = 0; i < 4; ++i) {
        v += a * (earthNoise3(p) - 0.5);
        p *= 2.13;
        a *= 0.5;
    }
    return v;
}

float sampleDemMeters(vec2 uv) {
    float n = textureLod(u_DemTex, uv, 0.0).r;
    return mix(u_DemMinElev, u_DemMaxElev, n);
}

// Match EarthDemLoader.cpp iconic peak refinement so Mt. Fuji & Everest appear crisply from space!
float applyPeakRefinementGpu(float baseElev, float latRad, float lonRad) {
    const float kDeg = PI / 180.0;
    const float kR = 6371000.0;
    // Mt. Fuji (35.3606N, 138.7274E)
    float dLatF = (latRad - 35.3606 * kDeg) * kR;
    float dLonF = (lonRad - 138.7274 * kDeg) * kR * cos(35.3606 * kDeg);
    float dFuji = sqrt(dLatF * dLatF + dLonF * dLonF);
    if (dFuji < 22000.0) {
        float cone = 3776.0 * pow(max(0.0, 1.0 - dFuji / 19500.0), 1.65);
        if (dFuji < 700.0) {
            float cT = 1.0 - dFuji / 700.0;
            cone -= 185.0 * cT * cT;
        }
        float blend = clamp(1.0 - dFuji / 22000.0, 0.0, 1.0);
        baseElev = max(baseElev, cone * (0.25 + 0.75 * blend));
    }
    // Mt. Everest (27.9881N, 86.9250E)
    float dLatE = (latRad - 27.9881 * kDeg) * kR;
    float dLonE = (lonRad - 86.9250 * kDeg) * kR * cos(27.9881 * kDeg);
    float dEverest = sqrt(dLatE * dLatE + dLonE * dLonE);
    if (dEverest < 16000.0) {
        float eT = max(0.0, 1.0 - dEverest / 16000.0);
        baseElev = max(baseElev, 6400.0 + 2449.0 * pow(eT, 1.5));
    }
    return baseElev;
}

// Samples combined base DEM + real 460m/px ETOPO 2022 15s tile (with smooth 0.35 deg border feather)
float sampleCombinedElev(float latRad, float lonRad, out bool usedHiRes) {
    float uBase = (lonRad + PI) / (2.0 * PI);
    float vBase = clamp((0.5 * PI - latRad) / PI, 0.0, 1.0);
    float baseE = applyPeakRefinementGpu(sampleDemMeters(vec2(uBase, vBase)), latRad, lonRad);
    usedHiRes = false;

    if (u_HasHiDemTex != 0) {
        vec2 span = u_HiDemBounds.zw - u_HiDemBounds.xy;
        vec2 uvHi = vec2(
            (lonRad - u_HiDemBounds.x) / span.x,
            (u_HiDemBounds.w - latRad) / span.y
        );
        if (uvHi.x >= 0.0 && uvHi.x <= 1.0 && uvHi.y >= 0.0 && uvHi.y <= 1.0) {
            float hiN = textureLod(u_HiDemTex, uvHi, 0.0).r;
            float hiE = mix(u_DemMinElev, u_DemMaxElev, hiN);
            float edge = min(min(uvHi.x, 1.0 - uvHi.x), min(uvHi.y, 1.0 - uvHi.y));
            float blend = smoothstep(0.0, 0.025, edge);
            usedHiRes = (blend > 0.5);
            return mix(baseE, hiE, blend);
        }
    }
    return baseE;
}

vec2 dirToEquirectUv(vec3 radialN, out float latRad, out float lonRad) {
    latRad = asin(clamp(radialN.y, -1.0, 1.0));
    // Matches PlanetFrame.cpp right-handed Y-up globe (+Y = North, +X = 0E, -Z = +90E)
    lonRad = atan(-radialN.z, radialN.x);
    float u = (lonRad + PI) / (2.0 * PI);
    float v = clamp((0.5 * PI - latRad) / PI, 0.0, 1.0);
    return vec2(u, v);
}

vec3 oceanAlbedo(float elevMeters, float absLatNorm, float detail) {
    float depth = max(0.0, -elevMeters);
    vec3 surfTurq = vec3(0.11, 0.52, 0.67);   // Shallow reef / coastal shelf (0..120m)
    vec3 shelfBlue = vec3(0.06, 0.31, 0.56);  // Continental shelf (120..1200m)
    vec3 midOcean = vec3(0.03, 0.17, 0.40);   // Deep ocean basin (1200..4500m)
    vec3 trench = vec3(0.012, 0.075, 0.22);   // Abyssal plains & Mariana trench (>4500m)

    vec3 col = mix(surfTurq, shelfBlue, smoothstep(0.0, 200.0, depth));
    col = mix(col, midOcean, smoothstep(180.0, 2600.0, depth));
    col = mix(col, trench, smoothstep(2800.0, 7500.0, depth));
    col *= (1.0 + detail * 0.06);

    // Arctic / Antarctic pack ice (high latitude only, NOT Siberia!)
    float seaIce = smoothstep(0.87, 0.94, absLatNorm + detail * 0.04);
    col = mix(col, vec3(0.76, 0.84, 0.91), seaIce * 0.82);
    return col;
}

vec3 earthLandAlbedo(float elevMeters, float latRad, float lonRad, vec3 dir) {
    float absLatDeg = abs(degrees(latRad));
    float absLatNorm = absLatDeg / 90.0;
    float detail = fbm3(dir * 16.0);
    float micro = fbm3(dir * 64.0) * 0.5;
    float closeMix = clamp(1.0 - u_AltitudeKm / 120.0, 0.0, 1.0);
    float microBoost = mix(0.25, 1.0, closeMix) * (earthNoise3(dir * 260.0) - 0.5) * 0.08;

    // Physical latitude temperature + elevation lapse rate
    float temp = clamp(1.0 - pow(absLatNorm, 1.35) * 0.98 - max(0.0, elevMeters) / 9500.0, 0.0, 1.0);

    // Realistic global climate belts (equatorial rainforest, subtropical deserts, temperate, boreal)
    float lonDeg = degrees(lonRad);
    float moist = 0.56 + 0.28 * cos(absLatNorm * PI * 2.5) + detail * 0.35;

    // Major real-world arid regions boost (Sahara/Arabia, Outback, Gobi/Taklamakan, SW US)
    float sahara = exp(-pow((degrees(latRad) - 22.0) / 11.0, 2.0)) *
                   smoothstep(-18.0, 2.0, lonDeg) * smoothstep(66.0, 42.0, lonDeg);
    float gobi = exp(-pow((degrees(latRad) - 41.0) / 7.5, 2.0)) *
                 smoothstep(74.0, 86.0, lonDeg) * smoothstep(116.0, 102.0, lonDeg);
    float outback = exp(-pow((degrees(latRad) + 25.0) / 8.5, 2.0)) *
                    smoothstep(114.0, 124.0, lonDeg) * smoothstep(144.0, 134.0, lonDeg);
    moist = clamp(moist - sahara * 0.58 - gobi * 0.48 - outback * 0.50, 0.0, 1.0);

    vec3 sand    = vec3(0.71, 0.63, 0.44);
    vec3 desert  = vec3(0.70, 0.58, 0.39);
    vec3 steppe  = vec3(0.50, 0.50, 0.30);
    vec3 savanna = vec3(0.42, 0.48, 0.22);
    vec3 grass   = vec3(0.22, 0.42, 0.18);
    vec3 jungle  = vec3(0.08, 0.26, 0.11);
    vec3 taiga   = vec3(0.14, 0.24, 0.15);
    vec3 tundra  = vec3(0.36, 0.36, 0.29);
    vec3 rock    = vec3(0.39, 0.35, 0.31);
    vec3 snow    = vec3(0.86, 0.90, 0.94);

    vec3 dryCol = mix(tundra, desert, smoothstep(0.30, 0.68, temp));
    vec3 midCol = mix(taiga, savanna, smoothstep(0.28, 0.65, temp));
    vec3 wetCol = mix(taiga, jungle, smoothstep(0.32, 0.72, temp));

    vec3 col = mix(dryCol, midCol, smoothstep(0.16, 0.44, moist));
    col = mix(col, wetCol, smoothstep(0.48, 0.76, moist));
    col = mix(col, grass, 0.28 * smoothstep(0.32, 0.65, moist) * smoothstep(0.32, 0.72, temp));

    // Steppe / dry highlands (Tibetan Plateau, Iran, Rockies, Andes foothills)
    col = mix(col, steppe, smoothstep(900.0, 2600.0, elevMeters) * 0.38);

    // Subtle sandy coast & lowlands
    col = mix(sand, col, smoothstep(0.0, 28.0, elevMeters));

    // Alpine rock for high peaks
    col = mix(col, rock, smoothstep(1800.0, 4200.0, elevMeters) * 0.88);

    // Elevation-driven snowline (high in Himalayas/Andes, iconic snow cap on Mt. Fuji >2,650m)
    float snowLine = mix(5100.0, 650.0, smoothstep(32.0, 74.0, absLatDeg));
    float fujiDist = length(vec2((degrees(latRad) - 35.3606) * 111.2, (lonDeg - 138.7274) * 90.6));
    if (fujiDist < 22.0) {
        snowLine = mix(2750.0, snowLine, smoothstep(10.0, 22.0, fujiDist));
    }
    float mountainSnow = smoothstep(snowLine - 400.0, snowLine + 650.0, elevMeters);

    // True polar ice sheets: Antarctica (south of 66S) and Greenland ice dome
    float antarctica = smoothstep(64.0, 71.0, -degrees(latRad));
    float greenland = smoothstep(59.0, 66.0, degrees(latRad)) *
                      smoothstep(-58.0, -48.0, lonDeg) * smoothstep(-16.0, -26.0, lonDeg) *
                      smoothstep(300.0, 1200.0, elevMeters);
    float polarSnow = max(antarctica, greenland);

    col = mix(col, snow, clamp(max(mountainSnow, polarSnow), 0.0, 1.0));
    col *= (1.0 + detail * 0.14 + micro * 0.10 + microBoost);
    return clamp(col, 0.0, 1.0);
}

void main() {
    if (u_Wireframe != 0) {
        FragColor = (u_IsWaterPass != 0)
            ? vec4(0.30, 0.72, 1.00, 0.65)
            : vec4(0.86, 0.96, 0.82, 0.95);
        return;
    }

    if (u_PatchActive != 0 && u_CoreHideRadius > 1.0) {
        float dCore = length(v_RelPos - u_PatchCenterRel);
        if (dCore < u_CoreHideRadius) {
            discard; // Real 3D Surface Nets voxel core completely replaces CubeSphere here
        }
    }

    vec3 radialN = normalize(v_RadialDir);
    vec3 L = normalize(u_SunDir);
    vec3 V = normalize(u_CameraRelPos - v_RelPos);
    float camDist = length(u_CameraRelPos - v_RelPos);

    float latRad = 0.0;
    float lonRad = 0.0;
    vec2 uv = dirToEquirectUv(radialN, latRad, lonRad);
    float absLatNorm = abs(latRad) / (0.5 * PI);

    // Use full 3600x1800 16-bit Real-Earth DEM texture per pixel for razor-sharp coastlines & ridges!
    float elevMeters = v_ElevOrDepth;
    vec3 N = normalize(v_Normal);
    bool isWater = (u_IsWaterPass != 0);

    if (u_HasDemTex != 0) {
        bool usedHi = false;
        elevMeters = sampleCombinedElev(latRad, lonRad, usedHi);

        // Compute per-pixel central-difference relief normal (24x sharper 460m step inside ETOPO 2022 15s tile!)
        float cosLat = max(0.20, cos(latRad));
        float dLatStep = usedHi ? (15.0 * PI / 180.0 / 3600.0) : (PI / 1800.0);
        float dLonStep = (usedHi ? (15.0 * PI / 180.0 / 3600.0) : (2.0 * PI / 3600.0)) / cosLat;

        bool dummy = false;
        float eE = sampleCombinedElev(latRad, lonRad + dLonStep, dummy);
        float eW = sampleCombinedElev(latRad, lonRad - dLonStep, dummy);
        float eN = sampleCombinedElev(min(latRad + dLatStep, 0.499 * PI), lonRad, dummy);
        float eS = sampleCombinedElev(max(latRad - dLatStep, -0.499 * PI), lonRad, dummy);

        // Local East / North tangent frame matching right-handed Y-up Earth
        vec3 refUp = vec3(0.0, 1.0, 0.0);
        vec3 tangentE = cross(refUp, radialN);
        float eLen = length(tangentE);
        tangentE = (eLen > 1e-4) ? (tangentE / eLen) : vec3(0.0, 0.0, -1.0);
        vec3 tangentN = normalize(cross(radialN, tangentE));

        // Physical texel spacing: ~463 m in 15s tile, ~11,120 m in base DEM
        float dxM = (usedHi ? 463.0 : 11120.0) * 2.0;
        float reliefGain = (elevMeters < 0.0)
            ? (usedHi ? 1.8 : 2.2)
            : (usedHi ? mix(2.4, 5.5, clamp(u_AltitudeKm / 400.0, 0.0, 1.0))
                      : mix(4.0, 11.0, clamp(u_AltitudeKm / 2000.0, 0.0, 1.0)));
        float dHdx = (eE - eW) * reliefGain / dxM;
        float dHdy = (eN - eS) * reliefGain / dxM;
        N = normalize(radialN - tangentE * dHdx - tangentN * dHdy);
    }

    float dayRaw = dot(radialN, L);
    float dayTerm = smoothstep(-0.18, 0.22, dayRaw);
    float ndl = max(dot(N, L), 0.0);
    float diffuse = mix(0.07, 1.0, ndl * smoothstep(-0.24, 0.14, dayRaw));

    float ndv = clamp(dot(radialN, V), 0.0, 1.0);
    // Planetary Fresnel limb glow ONLY in space orbit (> 120 km) so ground views never turn bright blue!
    float orbitMix = smoothstep(40.0, 420.0, u_AltitudeKm);
    float fresnel = pow(1.0 - ndv, 4.8) * orbitMix;
    vec3 atmosColor = vec3(0.32, 0.62, 1.0);

    float oceanDetail = fbm3(radialN * 24.0);
    vec3 oceanCol = oceanAlbedo(elevMeters, absLatNorm, oceanDetail);
    vec3 landCol = earthLandAlbedo(elevMeters, latRad, lonRad, radialN);

    if (u_HasDemTex != 0) {
        // Antialiased razor-sharp coastline directly from 3600x1800 DEM (ZERO z-fighting!)
        float coastWidth = mix(8.0, 32.0, clamp(u_AltitudeKm / 8000.0, 0.0, 1.0));
        float landMask = smoothstep(-coastWidth, coastWidth, elevMeters);
        vec3 albedo = mix(oceanCol, landCol, landMask);

        vec3 H = normalize(L + V);
        float seaIce = smoothstep(0.87, 0.94, absLatNorm + oceanDetail * 0.04);
        float specMask = (1.0 - landMask) * (1.0 - seaIce);
        float spec = pow(max(dot(radialN, H), 0.0), 72.0) * dayTerm * specMask * 0.42;

        vec3 lit = albedo * (diffuse * 0.96 + 0.06) + vec3(0.95, 0.98, 1.0) * spec;
        lit = mix(lit, atmosColor * mix(0.06, 1.08, dayTerm), fresnel * 0.72);
        // Subtle distance-based aerial perspective near ground (NOT grazing-angle blue lake!)
        float groundFog = (1.0 - orbitMix) * smoothstep(2800.0, 68000.0, camDist) * 0.62;
        lit = mix(lit, vec3(0.42, 0.64, 0.88) * dayTerm, groundFog);
        FragColor = vec4(lit, 1.0);
        return;
    }

    // Fallback path when no DEM texture is loaded (pure procedural sphere)
    if (isWater) {
        vec3 H = normalize(L + V);
        float spec = pow(max(dot(radialN, H), 0.0), 64.0) * dayTerm * 0.42;
        vec3 lit = oceanCol * (diffuse * 0.96 + 0.06) + vec3(0.95, 0.98, 1.0) * spec;
        lit = mix(lit, atmosColor * mix(0.06, 1.08, dayTerm), fresnel * 0.70);
        FragColor = vec4(lit, 0.96);
        return;
    }
    vec3 lit = landCol * (diffuse * 0.96 + 0.06);
    lit = mix(lit, atmosColor * mix(0.06, 1.08, dayTerm), fresnel * 0.55);
    FragColor = vec4(lit, 1.0);
}
