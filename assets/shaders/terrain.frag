#version 460 core

in vec3 v_WorldPos;
in vec3 v_Normal;
in float v_PaintDirt;
in float v_WaterDepth;
in vec2 v_FlowVel;
in vec2 v_Climate;

uniform vec3 u_CameraPos;
uniform vec3 u_SkyColor;
uniform vec3 u_SunDir;
uniform float u_SunIntensity;
uniform float u_FogStart;
uniform float u_FogEnd;
uniform float u_WaterLevel;
uniform float u_SnowLevel;
uniform float u_TimeSec;
uniform int u_IsWaterPass;
uniform mat4 u_LightSpace;
uniform sampler2DShadow u_ShadowMap;
uniform int u_ShadowsEnabled;
uniform float u_LowPolyAmount;
uniform int u_MoistureDebug;
uniform int u_IsMinePass;
uniform int u_PointLightCount;
uniform vec4 u_PointLights[32];
uniform vec3 u_PointLightColors[32];

out vec4 o_FragColor;

const vec3 kLuma = vec3(0.2126, 0.7152, 0.0722);

vec3 acesToneMap(vec3 x) {
    const float a = 2.51;
    const float b = 0.03;
    const float c = 2.43;
    const float d = 0.59;
    const float e = 0.14;
    return clamp((x * (a * x + b)) / (x * (c * x + d) + e), 0.0, 1.0);
}

float hash21(vec2 p) {
    p = fract(p * vec2(123.34, 456.21));
    p += dot(p, p + 45.32);
    return fract(p.x * p.y);
}

float valueNoise(vec2 p) {
    vec2 i = floor(p);
    vec2 f = fract(p);
    vec2 u = f * f * (3.0 - 2.0 * f);
    float a = hash21(i);
    float b = hash21(i + vec2(1.0, 0.0));
    float c = hash21(i + vec2(0.0, 1.0));
    float d = hash21(i + vec2(1.0, 1.0));
    return mix(mix(a, b, u.x), mix(c, d, u.x), u.y);
}

float fbm2(vec2 p) {
    float v = 0.0;
    float amp = 0.55;
    for (int i = 0; i < 3; ++i) {
        v += amp * valueNoise(p);
        p *= 2.03;
        amp *= 0.45;
    }
    return v;
}

// Real CPU-coupled climate surface palette (temperature [-1..1], moisture [0..1])
// Matches TerrainGenerator Whittaker biomes 1:1 with zero shader/CPU mismatch!
vec3 sampleBiomeGrassColor(vec3 worldPos) {
    float temp = clamp(v_Climate.x, -1.0, 1.0);
    float moist = clamp(v_Climate.y, 0.0, 1.0);
    float micro = fbm2(worldPos.xz * 0.055 + vec2(3.1, 5.7));

    vec3 tundraGrass   = vec3(0.56, 0.62, 0.60);
    vec3 taigaGrass    = vec3(0.18, 0.42, 0.30);
    vec3 birchGrass    = vec3(0.32, 0.60, 0.24);
    vec3 autumnGrass   = vec3(0.46, 0.56, 0.20);
    vec3 forestGrass   = vec3(0.18, 0.49, 0.20);
    vec3 redwoodGrass  = vec3(0.15, 0.38, 0.19);
    vec3 plainsGrass   = vec3(0.36, 0.65, 0.24);
    vec3 savannaGrass  = vec3(0.68, 0.62, 0.26);
    vec3 desertSand    = vec3(0.84, 0.72, 0.46);
    vec3 swampMoss     = vec3(0.20, 0.35, 0.18);

    vec3 coldCol = mix(tundraGrass, taigaGrass, smoothstep(0.36, 0.60, moist));
    vec3 tempCol = mix(plainsGrass, forestGrass, smoothstep(0.42, 0.64, moist));
    tempCol = mix(tempCol, birchGrass, smoothstep(0.45, 0.56, moist) * (1.0 - smoothstep(0.05, 0.22, temp)));
    tempCol = mix(tempCol, autumnGrass, smoothstep(0.60, 0.72, moist) * (1.0 - smoothstep(-0.02, 0.14, temp)));
    tempCol = mix(tempCol, redwoodGrass, smoothstep(0.70, 0.84, moist));
    vec3 warmCol = mix(desertSand, savannaGrass, smoothstep(0.18, 0.32, moist));
    warmCol = mix(warmCol, plainsGrass, smoothstep(0.50, 0.68, moist));

    vec3 col = mix(coldCol, tempCol, smoothstep(-0.34, -0.14, temp));
    col = mix(col, warmCol, smoothstep(0.24, 0.42, temp));
    float swampMask = smoothstep(0.62, 0.78, moist) * (1.0 - smoothstep(u_WaterLevel + 2.0, u_WaterLevel + 7.5, worldPos.y));
    col = mix(col, swampMoss, swampMask * 0.68);
    col *= mix(0.92, 1.08, micro);
    return col;
}

float computeShadow(vec3 worldPos, vec3 normal, vec3 sunDir) {
    if (u_ShadowsEnabled == 0) {
        return 1.0;
    }

    vec4 lightClip = u_LightSpace * vec4(worldPos + normal * 0.08, 1.0);
    vec3 proj = lightClip.xyz / lightClip.w;
    proj = proj * 0.5 + 0.5;

    if (proj.z > 1.0 || proj.x < 0.0 || proj.x > 1.0 || proj.y < 0.0 || proj.y > 1.0) {
        return 1.0;
    }

    vec2 edgeDist = min(proj.xy, 1.0 - proj.xy);
    float edgeFade = smoothstep(0.0, 0.08, min(edgeDist.x, edgeDist.y));
    float ndl = max(dot(normal, sunDir), 0.0);
    float bias = max(0.0028 * (1.0 - ndl), 0.0007);
    vec2 texelSize = 1.0 / vec2(textureSize(u_ShadowMap, 0));

    float shadowSum = 0.0;
    for (int y = -1; y <= 1; ++y) {
        for (int x = -1; x <= 1; ++x) {
            vec2 offset = vec2(float(x), float(y)) * texelSize;
            shadowSum += texture(u_ShadowMap, vec3(proj.xy + offset, proj.z - bias));
        }
    }
    return mix(1.0, shadowSum / 9.0, edgeFade);
}

void main() {
    vec3 n = normalize(v_Normal);
    vec3 sunDir = normalize(u_SunDir);

    vec3 viewVec = v_WorldPos - u_CameraPos;
    float dist = length(viewVec);
    vec3 viewDir = (dist > 0.001) ? (viewVec / dist) : vec3(0.0, 0.0, -1.0);
    float sunHeight = clamp(sunDir.y, 0.0, 1.0);
    vec3 sunTint = mix(vec3(1.28, 0.62, 0.42), vec3(1.16, 0.95, 0.74), smoothstep(0.12, 0.58, sunHeight));

    float alpha = 1.0;
    vec3 lit = vec3(0.0);

    if (u_IsWaterPass == 1) {
        // Use smooth interpolated vertex normal from the shared water grid (no faceted triangles!)
        vec3 smoothN = normalize(v_Normal);
        if (smoothN.y < 0.0) smoothN = -smoothN;

        // Dual-Phase Flow Advection + gentle Gerstner-like ambient ripples for still ponds
        float speed = length(v_FlowVel);
        vec2 flowDir = (speed > 0.02) ? (v_FlowVel / speed) : vec2(1.0, 0.0);
        vec2 flowPerp = vec2(-flowDir.y, flowDir.x);
        float flowMask = smoothstep(0.05, 0.65, speed);
        float slopeDrop = clamp(1.0 - smoothN.y, 0.0, 1.0);
        float waterfallMask = smoothstep(0.18, 0.55, max(slopeDrop, speed * 0.36));

        float cycle = u_TimeSec * (0.34 + 0.14 * flowMask);
        float t0 = fract(cycle);
        float t1 = fract(cycle + 0.5);
        float flowBlend = abs(1.0 - 2.0 * t0);

        // On steep waterfalls, scroll noise vertically along Y so drops cascade downward cleanly
        vec2 baseUV = mix(v_WorldPos.xz, vec2(v_WorldPos.x + v_WorldPos.z, v_WorldPos.y * 1.15), waterfallMask * 0.72);
        vec2 advVel = mix(v_FlowVel, vec2(0.0, 2.2), waterfallMask * 0.75);
        vec2 adv0 = baseUV * 0.32 - advVel * (t0 * 1.55);
        vec2 adv1 = baseUV * 0.32 - advVel * (t1 * 1.55) + vec2(17.3, 9.1);

        // Ambient criss-crossing waves for calm water + advected waves for flowing channels
        float eps = 0.22;
        float wC = mix(fbm2(adv0), fbm2(adv1), flowBlend);
        float wX = mix(fbm2(adv0 + vec2(eps, 0.0)), fbm2(adv1 + vec2(eps, 0.0)), flowBlend);
        float wZ = mix(fbm2(adv0 + vec2(0.0, eps)), fbm2(adv1 + vec2(0.0, eps)), flowBlend);

        float ripple1 = sin(dot(v_WorldPos.xz, vec2(1.3, 0.9)) - u_TimeSec * 1.65) * 0.5;
        float ripple2 = sin(dot(v_WorldPos.xz, vec2(-1.1, 1.5)) - u_TimeSec * 1.35 + 1.7) * 0.5;
        float fineX = cos(dot(v_WorldPos.xz, vec2(1.3, 0.9)) - u_TimeSec * 1.65) * 0.055;
        float fineZ = cos(dot(v_WorldPos.xz, vec2(-1.1, 1.5)) - u_TimeSec * 1.35 + 1.7) * 0.055;
        float waveHeight = wC + (ripple1 + ripple2) * 0.14 * (1.0 - flowMask * 0.55);

        // Finite-difference normal from the advected wave heightfield (crisp moving sun glints!)
        float gradStrength = 0.85 + 0.55 * flowMask;
        float dHx = (wX - wC) * gradStrength + fineX;
        float dHz = (wZ - wC) * gradStrength + fineZ;
        n = normalize(smoothN + vec3(-dHx, 0.0, -dHz));

        // Directional flow streaks aligned with the real current velocity
        float streakAlong = dot(v_WorldPos.xz, flowDir) * 0.70 - speed * u_TimeSec * 1.05;
        float streakCross = dot(v_WorldPos.xz, flowPerp) * 1.65;
        float flowStreaks = fbm2(vec2(streakAlong, streakCross)) * smoothstep(0.16, 0.95, speed);

        float ndl = max(dot(n, sunDir), 0.0);
        float shadow = (ndl > 0.0) ? computeShadow(v_WorldPos, n, sunDir) : 0.0;
        float hemi = 0.5 * n.y + 0.5;
        vec3 shadowCool = mix(vec3(0.10, 0.22, 0.39), vec3(0.26, 0.50, 0.66), hemi);
        vec3 skyLight = (shadowCool + sunTint * ndl * (0.22 + 0.78 * shadow)) * u_SunIntensity;

        // Separate Seawater (v_PaintDirt == 1: rich blue) vs Freshwater (v_PaintDirt == 0: crystal clear)
        float oceanMask = clamp(v_PaintDirt, 0.0, 1.0);
        float depthNorm = clamp(v_WaterDepth / 4.2, 0.0, 1.0);
        vec3 absorption = exp(-v_WaterDepth * vec3(0.85, 0.34, 0.18));
        float shallowAmt = clamp(dot(absorption, vec3(0.22, 0.48, 0.30)), 0.0, 1.0);

        vec3 seaShallow = vec3(0.12, 0.58, 0.84);
        vec3 seaDeep    = vec3(0.03, 0.20, 0.48);
        vec3 seaCol = mix(seaDeep, seaShallow, shallowAmt);

        vec3 freshShallow = vec3(0.62, 0.88, 0.92);
        vec3 freshDeep    = vec3(0.22, 0.62, 0.74);
        vec3 freshCol = mix(freshDeep, freshShallow, shallowAmt);

        vec3 waterCol = mix(freshCol, seaCol, oceanMask);

        // Subtle sunlit caustic shimmer in shallow water
        float causticMask = (1.0 - smoothstep(0.05, 1.85, v_WaterDepth)) * shadow * max(0.0, ndl);
        float caustics = pow(clamp(0.5 + 0.5 * sin(wC * 9.5 + ripple1 * 3.0), 0.0, 1.0), 5.0) * causticMask;

        vec3 toCam = -viewDir;
        vec3 halfVec = normalize(sunDir + toCam);
        float specTight = pow(max(dot(n, halfVec), 0.0), 96.0) * shadow * u_SunIntensity;
        float specBroad = pow(max(dot(n, halfVec), 0.0), 22.0) * shadow * u_SunIntensity;
        float fresnel = pow(1.0 - max(dot(n, toCam), 0.0), 3.4) * u_SunIntensity;

        // Animated shoreline foam + cascading waterfall & rapid streaks
        float foamNoise = mix(
            fbm2(baseUV * 1.05 - advVel * (t0 * 2.15)),
            fbm2(baseUV * 1.05 - advVel * (t1 * 2.15) + vec2(11.7, 5.3)),
            flowBlend);
        float shoreWave = 0.5 + 0.5 * sin(v_WaterDepth * 16.0 - u_TimeSec * 2.8 + foamNoise * 3.0);
        float shoreFoam = (1.0 - smoothstep(0.02, 0.42, v_WaterDepth)) * smoothstep(0.28, 0.68, foamNoise * 0.8 + shoreWave * 0.35);
        float rapidFoam = max(waterfallMask * (0.58 + 0.42 * foamNoise), flowStreaks * 0.72);
        float whiteWater = clamp(max(shoreFoam * 0.78, rapidFoam), 0.0, 1.0);

        lit = waterCol * skyLight * (0.90 + 0.16 * waveHeight) + vec3(0.18, 0.42, 0.46) * caustics * u_SunIntensity;
        lit += sunTint * (specTight * 1.65 + specBroad * 0.32);
        lit += mix(vec3(0.32, 0.82, 0.92), vec3(1.0, 0.74, 0.54), pow(max(dot(viewDir, sunDir), 0.0), 3.0)) * fresnel * 0.52;
        lit = mix(lit, vec3(0.92, 0.98, 1.0) * max(0.38, u_SunIntensity), whiteWater * 0.85);

        float freshAlpha = mix(0.22, 0.56, depthNorm);
        float seaAlpha   = mix(0.60, 0.94, depthNorm);
        alpha = clamp(mix(freshAlpha, seaAlpha, oceanMask) + whiteWater * 0.42, 0.20, 0.96);
    } else if (u_IsMinePass == 1) {
        vec3 flatNormal = normalize(cross(dFdx(v_WorldPos), dFdy(v_WorldPos)));
        if (dot(flatNormal, n) < 0.0) flatNormal = -flatNormal;
        n = normalize(mix(n, flatNormal, clamp(u_LowPolyAmount, 0.0, 1.0)));

        vec3 voxPos = floor(v_WorldPos * 8.0 + 0.0005) * 0.125;
        float voxJitter = hash21(voxPos.xz + vec2(voxPos.y * 7.3, voxPos.y * 3.1));
        float strata = fbm2(vec2(voxPos.x * 0.22 + voxPos.z * 0.22, voxPos.y * 0.95));
        float macro = fbm2(voxPos.xz * 0.14 + vec2(3.7, -5.2));

        // 4 Concentric Core Keeper Biomes encoded in v_PaintDirt * 3.0
        float bVal = clamp(v_PaintDirt * 3.0, 0.0, 3.0);
        vec3 cDirt    = mix(vec3(0.34, 0.22, 0.13), vec3(0.47, 0.31, 0.19), strata);
        vec3 cRuins   = mix(vec3(0.33, 0.34, 0.39), vec3(0.50, 0.39, 0.34), strata);
        vec3 cCrystal = mix(vec3(0.14, 0.28, 0.36), vec3(0.24, 0.45, 0.50), strata);
        vec3 cBasalt  = mix(vec3(0.14, 0.13, 0.16), vec3(0.26, 0.20, 0.21), strata);

        vec3 baseColor = cDirt;
        if (bVal < 1.0) {
            baseColor = mix(cDirt, cRuins, smoothstep(0.0, 1.0, bVal));
        } else if (bVal < 2.0) {
            baseColor = mix(cRuins, cCrystal, smoothstep(1.0, 2.0, bVal));
        } else {
            baseColor = mix(cCrystal, cBasalt, smoothstep(2.0, 3.0, bVal));
        }
        // Subtle floor vs wall/ceiling contrast
        float isFloor = smoothstep(0.45, 0.85, n.y);
        baseColor *= mix(0.86, 1.08, isFloor) * mix(0.88, 1.12, voxJitter) * mix(0.92, 1.08, macro);

        // Glowing Ore Veins embedded in solid walls (v_WaterDepth = 1 Copper, 2 Iron, 3 Gold/Crystal)
        vec3 oreEmissive = vec3(0.0);
        if (v_WaterDepth > 0.5) {
            float veinNoise = fbm2(voxPos.xz * 1.45 + vec2(voxPos.y * 1.35, -voxPos.y * 0.95));
            float sparkle = smoothstep(0.44, 0.72, veinNoise);
            float pulse = 0.85 + 0.15 * sin(u_TimeSec * 2.6 + voxPos.x * 1.7 + voxPos.z * 1.3);
            if (v_WaterDepth < 1.5) {
                vec3 copperCol = vec3(0.92, 0.46, 0.16);
                baseColor = mix(baseColor, copperCol, sparkle * 0.82);
                oreEmissive = copperCol * sparkle * 0.28 * pulse;
            } else if (v_WaterDepth < 2.5) {
                vec3 ironCol = vec3(0.76, 0.85, 0.96);
                baseColor = mix(baseColor, ironCol, sparkle * 0.85);
                oreEmissive = ironCol * sparkle * 0.30 * pulse;
            } else {
                vec3 crystalCol = mix(vec3(0.28, 0.92, 1.00), vec3(1.00, 0.82, 0.24), smoothstep(2.1, 2.9, bVal));
                baseColor = mix(baseColor, crystalCol, sparkle * 0.90);
                oreEmissive = crystalCol * sparkle * 0.65 * pulse;
            }
        }

        // Wall damage crack overlay (v_FlowVel.y = 0..1)
        float wallDmg = clamp(v_FlowVel.y, 0.0, 1.0);
        if (wallDmg > 0.01) {
            float cPat = abs(fbm2(v_WorldPos.xz * 2.8 + vec2(v_WorldPos.y * 2.4)) - 0.5);
            float crack = (1.0 - smoothstep(0.01, 0.11 * wallDmg + 0.02, cPat)) * wallDmg;
            baseColor *= mix(1.0, 0.22, crack);
        }

        // Core Keeper atmospheric cave lighting: dim cool ambient + dynamic player lantern & torches
        vec3 caveLight = vec3(0.065, 0.075, 0.095);
        int lightCount = clamp(u_PointLightCount, 0, 32);
        for (int i = 0; i < lightCount; ++i) {
            vec3 toLight = u_PointLights[i].xyz - v_WorldPos;
            float radius = max(u_PointLights[i].w, 0.5);
            float d = length(toLight);
            if (d < radius) {
                vec3 lDir = toLight / max(d, 0.001);
                float atten = 1.0 - (d / radius);
                atten = atten * atten * (3.0 - 2.0 * atten);
                float wrapNdl = clamp(dot(n, lDir) * 0.62 + 0.38, 0.0, 1.0);
                caveLight += u_PointLightColors[i] * (atten * wrapNdl * 1.45);
            }
        }

        lit = baseColor * caveLight + oreEmissive;
    } else {
        vec3 flatNormal = normalize(cross(dFdx(v_WorldPos), dFdy(v_WorldPos)));
        if (dot(flatNormal, n) < 0.0) flatNormal = -flatNormal;
        n = normalize(mix(n, flatNormal, clamp(u_LowPolyAmount, 0.0, 1.0)));
        // Subtle organic micro-detail (softened from harsh checkerboard so hills look lush & cohesive)
        vec3 voxPos = floor(v_WorldPos * 4.0 + 0.0005) * 0.25;
        vec3 subUv  = fract(v_WorldPos * 4.0);
        float sideBlend = smoothstep(0.68, 0.34, abs(n.y));
        float colTopY = v_FlowVel.x;
        float depthBelowTop = max(0.0, colTopY - v_WorldPos.y);

        float detailMacro = fbm2(v_WorldPos.xz * 0.09 + vec2(4.2, -9.8));
        float detailMicro = fbm2(v_WorldPos.xz * 0.65 + vec2(-2.1, 7.3));
        float voxJitter   = hash21(voxPos.xz + vec2(voxPos.y * 7.3, voxPos.y * 3.1));
        float rockStrata  = fbm2(vec2(v_WorldPos.x * 0.18 + v_WorldPos.z * 0.18, v_WorldPos.y * 0.85));

        vec3 grassCol = sampleBiomeGrassColor(v_WorldPos) * mix(0.92, 1.08, detailMicro) * mix(0.97, 1.03, voxJitter);
        vec3 dirtCol  = vec3(0.43, 0.30, 0.19) * mix(0.86, 1.12, detailMicro) * mix(0.95, 1.05, voxJitter);
        vec3 sandCol  = vec3(0.82, 0.74, 0.52) * mix(0.92, 1.08, detailMicro);
        vec3 rockCol  = mix(vec3(0.34, 0.36, 0.40), vec3(0.50, 0.52, 0.55), rockStrata) * mix(0.90, 1.09, detailMicro);
        vec3 snowCol  = vec3(0.91, 0.95, 0.99) * mix(0.95, 1.04, detailMicro);

        float heightRelWater = v_WorldPos.y - u_WaterLevel;
        // Soften threshold so only genuinely exposed dug soil / paths show dirt (zero hill stripes!)
        float dirtMask = smoothstep(0.18, 0.54, v_PaintDirt);
        float deepRock = smoothstep(0.82, 0.99, v_PaintDirt);

        // Top face color (lush continuous biome grass -> exposed soil/sand -> rock/snow)
        vec3 topColor = mix(grassCol, dirtCol, dirtMask);
        float sandMask = (1.0 - smoothstep(0.6, 2.8, heightRelWater + (detailMacro - 0.5) * 1.2)) * (1.0 - dirtMask * 0.65);
        topColor = mix(topColor, sandCol, sandMask);
        if (deepRock > 0.10) {
            topColor = mix(topColor, rockCol, deepRock * 0.88);
        }
        // Slope-based realistic cliff rock exposure (warm sandstone in arid zones, cool granite elsewhere)
        float cliffSlope = smoothstep(0.24, 0.52, 1.0 - clamp(n.y, 0.0, 1.0));
        vec3 aridCliff = vec3(0.66, 0.46, 0.30) * mix(0.86, 1.10, rockStrata);
        vec3 cliffCol = mix(rockCol, aridCliff, smoothstep(0.24, 0.42, v_Climate.x) * (1.0 - smoothstep(0.25, 0.45, v_Climate.y)));
        topColor = mix(topColor, cliffCol, cliffSlope * 0.90);

        float snowHeight = smoothstep(u_SnowLevel - 14.0, u_SnowLevel + 4.0, v_WorldPos.y + (detailMacro - 0.5) * 9.0);
        float coldSnow = smoothstep(-0.36, -0.58, v_Climate.x) * smoothstep(u_WaterLevel + 6.0, u_WaterLevel + 18.0, v_WorldPos.y);
        topColor = mix(topColor, snowCol, clamp(max(snowHeight, coldSnow * 0.78), 0.0, 1.0));

        // Vertical cliff/terrace face color (smoothly blended with topColor — no harsh triangle cutoff!)
        float dirtDepthLimit = mix(7.50, 11.50, dirtMask);
        vec3 sideColor = (depthBelowTop < 0.35 && dirtMask < 0.45)
            ? (grassCol * 0.88)
            : ((depthBelowTop < dirtDepthLimit || (dirtMask > 0.2 && deepRock < 0.5)) ? dirtCol : cliffCol);
        float strataBand = 0.96 + 0.04 * sin(v_WorldPos.y * 4.2 + detailMacro * 3.0);
        sideColor *= strataBand;

        vec3 baseColor = mix(topColor, sideColor, sideBlend);

        // Wet darkened shoreline band near sea level + persistent soil moisture darkening
        float wetShore = 1.0 - smoothstep(-0.3, 0.70, heightRelWater);
        float soilMoisture = clamp(v_FlowVel.y, 0.0, 1.0);
        baseColor *= mix(1.0, 0.64, wetShore);
        baseColor *= mix(1.0, 0.72, soilMoisture * 0.85);

        // Very subtle surface bevel only on exposed dug/cliff facets (keeps rolling grass silky!)
        float bevelFade = (1.0 - smoothstep(14.0, 40.0, dist)) * max(dirtMask, sideBlend * 0.5);
        vec2 faceUv = (sideBlend > 0.5)
            ? vec2((abs(n.x) > 0.5) ? subUv.z : subUv.x, subUv.y)
            : subUv.xz;
        float edgeDist = min(min(faceUv.x, 1.0 - faceUv.x), min(faceUv.y, 1.0 - faceUv.y));
        float edgeLine = (1.0 - smoothstep(0.0, 0.08, edgeDist));
        baseColor *= mix(1.0, 0.95, edgeLine * 0.35 * bevelFade);

        // Subtle macro sunlight breakup across vast hills
        baseColor *= mix(0.93, 1.07, detailMacro);
        // Darken subsurface cave interiors smoothly based on depth below top mountain surface
        if (depthBelowTop > 2.2 && v_WaterDepth >= 0.0) {
            float caveShade = smoothstep(2.2, 8.5, depthBelowTop);
            baseColor *= mix(1.0, 0.76, caveShade);
        }
        // Grass blades use a negative water depth marker in the opaque terrain mesh.
        if (v_WaterDepth < 0.0) baseColor = grassCol * vec3(0.82, 1.02, 0.74);

        if (u_MoistureDebug == 1 && v_WaterDepth >= 0.0) {
            // Soil moisture heatmap: 0.0 dry (amber) -> 0.5 moist (emerald) -> 1.0 saturated (blue)
            vec3 cDry = vec3(0.72, 0.48, 0.22);
            vec3 cMid = vec3(0.18, 0.76, 0.44);
            vec3 cSat = vec3(0.10, 0.46, 1.00);
            vec3 heat = (soilMoisture < 0.5)
                ? mix(cDry, cMid, soilMoisture * 2.0)
                : mix(cMid, cSat, (soilMoisture - 0.5) * 2.0);
            float contour = 1.0 - smoothstep(0.0, 0.055, abs(fract(soilMoisture * 4.0 + 0.5) - 0.5));
            heat = mix(heat, vec3(1.0), contour * 0.42);
            baseColor = mix(baseColor, heat, 0.78);
        }

        float ndl = max(dot(n, sunDir), 0.0);
        float shadow = (ndl > 0.0) ? computeShadow(v_WorldPos, n, sunDir) : 0.0;
        float hemi = 0.5 * n.y + 0.5;
        vec3 shadowCool = mix(vec3(0.12, 0.23, 0.39), vec3(0.28, 0.50, 0.64), hemi);
        // Natural warm-neutral stone bounce for downward-facing cave ceilings & overhangs
        float ceilingMask = smoothstep(-0.05, -0.55, n.y);
        shadowCool = mix(shadowCool, vec3(0.26, 0.25, 0.24), ceilingMask);
        vec3 sunDirect = sunTint * ndl * (0.16 + 0.84 * shadow) * 1.04;
        vec3 skyLightTerm = (shadowCool + sunDirect) * u_SunIntensity;

        lit = baseColor * max(vec3(0.025), skyLightTerm);
    }

    vec3 graded = acesToneMap(lit * 1.12);
    float luma = dot(graded, kLuma);
    graded = clamp(mix(vec3(luma), graded, 1.14), 0.0, 1.0);

    float fogSpan = max(u_FogEnd - u_FogStart, 1.0);
    float distFog = clamp((dist - u_FogStart * 0.52) / (fogSpan * 1.15), 0.0, 1.0);
    float valleyMist = exp(-max(v_WorldPos.y - 6.0, 0.0) * 0.028) *
                       clamp(dist / max(u_FogEnd * 0.65, 1.0), 0.0, 1.0) *
                       0.48 * u_SunIntensity;
    float fogFactor = clamp(max(distFog * distFog * 0.95, valleyMist), 0.0, 1.0);

    float sunAlign = pow(max(dot(viewDir, sunDir), 0.0), 2.6);
    vec3 warmHaze = mix(vec3(1.00, 0.56, 0.44), vec3(1.00, 0.82, 0.62), smoothstep(0.15, 0.6, sunHeight));
    vec3 coolMist = mix(u_SkyColor, vec3(0.32, 0.84, 0.86), 0.45 * u_SunIntensity);
    vec3 fogColor = mix(coolMist, warmHaze, sunAlign * 0.78 * u_SunIntensity);
    if (u_IsMinePass == 1) {
        fogColor = vec3(0.022, 0.026, 0.036);
        fogFactor = clamp((dist - 18.0) / 56.0, 0.0, 0.94);
    }
    vec3 finalColor = mix(graded, fogColor, fogFactor);

    o_FragColor = vec4(finalColor, alpha);
}
