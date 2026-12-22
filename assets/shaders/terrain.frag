#version 460 core

in vec3 v_WorldPos;
in vec3 v_Normal;
in float v_PaintDirt;
in float v_WaterDepth;
in vec2 v_FlowVel;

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

// Identical biome grass palette to tree.frag so foliage & terrain harmonize seamlessly
vec3 sampleBiomeGrassColor(vec3 worldPos) {
    float temp = fbm2(worldPos.xz * 0.0042 + vec2(13.7, -7.3));
    float moist = fbm2(worldPos.xz * 0.0055 + vec2(-21.4, 9.1));
    float micro = fbm2(worldPos.xz * 0.055 + vec2(3.1, 5.7));

    vec3 taigaGrass   = vec3(0.20, 0.49, 0.34);
    vec3 forestGrass  = vec3(0.20, 0.56, 0.22);
    vec3 plainsGrass  = vec3(0.38, 0.68, 0.24);
    vec3 savannaGrass = vec3(0.62, 0.66, 0.25);
    vec3 alpineGrass  = vec3(0.42, 0.55, 0.38);

    vec3 coldCol = mix(taigaGrass, forestGrass, smoothstep(0.32, 0.68, moist));
    vec3 warmCol = mix(savannaGrass, plainsGrass, smoothstep(0.28, 0.72, moist));
    vec3 col = mix(coldCol, warmCol, smoothstep(0.30, 0.72, temp));

    float altBlend = smoothstep(55.0, 102.0, worldPos.y);
    col = mix(col, alpineGrass, altBlend * 0.75);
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
        float speed = length(v_FlowVel);
        vec2 flowOffset = v_FlowVel * (u_TimeSec * 0.45);
        float waveA = fbm2(v_WorldPos.xz * 0.24 - flowOffset + vec2(u_TimeSec * 0.12, -u_TimeSec * 0.08));
        float waveB = fbm2(v_WorldPos.xz * 0.41 - flowOffset * 1.35 - vec2(u_TimeSec * 0.09, u_TimeSec * 0.13));
        // Use smooth interpolated vertex normal from the shared water grid (no faceted triangles!)
        vec3 smoothN = normalize(v_Normal);
        if (smoothN.y < 0.0) smoothN = -smoothN;
        float waterfallMask = smoothstep(0.20, 0.58, max(1.0 - smoothN.y, speed * 0.35));

        n = normalize(smoothN + vec3((waveA - 0.5) * 0.16, 0.0, (waveB - 0.5) * 0.16));

        float ndl = max(dot(n, sunDir), 0.0);
        float shadow = (ndl > 0.0) ? computeShadow(v_WorldPos, n, sunDir) : 0.0;
        float hemi = 0.5 * n.y + 0.5;
        vec3 shadowCool = mix(vec3(0.11, 0.22, 0.38), vec3(0.26, 0.48, 0.62), hemi);
        vec3 skyLight = (shadowCool + sunTint * ndl * (0.20 + 0.80 * shadow)) * u_SunIntensity;

        float depthNorm = clamp(v_WaterDepth / 4.5, 0.0, 1.0);
        vec3 shallowCol = vec3(0.18, 0.72, 0.80);
        vec3 deepCol    = vec3(0.05, 0.26, 0.44);
        vec3 waterCol = mix(shallowCol, deepCol, smoothstep(0.0, 1.0, depthNorm));

        vec3 toCam = -viewDir;
        vec3 halfVec = normalize(sunDir + toCam);
        float spec = pow(max(dot(n, halfVec), 0.0), 48.0) * shadow * u_SunIntensity;
        float fresnel = pow(1.0 - max(dot(n, toCam), 0.0), 3.0) * u_SunIntensity;

        // Soft shoreline foam + cascading white-water foam driven by physical flow & slope!
        float foamNoise = fbm2(v_WorldPos.xz * 0.95 - flowOffset * 1.9 + vec2(u_TimeSec * 0.22, u_TimeSec * 0.16));
        float shoreFoam = (1.0 - smoothstep(0.02, 0.48, v_WaterDepth)) * smoothstep(0.32, 0.68, foamNoise + 0.22);
        float whiteWater = clamp(max(shoreFoam * 0.72, waterfallMask * (0.55 + 0.45 * foamNoise)), 0.0, 1.0);

        lit = waterCol * skyLight * (0.90 + 0.14 * waveA);
        lit += sunTint * spec * 1.10;
        lit += mix(vec3(0.30, 0.82, 0.90), vec3(1.0, 0.72, 0.52), pow(max(dot(viewDir, sunDir), 0.0), 3.0)) * fresnel * 0.45;
        lit = mix(lit, vec3(0.90, 0.97, 0.99) * max(0.38, u_SunIntensity), whiteWater * 0.82);
        alpha = clamp(mix(0.48, 0.88, depthNorm) + whiteWater * 0.34, 0.42, 0.95);
    } else {
        vec3 flatNormal = normalize(cross(dFdx(v_WorldPos), dFdy(v_WorldPos)));
        if (dot(flatNormal, n) < 0.0) flatNormal = -flatNormal;
        n = normalize(mix(n, flatNormal, clamp(u_LowPolyAmount, 0.0, 1.0)));
        // 0.125m (1/8) Stepped Micro-Voxel Terrain Material (Teardown / Cube World aesthetic)
        vec3 voxPos = floor(v_WorldPos * 8.0 + 0.0005) * 0.125;
        vec3 subUv  = fract(v_WorldPos * 8.0);
        float isSide = 1.0 - step(0.5, abs(n.y));
        float colTopY = v_FlowVel.x;
        float depthBelowTop = max(0.0, colTopY - v_WorldPos.y);

        float detailMacro = fbm2(voxPos.xz * 0.16 + vec2(4.2, -9.8));
        float voxJitter   = hash21(voxPos.xz + vec2(voxPos.y * 7.3, voxPos.y * 3.1));
        float rockStrata  = fbm2(vec2(voxPos.x * 0.18 + voxPos.z * 0.18, voxPos.y * 0.85));

        vec3 grassCol = sampleBiomeGrassColor(voxPos) * mix(0.92, 1.08, voxJitter);
        vec3 dirtCol  = vec3(0.43, 0.30, 0.19) * mix(0.84, 1.12, voxJitter);
        vec3 sandCol  = vec3(0.82, 0.74, 0.52) * mix(0.91, 1.07, voxJitter);
        vec3 rockCol  = mix(vec3(0.32, 0.35, 0.40), vec3(0.50, 0.52, 0.56), rockStrata) * mix(0.86, 1.10, voxJitter);
        vec3 snowCol  = vec3(0.91, 0.95, 0.99) * mix(0.94, 1.04, voxJitter);

        float heightRelWater = v_WorldPos.y - u_WaterLevel;
        float dirtMask = smoothstep(0.04, 0.32, v_PaintDirt);
        float deepRock = smoothstep(0.76, 0.98, v_PaintDirt);

        vec3 baseColor = grassCol;
        if (isSide > 0.5) {
            // Vertical voxel terrace side: Grass lip -> thick brown Dirt strata -> Stone below!
            float dirtDepthLimit = mix(2.25, 3.60, dirtMask);
            if (depthBelowTop < 0.25 && dirtMask < 0.45) {
                baseColor = grassCol * 0.88;
            } else if (depthBelowTop < dirtDepthLimit || (dirtMask > 0.2 && deepRock < 0.5)) {
                baseColor = dirtCol;
            } else {
                baseColor = rockCol;
            }
            // Subtle horizontal 0.25m layer shading for crisp Teardown-style strata
            float layerBand = step(0.5, fract(voxPos.y * 2.0));
            baseColor *= mix(0.94, 1.02, layerBand);
        } else {
            // Flat voxel top face
            baseColor = mix(grassCol, dirtCol, dirtMask);
            float sandMask = (1.0 - smoothstep(0.6, 2.8, heightRelWater + (detailMacro - 0.5) * 1.2)) * (1.0 - dirtMask * 0.65);
            baseColor = mix(baseColor, sandCol, sandMask);
            if (deepRock > 0.15) {
                baseColor = mix(baseColor, rockCol, deepRock * 0.85);
            }
            float snowHeight = smoothstep(u_SnowLevel - 14.0, u_SnowLevel + 4.0, v_WorldPos.y + (detailMacro - 0.5) * 9.0);
            baseColor = mix(baseColor, snowCol, snowHeight);
        }

        // Wet darkened shoreline band near sea level
        float wetShore = 1.0 - smoothstep(-0.3, 0.70, heightRelWater);
        baseColor *= mix(1.0, 0.64, wetShore);

        // Crisp 0.25m micro-voxel edge bevel (fades gently with distance to prevent aliasing)
        float bevelFade = 1.0 - smoothstep(18.0, 58.0, dist);
        vec2 faceUv = (isSide > 0.5)
            ? vec2((abs(n.x) > 0.5) ? subUv.z : subUv.x, subUv.y)
            : subUv.xz;
        float edgeDist = min(min(faceUv.x, 1.0 - faceUv.x), min(faceUv.y, 1.0 - faceUv.y));
        float edgeLine = (1.0 - smoothstep(0.0, 0.09, edgeDist));
        baseColor *= mix(1.0, 0.91, edgeLine * 0.65 * bevelFade);

        // Subtle macro sunlight breakup across vast hills
        baseColor *= mix(0.93, 1.07, detailMacro);
        // Grass blades use a negative water depth marker in the opaque terrain mesh.
        if (v_WaterDepth < 0.0) baseColor = grassCol * vec3(0.82, 1.02, 0.74);

        float ndl = max(dot(n, sunDir), 0.0);
        float shadow = (ndl > 0.0) ? computeShadow(v_WorldPos, n, sunDir) : 0.0;
        float hemi = 0.5 * n.y + 0.5;
        vec3 shadowCool = mix(vec3(0.12, 0.23, 0.39), vec3(0.28, 0.50, 0.64), hemi);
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
    vec3 finalColor = mix(graded, fogColor, fogFactor);

    o_FragColor = vec4(finalColor, alpha);
}
