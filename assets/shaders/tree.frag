#version 460 core

in vec3 v_WorldPos;
in vec3 v_Normal;
in vec3 v_Color;
in vec3 v_BlockLight;
in float v_SkyLight;
in vec2 v_Uv;
in float v_Shade;
in float v_Layer;
flat in vec4 v_Chop;
flat in vec4 v_Chop2;
flat in vec3 v_TrunkXZR;

uniform vec3 u_CameraPos;
uniform vec3 u_SkyColor;
uniform vec3 u_SunDir;
uniform float u_SunIntensity;
uniform float u_FogStart;
uniform float u_FogEnd;
uniform mat4 u_LightSpace;
uniform sampler2DShadow u_ShadowMap;
uniform sampler2DArray u_FoliageArray;
uniform int u_ShadowsEnabled;
uniform int u_IsFoliage;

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
    if (u_ShadowsEnabled == 0 || v_SkyLight <= 0.02) {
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
    float bias = max(0.0032 * (1.0 - ndl), 0.0010);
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

    // Soft wrap-diffuse on foliage prevents harsh polygon edges across crossed leaf cards;
    // crisp directional lighting stays on blocky voxel trunks & branches.
    float rawDot = dot(n, sunDir);
    float ndl = (u_IsFoliage == 1)
        ? smoothstep(-0.32, 0.90, rawDot)
        : max(rawDot, 0.0);
    float shadow = (ndl > 0.02) ? computeShadow(v_WorldPos, n, sunDir) : 0.0;
    if (u_IsFoliage == 1) {
        shadow = mix(0.26, 1.0, shadow);
    }

    float hemi = 0.5 * n.y + 0.5;
    vec3 shadowCool = mix(vec3(0.11, 0.22, 0.38), vec3(0.26, 0.48, 0.62), hemi);
    float sunHeight = clamp(sunDir.y, 0.0, 1.0);
    vec3 sunTint = mix(vec3(1.28, 0.62, 0.42), vec3(1.16, 0.95, 0.74), smoothstep(0.12, 0.58, sunHeight));
    vec3 sunDirect = sunTint * ndl * (0.14 + 0.86 * shadow) * 1.05;
    vec3 skyLightTerm = (shadowCool + sunDirect) * v_SkyLight * u_SunIntensity;
    float caveFaceShade = mix(0.82, 1.0, hemi);
    vec3 blockLightTerm = v_BlockLight * 1.35 * caveFaceShade;

    vec3 baseColor = v_Color;
    vec3 voxPos = floor(v_WorldPos * 8.0 + 0.0005) * 0.125;
    vec3 subUv  = fract(v_WorldPos * 8.0);
    float voxJitter = hash21(voxPos.xz + vec2(voxPos.y * 7.3, voxPos.y * 3.1));
    float leafHighlight = 0.5;
    vec3 viewVec = v_WorldPos - u_CameraPos;
    float dist = length(viewVec);
    vec3 viewDir = (dist > 0.001) ? (viewVec / dist) : vec3(0.0, 0.0, -1.0);
    float bevelFade = 1.0 - smoothstep(18.0, 56.0, dist);
    float isSide = 1.0 - step(0.5, abs(n.y));
    vec2 faceUv = (isSide > 0.5)
        ? vec2((abs(n.x) > 0.5) ? subUv.z : subUv.x, subUv.y)
        : subUv.xz;
    float edgeDist = min(min(faceUv.x, 1.0 - faceUv.x), min(faceUv.y, 1.0 - faceUv.y));
    float edgeShade = mix(1.0, 0.90, (1.0 - smoothstep(0.0, 0.10, edgeDist)) * 0.55 * bevelFade);

    bool innerWoodLit = false;
    if (u_IsFoliage == 0) {
        // Crisp voxel bark matching the 0.125m micro-voxel terrain (no hollow discard carving;
        // chopped trunks use real 3D closed CSG wedge geometry from MeshSlicer!).
        float grain = fbm2(vec2(voxPos.x * 3.0 + voxPos.z * 3.0, voxPos.y * 2.0));
        vec3 bark = v_Color * mix(0.84, 1.10, grain) * mix(0.94, 1.06, voxJitter);
        // Authentic horizontal dark lenticel bands on pale Birch bark
        if (v_Color.r > 0.72 && v_Color.g > 0.70) {
            float bandFreq = valueNoise(vec2(voxPos.x * 1.6 + voxPos.z * 1.6, voxPos.y * 7.5));
            float knot = valueNoise(vec2(voxPos.x * 4.5 + voxPos.z * 4.5, voxPos.y * 12.0));
            float darkBand = smoothstep(0.66, 0.80, bandFreq) * smoothstep(0.38, 0.68, knot);
            bark = mix(bark, vec3(0.18, 0.16, 0.15), darkBand * 0.82);
        }
        baseColor = bark * v_Shade * edgeShade;
    } else {
        vec4 texel = texture(u_FoliageArray, vec3(v_Uv, v_Layer));
        if (texel.a < 0.45) {
            discard;
        }
        float texShade = dot(texel.rgb, kLuma);
        leafHighlight = texShade;
        float texMax = max(texel.r, max(texel.g, texel.b));
        float texMin = min(texel.r, min(texel.g, texel.b));
        float texSat = (texMax > 0.001) ? ((texMax - texMin) / texMax) : 0.0;

        vec3 biome = sampleBiomeGrassColor(v_WorldPos);
        vec3 pinePalette = biome * vec3(0.74, 0.86, 0.90);
        vec3 matchedGrass = mix(biome, pinePalette, clamp(v_Layer, 0.0, 1.0) * 0.68);
        // Apply per-instance foliage tint (desaturated natural / Ghibli-Valheim tone)
        float tintMax = max(v_Color.r, max(v_Color.g, v_Color.b));
        float tintMin = min(v_Color.r, min(v_Color.g, v_Color.b));
        float tintSat = (tintMax > 0.001) ? ((tintMax - tintMin) / tintMax) : 0.0;
        vec3 customLeaf = v_Color * (0.92 + 0.14 * valueNoise(v_WorldPos.xz * 0.22 + vec2(v_WorldPos.y * 0.3)));
        matchedGrass = mix(matchedGrass, customLeaf, smoothstep(0.08, 0.34, tintSat) * 0.90);
        vec3 deepLeaf = matchedGrass * vec3(0.58, 0.66, 0.78);
        vec3 brightLeaf = matchedGrass * vec3(1.14, 1.12, 0.94);
        vec3 tintCol = mix(deepLeaf, brightLeaf, smoothstep(0.38, 0.92, texShade));
        baseColor = mix(tintCol, texel.rgb, smoothstep(0.18, 0.55, texSat) * (1.0 - smoothstep(0.12, 0.38, tintSat))) * v_Shade;
    }

    vec3 combinedLight = max(vec3(0.025), skyLightTerm + blockLightTerm);
    vec3 lit = innerWoodLit
        ? (baseColor * max(vec3(0.35), vec3(u_SunIntensity * 0.92, u_SunIntensity * 0.86, u_SunIntensity * 0.74)))
        : (baseColor * combinedLight);

    // Warm sunlit leaf translucency (backlit golden-emerald glow through outer foliage tips)
    if (u_IsFoliage == 1) {
        float backlit = pow(max(dot(viewDir, sunDir), 0.0), 3.0) * u_SunIntensity * v_SkyLight;
        vec3 transColor = baseColor * vec3(1.30, 1.25, 0.72);
        lit += sunTint * transColor * backlit * (0.20 + 0.32 * leafHighlight);
    } else {
        float rim = pow(max(dot(viewDir, sunDir), 0.0), 4.0) * 0.16 * u_SunIntensity * v_SkyLight;
        lit += sunTint * rim * baseColor;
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

    o_FragColor = vec4(finalColor, 1.0);
}
