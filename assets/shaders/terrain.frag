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
        // Continuous terrain material splatting (Among Trees / Valheim style)
        float detailMacro = fbm2(v_WorldPos.xz * 0.14 + vec2(4.2, -9.8));
        float detailMicro = fbm2(v_WorldPos.xz * 0.85 + vec2(-1.7, 3.3));
        float rockStrata = fbm2(vec2(v_WorldPos.x * 0.18 + v_WorldPos.z * 0.18, v_WorldPos.y * 0.55));

        vec3 grassCol = sampleBiomeGrassColor(v_WorldPos);
        vec3 dirtCol  = vec3(0.42, 0.30, 0.19) * mix(0.86, 1.14, detailMicro);
        vec3 sandCol  = vec3(0.82, 0.74, 0.52) * mix(0.92, 1.08, detailMicro);
        vec3 rockCol  = mix(vec3(0.33, 0.36, 0.40), vec3(0.50, 0.52, 0.56), rockStrata) * mix(0.86, 1.10, detailMicro);
        vec3 snowCol  = vec3(0.90, 0.94, 0.98) * mix(0.95, 1.04, detailMacro);

        float slope = 1.0 - clamp(n.y, 0.0, 1.0);
        float heightRelWater = v_WorldPos.y - u_WaterLevel;

        // 1. Grass base blended with exposed Dirt layer from terraforming / digging
        float dirtMask = smoothstep(0.04, 0.32, v_PaintDirt);
        vec3 baseColor = mix(grassCol, dirtCol, dirtMask);

        // 2. Smooth sandy beach & wet dark shoreline near water level
        float sandMask = (1.0 - smoothstep(0.6, 3.0, heightRelWater + (detailMacro - 0.5) * 1.4)) * (1.0 - dirtMask * 0.65);
        baseColor = mix(baseColor, sandCol, sandMask);
        float wetShore = 1.0 - smoothstep(-0.3, 0.75, heightRelWater);
        baseColor *= mix(1.0, 0.62, wetShore);

        // 3. Natural steep cliffs stay rocky; dug/terraformed ground exposes a thick
        //    brown DIRT layer first and only reveals deeper rock after heavy excavation.
        float rawRock = smoothstep(0.11, 0.30, slope + (detailMacro - 0.5) * 0.08);
        float deepRock = smoothstep(0.76, 0.98, v_PaintDirt);
        float rockMask = mix(rawRock, rawRock * deepRock, dirtMask);
        baseColor = mix(baseColor, rockCol, rockMask);

        // 4. High-altitude snow line (only settles on flatter ledges, cliffs remain stone)
        float snowHeight = smoothstep(u_SnowLevel - 14.0, u_SnowLevel + 4.0, v_WorldPos.y + (detailMacro - 0.5) * 9.0);
        float snowMask = snowHeight * (1.0 - smoothstep(0.28, 0.52, slope));
        baseColor = mix(baseColor, snowCol, snowMask);

        // Subtle macro sunlight breakup across vast hills
        baseColor *= mix(0.92, 1.08, detailMacro);

        float ndl = max(dot(n, sunDir), 0.0);
        float shadow = (ndl > 0.0) ? computeShadow(v_WorldPos, n, sunDir) : 0.0;
        float hemi = 0.5 * n.y + 0.5;
        vec3 shadowCool = mix(vec3(0.11, 0.22, 0.38), vec3(0.26, 0.48, 0.62), hemi);
        vec3 sunDirect = sunTint * ndl * (0.14 + 0.86 * shadow) * 1.05;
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
