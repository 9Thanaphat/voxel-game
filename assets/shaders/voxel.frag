#version 460 core

in vec3 v_WorldPos;
in vec3 v_Normal;
in vec3 v_Color;
in float v_Ao;
in vec3 v_BlockLight;
in float v_SkyLight;
in float v_Emissive;
in float v_IsGrassTop;
in float v_IsSmooth;

uniform vec3 u_CameraPos;
uniform vec3 u_SkyColor;
uniform vec3 u_SunDir;
uniform float u_SunIntensity;
uniform float u_FogStart;
uniform float u_FogEnd;
uniform float u_Alpha;
uniform mat4 u_LightSpace;
uniform sampler2DShadow u_ShadowMap;
uniform int u_ShadowsEnabled;

out vec4 o_FragColor;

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
    // Low-frequency temperature & moisture fields graded smoothly across the world
    // (compatible with greedy-merged grass quads and zero chunk seam banding)
    float temp = fbm2(worldPos.xz * 0.0042 + vec2(13.7, -7.3));
    float moist = fbm2(worldPos.xz * 0.0055 + vec2(-21.4, 9.1));
    float micro = fbm2(worldPos.xz * 0.055 + vec2(3.1, 5.7));

    vec3 taigaGrass   = vec3(0.20, 0.49, 0.34); // Cool spruce-teal green
    vec3 forestGrass  = vec3(0.20, 0.56, 0.22); // Lush deep emerald
    vec3 plainsGrass  = vec3(0.38, 0.68, 0.24); // Warm vibrant meadow green
    vec3 savannaGrass = vec3(0.62, 0.66, 0.25); // Dry golden-olive near warm regions
    vec3 alpineGrass  = vec3(0.42, 0.55, 0.38); // Muted high-altitude sage

    vec3 coldCol = mix(taigaGrass, forestGrass, smoothstep(0.32, 0.68, moist));
    vec3 warmCol = mix(savannaGrass, plainsGrass, smoothstep(0.28, 0.72, moist));
    vec3 col = mix(coldCol, warmCol, smoothstep(0.30, 0.72, temp));

    // Smooth elevation grading toward cooler alpine moss up on mountainsides
    float altBlend = smoothstep(55.0, 102.0, worldPos.y);
    col = mix(col, alpineGrass, altBlend * 0.75);

    // Subtle organic meadow patch variation
    col *= mix(0.92, 1.08, micro);
    return col;
}

float computeShadow(vec3 worldPos, vec3 normal, vec3 sunDir) {
    if (u_ShadowsEnabled == 0 || v_SkyLight <= 0.02) {
        return 1.0;
    }

    vec4 lightClip = u_LightSpace * vec4(worldPos + normal * 0.06, 1.0);
    vec3 proj = lightClip.xyz / lightClip.w;
    proj = proj * 0.5 + 0.5;

    if (proj.z > 1.0 || proj.x < 0.0 || proj.x > 1.0 || proj.y < 0.0 || proj.y > 1.0) {
        return 1.0;
    }

    // Smoothly fade shadows out near the border of the shadow frustum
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
    float pcf = shadowSum / 9.0;
    return mix(1.0, pcf, edgeFade);
}

void main() {
    vec3 n = normalize(v_Normal);
    if (v_IsSmooth > 0.5) {
        vec3 flatN = cross(dFdx(v_WorldPos), dFdy(v_WorldPos));
        if (dot(flatN, flatN) > 1e-8) {
            flatN = normalize(flatN);
            n = (dot(flatN, n) < 0.0) ? -flatN : flatN;
        }
    }
    vec3 sunDir = normalize(u_SunDir);
    float ndl = max(dot(n, sunDir), 0.0);
    float shadow = (ndl > 0.0) ? computeShadow(v_WorldPos, n, sunDir) : 0.0;

    // Warm coral-gold sunlight vs deep cool teal-indigo shadows (Among Trees palette)
    float hemi = 0.5 * n.y + 0.5;
    vec3 shadowCool = mix(vec3(0.11, 0.22, 0.38), vec3(0.26, 0.48, 0.62), hemi);
    float sunHeight = clamp(sunDir.y, 0.0, 1.0);
    vec3 sunTint = mix(vec3(1.28, 0.62, 0.42), vec3(1.16, 0.95, 0.74), smoothstep(0.12, 0.58, sunHeight));
    vec3 sunDirect = sunTint * ndl * (0.14 + 0.86 * shadow) * 1.05;
    vec3 skyLightTerm = (shadowCool + sunDirect) * v_SkyLight * u_SunIntensity;

    // Colored RGB block light (torches/lamps)
    float caveFaceShade = mix(0.82, 1.0, hemi);
    vec3 blockLightTerm = v_BlockLight * 1.35 * caveFaceShade;

    // Combine sky + block light with rich AO depth in crevices
    vec3 baseColor = (v_IsGrassTop > 0.5) ? sampleBiomeGrassColor(v_WorldPos) : v_Color;
    float aoGraded = mix(0.36, 1.0, v_Ao);
    vec3 combinedLight = max(vec3(0.025), skyLightTerm + blockLightTerm);
    vec3 lit = baseColor * combinedLight * aoGraded;

    // Crystal turquoise water with bright sunlit specular & Fresnel sheen
    vec3 viewVec = v_WorldPos - u_CameraPos;
    float dist = length(viewVec);
    vec3 viewDir = (dist > 0.001) ? (viewVec / dist) : vec3(0.0, 0.0, -1.0);
    if (u_Alpha < 0.99) {
        vec3 turquoiseWater = vec3(0.12, 0.56, 0.68);
        vec3 toCam = -viewDir;
        vec3 halfVec = normalize(sunDir + toCam);
        float spec = pow(max(dot(n, halfVec), 0.0), 40.0) * shadow * u_SunIntensity * v_SkyLight;
        float fresnel = pow(1.0 - max(dot(n, toCam), 0.0), 3.0) * u_SunIntensity;
        float shimmer = 0.90 + 0.10 * fbm2(v_WorldPos.xz * 0.28);
        lit = mix(lit, turquoiseWater * (combinedLight * shimmer), 0.58);
        lit += sunTint * spec * 0.95 + mix(vec3(0.28, 0.80, 0.88), vec3(1.0, 0.72, 0.52), pow(max(dot(viewDir, sunDir), 0.0), 3.0)) * fresnel * 0.42;
    }

    // Self-illuminated lamp blocks stay bright and vibrant
    lit = mix(lit, v_Color * 1.38, v_Emissive * 0.88);

    // ACES Filmic tone mapping + vibrant stylized grading
    vec3 graded = acesToneMap(lit * 1.12);
    float luma = dot(graded, vec3(0.2126, 0.7152, 0.0722));
    graded = clamp(mix(vec3(luma), graded, 1.14), 0.0, 1.0);

    // Directional atmospheric fog (Among Trees signature):
    // coral-peach glow toward the sun, misty turquoise-cyan away from the sun + low valley mist
    float fogSpan = max(u_FogEnd - u_FogStart, 1.0);
    float distFog = clamp((dist - u_FogStart * 0.52) / (fogSpan * 1.15), 0.0, 1.0);
    float valleyMist = exp(-max(v_WorldPos.y - 6.0, 0.0) * 0.028) * clamp(dist / max(u_FogEnd * 0.65, 1.0), 0.0, 1.0) * 0.48 * u_SunIntensity;
    float fogFactor = clamp(max(distFog * distFog * 0.95, valleyMist), 0.0, 1.0);

    float sunAlign = pow(max(dot(viewDir, sunDir), 0.0), 2.6);
    vec3 warmHaze = mix(vec3(1.00, 0.56, 0.44), vec3(1.00, 0.82, 0.62), smoothstep(0.15, 0.6, sunHeight));
    vec3 coolMist = mix(u_SkyColor, vec3(0.32, 0.84, 0.86), 0.45 * u_SunIntensity);
    vec3 fogColor = mix(coolMist, warmHaze, sunAlign * 0.78 * u_SunIntensity);
    vec3 finalColor = mix(graded, fogColor, fogFactor);

    o_FragColor = vec4(finalColor, u_Alpha);
}
