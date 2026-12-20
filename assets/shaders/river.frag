#version 460 core

in vec3 v_WorldPos;
in vec2 v_Uv;
in float v_Steepness;
in float v_EdgeFade;

uniform vec3 u_CameraPos;
uniform vec3 u_SkyColor;
uniform vec3 u_SunDir;
uniform float u_SunIntensity;
uniform float u_FogStart;
uniform float u_FogEnd;
uniform float u_TimeSec;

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

void main() {
    float cascade = smoothstep(0.22, 0.65, v_Steepness);
    float flowSpeed = mix(1.45, 4.80, cascade);

    // Scrolling river ripples along spline arc length (v_Uv.y)
    vec2 flowUvA = vec2(v_Uv.x * 3.0, v_Uv.y * 0.28 - u_TimeSec * flowSpeed * 0.28);
    vec2 flowUvB = vec2(v_Uv.x * 5.2 + 1.7, v_Uv.y * 0.52 - u_TimeSec * flowSpeed * 0.46);
    float rippleA = fbm2(flowUvA);
    float rippleB = fbm2(flowUvB);

    // Bank foam along left/right edges (v_Uv.x near 0 or 1)
    float bankDist = abs(v_Uv.x - 0.5) * 2.0; // 0 = center, 1 = bank
    float bankFoam = smoothstep(0.62, 0.96, bankDist + (rippleA - 0.5) * 0.25);

    // Elongated white streaks when rushing down steep waterfall drops
    vec2 fallUv = vec2(v_Uv.x * 8.5, v_Uv.y * 0.65 - u_TimeSec * 2.8);
    float fallStreaks = smoothstep(0.36, 0.78, fbm2(fallUv));
    float whiteWater = clamp(max(bankFoam * 0.72, cascade * (0.45 + 0.55 * fallStreaks)), 0.0, 1.0);

    vec3 sunDir = normalize(u_SunDir);
    float sunHeight = clamp(sunDir.y, 0.0, 1.0);
    vec3 sunTint = mix(vec3(1.28, 0.62, 0.42), vec3(1.16, 0.95, 0.74), smoothstep(0.12, 0.58, sunHeight));
    vec3 skyAmb = mix(vec3(0.18, 0.34, 0.48), vec3(0.38, 0.62, 0.76), 0.65) * u_SunIntensity;

    vec3 riverCol = mix(vec3(0.14, 0.66, 0.76), vec3(0.24, 0.78, 0.84), rippleA);
    vec3 foamCol  = vec3(0.90, 0.97, 0.99);
    vec3 baseCol  = mix(riverCol, foamCol, whiteWater);

    // Subtle sunlit shimmer along moving stream
    vec3 viewVec = v_WorldPos - u_CameraPos;
    float dist = length(viewVec);
    vec3 viewDir = (dist > 0.001) ? (viewVec / dist) : vec3(0.0, 0.0, -1.0);
    vec3 n = normalize(vec3((rippleA - 0.5) * 0.28, 1.0, (rippleB - 0.5) * 0.28));
    vec3 halfVec = normalize(sunDir - viewDir);
    float spec = pow(max(dot(n, halfVec), 0.0), 36.0) * u_SunIntensity;

    vec3 lit = baseCol * (skyAmb + sunTint * (0.48 + 0.40 * rippleB) * u_SunIntensity);
    lit += sunTint * spec * 0.85;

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

    float edgeAlpha = smoothstep(0.0, 0.35, v_EdgeFade);
    float alpha = clamp(mix(0.58, 0.92, whiteWater) * edgeAlpha, 0.0, 0.95);
    if (alpha < 0.02) {
        discard;
    }
    o_FragColor = vec4(finalColor, alpha);
}
