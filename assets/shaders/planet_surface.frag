#version 460 core

in vec3 v_RelPos;
in vec3 v_RadialDir;
in vec3 v_Normal;
in float v_PaintDirt;
in float v_ElevMeters;
in float v_DistFromAnchor;
in float v_IsSkirt;
in vec2 v_Climate;

uniform vec3 u_CameraRelPos;
uniform vec3 u_SunDir;
uniform float u_PatchAlpha;
uniform float u_SkirtRadius;
uniform float u_CoreHalfExtent;
uniform float u_TimeSec;
uniform int u_IsWaterPass;
uniform int u_Wireframe;

out vec4 FragColor;

const float PI = 3.14159265359;

float hash31(vec3 p) {
    p = fract(p * 0.1031);
    p += dot(p, p.yzx + 33.33);
    return fract((p.x + p.y) * p.z);
}

float snoise3(vec3 p) {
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

void main() {
    float edgeAlpha = 1.0;
    if (v_IsSkirt > 0.5) {
        edgeAlpha = 1.0 - smoothstep(u_SkirtRadius * 0.52, u_SkirtRadius * 0.96, v_DistFromAnchor);
    }
    float finalAlpha = u_PatchAlpha * edgeAlpha;
    if (finalAlpha < 0.01) {
        discard;
    }

    if (u_Wireframe != 0) {
        if (u_IsWaterPass != 0) {
            FragColor = vec4(0.28, 0.72, 1.00, 0.72 * finalAlpha);
        } else if (v_IsSkirt > 0.5) {
            FragColor = vec4(0.62, 0.80, 0.62, 0.55 * finalAlpha);
        } else {
            FragColor = vec4(0.95, 0.86, 0.36, 0.95 * finalAlpha); // Gold highlight for real Surface Nets core!
        }
        return;
    }

    vec3 radialN = normalize(v_RadialDir);
    vec3 N = normalize(v_Normal);
    vec3 L = normalize(u_SunDir);
    vec3 V = normalize(u_CameraRelPos - v_RelPos);
    float dist = length(u_CameraRelPos - v_RelPos);

    float latRad = asin(clamp(radialN.y, -1.0, 1.0));
    float absLatDeg = abs(degrees(latRad));
    float temp = clamp(v_Climate.x * 0.5 + 0.5, 0.0, 1.0);
    float moist = clamp(v_Climate.y, 0.0, 1.0);
    float dayRaw = dot(radialN, L);
    float dayTerm = smoothstep(-0.15, 0.25, dayRaw);
    float ndl = max(dot(N, L), 0.0);
    float hemi = 0.28 + 0.72 * (dot(N, radialN) * 0.5 + 0.5);
    float diffuse = mix(0.10, 1.08, ndl * smoothstep(-0.22, 0.14, dayRaw));

    if (u_IsWaterPass != 0 || (v_IsSkirt > 0.5 && v_ElevMeters < 0.0)) {
        float depth = max(0.0, -v_ElevMeters);
        float ripple = (snoise3(v_RelPos * 0.45 + vec3(u_TimeSec * 0.35, 0.0, u_TimeSec * 0.2)) - 0.5) * 0.05;
        vec3 shallow = vec3(0.11, 0.52, 0.67);
        vec3 deep = vec3(0.03, 0.18, 0.42);
        vec3 waterCol = mix(shallow, deep, smoothstep(0.0, 180.0, depth)) * (1.0 + ripple);
        vec3 H = normalize(L + V);
        float spec = pow(max(dot(radialN, H), 0.0), 64.0) * dayTerm * 0.55;
        vec3 lit = waterCol * (diffuse * 0.90 + 0.08 * hemi) + vec3(0.95, 0.98, 1.0) * spec;
        FragColor = vec4(lit, 0.90 * finalAlpha);
        return;
    }

    // Crisp real-world biome palette matched directly to planet.frag for seamless transition!
    float micro = (snoise3(v_RelPos * 0.22) - 0.5) * 0.12 + (snoise3(v_RelPos * 1.1) - 0.5) * 0.06;
    float slopeUp = clamp(dot(N, radialN), 0.0, 1.0);
    float cliffMask = smoothstep(0.84, 0.58, slopeUp);

    vec3 sand    = vec3(0.71, 0.63, 0.44);
    vec3 desert  = vec3(0.70, 0.58, 0.39);
    vec3 steppe  = vec3(0.50, 0.50, 0.30);
    vec3 grass   = vec3(0.22, 0.43, 0.19);
    vec3 jungle  = vec3(0.10, 0.28, 0.12);
    vec3 taiga   = vec3(0.15, 0.25, 0.16);
    vec3 tundra  = vec3(0.37, 0.37, 0.30);
    vec3 dirt    = vec3(0.42, 0.31, 0.20);
    vec3 rock    = vec3(0.39, 0.35, 0.31);
    vec3 snow    = vec3(0.87, 0.91, 0.95);

    vec3 baseCol = mix(tundra, grass, smoothstep(0.26, 0.62, temp));
    baseCol = mix(desert, baseCol, smoothstep(0.18, 0.44, moist));
    baseCol = mix(baseCol, jungle, smoothstep(0.55, 0.85, moist) * smoothstep(0.45, 0.78, temp));
    if (absLatDeg > 55.0) {
        baseCol = mix(baseCol, taiga, smoothstep(55.0, 68.0, absLatDeg) * 0.55);
    }
    baseCol = mix(baseCol, steppe, smoothstep(900.0, 2600.0, v_ElevMeters) * 0.35);
    baseCol = mix(sand, baseCol, smoothstep(0.0, 24.0, v_ElevMeters));
    baseCol = mix(baseCol, dirt, clamp(v_PaintDirt * 0.75, 0.0, 0.65));

    // Exposed rock strata on cliffs & alpine mountains
    float strata = 0.88 + 0.12 * sin(v_ElevMeters * 0.85 + snoise3(v_RelPos * 0.08) * 3.0);
    vec3 cliffCol = rock * strata;
    baseCol = mix(baseCol, cliffCol, max(cliffMask, smoothstep(1800.0, 4200.0, v_ElevMeters) * 0.85));

    float snowLine = mix(5100.0, 650.0, smoothstep(32.0, 74.0, absLatDeg));
    float lonDeg = degrees(atan(-radialN.z, radialN.x));
    float fujiDist = length(vec2((degrees(latRad) - 35.3606) * 111.2, (lonDeg - 138.7274) * 90.6));
    if (fujiDist < 22.0) {
        snowLine = mix(2750.0, snowLine, smoothstep(10.0, 22.0, fujiDist));
    }
    float snowMask = smoothstep(snowLine - 400.0, snowLine + 650.0, v_ElevMeters);
    if (absLatDeg > 66.0) {
        snowMask = max(snowMask, smoothstep(64.0, 71.0, absLatDeg));
    }
    baseCol = mix(baseCol, snow, snowMask * (1.0 - cliffMask * 0.65));
    baseCol *= (1.0 + micro);

    vec3 lit = baseCol * (diffuse + 0.12 * hemi);
    // Crisp distant aerial haze (keep nearby hills & valleys rich and clear!)
    float haze = smoothstep(650.0, u_SkirtRadius * 1.15, dist) * 0.30;
    lit = mix(lit, vec3(0.44, 0.66, 0.88) * dayTerm, haze);
    FragColor = vec4(lit, finalAlpha);
}
