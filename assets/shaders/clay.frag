#version 460 core

in vec3 vWorldPos;
in vec3 vNormal;
in float vExcess;

uniform vec3 uBaseColor;
uniform float uAlpha;
uniform vec3 uCameraPos;
uniform vec3 uSkyColor;
uniform vec3 uSunDir;
uniform float uSunIntensity;
uniform float uFogStart;
uniform float uFogEnd;

out vec4 fragColor;

void main() {
    vec3 n = normalize(vNormal);
    vec3 sun = normalize(uSunDir);
    vec3 viewDir = normalize(uCameraPos - vWorldPos);
    float ndl = max(dot(n, sun), 0.0);
    float hemi = 0.5 + 0.5 * n.y;
    vec3 halfVec = normalize(sun + viewDir);
    float spec = pow(max(dot(n, halfVec), 0.0), 22.0) * 0.14; // Subtle wet-clay sheen

    // Blend base wet-clay tone toward warning red on excess sculpted regions
    vec3 excessColor = vec3(0.86, 0.24, 0.20);
    vec3 albedo = mix(uBaseColor, excessColor, clamp(vExcess * 0.85, 0.0, 0.85));

    vec3 lit = albedo * (0.36 + 0.22 * hemi + ndl * 0.68 * uSunIntensity) + vec3(spec);
    float dist = length(vWorldPos - uCameraPos);
    float fog = clamp((dist - uFogStart) / max(uFogEnd - uFogStart, 1.0), 0.0, 1.0);
    vec3 finalCol = mix(lit, uSkyColor, fog);

    fragColor = vec4(finalCol, uAlpha);
}
