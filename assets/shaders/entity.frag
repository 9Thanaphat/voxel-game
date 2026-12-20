#version 460 core

in vec3 v_WorldPos;
in vec3 v_Normal;

uniform vec3 u_Color;
uniform vec3 u_CameraPos;
uniform vec3 u_SkyColor;
uniform vec3 u_SunDir;
uniform float u_SunIntensity;
uniform float u_FogStart;
uniform float u_FogEnd;
uniform vec3 u_BlockLight;
uniform float u_SkyLight;

out vec4 o_FragColor;

void main() {
    vec3 sunDir = normalize(u_SunDir);
    float ndl = max(dot(v_Normal, sunDir), 0.0);
    float hemi = 0.5 * v_Normal.y + 0.5;

    vec3 skyAmbient = mix(vec3(0.32, 0.36, 0.44), vec3(0.62, 0.72, 0.84), hemi);
    vec3 sunDirect = vec3(1.0, 0.96, 0.88) * ndl * 0.65;
    vec3 skyLightTerm = (skyAmbient + sunDirect) * u_SkyLight * u_SunIntensity;

    float caveFaceShade = mix(0.84, 1.0, hemi);
    vec3 blockLightTerm = u_BlockLight * 1.15 * caveFaceShade;

    vec3 combinedLight = max(
        vec3(0.03),
        1.0 - (1.0 - min(skyLightTerm, vec3(1.0))) * (1.0 - min(blockLightTerm, vec3(1.0))));
    vec3 lit = u_Color * combinedLight;

    float dist = length(u_CameraPos - v_WorldPos);
    float fogSpan = max(u_FogEnd - u_FogStart, 1.0);
    float fogFactor = clamp((dist - u_FogStart) / fogSpan, 0.0, 1.0);
    vec3 finalColor = mix(lit, u_SkyColor, fogFactor * fogFactor);

    o_FragColor = vec4(finalColor, 1.0);
}
