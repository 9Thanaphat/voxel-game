#version 460 core

in vec3 v_WorldPos;
in vec3 v_Normal;
in vec3 v_Color;
in float v_Ao;
in vec3 v_BlockLight;
in float v_SkyLight;
in float v_Emissive;

uniform vec3 u_CameraPos;
uniform vec3 u_SkyColor;
uniform vec3 u_SunDir;
uniform float u_SunIntensity;
uniform float u_FogStart;
uniform float u_FogEnd;
uniform float u_Alpha;

out vec4 o_FragColor;

void main() {
    vec3 sunDir = normalize(u_SunDir);
    float ndl = max(dot(v_Normal, sunDir), 0.0);

    // Directional + hemisphere shading modulated by per-voxel skylight & day/night sun intensity
    float hemi = 0.5 * v_Normal.y + 0.5;
    vec3 skyAmbient = mix(vec3(0.32, 0.36, 0.44), vec3(0.62, 0.72, 0.84), hemi);
    vec3 sunDirect = vec3(1.0, 0.96, 0.88) * ndl * 0.65;
    vec3 skyLightTerm = (skyAmbient + sunDirect) * v_SkyLight * u_SunIntensity;

    // Colored RGB block light (torches/lamps): subtle directional wrap so cave faces keep depth
    float caveFaceShade = mix(0.84, 1.0, hemi);
    vec3 blockLightTerm = v_BlockLight * 1.15 * caveFaceShade;

    // Screen-like combination: dark caves show pure colored light, sunlit areas still receive colored tint
    vec3 combinedLight = max(vec3(0.025), 1.0 - (1.0 - min(skyLightTerm, vec3(1.0))) * (1.0 - min(blockLightTerm, vec3(1.0))));
    vec3 lit = v_Color * combinedLight * v_Ao;

    // Self-illuminated lamp blocks stay bright and vibrant
    lit = mix(lit, v_Color * 1.15, v_Emissive * 0.85);

    // Distance fog blending smoothly into current sky color
    float dist = length(u_CameraPos - v_WorldPos);
    float fogSpan = max(u_FogEnd - u_FogStart, 1.0);
    float fogFactor = clamp((dist - u_FogStart) / fogSpan, 0.0, 1.0);
    vec3 finalColor = mix(lit, u_SkyColor, fogFactor * fogFactor);

    o_FragColor = vec4(finalColor, u_Alpha);
}
