#version 460 core

in vec3 v_WorldPos;
in vec3 v_Normal;
in vec3 v_Color;

uniform vec3 u_CameraPos;
uniform vec3 u_SkyColor;
uniform vec3 u_SunDir;
uniform float u_SunIntensity;
uniform float u_FogStart;
uniform float u_FogEnd;

layout(binding = 0) uniform sampler2D u_NearMask;
uniform ivec2 u_MaskOriginChunk;
uniform int u_MaskSize;

out vec4 o_FragColor;

void main() {
    // Discard pixels covered by fully loaded & meshed near 3D chunks (zero Z-fighting)
    ivec2 chunkXZ = ivec2(floor(v_WorldPos.xz / 16.0));
    ivec2 maskUV = chunkXZ - u_MaskOriginChunk;
    if (maskUV.x >= 0 && maskUV.y >= 0 && maskUV.x < u_MaskSize && maskUV.y < u_MaskSize) {
        if (texelFetch(u_NearMask, maskUV, 0).r > 0.5) {
            discard;
        }
    }

    vec3 sunDir = normalize(u_SunDir);
    float ndl = max(dot(v_Normal, sunDir), 0.0);
    float hemi = 0.5 * v_Normal.y + 0.5;

    vec3 skyAmbient = mix(vec3(0.32, 0.36, 0.44), vec3(0.62, 0.72, 0.84), hemi);
    vec3 sunDirect = vec3(1.0, 0.96, 0.88) * ndl * 0.65;
    vec3 skyLightTerm = max(vec3(0.025), (skyAmbient + sunDirect) * u_SunIntensity);

    vec3 lit = v_Color * min(skyLightTerm, vec3(1.0));

    float dist = length(u_CameraPos - v_WorldPos);
    float fogSpan = max(u_FogEnd - u_FogStart, 1.0);
    float fogFactor = clamp((dist - u_FogStart) / fogSpan, 0.0, 1.0);
    vec3 finalColor = mix(lit, u_SkyColor, fogFactor * fogFactor);

    o_FragColor = vec4(finalColor, 1.0);
}
