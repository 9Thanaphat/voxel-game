#version 460 core

in vec3 vWorldPos;
in vec3 vNormal;
in vec2 vUv;

uniform sampler2D uTexture;
uniform vec3 uCameraPos;
uniform vec3 uSkyColor;
uniform vec3 uSunDir;
uniform float uSunIntensity;
uniform float uFogStart;
uniform float uFogEnd;
uniform float uSkyLight;
uniform float uBlockLight;

out vec4 fragColor;

void main() {
    vec4 tex = texture(uTexture, vUv);
    if (tex.a < 0.25) {
        discard;
    }

    vec3 n = normalize(vNormal);
    vec3 sunDir = normalize(uSunDir);
    float ndl = max(dot(n, sunDir), 0.0);
    float hemi = 0.5 + 0.5 * n.y;

    float ambient = (0.34 + 0.22 * hemi) * max(uSkyLight, 0.18) + uBlockLight * 0.45;
    float sun = ndl * 0.72 * uSunIntensity * max(uSkyLight, 0.12);
    vec3 lit = tex.rgb * min(ambient + sun, 1.18);

    float dist = length(vWorldPos - uCameraPos);
    float fogFactor = clamp((dist - uFogStart) / max(uFogEnd - uFogStart, 1.0), 0.0, 1.0);
    vec3 finalColor = mix(lit, uSkyColor, fogFactor);

    fragColor = vec4(finalColor, 1.0);
}
