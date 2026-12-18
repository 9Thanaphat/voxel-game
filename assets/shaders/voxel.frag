#version 460 core

in vec3 v_WorldPos;
in vec3 v_Normal;
in vec3 v_Color;
in float v_Ao;

uniform vec3 u_CameraPos;
uniform vec3 u_SkyColor;
uniform float u_Alpha;

out vec4 o_FragColor;

void main() {
    vec3 sunDir = normalize(vec3(0.55, 0.80, 0.35));
    float ndl = max(dot(v_Normal, sunDir), 0.0);

    // Hemisphere ambient + directional sun + subtle face shading
    float hemi = 0.5 * v_Normal.y + 0.5;
    vec3 ambient = mix(vec3(0.28, 0.30, 0.36), vec3(0.52, 0.62, 0.74), hemi);
    vec3 sunLight = vec3(1.0, 0.96, 0.88) * ndl * 0.72;

    vec3 lit = v_Color * (ambient + sunLight) * v_Ao;

    // Gentle distance fog blending into sky
    float dist = length(u_CameraPos - v_WorldPos);
    float fogFactor = clamp((dist - 55.0) / 140.0, 0.0, 1.0);
    vec3 finalColor = mix(lit, u_SkyColor, fogFactor * fogFactor);

    o_FragColor = vec4(finalColor, u_Alpha);
}
