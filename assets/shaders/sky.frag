#version 460 core
in vec2 v_Ndc;
uniform mat4 u_InverseViewProj;
uniform vec3 u_CameraPos;
uniform vec3 u_SunDir;
uniform vec3 u_SkyColor;
uniform int u_Night;
out vec4 o_FragColor;
void main() {
    vec4 farPoint = u_InverseViewProj * vec4(v_Ndc, 1.0, 1.0);
    vec3 ray = normalize(farPoint.xyz / farPoint.w - u_CameraPos);
    float horizon = pow(1.0 - clamp(ray.y, 0.0, 1.0), 3.0);
    vec3 color = mix(u_SkyColor * vec3(0.65, 0.79, 0.96), u_SkyColor, horizon);
    if (u_Night == 0) {
        float alignment = clamp(dot(ray, normalize(u_SunDir)), -1.0, 1.0);
        float glow = pow(max(alignment, 0.0), 48.0);
        float halo = pow(max(alignment, 0.0), 500.0);
        float disc = smoothstep(0.99935, 0.99948, alignment);
        color += vec3(1.0, 0.66, 0.30) * (0.35 * glow + 0.5 * halo);
        color = mix(color, vec3(1.0, 0.95, 0.76), disc);
    }
    o_FragColor = vec4(color, 1.0);
}
