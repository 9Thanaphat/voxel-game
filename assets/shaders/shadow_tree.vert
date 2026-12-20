#version 460 core

layout(location = 0) in vec3 a_Pos;
layout(location = 1) in vec3 a_Extra;

layout(location = 3) in vec4 a_I0;
layout(location = 4) in vec4 a_I1;
layout(location = 5) in vec4 a_I2;
layout(location = 6) in vec4 a_I3;
layout(location = 7) in vec4 a_I4;

uniform mat4 u_LightSpace;
uniform float u_TimeSec;
uniform int u_IsFoliage;

out vec2 v_Uv;
out float v_Layer;

void main() {
    vec3 worldPos;
    v_Uv = vec2(0.0);
    v_Layer = 0.0;

    if (u_IsFoliage == 0) {
        vec3 rawStart = a_I0.xyz;
        vec3 end = a_I1.xyz;
        vec3 axis = end - rawStart;
        float rawLen = length(axis);
        vec3 up = (rawLen > 1e-4) ? (axis / rawLen) : vec3(0.0, 1.0, 0.0);

        float jointSink = a_I0.w * 0.45;
        vec3 start = rawStart - up * jointSink;
        float len = rawLen + jointSink;

        vec3 helper = (abs(up.y) > 0.92) ? vec3(1.0, 0.0, 0.0) : vec3(0.0, 1.0, 0.0);
        vec3 right = normalize(cross(up, helper));
        vec3 forward = normalize(cross(right, up));

        float tAxis = clamp(a_Pos.y, 0.0, 1.0);
        float radial = mix(a_I0.w, a_I1.w, tAxis);
        vec3 local = right * (a_Pos.x * radial) +
                     up * (a_Pos.y * len) +
                     forward * (a_Pos.z * radial);

        float phase = a_I2.w * 6.28318530718;
        float thinness = clamp(1.0 - a_I0.w * 3.2, 0.0, 1.0);
        float tipWeight = max(a_Pos.y, 0.0) * thinness;
        local.x += sin(u_TimeSec * 1.15 + phase) * 0.045 * tipWeight;
        local.z += cos(u_TimeSec * 0.90 + phase * 1.31) * 0.035 * tipWeight;
        worldPos = start + local;
    } else {
        vec3 center = a_I0.xyz;
        float radius = max(a_I0.w, 1e-4);
        vec3 crown = a_I1.xyz;
        float rotation = a_I1.w;
        float variant = a_I4.z;

        vec3 aspect = (a_I4.y > 0.5) ? vec3(2.05, 1.65, 2.05) : vec3(1.92, 1.72, 1.92);
        vec3 local = a_Pos * (radius * aspect);

        float tilt = (mod(variant, 3.0) - 1.0) * 0.14;
        float ct = cos(tilt);
        float st = sin(tilt);
        local = vec3(local.x, ct * local.y - st * local.z, st * local.y + ct * local.z);

        float c = cos(rotation);
        float s = sin(rotation);
        local = vec3(c * local.x + s * local.z, local.y, -s * local.x + c * local.z);

        float phase = a_I4.x * 6.28318530718;
        float heightWeight = clamp((center.y - crown.y) * 0.16 + 1.0, 0.55, 1.45);
        float flutter = sin(u_TimeSec * 2.35 + phase * 1.9 + a_Pos.x * 2.2) * 0.018;
        vec3 sway = vec3(
            sin(u_TimeSec * 1.25 + phase) * 0.075 * heightWeight + flutter,
            flutter * 0.4,
            cos(u_TimeSec * 1.02 + phase * 1.17) * 0.058 * heightWeight);
        worldPos = center + local + sway;

        vec2 uv = a_Extra.xy;
        if (mod(variant, 2.0) >= 0.9) {
            uv.x = 1.0 - uv.x;
        }
        v_Uv = uv;
        v_Layer = a_I4.y;
    }

    gl_Position = u_LightSpace * vec4(worldPos, 1.0);
}
