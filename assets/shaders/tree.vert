#version 460 core

// Per-vertex data is interpreted by u_IsFoliage:
//   branch:    a_Extra.xyz = smooth cylindrical radial normal
//   foliage:   a_Extra.xy  = texture UV, a_Normal = card plane normal
layout(location = 0) in vec3 a_Pos;
layout(location = 1) in vec3 a_Extra;
layout(location = 2) in vec3 a_Normal;

// Instance data shared by both tree draw calls:
//   branch:    I0=start+radius0, I1=end+radius1, I2=bark color+phase, I3=light
//   foliage:   I0=center+radius, I1=crownCenter+rotation, I2=tint+shade, I3=light, I4=phase+layer+variant+growth
layout(location = 3) in vec4 a_I0;
layout(location = 4) in vec4 a_I1;
layout(location = 5) in vec4 a_I2;
layout(location = 6) in vec4 a_I3;
layout(location = 7) in vec4 a_I4;
layout(location = 8) in vec4 a_I5;

uniform mat4 u_ViewProj;
uniform float u_TimeSec;
uniform int u_IsFoliage;

out vec3 v_WorldPos;
out vec3 v_Normal;
out vec3 v_Color;
out vec3 v_BlockLight;
out float v_SkyLight;
out vec2 v_Uv;
out float v_Shade;
out float v_Layer;
flat out vec4 v_Chop;
flat out vec4 v_Chop2;
flat out vec3 v_TrunkXZR;

void main() {
    vec3 worldPos;
    vec3 worldNormal;

    if (u_IsFoliage == 0) {
        vec3 rawStart = a_I0.xyz;
        vec3 end = a_I1.xyz;
        vec3 axis = end - rawStart;
        float rawLen = length(axis);
        vec3 up = (rawLen > 1e-4) ? (axis / rawLen) : vec3(0.0, 1.0, 0.0);

        // Extend branch base slightly backward into parent joint so angled bends never show wedge gaps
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

        // Subtle wind sway only on thinner outer limbs/twigs; thick trunk stays rooted
        float phase = a_I2.w * 6.28318530718;
        float thinness = clamp(1.0 - a_I0.w * 3.2, 0.0, 1.0);
        float tipWeight = max(a_Pos.y, 0.0) * thinness;
        local.x += sin(u_TimeSec * 1.15 + phase) * 0.045 * tipWeight;
        local.z += cos(u_TimeSec * 0.90 + phase * 1.31) * 0.035 * tipWeight;

        worldPos = start + local;
        worldNormal = normalize(right * a_Extra.x + up * a_Extra.y + forward * a_Extra.z);
        v_Color = a_I2.rgb;
        v_Uv = vec2(a_Pos.x, a_Pos.y);
        v_Shade = clamp(0.78 + 0.22 * tAxis, 0.75, 1.0);
        v_Layer = 0.0;
        v_Chop = a_I4;
        v_Chop2 = a_I5;
        v_TrunkXZR = vec3(0.5 * (rawStart.x + end.x), 0.5 * (rawStart.z + end.z), max(0.5 * (a_I0.w + a_I1.w), 0.08));
    } else {
        vec3 center = a_I0.xyz;
        float radius = max(a_I0.w, 1e-4);
        vec3 crown = a_I1.xyz;
        float rotation = a_I1.w;
        float variant = a_I4.z;

        // Slightly broader horizontal spread than vertical height for natural bough layering
        vec3 aspect = (a_I4.y > 0.5) ? vec3(2.05, 1.65, 2.05) : vec3(1.92, 1.72, 1.92);
        vec3 local = a_Pos * (radius * aspect);

        // Gentle per-variant pitch tilt breaks up horizontal alignment across clusters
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

        // Blend spherical whole-crown normal with local puff normal so sub-canopy lobes
        // read with distinct painterly volume while completely hiding X-card seams.
        vec3 crownDir = (worldPos - crown) + vec3(0.0, 0.55, 0.0);
        vec3 puffDir = local + vec3(0.0, radius * 0.45, 0.0);
        vec3 blended = normalize(crownDir + 1e-4) * 0.62 + normalize(puffDir + 1e-4) * 0.38;
        worldNormal = normalize(blended);

        vec2 uv = a_Extra.xy;
        if (mod(variant, 2.0) >= 0.9) {
            uv.x = 1.0 - uv.x;
        }

        v_Color = a_I2.rgb;
        v_Uv = uv;
        v_Shade = a_I2.a;
        v_Layer = a_I4.y;
        v_Chop = vec4(0.0);
        v_TrunkXZR = vec3(0.0);
    }

    v_WorldPos = worldPos;
    v_Normal = normalize(worldNormal);
    v_BlockLight = a_I3.rgb;
    v_SkyLight = a_I3.a;
    gl_Position = u_ViewProj * vec4(worldPos, 1.0);
}
