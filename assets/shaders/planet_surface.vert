#version 460 core

layout(location = 0) in vec3 a_Pos;
layout(location = 1) in vec3 a_Normal;
layout(location = 2) in float a_PaintDirt;
layout(location = 3) in float a_WaterDepth;
layout(location = 4) in vec2 a_FlowVel;
layout(location = 5) in vec2 a_Climate;

uniform mat4 u_ViewProj;
uniform vec3 u_PatchOffset;   // anchorWorld - floatingOrigin (f64->f32, zero jitter!)
uniform vec3 u_PlanetCenter;  // -floatingOrigin (used only for radial direction/latitude)

out vec3 v_RelPos;
out vec3 v_RadialDir;
out vec3 v_Normal;
out float v_PaintDirt;
out float v_ElevMeters;
out float v_DistFromAnchor;
out float v_IsSkirt;
out vec2 v_Climate;

void main() {
    vec3 relPos = u_PatchOffset + a_Pos;
    v_RelPos = relPos;
    v_RadialDir = normalize(relPos - u_PlanetCenter);
    v_Normal = normalize(a_Normal);
    v_PaintDirt = a_PaintDirt;
    v_ElevMeters = a_WaterDepth;
    v_DistFromAnchor = a_FlowVel.x;
    v_IsSkirt = a_FlowVel.y;
    v_Climate = a_Climate;
    gl_Position = u_ViewProj * vec4(relPos, 1.0);
}
