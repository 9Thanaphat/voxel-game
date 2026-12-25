#version 460 core

layout(location = 0) in vec3 a_Pos;
layout(location = 1) in vec3 a_Normal;
layout(location = 2) in float a_PaintDirt;
layout(location = 3) in float a_WaterDepth;
layout(location = 4) in vec2 a_FlowVel;
layout(location = 5) in vec2 a_Climate;

uniform mat4 u_ViewProj;
uniform vec3 u_PlanetOffset;

out vec3 v_RelPos;
out vec3 v_RadialDir;
out vec3 v_Normal;
out float v_PaintDirt;
out float v_ElevOrDepth;
out vec2 v_Climate;

void main() {
    // Vertices are already camera-relative f32 (zero jitter @ 6,371 km).
    // u_PlanetOffset holds the planet center relative to floatingOrigin for exact radial direction.
    v_RelPos = a_Pos;
    v_RadialDir = normalize(a_Pos - u_PlanetOffset);
    v_Normal = normalize(a_Normal);
    v_PaintDirt = a_PaintDirt;
    v_ElevOrDepth = a_WaterDepth;
    v_Climate = a_Climate;
    gl_Position = u_ViewProj * vec4(a_Pos, 1.0);
}
