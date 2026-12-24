#version 460 core

layout(location = 0) in vec3 a_Pos;
layout(location = 1) in vec3 a_Normal;
layout(location = 2) in float a_PaintDirt;
layout(location = 3) in float a_WaterDepth;
layout(location = 4) in vec2 a_FlowVel;
layout(location = 5) in vec2 a_Climate;

uniform mat4 u_ViewProj;
uniform vec3 u_ChunkOrigin;

out vec3 v_WorldPos;
out vec3 v_Normal;
out float v_PaintDirt;
out float v_WaterDepth;
out vec2 v_FlowVel;
out vec2 v_Climate;

void main() {
    vec3 worldPos = u_ChunkOrigin + a_Pos;
    v_WorldPos = worldPos;
    v_Normal = normalize(a_Normal);
    v_PaintDirt = a_PaintDirt;
    v_WaterDepth = a_WaterDepth;
    v_FlowVel = a_FlowVel;
    v_Climate = a_Climate;
    gl_Position = u_ViewProj * vec4(worldPos, 1.0);
}
