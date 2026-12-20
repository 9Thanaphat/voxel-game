#version 460 core

layout(location = 0) in vec3 a_Pos;
layout(location = 1) in vec2 a_Uv;
layout(location = 2) in float a_Steepness;
layout(location = 3) in float a_EdgeFade;

uniform mat4 u_ViewProj;

out vec3 v_WorldPos;
out vec2 v_Uv;
out float v_Steepness;
out float v_EdgeFade;

void main() {
    v_WorldPos = a_Pos;
    v_Uv = a_Uv;
    v_Steepness = a_Steepness;
    v_EdgeFade = a_EdgeFade;
    gl_Position = u_ViewProj * vec4(a_Pos, 1.0);
}
