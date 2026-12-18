#version 460 core

layout(location = 0) in vec3 a_Pos;
layout(location = 1) in vec2 a_Uv;

uniform mat4 u_Mvp;

out vec2 v_Uv;

void main() {
    v_Uv = a_Uv;
    gl_Position = u_Mvp * vec4(a_Pos, 1.0);
}
