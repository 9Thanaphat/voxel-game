#version 460 core

layout(location = 0) in vec3 a_Pos;

uniform mat4 u_Mvp;

void main() {
    gl_Position = u_Mvp * vec4(a_Pos, 1.0);
}
