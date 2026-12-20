#version 460 core

layout(location = 0) in vec3 a_Pos;

uniform mat4 u_LightSpace;
uniform vec3 u_ChunkOrigin;

void main() {
    gl_Position = u_LightSpace * vec4(u_ChunkOrigin + a_Pos, 1.0);
}
