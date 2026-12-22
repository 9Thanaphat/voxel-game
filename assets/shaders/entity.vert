#version 460 core

layout(location = 0) in vec3 a_Pos;
layout(location = 1) in vec3 a_Normal;

uniform mat4 u_ViewProj;
uniform mat4 u_Model;

out vec3 v_WorldPos;
out vec3 v_Normal;
out vec3 v_LocalPos;
out vec3 v_LocalNormal;

void main() {
    vec4 worldPos = u_Model * vec4(a_Pos, 1.0);
    v_WorldPos = worldPos.xyz;
    v_Normal = normalize(mat3(u_Model) * a_Normal);
    v_LocalPos = a_Pos;
    v_LocalNormal = a_Normal;
    gl_Position = u_ViewProj * worldPos;
}
