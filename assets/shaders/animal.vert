#version 460 core

layout(location = 0) in vec3 aPos;
layout(location = 1) in vec3 aNormal;
layout(location = 2) in vec2 aUv;
layout(location = 3) in uint aBoneIndex;

uniform mat4 uViewProj;
uniform mat4 uModel;
uniform mat4 uBones[24];

out vec3 vWorldPos;
out vec3 vNormal;
out vec2 vUv;

void main() {
    mat4 bone = uBones[min(aBoneIndex, 23u)];
    vec4 modelPos = bone * vec4(aPos, 1.0);
    vec4 worldPos = uModel * modelPos;
    vWorldPos = worldPos.xyz;

    mat3 nMat = mat3(uModel) * mat3(bone);
    vNormal = normalize(nMat * aNormal);
    vUv = aUv;

    gl_Position = uViewProj * worldPos;
}
