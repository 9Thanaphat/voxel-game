#version 460 core

in vec2 v_Uv;

layout(binding = 0) uniform sampler2D u_MapTex;

out vec4 o_FragColor;

void main() {
    o_FragColor = texture(u_MapTex, v_Uv);
}
