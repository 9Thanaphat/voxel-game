#version 460 core

in vec2 v_Uv;
in vec4 v_Color;

layout(binding = 0) uniform sampler2D u_FontTex;

out vec4 o_FragColor;

void main() {
    float alpha = texture(u_FontTex, v_Uv).r * v_Color.a;
    if (alpha <= 0.01) {
        discard;
    }
    o_FragColor = vec4(v_Color.rgb, alpha);
}
