#version 460 core

layout(location = 0) in vec2 a_PosPx;
layout(location = 1) in vec2 a_Uv;
layout(location = 2) in vec4 a_Color;

uniform vec2 u_Viewport;

out vec2 v_Uv;
out vec4 v_Color;

void main() {
    // Pixel coordinates (origin top-left, +X right, +Y down) -> OpenGL NDC
    vec2 ndc = vec2(
        (a_PosPx.x / u_Viewport.x) * 2.0 - 1.0,
        1.0 - (a_PosPx.y / u_Viewport.y) * 2.0
    );
    v_Uv = a_Uv;
    v_Color = a_Color;
    gl_Position = vec4(ndc, 0.0, 1.0);
}
