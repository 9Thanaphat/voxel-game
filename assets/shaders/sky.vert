#version 460 core
out vec2 v_Ndc;
void main() {
    vec2 p = vec2((gl_VertexID << 1) & 2, gl_VertexID & 2);
    v_Ndc = p * 2.0 - 1.0;
    gl_Position = vec4(v_Ndc, 0.0, 1.0);
}
