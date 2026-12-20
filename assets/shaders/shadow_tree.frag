#version 460 core

in vec2 v_Uv;
in float v_Layer;

uniform int u_IsFoliage;
uniform sampler2DArray u_FoliageArray;

void main() {
    if (u_IsFoliage == 1) {
        // Identical cutout threshold to the main pass -> foliage shadows are dappled.
        if (texture(u_FoliageArray, vec3(v_Uv, v_Layer)).a < 0.45) {
            discard;
        }
    }
    // Depth-only output; color attachment is intentionally absent.
}
