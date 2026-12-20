#version 460 core

layout(location = 0) in uvec2 a_Packed;

uniform mat4 u_LightSpace;
uniform vec3 u_ChunkOrigin;

void main() {
    uint d0 = a_Packed.x;
    uint lx =  d0        & 31u;
    uint ly = (d0 >> 5u) & 31u;
    uint lz = (d0 >> 10u) & 31u;
    uint flags = (d0 >> 28u) & 15u;

    vec3 localPos = vec3(float(lx), float(ly), float(lz));
    if (flags == 1u) {
        localPos.y -= 0.20;
    } else if (flags == 2u) {
        localPos.y -= 0.50;
    } else if (flags == 3u) {
        localPos.y -= 0.75;
    } else if (flags == 4u) {
        localPos.y -= 0.25;
    } else if (flags == 5u) {
        int rawFixed = int(a_Packed.y) >> 16;
        localPos.y += float(rawFixed) / 256.0;
    }
    gl_Position = u_LightSpace * vec4(u_ChunkOrigin + localPos, 1.0);
}
