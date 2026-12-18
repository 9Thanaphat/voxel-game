#version 460 core

layout(location = 0) in uint a_Packed;

uniform mat4 u_ViewProj;
uniform vec3 u_ChunkOrigin;

out vec3 v_WorldPos;
out vec3 v_Normal;
out vec3 v_Color;
out float v_Ao;

const vec3 kNormals[6] = vec3[6](
    vec3( 1.0,  0.0,  0.0), // 0: +X
    vec3(-1.0,  0.0,  0.0), // 1: -X
    vec3( 0.0,  1.0,  0.0), // 2: +Y
    vec3( 0.0, -1.0,  0.0), // 3: -Y
    vec3( 0.0,  0.0,  1.0), // 4: +Z
    vec3( 0.0,  0.0, -1.0)  // 5: -Z
);

const float kAoCurve[4] = float[4](0.48, 0.68, 0.85, 1.0);

vec3 blockColor(uint blockId, uint face) {
    // 1:Grass, 2:Dirt, 3:Stone, 4:Sand, 5:Water, 6:Wood, 7:Leaves, 8:Snow
    if (blockId == 1u) {
        return (face == 2u) ? vec3(0.32, 0.66, 0.26) : vec3(0.49, 0.35, 0.22);
    }
    if (blockId == 2u) return vec3(0.49, 0.35, 0.22);
    if (blockId == 3u) return vec3(0.50, 0.52, 0.55);
    if (blockId == 4u) return vec3(0.86, 0.80, 0.56);
    if (blockId == 5u) return vec3(0.18, 0.48, 0.78);
    if (blockId == 6u) return vec3(0.44, 0.30, 0.18);
    if (blockId == 7u) return vec3(0.20, 0.50, 0.20);
    if (blockId == 8u) return vec3(0.92, 0.95, 0.98);
    return vec3(1.0, 0.0, 1.0);
}

void main() {
    uint lx      =  a_Packed        & 31u;
    uint ly      = (a_Packed >> 5u) & 31u;
    uint lz      = (a_Packed >> 10u) & 31u;
    uint face    = (a_Packed >> 15u) & 7u;
    uint ao      = (a_Packed >> 18u) & 3u;
    uint blockId = (a_Packed >> 20u) & 255u;
    uint flags   = (a_Packed >> 28u) & 15u;

    vec3 localPos = vec3(float(lx), float(ly), float(lz));
    // Bit 0 of flags: lowered liquid surface (water top sits at 0.8 of a block)
    if ((flags & 1u) != 0u) {
        localPos.y -= 0.2;
    }
    vec3 worldPos = u_ChunkOrigin + localPos;

    v_WorldPos = worldPos;
    v_Normal = kNormals[min(face, 5u)];
    v_Color = blockColor(blockId, face);
    v_Ao = kAoCurve[ao];

    gl_Position = u_ViewProj * vec4(worldPos, 1.0);
}
