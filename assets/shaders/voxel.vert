#version 460 core

layout(location = 0) in uvec2 a_Packed;

uniform mat4 u_ViewProj;
uniform vec3 u_ChunkOrigin;

out vec3 v_WorldPos;
out vec3 v_Normal;
out vec3 v_Color;
out float v_Ao;
out vec3 v_BlockLight;
out float v_SkyLight;
out float v_Emissive;
out float v_IsGrassTop;
out float v_IsSmooth;

const vec3 kNormals[6] = vec3[6](
    vec3( 1.0,  0.0,  0.0), // 0: +X
    vec3(-1.0,  0.0,  0.0), // 1: -X
    vec3( 0.0,  1.0,  0.0), // 2: +Y
    vec3( 0.0, -1.0,  0.0), // 3: -Y
    vec3( 0.0,  0.0,  1.0), // 4: +Z
    vec3( 0.0,  0.0, -1.0)  // 5: -Z
);

const float kAoCurve[4] = float[4](0.48, 0.68, 0.85, 1.0);

float lightCurve(uint level) {
    float n = float(level) / 15.0;
    return pow(n, 1.45);
}

vec3 blockColor(uint blockId, uint face) {
    // 1:Grass, 2:Dirt, 3:Stone, 4:Sand, 5:Water, 6:Wood, 7:Leaves, 8:Snow
    // 9:LampWarm, 10:LampBlue, 11:LampGreen, 12:LampPurple, 13:LampRed
    // 14:DeepStone, 15:Gravel, 16:Ice, 17:Bedrock, 18:MineShaft, 19:OreCopper, 20:OreIron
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
    if (blockId == 9u)  return vec3(1.00, 0.78, 0.38); // Warm Lamp
    if (blockId == 10u) return vec3(0.35, 0.82, 1.00); // Blue Lamp
    if (blockId == 11u) return vec3(0.35, 1.00, 0.48); // Green Lamp
    if (blockId == 12u) return vec3(0.86, 0.42, 1.00); // Purple Lamp
    if (blockId == 13u) return vec3(1.00, 0.34, 0.32); // Red Lamp
    if (blockId == 14u) return vec3(0.30, 0.32, 0.37); // Deep Stone
    if (blockId == 15u) return vec3(0.57, 0.55, 0.52); // Gravel
    if (blockId == 16u) return vec3(0.66, 0.86, 0.96); // Ice
    if (blockId == 17u) return vec3(0.14, 0.14, 0.17); // Bedrock
    if (blockId == 18u) {                              // Mine Shaft Portal
        return (face == 2u) ? vec3(0.95, 0.72, 0.25) : vec3(0.42, 0.26, 0.14);
    }
    if (blockId == 19u) return vec3(0.84, 0.46, 0.22); // Copper Ore
    if (blockId == 20u) return vec3(0.76, 0.34, 0.32); // Iron Ore
    if (blockId == 21u) return vec3(0.18, 0.18, 0.21); // Coal
    if (blockId == 22u) return vec3(0.56, 0.72, 0.74); // Tin Ore
    if (blockId == 23u) return vec3(0.82, 0.88, 0.96); // Silver Ore
    if (blockId == 24u) return vec3(0.96, 0.82, 0.24); // Gold Ore
    if (blockId == 25u) return vec3(0.62, 0.47, 0.38); // Clay
    if (blockId == 26u) return vec3(0.12, 0.11, 0.11); // Charcoal
    if (blockId == 27u) return vec3(0.36, 0.24, 0.14); // Farmland (dry)
    if (blockId == 28u) return vec3(0.20, 0.13, 0.08); // Farmland (wet)
    return vec3(1.0, 0.0, 1.0);
}

void main() {
    uint d0 = a_Packed.x;
    uint d1 = a_Packed.y;

    uint lx      =  d0        & 31u;
    uint ly      = (d0 >> 5u) & 31u;
    uint lz      = (d0 >> 10u) & 31u;
    uint face    = (d0 >> 15u) & 7u;
    uint ao      = (d0 >> 18u) & 3u;
    uint blockId = ((d0 >> 20u) & 255u) & 31u; // strip height-step & smooth bits (5..7)
    uint flags   = (d0 >> 28u) & 15u;

    uint lr   =  d1        & 15u;
    uint lg   = (d1 >> 4u) & 15u;
    uint lb   = (d1 >> 8u) & 15u;
    uint lsky = (d1 >> 12u) & 15u;

    vec3 localPos = vec3(float(lx), float(ly), float(lz));
    if (flags == 1u) {
        localPos.y -= 0.20;
    } else if (flags == 5u) {
        int rawFixed = int(d1) >> 16;
        localPos.y += float(rawFixed) / 256.0;
    }
    vec3 worldPos = u_ChunkOrigin + localPos;

    v_WorldPos = worldPos;
    v_Normal = kNormals[min(face, 5u)];
    v_Color = blockColor(blockId, face);
    v_Ao = kAoCurve[ao];
    v_BlockLight = vec3(lightCurve(lr), lightCurve(lg), lightCurve(lb));
    v_SkyLight = lightCurve(lsky);
    v_Emissive = ((blockId >= 9u && blockId <= 13u) || blockId == 18u) ? 1.0 : 0.0;
    v_IsGrassTop = (blockId == 1u && face == 2u) ? 1.0 : 0.0;
    v_IsSmooth = (flags == 5u) ? 1.0 : 0.0;

    gl_Position = u_ViewProj * vec4(worldPos, 1.0);
}
