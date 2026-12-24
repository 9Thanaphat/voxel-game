#version 460 core

in vec3 v_WorldPos;
in vec3 v_Normal;
in vec3 v_LocalPos;
in vec3 v_LocalNormal;

uniform sampler2D u_PlayerSkin;
uniform int u_UsePlayerSkin;
uniform int u_SkinNode;
uniform int u_SurfacePattern; // 0 = solid, 1 = voxel bark (with Birch bands), 2 = heartwood rings

uniform vec3 u_Color;
uniform vec3 u_CameraPos;
uniform vec3 u_SkyColor;
uniform vec3 u_SunDir;
uniform float u_SunIntensity;
uniform float u_FogStart;
uniform float u_FogEnd;
uniform vec3 u_BlockLight;
uniform float u_SkyLight;
uniform mat4 u_LightSpace;
uniform sampler2DShadow u_ShadowMap;
uniform int u_ShadowsEnabled;

out vec4 o_FragColor;

vec3 playerSkinColor() {
    vec3 p=v_LocalPos, n=v_LocalNormal;
    int face=0;
    vec2 uv;
    if (n.x > 0.5) { face=0; uv=vec2(0.5-p.z,p.y); }
    else if (n.x < -0.5) { face=1; uv=vec2(p.z+0.5,p.y); }
    else if (n.y > 0.5) { face=2; uv=vec2(p.x+0.5,0.5-p.z); }
    else if (n.y < -0.5) { face=3; uv=vec2(p.x+0.5,p.z+0.5); }
    else if (n.z > 0.5) { face=4; uv=vec2(p.x+0.5,p.y); }
    else { face=5; uv=vec2(0.5-p.x,p.y); }
    ivec2 pixel=clamp(ivec2(floor(uv*16.0)),ivec2(0),ivec2(15));
    vec4 sampled=texelFetch(u_PlayerSkin,ivec2(face*16,u_SkinNode*16)+pixel,0);
    return sampled.a > 0.0 ? sampled.rgb : u_Color;
}

vec3 acesToneMap(vec3 x) {
    const float a = 2.51;
    const float b = 0.03;
    const float c = 2.43;
    const float d = 0.59;
    const float e = 0.14;
    return clamp((x * (a * x + b)) / (x * (c * x + d) + e), 0.0, 1.0);
}

float computeShadow(vec3 worldPos, vec3 normal, vec3 sunDir) {
    if (u_ShadowsEnabled == 0 || u_SkyLight <= 0.02) {
        return 1.0;
    }

    vec4 lightClip = u_LightSpace * vec4(worldPos + normal * 0.05, 1.0);
    vec3 proj = lightClip.xyz / lightClip.w;
    proj = proj * 0.5 + 0.5;
    if (proj.z > 1.0 || proj.x < 0.0 || proj.x > 1.0 || proj.y < 0.0 || proj.y > 1.0) {
        return 1.0;
    }
    vec2 edgeDist = min(proj.xy, 1.0 - proj.xy);
    float edgeFade = smoothstep(0.0, 0.08, min(edgeDist.x, edgeDist.y));
    float ndl = max(dot(normal, sunDir), 0.0);
    float bias = max(0.0028 * (1.0 - ndl), 0.0008);
    float pcf = texture(u_ShadowMap, vec3(proj.xy, proj.z - bias));
    return mix(1.0, pcf, edgeFade);
}

void main() {
    vec3 n = normalize(v_Normal);
    vec3 sunDir = normalize(u_SunDir);
    float ndl = max(dot(n, sunDir), 0.0);
    float shadow = (ndl > 0.0) ? computeShadow(v_WorldPos, n, sunDir) : 0.0;

    float hemi = 0.5 * n.y + 0.5;
    vec3 shadowCool = mix(vec3(0.11, 0.22, 0.38), vec3(0.26, 0.48, 0.62), hemi);
    float sunHeight = clamp(sunDir.y, 0.0, 1.0);
    vec3 sunTint = mix(vec3(1.28, 0.62, 0.42), vec3(1.16, 0.95, 0.74), smoothstep(0.12, 0.58, sunHeight));
    vec3 sunDirect = sunTint * ndl * (0.14 + 0.86 * shadow) * 1.05;
    vec3 skyLightTerm = (shadowCool + sunDirect) * u_SkyLight * u_SunIntensity;

    float caveFaceShade = mix(0.82, 1.0, hemi);
    vec3 blockLightTerm = u_BlockLight * 1.35 * caveFaceShade;

    vec3 combinedLight = max(vec3(0.025), skyLightTerm + blockLightTerm);
    vec3 surfaceColor = u_UsePlayerSkin != 0 ? playerSkinColor() : u_Color;
    if (u_UsePlayerSkin == 0 && u_SurfacePattern == 1) {
        // Crisp local-space pixel bark grain (stays locked to rolling logs!) + Birch dark bands
        vec3 vp = floor(v_LocalPos * 16.0 + 0.0005) / 16.0;
        float h = fract(sin(dot(vp, vec3(12.9898, 78.233, 37.719))) * 43758.5453);
        float col = fract(sin(dot(floor(vp.xz * 16.0), vec2(41.1, 17.3)) + floor(vp.y * 8.0) * 3.1) * 12345.67);
        float shade = mix(0.84, 1.12, floor(col * 4.0) / 3.0) * mix(0.92, 1.06, floor(h * 3.0) / 2.0);
        surfaceColor = u_Color * shade;
        if (u_Color.r > 0.72 && u_Color.g > 0.70) {
            float band = fract(sin(vp.y * 7.5 + sin(vp.x * 2.1 + vp.z * 2.3)) * 437.5);
            float knot = fract(sin(dot(vp.xz * 4.2 + vp.y * 5.0, vec2(12.7, 31.3))) * 913.1);
            float darkBand = step(0.68, band) * step(0.38, knot);
            surfaceColor = mix(surfaceColor, vec3(0.18, 0.16, 0.15), darkBand * 0.85);
        }
    } else if (u_UsePlayerSkin == 0 && u_SurfacePattern == 2) {
        // Crisp pixelated wood growth rings (matching the voxel art style!)
        vec3 qp = floor(v_LocalPos * 20.0 + 0.0005) / 20.0;
        float r = max(abs(qp.x), abs(qp.z)) * 0.55 + length(qp.xz) * 0.45;
        float pxJitter = fract(sin(dot(qp.xz, vec2(12.9898, 78.233))) * 43758.5453);
        float ring = 0.5 + 0.5 * sin(r * 42.0);
        float steppedRing = floor(ring * 2.999) / 2.0; // Discrete crisp pixel rings
        float pixShade = mix(0.93, 1.06, floor(pxJitter * 3.0) / 2.0);
        surfaceColor = u_Color * mix(0.76, 1.08, steppedRing) * pixShade;
    }
    vec3 graded = acesToneMap(surfaceColor * combinedLight * 1.12);
    float luma = dot(graded, vec3(0.2126, 0.7152, 0.0722));
    graded = clamp(mix(vec3(luma), graded, 1.14), 0.0, 1.0);

    vec3 viewVec = v_WorldPos - u_CameraPos;
    float dist = length(viewVec);
    vec3 viewDir = (dist > 0.001) ? (viewVec / dist) : vec3(0.0, 0.0, -1.0);
    float fogSpan = max(u_FogEnd - u_FogStart, 1.0);
    float distFog = clamp((dist - u_FogStart * 0.52) / (fogSpan * 1.15), 0.0, 1.0);
    float valleyMist = exp(-max(v_WorldPos.y - 6.0, 0.0) * 0.028) * clamp(dist / max(u_FogEnd * 0.65, 1.0), 0.0, 1.0) * 0.48 * u_SunIntensity;
    float fogFactor = clamp(max(distFog * distFog * 0.95, valleyMist), 0.0, 1.0);

    float sunAlign = pow(max(dot(viewDir, sunDir), 0.0), 2.6);
    vec3 warmHaze = mix(vec3(1.00, 0.56, 0.44), vec3(1.00, 0.82, 0.62), smoothstep(0.15, 0.6, sunHeight));
    vec3 coolMist = mix(u_SkyColor, vec3(0.32, 0.84, 0.86), 0.45 * u_SunIntensity);
    vec3 fogColor = mix(coolMist, warmHaze, sunAlign * 0.78 * u_SunIntensity);
    vec3 finalColor = mix(graded, fogColor, fogFactor);

    o_FragColor = vec4(finalColor, 1.0);
}
