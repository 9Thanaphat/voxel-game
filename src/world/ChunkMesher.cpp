#include "world/ChunkMesher.hpp"
#include "world/SmoothTerrain.hpp"

#include <algorithm>
#include <array>
#include <cmath>

namespace voxel {

namespace {

struct Int3 {
    i32 x;
    i32 y;
    i32 z;

    [[nodiscard]] constexpr i32 operator[](i32 axis) const noexcept {
        return axis == 0 ? x : (axis == 1 ? y : z);
    }

    [[nodiscard]] constexpr i32& operator[](i32 axis) noexcept {
        return axis == 0 ? x : (axis == 1 ? y : z);
    }
};

struct FaceAxisSpec {
    u32 faceIndex;
    i32 dAxis;      // Slice normal axis: 0=X, 1=Y, 2=Z
    i32 uAxis;      // (dAxis + 1) % 3
    i32 vAxis;      // (dAxis + 2) % 3  -> guarantees e_u x e_v == +e_d
    i32 normalSign; // +1 or -1
};

// Cyclic (uAxis, vAxis) ensures cross(e_u, e_v) == +e_d for every face.
constexpr std::array<FaceAxisSpec, 6> kFaceAxes = {{
    {0, 0, 1, 2, +1}, // +X: u=Y, v=Z
    {1, 0, 1, 2, -1}, // -X: u=Y, v=Z
    {2, 1, 2, 0, +1}, // +Y: u=Z, v=X
    {3, 1, 2, 0, -1}, // -Y: u=Z, v=X
    {4, 2, 0, 1, +1}, // +Z: u=X, v=Y
    {5, 2, 0, 1, -1}, // -Z: u=X, v=Y
}};

struct MaskCell {
    BlockId block = BlockId::Air;
    std::array<u8, 4> ao{3, 3, 3, 3};               // Order: [00, 10, 11, 01] in (u, v)
    std::array<i16, 4> smoothOffsets{0, 0, 0, 0};   // 1/256 fixed-point Y offsets per corner
    LightSample light = 0;                          // 4-channel Sky+RGB light on this face
    bool lowered = false;                           // True for water surface with air directly above
    bool smooth = false;                            // True when per-corner Y offsets are active
    bool customDiag = false;                        // Explicit quad diagonal split for smooth +Y
    bool flipDiag = false;

    [[nodiscard]] constexpr bool empty() const noexcept { return block == BlockId::Air; }
    [[nodiscard]] constexpr bool operator==(const MaskCell&) const noexcept = default;
};

[[nodiscard]] constexpr u8 computeVertexAo(bool side1, bool side2, bool corner) noexcept {
    if (side1 && side2) {
        return 0U;
    }
    return static_cast<u8>(
        3U - (static_cast<u32>(side1) + static_cast<u32>(side2) + static_cast<u32>(corner)));
}

void pushQuadIndices(std::vector<u32>& indices, u32 base, bool flipDiagonal) {
    if (flipDiagonal) {
        indices.insert(
            indices.end(),
            {base + 1U, base + 2U, base + 3U, base + 3U, base + 0U, base + 1U});
    } else {
        indices.insert(
            indices.end(),
            {base + 0U, base + 1U, base + 2U, base + 2U, base + 3U, base + 0U});
    }
}

void emitGreedySlice(
    std::array<MaskCell, static_cast<std::size_t>(kChunkArea)>& mask,
    const FaceAxisSpec& spec,
    i32 slice,
    bool isWaterPass,
    std::vector<PackedVoxelVertex>& outVerts,
    std::vector<u32>& outIndices) {
    const i32 planeCoord = (spec.normalSign > 0) ? (slice + 1) : slice;

    for (i32 v = 0; v < kChunkSize; ++v) {
        for (i32 u = 0; u < kChunkSize;) {
            const MaskCell cell = mask[static_cast<std::size_t>(u + v * kChunkSize)];
            if (cell.empty()) {
                ++u;
                continue;
            }

            // Determine safe merge axes:
            // - Opaque: preserve exact linear AO interpolation (no merge across varying AO axis)
            // - Lowered water side faces: do not merge along Y because top edge sits at y + 0.8
            // - Smooth corner-connected terrain faces: emit 1 quad per cell so corners slope freely
            const bool canMergeU = isWaterPass
                ? (!cell.smooth && !(cell.lowered && spec.uAxis == 1))
                : (!cell.smooth && cell.ao[0] == cell.ao[1] && cell.ao[3] == cell.ao[2]);
            const bool canMergeV = isWaterPass
                ? (!cell.smooth && !(cell.lowered && spec.vAxis == 1))
                : (!cell.smooth && cell.ao[0] == cell.ao[3] && cell.ao[1] == cell.ao[2]);

            // Expand width along u
            i32 w = 1;
            if (canMergeU) {
                while (u + w < kChunkSize &&
                       mask[static_cast<std::size_t>((u + w) + v * kChunkSize)] == cell) {
                    ++w;
                }
            }

            // Expand height along v
            i32 h = 1;
            if (canMergeV) {
                bool done = false;
                while (v + h < kChunkSize && !done) {
                    for (i32 du = 0; du < w; ++du) {
                        if (mask[static_cast<std::size_t>((u + du) + (v + h) * kChunkSize)] != cell) {
                            done = true;
                            break;
                        }
                    }
                    if (!done) {
                        ++h;
                    }
                }
            }

            // Clear consumed mask rectangle
            for (i32 dv = 0; dv < h; ++dv) {
                for (i32 du = 0; du < w; ++du) {
                    mask[static_cast<std::size_t>((u + du) + (v + dv) * kChunkSize)] = MaskCell{};
                }
            }

            struct UvCorner {
                i32 cu;
                i32 cv;
                std::size_t aoIdx;
            };
            const std::array<UvCorner, 4> corners = (spec.normalSign > 0)
                ? std::array<UvCorner, 4>{{
                      {u, v, 0},
                      {u + w, v, 1},
                      {u + w, v + h, 2},
                      {u, v + h, 3},
                  }}
                : std::array<UvCorner, 4>{{
                      {u, v, 0},
                      {u, v + h, 3},
                      {u + w, v + h, 2},
                      {u + w, v, 1},
                  }};

            const auto base = static_cast<u32>(outVerts.size());
            std::array<u32, 4> cornerAo{};

            for (std::size_t i = 0; i < 4; ++i) {
                Int3 pos{0, 0, 0};
                pos[spec.dAxis] = planeCoord;
                pos[spec.uAxis] = corners[i].cu;
                pos[spec.vAxis] = corners[i].cv;

                u32 flags = 0U;
                i16 smoothOffsetFixed = 0;
                if (isWaterPass && cell.smooth) {
                    flags = kVertexFlagSmoothOffset;
                    smoothOffsetFixed = cell.smoothOffsets[corners[i].aoIdx];
                } else if (isWaterPass && cell.lowered) {
                    const bool isTopFace = (spec.dAxis == 1 && spec.normalSign > 0);
                    const bool isTopEdgeU = (spec.uAxis == 1 && corners[i].cu == u + w);
                    const bool isTopEdgeV = (spec.vAxis == 1 && corners[i].cv == v + h);
                    if (isTopFace || isTopEdgeU || isTopEdgeV) {
                        flags = kVertexFlagLoweredLiquid;
                    }
                } else if (cell.smooth) {
                    flags = kVertexFlagSmoothOffset;
                    smoothOffsetFixed = cell.smoothOffsets[corners[i].aoIdx];
                }

                cornerAo[i] = static_cast<u32>(cell.ao[corners[i].aoIdx]);
                outVerts.push_back(packVoxelVertex(
                    static_cast<u32>(pos.x),
                    static_cast<u32>(pos.y),
                    static_cast<u32>(pos.z),
                    spec.faceIndex,
                    cornerAo[i],
                    cell.block,
                    flags,
                    cell.light,
                    smoothOffsetFixed));
            }

            const bool flipDiag = isWaterPass
                ? false
                : (cell.customDiag
                       ? cell.flipDiag
                       : (cornerAo[0] + cornerAo[2] < cornerAo[1] + cornerAo[3]));
            pushQuadIndices(outIndices, base, flipDiag);

            u += w;
        }
    }
}

/// `sample(x, y, z)` returns BlockId, `sampleLight(x, y, z)` returns LightSample,
/// and `isLoaded(x, y, z)` returns whether the chunk containing (x, y, z) is loaded.
template <typename SampleFn, typename SampleLightFn, typename IsLoadedFn, typename WaterMassFn>
[[nodiscard]] ChunkMeshData buildMeshImpl(
    const Chunk& chunk,
    SampleFn&& sample,
    SampleLightFn&& sampleLight,
    IsLoadedFn&& isLoaded,
    WaterMassFn&& sampleWaterMass) {
    ChunkMeshData mesh;
    mesh.vertices.reserve(512);
    mesh.indices.reserve(768);

    // AO occlusion test: crisp opaque cubes and multi-block buried cliff walls cast vertex AO,
    // whereas connected smooth slope surface tiles do not cast fake stair-step contour stripes.
    auto aoOccluderAt = [&sample](i32 x, i32 y, i32 z, bool smoothTopFace) noexcept -> bool {
        const BlockId b = sample(x, y, z);
        if (isOpaque(b)) {
            return true;
        }
        if (isSmoothTerrain(b)) {
            if (!smoothTopFace) {
                return coversBottomFace(sample(x, y + 1, z));
            }
            return coversBottomFace(sample(x, y + 1, z));
        }
        return false;
    };

    constexpr std::array<std::pair<i32, i32>, 4> kUvSigns = {{
        {-1, -1}, // 00
        {+1, -1}, // 10
        {+1, +1}, // 11
        {-1, +1}, // 01
    }};
    constexpr std::array<std::pair<i32, i32>, 4> kUvCornerOff = {{
        {0, 0}, // 00
        {1, 0}, // 10
        {1, 1}, // 11
        {0, 1}, // 01
    }};

    std::array<MaskCell, static_cast<std::size_t>(kChunkArea)> opaqueMask{};
    std::array<MaskCell, static_cast<std::size_t>(kChunkArea)> waterMask{};

    for (const FaceAxisSpec& spec : kFaceAxes) {
        const bool isTopFace = (spec.dAxis == 1 && spec.normalSign > 0);
        const bool isBottomFace = (spec.dAxis == 1 && spec.normalSign < 0);
        const bool isSideFace = (spec.dAxis != 1);

        for (i32 slice = 0; slice < kChunkSize; ++slice) {
            const i32 planeCoord = (spec.normalSign > 0) ? (slice + 1) : slice;
            opaqueMask.fill(MaskCell{});
            waterMask.fill(MaskCell{});
            bool anyOpaque = false;
            bool anyWater = false;

            for (i32 v = 0; v < kChunkSize; ++v) {
                for (i32 u = 0; u < kChunkSize; ++u) {
                    Int3 pos{0, 0, 0};
                    pos[spec.dAxis] = slice;
                    pos[spec.uAxis] = u;
                    pos[spec.vAxis] = v;

                    const BlockId block = chunk.get(pos.x, pos.y, pos.z);
                    if (baseBlock(block) == BlockId::Air) {
                        continue;
                    }

                    Int3 nbPos = pos;
                    nbPos[spec.dAxis] += spec.normalSign;
                    const BlockId nb = sample(nbPos.x, nbPos.y, nbPos.z);

                    const std::size_t idx = static_cast<std::size_t>(u + v * kChunkSize);

                    if (baseBlock(block) == BlockId::Water) {
                        // Do not emit fake vertical water walls facing unloaded chunk borders.
                        if ((spec.dAxis != 1 || spec.normalSign < 0) &&
                            !isLoaded(nbPos.x, nbPos.y, nbPos.z)) {
                            continue;
                        }
                        if (baseBlock(nb) == BlockId::Water || isOpaque(nb)) {
                            continue;
                        }
                        // Cull water side/bottom faces buried deep inside smooth terrain crust
                        if (isSmoothTerrain(nb) &&
                            (isBottomFace ||
                             (coversBottomFace(sample(nbPos.x, nbPos.y + 1, nbPos.z)) &&
                              coversBottomFace(sample(nbPos.x, nbPos.y + 2, nbPos.z))))) {
                            continue;
                        }
                        MaskCell cell{};
                        cell.block = BlockId::Water;
                        const bool nbSmoothSurface =
                            isExposedSmoothSurface(nbPos.x, nbPos.y, nbPos.z, sample);
                        cell.light = nbSmoothSurface
                            ? sampleLight(nbPos.x, nbPos.y + 1, nbPos.z)
                            : sampleLight(nbPos.x, nbPos.y, nbPos.z);
                        cell.lowered = (baseBlock(sample(pos.x, pos.y + 1, pos.z)) == BlockId::Air);
                        if (cell.lowered) {
                            auto evalWaterCornerH = [&](i32 vx, i32 vz) noexcept -> f32 {
                                f32 sum = 0.0f;
                                i32 cnt = 0;
                                for (i32 dz = -1; dz <= 0; ++dz) {
                                    for (i32 dx = -1; dx <= 0; ++dx) {
                                        const i32 sx = vx + dx;
                                        const i32 sz = vz + dz;
                                        const BlockId sb = sample(sx, pos.y, sz);
                                        if (baseBlock(sb) == BlockId::Water) {
                                            if (baseBlock(sample(sx, pos.y + 1, sz)) == BlockId::Water) {
                                                return 1.0f;
                                            }
                                            sum += static_cast<f32>(sampleWaterMass(sx, pos.y, sz)) / 255.0f;
                                            ++cnt;
                                        } else if (baseBlock(sb) == BlockId::Air) {
                                            // Exposed dry edge slopes water gently down
                                            sum += 0.06f;
                                            ++cnt;
                                        }
                                    }
                                }
                                const f32 frac = (cnt > 0) ? (sum / static_cast<f32>(cnt)) : (static_cast<f32>(sampleWaterMass(pos.x, pos.y, pos.z)) / 255.0f);
                                return std::clamp(frac * 0.80f + 0.06f, 0.08f, 0.80f);
                            };
                            const u8 selfMass = sampleWaterMass(pos.x, pos.y, pos.z);
                            bool needsSlope = (selfMass < 250U);
                            if (!needsSlope) {
                                for (i32 dz = -1; dz <= 1 && !needsSlope; ++dz) {
                                    for (i32 dx = -1; dx <= 1 && !needsSlope; ++dx) {
                                        if (baseBlock(sample(pos.x + dx, pos.y, pos.z + dz)) == BlockId::Water &&
                                            sampleWaterMass(pos.x + dx, pos.y, pos.z + dz) < 250U) {
                                            needsSlope = true;
                                        }
                                    }
                                }
                            }
                            if (needsSlope && (isTopFace || isSideFace)) {
                                bool anyOff = false;
                                for (std::size_t c = 0; c < 4; ++c) {
                                    const auto [ou, ov] = kUvCornerOff[c];
                                    Int3 vpos{0, 0, 0};
                                    vpos[spec.dAxis] = planeCoord;
                                    vpos[spec.uAxis] = u + ou;
                                    vpos[spec.vAxis] = v + ov;
                                    if (isTopFace || vpos.y == pos.y + 1) {
                                        const f32 wh = evalWaterCornerH(vpos.x, vpos.z);
                                        const i16 off = encodeSmoothOffsetFixed(wh - 1.0f);
                                        cell.smoothOffsets[c] = off;
                                        if (off != 0) anyOff = true;
                                    }
                                }
                                cell.smooth = anyOff;
                            }
                        }
                        waterMask[idx] = cell;
                        anyWater = true;
                        continue;
                    }

                    // 1. Face culling against neighbor `nb`
                    if (isOpaque(nb)) {
                        continue;
                    }
                    if (isTopFace && (isOpaque(block) || isSmoothTerrain(block)) &&
                        coversBottomFace(nb)) {
                        // Buried blocks beneath any solid or smooth block never expose +Y
                        continue;
                    }
                    if (isBottomFace && isSmoothTerrain(nb)) {
                        // Smooth terrain directly below `pos` has `pos` on top, so it fills to `pos.y`
                        continue;
                    }
                    if (isSideFace) {
                        // Deep underground smooth crust (>= 2 solid blocks below B's surface)
                        // is strictly below any possible sloped triangle of B.
                        if (isSmoothTerrain(nb) &&
                            coversBottomFace(sample(nbPos.x, nbPos.y + 1, nbPos.z)) &&
                            coversBottomFace(sample(nbPos.x, nbPos.y + 2, nbPos.z))) {
                            continue;
                        }
                    }

                    MaskCell cell{};
                    cell.block = block;

                                        // 2. Crisp flat stepped slabs (25% / 50% / 75% / 100% height — no slanted smooth slopes!)
                    if (isSmoothTerrain(block)) {
                        const f32 hA = blockTopHeight(block);
                        const i16 dropFixed = encodeSmoothOffsetFixed(hA - 1.0f);
                        if (isTopFace) {
                            if (dropFixed != 0) {
                                cell.smooth = true;
                                cell.smoothOffsets = {dropFixed, dropFixed, dropFixed, dropFixed};
                            }
                        } else if (isSideFace) {
                            // Cull side face completely if neighbor covers at least up to our slab height
                            if (coversBottomFace(nb)) {
                                const f32 hB = isSmoothTerrain(nb) ? blockTopHeight(nb) : 1.0f;
                                if (hB >= hA - 1e-4f) {
                                    continue;
                                }
                            }
                            if (dropFixed != 0) {
                                bool anyOff = false;
                                for (std::size_t c = 0; c < 4; ++c) {
                                    const auto [ou, ov] = kUvCornerOff[c];
                                    Int3 vpos{0, 0, 0};
                                    vpos[spec.dAxis] = planeCoord;
                                    vpos[spec.uAxis] = u + ou;
                                    vpos[spec.vAxis] = v + ov;
                                    if (vpos.y == pos.y + 1) {
                                        cell.smoothOffsets[c] = dropFixed;
                                        anyOff = true;
                                    }
                                }
                                cell.smooth = anyOff;
                            }
                        }
                    }


                    // 3. Face light & 4-corner AO
                    const bool nbExposedSmooth =
                        isExposedSmoothSurface(nbPos.x, nbPos.y, nbPos.z, sample);
                    const LightSample rawNbLight = nbExposedSmooth
                        ? sampleLight(nbPos.x, nbPos.y + 1, nbPos.z)
                        : sampleLight(nbPos.x, nbPos.y, nbPos.z);

                    if (isLightEmitter(block)) {
                        const LightChannels emit = blockLightEmission(block);
                        const LightChannels nbL = unpackLight(rawNbLight);
                        cell.light = packLight(
                            std::max(emit.r, nbL.r),
                            std::max(emit.g, nbL.g),
                            std::max(emit.b, nbL.b),
                            nbL.sky);
                    } else {
                        cell.light = rawNbLight;
                    }

                    const bool smoothTop = isTopFace && isSmoothTerrain(block);
                    for (std::size_t c = 0; c < 4; ++c) {
                        const auto [su, sv] = kUvSigns[c];

                        Int3 s1 = nbPos;
                        s1[spec.uAxis] += su;

                        Int3 s2 = nbPos;
                        s2[spec.vAxis] += sv;

                        Int3 cr = nbPos;
                        cr[spec.uAxis] += su;
                        cr[spec.vAxis] += sv;

                        cell.ao[c] = computeVertexAo(
                            aoOccluderAt(s1.x, s1.y, s1.z, smoothTop),
                            aoOccluderAt(s2.x, s2.y, s2.z, smoothTop),
                            aoOccluderAt(cr.x, cr.y, cr.z, smoothTop));
                    }

                    opaqueMask[idx] = cell;
                    anyOpaque = true;
                }
            }

            if (anyOpaque) {
                emitGreedySlice(opaqueMask, spec, slice, false, mesh.vertices, mesh.indices);
            }
            if (anyWater) {
                emitGreedySlice(waterMask, spec, slice, true, mesh.waterVertices, mesh.waterIndices);
            }
        }
    }

    return mesh;
}

} // namespace

ChunkMeshData buildChunkMesh(const ChunkNeighborhood& neighborhood) {
    const Chunk* center = neighborhood.center();
    if (!center || center->isUniformAir()) {
        return {};
    }

    // Fast path: uniform chunk whose 6 face-neighbors fully hide every face.
    if (center->isUniform()) {
        constexpr std::array<Int3, 6> kFaceDirs = {{
            {1, 0, 0}, {-1, 0, 0}, {0, 1, 0}, {0, -1, 0}, {0, 0, 1}, {0, 0, -1},
        }};
        const bool centerIsWater = (baseBlock(center->uniformBlock()) == BlockId::Water);
        bool completelyHidden = true;
        for (const Int3& d : kFaceDirs) {
            const Chunk* nb = neighborhood.neighbor(d.x, d.y, d.z);
            if (!nb || !nb->isUniform()) {
                completelyHidden = false;
                break;
            }
            const BlockId nbBlock = nb->uniformBlock();
            const bool fullSmoothSolid =
                isSmoothTerrain(nbBlock) && blockHeightStep(nbBlock) == 3U;
            const bool hides = isOpaque(nbBlock) || fullSmoothSolid ||
                (centerIsWater && baseBlock(nbBlock) == BlockId::Water);
            if (!hides) {
                completelyHidden = false;
                break;
            }
        }
        if (completelyHidden) {
            return {};
        }
    }

    return buildMeshImpl(
        *center,
        [&neighborhood](i32 x, i32 y, i32 z) noexcept -> BlockId {
            return neighborhood.sample(x, y, z);
        },
        [&neighborhood](i32 x, i32 y, i32 z) noexcept -> LightSample {
            return neighborhood.sampleLight(x, y, z);
        },
        [&neighborhood](i32 x, i32 y, i32 z) noexcept -> bool {
            return neighborhood.hasSample(x, y, z);
        },
        [&neighborhood](i32 x, i32 y, i32 z) noexcept -> u8 {
            return neighborhood.sampleWaterMass(x, y, z);
        });
}

ChunkMeshData buildChunkMesh(const Chunk& chunk, const BlockSampler& sampler) {
    if (chunk.isUniformAir()) {
        return {};
    }

    return buildMeshImpl(
        chunk,
        [&chunk, &sampler](i32 x, i32 y, i32 z) noexcept -> BlockId {
            if (Chunk::inBounds(x, y, z)) {
                return chunk.get(x, y, z);
            }
            return sampler ? sampler(x, y, z) : BlockId::Air;
        },
        [&chunk](i32 x, i32 y, i32 z) noexcept -> LightSample {
            if (Chunk::inBounds(x, y, z)) {
                return chunk.getLight(x, y, z);
            }
            return packLight(0, 0, 0, 15);
        },
        [](i32, i32, i32) noexcept -> bool { return true; },
        [&chunk](i32 x, i32 y, i32 z) noexcept -> u8 {
            return Chunk::inBounds(x, y, z) ? chunk.getWaterMass(x, y, z) : 0U;
        });
}

} // namespace voxel
