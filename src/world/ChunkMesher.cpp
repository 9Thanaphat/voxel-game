#include "world/ChunkMesher.hpp"

#include <array>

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
    std::array<u8, 4> ao{3, 3, 3, 3}; // Order: [00, 10, 11, 01] in (u, v)
    LightSample light = 0;            // 4-channel Sky+RGB light on this face
    bool lowered = false;             // True for water surface with air directly above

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
            const bool canMergeU = isWaterPass
                ? !(cell.lowered && spec.uAxis == 1)
                : (cell.ao[0] == cell.ao[1] && cell.ao[3] == cell.ao[2]);
            const bool canMergeV = isWaterPass
                ? !(cell.lowered && spec.vAxis == 1)
                : (cell.ao[0] == cell.ao[3] && cell.ao[1] == cell.ao[2]);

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

            // Quad corners in (u, v) plane:
            //   00 = (u, v), 10 = (u+w, v), 11 = (u+w, v+h), 01 = (u, v+h)
            // Because cross(e_u, e_v) == +e_d:
            //   normalSign > 0 -> CCW order is (00, 10, 11, 01)
            //   normalSign < 0 -> CCW order is (00, 01, 11, 10)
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
                if (isWaterPass && cell.lowered) {
                    // Lower all vertices on the top (+Y) face, or top-edge vertices on side faces
                    const bool isTopFace = (spec.dAxis == 1 && spec.normalSign > 0);
                    const bool isTopEdgeU = (spec.uAxis == 1 && corners[i].cu == u + w);
                    const bool isTopEdgeV = (spec.vAxis == 1 && corners[i].cv == v + h);
                    if (isTopFace || isTopEdgeU || isTopEdgeV) {
                        flags = kVertexFlagLoweredLiquid;
                    }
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
                    cell.light));
            }

            const bool flipDiag = !isWaterPass &&
                (cornerAo[0] + cornerAo[2] < cornerAo[1] + cornerAo[3]);
            pushQuadIndices(outIndices, base, flipDiag);

            u += w;
        }
    }
}

/// `sample(x, y, z)` returns BlockId and `sampleLight(x, y, z)` returns LightSample.
template <typename SampleFn, typename SampleLightFn>
[[nodiscard]] ChunkMeshData buildMeshImpl(
    const Chunk& chunk,
    SampleFn&& sample,
    SampleLightFn&& sampleLight) {
    ChunkMeshData mesh;
    mesh.vertices.reserve(512);
    mesh.indices.reserve(768);

    auto opaqueAt = [&sample](i32 x, i32 y, i32 z) noexcept -> bool {
        return isOpaque(sample(x, y, z));
    };

    std::array<MaskCell, static_cast<std::size_t>(kChunkArea)> opaqueMask{};
    std::array<MaskCell, static_cast<std::size_t>(kChunkArea)> waterMask{};

    for (const FaceAxisSpec& spec : kFaceAxes) {
        for (i32 slice = 0; slice < kChunkSize; ++slice) {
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
                    if (block == BlockId::Air) {
                        continue;
                    }

                    Int3 nbPos = pos;
                    nbPos[spec.dAxis] += spec.normalSign;
                    const BlockId nb = sample(nbPos.x, nbPos.y, nbPos.z);

                    const std::size_t idx = static_cast<std::size_t>(u + v * kChunkSize);

                    if (block == BlockId::Water) {
                        if (nb == BlockId::Water || isOpaque(nb)) {
                            continue;
                        }
                        MaskCell cell{};
                        cell.block = BlockId::Water;
                        cell.light = sampleLight(nbPos.x, nbPos.y, nbPos.z);
                        cell.lowered = (sample(pos.x, pos.y + 1, pos.z) == BlockId::Air);
                        waterMask[idx] = cell;
                        anyWater = true;
                        continue;
                    }

                    if (isOpaque(nb)) {
                        continue;
                    }

                    // Compute 4 corner AO values in (u, v) order: 00, 10, 11, 01
                    constexpr std::array<std::pair<i32, i32>, 4> kUvSigns = {{
                        {-1, -1}, // 00
                        {+1, -1}, // 10
                        {+1, +1}, // 11
                        {-1, +1}, // 01
                    }};

                    MaskCell cell{};
                    cell.block = block;
                    if (isLightEmitter(block)) {
                        const LightChannels emit = blockLightEmission(block);
                        const LightChannels nbL = unpackLight(sampleLight(nbPos.x, nbPos.y, nbPos.z));
                        cell.light = packLight(
                            std::max(emit.r, nbL.r),
                            std::max(emit.g, nbL.g),
                            std::max(emit.b, nbL.b),
                            nbL.sky);
                    } else {
                        cell.light = sampleLight(nbPos.x, nbPos.y, nbPos.z);
                    }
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
                            opaqueAt(s1.x, s1.y, s1.z),
                            opaqueAt(s2.x, s2.y, s2.z),
                            opaqueAt(cr.x, cr.y, cr.z));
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
    //  - opaque center: neighbors must all be uniform opaque
    //  - water center : neighbors must all be uniform water or uniform opaque
    if (center->isUniform()) {
        constexpr std::array<Int3, 6> kFaceDirs = {{
            {1, 0, 0}, {-1, 0, 0}, {0, 1, 0}, {0, -1, 0}, {0, 0, 1}, {0, 0, -1},
        }};
        const bool centerIsWater = (center->uniformBlock() == BlockId::Water);
        bool completelyHidden = true;
        for (const Int3& d : kFaceDirs) {
            const Chunk* nb = neighborhood.neighbor(d.x, d.y, d.z);
            if (!nb || !nb->isUniform()) {
                completelyHidden = false;
                break;
            }
            const BlockId nbBlock = nb->uniformBlock();
            const bool hides = isOpaque(nbBlock) || (centerIsWater && nbBlock == BlockId::Water);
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
        });
}

} // namespace voxel
