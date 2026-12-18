#include "world/ChunkMesher.hpp"

#include <array>

namespace voxel {

namespace {

struct Int3 {
    i32 x;
    i32 y;
    i32 z;
};

struct FaceSpec {
    u32 faceIndex;
    Int3 normal;
    std::array<Int3, 4> corners; // CCW when viewed from outside (+normal)
    Int3 uAxis;                  // Tangent along corner0 -> corner1
    Int3 vAxis;                  // Bitangent along corner0 -> corner3
};

// All 6 faces verified CCW via (c1 - c0) x (c2 - c0) == normal
constexpr std::array<FaceSpec, 6> kFaces = {{
    // 0: +X
    {0, {1, 0, 0}, {{{1, 0, 1}, {1, 0, 0}, {1, 1, 0}, {1, 1, 1}}}, {0, 0, -1}, {0, 1, 0}},
    // 1: -X
    {1, {-1, 0, 0}, {{{0, 0, 0}, {0, 0, 1}, {0, 1, 1}, {0, 1, 0}}}, {0, 0, 1}, {0, 1, 0}},
    // 2: +Y
    {2, {0, 1, 0}, {{{0, 1, 1}, {1, 1, 1}, {1, 1, 0}, {0, 1, 0}}}, {1, 0, 0}, {0, 0, -1}},
    // 3: -Y
    {3, {0, -1, 0}, {{{0, 0, 0}, {1, 0, 0}, {1, 0, 1}, {0, 0, 1}}}, {1, 0, 0}, {0, 0, 1}},
    // 4: +Z
    {4, {0, 0, 1}, {{{0, 0, 1}, {1, 0, 1}, {1, 1, 1}, {0, 1, 1}}}, {1, 0, 0}, {0, 1, 0}},
    // 5: -Z
    {5, {0, 0, -1}, {{{1, 0, 0}, {0, 0, 0}, {0, 1, 0}, {1, 1, 0}}}, {-1, 0, 0}, {0, 1, 0}},
}};

// Corner (uSign, vSign) in {-1, +1} relative to face center for AO sampling
constexpr std::array<std::pair<i32, i32>, 4> kCornerUv = {{
    {-1, -1},
    {+1, -1},
    {+1, +1},
    {-1, +1},
}};

[[nodiscard]] constexpr u32 computeVertexAo(bool side1, bool side2, bool corner) noexcept {
    if (side1 && side2) {
        return 0U;
    }
    return 3U - (static_cast<u32>(side1) + static_cast<u32>(side2) + static_cast<u32>(corner));
}

template <typename SampleSolidFn>
[[nodiscard]] ChunkMeshData buildMeshImpl(const Chunk& chunk, SampleSolidFn&& sampleSolid) {
    ChunkMeshData mesh;
    mesh.vertices.reserve(2048);
    mesh.indices.reserve(3072);

    for (i32 y = 0; y < kChunkSize; ++y) {
        for (i32 z = 0; z < kChunkSize; ++z) {
            for (i32 x = 0; x < kChunkSize; ++x) {
                const BlockId block = chunk.get(x, y, z);
                if (!isSolid(block)) {
                    continue;
                }

                for (const FaceSpec& face : kFaces) {
                    const i32 nx = x + face.normal.x;
                    const i32 ny = y + face.normal.y;
                    const i32 nz = z + face.normal.z;

                    if (sampleSolid(nx, ny, nz)) {
                        continue;
                    }

                    const auto baseVertex = static_cast<u32>(mesh.vertices.size());
                    std::array<u32, 4> aoValues{};

                    for (std::size_t i = 0; i < 4; ++i) {
                        const auto [su, sv] = kCornerUv[i];

                        const bool side1 = sampleSolid(
                            nx + face.uAxis.x * su,
                            ny + face.uAxis.y * su,
                            nz + face.uAxis.z * su);
                        const bool side2 = sampleSolid(
                            nx + face.vAxis.x * sv,
                            ny + face.vAxis.y * sv,
                            nz + face.vAxis.z * sv);
                        const bool corner = sampleSolid(
                            nx + face.uAxis.x * su + face.vAxis.x * sv,
                            ny + face.uAxis.y * su + face.vAxis.y * sv,
                            nz + face.uAxis.z * su + face.vAxis.z * sv);

                        aoValues[i] = computeVertexAo(side1, side2, corner);

                        const Int3& c = face.corners[i];
                        mesh.vertices.push_back(packVoxelVertex(
                            static_cast<u32>(x + c.x),
                            static_cast<u32>(y + c.y),
                            static_cast<u32>(z + c.z),
                            face.faceIndex,
                            aoValues[i],
                            block));
                    }

                    // Flip quad diagonal when needed to avoid AO interpolation artifacts
                    if (aoValues[0] + aoValues[2] < aoValues[1] + aoValues[3]) {
                        mesh.indices.push_back(baseVertex + 1U);
                        mesh.indices.push_back(baseVertex + 2U);
                        mesh.indices.push_back(baseVertex + 3U);
                        mesh.indices.push_back(baseVertex + 3U);
                        mesh.indices.push_back(baseVertex + 0U);
                        mesh.indices.push_back(baseVertex + 1U);
                    } else {
                        mesh.indices.push_back(baseVertex + 0U);
                        mesh.indices.push_back(baseVertex + 1U);
                        mesh.indices.push_back(baseVertex + 2U);
                        mesh.indices.push_back(baseVertex + 2U);
                        mesh.indices.push_back(baseVertex + 3U);
                        mesh.indices.push_back(baseVertex + 0U);
                    }
                }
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

    // Fast path: uniform solid chunk surrounded on all 6 faces by uniform solid chunks
    if (center->isUniformSolid()) {
        constexpr std::array<Int3, 6> kFaceDirs = {{
            {1, 0, 0}, {-1, 0, 0}, {0, 1, 0}, {0, -1, 0}, {0, 0, 1}, {0, 0, -1},
        }};
        bool completelyOccluded = true;
        for (const Int3& d : kFaceDirs) {
            const Chunk* nb = neighborhood.neighbor(d.x, d.y, d.z);
            if (!nb || !nb->isUniformSolid()) {
                completelyOccluded = false;
                break;
            }
        }
        if (completelyOccluded) {
            return {};
        }
    }

    return buildMeshImpl(*center, [&neighborhood](i32 x, i32 y, i32 z) noexcept -> bool {
        return isSolid(neighborhood.sample(x, y, z));
    });
}

ChunkMeshData buildChunkMesh(const Chunk& chunk, const BlockSampler& sampler) {
    if (chunk.isUniformAir()) {
        return {};
    }

    return buildMeshImpl(chunk, [&chunk, &sampler](i32 x, i32 y, i32 z) noexcept -> bool {
        if (Chunk::inBounds(x, y, z)) {
            return isSolid(chunk.get(x, y, z));
        }
        return sampler ? isSolid(sampler(x, y, z)) : false;
    });
}

} // namespace voxel
