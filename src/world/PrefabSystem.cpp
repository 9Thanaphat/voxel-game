#include "world/PrefabSystem.hpp"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <limits>
#include <sstream>

namespace voxel {

bool buildAndCenterPrefab(
    const std::unordered_map<BuildCellKey, BuildPieceData, BuildCellKeyHash>& pieces,
    const std::string& name,
    PrefabData& outPrefab,
    glm::vec3& outShiftApplied) {
    outPrefab = PrefabData{};
    outPrefab.name = name.empty() ? "custom_prefab" : name;
    outShiftApplied = glm::vec3{0.0f};

    if (pieces.empty()) {
        return false;
    }

    constexpr f32 kInf = std::numeric_limits<f32>::max();
    glm::vec3 mn{ kInf,  kInf,  kInf};
    glm::vec3 mx{-kInf, -kInf, -kInf};
    bool anySolid = false;

    for (const auto& [key, p] : pieces) {
        (void)key;
        const BuildVoxelVolume& vol = p.volume;
        if (vol.voxels.empty() || vol.solidCount <= 0) {
            continue;
        }
        const f32 cosInv = std::cos(-p.yawRad);
        const f32 sinInv = std::sin(-p.yawRad);

        for (i32 vz = 0; vz < vol.sizeZ; ++vz) {
            for (i32 vy = 0; vy < vol.sizeY; ++vy) {
                for (i32 vx = 0; vx < vol.sizeX; ++vx) {
                    if (vol.get(vx, vy, vz) == 0U) {
                        continue;
                    }
                    const glm::vec3 lc0{
                        vol.localMin.x + static_cast<f32>(vx) * kBuildVoxelSize,
                        vol.localMin.y + static_cast<f32>(vy) * kBuildVoxelSize,
                        vol.localMin.z + static_cast<f32>(vz) * kBuildVoxelSize,
                    };
                    const glm::vec3 lc1 = lc0 + glm::vec3{kBuildVoxelSize};
                    for (int cz = 0; cz <= 1; ++cz) {
                        for (int cx = 0; cx <= 1; ++cx) {
                            const f32 lx = cx ? lc1.x : lc0.x;
                            const f32 lz = cz ? lc1.z : lc0.z;
                            const f32 wx = p.worldCenter.x + cosInv * lx - sinInv * lz;
                            const f32 wz = p.worldCenter.z + sinInv * lx + cosInv * lz;
                            mn.x = std::min(mn.x, wx);
                            mx.x = std::max(mx.x, wx);
                            mn.z = std::min(mn.z, wz);
                            mx.z = std::max(mx.z, wz);
                        }
                    }
                    mn.y = std::min(mn.y, p.worldCenter.y + lc0.y);
                    mx.y = std::max(mx.y, p.worldCenter.y + lc1.y);
                    anySolid = true;
                }
            }
        }
    }

    if (!anySolid) {
        return false;
    }

    // Center horizontally at (0, 0) and seat bottom flush at y = 0
    const glm::vec3 bottomCenter{
        0.5f * (mn.x + mx.x),
        mn.y,
        0.5f * (mn.z + mx.z),
    };
    outShiftApplied = -bottomCenter;
    outPrefab.boundsMin = mn - bottomCenter;
    outPrefab.boundsMax = mx - bottomCenter;

    outPrefab.pieces.reserve(pieces.size());
    for (const auto& [key, p] : pieces) {
        if (p.volume.solidCount <= 0) {
            continue;
        }
        PrefabPieceRecord rec{};
        rec.key = key;
        rec.material = p.material;
        rec.localCenter = p.worldCenter - bottomCenter;
        rec.yawRad = p.yawRad;
        rec.woodCost = p.woodCost;
        rec.volume = p.volume;
        outPrefab.pieces.push_back(std::move(rec));
    }

    return !outPrefab.pieces.empty();
}

bool savePrefabToFile(const std::filesystem::path& path, const PrefabData& prefab) {
    if (prefab.empty()) {
        return false;
    }
    if (path.has_parent_path()) {
        std::error_code ec;
        std::filesystem::create_directories(path.parent_path(), ec);
    }

    std::ofstream out(path, std::ios::out | std::ios::trunc);
    if (!out.is_open()) {
        return false;
    }

    out << "VOXEL_PREFAB_V2\n";
    out << prefab.name << "\n";
    out << prefab.boundsMin.x << ' ' << prefab.boundsMin.y << ' ' << prefab.boundsMin.z << '\n';
    out << prefab.boundsMax.x << ' ' << prefab.boundsMax.y << ' ' << prefab.boundsMax.z << '\n';
    out << prefab.pieces.size() << '\n';

    for (const PrefabPieceRecord& rec : prefab.pieces) {
        out << static_cast<int>(rec.key.type) << ' '
            << static_cast<int>(rec.key.rot) << ' '
            << static_cast<int>(rec.material) << ' '
            << rec.key.gx << ' ' << rec.key.gy << ' ' << rec.key.gz << ' '
            << rec.localCenter.x << ' ' << rec.localCenter.y << ' ' << rec.localCenter.z << ' '
            << rec.yawRad << ' ' << rec.woodCost << ' '
            << rec.volume.sizeX << ' ' << rec.volume.sizeY << ' ' << rec.volume.sizeZ << ' '
            << rec.volume.localMin.x << ' ' << rec.volume.localMin.y << ' ' << rec.volume.localMin.z << ' '
            << rec.volume.initialSolidCount << '\n';

        std::string line;
        line.reserve(rec.volume.voxels.size());
        for (const u8 v : rec.volume.voxels) {
            line.push_back(static_cast<char>('0' + std::min<u8>(v, 9U)));
        }
        out << line << '\n';
    }

    return out.good();
}

std::optional<PrefabData> loadPrefabFromFile(const std::filesystem::path& path) {
    std::ifstream in(path);
    if (!in.is_open()) {
        return std::nullopt;
    }

    std::string header;
    if (!std::getline(in, header)) {
        return std::nullopt;
    }
    if (!header.empty() && header.back() == '\r') {
        header.pop_back();
    }
    const bool isV2 = (header == "VOXEL_PREFAB_V2");
    if (!isV2 && header != "VOXEL_PREFAB_V1") {
        return std::nullopt;
    }

    PrefabData prefab{};
    if (!std::getline(in, prefab.name)) {
        return std::nullopt;
    }
    if (!prefab.name.empty() && prefab.name.back() == '\r') {
        prefab.name.pop_back();
    }
    if (!(in >> prefab.boundsMin.x >> prefab.boundsMin.y >> prefab.boundsMin.z)) {
        return std::nullopt;
    }
    if (!(in >> prefab.boundsMax.x >> prefab.boundsMax.y >> prefab.boundsMax.z)) {
        return std::nullopt;
    }
    std::size_t pieceCount = 0;
    if (!(in >> pieceCount) || pieceCount == 0U || pieceCount > 4096U) {
        return std::nullopt;
    }

    prefab.pieces.reserve(pieceCount);
    for (std::size_t i = 0; i < pieceCount; ++i) {
        PrefabPieceRecord rec{};
        int typeInt = 0;
        int rotInt = 0;
        int matInt = 0;
        if (!(in >> typeInt >> rotInt)) {
            return std::nullopt;
        }
        if (isV2 && !(in >> matInt)) {
            return std::nullopt;
        }
        if (!(in >> rec.key.gx >> rec.key.gy >> rec.key.gz
                 >> rec.localCenter.x >> rec.localCenter.y >> rec.localCenter.z
                 >> rec.yawRad >> rec.woodCost
                 >> rec.volume.sizeX >> rec.volume.sizeY >> rec.volume.sizeZ
                 >> rec.volume.localMin.x >> rec.volume.localMin.y >> rec.volume.localMin.z
                 >> rec.volume.initialSolidCount)) {
            return std::nullopt;
        }
        rec.key.type = static_cast<BuildPieceType>(std::clamp(typeInt, 0, 3));
        rec.key.rot = static_cast<u8>(rotInt & 3);
        rec.material = static_cast<BuildMaterial>(std::clamp(matInt, 0, 2));

        if (rec.volume.sizeX <= 0 || rec.volume.sizeY <= 0 || rec.volume.sizeZ <= 0 ||
            rec.volume.sizeX > 128 || rec.volume.sizeY > 128 || rec.volume.sizeZ > 128) {
            return std::nullopt;
        }

        std::string voxelLine;
        if (!(in >> voxelLine)) {
            return std::nullopt;
        }
        const auto expected = static_cast<std::size_t>(
            rec.volume.sizeX * rec.volume.sizeY * rec.volume.sizeZ);
        if (voxelLine.size() != expected) {
            return std::nullopt;
        }
        rec.volume.voxels.resize(expected, 0U);
        rec.volume.solidCount = 0;
        for (std::size_t vi = 0; vi < expected; ++vi) {
            const char ch = voxelLine[vi];
            const u8 val = (ch >= '0' && ch <= '9') ? static_cast<u8>(ch - '0') : 0U;
            rec.volume.voxels[vi] = val;
            if (val != 0U) {
                ++rec.volume.solidCount;
            }
        }
        prefab.pieces.push_back(std::move(rec));
    }

    return prefab;
}

} // namespace voxel
