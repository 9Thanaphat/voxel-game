#include "world/ModelImport.hpp"
#include <glm/common.hpp>
#include <glm/geometric.hpp>
#include <algorithm>
#include <charconv>
#include <cmath>
#include <fstream>
#include <sstream>
#include <string>

namespace voxel {
namespace {
bool finite(glm::vec3 v) {
    return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z);
}
bool vertexIndex(const std::string& token, std::size_t count, std::size_t& result) {
    const auto end=token.find('/');
    const auto part=token.substr(0,end);
    int index=0;
    const auto parsed=std::from_chars(part.data(),part.data()+part.size(),index);
    if (parsed.ec!=std::errc{} || parsed.ptr!=part.data()+part.size() || index==0) return false;
    const auto resolved=index>0 ? static_cast<long long>(index)-1 :
        static_cast<long long>(count)+static_cast<long long>(index);
    if (resolved<0 || resolved>=static_cast<long long>(count)) return false;
    result=static_cast<std::size_t>(resolved);
    return true;
}
}
std::optional<ImportedModel> importObj(const std::filesystem::path& path) {
    std::error_code ec;
    const auto bytes=std::filesystem::file_size(path,ec);
    if (ec || bytes>32U*1024U*1024U) return std::nullopt;
    std::ifstream in(path);
    if (!in) return std::nullopt;
    ImportedModel model;
    const auto stem=path.stem().u8string();
    for (const char8_t ch:stem) model.name.push_back(static_cast<char>(ch));
    if (model.name.empty() || model.name.size()>80) return std::nullopt;
    std::vector<glm::vec3> positions;
    std::string line;
    while (std::getline(in,line)) {
        if (line.size()>65536) return std::nullopt;
        std::istringstream row(line);
        std::string kind;
        row>>kind;
        if (kind=="v") {
            glm::vec3 v;
            if (!(row>>v.x>>v.y>>v.z) || !finite(v) || positions.size()>=kMaxModelVertices)
                return std::nullopt;
            positions.push_back(v);
        } else if (kind=="f") {
            std::vector<std::size_t> face;
            std::string token;
            while (row>>token) {
                if (token[0]=='#') break;
                std::size_t idx=0;
                if (!vertexIndex(token,positions.size(),idx) || face.size()>=1024) return std::nullopt;
                face.push_back(idx);
            }
            if (face.size()<3) return std::nullopt;
            for (std::size_t i=1;i+1<face.size();++i) {
                const auto a=positions[face[0]], b=positions[face[i]], c=positions[face[i+1]];
                auto n=glm::cross(b-a,c-a);
                const auto len=glm::length(n);
                if (!std::isfinite(len)) return std::nullopt;
                if (len<1e-10f) continue;
                if (model.vertices.size()+3>kMaxModelVertices) return std::nullopt;
                n/=len;
                model.vertices.push_back({a,n}); model.vertices.push_back({b,n}); model.vertices.push_back({c,n});
            }
        }
    }
    if (in.bad() || model.vertices.empty()) return std::nullopt;
    glm::vec3 lo=model.vertices.front().position, hi=lo;
    for (const auto& v:model.vertices) { lo=glm::min(lo,v.position); hi=glm::max(hi,v.position); }
    const auto size=hi-lo;
    const auto extent=std::max({size.x,size.y,size.z});
    if (!std::isfinite(extent) || extent<1e-8f) return std::nullopt;
    const glm::vec3 origin{lo.x+size.x*.5f,lo.y,lo.z+size.z*.5f};
    for (auto& v:model.vertices) {
        v.position=(v.position-origin)*(.7f/extent);
        if (!finite(v.position)) return std::nullopt;
    }
    return model;
}
} // namespace voxel
