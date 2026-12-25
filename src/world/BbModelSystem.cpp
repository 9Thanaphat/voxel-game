#include "world/BbModelSystem.hpp"

#include <glm/gtc/matrix_transform.hpp>

#include <algorithm>
#include <array>
#include <cctype>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <fstream>
#include <sstream>
#include <unordered_map>
#include <utility>
#include <variant>

namespace voxel {
namespace {

// ---------------------------------------------------------------------------
// Minimal pure-CPU JSON value + recursive descent parser (zero dependencies)
// ---------------------------------------------------------------------------
struct JsonValue {
    using Array = std::vector<JsonValue>;
    using Object = std::unordered_map<std::string, JsonValue>;
    std::variant<std::nullptr_t, bool, double, std::string, Array, Object> data = nullptr;

    [[nodiscard]] bool isNull() const noexcept { return std::holds_alternative<std::nullptr_t>(data); }
    [[nodiscard]] bool isObject() const noexcept { return std::holds_alternative<Object>(data); }
    [[nodiscard]] bool isArray() const noexcept { return std::holds_alternative<Array>(data); }
    [[nodiscard]] bool isString() const noexcept { return std::holds_alternative<std::string>(data); }
    [[nodiscard]] bool isNumber() const noexcept { return std::holds_alternative<double>(data); }

    [[nodiscard]] const Object* asObject() const noexcept { return std::get_if<Object>(&data); }
    [[nodiscard]] const Array* asArray() const noexcept { return std::get_if<Array>(&data); }
    [[nodiscard]] const std::string* asString() const noexcept { return std::get_if<std::string>(&data); }

    [[nodiscard]] f32 asFloat(f32 fallback = 0.0f) const noexcept {
        if (const double* d = std::get_if<double>(&data)) {
            return static_cast<f32>(*d);
        }
        if (const std::string* s = std::get_if<std::string>(&data)) {
            char* end = nullptr;
            const float v = std::strtof(s->c_str(), &end);
            if (end != s->c_str()) {
                return v;
            }
        }
        return fallback;
    }

    [[nodiscard]] i32 asInt(i32 fallback = 0) const noexcept {
        if (const double* d = std::get_if<double>(&data)) {
            return static_cast<i32>(std::llround(*d));
        }
        return fallback;
    }

    [[nodiscard]] const JsonValue* find(const char* key) const noexcept {
        const Object* obj = asObject();
        if (obj == nullptr) {
            return nullptr;
        }
        const auto it = obj->find(key);
        return (it != obj->end()) ? &it->second : nullptr;
    }
};

class JsonParser {
public:
    explicit JsonParser(std::string_view src) noexcept : src_(src) {}

    [[nodiscard]] std::optional<JsonValue> parse() {
        skipWs();
        auto val = parseValue();
        skipWs();
        return val;
    }

private:
    std::string_view src_;
    std::size_t pos_ = 0U;

    void skipWs() noexcept {
        while (pos_ < src_.size() &&
               (src_[pos_] == ' ' || src_[pos_] == '\t' || src_[pos_] == '\r' || src_[pos_] == '\n')) {
            ++pos_;
        }
    }

    [[nodiscard]] bool match(char c) noexcept {
        if (pos_ < src_.size() && src_[pos_] == c) {
            ++pos_;
            return true;
        }
        return false;
    }

    [[nodiscard]] std::optional<JsonValue> parseValue() {
        skipWs();
        if (pos_ >= src_.size()) {
            return std::nullopt;
        }
        const char ch = src_[pos_];
        if (ch == '{') return parseObject();
        if (ch == '[') return parseArray();
        if (ch == '"') {
            auto s = parseString();
            if (!s) return std::nullopt;
            return JsonValue{std::move(*s)};
        }
        if (ch == 't') return parseKeyword("true", JsonValue{true});
        if (ch == 'f') return parseKeyword("false", JsonValue{false});
        if (ch == 'n') return parseKeyword("null", JsonValue{nullptr});
        if (ch == '-' || std::isdigit(static_cast<unsigned char>(ch))) {
            return parseNumber();
        }
        return std::nullopt;
    }

    [[nodiscard]] std::optional<JsonValue> parseKeyword(std::string_view kw, JsonValue val) noexcept {
        if (src_.substr(pos_, kw.size()) == kw) {
            pos_ += kw.size();
            return val;
        }
        return std::nullopt;
    }

    [[nodiscard]] std::optional<std::string> parseString() {
        if (!match('"')) {
            return std::nullopt;
        }
        std::string out;
        while (pos_ < src_.size()) {
            const char c = src_[pos_++];
            if (c == '"') {
                return out;
            }
            if (c == '\\') {
                if (pos_ >= src_.size()) return std::nullopt;
                const char esc = src_[pos_++];
                switch (esc) {
                    case '"':  out.push_back('"'); break;
                    case '\\': out.push_back('\\'); break;
                    case '/':  out.push_back('/'); break;
                    case 'b':  out.push_back('\b'); break;
                    case 'f':  out.push_back('\f'); break;
                    case 'n':  out.push_back('\n'); break;
                    case 'r':  out.push_back('\r'); break;
                    case 't':  out.push_back('\t'); break;
                    case 'u': {
                        if (pos_ + 4U > src_.size()) return std::nullopt;
                        pos_ += 4U;
                        out.push_back('?');
                        break;
                    }
                    default: out.push_back(esc); break;
                }
            } else {
                out.push_back(c);
            }
        }
        return std::nullopt;
    }

    [[nodiscard]] std::optional<JsonValue> parseNumber() noexcept {
        const std::size_t start = pos_;
        if (pos_ < src_.size() && src_[pos_] == '-') ++pos_;
        while (pos_ < src_.size() && std::isdigit(static_cast<unsigned char>(src_[pos_]))) ++pos_;
        if (pos_ < src_.size() && src_[pos_] == '.') {
            ++pos_;
            while (pos_ < src_.size() && std::isdigit(static_cast<unsigned char>(src_[pos_]))) ++pos_;
        }
        if (pos_ < src_.size() && (src_[pos_] == 'e' || src_[pos_] == 'E')) {
            ++pos_;
            if (pos_ < src_.size() && (src_[pos_] == '+' || src_[pos_] == '-')) ++pos_;
            while (pos_ < src_.size() && std::isdigit(static_cast<unsigned char>(src_[pos_]))) ++pos_;
        }
        const std::string numStr(src_.substr(start, pos_ - start));
        char* end = nullptr;
        const double val = std::strtod(numStr.c_str(), &end);
        if (end == numStr.c_str()) {
            return std::nullopt;
        }
        return JsonValue{val};
    }

    [[nodiscard]] std::optional<JsonValue> parseArray() {
        if (!match('[')) return std::nullopt;
        JsonValue::Array arr;
        skipWs();
        if (match(']')) return JsonValue{std::move(arr)};
        while (pos_ < src_.size()) {
            auto v = parseValue();
            if (!v) return std::nullopt;
            arr.push_back(std::move(*v));
            skipWs();
            if (match(']')) return JsonValue{std::move(arr)};
            if (!match(',')) return std::nullopt;
        }
        return std::nullopt;
    }

    [[nodiscard]] std::optional<JsonValue> parseObject() {
        if (!match('{')) return std::nullopt;
        JsonValue::Object obj;
        skipWs();
        if (match('}')) return JsonValue{std::move(obj)};
        while (pos_ < src_.size()) {
            skipWs();
            auto key = parseString();
            if (!key) return std::nullopt;
            skipWs();
            if (!match(':')) return std::nullopt;
            auto val = parseValue();
            if (!val) return std::nullopt;
            obj.insert_or_assign(std::move(*key), std::move(*val));
            skipWs();
            if (match('}')) return JsonValue{std::move(obj)};
            if (!match(',')) return std::nullopt;
        }
        return std::nullopt;
    }
};

// ---------------------------------------------------------------------------
// Base64 decoder for embedded data:image/png;base64,... textures
// ---------------------------------------------------------------------------
[[nodiscard]] std::vector<u8> decodeBase64DataUri(std::string_view uri) {
    const std::size_t comma = uri.find(',');
    const std::string_view b64 = (comma != std::string_view::npos) ? uri.substr(comma + 1U) : uri;
    static constexpr std::array<std::int8_t, 256> kTable = [] {
        std::array<std::int8_t, 256> t{};
        t.fill(-1);
        for (i32 i = 'A'; i <= 'Z'; ++i) t[static_cast<std::size_t>(i)] = static_cast<std::int8_t>(i - 'A');
        for (i32 i = 'a'; i <= 'z'; ++i) t[static_cast<std::size_t>(i)] = static_cast<std::int8_t>(i - 'a' + 26);
        for (i32 i = '0'; i <= '9'; ++i) t[static_cast<std::size_t>(i)] = static_cast<std::int8_t>(i - '0' + 52);
        t[static_cast<std::size_t>('+')] = 62;
        t[static_cast<std::size_t>('/')] = 63;
        return t;
    }();

    std::vector<u8> out;
    out.reserve((b64.size() * 3U) / 4U);
    u32 buf = 0U;
    i32 bits = 0;
    for (const char rawC : b64) {
        const auto c = static_cast<unsigned char>(rawC);
        if (c == '=') break;
        const std::int8_t val = kTable[c];
        if (val < 0) continue;
        buf = (buf << 6U) | static_cast<u32>(val);
        bits += 6;
        if (bits >= 8) {
            bits -= 8;
            out.push_back(static_cast<u8>((buf >> static_cast<u32>(bits)) & 0xFFU));
        }
    }
    return out;
}

[[nodiscard]] glm::vec3 readVec3(const JsonValue* arrVal, const glm::vec3& fallback = glm::vec3{0.0f}) noexcept {
    if (arrVal == nullptr) return fallback;
    const auto* arr = arrVal->asArray();
    if (arr == nullptr || arr->size() < 3U) return fallback;
    return glm::vec3{(*arr)[0].asFloat(), (*arr)[1].asFloat(), (*arr)[2].asFloat()};
}

[[nodiscard]] glm::vec3 readVec3Obj(const JsonValue* objVal, const glm::vec3& fallback = glm::vec3{0.0f}) noexcept {
    if (objVal == nullptr) return fallback;
    const JsonValue* x = objVal->find("x");
    const JsonValue* y = objVal->find("y");
    const JsonValue* z = objVal->find("z");
    return glm::vec3{
        x ? x->asFloat(fallback.x) : fallback.x,
        y ? y->asFloat(fallback.y) : fallback.y,
        z ? z->asFloat(fallback.z) : fallback.z,
    };
}

void emitCubeFaces(
    const JsonValue& elem,
    const glm::vec3& bonePivotMeters,
    u32 boneIndex,
    f32 texW,
    f32 texH,
    std::vector<BbVertex>& outVerts,
    std::vector<u32>& outIndices) {
    const glm::vec3 from = readVec3(elem.find("from")) / 16.0f - bonePivotMeters;
    const glm::vec3 to = readVec3(elem.find("to")) / 16.0f - bonePivotMeters;
    const JsonValue* facesVal = elem.find("faces");
    if (facesVal == nullptr || !facesVal->isObject()) {
        return;
    }

    const f32 x0 = std::min(from.x, to.x);
    const f32 y0 = std::min(from.y, to.y);
    const f32 z0 = std::min(from.z, to.z);
    const f32 x1 = std::max(from.x, to.x);
    const f32 y1 = std::max(from.y, to.y);
    const f32 z1 = std::max(from.z, to.z);

    struct FaceSpec {
        const char* name;
        glm::vec3 normal;
        std::array<glm::vec3, 4> corners; // TL, TR, BR, BL from viewer looking at the face
    };

    const std::array<FaceSpec, 6> kFaces = {{
        // North (-Z)
        {"north", {0.0f, 0.0f, -1.0f}, {{{x1, y1, z0}, {x0, y1, z0}, {x0, y0, z0}, {x1, y0, z0}}}},
        // South (+Z)
        {"south", {0.0f, 0.0f,  1.0f}, {{{x0, y1, z1}, {x1, y1, z1}, {x1, y0, z1}, {x0, y0, z1}}}},
        // East (+X)
        {"east",  { 1.0f, 0.0f, 0.0f}, {{{x1, y1, z1}, {x1, y1, z0}, {x1, y0, z0}, {x1, y0, z1}}}},
        // West (-X)
        {"west",  {-1.0f, 0.0f, 0.0f}, {{{x0, y1, z0}, {x0, y1, z1}, {x0, y0, z1}, {x0, y0, z0}}}},
        // Up (+Y)
        {"up",    {0.0f,  1.0f, 0.0f}, {{{x0, y1, z0}, {x1, y1, z0}, {x1, y1, z1}, {x0, y1, z1}}}},
        // Down (-Y)
        {"down",  {0.0f, -1.0f, 0.0f}, {{{x0, y0, z1}, {x1, y0, z1}, {x1, y0, z0}, {x0, y0, z0}}}},
    }};

    for (const FaceSpec& f : kFaces) {
        const JsonValue* face = facesVal->find(f.name);
        if (face == nullptr) continue;
        const JsonValue* uvVal = face->find("uv");
        if (uvVal == nullptr || !uvVal->isArray()) continue;
        const auto* uvArr = uvVal->asArray();
        if (uvArr->size() < 4U) continue;

        const f32 u0 = (*uvArr)[0].asFloat() / std::max(1.0f, texW);
        const f32 v0 = (*uvArr)[1].asFloat() / std::max(1.0f, texH);
        const f32 u1 = (*uvArr)[2].asFloat() / std::max(1.0f, texW);
        const f32 v1 = (*uvArr)[3].asFloat() / std::max(1.0f, texH);

        const std::array<glm::vec2, 4> uvs = {{
            {u0, v0}, {u1, v0}, {u1, v1}, {u0, v1}
        }};

        const u32 base = static_cast<u32>(outVerts.size());
        for (std::size_t i = 0; i < 4U; ++i) {
            outVerts.push_back(BbVertex{f.corners[i], f.normal, uvs[i], boneIndex});
        }
        // CCW outward winding
        outIndices.push_back(base + 0U);
        outIndices.push_back(base + 2U);
        outIndices.push_back(base + 1U);
        outIndices.push_back(base + 0U);
        outIndices.push_back(base + 3U);
        outIndices.push_back(base + 2U);
    }
}

[[nodiscard]] glm::vec3 sampleTrack(
    const std::vector<BbKeyframe>& keys,
    f32 t,
    const glm::vec3& fallback) noexcept {
    if (keys.empty()) {
        return fallback;
    }
    if (keys.size() == 1U || t <= keys.front().time) {
        return keys.front().value;
    }
    if (t >= keys.back().time) {
        return keys.back().value;
    }
    for (std::size_t i = 0; i + 1U < keys.size(); ++i) {
        const BbKeyframe& a = keys[i];
        const BbKeyframe& b = keys[i + 1U];
        if (t >= a.time && t <= b.time) {
            const f32 span = std::max(1e-5f, b.time - a.time);
            const f32 u = std::clamp((t - a.time) / span, 0.0f, 1.0f);
            // Smoothstep easing gives natural organic feel matching Blockbench catmullrom
            const f32 s = u * u * (3.0f - 2.0f * u);
            return a.value + (b.value - a.value) * s;
        }
    }
    return keys.back().value;
}

} // namespace

i32 BbModel::findAnimation(std::string_view nameContains) const noexcept {
    for (std::size_t i = 0; i < animations.size(); ++i) {
        if (animations[i].name.find(nameContains) != std::string::npos) {
            return static_cast<i32>(i);
        }
    }
    return -1;
}

std::optional<BbModel> loadBbModel(const std::filesystem::path& path) {
    std::ifstream ifs(path, std::ios::binary);
    if (!ifs.is_open()) {
        return std::nullopt;
    }
    std::ostringstream ss;
    ss << ifs.rdbuf();
    const std::string text = ss.str();

    JsonParser parser(text);
    const auto rootOpt = parser.parse();
    if (!rootOpt || !rootOpt->isObject()) {
        return std::nullopt;
    }
    const JsonValue& root = *rootOpt;

    BbModel model{};
    if (const JsonValue* n = root.find("name"); n && n->isString()) {
        model.name = *n->asString();
    } else {
        model.name = path.stem().string();
    }
    if (const JsonValue* res = root.find("resolution"); res && res->isObject()) {
        if (const JsonValue* w = res->find("width")) model.texWidth = std::max(1, w->asInt(64));
        if (const JsonValue* h = res->find("height")) model.texHeight = std::max(1, h->asInt(64));
    }

    // Embedded texture (first PNG)
    if (const JsonValue* texArr = root.find("textures"); texArr && texArr->isArray() && !texArr->asArray()->empty()) {
        const JsonValue& t0 = (*texArr->asArray())[0];
        if (const JsonValue* src = t0.find("source"); src && src->isString()) {
            model.texturePngBytes = decodeBase64DataUri(*src->asString());
        }
    }

    // Index elements by UUID
    std::unordered_map<std::string, const JsonValue*> elementsByUuid;
    if (const JsonValue* elems = root.find("elements"); elems && elems->isArray()) {
        for (const JsonValue& e : *elems->asArray()) {
            if (const JsonValue* u = e.find("uuid"); u && u->isString()) {
                elementsByUuid.insert_or_assign(*u->asString(), &e);
            }
        }
    }

    // Blockbench 5.0 stores bone definitions in top-level `groups` array
    std::unordered_map<std::string, const JsonValue*> groupsByUuid;
    if (const JsonValue* grps = root.find("groups"); grps && grps->isArray()) {
        for (const JsonValue& g : *grps->asArray()) {
            if (const JsonValue* u = g.find("uuid"); u && u->isString()) {
                groupsByUuid.insert_or_assign(*u->asString(), &g);
            }
        }
    }

    std::unordered_map<std::string, i32> boneIndexByUuid;
    std::unordered_map<std::string, i32> boneIndexByName;

    // Recursive outliner traversal (handles both BB 4.x inline groups and BB 5.0 UUID refs)
    const auto walkOutliner = [&](const auto& self, const JsonValue& node, i32 parentBone) -> void {
        if (node.isString()) {
            const std::string& uuid = *node.asString();
            const auto it = elementsByUuid.find(uuid);
            if (it != elementsByUuid.end()) {
                const i32 bIdx = std::max(0, parentBone);
                const glm::vec3 pivot = (bIdx < static_cast<i32>(model.bones.size()))
                    ? model.bones[static_cast<std::size_t>(bIdx)].pivot
                    : glm::vec3{0.0f};
                emitCubeFaces(
                    *it->second,
                    pivot,
                    static_cast<u32>(bIdx),
                    static_cast<f32>(model.texWidth),
                    static_cast<f32>(model.texHeight),
                    model.vertices,
                    model.indices);
            }
            return;
        }
        if (!node.isObject()) {
            return;
        }

        const JsonValue* uuidVal = node.find("uuid");
        const std::string uuid = (uuidVal && uuidVal->isString()) ? *uuidVal->asString() : "";

        // Merge with BB 5.0 group record if present
        const JsonValue* grp = &node;
        if (!uuid.empty()) {
            const auto git = groupsByUuid.find(uuid);
            if (git != groupsByUuid.end()) {
                grp = git->second;
            }
        }

        i32 myBone = parentBone;
        if (model.bones.size() < kMaxBbBones) {
            BbBone bone{};
            bone.uuid = uuid;
            if (const JsonValue* nm = grp->find("name"); nm && nm->isString()) {
                bone.name = *nm->asString();
            } else if (const JsonValue* nm2 = node.find("name"); nm2 && nm2->isString()) {
                bone.name = *nm2->asString();
            } else {
                bone.name = "bone_" + std::to_string(model.bones.size());
            }
            bone.parentIndex = parentBone;
            bone.pivot = readVec3(grp->find("origin")) / 16.0f;
            bone.restRotDeg = readVec3(grp->find("rotation"));
            myBone = static_cast<i32>(model.bones.size());
            if (!uuid.empty()) {
                boneIndexByUuid.insert_or_assign(uuid, myBone);
            }
            boneIndexByName.insert_or_assign(bone.name, myBone);
            model.bones.push_back(std::move(bone));
        }

        if (const JsonValue* kids = node.find("children"); kids && kids->isArray()) {
            for (const JsonValue& child : *kids->asArray()) {
                self(self, child, myBone);
            }
        }
    };

    if (const JsonValue* outliner = root.find("outliner"); outliner && outliner->isArray()) {
        for (const JsonValue& item : *outliner->asArray()) {
            walkOutliner(walkOutliner, item, -1);
        }
    }

    if (model.bones.empty()) {
        model.bones.push_back(BbBone{"root", "", -1, glm::vec3{0.0f}, glm::vec3{0.0f}});
    }

    // Parse animations
    if (const JsonValue* anims = root.find("animations"); anims && anims->isArray()) {
        for (const JsonValue& a : *anims->asArray()) {
            BbAnimation anim{};
            if (const JsonValue* nm = a.find("name"); nm && nm->isString()) {
                anim.name = *nm->asString();
            }
            if (const JsonValue* len = a.find("length")) {
                anim.length = std::max(0.05f, len->asFloat(1.0f));
            }
            if (const JsonValue* lp = a.find("loop"); lp && lp->isString()) {
                const std::string& mode = *lp->asString();
                anim.loop = (mode == "loop");
                anim.hold = (mode == "hold");
            }

            if (const JsonValue* animators = a.find("animators"); animators && animators->isObject()) {
                for (const auto& [uuidKey, animatorVal] : *animators->asObject()) {
                    i32 bIdx = -1;
                    const auto uit = boneIndexByUuid.find(uuidKey);
                    if (uit != boneIndexByUuid.end()) {
                        bIdx = uit->second;
                    } else if (const JsonValue* nm = animatorVal.find("name"); nm && nm->isString()) {
                        const auto nit = boneIndexByName.find(*nm->asString());
                        if (nit != boneIndexByName.end()) bIdx = nit->second;
                    }
                    if (bIdx < 0) continue;

                    const JsonValue* kfs = animatorVal.find("keyframes");
                    if (kfs == nullptr || !kfs->isArray()) continue;

                    BbBoneChannel ch{};
                    ch.boneIndex = bIdx;
                    for (const JsonValue& kf : *kfs->asArray()) {
                        const JsonValue* chVal = kf.find("channel");
                        const JsonValue* dpArr = kf.find("data_points");
                        if (!chVal || !chVal->isString() || !dpArr || !dpArr->isArray() || dpArr->asArray()->empty()) {
                            continue;
                        }
                        const f32 time = kf.find("time") ? kf.find("time")->asFloat(0.0f) : 0.0f;
                        const JsonValue& dp = (*dpArr->asArray())[0];
                        const std::string& kind = *chVal->asString();
                        if (kind == "rotation") {
                            ch.rotation.push_back(BbKeyframe{time, readVec3Obj(&dp)});
                        } else if (kind == "position") {
                            ch.position.push_back(BbKeyframe{time, readVec3Obj(&dp) / 16.0f});
                        } else if (kind == "scale") {
                            ch.scale.push_back(BbKeyframe{time, readVec3Obj(&dp, glm::vec3{1.0f})});
                        }
                    }
                    if (!ch.rotation.empty() || !ch.position.empty() || !ch.scale.empty()) {
                        const auto byTime = [](const BbKeyframe& x, const BbKeyframe& y) { return x.time < y.time; };
                        std::sort(ch.rotation.begin(), ch.rotation.end(), byTime);
                        std::sort(ch.position.begin(), ch.position.end(), byTime);
                        std::sort(ch.scale.begin(), ch.scale.end(), byTime);
                        anim.channels.push_back(std::move(ch));
                    }
                }
            }
            model.animations.push_back(std::move(anim));
        }
    }

    return model.empty() ? std::nullopt : std::optional<BbModel>(std::move(model));
}

void evaluateBbPose(
    const BbModel& model,
    i32 animIndex,
    f32 timeSec,
    std::vector<glm::mat4>& outBoneMatrices) {
    const std::size_t n = model.bones.size();
    outBoneMatrices.assign(n, glm::mat4{1.0f});
    if (n == 0U) {
        return;
    }

    std::vector<glm::vec3> animPos(n, glm::vec3{0.0f});
    std::vector<glm::vec3> animRot(n, glm::vec3{0.0f});
    std::vector<glm::vec3> animScale(n, glm::vec3{1.0f});

    if (animIndex >= 0 && static_cast<std::size_t>(animIndex) < model.animations.size()) {
        const BbAnimation& anim = model.animations[static_cast<std::size_t>(animIndex)];
        const f32 len = std::max(0.05f, anim.length);
        f32 t = timeSec;
        if (anim.loop) {
            t = std::fmod(std::max(0.0f, timeSec), len);
        } else {
            t = std::clamp(timeSec, 0.0f, len);
        }
        for (const BbBoneChannel& ch : anim.channels) {
            if (ch.boneIndex < 0 || static_cast<std::size_t>(ch.boneIndex) >= n) continue;
            const auto bi = static_cast<std::size_t>(ch.boneIndex);
            animRot[bi] = sampleTrack(ch.rotation, t, glm::vec3{0.0f});
            animPos[bi] = sampleTrack(ch.position, t, glm::vec3{0.0f});
            animScale[bi] = sampleTrack(ch.scale, t, glm::vec3{1.0f});
        }
    }

    // Bones are stored in parent-before-child order from outliner traversal.
    for (std::size_t i = 0; i < n; ++i) {
        const BbBone& b = model.bones[i];
        const glm::vec3 parentPivot = (b.parentIndex >= 0 && static_cast<std::size_t>(b.parentIndex) < n)
            ? model.bones[static_cast<std::size_t>(b.parentIndex)].pivot
            : glm::vec3{0.0f};
        const glm::vec3 rotDeg = b.restRotDeg + animRot[i];

        glm::mat4 local{1.0f};
        local = glm::translate(local, (b.pivot - parentPivot) + animPos[i]);
        local = glm::rotate(local, glm::radians(rotDeg.z), glm::vec3{0.0f, 0.0f, 1.0f});
        local = glm::rotate(local, glm::radians(rotDeg.y), glm::vec3{0.0f, 1.0f, 0.0f});
        local = glm::rotate(local, glm::radians(rotDeg.x), glm::vec3{1.0f, 0.0f, 0.0f});
        local = glm::scale(local, animScale[i]);

        if (b.parentIndex >= 0 && static_cast<std::size_t>(b.parentIndex) < i) {
            outBoneMatrices[i] = outBoneMatrices[static_cast<std::size_t>(b.parentIndex)] * local;
        } else {
            outBoneMatrices[i] = local;
        }
    }
}

} // namespace voxel
