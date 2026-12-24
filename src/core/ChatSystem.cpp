#include "core/ChatSystem.hpp"

#include <algorithm>
#include <cctype>
#include <charconv>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <sstream>

namespace voxel {

namespace {

constexpr glm::vec3 kColorChat{0.95f, 0.96f, 0.98f};
constexpr glm::vec3 kColorInfo{0.55f, 0.88f, 1.00f};
constexpr glm::vec3 kColorSuccess{0.52f, 0.96f, 0.58f};
constexpr glm::vec3 kColorError{1.00f, 0.42f, 0.42f};

[[nodiscard]] std::string toLowerAscii(std::string_view s) {
    std::string out;
    out.reserve(s.size());
    for (const char ch : s) {
        out.push_back(static_cast<char>(std::tolower(static_cast<unsigned char>(ch))));
    }
    return out;
}

[[nodiscard]] std::vector<std::string> splitTokens(std::string_view line) {
    std::vector<std::string> tokens;
    std::istringstream iss{std::string(line)};
    std::string tok;
    while (iss >> tok) {
        tokens.push_back(std::move(tok));
    }
    return tokens;
}

[[nodiscard]] bool parseIntStrict(const std::string& s, i32& out) noexcept {
    if (s.empty()) {
        return false;
    }
    i32 value = 0;
    const char* const begin = s.data();
    const char* const end = begin + s.size();
    const auto [ptr, ec] = std::from_chars(begin, end, value);
    if (ec != std::errc{} || ptr != end) {
        return false;
    }
    out = value;
    return true;
}

[[nodiscard]] bool parseFloatStrict(const std::string& s, f32& out) noexcept {
    char* end = nullptr;
    const float val = std::strtof(s.c_str(), &end);
    if (end == s.c_str() || *end != '\0') {
        return false;
    }
    if (!std::isfinite(val) || std::abs(val) > 100000.0f) {
        return false;
    }
    out = val;
    return true;
}

} // namespace

void ChatSystem::addMessage(std::string text, const glm::vec3& color, f64 nowSec) {
    messages_.push_back(ChatMessage{std::move(text), color, nowSec});
    while (messages_.size() > kMaxMessages) {
        messages_.pop_front();
    }
}

void ChatSystem::clearMessages() noexcept {
    messages_.clear();
}

void ChatSystem::open(std::string_view initialText) {
    open_ = true;
    input_.assign(initialText.substr(0, kMaxInputLen));
    historyIndex_ = history_.size();
}

void ChatSystem::close() noexcept {
    open_ = false;
    input_.clear();
    historyIndex_ = history_.size();
}

void ChatSystem::appendText(std::string_view utf8Text) {
    for (std::size_t i = 0; i < utf8Text.size();) {
        const auto lead = static_cast<unsigned char>(utf8Text[i]);
        const std::size_t length = lead < 0x80U ? 1U :
            (lead >= 0xC2U && lead <= 0xDFU ? 2U :
             (lead >= 0xE0U && lead <= 0xEFU ? 3U : (lead >= 0xF0U && lead <= 0xF4U ? 4U : 0U)));
        if (length == 0U || i + length > utf8Text.size()) { ++i; continue; }
        bool valid = lead >= 32U && lead != 127U;
        for (std::size_t j = 1; j < length; ++j) {
            valid = valid && (static_cast<unsigned char>(utf8Text[i + j]) & 0xC0U) == 0x80U;
        }
        if (valid && input_.size() + length <= kMaxInputLen) input_.append(utf8Text.substr(i, length));
        i += length;
    }
}

void ChatSystem::backspace() {
    if (!input_.empty()) {
        std::size_t start = input_.size() - 1U;
        while (start > 0U && (static_cast<unsigned char>(input_[start]) & 0xC0U) == 0x80U) --start;
        input_.erase(start);
    }
}

void ChatSystem::historyPrev() {
    if (history_.empty() || historyIndex_ == 0) {
        return;
    }
    --historyIndex_;
    input_ = history_[historyIndex_];
}

void ChatSystem::historyNext() {
    if (historyIndex_ >= history_.size()) {
        return;
    }
    ++historyIndex_;
    if (historyIndex_ == history_.size()) {
        input_.clear();
    } else {
        input_ = history_[historyIndex_];
    }
}

void ChatSystem::submit(f64 nowSec, const CommandCallbacks& callbacks) {
    const std::string line = input_;
    close();

    if (line.find_first_not_of(" \t\r\n") == std::string::npos) {
        return;
    }

    if (history_.empty() || history_.back() != line) {
        history_.push_back(line);
        if (history_.size() > 32U) {
            history_.erase(history_.begin());
        }
    }
    historyIndex_ = history_.size();

    executeLine(line, nowSec, callbacks);
}

void ChatSystem::executeLine(
    std::string_view rawLine,
    f64 nowSec,
    const CommandCallbacks& callbacks) {
    const std::size_t first = rawLine.find_first_not_of(" \t\r\n");
    if (first == std::string_view::npos) {
        return;
    }
    const std::size_t last = rawLine.find_last_not_of(" \t\r\n");
    const std::string_view trimmed = rawLine.substr(first, last - first + 1);

    if (trimmed.front() != '/') {
        addMessage("<Player> " + std::string(trimmed), kColorChat, nowSec);
        return;
    }

    const std::vector<std::string> tokens = splitTokens(trimmed.substr(1));
    if (tokens.empty()) {
        addMessage("Empty command. Type /help for commands.", kColorError, nowSec);
        return;
    }

    const std::string cmd = toLowerAscii(tokens[0]);

    if (cmd == "help") {
        addMessage("--- Available Commands ---", kColorInfo, nowSec);
        addMessage("/help                   - Show this help", kColorInfo, nowSec);
        addMessage("/time set <day|sunset|night> - Change time", kColorInfo, nowSec);
        addMessage("/time speed <mult>       - Set day/night speed", kColorInfo, nowSec);
        addMessage("/fly [on|off]           - Toggle fly mode", kColorInfo, nowSec);
        addMessage("/tp <x> <y> <z>         - Teleport player", kColorInfo, nowSec);
        addMessage("/spawn [count]          - Spawn wandering cubes", kColorInfo, nowSec);
        addMessage("/grow [amount]          - Accelerate tree growth (0.05..1)", kColorInfo, nowSec);
        addMessage("/spring                - Spawn a water spring at aimed terrain", kColorInfo, nowSec);
        addMessage("/reload_textures        - Hot-reload foliage PNGs (or press F5)", kColorInfo, nowSec);
        addMessage("/spring                 - Spawn water spring", kColorInfo, nowSec);
        addMessage("/weather <clear|light|storm|auto> - Set rain/weather", kColorInfo, nowSec);
        addMessage("/clear                  - Clear chat log", kColorInfo, nowSec);
        return;
    }

    if (cmd == "clear") {
        clearMessages();
        return;
    }

    if (cmd == "time") {
        if (tokens.size() == 3 && toLowerAscii(tokens[1]) == "speed") {
            f32 speed = 1.0f;
            if (!parseFloatStrict(tokens[2], speed) || speed < 0.0f || speed > 120.0f) {
                addMessage("Usage: /time speed <0..120>", kColorError, nowSec);
                return;
            }
            if (callbacks.setTimeSpeed) {
                callbacks.setTimeSpeed(speed);
            }
            char buf[64]{};
            std::snprintf(buf, sizeof(buf), "Time speed set to %.2fx", static_cast<f64>(speed));
            addMessage(buf, kColorSuccess, nowSec);
            return;
        }
        std::string arg;
        if (tokens.size() == 3 && toLowerAscii(tokens[1]) == "set") {
            arg = toLowerAscii(tokens[2]);
        } else if (tokens.size() == 2) {
            arg = toLowerAscii(tokens[1]);
        } else {
            addMessage("Usage: /time set <day|sunset|night>", kColorError, nowSec);
            return;
        }

        i32 preset = -1;
        const char* label = "";
        if (arg == "day") {
            preset = 0;
            label = "DAY";
        } else if (arg == "sunset" || arg == "dusk") {
            preset = 1;
            label = "SUNSET";
        } else if (arg == "night") {
            preset = 2;
            label = "NIGHT";
        } else {
            addMessage("Unknown time '" + arg + "'. Use: day, sunset, night", kColorError, nowSec);
            return;
        }

        if (callbacks.setTimePreset) {
            callbacks.setTimePreset(preset);
        }
        addMessage(std::string("Time set to ") + label, kColorSuccess, nowSec);
        return;
    }

    if (cmd == "fly") {
        std::optional<bool> requested;
        if (tokens.size() == 2) {
            const std::string mode = toLowerAscii(tokens[1]);
            if (mode == "on" || mode == "true" || mode == "1") {
                requested = true;
            } else if (mode == "off" || mode == "false" || mode == "0") {
                requested = false;
            } else {
                addMessage("Usage: /fly [on|off]", kColorError, nowSec);
                return;
            }
        } else if (tokens.size() > 2) {
            addMessage("Usage: /fly [on|off]", kColorError, nowSec);
            return;
        }

        const bool enabled = callbacks.setFlyMode ? callbacks.setFlyMode(requested) : requested.value_or(true);
        addMessage(enabled ? "Fly mode: ON" : "Fly mode: OFF", kColorSuccess, nowSec);
        return;
    }

    if (cmd == "tp") {
        if (tokens.size() != 4) {
            addMessage("Usage: /tp <x> <y> <z>", kColorError, nowSec);
            return;
        }
        f32 x = 0.0f;
        f32 y = 0.0f;
        f32 z = 0.0f;
        if (!parseFloatStrict(tokens[1], x) ||
            !parseFloatStrict(tokens[2], y) ||
            !parseFloatStrict(tokens[3], z)) {
            addMessage("Invalid coordinates. Usage: /tp <x> <y> <z>", kColorError, nowSec);
            return;
        }
        if (callbacks.teleportPlayer) {
            callbacks.teleportPlayer(x, y, z);
        }
        char buf[96]{};
        std::snprintf(buf, sizeof(buf), "Teleported to (%.1f, %.1f, %.1f)",
                      static_cast<f64>(x), static_cast<f64>(y), static_cast<f64>(z));
        addMessage(buf, kColorSuccess, nowSec);
        return;
    }

    if (cmd == "spawn") {
        i32 count = 1;
        if (tokens.size() == 2) {
            i32 parsed = 0;
            if (!parseIntStrict(tokens[1], parsed)) {
                addMessage("Invalid count. Usage: /spawn [1..20]", kColorError, nowSec);
                return;
            }
            count = std::clamp(parsed, 1, 20);
        } else if (tokens.size() > 2) {
            addMessage("Usage: /spawn [1..20]", kColorError, nowSec);
            return;
        }
        if (callbacks.spawnMobs) {
            callbacks.spawnMobs(count);
        }
        addMessage("Spawned " + std::to_string(count) + " wandering cube(s)", kColorSuccess, nowSec);
        return;
    }

    if (cmd == "grow") {
        f32 amount = 0.35f;
        if (tokens.size() == 2) {
            if (!parseFloatStrict(tokens[1], amount) || amount < 0.05f || amount > 1.0f) {
                addMessage("Usage: /grow [0.05..1]", kColorError, nowSec);
                return;
            }
        } else if (tokens.size() > 2) {
            addMessage("Usage: /grow [0.05..1]", kColorError, nowSec);
            return;
        }
        if (callbacks.growTrees) {
            callbacks.growTrees(amount);
        }
        addMessage(
            "Accelerated forest growth by " + std::to_string(amount), kColorSuccess, nowSec);
        return;
    }

    if (cmd == "weather") {
        if (tokens.size() != 2U) {
            addMessage("Usage: /weather <clear|light|storm|auto>", kColorError, nowSec);
            return;
        }
        const std::string mode = toLowerAscii(tokens[1]);
        if (!callbacks.setWeather || !callbacks.setWeather(mode)) {
            addMessage("Unknown weather '" + mode + "'. Use: clear, light, storm, auto", kColorError, nowSec);
            return;
        }
        addMessage("Weather set to " + mode, kColorSuccess, nowSec);
        return;
    }

    if (cmd == "spring") {
        if (tokens.size() != 1U) {
            addMessage("Usage: /spring", kColorError, nowSec);
            return;
        }
        if (!callbacks.spawnSpring || !callbacks.spawnSpring()) {
            addMessage("Cannot spawn spring here. Aim at loaded Overworld terrain.", kColorError, nowSec);
            return;
        }
        addMessage("Water spring spawned", kColorSuccess, nowSec);
        return;
    }

    if (cmd == "reload_textures" || cmd == "reloadtextures") {
        if (callbacks.reloadTextures) {
            callbacks.reloadTextures();
        }
        addMessage("Foliage textures reloaded", kColorSuccess, nowSec);
        return;
    }

    addMessage("Unknown command '/" + cmd + "'. Type /help for commands.", kColorError, nowSec);
}

} // namespace voxel
