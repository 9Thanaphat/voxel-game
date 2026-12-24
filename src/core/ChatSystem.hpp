#pragma once

#include "core/Types.hpp"

#include <glm/vec3.hpp>

#include <deque>
#include <functional>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

namespace voxel {

struct ChatMessage {
    std::string text;
    glm::vec3 color{1.0f, 1.0f, 1.0f};
    f64 timestampSec = 0.0;
};

/// Callbacks executed when slash commands run (decoupled from SDL/OpenGL).
struct CommandCallbacks {
    std::function<void(i32)> setTimePreset;                   // 0:Day, 1:Sunset, 2:Night
    std::function<void(f32)> setTimeSpeed;                    // /time speed <multiplier>
    std::function<bool(std::optional<bool>)> setFlyMode;      // nullopt=toggle; returns new state
    std::function<void(f32, f32, f32)> teleportPlayer;        // /tp x y z
    std::function<void(i32)> spawnMobs;                       // /spawn [count]
    std::function<void(f32)> growTrees;                       // /grow [amount]
    std::function<void()> reloadTextures;                     // /reload_textures
    std::function<bool()> spawnSpring;                         // /spring at aimed terrain
    std::function<bool(std::string_view)> setWeather;          // /weather clear|light|storm|auto
};

/// Pure CPU chat feed, text input buffer, command history, and slash-command dispatcher.
class ChatSystem {
public:
    static constexpr std::size_t kMaxMessages = 64;
    static constexpr std::size_t kMaxInputLen = 96;

    void addMessage(std::string text, const glm::vec3& color, f64 nowSec);
    void clearMessages() noexcept;

    void open(std::string_view initialText = "");
    void close() noexcept;
    [[nodiscard]] bool isOpen() const noexcept { return open_; }

    void appendText(std::string_view utf8Text);
    void backspace();
    void historyPrev();
    void historyNext();

    /// Submits current input buffer (normal chat or slash command) and closes input.
    void submit(f64 nowSec, const CommandCallbacks& callbacks);

    /// Directly executes a line (used by submit and unit tests).
    void executeLine(std::string_view rawLine, f64 nowSec, const CommandCallbacks& callbacks);

    [[nodiscard]] const std::string& input() const noexcept { return input_; }
    [[nodiscard]] const std::deque<ChatMessage>& messages() const noexcept { return messages_; }

private:
    bool open_ = false;
    std::string input_;
    std::deque<ChatMessage> messages_;
    std::vector<std::string> history_;
    std::size_t historyIndex_ = 0;
};

} // namespace voxel
